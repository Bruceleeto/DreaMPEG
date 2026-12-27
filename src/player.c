/* dcm_play: a movie on the Dreamcast, streamed: a thread reads it ahead into a ring. Each
 * macroblock goes from the decoder by the store queues into a ring of macroblock rows in RAM, and from there by DMA to the PVR's YUV
 * converter, into one of a pool of textures, in the background. KOS sets the PVR up; the
 * display's ours, all from interrupts: between two pictures' conversions, once one's converted
 * and the back buffer's free, its polygon goes to the TA by DMA and a render starts, and the
 * flip's at the vblank nearest its time. A B picture that would be late
 * isn't decoded at all. The sound's ADPCM, which the sound chip plays by itself: AICAflow takes
 * it there by DMA, and the pictures' times follow what's played of it. */
#include "dreampeg.h"
#ifdef _arch_dreamcast /* nothing anywhere else */
#include <kos.h>
#include <aicaflow/stream.h>
#include <float.h>
#include <malloc.h>
#include <dc/asic.h>
#include <dc/cache.h>
#include <dc/perfctr.h>
#include <dc/pvr/pvr_regs.h>
#include <dc/sq.h>
#include <dc/vblank.h>
#include <math.h>
#include <string.h>

/* The sound chip's program */
static const uint8_t firmware[] __attribute__((aligned(32))) = {
#embed "../aicaflow/firmware/aicaflow.drv"
};

#ifdef DCM_PROFILE
/* Cycles (KOS keeps the first counter on them), and on the other operand cache read misses or
 * (ICACHE) cycles lost to instruction cache misses */
#ifdef ICACHE
#define COUNTED PMCR_PIPELINE_FREEZE_BY_ICACHE_MISS_MODE
#define COUNTED_NAME "icache stalls"
#else
#define COUNTED PMCR_OPERAND_CACHE_READ_MISS_MODE
#define COUNTED_NAME "read misses"
#endif
uint64_t dcm_profile_clock(void) { return perf_cntr_count(PRFC0); }
uint64_t dcm_profile_count(void) { return perf_cntr_count(PRFC1); }
#endif

#define TEXTURES 8
#define PREROLL 100000 /* us from the first picture done to it showing: the pool fills meanwhile */
#define RING (2 << 20)      /* of the movie read ahead: about 5 s at 3 Mbit/s */
#define CHUNK_CD (64 << 10) /* a read: from the GD-ROM by DMA, the thread waiting meanwhile */
#define CHUNK_PC (16 << 10) /* dcload's are the CPU's, interrupts off: short, for the display */
#define ROWS 64             /* macroblock rows in RAM for the converter: two pictures' */
#define DMA_ROWS 8          /* at most, a DMA's */
#define SOUND_RING 65472    /* samples the sound chip has, 1.5 s: more than the file has it ahead */
#define HALF_FRAME 8333     /* us, of 60 Hz: a picture flips at the vblank nearest its time */

/* What the PVR draws from, in its 32-bit space, where KOS puts its first set of TA buffers (KOS's
 * own scenes are never used here): the TA's vertex buffer, the background plane, the TA's object
 * lists (8 words for each tile, opaque only), and the tile matrix */
#define VERTEX_BUFFER 0x4000
#define BACKGROUND (VERTEX_BUFFER-0x40)
#define OBJECTS VERTEX_BUFFER
#define OBJECTS_END (OBJECTS+20*15*32)
#define TILES (OBJECTS_END+0x48)    /* after 0x48 bytes of zeros, as KOS has it */

/* What the TA's sent to show a texture: a polygon header, 4 vertices, the end of the list */
typedef struct {
    pvr_poly_hdr_t header;
    pvr_vertex_t vertex[4];
    uint32_t end[8];
} __attribute__((aligned(32))) list_t;
static list_t lists[TEXTURES];

enum { WAIT_RING, WAIT_TEXTURE, WAIT_MOVIE, WAITS };

/* The movie, read ahead by a thread into a ring. Every read's a multiple of 32 bytes at a
 * multiple of 32 into the file and the ring: KOS's ISO9660 then streams the file by DMA. */
typedef struct {
    file_t file;
    uint8_t *ring;           /* RING bytes, 32-byte aligned */
    size_t chunk;
    volatile size_t in, out; /* bytes read in, and used, so far */
    volatile int end, quit;  /* end: all read in, or a read failed */
    kthread_t *thread;
    /* dcload's reads go by the network adapter, on the sound chip's bus and with none of KOS's
     * care for its DMA: never both at once */
    int by_dcload;
    mutex_t bus;
} stream_t;

/* The sound: only the main thread's */
typedef struct {
    afx_stream_t *stream; /* NULL: none */
    int started, muted;
    uint64_t written;     /* samples (of each channel) */
    uint8_t *data;        /* a packet in one piece */
} sound_t;
#define SOUND_PACKET 16384

/* What the interrupts share (DMA done, converter done, render done, vblank) is volatile; the
 * thread changes it with them off */
typedef struct {
    dcm_play_options_t options;
    int let_go, stopped;     /* the stop buttons: let go of since the start; one pressed (or poll's) */
    dcm_info_t info;
    unsigned width, height;  /* the textures': a multiple of 32 by 16 */
    unsigned columns, coded; /* macroblocks across a texture, and across the picture */
    pvr_ptr_t texture[TEXTURES];
    volatile int used[TEXTURES];      /* from begin until rendered (or skipped) */
    volatile int converted[TEXTURES];
    uint64_t due[TEXTURES];           /* when a queued one shows */
    volatile int queue[TEXTURES];     /* the ones decoded, in display order, from head to tail */
    volatile unsigned head, tail;
    /* The rows: produced by the decoder (through the store queues), consumed by DMA */
    uint8_t *rows;
    unsigned row_bytes;
    int8_t first[ROWS];               /* a picture's first row: its texture, otherwise -1 */
    volatile unsigned produced, consumed, feeding; /* feeding: the rows the DMA's on */
    volatile int converting;          /* the texture the converter's filling, or -1 */
    volatile int listing;             /* the TA's list: interrupts to come (its DMA's, its end's) */
    int filling;                      /* the texture being decoded */
    uint32_t *sq;                     /* the store queues' address for dst, while locked */
    uint8_t *dst;
    /* The display */
    uint32_t fb[2];                   /* the frame buffers, in the 32-bit space */
    volatile int back, rendering, ready; /* rendering: its texture, or -1; ready: in the back */
    volatile uint64_t ready_due;
    vblhnd_t *vblank;
    uint64_t start;          /* when picture 0 shows */
    unsigned pictures;       /* in display order so far, shown or not */
    volatile unsigned shown, skipped, late;
    unsigned dropped, dma_errors;
    int b_slot, stop;
    uint64_t b_start, b_time; /* the B picture being decoded's start, and how long one takes */
    uint64_t last;            /* stats: since then, */
    unsigned last_shown, stats_at;
    unsigned decoded[4];      /* pictures by type */
    uint64_t waited[WAITS];   /* us */
    stream_t stream;
    sound_t sound;
} player_t;

/* The app's stop. A button held since before the movie doesn't count until it's let go. */
static int stop_asked(player_t *p) {
    int pressed = 0;
    if (p->options.stop_buttons) {
        maple_device_t *pad;
        for (int i = 0; (pad = maple_enum_type(i,MAPLE_FUNC_CONTROLLER)); ++i) {
            cont_state_t *state = maple_dev_status(pad);
            pressed |= state && (state->buttons & p->options.stop_buttons);
        }
    }
    if (!pressed) p->let_go = 1;
    if ((pressed && p->let_go) || (p->options.poll && p->options.poll(p->options.user))) p->stopped = 1;
    return p->stopped;
}
static unsigned power_of_two(unsigned n) {
    unsigned p = 8;
    while (p < n) p *= 2;
    return p;
}
static uint32_t bits(float f) {
    union { float f; uint32_t u; } c = {f};
    return c.u;
}
static void put(uint32_t at, const uint32_t *words, unsigned n) {
    volatile uint32_t *d = (volatile uint32_t *)(PVR_RAM_BASE+at);
    for (unsigned i = 0; i < n; ++i) d[i] = words[i];
}
static const void *uncached(const void *p) {
    return (const void *)(((uintptr_t)p & 0x1fffffff)|0xa0000000);
}

/* In the interrupts, or with them off */

static void feed(player_t *p);
static void present(player_t *p);
static void fed(void *data) {
    player_t *p = data;
    p->consumed += p->feeding;
    p->feeding = 0;
    present(p); /* before the next picture's conversion */
    feed(p);
}
/* Rows in RAM to the converter by DMA, all that are there up to DMA_ROWS; a picture's first
 * once the converter's done with the one before, then started on its texture. Not before all
 * the picture's rows are there: no render can start until it's converted (see present). */
static void feed(player_t *p) {
    if (p->feeding || p->listing || p->consumed == p->produced) return;
    unsigned at = p->consumed%ROWS, n = 1;
    int t = p->first[at];
    if (t >= 0) {
        if (p->converting >= 0 || p->produced-p->consumed < p->height/16) return;
        p->converting = t;
        PVR_SET(PVR_YUV_ADDR,(uintptr_t)p->texture[t] & 0xffffff);
        PVR_SET(PVR_YUV_CFG,((p->height/16-1) << 8)|(p->columns-1));
        (void)PVR_GET(PVR_YUV_CFG);
    }
    while (n < DMA_ROWS && at+n < ROWS && p->consumed+n != p->produced && p->first[at+n] < 0) ++n;
    p->feeding = n;
    if (pvr_dma_yuv_conv(uncached(p->rows+at*p->row_bytes),n*p->row_bytes,false,fed,p) < 0) {
        p->feeding = 0;
        ++p->dma_errors;
    }
}
/* The TA has the list once both its DMA's done and it's seen the end: the render */
static void listed(player_t *p) {
    if (!p->listing || --p->listing) return;
    PVR_SET(PVR_RENDER_ADDR,p->fb[p->back]);
    PVR_SET(PVR_ISP_START,PVR_ISP_START_GO);
    feed(p);
}
static void list_sent(void *data) { listed(data); }
static void list_done(uint32_t code, void *data) { (void)code; listed(data); }
/* The next in display order to the back buffer, once it's converted and the back's free.
 * Behind, so that the one after's converted and due too: skip to it. Never during a
 * conversion: starting a render resets the converter (in Flycast at least), which then never
 * finishes the picture. */
static void present(player_t *p) {
    if (p->converting >= 0 || p->feeding || p->rendering >= 0 || p->ready || p->head == p->tail) return;
    int t = p->queue[p->head%TEXTURES];
    if (!p->converted[t]) return;
    uint64_t now = timer_us_gettime64();
    for (int n; p->tail-p->head > 1 && p->converted[n = p->queue[(p->head+1)%TEXTURES]] &&
                now+HALF_FRAME >= p->due[n]; t = n) {
        p->used[t] = 0;
        ++p->skipped;
        ++p->head;
    }
    ++p->head;
    p->rendering = t;
    p->listing = 2;
    PVR_SET(PVR_TA_INIT,PVR_TA_INIT_GO);
    (void)PVR_GET(PVR_TA_INIT);
    if (pvr_dma_load_ta(uncached(&lists[t]),sizeof lists[t],false,list_sent,p) < 0) {
        ++p->dma_errors;
        p->listing = 0;
        p->rendering = -1;
        p->used[t] = 0;
    }
}
static void converted(uint32_t code, void *data) {
    player_t *p = data;
    (void)code;
    if (p->converting >= 0) p->converted[p->converting] = 1;
    p->converting = -1;
    present(p); /* before the next picture's conversion */
    feed(p);
}
/* (In place of KOS's, which would flip) */
static void rendered(uint32_t code, void *data) {
    player_t *p = data;
    (void)code;
    if (p->rendering < 0) return;
    p->ready_due = p->due[p->rendering];
    p->used[p->rendering] = 0;
    p->rendering = -1;
    p->ready = 1;
}
static void vblank(uint32_t code, void *data) {
    player_t *p = data;
    (void)code;
    if (!p->ready) return;
    uint64_t now = timer_us_gettime64();
    if (now+HALF_FRAME < p->ready_due) return;
    vid_set_start(p->fb[p->back]);
    p->back ^= 1;
    p->ready = 0;
    ++p->shown;
    if (now > p->ready_due+20000) ++p->late;
    present(p);
}

static int setup(player_t *p) {
    if (p->info.width > 640 || p->info.height > 480) return -1;
    p->width = (p->info.width+31)&~31u;
    p->height = (p->info.height+15)&~15u;
    p->columns = p->width/16;
    p->coded = (p->info.width+15)/16;
    p->row_bytes = p->columns*384;
    /* Written by the store queues only, read by DMA: out of the cache for good */
    if (!(p->rows = memalign(32,ROWS*p->row_bytes))) return -1;
    dcache_purge_range((uintptr_t)p->rows,ROWS*p->row_bytes);
    /* Square pixels, letterboxed in 640x480. An interlaced movie (the two fields of a frame are
     * from different times) combs on a progressive display: filtered and half a texel down,
     * each line is the average of two, one from each field. So there's a line fewer, the last
     * having none under it. A progressive one that needs no scaling is shown texel for pixel. */
    int exact = p->info.progressive && p->info.width == 640;
    unsigned lines = p->info.height-!exact;
    float scale = 640.0f/p->info.width;
    if (scale*lines > 480) scale = 480.0f/lines;
    float w = p->info.width*scale, h = lines*scale;
    float x = floorf((640-w)*0.5f), y = floorf((480-h)*0.5f); /* on pixel edges, for the half texel */
    unsigned tw = power_of_two(p->width), th = power_of_two(p->height);
    pvr_txr_set_stride(p->width);
    for (unsigned i = 0; i < TEXTURES; ++i) {
        if (!(p->texture[i] = pvr_mem_malloc(p->width*p->height*2))) return -1;
        pvr_poly_cxt_t cxt;
        pvr_poly_cxt_txr(&cxt,PVR_LIST_OP_POLY,
                         PVR_TXRFMT_YUV422|PVR_TXRFMT_NONTWIDDLED|PVR_TXRFMT_X32_STRIDE,
                         tw,th,p->texture[i],PVR_FILTER_BILINEAR);
        cxt.gen.culling = PVR_CULLING_NONE;
        cxt.txr.uv_clamp = PVR_UVCLAMP_UV; /* or the filter takes the other edge in */
        list_t *list = &lists[i];
        memset(list,0,sizeof *list);
        pvr_poly_compile(&list->header,&cxt);
        for (unsigned v = 0; v < 4; ++v) {
            pvr_vertex_t *d = &list->vertex[v];
            d->flags = v == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
            d->x = x+(v & 1 ? w : 0);
            d->y = y+(v & 2 ? h : 0);
            d->z = 1;
            d->u = (v & 1 ? p->info.width : 0)/(float)tw;
            d->v = ((exact ? 0 : 0.5f)+(v & 2 ? lines : 0))/th;
            d->argb = 0xffffffff;
        }
    }
    dcache_purge_range((uintptr_t)lists,sizeof lists); /* read by DMA */
    /* KOS's background plane, black */
    const uint32_t background[15] = {0x90800000,0x20800440,0,
                                     bits(0),bits(480),bits(FLT_EPSILON),0,
                                     bits(0),bits(0),bits(FLT_EPSILON),0,
                                     bits(640),bits(480),bits(FLT_EPSILON),0};
    put(BACKGROUND,background,15);
    /* The tile matrix: zeros, KOS's initial tile, then 20x15 tiles by column, the last marked */
    uint32_t tile[6] = {0,0,0,0,0,0};
    for (unsigned i = 0; i < 0x48; i += 4) put(TILES-0x48+i,tile,1);
    tile[0] = 0x10000000;
    tile[1] = tile[2] = tile[3] = tile[4] = tile[5] = 0x80000000;
    put(TILES,tile,6);
    for (unsigned tx = 0, at = TILES+24; tx < 20; ++tx)
        for (unsigned ty = 0; ty < 15; ++ty, at += 24) {
            tile[0] = (ty << 8)|(tx << 2)|(tx == 19 && ty == 14 ? 0x80000000 : 0);
            tile[1] = OBJECTS+(ty*20+tx)*32;
            put(at,tile,6);
        }
    /* The TA's registers (the tile count and list sizes are KOS's), and the render's but its
     * output, set once */
    PVR_SET(PVR_TA_OPB_END,PVR_RAM_SIZE-4); /* past where the TA is, until the next init */
    PVR_SET(PVR_TA_OPB_START,OBJECTS);
    PVR_SET(PVR_TA_OPB_INIT,OBJECTS_END);
    PVR_SET(PVR_TA_VERTBUF_START,0);
    PVR_SET(PVR_TA_VERTBUF_END,BACKGROUND);
    PVR_SET(PVR_TA_INIT,PVR_TA_INIT_GO);
    (void)PVR_GET(PVR_TA_INIT);
    PVR_SET(PVR_TA_OPB_END,OBJECTS_END);
    PVR_SET(PVR_ISP_TILEMAT_ADDR,TILES);
    PVR_SET(PVR_ISP_VERTBUF_ADDR,0);
    PVR_SET(PVR_BGPLANE_CFG,0x01000000|(BACKGROUND << 1));
    PVR_SET(PVR_BGPLANE_Z,bits(0.0001f));
    PVR_SET(PVR_PCLIP_X,639 << 16);
    PVR_SET(PVR_PCLIP_Y,479 << 16);
    PVR_SET(PVR_RENDER_MODULO,640*3/8);
    /* KOS's two frame buffers: the front's on screen, cleared */
    p->fb[0] = ((uintptr_t)pvr_get_front_buffer()-PVR_RAM_BASE)/2;
    p->fb[1] = ((uintptr_t)pvr_get_back_buffer()-PVR_RAM_BASE)/2;
    p->back = 1;
    p->converting = p->rendering = p->b_slot = -1;
    p->stats_at = 60;
    asic_evt_set_handler(ASIC_EVT_PVR_YUV_DONE,converted,p);
    asic_evt_enable(ASIC_EVT_PVR_YUV_DONE,ASIC_IRQ_DEFAULT);
    asic_evt_set_handler(ASIC_EVT_PVR_RENDERDONE_TSP,rendered,p);
    asic_evt_set_handler(ASIC_EVT_PVR_OPAQUEDONE,list_done,p);
    asic_evt_enable(ASIC_EVT_PVR_OPAQUEDONE,ASIC_IRQ_DEFAULT);
    p->vblank = vblank_handler_add(vblank,p);
    if (p->vblank) return 0;
    asic_evt_disable(ASIC_EVT_PVR_YUV_DONE,ASIC_IRQ_DEFAULT);
    asic_evt_remove_handler(ASIC_EVT_PVR_YUV_DONE);
    return -1;
}

/* Picture n's time */
static uint64_t due(const player_t *p, unsigned n) {
    return p->start+(uint64_t)n*1000000*p->info.fps_den/p->info.fps_num;
}
/* Done with the store queues: everything sent's in RAM */
static void release_sq(player_t *p) {
    if (!p->sq) return;
    sq_wait();
    sq_unlock();
    p->sq = NULL;
}

/* Started when the first picture shows. Called at least every few ms from then. */
static void sound_start(player_t *p) {
    sound_t *s = &p->sound;
    if (!s->stream || s->started || !p->start || timer_us_gettime64() < p->start) return;
    release_sq(p);
    int error = afx_stream_start(s->stream);
    if (error) {
        printf("no sound: it doesn't start (%d)\n",error);
        afx_stream_close(s->stream);
        s->stream = NULL;
    }
    s->started = 1;
}
/* With nothing left to play (the movie's reading held up) the chip would repeat the last 1.5 s */
static void sound_mute(player_t *p) {
    sound_t *s = &p->sound;
    if (!s->stream || !s->started || s->muted || afx_stream_queued(s->stream)) return;
    s->muted = !afx_stream_gain(s->stream,0);
}
/* A packet's to the chip */
static void sound_write(player_t *p, unsigned size) {
    sound_t *s = &p->sound;
    unsigned each = size/p->info.channels, done = 0;
    uint64_t timeout = timer_us_gettime64()+3000000;
    release_sq(p);
    while (done < each && !p->stop) {
        const void *channel[2] = {s->data+done,s->data+each+done};
        if (p->stream.by_dcload) mutex_lock(&p->stream.bus);
        int took = afx_stream_write(s->stream,channel,(each-done)*2);
        if (p->stream.by_dcload) {
            /* All sent before the next read; a full ring's for later */
            for (uint64_t end = timer_us_gettime64()+20000;
                 took > 0 && afx_stream_poll(s->stream) == 1 && timer_us_gettime64() < end; ) {}
            mutex_unlock(&p->stream.bus);
        }
        if (took > 0) { done += took/2; s->written += took; }
        if (done == each) break;
        /* Full: only when the file has it further ahead than it should. Until it's playing, the
         * rest is lost rather than wait for a picture that needs this to be over. */
        if (took < 0 || !p->start || timer_us_gettime64() > timeout) break;
        thd_pass();
        sound_start(p);
        if (!s->stream) return;
    }
    if (s->muted && !afx_stream_gain(s->stream,255)) s->muted = 0;
}
/* Once a picture: the pictures' times to the sound's, slowly for the clocks' drift, at once
 * after a gap */
static void sound_sync(player_t *p) {
    sound_t *s = &p->sound;
    if (!s->stream || !s->started) return;
    if (!p->stream.by_dcload) afx_stream_poll(s->stream);
    uint32_t queued = afx_stream_queued(s->stream);
    if (!queued) return; /* a gap, or the end */
    uint64_t played = (s->written-queued)*1000000/p->info.sample_rate;
    int64_t off = (int64_t)(timer_us_gettime64()-played-p->start);
    p->start += off > 80000 || off < -80000 ? off : off/32;
}
static int sound_setup(player_t *p) {
    sound_t *s = &p->sound;
    if (p->info.audio_codec != 2) {
        if (p->info.audio_codec) printf("no sound: it isn't ADPCM (dcm_pack.py makes it so)\n");
        return 0;
    }
    if (p->info.channels < 1 || p->info.channels > 2) return -1;
    int error = afx_init(firmware,sizeof firmware);
    if (!error) {
        const afx_stream_config_t config = {p->info.channels,p->info.sample_rate,AFX_STREAM_ADPCM,SOUND_RING};
        error = afx_stream_open(&config,&s->stream);
        if (error) s->stream = NULL;
    }
    if (!error && !(s->data = memalign(32,SOUND_PACKET))) error = -1;
    if (error) printf("no sound: AICAflow doesn't start (%d)\n",error);
    return error;
}

static void stats(player_t *p) {
    uint64_t now = timer_us_gettime64(), wall = now-p->last;
    unsigned shown = p->shown;
    printf("%u shown, %.1f a second; %u B dropped, %u skipped, %u late",shown,
           (shown-p->last_shown)*1000000.0/wall,p->dropped,p->skipped,p->late);
    if (p->dma_errors) printf(", %u DMA errors",p->dma_errors);
    printf("\n  decoded %u I, %u P, %u B; waiting %.0f%% (rows %.0f, texture %.0f, movie %.0f); "
           "%u KB read ahead\n",p->decoded[1],p->decoded[2],p->decoded[3],
           100.0*(p->waited[0]+p->waited[1]+p->waited[2])/wall,100.0*p->waited[0]/wall,
           100.0*p->waited[1]/wall,100.0*p->waited[2]/wall,
           (unsigned)((p->stream.in-p->stream.out) >> 10));
    if (p->sound.stream && p->sound.started) {
        uint32_t queued = afx_stream_queued(p->sound.stream);
        int64_t off = (int64_t)(timer_us_gettime64()-(p->sound.written-queued)*1000000/p->info.sample_rate-p->start);
        printf("  sound: %u ms ahead, %d ms off the picture, %u gaps\n",
               (unsigned)(queued*1000ull/p->info.sample_rate),(int)(off/1000),
               (unsigned)afx_stream_underruns(p->sound.stream));
    }
#ifdef DCM_PROFILE
    static const char *const name[DCM_STAGES] = {"bits","idct","motion","output","outside"};
    unsigned macroblocks = (p->decoded[1]+p->decoded[2]+p->decoded[3])*p->coded*(p->height/16);
    printf("  cpu:");
    for (unsigned i = 0; i < DCM_STAGES; ++i) printf(" %s %.0f%%",name[i],dcm_profile[i]/2.0/wall);
    printf("\n  a macroblock: cycles");
    for (unsigned i = 0; i < DCM_STAGES; ++i)
        printf(" %s %u",name[i],macroblocks ? (unsigned)(dcm_profile[i]/macroblocks) : 0);
    printf("; " COUNTED_NAME);
    for (unsigned i = 0; i < DCM_STAGES; ++i)
        printf(" %s %.1f",name[i],macroblocks ? (double)dcm_profile_counted[i]/macroblocks : 0);
    printf("\n");
    memset(dcm_profile,0,sizeof dcm_profile);
    memset(dcm_profile_counted,0,sizeof dcm_profile_counted);
#endif
    p->last = timer_us_gettime64();
    p->last_shown = shown;
    p->stats_at = shown+60;
    memset(p->decoded,0,sizeof p->decoded);
    memset(p->waited,0,sizeof p->waited);
}

/* The decoder's output */
static int begin(void *user, unsigned type) {
    player_t *p = user;
    release_sq(p);
    uint64_t now = timer_us_gettime64();
    if (type == 3 && p->start && now+p->b_time > due(p,p->pictures)+5000) {
        ++p->pictures;
        ++p->dropped;
        return -1;
    }
    /* A free texture; when they're all decoded and waiting, rendering frees them */
    int t;
    for (;; thd_pass()) {
        for (t = 0; t < TEXTURES && p->used[t]; ++t) {}
        if (t < TEXTURES) break;
        sound_start(p);
        if (timer_us_gettime64() > now+3000000) { printf("no texture came free\n"); p->stop = 1; return -1; }
    }
    p->waited[WAIT_TEXTURE] += timer_us_gettime64()-now;
    ++p->decoded[type];
    p->converted[t] = 0;
    p->used[t] = 1;
    p->filling = t;
    if (type == 3) { p->b_slot = t; p->b_start = timer_us_gettime64(); }
    return t;
}
/* 384 bytes from s (8-byte aligned) through the store queues to d on, 12 bursts (the
 * address's bit 5 taking the two queues in turn): where the next go. Volatile for the queues. */
static __attribute__((noinline)) uint32_t *sq_send(uint32_t *d, const uint8_t *s) {
    unsigned n = 12; /* a loop: the instruction cache has the decoder's in it */
    __asm__ volatile("fschg\n"
                     "1:\n\t"
                     "fmov.d @%[s]+,dr0\n\t" "fmov.d @%[s]+,dr2\n\t"
                     "fmov.d @%[s]+,dr4\n\t" "fmov.d @%[s]+,dr6\n\t"
                     "add #32,%[d]\n\t"
                     "fmov.d dr6,@-%[d]\n\t" "fmov.d dr4,@-%[d]\n\t"
                     "fmov.d dr2,@-%[d]\n\t" "fmov.d dr0,@-%[d]\n\t"
                     "pref @%[d]\n\t" "add #32,%[d]\n\t"
                     "dt %[n]\n\t" "bf 1b\n\t"
                     "fschg\n"
                     : [s] "+r" (s), [d] "+r" (d), [n] "+r" (n)
                     : "m" (*(const uint8_t (*)[384])s)
                     : "t", "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7");
    return d;
}
/* Black, for each column past the picture */
static const uint8_t black[384] __attribute__((aligned(32))) = {
    [0 ... 127] = 0x80, [128 ... 383] = 0x10
};
/* A row's first: a slot for it in RAM, once the DMA's taken one */
static void next_row(player_t *p, unsigned y) {
    if (p->produced-p->consumed >= ROWS) {
        uint64_t start = timer_us_gettime64(), now = start;
        while (p->produced-p->consumed >= ROWS && now < start+500000) {
            thd_pass();
            now = timer_us_gettime64();
        }
        p->waited[WAIT_RING] += now-start;
        if (p->produced-p->consumed >= ROWS) {
            printf("the YUV converter stopped: %lu macroblocks of texture %d\n",
                   (unsigned long)(PVR_GET(PVR_YUV_STAT) & 0x1fff),p->converting);
            p->stop = 1;
        }
    }
    unsigned at = p->produced%ROWS;
    p->first[at] = y ? -1 : p->filling;
    p->dst = p->rows+at*p->row_bytes;
}
/* A row's last: it's the DMA's */
static void end_row(player_t *p) {
    for (unsigned c = p->coded; c < p->columns; ++c) {
        p->sq = sq_send(p->sq,black);
        p->dst += 384;
    }
    release_sq(p);
    irq_mask_t mask = irq_disable();
    ++p->produced;
    feed(p);
    irq_restore(mask);
}
static void macroblock(void *user, const uint8_t *data, unsigned x, unsigned y) {
    player_t *p = user;
    if (!x) next_row(p,y);
    if (!p->sq) p->sq = sq_lock(p->dst);
    p->sq = sq_send(p->sq,data);
    p->dst += 384;
    if (x == p->coded-1) end_row(p);
}
static void slice(void *user) { sound_start(user); }
static int show(void *user, int slot) {
    player_t *p = user;
    release_sq(p);
    uint64_t now = timer_us_gettime64();
    if (!p->start) p->start = p->last = now+PREROLL;
    if (slot == p->b_slot) {
        p->b_time = (p->b_time*7+(now-p->b_start))/8;
        p->b_slot = -1;
    }
    sound_sync(p);
    p->due[slot] = due(p,p->pictures++);
    irq_mask_t mask = irq_disable();
    p->queue[p->tail%TEXTURES] = slot;
    ++p->tail;
    present(p);
    irq_restore(mask);
    if (p->options.log && p->shown >= p->stats_at) stats(p);
    return stop_asked(p) || p->stop ? -1 : 0;
}

/* The reader: whenever a chunk's room in the ring, it's read */
static void *read_ahead(void *param) {
    stream_t *s = param;
    while (!s->quit) {
        size_t at = s->in%RING, n = s->chunk < RING-at ? s->chunk : RING-at;
        if (s->in-s->out+n > RING) { thd_sleep(10); continue; }
        if (s->by_dcload) mutex_lock(&s->bus);
        ssize_t got = fs_read(s->file,s->ring+at,n);
        if (s->by_dcload) mutex_unlock(&s->bus);
        if (got <= 0) break;
        s->in += got;
    }
    s->end = 1;
    return NULL;
}
/* Waits for n more bytes of the movie: where they start (n up to 32 are in one piece), or NULL
 * when it ends first */
static const uint8_t *movie(player_t *p, size_t n) {
    stream_t *s = &p->stream;
    if (s->in-s->out < n) {
        release_sq(p);
        uint64_t start = timer_us_gettime64();
        while (s->in-s->out < n && !s->end) {
            sound_start(p);
            sound_mute(p);
            thd_pass();
        }
        p->waited[WAIT_MOVIE] += timer_us_gettime64()-start;
        if (s->in-s->out < n) return NULL;
    }
    return s->ring+s->out%RING;
}
/* The packets, video to the decoder straight from the ring, sound to the chip: 0 at the end, 1 stopped (or a
 * decoding error), -1 the movie's cut short */
static int play(player_t *p, dcm_video_t *video) {
    stream_t *s = &p->stream;
    for (const uint8_t *header; !p->stop; ) {
        if (!(header = movie(p,DCM_PACKET_HEADER))) return -1;
        dcm_packet_t packet;
        int more = dcm_parse_packet(header,&packet);
        s->out += DCM_PACKET_HEADER;
        if (!more) return 0;
        for (size_t left = DCM_PADDED(packet.size), size = packet.size; left; ) {
            if (p->stop) return 1;
            if (!movie(p,1)) return -1;
            size_t at = s->out%RING, n = s->in-s->out;
            if (n > left) n = left;
            if (n > RING-at) n = RING-at;
            if (packet.kind == 1 && size) {
                size_t fed = n < size ? n : size;
                if (dcm_video_feed(video,s->ring+at,fed,0)) return 1;
                size -= fed;
            } else if (packet.kind == 2 && p->sound.stream && packet.size <= SOUND_PACKET) {
                size_t had = DCM_PADDED(packet.size)-left;
                memcpy(p->sound.data+had,s->ring+at,n);
                if (n == left) sound_write(p,packet.size);
            }
            s->out += n;
            left -= n;
        }
    }
    return 1;
}

/* The movie open, and the video chip ours */
static int run(player_t *p, const char *path) {
    stream_t *s = &p->stream;
    if (!(s->ring = memalign(32,RING)) || !(s->thread = thd_create(false,read_ahead,s))) {
        printf("%s: out of memory\n",path);
        return DCM_PLAY_ERROR;
    }
    /* The ring filled first */
    uint64_t start = timer_us_gettime64();
    while (!s->end && s->in+s->chunk <= RING) thd_sleep(10);
    double took = (timer_us_gettime64()-start)/1e6;
    if (p->options.log)
        printf("%s: %u KB read ahead in %.1f s, %.0f KB a second\n",path,(unsigned)(s->in >> 10),
               took,s->in/1024/took);
    const uint8_t *header = movie(p,DCM_HEADER);
    if (!header || dcm_parse_header(header,&p->info)) {
        printf("%s: not a .dcm\n",path);
        return DCM_PLAY_ERROR;
    }
    static const dcm_output_t output = {begin,macroblock,slice,show};
    dcm_video_t *video = dcm_video_create(&output,p);
    if (!video || setup(p)) {
        printf("%s: too big (640x480 at most), or not enough memory\n",path);
        dcm_video_destroy(video);
        return DCM_PLAY_ERROR;
    }
    s->out = DCM_HEADER;
    if (p->options.log)
        printf("%ux%u, %u/%u fps%s\n",(unsigned)p->info.width,(unsigned)p->info.height,
               (unsigned)p->info.fps_num,(unsigned)p->info.fps_den,p->info.progressive ? ", progressive" : "");
    if (s->by_dcload) mutex_lock(&s->bus);
    sound_setup(p);
    if (s->by_dcload) mutex_unlock(&s->bus);
    if (p->options.log && p->sound.stream)
        printf("sound: %u Hz, %u channels\n",(unsigned)p->info.sample_rate,(unsigned)p->info.channels);
    int status = play(p,video);
    if (!status) dcm_video_feed(video,NULL,0,1);
    release_sq(p);
    /* The rest shown; then the converter's done (or never will be, the movie cut short) */
    uint64_t timeout = timer_us_gettime64()+3000000;
    while (!p->stop && (p->head != p->tail || p->rendering >= 0 || p->ready) &&
           timer_us_gettime64() < timeout) { sound_start(p); thd_pass(); }
    if (p->sound.stream) afx_stream_close(p->sound.stream);
    p->sound.stream = NULL;
    for (timeout = timer_us_gettime64()+200000;
         (p->feeding || p->converting >= 0) && timer_us_gettime64() < timeout; ) thd_pass();
    int result = p->stopped ? DCM_PLAY_STOPPED : DCM_PLAY_ENDED;
    if (!p->stopped && (status || p->stop || dcm_video_error(video))) {
        const char *error = dcm_video_error(video);
        printf("%s: %s\n",path,status < 0 ? "cut short" : error ? error : "stopped");
        result = DCM_PLAY_ERROR;
    }
    if (p->options.log)
        printf("%u shown, %u B dropped, %u skipped, %u late\n",p->shown,p->dropped,p->skipped,p->late);
    vblank_handler_remove(p->vblank);
    asic_evt_disable(ASIC_EVT_PVR_YUV_DONE,ASIC_IRQ_DEFAULT);
    asic_evt_remove_handler(ASIC_EVT_PVR_YUV_DONE);
    dcm_video_destroy(video);
    return result;
}

static int play_once(const char *path, const dcm_play_options_t *options) {
    static player_t player;
    player_t *p = &player;
    stream_t *s = &p->stream;
    memset(p,0,sizeof *p);
    if (options) p->options = *options;
    pvr_stats_t running;
    if (!pvr_get_stats(&running)) {
        printf("%s: the PVR's in use: pvr_shutdown first\n",path);
        return DCM_PLAY_ERROR;
    }
    if ((s->file = fs_open(path,O_RDONLY)) == FILEHND_INVALID) {
        printf("%s: can't be opened\n",path);
        return DCM_PLAY_ERROR;
    }
    s->by_dcload = !strncmp(path,"/pc/",4);
    s->chunk = s->by_dcload ? CHUNK_PC : CHUNK_CD;
    vid_mode_t mode = *vid_mode;
    if (vid_check_cable() == CT_VGA && (mode.flags & VID_LINEDOUBLE)) mode.scanlines /= 2; /* doubled as it's set */
    vid_set_mode(DM_640x480,PM_RGB888P); /* 24-bit: no 565 banding */
    /* The opaque list only, small bins and vertex buffers: most of the video RAM's textures */
    static const pvr_init_params_t params = {
        {PVR_BINSIZE_8,PVR_BINSIZE_0,PVR_BINSIZE_0,PVR_BINSIZE_0,PVR_BINSIZE_0},VERTEX_BUFFER,
        0,0,0,0,0
    };
    int result = DCM_PLAY_ERROR;
    if (pvr_init(&params)) printf("%s: the PVR doesn't start\n",path);
    else {
        mutex_init(&s->bus,MUTEX_TYPE_NORMAL);
        /* The decoder's references are in RAM's mirror at +32M: with OIX they get half the
         * operand cache, the rest the other */
        dcache_toggle_ocindex(true);
#ifdef DCM_PROFILE
        perf_cntr_start(PRFC1,COUNTED,PMCR_COUNT_CPU_CYCLES);
#endif
        result = run(p,path);
        s->quit = 1;
        if (s->thread) thd_join(s->thread,NULL);
        if (p->info.audio_codec == 2) afx_shutdown();
        free(p->sound.data);
        free(s->ring);
        dcache_toggle_ocindex(false);
        for (unsigned i = 0; i < TEXTURES; ++i) if (p->texture[i]) pvr_mem_free(p->texture[i]);
        pvr_shutdown();
        free(p->rows);
        mutex_destroy(&s->bus);
    }
    vid_set_mode_ex(&mode);
    fs_close(s->file);
    return result;
}

int dcm_play(const char *path, const dcm_play_options_t *options) {
    int result;
    do result = play_once(path,options);
    while (options && options->loop && result == DCM_PLAY_ENDED);
    return result;
}
#endif
