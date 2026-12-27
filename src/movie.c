/* A .dcm's pictures as whole planes, and its sound as 16-bit samples: for a PC, or anything
 * else that isn't the Dreamcast (whose player sends both to the hardware as they are) */
#include "dreampeg.h"
#include <stdlib.h>
#include <string.h>

/* One being decoded, one held back for the B pictures before it, one handed out, and those of
 * a packet that finishes more than one */
enum { PICTURES = 8 };
typedef struct { int value, step; } adpcm_t;
struct dcm_movie {
    FILE *file;
    dcm_info_t info;
    dcm_video_t *video;
    unsigned columns, rows;   /* macroblocks */
    uint8_t *picture[PICTURES];
    int used[PICTURES];
    int slot;                 /* being decoded */
    int queue[PICTURES];      /* done, in display order */
    unsigned queued;
    int out;                  /* handed out, or -1 */
    unsigned shown;
    uint8_t *data;
    size_t capacity;
    int ended;
    adpcm_t adpcm[2];
    int16_t *samples;
    unsigned sample_capacity;
    uint64_t sample;
    const char *error;
};

static int begin(void *user, unsigned type) {
    dcm_movie_t *m = user;
    (void)type;
    for (int i = 0; i < PICTURES; ++i)
        if (!m->used[i]) { m->used[i] = 1; return m->slot = i; }
    return m->slot = -1;
}
static void macroblock(void *user, const uint8_t *data, unsigned x, unsigned y) {
    dcm_movie_t *m = user;
    if (x >= m->columns || y >= m->rows) return;
    unsigned stride = m->columns*16;
    uint8_t *luma = m->picture[m->slot]+(size_t)y*16*stride+x*16;
    uint8_t *cb = m->picture[m->slot]+(size_t)stride*m->rows*16+(size_t)y*8*(stride/2)+x*8;
    uint8_t *cr = cb+(size_t)stride*m->rows*4;
    for (unsigned r = 0; r < 16; ++r) {
        const uint8_t *left = data+128+(r >> 3)*128+(r & 7)*8;
        memcpy(luma+r*stride,left,8);
        memcpy(luma+r*stride+8,left+64,8);
    }
    for (unsigned r = 0; r < 8; ++r) {
        memcpy(cb+r*(stride/2),data+r*8,8);
        memcpy(cr+r*(stride/2),data+64+r*8,8);
    }
}
static void slice(void *user) { (void)user; }
static int show(void *user, int slot) {
    dcm_movie_t *m = user;
    m->queue[m->queued++] = slot;
    return 0;
}

dcm_movie_t *dcm_movie_open(const char *path, dcm_info_t *info) {
    static const dcm_output_t output = {begin,macroblock,slice,show};
    dcm_movie_t *m = calloc(1,sizeof *m);
    if (!m) return NULL;
    m->out = m->slot = -1;
    m->adpcm[0].step = m->adpcm[1].step = 127;
    /* MPEG-1's sizes are 12 bits */
    if (!(m->file = fopen(path,"rb")) || dcm_read_header(m->file,&m->info) ||
        !m->info.width || m->info.width > 4095 || !m->info.height || m->info.height > 4095 ||
        !m->info.fps_num || !m->info.fps_den || !(m->video = dcm_video_create(&output,m))) goto fail;
    m->columns = (m->info.width+15)/16; m->rows = (m->info.height+15)/16;
    for (int i = 0; i < PICTURES; ++i)
        if (!(m->picture[i] = calloc((size_t)m->columns*m->rows,384))) goto fail;
    if (info) *info = m->info;
    return m;
fail:
    dcm_movie_close(m);
    return NULL;
}

/* The sound chip's 4-bit ADPCM: the same bytes of each channel, one after the other, a byte's
 * low nibble first */
static int decode_sound(dcm_movie_t *m, size_t size) {
    static const int scale[8] = {230,230,230,230,307,409,512,614};
    unsigned channels = m->info.channels, count = (unsigned)(size/channels*2);
    if (count > m->sample_capacity) {
        int16_t *grown = realloc(m->samples,(size_t)count*channels*sizeof *grown);
        if (!grown) return -1;
        m->samples = grown; m->sample_capacity = count;
    }
    for (unsigned c = 0; c < channels; ++c) {
        adpcm_t s = m->adpcm[c];
        const uint8_t *in = m->data+c*(size/channels);
        for (unsigned i = 0; i < count; ++i) {
            int nibble = in[i/2] >> (i & 1)*4 & 15, d = s.step*((nibble & 7)*2+1) >> 3;
            if (d > 32767) d = 32767;
            s.value += nibble & 8 ? -d : d;
            s.value = s.value > 32767 ? 32767 : s.value < -32768 ? -32768 : s.value;
            s.step = s.step*scale[nibble & 7] >> 8;
            s.step = s.step < 127 ? 127 : s.step > 24576 ? 24576 : s.step;
            m->samples[i*channels+c] = (int16_t)s.value;
        }
        m->adpcm[c] = s;
    }
    return (int)count;
}

int dcm_movie_next(dcm_movie_t *m, dcm_frame_t *f) {
    memset(f,0,sizeof *f);
    if (m->out >= 0) { m->used[m->out] = 0; m->out = -1; }
    for (;;) {
        if (m->queued) {
            m->out = m->queue[0];
            memmove(m->queue,m->queue+1,--m->queued*sizeof *m->queue);
            unsigned stride = m->columns*16;
            f->time = (double)m->shown++*m->info.fps_den/m->info.fps_num;
            f->plane[0] = m->picture[m->out];
            f->plane[1] = f->plane[0]+(size_t)stride*m->rows*16;
            f->plane[2] = f->plane[1]+(size_t)stride*m->rows*4;
            f->stride[0] = stride; f->stride[1] = f->stride[2] = stride/2;
            return DCM_VIDEO;
        }
        if (m->error) return -1;
        if (m->ended) return DCM_END;
        dcm_packet_t packet;
        int got = dcm_read_packet(m->file,&packet,&m->data,&m->capacity);
        if (got < 0) { m->error = "the file's cut short"; continue; }
        if (!got || packet.kind == 1) {
            m->ended = !got;
            if (dcm_video_feed(m->video,got ? m->data : NULL,got ? packet.size : 0,!got))
                m->error = dcm_video_error(m->video);
        } else if (packet.kind == 2 && m->info.audio_codec == 2 && m->info.sample_rate &&
                   m->info.channels >= 1 && m->info.channels <= 2) {
            int count = decode_sound(m,packet.size);
            if (count < 0) { m->error = "out of memory"; continue; }
            f->time = (double)m->sample/m->info.sample_rate;
            f->samples = m->samples; f->count = (unsigned)count;
            m->sample += (unsigned)count;
            return DCM_AUDIO;
        }
    }
}
const char *dcm_movie_error(const dcm_movie_t *m) { return m->error; }
void dcm_movie_close(dcm_movie_t *m) {
    if (!m) return;
    if (m->file) fclose(m->file);
    dcm_video_destroy(m->video);
    for (int i = 0; i < PICTURES; ++i) free(m->picture[i]);
    free(m->data); free(m->samples); free(m);
}
