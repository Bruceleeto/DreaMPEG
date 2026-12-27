/* dcm-encode output.m1v [options] < video.y4m: MPEG-1 video that's quick to decode on a Dreamcast.
 * dcm_pack.py runs it. Options:
 *   --rate N    bits a second (2000000)
 *   --cost X    how much a decoding cycle counts against quality: 0 not at all (0.4)
 *   --budget X  the part of the Dreamcast's CPU to stay within (1.1: the cycles are from a
 *               profiling build, the normal one takes about 0.8 of them), 0 for no limit
 *   --gop N     pictures from one I to the next, at most (15)
 *   --threads N
 *   --stats F   writes each picture's bits and cycles to F, and
 *   --plan F    plans the movie from them, a run over the same video before: twice as long, but
 *               the bits go where they're needed
 *   --recon F   what a decoder should make of it, as Y4M
 *
 * It's ordinary MPEG-1, but each choice (vectors, one prediction or two, which coefficients) is
 * by distortion + lambda (bits + cost cycles/100), the cycles being what src/video.c takes on the
 * console, and a scene that would take more than the CPU has gets a higher cost and quantiser.
 * The references are made with video.c's own rounding, so there nothing drifts. */
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../src/mpeg1_tables.h"

/* video.c's cycles, fitted to profile logs from a console (640x360, 16 stretches of 60 pictures:
 * motion within 2%, bits and the IDCT 6%). Vectors' by half (bit 0 across, 1 down). */
static const int luma_cycles[4] = {0,1460,1215,2400}, chroma_cycles[4] = {0,730,610,1200};
enum { PREDICT = 1440, SECOND = 810, BIT = 21, BLOCK = 1500, DC_BLOCK = 500, MACROBLOCK = 1430,
       CPU = 200000000 };
enum { I = 1, P = 2, B = 3 };
enum { FORWARD = 8, BACKWARD = 4, CODED = 2, INTRA = 1 }; /* a macroblock's type, as the tables' */
enum { B_PICTURES = 2, MAX_F = 4, QUEUE = B_PICTURES+2 };
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define INLINE static inline __attribute__((always_inline))

typedef struct { int x, y; } mv_t; /* half pels */
typedef struct { uint8_t *plane[3], *small; } frame_t; /* small: luma's 4x4 averages */
typedef struct { uint8_t *data; size_t size; uint64_t bits; unsigned count; } writer_t;
typedef struct { mv_t v[2]; int cost[3]; int sad; mv_t both[2]; } motion_t; /* cost: forward, backward, both */

static const uint8_t zigzag[64] = {
     0, 1, 8,16, 9, 2, 3,10,17,24,32,25,18,11, 4, 5,
    12,19,26,33,40,48,41,34,27,20,13, 6, 7,14,21,28,
    35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,
    58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63
};
static const uint8_t intra_quant[64] = {
     8,16,19,22,26,27,29,34,16,16,22,24,27,29,34,37,
    19,22,26,27,29,34,34,38,22,22,26,27,29,34,37,40,
    22,26,27,29,32,35,40,48,26,27,29,32,35,40,48,58,
    26,27,29,34,38,46,56,69,27,29,35,38,46,56,69,83
};
static struct { unsigned code, bits; } ac[64][256], address[34], types[4][32], pattern[64],
                                       motion[33], dc_size[2][12];
static float basis[8][8], turned[8][8];

/* The options, the size, and the picture being encoded */
static double rate = 2e6, cost = 0.4, budget = 1.1, fps;
static int gop = 15, width, height, fps_num, fps_den, mbw, mbh, W, H;
static int type, f_code[2];
static double quant;      /* its quantiser, in between ones by row */
static double strength;   /* the cost, as it is now */
static double lambda_sad; /* the motion search's: a bit in absolute difference */
static const frame_t *source, *reference[2]; /* forward, backward */
static frame_t *made;
static motion_t *vectors;
static mv_t *before[4][2]; /* the vectors of the last picture of each type */
static writer_t *rows;
static double *row_cycles, *row_motion, *row_error;

static void die(const char *what) { fprintf(stderr,"dcm-encode: %s\n",what); exit(1); }
static void *allocate(size_t size) {
    void *p = calloc(1,size);
    if (!p) die("out of memory");
    return p;
}

/* Rows of macroblocks are independent (each its own slice), so the threads take them in turn */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t start, done;
    void (*work)(int row);
    atomic_int next;
    int round, busy, threads;
} pool = {.lock = PTHREAD_MUTEX_INITIALIZER, .start = PTHREAD_COND_INITIALIZER, .done = PTHREAD_COND_INITIALIZER};
static void take_rows(void) {
    for (int row; (row = atomic_fetch_add(&pool.next,1)) < mbh;) pool.work(row);
}
static void *worker(void *unused) {
    for (int round = 0;;) {
        pthread_mutex_lock(&pool.lock);
        while (pool.round == round) pthread_cond_wait(&pool.start,&pool.lock);
        round = pool.round;
        pthread_mutex_unlock(&pool.lock);
        take_rows();
        pthread_mutex_lock(&pool.lock);
        if (!--pool.busy) pthread_cond_signal(&pool.done);
        pthread_mutex_unlock(&pool.lock);
    }
    return unused;
}
static void each_row(void (*work)(int row)) {
    pthread_mutex_lock(&pool.lock);
    pool.work = work; pool.next = 0; pool.busy = pool.threads-1; ++pool.round;
    pthread_cond_broadcast(&pool.start);
    pthread_mutex_unlock(&pool.lock);
    take_rows();
    pthread_mutex_lock(&pool.lock);
    while (pool.busy) pthread_cond_wait(&pool.done,&pool.lock);
    pthread_mutex_unlock(&pool.lock);
}

static void put(writer_t *w, unsigned code, unsigned bits) { /* up to 24 */
    w->bits = w->bits << bits | code;
    for (w->count += bits; w->count >= 8; w->count -= 8) w->data[w->size++] = (uint8_t)(w->bits >> (w->count-8));
}
static void align(writer_t *w) { if (w->count) put(w,0,8-w->count); }
static void start_code(writer_t *w, unsigned code) { align(w); put(w,0,16); put(w,1,8); put(w,code,8); }

static void tables(void) {
#define EACH(c, table) for (const vlc_code *c = table; c < table+sizeof table/sizeof *table; ++c)
    for (int run = 0; run < 64; ++run)
        for (int level = 1; level < 256; ++level) ac[run][level].bits = level < 128 ? 20 : 28; /* escaped */
    EACH(c,ac_codes) {
        if (c->value == 0xffff) continue;
        int run = c->value >> 8, level = c->value & 255;
        if (c->bits == 1) { ac[0][1].code = 3; ac[0][1].bits = 3; } /* 11 and the sign */
        else { ac[run][level].code = c->code; ac[run][level].bits = c->bits+1u; }
    }
    EACH(c,address_codes) if (c->value < 34) address[c->value].code = c->code, address[c->value].bits = c->bits;
    EACH(c,p_type_codes) types[P][c->value].code = c->code, types[P][c->value].bits = c->bits;
    EACH(c,b_type_codes) types[B][c->value].code = c->code, types[B][c->value].bits = c->bits;
    types[I][INTRA].code = 1; types[I][INTRA].bits = 1;
    EACH(c,pattern_codes) pattern[c->value].code = c->code, pattern[c->value].bits = c->bits;
    EACH(c,motion_codes) motion[c->value+16].code = c->code, motion[c->value+16].bits = c->bits;
    EACH(c,dc_luma_codes) dc_size[0][c->value].code = c->code, dc_size[0][c->value].bits = c->bits;
    EACH(c,dc_chroma_codes) dc_size[1][c->value].code = c->code, dc_size[1][c->value].bits = c->bits;
    for (int u = 0; u < 8; ++u)
        for (int x = 0; x < 8; ++x)
            basis[u][x] = turned[x][u] = (float)((u ? 0.5 : sqrt(0.125))*cos((2*x+1)*u*M_PI/16));
}

/* The DCT and back: out = a in b */
INLINE void turn(float out[8][8], const float a[8][8], const float in[8][8], const float b[8][8]) {
    float t[8][8] = {{0}}, o[8][8] = {{0}};
    for (int i = 0; i < 8; ++i)
        for (int k = 0; k < 8; ++k)
            for (int j = 0; j < 8; ++j) t[i][j] += a[i][k]*in[k][j];
    for (int i = 0; i < 8; ++i)
        for (int k = 0; k < 8; ++k)
            for (int j = 0; j < 8; ++j) o[i][j] += t[i][k]*b[k][j];
    memcpy(out,o,sizeof o);
}

INLINE int sad(const uint8_t *a, int as, const uint8_t *b, int bs, int n) {
    int sum = 0;
    for (int y = 0; y < n; ++y, a += as, b += bs)
        for (int x = 0; x < n; ++x) sum += abs(a[x]-b[x]);
    return sum;
}
/* An n x n prediction from s, half pel across (half bit 0) and down (1), rounding as video.c */
INLINE void predict_plane(uint8_t *d, int ds, const uint8_t *s, int ss, int n, int half) {
    if (!half) { for (int y = 0; y < n; ++y) memcpy(d+y*ds,s+y*ss,(size_t)n); return; }
    if (half < 3) {
        const uint8_t *t = s+(half == 1 ? 1 : ss);
        for (int y = 0; y < n; ++y, d += ds, s += ss, t += ss)
            for (int x = 0; x < n; ++x) d[x] = (uint8_t)((s[x]+t[x]+1) >> 1);
        return;
    }
    uint8_t t[17][16];
    for (int y = 0; y <= n; ++y, s += ss)
        for (int x = 0; x < n; ++x) t[y][x] = (uint8_t)((s[x]+s[x+1]) >> 1);
    for (int y = 0; y < n; ++y, d += ds)
        for (int x = 0; x < n; ++x) d[x] = (uint8_t)((t[y][x]+t[y+1][x]+1) >> 1);
}
#define HALF(v) (((v).x & 1) | ((v).y & 1) << 1)
static void predict_luma(uint8_t *d, const frame_t *f, int mx, int my, mv_t v) {
    predict_plane(d,16,f->plane[0]+(my*16+(v.y >> 1))*W+mx*16+(v.x >> 1),W,16,HALF(v));
}
static mv_t halved(mv_t v) { return (mv_t){v.x/2,v.y/2}; }
/* A macroblock: luma 16x16, then chroma 8x8 twice (each in rows of 16) */
typedef struct { uint8_t luma[256], chroma[128]; } __attribute__((aligned(32))) pixels_t;
static void average(uint8_t *d, const uint8_t *s, int n) {
    for (int i = 0; i < n; ++i) d[i] = (uint8_t)((d[i]+s[i]+1) >> 1);
}
static void predict_from(pixels_t *p, const frame_t *f, int mx, int my, mv_t v) {
    predict_luma(p->luma,f,mx,my,v);
    mv_t c = halved(v);
    for (int i = 0; i < 2; ++i)
        predict_plane(p->chroma+i*8,16,f->plane[1+i]+(my*8+(c.y >> 1))*(W/2)+mx*8+(c.x >> 1),W/2,8,HALF(c));
}
static void predict(pixels_t *p, int mode, const mv_t *v, int mx, int my) {
    if (mode & FORWARD) predict_from(p,reference[0],mx,my,v[0]);
    if (mode & BACKWARD) {
        pixels_t second;
        predict_from(mode & FORWARD ? &second : p,reference[1],mx,my,v[1]);
        if (mode & FORWARD) average(p->luma,second.luma,384);
    }
}
static int vector_cycles(mv_t v) { return luma_cycles[HALF(v)]+chroma_cycles[HALF(halved(v))]; }

/* One component coded, for f_code f */
static int wrap(int d, int f) {
    int range = 16 << f; /* 32 << (f-1) */
    return d < -range/2 ? d+range : d >= range/2 ? d-range : d;
}
static unsigned component_bits(int d, int f) {
    d = wrap(d,f);
    return d ? motion[16+((abs(d)-1) >> (f-1))+1].bits+(unsigned)f-1 : 1;
}
static void put_component(writer_t *w, int d, int f) {
    d = wrap(d,f);
    int code = d ? ((abs(d)-1) >> (f-1))+1 : 0;
    put(w,motion[16+(d < 0 ? -code : code)].code,motion[16+(d < 0 ? -code : code)].bits);
    if (code && f > 1) put(w,(unsigned)(abs(d)-1) & ((1u << (f-1))-1),(unsigned)f-1);
}
static unsigned vector_bits(mv_t v, mv_t from, int f) {
    return component_bits(v.x-from.x,f)+component_bits(v.y-from.y,f);
}
static int in_range(mv_t v, int f) {
    int r = 8 << f;
    return v.x >= -r && v.x < r && v.y >= -r && v.y < r;
}

/* The motion search */
typedef struct { const frame_t *ref; const uint8_t *s; int mx, my, x0, x1, y0, y1; mv_t from; } search_t;
static double vector_cost(mv_t v, mv_t from) {
    return lambda_sad*(vector_bits(v,from,MAX_F)+strength*vector_cycles(v)/100);
}
static int try_vector(const search_t *s, mv_t v, mv_t *best, int least) {
    if (v.x < s->x0 || v.x > s->x1 || v.y < s->y0 || v.y > s->y1) return least;
    int cost = (int)vector_cost(v,s->from);
    if (cost >= least) return least;
    const uint8_t *p = s->ref->plane[0]+(s->my*16+(v.y >> 1))*W+s->mx*16+(v.x >> 1);
    uint8_t t[256];
    if (HALF(v)) { predict_plane(t,16,p,W,16,HALF(v)); cost += sad(s->s,W,t,16,16); }
    else cost += sad(s->s,W,p,W,16);
    if (cost < least) { *best = v; return cost; }
    return least;
}
static int search(const frame_t *ref, int mx, int my, int direction, mv_t from, mv_t *found) {
    search_t s = {ref,source->plane[0]+(my*W+mx)*16,mx,my,-mx*32,(W-16-mx*16)*2,-my*32,(H-16-my*16)*2,from};
    int limit = 8 << MAX_F;
    s.x0 = MAX(s.x0,-limit); s.y0 = MAX(s.y0,-limit); s.x1 = MIN(s.x1,limit-2); s.y1 = MIN(s.y1,limit-2);
    mv_t best = {0,0};
    int least = try_vector(&s,best,&best,1 << 30);
    /* The one to the left's, and the last picture's around here */
    const mv_t *old = before[type][direction];
    mv_t guess[5] = {from,old[my*mbw+mx],old[my*mbw+MIN(mx+1,mbw-1)],old[MIN(my+1,mbh-1)*mbw+mx],old[MAX(my-1,0)*mbw+mx]};
    for (int i = 0; i < 5; ++i) least = try_vector(&s,(mv_t){guess[i].x & ~1,guess[i].y & ~1},&best,least);
    /* All of the 4x4 averages' within reach, by 32x32 around it */
    int w = W/4, h = H/4, bx = MIN(MAX(mx*4-2,0),w-8), by = MIN(MAX(my*4-2,0),h-8), reach = 15;
    const uint8_t *a = source->small+by*w+bx;
    int low = 1 << 30, cx = 0, cy = 0;
    for (int y = MAX(-reach,-by); y <= MIN(reach,h-8-by); ++y)
        for (int x = MAX(-reach,-bx); x <= MIN(reach,w-8-bx); ++x) {
            int d = sad(a,w,ref->small+(by+y)*w+bx+x,w,8)+abs(x)+abs(y);
            if (d < low) { low = d; cx = x; cy = y; }
        }
    least = try_vector(&s,(mv_t){cx*8,cy*8},&best,least);
    for (int step = 8; step >= 2; step /= 2) /* in from there, then by halves */
        for (int moved = 1, n = 0; moved && n < 16; ++n) {
            mv_t c = best;
            least = try_vector(&s,(mv_t){c.x-step,c.y},&best,least);
            least = try_vector(&s,(mv_t){c.x+step,c.y},&best,least);
            least = try_vector(&s,(mv_t){c.x,c.y-step},&best,least);
            least = try_vector(&s,(mv_t){c.x,c.y+step},&best,least);
            moved = best.x != c.x || best.y != c.y;
        }
    mv_t c = best;
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x)
            if (x || y) least = try_vector(&s,(mv_t){c.x+x,c.y+y},&best,least);
    *found = best;
    return least;
}
static int inside(mv_t v, int mx, int my) {
    return v.x >= -mx*32 && v.y >= -my*32 && v.x <= (W-16-mx*16)*2 && v.y <= (H-16-my*16)*2 &&
           in_range(v,MAX_F);
}
/* Both ways: from each one's best, a step at a time */
static int search_both(int mx, int my, const mv_t *from, mv_t *v) {
    const uint8_t *s = source->plane[0]+(my*W+mx)*16;
    int least = 1 << 30;
    mv_t best[2] = {v[0],v[1]};
    for (int round = 0; round < 4; ++round) {
        mv_t c[2] = {best[0],best[1]};
        int moved = 0;
        for (int way = 0; way < 2; ++way) {
            uint8_t other[256], p[256];
            predict_luma(other,reference[!way],mx,my,c[!way]);
            double fixed = vector_cost(c[!way],from[!way])+lambda_sad*strength*SECOND/100;
            for (int i = 0; i < 9; ++i) {
                if (!i && (round || way)) continue;
                mv_t t = {c[way].x+(i ? (i-1+(i > 4))%3-1 : 0),c[way].y+(i ? (i-1+(i > 4))/3-1 : 0)};
                if (!inside(t,mx,my)) continue;
                predict_luma(p,reference[way],mx,my,t);
                average(p,other,256);
                int d = sad(s,W,p,16,16)+(int)(fixed+vector_cost(t,from[way]));
                if (d < least) { least = d; best[way] = t; best[!way] = c[!way]; moved = i > 0; }
            }
            c[0] = best[0]; c[1] = best[1];
        }
        if (!moved) break;
    }
    v[0] = best[0]; v[1] = best[1];
    return least;
}
/* How far a macroblock's luma is from flat */
static int deviation(const uint8_t *s) {
    int sum = 0, d = 0;
    for (int y = 0; y < 16; ++y) for (int x = 0; x < 16; ++x) sum += s[y*W+x];
    int mean = (sum+128) >> 8;
    for (int y = 0; y < 16; ++y) for (int x = 0; x < 16; ++x) d += abs(s[y*W+x]-mean);
    return d;
}
static void search_row(int my) {
    mv_t from[2] = {{0,0},{0,0}};
    for (int mx = 0; mx < mbw; ++mx) {
        motion_t *m = vectors+my*mbw+mx;
        m->sad = deviation(source->plane[0]+(my*W+mx)*16);
        if (type == I) continue;
        m->cost[0] = search(reference[0],mx,my,0,from[0],&m->v[0]);
        m->cost[1] = m->cost[2] = 1 << 30;
        if (type == B) {
            m->cost[1] = search(reference[1],mx,my,1,from[1],&m->v[1]);
            m->both[0] = m->v[0]; m->both[1] = m->v[1];
            m->cost[2] = search_both(mx,my,from,m->both);
        }
        from[0] = m->v[0]; from[1] = m->v[1];
        for (int i = 0; i < 3; ++i) m->sad = MIN(m->sad,m->cost[i]);
    }
}

/* A block's levels in scan order for the least distortion + lambda (bits + cost cycles): of each
 * coefficient's two nearest levels and 0, by the best way to each one so far. The gain over no
 * coefficients (negative; inter blocks without any aren't coded, 0). */
typedef struct { int16_t level[64]; int last; unsigned bits; } block_t; /* last: -1 none */
static double choose_levels(block_t *b, const float *f, const float *scale, int intra, double lambda) {
    struct { double cost; unsigned bits; int at, level, from; } node[65];
    double per_bit = lambda*(1+strength*BIT/100), full = lambda*strength*BLOCK/100;
    double one = lambda*strength*DC_BLOCK/100;
    int count = 1;
    node[0].cost = 0; node[0].bits = 0; node[0].at = intra ? 0 : -1; node[0].from = -1; node[0].level = 0;
    for (int i = intra; i < 64; ++i) {
        float a = fabsf(f[zigzag[i]]), s = scale[i];
        int high = intra ? (int)(a/s+0.5f) : (int)(a/s*0.5f); /* inter: (2 level+1) s */
        if (!high) continue;
        high = MIN(high,255);
        double best = 1e30;
        for (int level = high; level >= 1 && level >= high-1; --level) {
            float r = intra ? level*s : (2*level+1)*s;
            double gain = (double)a*a-(double)(a-r)*(a-r);
            for (int k = count-1; k >= 0; --k) {
                unsigned bits = !i && level == 1 ? 2 : ac[i-node[k].at-1][level].bits;
                double c = node[k].cost+per_bit*bits-gain;
                if (c < best) {
                    best = c;
                    node[count].cost = c; node[count].bits = node[k].bits+bits; node[count].at = i;
                    node[count].level = level; node[count].from = k;
                }
            }
        }
        ++count;
    }
    /* Where it ends */
    int end = intra ? 0 : -1;
    double least = intra ? per_bit*2+one : 0;
    for (int k = 1; k < count; ++k) {
        double c = node[k].cost+per_bit*2+(node[k].at ? full : one);
        if (c < least) { least = c; end = k; }
    }
    memset(b->level,0,sizeof b->level);
    b->last = end < 0 ? -1 : node[end].at;
    b->bits = end < 0 ? 0 : node[end].bits+2;
    for (int k = end; k > 0; k = node[k].from)
        b->level[node[k].at] = (int16_t)(f[zigzag[node[k].at]] < 0 ? -node[k].level : node[k].level);
    return least;
}
static void put_block(writer_t *w, const block_t *b, int intra) {
    int at = intra ? 0 : -1;
    for (int i = at+1; i <= b->last; ++i) {
        int level = b->level[i], size = abs(level), run = i-at-1;
        if (!level) continue;
        unsigned sign = level < 0;
        if (!i && size == 1) put(w,2|sign,2);
        else if (ac[run][size].code) put(w,ac[run][size].code << 1 | sign,ac[run][size].bits);
        else {
            put(w,1,6); put(w,(unsigned)run,6);
            if (size < 128) put(w,(unsigned)level & 255,8);
            else put(w,sign ? 128u << 8 | (unsigned)(level+256) : (unsigned)level,16);
        }
        at = i;
    }
    put(w,2,2);
}

/* A macroblock coded one way */
typedef struct {
    int mode;     /* its type */
    mv_t v[2];
    block_t block[6];
    int dc[6];
    int coded;    /* the blocks with coefficients, 32 >> i for i */
    double cost, cycles;
    pixels_t p;   /* the prediction */
} coded_t;
typedef struct { float intra[64], inter[64]; int q; double lambda; } scale_t;
/* Block i's pixels in a pixels_t and a frame */
static uint8_t *in_pixels(pixels_t *p, int i) {
    return i < 4 ? p->luma+(i >> 1)*128+(i & 1)*8 : p->chroma+(i-4)*8;
}
static uint8_t *in_frame(const frame_t *f, int mx, int my, int i, int *stride) {
    *stride = i < 4 ? W : W/2;
    return i < 4 ? f->plane[0]+(my*16+(i >> 1)*8)*W+mx*16+(i & 1)*8 : f->plane[i-3]+my*8*(W/2)+mx*8;
}
static void transform(float f[64], const uint8_t *s, int stride, const uint8_t *p) {
    float d[8][8];
    if (p) for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x) d[y][x] = (float)(s[y*stride+x]-p[y*16+x]);
    else for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x) d[y][x] = s[y*stride+x];
    turn((float (*)[8])f,basis,d,turned);
}
/* c's mode and vectors tried: its blocks and cost. last: a macroblock that can't be skipped. */
static void try_mode(coded_t *c, const scale_t *s, int mx, int my, const mv_t *from, const int *dc) {
    int intra = c->mode == INTRA;
    double distortion = 0, bits = 0;
    c->coded = 0; c->cycles = 0; c->cost = 0;
    if (!intra) {
        predict(&c->p,c->mode,c->v,mx,my);
        c->cycles = PREDICT+((c->mode & 12) == 12 ? SECOND : 0);
        for (int way = 0; way < 2; ++way)
            if (c->mode & FORWARD >> way) c->cycles += vector_cycles(c->v[way]);
    }
    int predictor[3] = {dc[0],dc[1],dc[2]};
    for (int i = 0; i < 6; ++i) {
        int stride;
        const uint8_t *pixels = in_frame(source,mx,my,i,&stride);
        float f[64] __attribute__((aligned(32)));
        transform(f,pixels,stride,intra ? NULL : in_pixels(&c->p,i));
        for (int k = 0; k < 64; ++k) distortion += f[k]*f[k];
        double gain = choose_levels(&c->block[i],f,intra ? s->intra : s->inter,intra,s->lambda);
        distortion += gain; /* its bits' and cycles' part with it */
        if (intra) {
            c->dc[i] = MIN(MAX((int)lrintf(f[0]/8),0),255);
            distortion += (f[0]-c->dc[i]*8.0)*(f[0]-c->dc[i]*8.0)-(double)f[0]*f[0];
            int *p = predictor+(i < 4 ? 0 : i-3), d = c->dc[i]-*p, size = 0;
            *p = c->dc[i];
            while (abs(d) >> size) ++size;
            bits += dc_size[i > 3][size].bits+(unsigned)size;
        }
        if (c->block[i].last >= 0) {
            c->coded |= 32 >> i;
            c->cycles += (c->block[i].last ? BLOCK : DC_BLOCK)+c->block[i].bits*BIT;
        }
    }
    int coded = c->mode | (c->coded && !intra ? CODED : 0), moves = 1;
    if (type == P && !intra && !c->v[0].x && !c->v[0].y && c->coded) { coded = CODED; moves = 0; }
    bits += 1+types[type][coded].bits+(coded & CODED ? pattern[c->coded].bits : 0);
    if (!intra && moves) for (int way = 0; way < 2; ++way)
        if (c->mode & FORWARD >> way) bits += vector_bits(c->v[way],from[way],f_code[way]);
    c->cycles += bits*BIT;
    double other = bits*BIT;
    if (!intra) other += PREDICT+((c->mode & 12) == 12 ? SECOND : 0);
    if (!intra) for (int way = 0; way < 2; ++way) if (c->mode & FORWARD >> way) other += vector_cycles(c->v[way]);
    c->cost = distortion+s->lambda*(bits+strength*other/100);
}
/* c, as video.c makes it, to the picture; how far off it is */
static double reconstruct(coded_t *c, const scale_t *s, int mx, int my) {
    double error = 0;
    int intra = c->mode == INTRA;
    for (int i = 0; i < 6; ++i) {
        int stride;
        uint8_t *d = in_frame(made,mx,my,i,&stride);
        const uint8_t *from = in_frame(source,mx,my,i,&stride), *p = in_pixels(&c->p,i);
        const block_t *b = &c->block[i];
        float f[8][8] = {{0}}, *flat = f[0];
        int flat_value = 0, only = b->last <= 0;
        if (b->last > 0 || (b->last == 0 && !intra))
            for (int k = intra; k <= b->last; ++k)
                if (b->level[k]) flat[zigzag[k]] = intra ? (float)b->level[k]*s->intra[k]
                                                         : (float)(2*b->level[k]+(b->level[k] < 0 ? -1 : 1))*s->inter[k];
        if (intra) flat[0] = (float)c->dc[i]*8;
        flat[0] += 8*(intra ? 0.5f : 1024.5f);
        if (only) flat_value = (int)(flat[0]*0.125f)-(intra ? 0 : 1024);
        else turn(f,turned,f,basis);
        for (int y = 0; y < 8; ++y)
            for (int x = 0; x < 8; ++x) {
                int v = (only ? flat_value : (int)f[y][x]-(intra ? 0 : 1024))+(intra ? 0 : p[y*16+x]);
                v = v < 0 ? 0 : v > 255 ? 255 : v;
                d[y*stride+x] = (uint8_t)v;
                v -= from[y*stride+x];
                if (i < 4) error += v*v;
            }
    }
    return error;
}
static int row_quant(int row) { return (int)floor(quant*(row+1)+1e-6)-(int)floor(quant*row+1e-6); }
static void encode_row(int my) {
    writer_t *w = rows+my;
    w->size = 0; w->bits = 0; w->count = 0;
    scale_t s = {.q = MIN(MAX(row_quant(my),1),31)};
    s.lambda = 0.85*s.q*s.q;
    for (int i = 0; i < 64; ++i) {
        s.intra[i] = (float)(s.q*intra_quant[zigzag[i]])/8;
        s.inter[i] = (float)s.q;
    }
    start_code(w,(unsigned)my+1);
    put(w,(unsigned)s.q,5); put(w,0,1);
    mv_t from[2] = {{0,0},{0,0}}, last_v[2] = {{0,0},{0,0}};
    int dc[3] = {128,128,128}, last_mode = 0, skipped = 0;
    double cycles = 0, motion_cycles = 0, error = 0;
    coded_t tried[2], *best = tried, *next = tried+1;
#define TRY(...) do { __VA_ARGS__; try_mode(next,&s,mx,my,from,dc); \
        if (next->cost < best->cost) { coded_t *t = best; best = next; next = t; } } while (0)
    for (int mx = 0; mx < mbw; ++mx) {
        const motion_t *m = vectors+my*mbw+mx;
        int must = !mx || mx == mbw-1, skip = 0;
        best->cost = 1e30;
        if (type != I) {
            int least = MIN(m->cost[0],MIN(m->cost[1],m->cost[2]));
            int most = least+least/4+(int)(lambda_sad*16);
            mv_t zero = {0,0};
            if (m->cost[0] <= most && in_range(m->v[0],f_code[0])) TRY(next->mode = FORWARD; next->v[0] = m->v[0]);
            if (type == P) { if (m->v[0].x || m->v[0].y || best->cost == 1e30) TRY(next->mode = FORWARD; next->v[0] = zero); }
            else {
                if (m->cost[1] <= most && in_range(m->v[1],f_code[1])) TRY(next->mode = BACKWARD; next->v[1] = m->v[1]);
                if (m->cost[2] <= most && in_range(m->both[0],f_code[0]) && in_range(m->both[1],f_code[1]))
                    TRY(next->mode = FORWARD|BACKWARD; next->v[0] = m->both[0]; next->v[1] = m->both[1]);
            }
            /* As the last one, which could be skipped */
            int mode = type == P ? FORWARD : last_mode;
            mv_t v[2] = {type == P ? zero : last_v[0],type == P ? zero : last_v[1]};
            if (!must && mode && ((mode & FORWARD) ? inside(v[0],mx,my) : 1) && ((mode & BACKWARD) ? inside(v[1],mx,my) : 1)) {
                next->mode = mode; next->v[0] = v[0]; next->v[1] = v[1];
                predict(&next->p,mode,v,mx,my);
                double distortion = 0;
                for (int i = 0; i < 6; ++i) {
                    int stride;
                    const uint8_t *a = in_frame(source,mx,my,i,&stride), *p = in_pixels(&next->p,i);
                    int sum = 0;
                    for (int y = 0; y < 8; ++y)
                        for (int x = 0; x < 8; ++x) { int d = a[y*stride+x]-p[y*16+x]; sum += d*d; }
                    distortion += sum;
                    next->block[i].last = -1;
                }
                next->coded = 0;
                next->cycles = PREDICT+((mode & 12) == 12 ? SECOND : 0);
                for (int way = 0; way < 2; ++way) if (mode & FORWARD >> way) next->cycles += vector_cycles(v[way]);
                next->cost = distortion+s.lambda*strength*next->cycles/100;
                if (next->cost <= best->cost) { coded_t *t = best; best = next; next = t; skip = 1; }
            }
        }
        if (type == I || (!skip && MIN(m->cost[0],MIN(m->cost[1],m->cost[2])) > m->sad/2)) TRY(next->mode = INTRA);
        cycles += best->cycles;
        if (best->mode != INTRA) {
            motion_cycles += PREDICT+((best->mode & 12) == 12 ? SECOND : 0);
            for (int way = 0; way < 2; ++way) if (best->mode & FORWARD >> way) motion_cycles += vector_cycles(best->v[way]);
        }
        error += reconstruct(best,&s,mx,my);
        if (skip && best->mode != INTRA && !best->coded) {
            ++skipped;
            dc[0] = dc[1] = dc[2] = 128;
            if (type == P) from[0] = (mv_t){0,0};
            continue;
        }
        for (++skipped; skipped > 33; skipped -= 33) put(w,8,11);
        put(w,address[skipped].code,address[skipped].bits);
        skipped = 0;
        int intra = best->mode == INTRA, mode = best->mode | (best->coded && !intra ? CODED : 0);
        int still = type == P && !intra && best->coded && !best->v[0].x && !best->v[0].y;
        if (still) mode = CODED;
        put(w,types[type][mode].code,types[type][mode].bits);
        if (intra) from[0] = from[1] = (mv_t){0,0};
        else {
            dc[0] = dc[1] = dc[2] = 128;
            if (still) from[0] = (mv_t){0,0};
            for (int way = 0; way < 2; ++way)
                if (mode & FORWARD >> way) {
                    put_component(w,best->v[way].x-from[way].x,f_code[way]);
                    put_component(w,best->v[way].y-from[way].y,f_code[way]);
                    from[way] = best->v[way];
                }
        }
        if (mode & CODED) put(w,pattern[best->coded].code,pattern[best->coded].bits);
        for (int i = 0; i < 6; ++i) {
            if (intra) {
                int *p = dc+(i < 4 ? 0 : i-3), d = best->dc[i]-*p, size = 0;
                *p = best->dc[i];
                while (abs(d) >> size) ++size;
                put(w,dc_size[i > 3][size].code,dc_size[i > 3][size].bits);
                if (size) put(w,(unsigned)(d < 0 ? d+(1 << size)-1 : d),(unsigned)size);
            }
            if (intra || best->coded & 32 >> i) put_block(w,&best->block[i],intra);
        }
        last_mode = best->mode & 12;
        last_v[0] = from[0]; last_v[1] = from[1];
    }
#undef TRY
    align(w);
    row_cycles[my] = cycles; row_motion[my] = motion_cycles; row_error[my] = error;
}

/* The smallest f_code nearly all of a direction's vectors fit in */
static int choose_f_code(int way) {
    for (int f = 1; f < MAX_F; ++f) {
        int out = 0;
        for (int i = 0; i < mbw*mbh; ++i) {
            const motion_t *m = vectors+i;
            int used = m->cost[way] <= m->cost[!way] || m->cost[2] < 1 << 30;
            if (used && (!in_range(m->v[way],f) || (type == B && !in_range(m->both[way],f)))) ++out;
        }
        if (out*300 <= mbw*mbh) return f;
    }
    return MAX_F;
}
static void shrink(frame_t *f) {
    for (int y = 0; y < H/4; ++y)
        for (int x = 0; x < W/4; ++x) {
            int sum = 8;
            for (int j = 0; j < 4; ++j) for (int i = 0; i < 4; ++i) sum += f->plane[0][(y*4+j)*W+x*4+i];
            f->small[y*(W/4)+x] = (uint8_t)(sum >> 4);
        }
}
static frame_t *new_frame(void) {
    frame_t *f = allocate(sizeof *f);
    for (int i = 0; i < 3; ++i) f->plane[i] = allocate((size_t)W*H+64);
    f->small = allocate((size_t)W*H/16+64);
    return f;
}
/* The next picture, its edges repeated out to whole macroblocks. 0 at the end. */
static int read_frame(frame_t *f) {
    char line[256];
    if (!fgets(line,sizeof line,stdin)) return 0;
    if (strncmp(line,"FRAME",5)) die("the input isn't Y4M");
    for (int i = 0; i < 3; ++i) {
        int w = i ? (width+1)/2 : width, h = i ? (height+1)/2 : height, s = i ? W/2 : W, all = i ? H/2 : H;
        for (int y = 0; y < h; ++y) {
            uint8_t *p = f->plane[i]+y*s;
            if (fread(p,1,(size_t)w,stdin) != (size_t)w) return 0;
            memset(p+w,p[w-1],(size_t)(s-w));
        }
        for (int y = h; y < all; ++y) memcpy(f->plane[i]+y*s,f->plane[i]+(h-1)*s,(size_t)s);
    }
    shrink(f);
    return 1;
}
/* How badly moving a around predicts b, against flat blocks (1: no better) */
static double change(const frame_t *a, const frame_t *b) {
    int w = W/4, h = H/4;
    long moved = 0, flat = 0;
    for (int y = 0; y+8 <= h; y += 8)
        for (int x = 0; x+8 <= w; x += 8) {
            const uint8_t *p = b->small+y*w+x;
            int low = 1 << 30, sum = 32, d = 0;
            for (int j = MAX(-8,-y); j <= MIN(8,h-8-y); ++j)
                for (int i = MAX(-12,-x); i <= MIN(12,w-8-x); ++i) low = MIN(low,sad(p,w,a->small+(y+j)*w+x+i,w,8));
            for (int j = 0; j < 8; ++j) for (int i = 0; i < 8; ++i) sum += p[j*w+i];
            for (int j = 0; j < 8; ++j) for (int i = 0; i < 8; ++i) d += abs(p[j*w+i]-(sum >> 6));
            moved += low; flat += d;
        }
    return moved > (long)w*h*3 ? (double)moved/(double)(flat+1) : 0;
}
/* A new scene: much more change than the pictures before had. Fast action changes a lot all
 * along, and P and B pictures do better than I there. */
static int scene_cut(const frame_t *a, const frame_t *b) {
    static double usual;
    double c = change(a,b);
    int cut = c > 1.0 && c > usual*1.4+0.2;
    usual = cut ? 0.3 : usual*0.6+c*0.4;
    return cut;
}

/* Rate control (x264's one-pass, simplified): the quantiser goes with complexity to the 0.4 and
 * whatever has made the rate come out right so far, held to the VBV buffer */
static struct {
    double spent, wanted;          /* bits so far */
    double sum, window;            /* bits times quantiser over complexity, and the bits wanted */
    double complexity, weight;     /* the last pictures' */
    double full, size;             /* the VBV buffer */
    double last[4], behind;        /* the quantiser by type; the CPU's debt, in pictures */
    long pictures;
} rc;
static double limit(double x, double low, double high) { return x < low ? low : x > high ? high : x; }
static FILE *output, *recon, *stats;
static uint64_t bytes;
static double total_error, total_cycles, worst_cycles, recent[30], recent_error[30], worst_error, decibels;
static void write_out(const writer_t *w) {
    if (fwrite(w->data,1,w->size,output) != w->size) die("can't write the output");
    bytes += w->size;
}
static double coded_bits(void) {
    double bits = 0;
    for (int y = 0; y < mbh; ++y) bits += (double)rows[y].size*8;
    return bits;
}
static double sum_of(const double *x) { double s = 0; for (int y = 0; y < mbh; ++y) s += x[y]; return s; }

/* The plan: each picture as the run before had it (a macroblock's cycles, by motion and by its
 * coefficients), then its quantiser and pressure. Quantisers go with complexity^(1-EVEN) (EVEN 1:
 * the same for all), scaled to come to the rate, higher where the CPU would fall more than DEBT
 * pictures behind: the player has 8 done ahead. */
#define EVEN 0.8
#define DEBT 3.0
#define FINEST 2.5 /* the quantiser below which nobody sees the difference */
#define MOST 2.5   /* the pressure at most: past it only the quantiser rises */
typedef struct { int type; double bits, quant, pressure, motion, coded, shape, more, press, q, expect, debt, cycles, around; } plan_t;
enum { AROUND = 6 };
static plan_t *plan;
static long planned;
static double kind(int t) { return t == I ? 1/1.4 : t == B ? 1.3 : 1; }
/* q and press from more, by which a picture's eased off. The bits it all comes to. */
static double plan_bits(double scale) {
    double sum = 0;
    for (plan_t *p = plan; p < plan+planned; ++p) {
        p->q = limit(fmax(p->shape*scale,FINEST)*p->more,2,31);
        p->press = fmin(pow(p->more,1.25),MOST);
        p->expect = p->bits*pow(p->quant/p->q,1.06)*pow(p->pressure/p->press,0.43);
        sum += p->expect;
    }
    return sum;
}
static double plan_cycles(const plan_t *p) {
    return MACROBLOCK+p->motion*pow(p->pressure/p->press,0.18)+p->coded*pow(p->quant/p->q,0.85)*pow(p->pressure/p->press,0.5);
}
static void make_plan(const char *name) {
    FILE *f = fopen(name,"r");
    if (!f) die("can't open the plan");
    plan_t p = {0};
    for (long room = 0; fscanf(f,"%d %lf %lf %lf %lf %lf %*f",&p.type,&p.bits,&p.quant,&p.pressure,&p.motion,&p.coded) == 6; ++planned) {
        if (planned == room && !(plan = realloc(plan,sizeof p*(size_t)(room = room*2+1000)))) die("out of memory");
        plan[planned] = p;
    }
    fclose(f);
    if (!planned) die("the plan's empty");
    for (long i = 0; i < planned; ++i) {
        double sum = 0, weight = 0;
        for (long j = MAX(i-24,0); j <= MIN(i+24,planned-1); ++j) {
            double w = exp(-(double)((i-j)*(i-j))/200);
            sum += w*plan[j].bits*pow(plan[j].quant,1.1)/(plan[j].type == I ? 3 : plan[j].type == P ? 1.5 : 0.7);
            weight += w;
        }
        plan[i].shape = pow(sum/weight,1-EVEN)*kind(plan[i].type);
    }
    double wanted = rate/fps*(double)planned, have = CPU/fps/(mbw*mbh)*budget;
    double low = 1e-6, high = 1e6;
    for (int n = 0; n < 24; ++n) {
        double scale = sqrt(low*high), bits = 0;
        for (long i = 0; i < planned; ++i) plan[i].more = 1;
        for (int round = 0, over = 1; over && round < 150; ++round) {
            bits = plan_bits(scale);
            if (budget <= 0 || bits > 4*wanted) break;
            /* Too far behind: eased off from where it was last level, where the pictures around
             * take more than there is */
            double around = 0;
            for (long i = -AROUND; i < planned; ++i) {
                if (i+AROUND < planned) around += plan[i+AROUND].cycles = plan_cycles(plan+i+AROUND)/have;
                if (i > AROUND) around -= plan[i-AROUND-1].cycles;
                if (i >= 0) plan[i].around = around/(double)(MIN(i+AROUND,planned-1)-MAX(i-AROUND,0)+1);
            }
            double debt = 0;
            long level = 0, last = -1;
            over = 0;
            for (long i = 0; i <= planned; ++i) {
                if (i < planned) plan[i].debt = debt = fmax(debt+plan[i].cycles-1,0);
                if (i == planned || debt == 0) {
                    for (long j = level; j <= last; ++j) if (plan[j].around > 0.97) plan[j].more *= 1.02;
                    level = i+1; last = -1;
                } else if (debt > DEBT) { last = i; over = 1; }
            }
        }
        if (bits > wanted) low = scale; else high = scale;
    }
}

static void encode(const frame_t *f, int t, const frame_t *past, const frame_t *future, frame_t *to,
                   int temporal, int new_gop, int closed, long shown) {
    type = t; source = f; reference[0] = past; reference[1] = future; made = to;
    double each = rate/fps, pressure = 1+limit(rc.behind-0.25,0,3);
    const plan_t *now = plan ? plan+MIN(rc.pictures,planned-1) : NULL;
    if (now) pressure = now->press*(1+0.5*limit(rc.behind-fmax(now->debt,1)-0.5,0,3));
    int first = !rc.pictures;
    strength = cost*pow(pressure,2);
    double guess = rc.last[t] ? rc.last[t] : rc.last[P] ? rc.last[P] : 6;
    lambda_sad = 0.92*guess;
    each_row(search_row);
    double complexity = 0;
    for (int i = 0; i < mbw*mbh; ++i) complexity += vectors[i].sad;
    complexity = complexity/(mbw*mbh)+50;
    f_code[0] = type == I ? 0 : choose_f_code(0);
    f_code[1] = type == B ? choose_f_code(1) : 0;
    if (type != I) for (int i = 0; i < mbw*mbh; ++i)
        for (int way = 0; way < 2; ++way) before[type][way][i] = vectors[i].v[way];

    if (type == P) { rc.complexity = rc.complexity*0.5+complexity; rc.weight = rc.weight*0.5+1; }
    double eq = pow(rc.weight ? rc.complexity/rc.weight : complexity/2,0.4);
    if (now) {
        /* What the plan had wrong, made up for over the next seconds */
        quant = now->q*pow(pressure/now->press,0.8)*limit(1+(rc.spent-rc.wanted)/(4*rate),0.85,1.5);
    } else if (first) {
        /* The first I about 5 pictures' bits */
        for (quant = 3; quant < 31; quant *= 1.25) { each_row(encode_row); if (coded_bits() < 5*each) break; }
        rc.window = each*12;
        rc.sum = rc.window*quant*1.4/eq;
    } else {
        double q = eq*rc.sum/rc.window;
        q *= limit(1+(rc.spent-rc.wanted)/(2*rate*fmax(1,sqrt((double)rc.pictures/fps))),0.5,2);
        q *= pow(pressure,0.8);
        if (type == I) q /= 1.4;
        if (type == B) q = rc.last[P] ? 1.3*0.5*(q+rc.last[P]) : q*1.3;
        if (rc.last[type]) q = limit(q,rc.last[type]/1.5,rc.last[type]*1.5);
        quant = q;
    }
    quant = limit(quant,2,31);
    double most = rc.full*(type == I ? 0.75 : type == P ? 0.5 : 0.35), bits;
    for (int n = 0;; ++n) {
        each_row(encode_row);
        bits = coded_bits();
        if (bits <= most || quant >= 31 || n == 5) break;
        quant = limit(quant*fmax(1.1,pow(bits/most,0.8)),2,31);
    }
    rc.last[type] = quant;

    uint8_t head[64];
    writer_t w = {.data = head};
    static const struct { int num, den; } standard[] = {{24000,1001},{24,1},{25,1},{30000,1001},{30,1},{50,1},{60000,1001},{60,1}};
    if (new_gop) {
        int code = 0;
        for (int i = 1; i < 8; ++i)
            if (fabs((double)standard[i].num/standard[i].den-fps) < fabs((double)standard[code].num/standard[code].den-fps)) code = i;
        start_code(&w,0xb3);
        put(&w,(unsigned)width,12); put(&w,(unsigned)height,12); put(&w,1,4); put(&w,(unsigned)code+1,4);
        put(&w,(unsigned)MIN(((plan ? 2*rate : rate)+399)/400,0x3fffe),18); put(&w,1,1);
        put(&w,(unsigned)MIN(rc.size/16384,1023),10); put(&w,0,3);
        long second = (long)((double)shown/fps);
        start_code(&w,0xb8);
        put(&w,0,1); put(&w,(unsigned)(second/3600%24),5); put(&w,(unsigned)(second/60%60),6); put(&w,1,1);
        put(&w,(unsigned)(second%60),6); put(&w,(unsigned)limit((double)shown-floor((double)second*fps),0,59),6);
        put(&w,(unsigned)closed,1); put(&w,0,1);
    }
    start_code(&w,0);
    put(&w,(unsigned)temporal,10); put(&w,(unsigned)type,3); put(&w,0xffff,16);
    for (int way = 0; way < type-1; ++way) { put(&w,0,1); put(&w,(unsigned)f_code[way],3); }
    put(&w,0,1);
    align(&w);
    write_out(&w);
    for (int y = 0; y < mbh; ++y) write_out(rows+y);

    bits += (double)w.size*8;
    ++rc.pictures;
    rc.spent += bits; rc.wanted += now ? now->expect : each;
    rc.sum = rc.sum*0.993+bits*quant*(type == I ? 1.4 : type == B ? 1/1.3 : 1)/eq;
    rc.window = rc.window*0.993+each;
    rc.full = fmin(rc.full-bits+(plan ? 2*each : each),rc.size);
    double cycles = sum_of(row_cycles)/(mbw*mbh)+MACROBLOCK, have = CPU/fps/(mbw*mbh);
    if (budget > 0) rc.behind = fmax(rc.behind+cycles/(have*budget)-1,0);
    double error = sum_of(row_error)/(W*H);
    if (stats) fprintf(stats,"%d %.0f %.4f %.4f %.1f %.1f %.3f\n",type,bits,quant,pressure,sum_of(row_motion)/(mbw*mbh),
                       (sum_of(row_cycles)-sum_of(row_motion))/(mbw*mbh),error);
    total_error += error;
    decibels += 10*log10(65025/fmax(error,0.05));
    recent_error[rc.pictures%30] = error;
    total_cycles += cycles;
    recent[rc.pictures%30] = cycles;
    double second = 0;
    for (int i = 0; i < 30; ++i) second += recent[i]/30;
    if (rc.pictures >= 30) worst_cycles = fmax(worst_cycles,second);
    second = 0;
    for (int i = 0; i < 30; ++i) second += recent_error[i]/30;
    if (rc.pictures >= 30) worst_error = fmax(worst_error,second);
    if (type != B) shrink(to);
}
static void write_recon(const frame_t *f) {
    if (!recon) return;
    fputs("FRAME\n",recon);
    for (int i = 0; i < 3; ++i)
        for (int y = 0; y < (i ? (height+1)/2 : height); ++y)
            fwrite(f->plane[i]+y*(i ? W/2 : W),1,(size_t)(i ? (width+1)/2 : width),recon);
}

int main(int argc, char **argv) {
    const char *name = NULL, *recon_name = NULL, *plan_name = NULL;
    int threads = (int)sysconf(_SC_NPROCESSORS_ONLN);
    for (int i = 1; i < argc; ++i) {
        const char *a = argv[i], *v = i+1 < argc ? argv[i+1] : NULL;
        if (a[0] != '-' && !name) { name = a; continue; }
        if (!v) die("usage: dcm-encode output.m1v [--rate N] [--cost X] [--budget X] [--gop N] [--threads N] [--recon F] < video.y4m");
        ++i;
        if (!strcmp(a,"--rate")) rate = atof(v);
        else if (!strcmp(a,"--cost")) cost = atof(v);
        else if (!strcmp(a,"--budget")) budget = atof(v);
        else if (!strcmp(a,"--gop")) gop = atoi(v);
        else if (!strcmp(a,"--threads")) threads = atoi(v);
        else if (!strcmp(a,"--recon")) recon_name = v;
        else if (!strcmp(a,"--stats")) { if (!(stats = fopen(v,"w"))) die("can't write the stats"); }
        else if (!strcmp(a,"--plan")) plan_name = v;
        else die("what's that option?");
    }
    if (!name) die("no output given");
    if (rate < 1e5 || gop < 1 || gop > 500 || cost < 0) die("an option's out of range");
    char line[512];
    if (!fgets(line,sizeof line,stdin) || strncmp(line,"YUV4MPEG2",9)) die("the input isn't Y4M");
    for (char *t = strtok(line," \n"); t; t = strtok(NULL," \n")) {
        if (*t == 'W') width = atoi(t+1);
        else if (*t == 'H') height = atoi(t+1);
        else if (*t == 'F') sscanf(t+1,"%d:%d",&fps_num,&fps_den);
        else if (*t == 'C' && strncmp(t,"C420",4)) die("the input has to be YUV 4:2:0");
        else if (*t == 'C' && t[4] == 'p') die("the input has to be 8-bit");
    }
    if (width < 32 || height < 32 || width > 2048 || height > 2048 || fps_num < 1 || fps_den < 1) die("the input's size or rate is no good");
    fps = (double)fps_num/fps_den;
    mbw = (width+15)/16; mbh = (height+15)/16; W = mbw*16; H = mbh*16;
    tables();
    output = fopen(name,"wb");
    if (!output) die("can't open the output");
    if (recon_name && !(recon = fopen(recon_name,"wb"))) die("can't open the recon file");
    if (recon) fprintf(recon,"YUV4MPEG2 W%d H%d F%d:%d Ip A0:0 C420jpeg\n",width,height,fps_num,fps_den);
    vectors = allocate(sizeof *vectors*(size_t)(mbw*mbh));
    for (int t = P; t <= B; ++t) for (int way = 0; way < 2; ++way) before[t][way] = allocate(sizeof(mv_t)*(size_t)(mbw*mbh));
    rows = allocate(sizeof *rows*(size_t)mbh);
    for (int y = 0; y < mbh; ++y) rows[y].data = allocate((size_t)mbw*2048+64);
    row_cycles = allocate(sizeof(double)*(size_t)mbh); row_error = allocate(sizeof(double)*(size_t)mbh); row_motion = allocate(sizeof(double)*(size_t)mbh);
    pool.threads = MIN(MAX(threads,1),64);
    for (int i = 1; i < pool.threads; ++i) {
        pthread_t t;
        if (pthread_create(&t,NULL,worker,NULL)) die("can't start a thread");
        pthread_detach(t);
    }
    if (plan_name) make_plan(plan_name);
    /* A plan's peaks are up to twice the rate, over what the player reads ahead */
    rc.size = plan ? 8 << 20 : fmax(1835008,rate/2);
    rc.full = rc.size*0.9;

    /* queue[0] is the last picture sent as an I or P, those after it are still to go */
    frame_t *queue[QUEUE], *anchor[2] = {new_frame(),new_frame()}, *spare = new_frame();
    int cut[QUEUE] = {0}, have = 0, ended = 0;
    for (int i = 0; i < QUEUE; ++i) queue[i] = new_frame();
    long shown = 0;     /* display number of queue[1] */
    long gop_start = 0; /* of the group's first */
    long last_i = 0;
    while (1) {
        while (!ended && have < B_PICTURES+1) {
            if (!read_frame(queue[have+1])) { ended = 1; break; }
            ++have;
            cut[have] = shown+have == 1 || scene_cut(queue[have-1],queue[have]);
        }
        if (!have) break;
        /* The next I or P: B_PICTURES on, but a new scene starts with an I and no B pictures
         * across it, and a group is so long at most */
        int next = 1, intra = 0;
        for (; next <= have; ++next) {
            if (cut[next]) { intra = next == 1; if (!intra) --next; break; }
            if (shown+next-1-last_i >= gop) { intra = 1; break; }
        }
        next = MIN(next,have);
        long display = shown+next-1;
        if (intra) { gop_start = shown; last_i = display; }
        frame_t *t = anchor[0];
        encode(queue[next],intra ? I : P,anchor[1],NULL,t,(int)(display-gop_start),intra,next == 1,shown);
        anchor[0] = anchor[1]; anchor[1] = t;
        for (int i = 1; i < next; ++i) {
            encode(queue[i],B,anchor[0],anchor[1],spare,(int)(shown+i-1-gop_start),0,0,0);
            write_recon(spare);
        }
        write_recon(anchor[1]);
        for (int i = 0; i+next <= have; ++i) {
            frame_t *s = queue[i]; queue[i] = queue[i+next]; queue[i+next] = s;
            cut[i] = cut[i+next];
        }
        have -= next; shown += next;
        if (isatty(2) && shown/50 != (shown-next)/50) fprintf(stderr,"\r%ld pictures ",shown);
    }
    if (!rc.pictures) die("no pictures in the input");
    uint8_t tail[8];
    writer_t w = {.data = tail};
    start_code(&w,0xb7);
    write_out(&w);
    if (fclose(output) || (recon && fclose(recon)) || (stats && fclose(stats))) die("can't write the output");
    double per = CPU/fps/(mbw*mbh);
    fprintf(stderr,"%s%ld pictures, %.0f kbit/s, luma %.2f dB (%.2f by picture, %.2f in the worst second); the Dreamcast's CPU about %.0f%% busy, %.0f%% in the heaviest second\n",
            isatty(2) ? "\r" : "",rc.pictures,(double)bytes*8/(double)rc.pictures*fps/1000,
            10*log10(65025/fmax(total_error/(double)rc.pictures,1e-3)),decibels/(double)rc.pictures,
            10*log10(65025/fmax(worst_error,1e-3)),
            100*total_cycles/(double)rc.pictures/per,100*worst_cycles/per);
    return 0;
}
