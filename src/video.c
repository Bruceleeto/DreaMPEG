/* MPEG-1 video for the Dreamcast's SH4: I, P and B pictures, 4:2:0. Fast over exact: a float
 * IDCT on ftrv, no mismatch control, B pictures' diagonal half pels approximated. Each
 * macroblock is built in a 384-byte buffer in the YUV converter's layout and handed out; only
 * I and P pictures are kept, as planar references in RAM's mirror, their lines written whole
 * through the store queues. */
#include "dreampeg.h"
#include <math.h>
#ifdef _WIN32
#include <malloc.h>
#endif
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "mpeg1_tables.h"

#define INLINE static inline __attribute__((always_inline))
#define NOINLINE static __attribute__((noinline))

#ifdef _arch_dreamcast
#include <dc/sq.h>
#include <kos/cache.h>
#include <sh4zam/shz_xmtrx.h>
typedef shz_mat4x4_t matrix_t;
typedef shz_vec4_t vec4_t;
#define LOAD(m) shz_xmtrx_load_4x4(m)
#define FTRV(v) shz_xmtrx_transform_vec4(v)
#define APPLY_STORE(out, in) shz_xmtrx_apply_store_4x4((shz_mat4x4_t *)(out),(const shz_mat4x4_t *)(in))
#define PREFETCH(p) __builtin_prefetch(p)
/* The references through RAM's mirror at +32M: with the operand cache's OIX mode (the app's to
 * turn on) they have half of it to themselves, so streaming through them evicts nothing else */
#define MIRROR 0x02000000u
#else
/* Elsewhere (dcm-decode) the same in C: XMTRX, and a vector through it */
typedef struct { float elem[16]; } __attribute__((aligned(8))) matrix_t;
typedef struct { float x, y, z, w; } __attribute__((aligned(16))) vec4_t;
static matrix_t xmtrx;
static void LOAD(const matrix_t *m) { xmtrx = *m; }
static vec4_t FTRV(vec4_t v) {
    const float *m = xmtrx.elem;
    return (vec4_t){m[0]*v.x+m[4]*v.y+m[8]*v.z+m[12]*v.w, m[1]*v.x+m[5]*v.y+m[9]*v.z+m[13]*v.w,
                    m[2]*v.x+m[6]*v.y+m[10]*v.z+m[14]*v.w, m[3]*v.x+m[7]*v.y+m[11]*v.z+m[15]*v.w};
}
/* XMTRX times in's four vectors, to out's */
static void APPLY_STORE(float *out, const float *in) {
    vec4_t r[4];
    for (unsigned i = 0; i < 4; ++i) r[i] = FTRV(*(const vec4_t *)(in+i*4));
    memcpy(out,r,sizeof r);
}
#define PREFETCH(p) ((void)(p))
#define MIRROR 0u
#endif

/* Bits from a start code's unit, first first: bits holds the next count of them (17 to 32 after
 * each read), left-aligned, zeros after; next is the halfword after those. Past the unit's end
 * come zeros. */
typedef struct {
    const uint8_t *next, *end;
    uint32_t bits;
    int count;
    int bad; /* a code that's in no table */
} bits_t;
typedef uint32_t __attribute__((may_alias)) word_t;
typedef uint16_t __attribute__((may_alias)) half_t;
INLINE void refill(bits_t *b) {
    if (b->count <= 16) {
        uint32_t h = b->next < b->end ? __builtin_bswap16(*(const half_t *)b->next) : 0;
        b->next += 2;
        b->bits |= h << (16-b->count);
        b->count += 16;
    }
}
static void bits_init(bits_t *b, const uint8_t *data, size_t size) {
    b->end = (const uint8_t *)(((uintptr_t)data+size+1) & ~(uintptr_t)1);
    b->bits = 0; b->count = 0; b->bad = 0;
    if ((uintptr_t)data & 1) { b->bits = (uint32_t)(size ? *data : 0) << 24; b->count = 8; ++data; }
    b->next = data;
    refill(b); refill(b);
}
INLINE void skip(bits_t *b, unsigned n) { /* up to 16 */
    b->bits <<= n;
    b->count -= (int)n;
    refill(b);
}
INLINE unsigned get(bits_t *b, unsigned n) { /* 1 to 16 */
    unsigned value = b->bits >> (32-n);
    skip(b,n);
    return value;
}
/* Until the zeros before the next start code (17 never come otherwise) */
INLINE int more(const bits_t *b) { return b->bits >> 15 != 0; }

/* Code tables: looked up on the next p bits (9 for AC coefficients), longer codes on the bits
 * after that in a subtable. An entry is value << 16 | run << 8 | length, or SPECIAL with a kind
 * in bits 8 and 9: no code, a subtable (at value, on the next length bits), the end of a block,
 * an escape. */
enum { SPECIAL = 0x80, SUBTABLE = 0x100, END = 0x200, ESCAPE = 0x300, KIND = 0x380 };
#define ENTRY(value, run, length) ((int32_t)((uint32_t)(value) << 16 | (unsigned)(run) << 8 | (length)))
typedef struct { uint32_t code; unsigned bits; int32_t entry; } vlc_spec;
/* t from count codes, on the next p bits; how many entries it takes */
static unsigned build(int32_t *t, unsigned p, const vlc_spec *codes, size_t count) {
    unsigned size = 1u << p;
    for (unsigned i = 0; i < size; ++i) t[i] = SPECIAL;
    for (const vlc_spec *c = codes; c < codes+count; ++c)
        if (c->bits > p) {
            int32_t *link = &t[c->code >> (c->bits-p)];
            if (*link == SPECIAL || (*link & 63) < (int32_t)(c->bits-p)) *link = SPECIAL|SUBTABLE|(c->bits-p);
        }
    for (unsigned i = 0; i < 1u << p; ++i)
        if ((t[i] & KIND) == (SPECIAL|SUBTABLE)) {
            unsigned extra = t[i] & 63;
            t[i] |= (int32_t)(size << 16);
            for (unsigned k = 0; k < 1u << extra; ++k) t[size+k] = SPECIAL;
            size += 1u << extra;
        }
    for (const vlc_spec *c = codes; c < codes+count; ++c) {
        int32_t entry = c->entry | (int32_t)c->bits;
        unsigned first = c->bits > p ? 0 : c->code << (p-c->bits), spread = p-c->bits;
        if (c->bits > p) {
            int32_t link = t[c->code >> (c->bits-p)];
            unsigned extra = link & 63, low = c->code & ((1u << (c->bits-p))-1);
            spread = extra-(c->bits-p);
            first = (unsigned)(link >> 16)+(low << spread);
        }
        for (unsigned k = 0; k < 1u << spread; ++k) t[first+k] = entry;
    }
    return size;
}
/* The other tables are small, so they stay in the cache: on fewer bits (each one's _P), and
 * 16-bit entries, value << 8 | length, or SPECIAL alone for no code and SPECIAL|LINK with the
 * subtable's offset for the value and its bits for the length */
enum { LINK = 0x40, ADDRESS_P = 6, DC_P = 5, TYPE_P = 6, PATTERN_P = 6, MOTION_P = 6 };
typedef int16_t code_t;
static unsigned build_codes(code_t *t, unsigned p, const vlc_code *codes, size_t count) {
    vlc_spec specs[64];
    int32_t wide[512];
    for (size_t i = 0; i < count; ++i) specs[i] = (vlc_spec){codes[i].code, codes[i].bits, ENTRY(codes[i].value,0,0)};
    unsigned size = build(wide,p,specs,count);
    for (unsigned i = 0; i < size; ++i) {
        int32_t e = wide[i], value = e >> 16;
        if ((e & KIND) == (SPECIAL|SUBTABLE)) {
            if (value > 255) abort();
            t[i] = (code_t)(uint16_t)(value << 8 | SPECIAL | LINK | (e & 63));
        } else if (e & SPECIAL) t[i] = SPECIAL;
        else {
            if (value < -128 || value > 127) abort();
            t[i] = (code_t)(uint16_t)((unsigned)value << 8 | (e & 63));
        }
    }
    return size;
}
/* AC codes with their sign bit, and the 1 that starts both the end of a block (10) and
 * run 0 level 1 (11s) after the first coefficient. An entry's value is the level twice: bits
 * 24-31 as it is (intra blocks'), 16-23 as 2 level plus its sign (the others'); its run is
 * 4(run+1), the step in scan position the tables take. */
#define AC_ENTRY(level, run) ENTRY((unsigned)(level) << 8 | (uint8_t)(2*(level)+((level) < 0 ? -1 : 1)),4*((run)+1),0)
static unsigned build_ac(int32_t *t) {
    vlc_spec specs[256];
    size_t count = 0;
    specs[count++] = (vlc_spec){2,2,SPECIAL|END};
    for (const vlc_code *c = ac_codes; c < ac_codes+sizeof ac_codes/sizeof *ac_codes; ++c) {
        int run = c->value >> 8, level = c->value & 255;
        if (c->bits == 1) run = 0, level = 1;
        if (c->value == 0xffff) specs[count++] = (vlc_spec){c->code,c->bits,SPECIAL|ESCAPE};
        else for (unsigned sign = 0; sign < 2; ++sign) {
            uint32_t code = c->bits == 1 ? 3 : c->code;
            unsigned bits = c->bits == 1 ? 2 : c->bits;
            specs[count++] = (vlc_spec){code << 1 | sign, bits+1, AC_ENTRY(sign ? -level : level,run)};
        }
    }
    return build(t,9,specs,count);
}
INLINE int vlc(bits_t *b, const code_t *t, unsigned p) {
    uint32_t w = b->bits;
    int e = t[w >> (32-p)];
    if (e & SPECIAL) {
        if (!(e & LINK)) { b->bad = 1; return 0; }
        e = t[((unsigned)e >> 8 & 255)+(w << p >> (32-(e & 15)))];
        if (e & SPECIAL) { b->bad = 1; return 0; }
    }
    skip(b,(unsigned)e & 15);
    return e >> 8;
}

static const uint8_t zigzag[64] = {
     0, 1, 8,16, 9, 2, 3,10,17,24,32,25,18,11, 4, 5,
    12,19,26,33,40,48,41,34,27,20,13, 6, 7,14,21,28,
    35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,
    58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63
};
static const uint8_t default_intra_quant[64] = {
     8,16,19,22,26,27,29,34,16,16,22,24,27,29,34,37,
    19,22,26,27,29,34,34,38,22,22,26,27,29,34,37,40,
    22,26,27,29,32,35,40,48,26,27,29,32,35,40,48,58,
    26,27,29,34,38,46,56,69,27,29,35,38,46,56,69,83
};

/* The IDCT's output is truncated, so its DC has rounding in it: an intra block's pixels come
 * out with half, a prediction's differences 1024 and a half up (truncated to an integer, that's
 * then rounded whatever the sign). clip_table[i] is i-1024 held to 0-255, past 3072 (negatives,
 * masked to 12 bits) 0. */
#define INTRA_BIAS 0.5f
#define BIAS 1024.5f
static uint8_t clip_table[4096];
INLINE unsigned clip(int x) { return clip_table[(x+1024) & 4095]; }

/* What each macroblock uses comes first, about 7K together: the operand cache's half for all
 * but the references is 8K, direct mapped */
struct dcm_video {
    /* Macroblocks in the YUV converter's layout (dreampeg.h), taking turns: mb the one being
     * built, back the one before (a reference line has it too), or B pictures' backward
     * prediction till it's averaged in */
    uint8_t built[2][384] __attribute__((aligned(64)));
    uint8_t *mb, *back;
    /* The chroma of the first two of each four on a row (a reference's chroma line has four) */
    uint8_t chroma[2][128] __attribute__((aligned(32)));
#ifdef _arch_dreamcast
    int sq; /* whether the store queues are locked for the picture's lines */
#endif
    /* Its blocks' coefficients, dequantised, in four 4x4 groups (the IDCT's): coefficient row v
     * column u at (u & 1)*32+(v & 1)*16+(v >> 1)*4+(u >> 1). Zero between macroblocks. */
    float coefficients[6][64] __attribute__((aligned(32)));
    /* The 8-point IDCT's halves, for ftrv: from the even inputs e, the odd o; then out[k] is
     * e[k]+o[k] and out[7-k] e[k]-o[k]. down_ are their transposes, the basis by output. */
    matrix_t even, odd, down_even, down_odd;
    /* Dequantisation for quantiser scale scale_of (scale_for's), in scan order: intra (times a
     * level), non-intra (times 2 level plus its sign) */
    float scale[2][64];
    /* By scan position: the coefficient's byte offset, its group's bit << 8, and 1 << 12 if
     * it's past the first column, 1 << 13 the first row */
    uint32_t place[64];
    struct { const code_t *address, *dc_luma, *dc_chroma, *p_type, *b_type, *pattern, *motion; } vlc;
    dcm_output_t output;
    void *user;
    /* Planar Y, Cb, Cr references, strides padded to 64 and 32, through the mirror: the I or P
     * picture being decoded and the two before it (future the latest) */
    uint8_t *current, *past, *future;
    unsigned width, height, mb_width, mb_height, mb_count, stride;
    size_t luma, frame_size; /* a reference's Y bytes (Cb and Cr are a quarter each), all of it */
    unsigned picture_type; /* 1 I, 2 P, 3 B, 0 none (skipped) */
    unsigned references;   /* decoded, up to 2 */
    int slot, held;        /* the picture's output slot, and the latest reference's till it shows */
    unsigned address;      /* the next macroblock to hand out */
    int dc_precision;
    float dc_scale; /* the intra DC's */
    unsigned scale_of[2];
    int motion[2][2], full_pel[2], f_code[2]; /* forward, backward */
    code_t codes[616];
    int32_t ac[848]; /* its subtables (past 512) are cold */
    /* q 1's dequantisation, as scale */
    float quant[2][64];
    const char *error;
    /* Fed bytes from the unit being gathered (at start) to used; scan is how far start codes
     * have been looked for */
    uint8_t *buffer;
    size_t start, scan, used, capacity;
    uint8_t intra_quant[64], non_intra_quant[64];
};
/* The dequantisation, intra (kind 0) or not, for quantiser scale q */
NOINLINE void scale_fill(dcm_video_t *v, unsigned kind, unsigned q) {
    v->scale_of[kind] = q;
    for (unsigned i = 0; i < 64; ++i) v->scale[kind][i] = (float)q*v->quant[kind][i];
}
INLINE const float *scale_for(dcm_video_t *v, unsigned kind, unsigned q) {
    if (v->scale_of[kind] != q) scale_fill(v,kind,q);
    return v->scale[kind];
}
/* aligned_alloc, which Windows hasn't */
static void *allocate(size_t alignment, size_t size) {
#ifdef _WIN32
    return _aligned_malloc(size,alignment);
#else
    return aligned_alloc(alignment,size);
#endif
}
static void release(void *p) {
#ifdef _WIN32
    _aligned_free(p);
#else
    free(p);
#endif
}
static int fail(dcm_video_t *v, const char *message) { v->error = message; return -1; }

#ifdef DCM_PROFILE
uint64_t dcm_profile[DCM_STAGES], dcm_profile_counted[DCM_STAGES];
static unsigned stage = DCM_OUTSIDE;
static uint64_t stage_start, stage_count;
static void enter(unsigned next) {
    uint64_t now = dcm_profile_clock(), count = dcm_profile_count();
    dcm_profile[stage] += now-stage_start;
    dcm_profile_counted[stage] += count-stage_count;
    stage_start = now; stage_count = count; stage = next;
}
#define ENTER(next) enter(next)
#else
#define ENTER(next) ((void)0)
#endif

/* A reference: 32-byte lines, none of them cached at the address it isn't used through.
 * Purged in pieces: KOS purges a big range as the whole cache, which misses OIX's other half. */
static void purge(uint8_t *p, size_t size) {
#ifdef _arch_dreamcast
    for (size_t done = 0; done < size; done += 32768)
        dcache_purge_range((uintptr_t)p+done,size-done < 32768 ? size-done : 32768);
#else
    (void)p; (void)size;
#endif
}
static uint8_t *frame_allocate(size_t size) {
    uint8_t *p = allocate(32,size);
    if (!p) return NULL;
    purge(p,size);
    return p+MIRROR;
}
static void frame_free(uint8_t *p, size_t size) {
    if (!p) return;
    purge(p,size);
    release(p-MIRROR);
}

/* The IDCT as 4x4 products through XMTRX. Pass 1 (XMTRX the basis) turns each coefficient
 * row's even and odd halves in place, to E and O: the row's 8 outputs are E[k]+O[k] at k and
 * E[k]-O[k] at 7-k. Pass 2 loads those groups as XMTRX and turns the basis by output row: a and
 * b from the even rows' E and O, c and d from the odd rows', and then pixel (r, k) is
 * (a+b)+(c+d), (7-r, k) (a+b)-(c+d), (r, 7-k) (a-b)+(c-d) and (7-r, 7-k) (a-b)-(c-d). Groups
 * without coefficients are skipped (read as zero). A block with only a DC is one value, one
 * with only a first column one a row, one with only a first row the same row 8 times. */
static const matrix_t *xmtrx_holds;
INLINE void use(const matrix_t *m) {
    if (xmtrx_holds != m) { LOAD(m); xmtrx_holds = m; }
}
INLINE void fill(word_t *w, unsigned words, unsigned value) {
    uint32_t v = value*0x01010101u;
    for (unsigned i = 0; i < words; ++i) w[i] = v;
}
/* a+b for each byte, held at 255 */
INLINE uint32_t add_saturate(uint32_t a, uint32_t b) {
    uint32_t s = (a & 0x7f7f7f7f)+(b & 0x7f7f7f7f);
    uint32_t carry = ((a & b) | ((a | b) & s)) & 0x80808080;
    return (s ^ ((a ^ b) & 0x80808080)) | carry | (carry-(carry >> 7));
}
/* value added to each pixel of words, held to 0-255 */
INLINE void add_dc(word_t *w, unsigned words, int value) {
    if (value > 0) {
        uint32_t b = (unsigned)(value > 255 ? 255 : value)*0x01010101u;
        for (unsigned i = 0; i < words; ++i) w[i] = add_saturate(w[i],b);
    } else if (value < 0) {
        uint32_t b = (unsigned)(value < -255 ? 255 : -value)*0x01010101u;
        for (unsigned i = 0; i < words; ++i) w[i] = ~add_saturate(~w[i],b);
    }
}
/* Four pixels to *d, the first lowest, from the IDCT's (bias in): intra as they are, or added
 * to the prediction there */
INLINE void put(word_t *d, int p0, int p1, int p2, int p3, int intra) {
    if (!intra) {
        uint32_t w = *d;
        p0 += (int)(w & 255)-1024; p1 += (int)(w >> 8 & 255)-1024;
        p2 += (int)(w >> 16 & 255)-1024; p3 += (int)(w >> 24)-1024;
    }
    if ((unsigned)(p0 | p1 | p2 | p3) > 255) { p0 = clip(p0); p1 = clip(p1); p2 = clip(p2); p3 = clip(p3); }
    *d = (uint32_t)p0 | (uint32_t)p1 << 8 | (uint32_t)p2 << 16 | (uint32_t)p3 << 24;
}
/* The prediction's four pixels at *d plus differences, two to a word in 16-bit lanes: a's
 * pixels 0 and 2, b's 1 and 3. The sums come out exact (a lane that goes below 0 borrows from
 * the next, which the check catches too), so a lane with bits past its low 8 is a pixel out of
 * 0-255, and then each is held. */
INLINE void add_lanes(word_t *d, uint32_t a, uint32_t b) {
    uint32_t p = *d;
    a += p & 0x00ff00ff; b += p >> 8 & 0x00ff00ff;
    if ((a | b) & 0xff00ff00) {
        int s0 = (int16_t)a, s1 = (int16_t)b;
        int s2 = (int32_t)(a-(uint32_t)s0) >> 16, s3 = (int32_t)(b-(uint32_t)s1) >> 16;
        *d = clip(s0) | clip(s1) << 8 | clip(s2) << 16 | (uint32_t)clip(s3) << 24;
    } else *d = a | b << 8;
}
#define LANES(low, high) ((uint32_t)(low)+((uint32_t)(high) << 16))
#define I(x) ((int)(x))
#ifdef _arch_dreamcast
/* n bytes at p as an asm's memory operand (as bytes they alias anything): "m" read, "=m" all
 * written, "+m" some of it. What an asm touches is all in its operands; volatile is only for
 * what GCC can't see at all: XMTRX, the store queues, the cache. */
#define BYTES(p, n) (*(uint8_t (*)[n])(p))
#define BYTES_IN(p, n) (*(const uint8_t (*)[n])(p))
/* XMTRX from the 16 floats at m, a pair at a time (FPSCR.SZ set) */
#define XLOAD(m) \
    "fmov.d @" m "+,xd0\n\t" "fmov.d @" m "+,xd2\n\t" "fmov.d @" m "+,xd4\n\t" \
    "fmov.d @" m "+,xd6\n\t" "fmov.d @" m "+,xd8\n\t" "fmov.d @" m "+,xd10\n\t" \
    "fmov.d @" m "+,xd12\n\t" "fmov.d @" m "+,xd14\n\t"
/* in's four vectors through XMTRX, to the 64 bytes before out, last first (in place when out
 * is in) */
#define APPLY(in, out) \
    "fmov.d @" in "+,dr0\n\t" "fmov.d @" in "+,dr2\n\t" "fmov.d @" in "+,dr4\n\t" \
    "ftrv xmtrx,fv0\n\t" "fmov.d @" in "+,dr6\n\t" "fmov.d @" in "+,dr8\n\t" \
    "ftrv xmtrx,fv4\n\t" "fmov.d @" in "+,dr10\n\t" "fmov.d @" in "+,dr12\n\t" \
    "ftrv xmtrx,fv8\n\t" "fmov.d @" in "+,dr14\n\t" "ftrv xmtrx,fv12\n\t" \
    "fmov.d dr14,@-" out "\n\t" "fmov.d dr12,@-" out "\n\t" "fmov.d dr10,@-" out "\n\t" \
    "fmov.d dr8,@-" out "\n\t" "fmov.d dr6,@-" out "\n\t" "fmov.d dr4,@-" out "\n\t" \
    "fmov.d dr2,@-" out "\n\t" "fmov.d dr0,@-" out "\n\t"
_Static_assert(offsetof(dcm_video_t,odd) == offsetof(dcm_video_t,even)+64 &&
               offsetof(dcm_video_t,down_odd) == offsetof(dcm_video_t,down_even)+64,
               "each odd basis follows its even one");
static const matrix_t hadamard = {.elem = {1,1,1,1, 1,-1,1,-1, 1,1,-1,-1, 1,-1,-1,1}};
/* Passes 1 and 2 over the groups there (bit 0 the one at c, 1 at c+16, 2 c+32, 3 c+48), as the
 * C below does, in one go; XMTRX is left the Hadamard matrix */
INLINE void idct_passes(const dcm_video_t *v, float *c, unsigned groups) {
    register unsigned g asm("r0") = groups;
    float *t, *o;
    asm volatile(
        "fschg\n\t"
        "tst #3,r0\n\t" "bt 1f\n\t" "mov %[b],%[t]\n\t" XLOAD("%[t]")
        "tst #1,r0\n\t" "bt 2f\n\t" "mov %[c],%[t]\n\t" APPLY("%[t]","%[t]") "2:\n\t"
        "tst #2,r0\n\t" "bt 1f\n\t" "mov %[c],%[t]\n\t" "add #64,%[t]\n\t" APPLY("%[t]","%[t]")
        "1:\n\t"
        "tst #12,r0\n\t" "bt 1f\n\t" "mov %[b],%[t]\n\t" "add #64,%[t]\n\t" XLOAD("%[t]")
        "tst #4,r0\n\t" "bt 2f\n\t" "mov %[c2],%[t]\n\t" APPLY("%[t]","%[t]") "2:\n\t"
        "tst #8,r0\n\t" "bt 1f\n\t" "mov %[c2],%[t]\n\t" "add #64,%[t]\n\t" APPLY("%[t]","%[t]")
        "1:\n\t"
        "mov %[c],%[t]\n\t" XLOAD("%[t]") "mov %[b2],%[o]\n\t" APPLY("%[o]","%[t]")
        "tst #4,r0\n\t" "bt 1f\n\t" "mov %[c2],%[t]\n\t" XLOAD("%[t]") "mov %[b2],%[o]\n\t"
        APPLY("%[o]","%[t]") "1:\n\t"
        "tst #2,r0\n\t" "bt 1f\n\t" "mov %[c],%[t]\n\t" "add #64,%[t]\n\t" XLOAD("%[t]")
        "mov %[b2],%[o]\n\t" "add #64,%[o]\n\t" APPLY("%[o]","%[t]") "1:\n\t"
        "tst #8,r0\n\t" "bt 1f\n\t" "mov %[c2],%[t]\n\t" "add #64,%[t]\n\t" XLOAD("%[t]")
        "mov %[b2],%[o]\n\t" "add #64,%[o]\n\t" APPLY("%[o]","%[t]") "1:\n\t"
        "mov %[h],%[t]\n\t" XLOAD("%[t]")
        "fschg\n"
        : [t] "=&r" (t), [o] "=&r" (o), "+m" (BYTES(c,256))
        : "z" (g), [c] "r" (c), [c2] "r" (c+32), [b] "r" (v->even.elem),
          [b2] "r" (v->down_even.elem), [h] "r" (hadamard.elem),
          "m" (BYTES_IN(v->even.elem,128)), "m" (BYTES_IN(v->down_even.elem,128)), "m" (hadamard)
        : "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7", "fr8", "fr9", "fr10", "fr11",
          "fr12", "fr13", "fr14", "fr15", "t");
}
/* The groups there back to zero */
#define ZERO_GROUP \
    "fmov.d dr0,@-%[e]\n\t" "fmov.d dr0,@-%[e]\n\t" "fmov.d dr0,@-%[e]\n\t" "fmov.d dr0,@-%[e]\n\t" \
    "fmov.d dr0,@-%[e]\n\t" "fmov.d dr0,@-%[e]\n\t" "fmov.d dr0,@-%[e]\n\t" "fmov.d dr0,@-%[e]\n\t"
INLINE void zero_groups(float *c, unsigned groups) {
    register unsigned g asm("r0") = groups;
    float *e;
    asm(
        "fldi0 fr0\n\t" "fldi0 fr1\n\t" "fschg\n\t"
        "tst #1,r0\n\t" "bt 1f\n\t" "mov %[c],%[e]\n\t" "add #64,%[e]\n\t" ZERO_GROUP "1:\n\t"
        "tst #2,r0\n\t" "bt 1f\n\t" "mov %[c2],%[e]\n\t" ZERO_GROUP "1:\n\t"
        "tst #4,r0\n\t" "bt 1f\n\t" "mov %[c2],%[e]\n\t" "add #64,%[e]\n\t" ZERO_GROUP "1:\n\t"
        "tst #8,r0\n\t" "bt 1f\n\t" "mov %[c2],%[e]\n\t" "add #64,%[e]\n\t" "add #64,%[e]\n\t"
        ZERO_GROUP "1:\n\t"
        "fschg\n"
        : [e] "=&r" (e), "+m" (BYTES(c,256)) : "z" (g), [c] "r" (c), [c2] "r" (c+32)
        : "fr0", "fr1", "t");
}
/* Pass 2's groups to pixels, XMTRX the Hadamard matrix: output rows r and 7-r take k's (a, c,
 * b, d) through it, to fv k = the pixels at (r, k), (7-r, k), (r, 7-k) and (7-r, 7-k). A word's
 * pixels are put in lanes as add_lanes' and checked once; a word with any out of 0-255 is made
 * again out of line, each held. Inter's are 1024 up (the DC's bias): the prediction's bytes go
 * in the lanes with them and 0x04000400 comes off. */
#define HADAMARD_LOADS \
    "fmov.s @(r0,%[p]),fr1\n\t" "fmov.s @%[p]+,fr0\n\t" "fmov.s @(r0,%[q]),fr3\n\t" \
    "fmov.s @%[q]+,fr2\n\t" "ftrv xmtrx,fv0\n\t" \
    "fmov.s @(r0,%[p]),fr5\n\t" "fmov.s @%[p]+,fr4\n\t" "fmov.s @(r0,%[q]),fr7\n\t" \
    "fmov.s @%[q]+,fr6\n\t" "ftrv xmtrx,fv4\n\t" \
    "fmov.s @(r0,%[p]),fr9\n\t" "fmov.s @%[p]+,fr8\n\t" "fmov.s @(r0,%[q]),fr11\n\t" \
    "fmov.s @%[q]+,fr10\n\t" "ftrv xmtrx,fv8\n\t" \
    "fmov.s @(r0,%[p]),fr13\n\t" "fmov.s @%[p]+,fr12\n\t" "fmov.s @(r0,%[q]),fr15\n\t" \
    "fmov.s @%[q]+,fr14\n\t" "ftrv xmtrx,fv12\n\t"
/* x held to 0-255, u spent */
#define HOLD \
    "cmp/pz %[x]\n\t" "bt 1f\n\t" "mov #0,%[x]\n" "1:\n\t" "mov #-1,%[u]\n\t" \
    "extu.b %[u],%[u]\n\t" "cmp/gt %[u],%[x]\n\t" "bf 2f\n\t" "mov %[u],%[x]\n" "2:\n\t"
/* w the word, x its lanes or'd */
#define STORE(n, addr) \
    "tst %[m],%[x]\n\t" "bt store" n "_%=\n\t" "bra slow" n "_%=\n\t" "nop\n" \
    "store" n "_%=:\n\t" "mov.l %[w]," addr "\n\t"
#define INTRA_WORD(f3, f2, f1, f0, n, addr) \
    "ftrc " f0 ",fpul\n\t" "sts fpul,%[w]\n\t" "ftrc " f2 ",fpul\n\t" "sts fpul,%[x]\n\t" \
    "ftrc " f1 ",fpul\n\t" "shll16 %[x]\n\t" "sts fpul,%[u]\n\t" "add %[x],%[w]\n\t" \
    "ftrc " f3 ",fpul\n\t" "sts fpul,%[x]\n\t" "shll16 %[x]\n\t" "add %[x],%[u]\n\t" \
    "mov %[w],%[x]\n\t" "or %[u],%[x]\n\t" "shll8 %[u]\n\t" "or %[u],%[w]\n\t" STORE(n,addr)
#define INTRA_HELD(f) "ftrc " f ",fpul\n\t" "sts fpul,%[x]\n\t" HOLD "shll8 %[w]\n\t" "or %[x],%[w]\n\t"
#define INTRA_SLOW(f3, f2, f1, f0, n, addr) \
    "slow" n "_%=:\n\t" "mov #0,%[w]\n\t" INTRA_HELD(f3) INTRA_HELD(f2) INTRA_HELD(f1) \
    INTRA_HELD(f0) "bra store" n "_%=\n\t" "nop\n\t"
#define INTER_WORD(f3, f2, f1, f0, n, addr) \
    "mov.l " addr ",%[pr]\n\t" "ftrc " f0 ",fpul\n\t" "mov %[pr],%[u]\n\t" "sts fpul,%[w]\n\t" \
    "and %[l],%[u]\n\t" "ftrc " f2 ",fpul\n\t" "add %[u],%[w]\n\t" "sts fpul,%[x]\n\t" \
    "shlr8 %[pr]\n\t" "shll16 %[x]\n\t" "ftrc " f1 ",fpul\n\t" "add %[x],%[w]\n\t" \
    "sts fpul,%[u]\n\t" "and %[l],%[pr]\n\t" "ftrc " f3 ",fpul\n\t" "add %[pr],%[u]\n\t" \
    "sts fpul,%[x]\n\t" "shll16 %[x]\n\t" "sub %[k],%[w]\n\t" "add %[x],%[u]\n\t" \
    "sub %[k],%[u]\n\t" "mov %[w],%[x]\n\t" "or %[u],%[x]\n\t" "shll8 %[u]\n\t" \
    "or %[u],%[w]\n\t" STORE(n,addr)
#define INTER_HELD(f, byte) \
    "ftrc " f ",fpul\n\t" "mov %[pr],%[u]\n\t" byte "sts fpul,%[x]\n\t" "add %[u],%[x]\n\t" \
    "mov #-4,%[u]\n\t" "shll8 %[u]\n\t" "add %[u],%[x]\n\t" HOLD "shll8 %[w]\n\t" "or %[x],%[w]\n\t"
#define INTER_SLOW(f3, f2, f1, f0, n, addr) \
    "slow" n "_%=:\n\t" "mov.l " addr ",%[pr]\n\t" "mov #0,%[w]\n\t" \
    INTER_HELD(f3,"shlr16 %[u]\n\t" "shlr8 %[u]\n\t") \
    INTER_HELD(f2,"shlr16 %[u]\n\t" "extu.b %[u],%[u]\n\t") \
    INTER_HELD(f1,"shlr8 %[u]\n\t" "extu.b %[u],%[u]\n\t") \
    INTER_HELD(f0,"extu.b %[u],%[u]\n\t") "bra store" n "_%=\n\t" "nop\n\t"
/* The words: rows r (top) and 7-r (bottom), columns 0-3 then 4-7 */
#define WORDS(WORD) \
    WORD("fr12","fr8","fr4","fr0","0","@%[top]") WORD("fr2","fr6","fr10","fr14","1","@(4,%[top])") \
    WORD("fr13","fr9","fr5","fr1","2","@%[bottom]") WORD("fr3","fr7","fr11","fr15","3","@(4,%[bottom])")
#define LOOP_END \
    "add #8,%[top]\n\t" "add #-8,%[bottom]\n\t" "cmp/hi %[top],%[bottom]\n\t" "bf done_%=\n\t" \
    "bra loop_%=\n\t" "nop\n\t"
INLINE void hadamard_pixels(const float *c, word_t *d, int intra) {
    const float *p = c, *q = c+32;
    word_t *top = d, *bottom = d+14;
    uint32_t w, x, u, pr;
    if (intra)
        asm volatile("mov #64,r0\n" "loop_%=:\n\t" HADAMARD_LOADS WORDS(INTRA_WORD) LOOP_END
                     WORDS(INTRA_SLOW) "done_%=:\n"
                     : [p] "+r" (p), [q] "+r" (q), [top] "+r" (top), [bottom] "+r" (bottom),
                       [w] "=&r" (w), [x] "=&r" (x), [u] "=&r" (u), "=m" (BYTES(d,64))
                     : [m] "r" (0xff00ff00u), "m" (BYTES_IN(c,256))
                     : "r0", "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7", "fr8", "fr9",
                       "fr10", "fr11", "fr12", "fr13", "fr14", "fr15", "fpul", "t");
    else
        asm volatile("mov #64,r0\n" "loop_%=:\n\t" HADAMARD_LOADS WORDS(INTER_WORD) LOOP_END
                     WORDS(INTER_SLOW) "done_%=:\n"
                     : [p] "+r" (p), [q] "+r" (q), [top] "+r" (top), [bottom] "+r" (bottom),
                       [w] "=&r" (w), [x] "=&r" (x), [u] "=&r" (u), [pr] "=&r" (pr),
                       "+m" (BYTES(d,64))
                     : [m] "r" (0xff00ff00u), [l] "r" (0x00ff00ffu), [k] "r" (0x04000400u),
                       "m" (BYTES_IN(c,256))
                     : "r0", "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7", "fr8", "fr9",
                       "fr10", "fr11", "fr12", "fr13", "fr14", "fr15", "fpul", "t");
    (void)pr;
}
#endif
INLINE void idct(const dcm_video_t *v, float *c, word_t *d, uint32_t mask, int intra) {
    unsigned groups = mask >> 8 & 15;
    if (!(mask & 0x1000)) {
        /* Only the first column: each row one value */
        use(&v->even);
        vec4_t e = FTRV(((vec4_t){.x = c[0], .y = c[4], .z = c[8], .w = c[12]}));
        use(&v->odd);
        vec4_t o = FTRV(((vec4_t){.x = c[16], .y = c[20], .z = c[24], .w = c[28]}));
        const float k = 0.353553391f;
        int y[8] = {I((e.x+o.x)*k),I((e.y+o.y)*k),I((e.z+o.z)*k),I((e.w+o.w)*k),
                    I((e.w-o.w)*k),I((e.z-o.z)*k),I((e.y-o.y)*k),I((e.x-o.x)*k)};
        c[0] = c[4] = c[8] = c[12] = c[16] = c[20] = c[24] = c[28] = 0;
        for (unsigned r = 0; r < 8; ++r, d += 2)
            if (intra) fill(d,2,clip(y[r]));
            else { uint32_t a = LANES(y[r]-1024,y[r]-1024); add_lanes(d,a,a); add_lanes(d+1,a,a); }
        return;
    }
    if (!(mask & 0x2000)) {
        /* Only the first row: every row the same */
        use(&v->even);
        vec4_t e = FTRV(*(const vec4_t *)c);
        use(&v->odd);
        vec4_t o = FTRV(*(const vec4_t *)(c+32));
        const float k = 0.353553391f;
        int x0 = I((e.x+o.x)*k), x1 = I((e.y+o.y)*k), x2 = I((e.z+o.z)*k), x3 = I((e.w+o.w)*k);
        int x4 = I((e.w-o.w)*k), x5 = I((e.z-o.z)*k), x6 = I((e.y-o.y)*k), x7 = I((e.x-o.x)*k);
        c[0] = c[1] = c[2] = c[3] = c[32] = c[33] = c[34] = c[35] = 0;
        if (intra) {
            put(d,x0,x1,x2,x3,1); put(d+1,x4,x5,x6,x7,1);
            for (unsigned r = 1; r < 8; ++r) { d[r*2] = d[0]; d[r*2+1] = d[1]; }
        } else {
            uint32_t a0 = LANES(x0-1024,x2-1024), b0 = LANES(x1-1024,x3-1024);
            uint32_t a1 = LANES(x4-1024,x6-1024), b1 = LANES(x5-1024,x7-1024);
            for (unsigned r = 0; r < 8; ++r, d += 2) { add_lanes(d,a0,b0); add_lanes(d+1,a1,b1); }
        }
        return;
    }
#ifdef _arch_dreamcast
    idct_passes(v,c,groups);
    xmtrx_holds = &hadamard;
    hadamard_pixels(c,d,intra);
    zero_groups(c,groups);
#else
    /* Pass 1, in place */
    if (groups & 3) {
        use(&v->even);
        APPLY_STORE(c,c);
        if (groups & 2) APPLY_STORE(c+16,c+16);
    }
    if (groups & 12) {
        use(&v->odd);
        if (groups & 4) APPLY_STORE(c+32,c+32);
        if (groups & 8) APPLY_STORE(c+48,c+48);
    }
    /* Pass 2, in place: a over E of the even rows, b their O, c the odd rows' E, d their O (a
     * group without coefficients is zero already) */
    LOAD((const matrix_t *)c); APPLY_STORE(c,v->down_even.elem);
    if (groups & 4) { LOAD((const matrix_t *)(c+32)); APPLY_STORE(c+32,v->down_even.elem); }
    if (groups & 2) { LOAD((const matrix_t *)(c+16)); APPLY_STORE(c+16,v->down_odd.elem); }
    if (groups & 8) { LOAD((const matrix_t *)(c+48)); APPLY_STORE(c+48,v->down_odd.elem); }
    xmtrx_holds = NULL;
    const float *a = c, *cc = c+16, *b = c+32, *dd = c+48;
    word_t *top = d, *bottom = d+14;
    for (unsigned r = 0; r < 4; ++r, top += 2, bottom -= 2) {
        float a0 = *a++, a1 = *a++, a2 = *a++, a3 = *a++, b0 = *b++, b1 = *b++, b2 = *b++, b3 = *b++;
        float c0 = *cc++, c1 = *cc++, c2 = *cc++, c3 = *cc++, d0 = *dd++, d1 = *dd++, d2 = *dd++, d3 = *dd++;
        float s0 = a0+b0, s1 = a1+b1, s2 = a2+b2, s3 = a3+b3;
        float t0 = c0+d0, t1 = c1+d1, t2 = c2+d2, t3 = c3+d3;
        put(top,I(s0+t0),I(s1+t1),I(s2+t2),I(s3+t3),intra);
        put(bottom,I(s0-t0),I(s1-t1),I(s2-t2),I(s3-t3),intra);
        float m0 = a0-b0, m1 = a1-b1, m2 = a2-b2, m3 = a3-b3;
        float n0 = c0-d0, n1 = c1-d1, n2 = c2-d2, n3 = c3-d3;
        put(top+1,I(m3+n3),I(m2+n2),I(m1+n1),I(m0+n0),intra);
        put(bottom+1,I(m3-n3),I(m2-n2),I(m1-n1),I(m0-n0),intra);
    }
    for (unsigned g = 0; g < 4; ++g)
        if (groups & 1 << g) {
            uint32_t *z = (uint32_t *)(c+(g & 1)*16+(g >> 1)*32);
            z[0] = z[1] = z[2] = z[3] = z[4] = z[5] = z[6] = z[7] = 0;
            z[8] = z[9] = z[10] = z[11] = z[12] = z[13] = z[14] = z[15] = 0;
        }
#endif
}
#undef I
NOINLINE void idct_intra(const dcm_video_t *v, float *c, word_t *d, uint32_t mask) { idct(v,c,d,mask,1); }
NOINLINE void idct_add(const dcm_video_t *v, float *c, word_t *d, uint32_t mask) { idct(v,c,d,mask,0); }
static const uint16_t block_offset[6] = {128,192,256,320,0,64}; /* in the macroblock */
/* The coded blocks (pattern bit 32 >> i: block i, with mask[i] its groups) to the macroblock,
 * intra or added to the prediction in it; the coefficients back to zero */
static void reconstruct(dcm_video_t *v, unsigned pattern, const uint32_t *mask, int intra) {
    for (unsigned i = 0; i < 6; ++i) {
        if (!(pattern & 32 >> i)) continue;
        float *c = v->coefficients[i];
        word_t *d = (word_t *)(v->mb+block_offset[i]);
        if (!(mask[i] & 0x3000)) {
            int value = (int)(c[0]*0.125f);
            c[0] = 0;
            if (intra) fill(d,16,clip(value));
            else add_dc(d,16,value-1024);
        } else if (intra) idct_intra(v,c,d,mask[i]);
        else idct_add(v,c,d,mask[i]);
    }
}

/* Motion compensation, four pixels a word (little-endian), into a buffer in the macroblock's
 * layout (8x8 blocks, each 64-byte aligned): the source is read as aligned words (up to 4 bytes
 * past what's used) and shifted into place. Half pel both ways is an average of averages, the
 * first rounding down and the second up: close, not exact. With both directions (B pictures)
 * each is predicted, and the two averaged. */
INLINE uint32_t average2(uint32_t a, uint32_t b) { return (a | b)-((a ^ b) >> 1 & 0x7f7f7f7f); }
INLINE uint32_t average_down(uint32_t a, uint32_t b) { return (a & b)+((a ^ b) >> 1 & 0x7f7f7f7f); }
/* An 8x8 block from s to d (rows of 8): copied, half pel across, down, or both; mask is
 * 0x7f7f7f7f */
typedef void mc_function(word_t *d, const uint8_t *s, unsigned stride, uint32_t mask);
#ifdef _arch_dreamcast
/* In asm, small for the instruction cache. d is in r0, the block done when it reaches a 64-byte
 * boundary; a row is the aligned words w0-w2 at w (r5), the row two on prefetched (r7 or r12).
 * With k the source's byte offset, p's two words are w0 >> 8k | w1 << 32-8k and w1 >> 8k |
 * w2 << 32-8k: shld counts r1 -8k and r2 32-8k, r2 -32 when k is 0 (which shld takes to 0). q,
 * a byte on, is the same with r3 -8k-8 and r4 24-8k. r13 is spent. */
void mc_copy(word_t *, const uint8_t *, unsigned, uint32_t) __asm__("_dcm_mc_copy");
void mc_across(word_t *, const uint8_t *, unsigned, uint32_t) __asm__("_dcm_mc_across");
void mc_down(word_t *, const uint8_t *, unsigned, uint32_t) __asm__("_dcm_mc_down");
void mc_both(word_t *, const uint8_t *, unsigned, uint32_t) __asm__("_dcm_mc_both");
__asm__(
    ".macro dcm_mc_start\n" /* r0 d, r1 k, r5 w */
    "mov r4,r0\n" "mov r5,r1\n" "mov #3,r2\n" "and r2,r1\n" "sub r1,r5\n"
    ".endm\n"
    ".macro dcm_mc_shifts across\n"
    "shll2 r1\n" "shll r1\n"
    ".if \\across\n" "mov #24,r4\n" "sub r1,r4\n" ".endif\n"
    "mov #32,r2\n" "sub r1,r2\n" "tst r1,r1\n" "bf 1f\n" "mov #-32,r2\n" "1: neg r1,r1\n"
    ".if \\across\n" "mov r1,r3\n" "add #-8,r3\n" ".endif\n"
    ".endm\n"
    ".macro dcm_mc_ahead to\n" /* the prefetch pointer, two rows on */
    "mov r6,\\to\n" "shll \\to\n" "add r5,\\to\n"
    ".endm\n"
    ".macro dcm_mc_load\n" /* w0-w2 to r8-r10 */
    "mov.l @r5,r8\n" "mov.l @(4,r5),r9\n" "pref @r12\n" "mov.l @(8,r5),r10\n" "add r6,r5\n"
    "add r6,r12\n"
    ".endm\n"
    ".macro dcm_mc_p a, b, p\n" /* p from a and b */
    "mov \\a,\\p\n" "shld r1,\\p\n" "mov \\b,r13\n" "shld r2,r13\n" "or r13,\\p\n"
    ".endm\n"
    ".macro dcm_mc_q a, b\n" /* a to q from a and b */
    "shld r3,\\a\n" "mov \\b,r13\n" "shld r4,r13\n" "or r13,\\a\n"
    ".endm\n"
    ".macro dcm_mc_up a, b\n" /* a to (a+b+1)/2 by byte */
    "mov \\a,r13\n" "or \\b,\\a\n" "xor \\b,r13\n" "shlr r13\n" "and r7,r13\n" "sub r13,\\a\n"
    ".endm\n"
    ".macro dcm_mc_halve a, b\n" /* a to (a+b)/2 by byte */
    "mov \\a,r13\n" "and \\b,\\a\n" "xor \\b,r13\n" "shlr r13\n" "and r7,r13\n" "add r13,\\a\n"
    ".endm\n"
    ".macro dcm_mc_push\n"
    "mov.l r8,@-r15\n" "mov.l r9,@-r15\n" "mov.l r10,@-r15\n" "mov.l r11,@-r15\n"
    "mov.l r12,@-r15\n" "mov.l r13,@-r15\n"
    ".endm\n"
    ".macro dcm_mc_pop\n"
    "mov.l @r15+,r13\n" "mov.l @r15+,r12\n" "mov.l @r15+,r11\n" "mov.l @r15+,r10\n"
    "mov.l @r15+,r9\n" "rts\n" "mov.l @r15+,r8\n"
    ".endm\n"
    ".macro dcm_mc_next\n"
    "add #8,r0\n" "tst #63,r0\n"
    ".endm\n"
    /* Copied: k 0 as it is, k 2 by xtrct, 1 and 3 shifted (r7 the prefetch pointer) */
    ".text\n" ".balign 32\n" ".global _dcm_mc_copy\n"
    "_dcm_mc_copy:\n"
    "dcm_mc_start\n" "dcm_mc_ahead r7\n" "tst r1,r1\n" "bt 3f\n" "mov #2,r2\n" "cmp/eq r2,r1\n"
    "bt 2f\n" "dcm_mc_shifts 0\n" "mov.l r8,@-r15\n"
    "1: mov.l @r5,r3\n" "mov.l @(4,r5),r4\n" "pref @r7\n" "shld r1,r3\n" "mov r4,r8\n"
    "shld r2,r8\n" "or r8,r3\n" "mov.l @(8,r5),r8\n" "add r6,r5\n" "add r6,r7\n" "shld r1,r4\n"
    "shld r2,r8\n" "or r8,r4\n" "mov.l r3,@r0\n" "mov.l r4,@(4,r0)\n" "dcm_mc_next\n" "bf 1b\n"
    "rts\n" "mov.l @r15+,r8\n"
    "2: mov.l @r5,r1\n" "mov.l @(4,r5),r2\n" "mov.l @(8,r5),r3\n" "pref @r7\n" "add r6,r5\n"
    "add r6,r7\n" "xtrct r2,r1\n" "xtrct r3,r2\n" "mov.l r1,@r0\n" "mov.l r2,@(4,r0)\n"
    "dcm_mc_next\n" "bf 2b\n" "rts\n" "nop\n"
    "3: mov.l @r5,r1\n" "mov.l @(4,r5),r2\n" "pref @r7\n" "add r6,r5\n" "add r6,r7\n"
    "mov.l r1,@r0\n" "mov.l r2,@(4,r0)\n" "dcm_mc_next\n" "bf 3b\n" "rts\n" "nop\n"
    /* Across: p and q averaged */
    ".balign 32\n" ".global _dcm_mc_across\n"
    "_dcm_mc_across:\n"
    "dcm_mc_push\n" "dcm_mc_start\n" "dcm_mc_shifts 1\n" "dcm_mc_ahead r12\n"
    "1: dcm_mc_load\n"
    "dcm_mc_p r8,r9,r11\n" "dcm_mc_q r8,r9\n" "dcm_mc_up r11,r8\n" "mov.l r11,@r0\n"
    "dcm_mc_p r9,r10,r11\n" "dcm_mc_q r9,r10\n" "dcm_mc_up r11,r9\n" "mov.l r11,@(4,r0)\n"
    "dcm_mc_next\n" "bf 1b\n" "dcm_mc_pop\n"
    /* Down: each row's p averaged with the one before's (r3, r4) */
    ".balign 32\n" ".global _dcm_mc_down\n"
    "_dcm_mc_down:\n"
    "dcm_mc_push\n" "dcm_mc_start\n" "dcm_mc_shifts 0\n" "dcm_mc_ahead r12\n"
    "dcm_mc_load\n" "dcm_mc_p r8,r9,r3\n" "dcm_mc_p r9,r10,r4\n"
    "1: dcm_mc_load\n"
    "dcm_mc_p r8,r9,r11\n" "dcm_mc_up r3,r11\n" "mov.l r3,@r0\n" "mov r11,r3\n"
    "dcm_mc_p r9,r10,r11\n" "dcm_mc_up r4,r11\n" "mov.l r4,@(4,r0)\n" "mov r11,r4\n"
    "dcm_mc_next\n" "bf 1b\n" "dcm_mc_pop\n"
    /* Both: p and q halved, then averaged with the row before's (on the stack) */
    ".balign 32\n" ".global _dcm_mc_both\n"
    "_dcm_mc_both:\n"
    "dcm_mc_push\n" "add #-8,r15\n" "dcm_mc_start\n" "dcm_mc_shifts 1\n" "dcm_mc_ahead r12\n"
    "dcm_mc_load\n"
    "dcm_mc_p r8,r9,r11\n" "dcm_mc_q r8,r9\n" "dcm_mc_halve r11,r8\n" "mov.l r11,@r15\n"
    "dcm_mc_p r9,r10,r11\n" "dcm_mc_q r9,r10\n" "dcm_mc_halve r11,r9\n" "mov.l r11,@(4,r15)\n"
    "1: dcm_mc_load\n"
    "dcm_mc_p r8,r9,r11\n" "dcm_mc_q r8,r9\n" "dcm_mc_halve r11,r8\n" "mov.l @r15,r8\n"
    "mov.l r11,@r15\n" "dcm_mc_up r8,r11\n" "mov.l r8,@r0\n"
    "dcm_mc_p r9,r10,r11\n" "dcm_mc_q r9,r10\n" "dcm_mc_halve r11,r9\n" "mov.l @(4,r15),r8\n"
    "mov.l r11,@(4,r15)\n" "dcm_mc_up r8,r11\n" "mov.l r8,@(4,r0)\n"
    "dcm_mc_next\n" "bf 1b\n" "add #8,r15\n" "dcm_mc_pop\n");
#else
/* 8 pixels of the source row at w, shift bits along (0 when aligned), as two words; half pel
 * across (half bit 0): averaged with the 8 one along */
INLINE void source_row(const word_t *w, unsigned shift, int aligned, unsigned half, uint32_t *v) {
    uint32_t a = w[0], b = w[1], p0, p1, c = 0;
    if (aligned) { p0 = a; p1 = b; }
    else { c = w[2]; p0 = a >> shift | b << (32-shift); p1 = b >> shift | c << (32-shift); }
    if (!(half & 1)) { v[0] = p0; v[1] = p1; return; }
    if (aligned) c = w[2];
    uint32_t q0 = p0 >> 8 | p1 << 24, q1 = p1 >> 8 | (c >> shift) << 24;
    if (half & 2) { v[0] = average_down(p0,q0); v[1] = average_down(p1,q1); }
    else { v[0] = average2(p0,q0); v[1] = average2(p1,q1); }
}
INLINE void mc8(word_t *d, const uint8_t *s, unsigned stride, unsigned half, int aligned) {
    unsigned shift = 8*((uintptr_t)s & 3);
    const word_t *w = (const word_t *)(s-((uintptr_t)s & 3));
    stride /= 4;
    uint32_t v[2];
    if (half & 2) { source_row(w,shift,aligned,half,v); w += stride; }
    for (unsigned y = 0; y < 8; ++y, w += stride, d += 2) {
        uint32_t n[2];
        source_row(w,shift,aligned,half,n);
        for (unsigned i = 0; i < 2; ++i) {
            d[i] = half & 2 ? average2(v[i],n[i]) : n[i];
            v[i] = n[i];
        }
    }
}
#define MC(name, half) static void name(word_t *d, const uint8_t *s, unsigned stride, uint32_t mask) { \
    (void)mask; if ((uintptr_t)s & 3) mc8(d,s,stride,half,0); else mc8(d,s,stride,half,1); }
MC(mc_copy,0) MC(mc_across,1) MC(mc_down,2) MC(mc_both,3)
#endif
static mc_function *const mc[4] = {mc_copy,mc_across,mc_down,mc_both};
/* The same for a block reaching outside the picture (from x, y in the plane): its edges repeat */
static int clamp_position(int p, int limit) { return p < 0 ? 0 : p >= limit ? limit-1 : p; }
static void mc_clamped(uint8_t *d, const uint8_t *s, unsigned stride, int width, int height,
                       int x, int y, unsigned half) {
    for (int j = 0; j < 8; ++j, d += 8)
        for (int i = 0; i < 8; ++i) {
            int x0 = clamp_position(x+i,width), x1 = clamp_position(x+i+(int)(half & 1),width);
            int y0 = clamp_position(y+j,height)*(int)stride;
            int y1 = clamp_position(y+j+(int)(half >> 1),height)*(int)stride;
            d[i] = (uint8_t)((s[y0+x0]+s[y0+x1]+s[y1+x0]+s[y1+x1]+2u) >> 2);
        }
}
/* n x n (16: luma's four blocks, or 8) to d from the plane (width x height coded) at (px, py)
 * moved by (dx, dy) half pels, negative positions rounding down */
INLINE void predict_plane(uint8_t *d, const uint8_t *plane, unsigned stride, int width,
                          int height, int px, int py, unsigned n, int dx, int dy) {
    int sx = px+(dx >> 1), sy = py+(dy >> 1);
    unsigned half = (unsigned)(dx & 1) | (unsigned)(dy & 1) << 1;
    if (sx < 0 || sy < 0 || sx+(int)n+(dx & 1) > width || sy+(int)n+(dy & 1) > height) {
        for (unsigned b = 0; b < n*n/64; ++b)
            mc_clamped(d+b*64,plane,stride,width,height,sx+(int)(b & 1)*8,sy+(int)(b >> 1)*8,half);
        return;
    }
    const uint8_t *s = plane+(size_t)sy*stride+(unsigned)sx;
    mc_function *f = mc[half];
    word_t *w = (word_t *)d;
    f(w,s,stride,0x7f7f7f7f);
    if (n == 16) {
        f(w+16,s+8,stride,0x7f7f7f7f);
        f(w+32,s+8*stride,stride,0x7f7f7f7f);
        f(w+48,s+8*stride+8,stride,0x7f7f7f7f);
    }
}
/* Macroblock (x, y) to m (in its layout) from a reference moved by (mx, my); chroma vectors
 * are luma's halved toward zero */
static void predict_from(dcm_video_t *v, uint8_t *m, unsigned x, unsigned y, const uint8_t *frame,
                         int mx, int my) {
    int width = (int)v->mb_width*16, height = (int)v->mb_height*16;
    unsigned chroma = v->stride/2;
    predict_plane(m+128,frame,v->stride,width,height,(int)x*16,(int)y*16,16,mx,my);
    predict_plane(m,frame+v->luma,chroma,width/2,height/2,(int)x*8,(int)y*8,8,mx/2,my/2);
    predict_plane(m+64,frame+v->luma+v->luma/4,chroma,width/2,height/2,(int)x*8,(int)y*8,8,
                  mx/2,my/2);
}
/* mode bit 8 forward, 4 backward (both: their average) */
static void predict(dcm_video_t *v, unsigned x, unsigned y, unsigned mode) {
    ENTER(DCM_MOTION);
    unsigned b = v->picture_type == 3;
    if (mode & 8) predict_from(v,v->mb,x,y,b ? v->past : v->future,
                               v->motion[0][0]*(1 << v->full_pel[0]),v->motion[0][1]*(1 << v->full_pel[0]));
    if (mode & 4) {
        predict_from(v,mode & 8 ? v->back : v->mb,x,y,v->future,v->motion[1][0]*(1 << v->full_pel[1]),
                     v->motion[1][1]*(1 << v->full_pel[1]));
        if (mode & 8) {
            word_t *d = (word_t *)v->mb;
            const word_t *back = (const word_t *)v->back;
#pragma GCC unroll 4
            for (unsigned i = 0; i < 96; ++i) d[i] = average2(d[i],back[i]);
        }
    }
    ENTER(DCM_BITS);
}
static void motion_vector(dcm_video_t *v, bits_t *b, unsigned direction) {
    unsigned r = v->f_code[direction] ? (unsigned)v->f_code[direction]-1 : 0;
    int scale = 1 << r;
    for (unsigned axis = 0; axis < 2; ++axis) {
        int code = vlc(b,v->vlc.motion,MOTION_P), delta = 0;
        if (code) {
            delta = (abs(code)-1)*scale+(r ? (int)get(b,r) : 0)+1;
            if (code < 0) delta = -delta;
        }
        int value = v->motion[direction][axis]+delta;
        if (value < -16*scale) value += 32*scale;
        if (value >= 16*scale) value -= 32*scale;
        v->motion[direction][axis] = value;
    }
}

/* The macroblock out, and into the reference being decoded (I and P pictures): its lines
 * written whole, a line of luma two macroblocks' (the one before in back), of chroma four's (the
 * first two staged); past a row's end, the padding gets whatever */
#ifdef _arch_dreamcast
/* Through the store queues: no line read first, and none of the cache's half for the references
 * taken. A line's cached copy (from the frame being read as a reference before) is dropped. All
 * of a column's lines go to the same queue (strides are multiples of 64). */
static void references_lock(dcm_video_t *v) {
    if (v->sq) return;
    sq_lock(v->current);
    v->sq = 1;
}
static void references_unlock(dcm_video_t *v) {
    if (!v->sq) return;
    sq_wait();
    sq_unlock();
    v->sq = 0;
}
/* q is the line's queue address plus 32, filled downward (the first loaded stored first, a pair
 * being ready two on), then sent; d the cached line, then each on by stride */
#define SEND_LINE \
    "fmov.d dr6,@-%[q]\n\t" "fmov.d dr4,@-%[q]\n\t" "fmov.d dr2,@-%[q]\n\t" \
    "fmov.d dr0,@-%[q]\n\t" "pref @%[q]\n\t" "ocbi @%[d]\n\t" "add %[step],%[q]\n\t" \
    "add %[stride],%[d]\n\t"
/* A row: Y0 or Y2's 8 bytes then Y1 or Y3's (64 on, r0), of a then b */
#define LUMA_LINE \
    "fmov.d @(r0,%[b]),dr6\n\t" "fmov.d @%[b]+,dr4\n\t" "fmov.d @(r0,%[a]),dr2\n\t" \
    "fmov.d @%[a]+,dr0\n\t" SEND_LINE
/* Loops, not unrolled: the instruction cache is small and has the rest of a macroblock's in it */
NOINLINE void store_luma(uint8_t *d, const uint8_t *left, const uint8_t *right, unsigned stride) {
    const uint8_t *a = left+128, *b = right+128;
    uint32_t *q = SQ_MASK_DEST(d)+8;
    unsigned step = stride+32, halves = 2, n;
    /* Y0 and Y1, then Y2 and Y3 */
    __asm__ volatile("fschg\n" "1:\n\t" "mov #8,%[n]\n" "2:\n\t" LUMA_LINE "dt %[n]\n\t" "bf 2b\n\t"
                     "add #64,%[a]\n\t" "dt %[h]\n\t" "bf/s 1b\n\t" "add #64,%[b]\n\t" "fschg\n"
                     : [a] "+r" (a), [b] "+r" (b), [q] "+r" (q), [d] "+r" (d), [h] "+r" (halves),
                       [n] "=&r" (n), "+m" (BYTES(d,))
                     : [stride] "r" (stride), [step] "r" (step), "z" (64),
                       "m" (BYTES_IN(left,384)), "m" (BYTES_IN(right,384))
                     : "t", "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7");
}
/* A row of Cb (Cr after 8, a plane on): 8 bytes from each of s0-s3 */
#define CHROMA_LINE \
    "fmov.d @%[s3]+,dr6\n\t" "fmov.d @%[s2]+,dr4\n\t" "fmov.d @%[s1]+,dr2\n\t" \
    "fmov.d @%[s0]+,dr0\n\t" SEND_LINE
NOINLINE void store_chroma(uint8_t *d, const uint8_t *s0, const uint8_t *s1, const uint8_t *s2,
                           const uint8_t *s3, unsigned stride, unsigned plane) {
    uint32_t *q = SQ_MASK_DEST(d)+8;
    unsigned step = stride+32, jump = plane-8*stride, halves = 2, n;
    __asm__ volatile("fschg\n" "1:\n\t" "mov #8,%[n]\n" "2:\n\t" CHROMA_LINE "dt %[n]\n\t" "bf 2b\n\t"
                     "add %[jump],%[q]\n\t" "dt %[h]\n\t" "bf/s 1b\n\t" "add %[jump],%[d]\n\t" "fschg\n"
                     : [s0] "+r" (s0), [s1] "+r" (s1), [s2] "+r" (s2), [s3] "+r" (s3),
                       [q] "+r" (q), [d] "+r" (d), [h] "+r" (halves), [n] "=&r" (n), "+m" (BYTES(d,))
                     : [stride] "r" (stride), [step] "r" (step), [jump] "r" (jump),
                       "m" (BYTES_IN(s0,128)), "m" (BYTES_IN(s1,128)), "m" (BYTES_IN(s2,128)),
                       "m" (BYTES_IN(s3,128))
                     : "t", "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7");
}
/* A macroblock's chroma, 128 bytes, to d */
NOINLINE void stage_chroma(uint8_t *d, const uint8_t *s) {
    unsigned n = 4;
    __asm__("fschg\n" "1:\n\t"
                     "fmov.d @%[s]+,dr0\n\t" "fmov.d @%[s]+,dr2\n\t" "fmov.d @%[s]+,dr4\n\t"
                     "fmov.d @%[s]+,dr6\n\t" "add #32,%[d]\n\t" "fmov.d dr6,@-%[d]\n\t"
                     "fmov.d dr4,@-%[d]\n\t" "fmov.d dr2,@-%[d]\n\t" "fmov.d dr0,@-%[d]\n\t"
                     "add #32,%[d]\n\t" "dt %[n]\n\t" "bf 1b\n\t" "fschg\n"
                     : [s] "+r" (s), [d] "+r" (d), [n] "+r" (n), "=m" (BYTES(d,128))
                     : "m" (BYTES_IN(s,128))
                     : "t", "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7");
}
#else
#define references_lock(v) ((void)(v))
#define references_unlock(v) ((void)(v))
static void store_luma(uint8_t *d, const uint8_t *left, const uint8_t *right, unsigned stride) {
    for (unsigned r = 0; r < 16; ++r, d += stride) {
        unsigned o = 128+(r >> 3)*128+(r & 7)*8;
        memcpy(d,left+o,8); memcpy(d+8,left+o+64,8);
        memcpy(d+16,right+o,8); memcpy(d+24,right+o+64,8);
    }
}
static void store_chroma(uint8_t *d, const uint8_t *s0, const uint8_t *s1, const uint8_t *s2,
                         const uint8_t *s3, unsigned stride, unsigned plane) {
    for (unsigned r = 0; r < 16; ++r) {
        uint8_t *line = d+(r >> 3)*plane+(r & 7)*stride;
        memcpy(line,s0+r*8,8); memcpy(line+8,s1+r*8,8);
        memcpy(line+16,s2+r*8,8); memcpy(line+24,s3+r*8,8);
    }
}
static void stage_chroma(uint8_t *d, const uint8_t *s) { memcpy(d,s,128); }
#endif
static void store(dcm_video_t *v, unsigned x, unsigned y, const uint8_t *m) {
    unsigned stride = v->stride, chroma = stride/2, k = x & 3, last = x+1 == v->mb_width;
    if (x & 1 || last)
        store_luma(v->current+(size_t)y*16*stride+(x & ~1u)*16,x & 1 ? v->back : m,m,stride);
    if (k < 2 && !last) stage_chroma(v->chroma[k],m);
    else if (k == 3 || last)
        store_chroma(v->current+v->luma+(size_t)y*8*chroma+(x & ~3u)*8,k ? v->chroma[0] : m,
                     k == 1 ? m : v->chroma[1],k == 3 ? v->back : m,m,chroma,
                     (unsigned)(v->luma/4));
}
/* Then the two buffers swap */
static void emit(dcm_video_t *v, unsigned x, unsigned y) {
    ENTER(DCM_OUTPUT);
    uint8_t *m = v->mb;
    if (v->picture_type != 3) store(v,x,y,m);
    if (v->slot >= 0) {
        ENTER(DCM_OUTSIDE);
        v->output.macroblock(v->user,m,x,y);
    }
    v->mb = v->back; v->back = m;
    ENTER(DCM_BITS);
}
/* Macroblocks no slice had, up to until: the latest reference's, or grey */
static void conceal(dcm_video_t *v, unsigned until) {
    for (; v->address < until; ++v->address) {
        unsigned x = v->address%v->mb_width, y = v->address/v->mb_width;
        if (v->references) predict_from(v,v->mb,x,y,v->future,0,0);
        else memset(v->mb,128,sizeof *v->built);
        emit(v,x,y);
    }
}

static int show(dcm_video_t *v, int slot) {
    ENTER(DCM_OUTSIDE);
    int stop = v->output.show(v->user,slot);
    ENTER(DCM_BITS);
    return stop ? fail(v,"stopped by the output") : 0;
}
static int show_held(dcm_video_t *v) {
    int slot = v->held;
    v->held = -1;
    return slot >= 0 ? show(v,slot) : 0;
}
/* A B picture shows as it's done; an I or P one when the next I or P starts (the B pictures
 * before it in display order come between) */
static int finish_picture(dcm_video_t *v) {
    unsigned type = v->picture_type;
    if (!type) return 0;
    conceal(v,v->mb_count);
    references_unlock(v);
    v->picture_type = 0;
    if (type == 3) return v->slot >= 0 ? show(v,v->slot) : 0;
    uint8_t *spare = v->past;
    v->past = v->future; v->future = v->current; v->current = spare;
    if (v->references < 2) ++v->references;
    v->held = v->slot;
    return 0;
}
static int flush(dcm_video_t *v) {
    v->references = 0;
    return show_held(v);
}

static int sequence(dcm_video_t *v, bits_t *b) {
    unsigned width = get(b,12), height = get(b,12);
    skip(b,4+4); skip(b,9); skip(b,9); skip(b,1+10+1); /* aspect, rate, bit rate, marker, VBV buffer, constrained */
    memcpy(v->intra_quant,default_intra_quant,64);
    if (get(b,1)) for (int i = 0; i < 64; ++i) v->intra_quant[zigzag[i]] = (uint8_t)get(b,8);
    memset(v->non_intra_quant,16,64);
    if (get(b,1)) for (int i = 0; i < 64; ++i) v->non_intra_quant[zigzag[i]] = (uint8_t)get(b,8);
    for (unsigned i = 0; i < 64; ++i) {
        v->quant[0][i] = v->intra_quant[zigzag[i]]/8.0f;
        v->quant[1][i] = v->non_intra_quant[zigzag[i]]/16.0f;
    }
    v->scale_of[0] = v->scale_of[1] = ~0u;
    if (v->current) return width == v->width && height == v->height ? 0 : fail(v,"the size changed");
    v->width = width; v->height = height;
    v->mb_width = (width+15)/16; v->mb_height = (height+15)/16;
    v->mb_count = v->mb_width*v->mb_height;
    v->stride = (v->mb_width*16+63) & ~63u;
    v->luma = (size_t)v->stride*v->mb_height*16;
    v->frame_size = v->luma*3/2+64; /* motion compensation reads a little past */
    v->current = frame_allocate(v->frame_size);
    v->past = frame_allocate(v->frame_size);
    v->future = frame_allocate(v->frame_size);
    return v->current && v->past && v->future ? 0 : fail(v,"out of memory");
}
static int picture(dcm_video_t *v, bits_t *b) {
    skip(b,10); /* temporal reference */
    unsigned type = get(b,3);
    skip(b,16); /* VBV delay */
    if (type == 2 || type == 3) { v->full_pel[0] = (int)get(b,1); v->f_code[0] = (int)get(b,3); }
    if (type == 3) { v->full_pel[1] = (int)get(b,1); v->f_code[1] = (int)get(b,3); }
    /* P needs a reference decoded and B two (an open GOP's first B pictures don't have them) */
    if (!v->current || type < 1 || type > 3 || type > v->references+1) return 0;
    if (type < 3 && show_held(v)) return -1;
    ENTER(DCM_OUTSIDE);
    int slot = v->output.begin(v->user,type);
    ENTER(DCM_BITS);
    if (slot < 0 && type == 3) return 0; /* dropped */
    v->picture_type = type;
    v->slot = slot;
    v->address = 0;
    if (type < 3) references_lock(v);
    return 0;
}

/* A coefficient, its level and how far on from the last (p, 4(position+1)-256 of it) to c,
 * times its scale; its group into mask. 0 if it's past the block. */
INLINE int put_coefficient(float *c, const uint32_t *place, const float *scale, int *p,
                           uint32_t *mask, unsigned advance, int level) {
    if ((*p += (int)advance) > 0) return 0;
    uint32_t where = *(const uint32_t *)((const char *)place+252+*p);
    *mask |= where;
    *(float *)((char *)c+(where & 255)) = (float)level**(const float *)((const char *)scale+252+*p);
    return 1;
}
/* AC codes as put_coefficient's until a special one, whose entry comes back (its bits not
 * taken), or SPECIAL alone for one past the block */
#ifdef _arch_dreamcast
/* In asm, count less 17 (a refill when it's negative) and no check for the unit's end: the
 * bits past it are another unit's or the buffer's padding */
#define AC_CODES(LEVEL) \
    "1:\n\t" "mov %[bits],r0\n\t" "shld %[m23],r0\n\t" "shll2 r0\n\t" \
    "mov.l @(r0,%[ac]),r0\n\t" "tst #128,r0\n\t" "bf 9f\n\t" "extu.b r0,%[t]\n\t" \
    "shld %[t],%[bits]\n\t" "sub %[t],%[count]\n\t" "swap.w r0,%[lv]\n\t" "shlr8 r0\n\t" \
    "extu.b r0,r0\n\t" "add r0,%[p]\n\t" LEVEL "exts.b %[lv],%[lv]\n\t" "cmp/pl %[p]\n\t" \
    "bt 8f\n\t" "mov %[p],r0\n\t" "fmov.s @(r0,%[scale]),fr1\n\t" "mov.l @(r0,%[place]),%[t]\n\t" \
    "lds %[lv],fpul\n\t" "float fpul,fr0\n\t" "or %[t],%[mask]\n\t" "extu.b %[t],r0\n\t" \
    "fmul fr1,fr0\n\t" "fmov.s fr0,@(r0,%[c])\n\t" "cmp/pz %[count]\n\t" "bt 1b\n\t" \
    "mov.w @%[next]+,%[t]\n\t" "swap.b %[t],%[t]\n\t" "extu.w %[t],%[t]\n\t" "not %[count],%[lv]\n\t" \
    "shld %[lv],%[t]\n\t" "or %[t],%[bits]\n\t" "bra 1b\n\t" "add #16,%[count]\n" \
    "8:\n\t" "mov #64,r0\n\t" "add r0,r0\n" "9:\n"
INLINE int32_t ac_run(bits_t *b, int *p, uint32_t *mask, const int32_t *ac,
                        const uint32_t *place, const float *scale, float *c, int intra) {
    register int32_t e asm("r0");
    uint32_t bits = b->bits, t, lv;
    int count = b->count-17;
    const uint8_t *next = b->next;
    const char *placed = (const char *)place+252, *scaled = (const char *)scale+252;
#define AC_OPERANDS \
    : "=&z" (e), [bits] "+r" (bits), [count] "+r" (count), [next] "+r" (next), [p] "+r" (*p), \
      [mask] "+r" (*mask), [t] "=&r" (t), [lv] "=&r" (lv), "+m" (BYTES(c,256)) \
    : [ac] "r" (ac), [place] "r" (placed), [scale] "r" (scaled), [c] "r" (c), [m23] "r" (-23), \
      "m" (BYTES_IN(ac,2048)), "m" (BYTES_IN(place,256)), "m" (BYTES_IN(scale,256)), \
      "m" (BYTES_IN(b->next,)) \
    : "fr0", "fr1", "fpul", "t"
    if (intra) asm(AC_CODES("swap.b %[lv],%[lv]\n\t") AC_OPERANDS);
    else asm(AC_CODES("") AC_OPERANDS);
#undef AC_OPERANDS
    b->bits = bits; b->count = count+17; b->next = next;
    return e;
}
#else
INLINE int32_t ac_run(bits_t *b, int *p, uint32_t *mask, const int32_t *ac,
                        const uint32_t *place, const float *scale, float *c, int intra) {
    for (;;) {
        int32_t e = ac[b->bits >> 23];
        if (e & SPECIAL) return e;
        skip(b,(unsigned)e & 63);
        if (!put_coefficient(c,place,scale,p,mask,(unsigned)e >> 8 & 255,
                             intra ? (int8_t)(e >> 24) : (int8_t)(e >> 16)))
            return SPECIAL;
    }
}
#endif
/* A block's coefficients into c, dequantised (intra: the DC from its predictor), the rounding
 * in the DC; its groups (place's bits), the DC's always, or 0 if it's bad */
INLINE uint32_t block(bits_t *b, float *c, const float *scale, int *predictor,
                      const code_t *dc_table, const int32_t *ac, const uint32_t *place,
                      float dc_scale, int intra) {
    int p = -256;
    uint32_t mask = place[0];
    if (intra) {
        int size = vlc(b,dc_table,DC_P);
        if (size) {
            int delta = (int)get(b,(unsigned)size);
            if (!(delta >> (size-1))) delta -= (1 << size)-1;
            *predictor += delta;
        }
        c[0] = *predictor*dc_scale+8*INTRA_BIAS;
        p = -252;
    } else if (b->bits >> 31) { /* 1s: a first coefficient of 1 */
        c[0] = (b->bits << 1 >> 31 ? -3 : 3)*scale[0];
        skip(b,2);
        p = -252;
    }
    for (;;) {
        int32_t e = ac_run(b,&p,&mask,ac,place,scale,c,intra);
        unsigned kind = (unsigned)e & KIND, advance;
        int level;
        if (kind == (SPECIAL|END)) { skip(b,2); break; }
        if (kind == (SPECIAL|SUBTABLE)) {
            e = ac[(e >> 16)+(b->bits << 9 >> (32-(e & 63)))];
            if (e & SPECIAL) return 0;
            skip(b,(unsigned)e & 63);
            level = intra ? (int8_t)(e >> 24) : (int8_t)(e >> 16);
            advance = (unsigned)e >> 8 & 255;
        } else if (kind == (SPECIAL|ESCAPE)) { /* a 6-bit run, an 8 or 16-bit level */
            advance = 4*((b->bits >> 20 & 63)+1);
            skip(b,12);
            level = (int8_t)(b->bits >> 24);
            if (level & 127) skip(b,8);
            else { level = (int)(b->bits >> 16 & 255)-(level ? 256 : 0); skip(b,16); }
            if (!intra) level = 2*level+(level >> 31 | 1);
        } else return 0;
        if (!put_coefficient(c,place,scale,&p,&mask,advance,level)) return 0;
    }
    if (!intra) c[0] += 8*BIAS; /* after: a first coefficient could be the DC */
    return mask;
}
/* The coded blocks (pattern bit 32 >> i: block i), mask[i] each one's groups; 0 if one's bad
 * (some coefficients left in) */
INLINE int blocks(dcm_video_t *v, bits_t *bits, unsigned pattern, const float *scale,
                  int *predictor, uint32_t *mask, int intra) {
    bits_t b = *bits;
#pragma GCC unroll 1
    for (unsigned i = 0; i < 6; ++i)
        if ((pattern & 32 >> i) &&
            !(mask[i] = block(&b,v->coefficients[i],scale,predictor+(i < 4 ? 0 : i-3),
                              i < 4 ? v->vlc.dc_luma : v->vlc.dc_chroma,v->ac,v->place,
                              v->dc_scale,intra)))
            return 0;
    *bits = b;
    return 1;
}
NOINLINE int blocks_intra(dcm_video_t *v, bits_t *b, unsigned pattern, const float *scale,
                          int *predictor, uint32_t *mask) {
    return blocks(v,b,pattern,scale,predictor,mask,1);
}
NOINLINE int blocks_inter(dcm_video_t *v, bits_t *b, unsigned pattern, const float *scale,
                          uint32_t *mask) {
    return blocks(v,b,pattern,scale,NULL,mask,0);
}

/* A slice's macroblocks, each decoded, predicted, reconstructed and handed out. A bad one ends
 * the slice; what's missing is concealed. */
static int slice(dcm_video_t *v, bits_t *b, unsigned row) {
    unsigned type = v->picture_type;
    if (!type || row > v->mb_height) return 0;
    unsigned quant = get(b,5);
    while (get(b,1)) skip(b,8); /* extra information */
    int dc_reset = 128 << v->dc_precision;
    int predictor[3] = {dc_reset,dc_reset,dc_reset};
    memset(v->motion,0,sizeof v->motion);
    xmtrx_holds = NULL; /* the app's had it meanwhile */
    unsigned last_mode = 0, address = (row-1)*v->mb_width-1, width = v->mb_width;
    unsigned x = 0, y = 0; /* target's */
    for (int first = 1; more(b); first = 0) {
        unsigned increment = 0;
        int code;
        while ((code = vlc(b,v->vlc.address,ADDRESS_P)) == 34 || code == 35) /* stuffing, escape */
            if (code == 35) increment += 33;
        increment += (unsigned)code;
        unsigned target = address+increment;
        if (b->bad || !code || target >= v->mb_count || target < v->address) break;
        if (first) conceal(v,target);
        else if (increment > 1) {
            /* Skipped: P copies the reference, B repeats the last prediction */
            predictor[0] = predictor[1] = predictor[2] = dc_reset;
            if (type == 2) { memset(v->motion[0],0,sizeof v->motion[0]); last_mode = 8; }
            for (unsigned a = address+1; a < target; ++a) {
                if (++x == width) { x = 0; ++y; }
                predict(v,x,y,last_mode);
                emit(v,x,y);
            }
            v->address = target;
        }
        if (first) { x = target%width; y = target/width; }
        else if (++x == width) { x = 0; ++y; } /* the skipped ones took it to target-1 */
        address = target;
        int mode;
        if (type == 1) mode = get(b,1) ? 1 : get(b,1) ? 17 : -1;
        else mode = vlc(b,type == 2 ? v->vlc.p_type : v->vlc.b_type,TYPE_P);
        if (b->bad || mode < 0) break;
        if (mode & 16) quant = get(b,5);
        int intra = mode & 1;
        if (intra) memset(v->motion,0,sizeof v->motion);
        else {
            predictor[0] = predictor[1] = predictor[2] = dc_reset;
            if (mode & 8) motion_vector(v,b,0);
            if (mode & 4) motion_vector(v,b,1);
            if (type == 2 && !(mode & 8)) {
                memset(v->motion[0],0,sizeof v->motion[0]);
                mode |= 8;
            }
        }
        int pattern = mode & 2 ? vlc(b,v->vlc.pattern,PATTERN_P) : intra ? 63 : 0;
        if (b->bad) break;
        const float *scale = scale_for(v,!intra,quant);
        uint32_t mask[6];
        if (!(intra ? blocks_intra(v,b,(unsigned)pattern,scale,predictor,mask)
                    : blocks_inter(v,b,(unsigned)pattern,scale,mask))) {
            memset(v->coefficients,0,sizeof v->coefficients);
            break;
        }
        if (!intra) predict(v,x,y,(unsigned)mode);
        ENTER(DCM_IDCT);
        reconstruct(v,(unsigned)pattern,mask,intra);
        emit(v,x,y);
        v->address = target+1;
        last_mode = (unsigned)mode & 12;
    }
    ENTER(DCM_OUTSIDE);
    v->output.slice(v->user);
    ENTER(DCM_BITS);
    return 0;
}

/* A start code and what follows it, up to the next */
static int unit(dcm_video_t *v, const uint8_t *data, size_t size) {
    if (size < 4 || data[0] || data[1] || data[2] != 1) return 0;
    unsigned code = data[3];
    bits_t b;
    bits_init(&b,data+4,size-4);
    if ((code == 0 || code == 0xb3 || code == 0xb7 || code == 0xb8) && finish_picture(v)) return -1;
    if (code == 0) return picture(v,&b);
    else if (code <= 0xaf) return slice(v,&b,code);
    else if (code == 0xb3) return sequence(v,&b);
    else if (code == 0xb5) return fail(v,"MPEG-2 isn't supported");
    else if (code == 0xb7) return flush(v); /* sequence end */
    else if (code == 0xb2) {
        /* TMPGEnc's user data: its intra DC is 11-bit (the SFDs have it) */
        static const uint8_t tmpgenc[9] = {0,'T','M','P','G','E','X','S',0};
        for (size_t i = 4; i+sizeof tmpgenc <= size && i < 24; ++i)
            if (!memcmp(data+i,tmpgenc,sizeof tmpgenc)) { v->dc_precision = 3; v->dc_scale = 1; }
    }
    return 0;
}

dcm_video_t *dcm_video_create(const dcm_output_t *output, void *user) {
    size_t size = (sizeof(dcm_video_t)+63) & ~(size_t)63;
    dcm_video_t *v = allocate(64,size);
    if (!v) return NULL;
    memset(v,0,size);
    v->output = *output; v->user = user;
    v->dc_scale = 8;
    v->slot = v->held = -1;
    v->mb = v->built[0]; v->back = v->built[1];
    for (unsigned i = 0; i < 64; ++i) {
        unsigned row = zigzag[i] >> 3, column = zigzag[i] & 7;
        v->place[i] = ((column & 1)*32+(row & 1)*16+(row >> 1)*4+(column >> 1))*4 |
                      256u << ((column & 1)*2+(row & 1)) | (column ? 1u << 12 : 0) | (row ? 1u << 13 : 0);
    }
    /* even[k][j] = C(2j)/2 cos((2k+1) 2j pi/16), C(0) = 1/sqrt 2 and 1 otherwise; odd 2j+1 */
    for (unsigned k = 0; k < 4; ++k)
        for (unsigned j = 0; j < 4; ++j) {
            v->even.elem[j*4+k] = (j ? 0.5f : 0.353553391f)*cosf((2*k+1)*2*j*3.14159265f/16);
            v->odd.elem[j*4+k] = 0.5f*cosf((2*k+1)*(2*j+1)*3.14159265f/16);
        }
    for (unsigned i = 0; i < 16; ++i) {
        v->down_even.elem[i] = v->even.elem[(i & 3)*4+(i >> 2)];
        v->down_odd.elem[i] = v->odd.elem[(i & 3)*4+(i >> 2)];
    }
    for (int i = 0; i < 4096; ++i) {
        int x = i < 3072 ? i-1024 : 0;
        clip_table[i] = (uint8_t)(x < 0 ? 0 : x > 255 ? 255 : x);
    }
    code_t *t = v->codes;
#define TABLE(name, p) v->vlc.name = t, t += build_codes(t,p,name##_codes,sizeof name##_codes/sizeof *name##_codes)
    TABLE(address,ADDRESS_P); TABLE(dc_luma,DC_P); TABLE(dc_chroma,DC_P); TABLE(p_type,TYPE_P);
    TABLE(b_type,TYPE_P); TABLE(pattern,PATTERN_P); TABLE(motion,MOTION_P);
#undef TABLE
    if (t != v->codes+sizeof v->codes/sizeof *v->codes || build_ac(v->ac) != sizeof v->ac/sizeof *v->ac) abort();
    return v;
}
static int feed(dcm_video_t *v, const void *data, size_t size, int end) {
    /* Keep the unit not yet complete, then add the new bytes */
    if (v->start) {
        memmove(v->buffer,v->buffer+v->start,v->used-v->start);
        v->used -= v->start; v->scan -= v->start; v->start = 0;
    }
    /* With 4 zeros after it: the bit reader reads whole words */
    if (v->used+size+4 > v->capacity) {
        size_t capacity = v->capacity ? v->capacity : 65536;
        while (capacity < v->used+size+4) capacity *= 2;
        uint8_t *grown = realloc(v->buffer,capacity);
        if (!grown) return fail(v,"out of memory");
        v->buffer = grown; v->capacity = capacity;
    }
    if (size) memcpy(v->buffer+v->used,data,size);
    v->used += size;
    memset(v->buffer+v->used,0,4);
    /* A start code is 0 0 1: a third byte over 1 rules out it and the two before */
    while (v->scan+3 <= v->used) {
        const uint8_t *p = v->buffer+v->scan;
        if (p[2] > 1) v->scan += 3;
        else if (!p[2]) ++v->scan;
        else if (p[1] || p[0]) v->scan += 3;
        else {
            if (v->scan > v->start && unit(v,v->buffer+v->start,v->scan-v->start)) return -1;
            v->start = v->scan++;
        }
    }
    if (end) {
        if (unit(v,v->buffer+v->start,v->used-v->start) || finish_picture(v) || flush(v)) return -1;
        v->start = v->scan = v->used = 0;
    }
    return 0;
}
int dcm_video_feed(dcm_video_t *v, const void *data, size_t size, int end) {
    if (v->error) return -1;
    ENTER(DCM_BITS);
    int result = feed(v,data,size,end);
    ENTER(DCM_OUTSIDE);
    return result;
}
const char *dcm_video_error(const dcm_video_t *v) { return v->error; }
void dcm_video_destroy(dcm_video_t *v) {
    if (!v) return;
    references_unlock(v);
    frame_free(v->current,v->frame_size);
    frame_free(v->past,v->frame_size);
    frame_free(v->future,v->frame_size);
    free(v->buffer);
    release(v);
}
