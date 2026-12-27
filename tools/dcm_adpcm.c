/* dcm-adpcm channels output < samples: a movie's sound as the Dreamcast's sound chip plays it.
 * 16-bit little-endian samples in (interleaved), the AICA's 4-bit ADPCM out, low nibble first:
 * CHUNK samples of the first channel, then of the next, and so on, the last chunk filled with
 * silence. Each channel is one stream from start to end: the chip never starts again. dcm_pack.py
 * runs it. It keeps the PATHS best ways to have encoded what's so far, not only the best. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { CHUNK = 4096, PATHS = 12 };
typedef struct { int64_t error; int value, step; } state_t;

/* What the chip does with a nibble */
static state_t next(state_t s, int nibble) {
    static const int scale[8] = {230,230,230,230,307,409,512,614};
    int d = s.step*((nibble & 7)*2+1) >> 3;
    if (d > 32767) d = 32767;
    s.value += nibble & 8 ? -d : d;
    s.value = s.value > 32767 ? 32767 : s.value < -32768 ? -32768 : s.value;
    s.step = s.step*scale[nibble & 7] >> 8;
    s.step = s.step < 127 ? 127 : s.step > 24576 ? 24576 : s.step;
    return s;
}
static void encode(state_t *state, const int16_t *in, int stride, uint8_t *out) {
    static uint8_t from[CHUNK][PATHS], nibbles[CHUNK][PATHS];
    state_t path[PATHS] = {*state};
    int paths = 1;
    path[0].error = 0;
    for (int i = 0; i < CHUNK; ++i) {
        state_t best[PATHS];
        int count = 0, sample = in[i*stride];
        for (int p = 0; p < paths; ++p) {
            int d = sample-path[p].value, size = abs(d)*4/path[p].step;
            for (int n = size-1; n <= size+1; ++n) {
                int nibble = (n < 0 ? 0 : n > 7 ? 7 : n) | (d < 0 ? 8 : 0);
                if (n < 0) nibble ^= 8; /* the smallest step the other way */
                if (n > 7 && size > 7 && n != size) continue;
                state_t s = next(path[p],nibble);
                int64_t e = s.value-sample;
                s.error += e*e;
                int at = count, same = 0;
                for (int k = 0; k < count && !same; ++k) same = best[k].value == s.value && best[k].step == s.step && best[k].error <= s.error;
                if (same || (count == PATHS && s.error >= best[count-1].error)) continue;
                if (count < PATHS) ++count; else --at;
                for (; at > 0 && best[at-1].error > s.error; --at) {
                    best[at] = best[at-1]; from[i][at] = from[i][at-1]; nibbles[i][at] = nibbles[i][at-1];
                }
                best[at] = s; from[i][at] = (uint8_t)p; nibbles[i][at] = (uint8_t)nibble;
            }
        }
        memcpy(path,best,sizeof path);
        paths = count;
    }
    *state = path[0];
    memset(out,0,CHUNK/2);
    for (int i = CHUNK-1, p = 0; i >= 0; p = from[i][p], --i) out[i/2] |= (uint8_t)(nibbles[i][p] << (i & 1)*4);
}

int main(int argc, char **argv) {
    int channels = argc == 3 ? atoi(argv[1]) : 0;
    if (channels < 1 || channels > 2) { fprintf(stderr,"usage: dcm-adpcm 1|2 output < samples\n"); return 2; }
    FILE *out = fopen(argv[2],"wb");
    if (!out) { perror(argv[2]); return 1; }
    static int16_t in[CHUNK*2];
    state_t state[2] = {{0,0,127},{0,0,127}};
    size_t frame = (size_t)channels*2, got;
    int ok = 1;
    while (ok && (got = fread(in,frame,CHUNK,stdin)) > 0) {
        memset((uint8_t *)in+got*frame,0,(CHUNK-got)*frame);
        for (int c = 0; c < channels; ++c) {
            uint8_t data[CHUNK/2];
            encode(&state[c],in+c,channels,data);
            ok &= fwrite(data,1,sizeof data,out) == sizeof data;
        }
    }
    if (fclose(out) || !ok) { fprintf(stderr,"dcm-adpcm: can't write the output\n"); return 1; }
    return 0;
}
