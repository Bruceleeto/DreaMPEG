/* DreaMPEG: MPEG-1 movies, quick enough for a Dreamcast, in C for any little-endian machine (GCC
 * or Clang), from the easiest to the lowest:
 *   dcm_play      plays a whole movie, on a Dreamcast only (src/player.c)
 *   dcm_movie_*   opens a .dcm and hands out its pictures and sound (src/movie.c)
 *   dcm_read_*    the .dcm's packets (src/container.c)
 *   dcm_video_*   the video decoder on its own (src/video.c) */
#ifndef DREAMPEG_H
#define DREAMPEG_H
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#ifdef __cplusplus
extern "C" {
#endif

#ifdef _arch_dreamcast
/* A .dcm full screen, in one call (src/player.c):
 *
 *   dcm_play("/cd/movie.dcm",NULL);
 *
 * It returns once the movie's over. While it plays it has the video chip and the sound chip to
 * itself, so call it before pvr_init and snd_init (or after pvr_shutdown and snd_shutdown), and
 * start them (again) afterwards. The video mode is put back as it was. Read nothing else from
 * the disc meanwhile: the seeks would hold the movie up. */
typedef struct {
    uint32_t stop_buttons;    /* any of these (CONT_START|CONT_A, say) on any controller stops it */
    int (*poll)(void *user);  /* called once a picture, when not NULL: nonzero stops it. Be quick. */
    void *user;
    int loop;                 /* again and again until stopped, with a pause while it's read ahead */
    int log;                  /* prints how it's going, about every 60 pictures */
} dcm_play_options_t;
enum { DCM_PLAY_ERROR = -1, DCM_PLAY_ENDED, DCM_PLAY_STOPPED };
/* Options may be NULL: once through, nothing stopping it. What's wrong is printed on an error. */
int dcm_play(const char *path, const dcm_play_options_t *options);
#endif

/* The .dcm container (README.md has the layout) */
typedef struct {
    uint32_t width, height, fps_num, fps_den;
    uint32_t audio_codec, sample_rate, channels; /* audio_codec 0 none, 1 MP2, 2 the AICA's ADPCM */
    uint32_t progressive; /* 1: each picture's one moment; 0: maybe two fields */
} dcm_info_t;
typedef struct {
    uint32_t kind, size, flags; /* kind 1 video, 2 audio; flags bit 0 key */
    int64_t pts, dts;           /* 90 kHz, INT64_MIN when there's none */
} dcm_packet_t;
/* ADPCM: a packet has the same bytes of each channel, one after the other, a multiple of 32.
 * It's in the file DCM_AUDIO_AHEAD (90 kHz) before the video that's decoded at its time. */
#define DCM_AUDIO_AHEAD 45000
/* The file's header, then each packet's: a packet's payload follows, padded to 32 bytes */
#define DCM_HEADER 128
#define DCM_PACKET_HEADER 32
#define DCM_PADDED(size) (((size_t)(size)+31) & ~(size_t)31)
/* From the bytes: 0, or -1 when it isn't a .dcm; 1 a packet, 0 the end */
int dcm_parse_header(const uint8_t *header, dcm_info_t *info);
int dcm_parse_packet(const uint8_t *header, dcm_packet_t *packet);
/* 0, or -1 when it isn't a .dcm */
int dcm_read_header(FILE *file, dcm_info_t *info);
/* The next packet, its payload in *data (grown as needed: free it when done).
 * 1 a packet, 0 the end, -1 a read error. */
int dcm_read_packet(FILE *file, dcm_packet_t *packet, uint8_t **data, size_t *capacity);

/* A movie, a picture or a piece of sound at a time:
 *
 *   dcm_info_t info;
 *   dcm_frame_t f;
 *   dcm_movie_t *movie = dcm_movie_open("movie.dcm",&info);
 *   int got;
 *   while ((got = dcm_movie_next(movie,&f)) > 0)
 *       if (got == DCM_VIDEO) show(f.plane,f.stride,f.time); else queue(f.samples,f.count);
 *   dcm_movie_close(movie);
 */
enum { DCM_END, DCM_VIDEO, DCM_AUDIO };
typedef struct {
    double time;             /* seconds from the start */
    const uint8_t *plane[3]; /* video: Y, Cb, Cr (4:2:0), info's size (the last two half that) */
    unsigned stride[3];
    const int16_t *samples;  /* audio: info's channels interleaved, */
    unsigned count;          /* this many of each */
} dcm_frame_t;
typedef struct dcm_movie dcm_movie_t;
/* NULL when it can't be read, or isn't a .dcm. info may be NULL. */
dcm_movie_t *dcm_movie_open(const char *path, dcm_info_t *info);
/* The next, valid until the next call: DCM_VIDEO or DCM_AUDIO, DCM_END, or -1 on an error. The
 * sound comes about half a second ahead of the pictures. */
int dcm_movie_next(dcm_movie_t *movie, dcm_frame_t *frame);
/* What went wrong, or NULL */
const char *dcm_movie_error(const dcm_movie_t *movie);
void dcm_movie_close(dcm_movie_t *movie);

/* MPEG-1 video, built for the Dreamcast's SH4. Feed it the stream in pieces of any size. Each
 * picture is handed out a macroblock at a time, in raster order, as it's decoded (so straight
 * to the PVR's YUV converter), then announced in display order. */
typedef struct {
    /* A picture starts (type 1 I, 2 P, 3 B): the app's slot for it, passed back to show, or -1
     * not to output it (a B picture then isn't decoded at all; skipped ones never show) */
    int (*begin)(void *user, unsigned type);
    /* Every macroblock of it, (x, y) in macroblocks: 384 bytes, 32-byte aligned, the YUV
     * converter's YUV420 layout: Cb 8x8, Cr 8x8, then Y top left, top right, bottom left,
     * bottom right 8x8, each row by row */
    void (*macroblock)(void *user, const uint8_t *data, unsigned x, unsigned y);
    /* After each slice (usually a row of macroblocks): a chance to do other things */
    void (*slice)(void *user);
    /* The slot's picture is complete and next in display order. Nonzero stops decoding. */
    int (*show)(void *user, int slot);
} dcm_output_t;
typedef struct dcm_video dcm_video_t;
dcm_video_t *dcm_video_create(const dcm_output_t *output, void *user);
/* 0, or -1 on an error (dcm_video_error says what). end=1 shows the last picture. */
int dcm_video_feed(dcm_video_t *video, const void *data, size_t size, int end);
/* What went wrong, or NULL */
const char *dcm_video_error(const dcm_video_t *video);
void dcm_video_destroy(dcm_video_t *video);

#ifdef DCM_PROFILE
/* Decoding time by stage in the app's clock's units, and the app's count of something (cache
 * misses, say) */
enum { DCM_BITS, DCM_IDCT, DCM_MOTION, DCM_OUTPUT, DCM_OUTSIDE, DCM_STAGES };
extern uint64_t dcm_profile[DCM_STAGES], dcm_profile_counted[DCM_STAGES];
uint64_t dcm_profile_clock(void), dcm_profile_count(void); /* the app's */
#endif
#ifdef __cplusplus
}
#endif
#endif
