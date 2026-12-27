# DreaMPEG

MPEG-1 movies for the Dreamcast, at up to 640x480, with the sound decoded by the sound chip.
A real Dreamcast plays 640x360 at 30 fps and about 2 Mbit/s without dropping a frame (from a PC over the
network; not tried from a disc on the console yet).

It has three parts:

- **A converter** for the PC. It turns any video ffmpeg can read into a `.dcm`, with an MPEG-1
  encoder that knows what's slow to decode on a Dreamcast.
- **A Dreamcast library** that plays a `.dcm` full screen in one call.
- **A decoder in plain C** for everything else, with a small player for the PC.

## Convert a movie

You need ffmpeg, Python 3, a C compiler and make.

```
make
python3 tools/dcm_pack.py movie.mp4 movie.dcm --rate 3M
```

It's scaled to fit 640x360; `--size 640x480` changes that. `--help` has the rest.

## Play it on a Dreamcast

You need KallistiOS with GCC 15 or later, and sh4zam from kos-ports.

```
git submodule update --init
make dc
```

That makes `dreampeg.elf`, with `romdisk/movie.dcm` inside it, so it runs on its own:

```
dc-tool-ip -t <address> -x dreampeg.elf
```

To play your own, put it there as `movie.dcm` and `make dc` again. The movie has to fit in the
Dreamcast's memory with everything else, so keep it to about 8 MB; longer ones go on the disc, and a
game plays them with `dcm_play("/cd/movie.dcm",NULL)`. `make dc PROFILE=1` prints where the decoder's
time goes.

### In your own game

Link `build/dc/libdreampeg.a` with `-lm`, and:

```c
#include "dreampeg.h"

dcm_play_options_t options = {.stop_buttons = CONT_START|CONT_A};
dcm_play("/cd/intro.dcm",&options);   /* back once it's over, or a button's pressed */
```

The movie has the video and sound chips to itself while it plays, so call it before `pvr_init` and
`snd_init`, or shut those down first. `include/dreampeg.h` has every option.

## Play it on anything else

`make play` makes `build/dreampeg-play` (it needs SDL2):

```
build/dreampeg-play movie.dcm
```

In your own program, add `src/*.c` and `include/`. There's nothing else to link but `-lm`:

```c
#include "dreampeg.h"

dcm_info_t info;
dcm_frame_t f;
dcm_movie_t *movie = dcm_movie_open("movie.dcm",&info);
int got;
while ((got = dcm_movie_next(movie,&f)) > 0) {
    if (got == DCM_VIDEO) { /* f.plane[0..2] are Y, Cb and Cr; f.time in seconds */ }
    else                  { /* f.samples, f.count: 16-bit sound */ }
}
dcm_movie_close(movie);
```

It needs GCC or Clang and a little-endian machine. The colours are BT.601 with black at 0 and white at
255. `examples/pc/main.c` is a whole player.

## What's where

| | |
|---|---|
| `include/dreampeg.h` | the one header |
| `src/` | the decoder, and the Dreamcast player (`player.c`, nothing on a PC) |
| `examples/` | a player for each |
| `tools/` | the converter |
| `romdisk/` | the test movie |
| `aicaflow/` | the sound chip's driver (a submodule) |

## The .dcm format

Little-endian. A 128-byte header:

| Offset | |
|---|---|
| 0 | `DREAMPEG` |
| 8 | version, 1 |
| 12 | the header's size, 128 |
| 16, 20 | width, height |
| 24, 28 | frames a second, as a fraction |
| 32 | sound: 0 none, 1 MP2 (not played), 2 AICA ADPCM |
| 36, 40 | sample rate, channels |
| 44 | 1 when it's progressive |

Then packets, each a 32-byte header and its data padded to 32 bytes. The header is the kind (1 video,
2 sound), the size, the time shown and the time decoded (64 bits each, 90 kHz), flags (1: a key
picture) and 4 bytes of 0. 32 bytes of zeros end the file.

Video is MPEG-1. A sound packet has the same number of bytes for each channel, one channel after
the other, and is in the file half a second before the video that's decoded at its time.

## Thanks

The test movie is the trailer of [Big Buck Bunny](https://peach.blender.org), (c) 2008 Blender
Foundation, CC BY 3.0, converted.

To [pl_mpeg](https://github.com/phoboslab/pl_mpeg) for the code tables (see `LICENSE`),
[AICAflow](https://github.com/dfchil/AICAflow), [sh4zam](https://github.com/gyrovorbis/sh4zam) and
[KallistiOS](https://github.com/KallistiOS/KallistiOS).

## Licence

MIT, except the test movie: see `LICENSE`.
