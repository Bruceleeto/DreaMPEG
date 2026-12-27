# DreaMPEG

MPEG-1 movies for the Dreamcast, at up to 640x480, with the sound decoded by the sound chip.
A real Dreamcast plays 640x360 at 30 fps and about 2 Mbit/s without dropping a frame (from a PC over the
network; not tried from a disc on the console yet).

It has three parts:

- **A converter** for the PC. It turns any video ffmpeg can read into a `.dcm`, with an MPEG-1
  encoder that knows what's slow to decode on a Dreamcast.
- **A Dreamcast library** that plays a `.dcm` full screen in one call.
- **A decoder in plain C** for everything else, with a small player for the PC.

## Try it

[`dreampeg-demo.cdi`](dreampeg-demo.cdi) is a disc image with a short trailer at 640x360: burn it to a
CD-R, or open it in an emulator. Start stops it.

> **Testing on Flycast?** Use the latest dev build, or the sound may not work.

## Convert a movie

You need ffmpeg, Python 3, a C compiler and make.

```
make
python3 tools/dcm_pack.py movie.mp4 movie.dcm --rate 3M
```

That makes it 640x360. For another size, add `--size`:

```
python3 tools/dcm_pack.py movie.mp4 movie.dcm --size 512x288 --rate 2M
```

### Which size?

| `--size` | `--rate` | Shape | A minute, at most | On a Dreamcast |
|---|---|---|---|---|
| `320x240` | `1M` | 4:3 | 10 MB | the lightest |
| `480x360` | `2500k` | 4:3 | 21 MB | lighter than 640x360 |
| `512x288` | `2M` | 16:9 | 18 MB | lighter than 640x360 |
| `640x272` | `2500k` | 2.35:1 (cinema) | 21 MB | lighter than 640x360 |
| **`640x360`** | `3M` | 16:9 | 25 MB | **the best for most movies**: 30 fps on a real one |
| `640x480` | `3M` | 4:3 | 25 MB | the biggest there is; likely to drop frames in busy scenes at 30 fps |

- **Pick the size with your movie's shape.** With another the picture isn't stretched, but black bars
  are added. Any size up to 640x480 works; multiples of 16 are the most efficient.
- **The player needs no changes.** It reads the size from the file and scales it to fill the screen.
- **Frames dropped?** Use a smaller size, or a lower `--rate`.
- **File too big?** Lower `--rate`. It's a target, so easy movies come out smaller.
- **Frame rate:** the movie's own up to 30 a second, and half of it above that.

Other options:

| | |
|---|---|
| `--rate 3M` | video bits a second (2M if you don't say); sound adds 0.35M |
| `--start 60 --seconds 30` | only this part, to try the settings on |
| `--quick` | half the time to convert, but busy scenes look worse |
| `--video-only` | no sound |
| `--interlaced` | for an interlaced movie that shows combing |

## Play it on a Dreamcast

You need KallistiOS with GCC 15 or later, and sh4zam from kos-ports.

```
git submodule update --init
```

### On a disc

This needs [mkdcdisc](https://gitlab.com/simulant/mkdcdisc) too.

```
make cdi MOVIE=movie.dcm
```

That makes `dreampeg.cdi`, which boots and plays your movie: burn it to a CD-R, or open it in an
emulator. A 700 MB CD-R holds about 30 to 40 minutes at 640x360. Start stops the movie.

### A quick test, without a disc

```
make dc
dc-tool-ip -t <address> -x dreampeg.elf
```

`dreampeg.elf` has `romdisk/movie.dcm` inside it, a short trailer. To try another, put it there and
`make dc` again. It has to fit in the Dreamcast's memory, so keep it to about 8 MB. `make dc PROFILE=1`
prints where the decoder's time goes.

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
