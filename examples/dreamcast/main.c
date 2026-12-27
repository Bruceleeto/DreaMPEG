/* Plays the romdisk's movie.dcm, or MOVIE when it's built with one (make cdi: the disc's). Start
 * stops it. */
#include <kos.h>
#include "dreampeg.h"

KOS_INIT_FLAGS(INIT_DEFAULT);
#ifndef MOVIE
#define MOVIE "/rd/movie.dcm"
extern const uint8_t romdisk[];
KOS_INIT_ROMDISK(romdisk);
#endif

int main(int argc, char **argv) {
    (void)argc; (void)argv;
    const dcm_play_options_t options = {.stop_buttons = CONT_START, .log = 1};
    return dcm_play(MOVIE,&options) == DCM_PLAY_ERROR;
}
