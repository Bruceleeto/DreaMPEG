/* Plays the romdisk's movie.dcm. Start stops it. */
#include <kos.h>
#include "dreampeg.h"

extern const uint8_t romdisk[];
KOS_INIT_FLAGS(INIT_DEFAULT);
KOS_INIT_ROMDISK(romdisk);

int main(int argc, char **argv) {
    (void)argc; (void)argv;
    const dcm_play_options_t options = {.stop_buttons = CONT_START, .log = 1};
    return dcm_play("/rd/movie.dcm",&options) == DCM_PLAY_ERROR;
}
