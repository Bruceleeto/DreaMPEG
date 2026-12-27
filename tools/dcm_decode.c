/* dcm-decode movie.dcm [out.y4m | -]: what's in a .dcm, its video decoded (and how fast), to a
 * Y4M file or stdout when given */
#include "dreampeg.h"
#include <string.h>
#include <time.h>

int main(int argc, char **argv) {
    if (argc < 2 || argc > 3) { fprintf(stderr,"usage: dcm-decode movie.dcm [out.y4m | -]\n"); return 2; }
    dcm_info_t info;
    dcm_movie_t *movie = dcm_movie_open(argv[1],&info);
    if (!movie) { fprintf(stderr,"%s: can't be read, or not a .dcm\n",argv[1]); return 1; }
    FILE *out = NULL;
    if (argc == 3 && !(out = strcmp(argv[2],"-") ? fopen(argv[2],"wb") : stdout)) { perror(argv[2]); return 1; }
    fprintf(stderr,"%ux%u, %u/%u fps%s, audio: ",info.width,info.height,info.fps_num,info.fps_den,
            info.progressive ? ", progressive" : "");
    if (info.audio_codec) fprintf(stderr,"%s %u Hz, %u channels\n",info.audio_codec == 2 ? "AICA ADPCM" : "MP2",
                                  info.sample_rate,info.channels);
    else fprintf(stderr,"none\n");
    if (out) fprintf(out,"YUV4MPEG2 W%u H%u F%u:%u Ip A0:0 C420jpeg\n",info.width,info.height,info.fps_num,info.fps_den);

    unsigned pictures = 0;
    unsigned long long samples = 0;
    clock_t start = clock();
    dcm_frame_t f;
    int got;
    while ((got = dcm_movie_next(movie,&f)) > 0) {
        if (got == DCM_AUDIO) { samples += f.count; continue; }
        ++pictures;
        if (!out) continue;
        fputs("FRAME\n",out);
        for (unsigned p = 0; p < 3; ++p) {
            unsigned width = p ? (info.width+1)/2 : info.width, height = p ? (info.height+1)/2 : info.height;
            for (unsigned y = 0; y < height; ++y) fwrite(f.plane[p]+(size_t)y*f.stride[p],1,width,out);
        }
    }
    double seconds = (double)(clock()-start)/CLOCKS_PER_SEC;
    fprintf(stderr,"%u pictures and %llu samples in %.2f s (%.0f pictures a second)\n",
            pictures,samples,seconds,pictures/seconds);
    if (got < 0) fprintf(stderr,"%s: %s\n",argv[1],dcm_movie_error(movie));
    int failed = got < 0 || (out && (fflush(out) || ferror(out)));
    if (out && out != stdout) fclose(out);
    dcm_movie_close(movie);
    return failed;
}
