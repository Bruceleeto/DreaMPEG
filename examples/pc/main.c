/* dreampeg-play movie.dcm: a .dcm in a window, with SDL2. Escape or closing it stops. */
#include <SDL.h>
#include "dreampeg.h"

int main(int argc, char **argv) {
    if (argc != 2) { fprintf(stderr,"usage: dreampeg-play movie.dcm\n"); return 2; }
    dcm_info_t info;
    dcm_movie_t *movie = dcm_movie_open(argv[1],&info);
    if (!movie) { fprintf(stderr,"%s: can't be read, or not a .dcm\n",argv[1]); return 1; }
    if (SDL_Init(SDL_INIT_VIDEO|SDL_INIT_AUDIO)) { fprintf(stderr,"%s\n",SDL_GetError()); return 1; }
    int width = (int)info.width, height = (int)info.height;
    /* The movie's YUV is BT.601 with black 0 and white 255, as the Dreamcast's video chip has it */
    SDL_SetYUVConversionMode(SDL_YUV_CONVERSION_JPEG);
    SDL_Window *window = SDL_CreateWindow(argv[1],SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,
                                          width,height,SDL_WINDOW_RESIZABLE);
    SDL_Renderer *renderer = window ? SDL_CreateRenderer(window,-1,0) : NULL;
    SDL_Texture *texture = renderer ? SDL_CreateTexture(renderer,SDL_PIXELFORMAT_IYUV,
                                                        SDL_TEXTUREACCESS_STREAMING,width,height) : NULL;
    if (!texture) { fprintf(stderr,"%s\n",SDL_GetError()); return 1; }
    SDL_RenderSetLogicalSize(renderer,width,height);
    SDL_AudioDeviceID audio = 0;
    if (info.audio_codec == 2) {
        SDL_AudioSpec want = {.freq = (int)info.sample_rate, .format = AUDIO_S16SYS,
                              .channels = (Uint8)info.channels, .samples = 1024};
        audio = SDL_OpenAudioDevice(NULL,0,&want,NULL,0); /* 0: it plays without */
    }

    dcm_frame_t f;
    int got, quit = 0;
    Uint32 start = 0;
    while (!quit && (got = dcm_movie_next(movie,&f)) > 0) {
        if (got == DCM_AUDIO) {
            if (audio) SDL_QueueAudio(audio,f.samples,f.count*info.channels*2);
            continue;
        }
        if (!start) {
            start = SDL_GetTicks();
            if (audio) SDL_PauseAudioDevice(audio,0);
        }
        /* Until its time */
        do {
            for (SDL_Event e; SDL_PollEvent(&e); )
                quit |= e.type == SDL_QUIT || (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE);
            if ((Sint32)(start+(Uint32)(f.time*1000)-SDL_GetTicks()) <= 0) break;
            SDL_Delay(1);
        } while (!quit);
        SDL_UpdateYUVTexture(texture,NULL,f.plane[0],(int)f.stride[0],f.plane[1],(int)f.stride[1],
                             f.plane[2],(int)f.stride[2]);
        SDL_RenderClear(renderer);
        SDL_RenderCopy(renderer,texture,NULL,NULL);
        SDL_RenderPresent(renderer);
    }
    const char *error = dcm_movie_error(movie);
    if (error) fprintf(stderr,"%s: %s\n",argv[1],error);
    dcm_movie_close(movie);
    SDL_Quit();
    return error != NULL;
}
