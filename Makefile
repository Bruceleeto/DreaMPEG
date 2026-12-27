# make         the converter's tools and dcm-decode, for the PC, in build/ (tools/dcm_pack.py uses them)
# make play    build/dreampeg-play, a player for the PC (SDL2)
# make dc      build/dc/libdreampeg.a, and dreampeg.elf, which plays romdisk/movie.dcm (PROFILE=1:
#              with decode time by stage; ICACHE=1 with it: instruction cache stalls, not read misses)
# make cdi MOVIE=x.dcm   dreampeg.cdi, a disc that boots and plays x.dcm (needs mkdcdisc)
# make clean   the built files
KOS_ENV ?= /opt/toolchains/dc/kos/environ.sh
CFLAGS ?= -O2 -g
CFLAGS += -std=gnu11 -Wall -Wextra -Iinclude
LIB := $(wildcard src/*.c)
DEPS := include/dreampeg.h src/mpeg1_tables.h Makefile

# The Dreamcast library: sh4zam is kos-ports', the sound chip's driver a submodule, built
# -fno-lto (with it GCC crashes). NDEBUG: without it sh4zam's asserts go in the decoder.
AFX := aicaflow/driver
AFX_LIB := $(AFX)/sh4/libaicaflow_host.a
DC_CFLAGS := -std=gnu11 -O3 -g -ffast-math -DNDEBUG -Wall -Wextra -Iinclude \
    -isystem $(AFX)/sh4/include -isystem $(AFX)/include -isystem $(AFX)/format/include \
    $(if $(PROFILE),-DDCM_PROFILE) $(if $(ICACHE),-DICACHE)
DC_BUILD := build/dc$(if $(PROFILE),-profile)$(if $(ICACHE),-icache)
DC_LIB := $(DC_BUILD)/libdreampeg.a

.PHONY: all play dc cdi clean FORCE
all: build/dcm-encode build/dcm-adpcm build/dcm-decode
play: build/dreampeg-play
dc: dreampeg.elf

build/dcm-decode: tools/dcm_decode.c $(LIB) $(DEPS)
	@mkdir -p build
	$(CC) $(CFLAGS) -o $@ tools/dcm_decode.c $(LIB) -lm

build/dcm-encode: tools/dcm_encode.c src/mpeg1_tables.h Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) -O3 -o $@ tools/dcm_encode.c -lm -lpthread

build/dcm-adpcm: tools/dcm_adpcm.c Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) -O3 -o $@ tools/dcm_adpcm.c

build/dreampeg-play: examples/pc/main.c $(LIB) $(DEPS)
	@mkdir -p build
	$(CC) $(CFLAGS) $$(sdl2-config --cflags) -o $@ examples/pc/main.c $(LIB) $$(sdl2-config --libs) -lm

$(AFX)/sh4/Makefile:
	@echo "aicaflow isn't here: git submodule update --init"; exit 1
$(AFX_LIB): $(AFX)/sh4/Makefile
	. $(KOS_ENV) && $(MAKE) -C $(AFX)/sh4 KOS_WRAPPER='kos-cc -fno-lto'

# One library, the driver's objects in it
$(DC_LIB): $(LIB) $(DEPS) $(AFX_LIB)
	rm -rf $(DC_BUILD) && mkdir -p $(DC_BUILD)
	. $(KOS_ENV) && for f in $(LIB); do \
	    kos-cc $(DC_CFLAGS) -c -o $(DC_BUILD)/$$(basename $$f .c).o $$f || exit 1; done
	. $(KOS_ENV) && cd $(DC_BUILD) && kos-ar x $(abspath $(AFX_LIB)) && kos-ar rcs libdreampeg.a *.o

build/romdisk.o: $(wildcard romdisk/*) Makefile
	@mkdir -p build
	. $(KOS_ENV) && $$KOS_GENROMFS -f build/romdisk.img -d romdisk && \
	    $$KOS_BASE/utils/bin2o/bin2o build/romdisk.img romdisk $@

# Always linked again: PROFILE and ICACHE choose the library
dreampeg.elf: examples/dreamcast/main.c build/romdisk.o $(DC_LIB) FORCE
	. $(KOS_ENV) && kos-cc -O3 -g -Wall -Wextra -Iinclude -o $@ examples/dreamcast/main.c build/romdisk.o $(DC_LIB) -lm

build/disc.elf: examples/dreamcast/main.c $(DC_LIB) FORCE
	. $(KOS_ENV) && kos-cc -O3 -g -Wall -Wextra -Iinclude '-DMOVIE="/cd/movie.dcm"' -o $@ examples/dreamcast/main.c $(DC_LIB) -lm

# Padded to a whole CD, so the movie's at the edge, where the drive's quickest
cdi: build/disc.elf
	@test -f "$(MOVIE)" || { echo "make cdi MOVIE=movie.dcm"; exit 1; }
	@d=$$(mktemp -d) && cp "$(MOVIE)" $$d/movie.dcm && \
	    mkdcdisc -e build/disc.elf -f $$d/movie.dcm -o dreampeg.cdi -n DreaMPEG; \
	    s=$$?; rm -rf "$$d"; exit $$s

clean:
	rm -rf build dreampeg.elf dreampeg.cdi
