# nexus_world -- portable build (no CMake required).
# Determinism-safe flags: never add -ffast-math / /fp:fast here.
CC      ?= gcc
AR      ?= ar
CFLAGS  ?= -O3 -std=c99 -Wall -Wextra -Wno-unused-parameter
# AVX2 packet sweep on x86_64, harmless elsewhere
UNAME_S := $(shell uname -s 2>/dev/null)
ifeq ($(UNAME_S),Linux)
  ARCH := $(shell uname -m)
else
  ARCH := x86_64
endif
ifeq ($(ARCH),x86_64)
  CFLAGS += -mavx2 -mfma
endif
CFLAGS += -fno-fast-math -ffp-contract=off -fopenmp -fPIC
LDFLAGS += -fopenmp -lm -lrt

SRC := \
  src/core/world.c \
  src/core/arena.c \
  src/core/determinism.c \
  src/core/shm_win32.c \
  src/sim/chunk_world.c \
  src/sim/xpbd_physics.c \
  src/sim/stress_shelter.c \
  src/sim/goal_vm.c \
  src/perception/raycast_avx2.c \
  src/perception/local_occ.c \
  src/verify/blueprint_gate.c \
  src/export/glb_writer.c

OBJ := $(SRC:.c=.o)

ifeq ($(OS),Windows_NT)
  LIB := build/nexus_world.dll
  LIBFLAGS := -shared -Wl,--out-implib,build/libnexus_world.dll.a -DNEXUS_WORLD_BUILD_DLL
else
  LIB := build/libnexus_world.so
  LIBFLAGS := -shared -DNEXUS_WORLD_BUILD_DLL
endif

all: $(LIB) build/test_determinism build/test_ray_fuzz build/bench_throughput build/nexus_cli

$(LIB): $(OBJ) | build
	$(CC) $(CFLAGS) $(LIBFLAGS) -o $@ $(OBJ) $(LDFLAGS)

build/test_determinism: tests/test_determinism.c $(LIB) | build
	$(CC) $(CFLAGS) -Iinclude -o $@ $< -Lbuild -lnexus_world $(LDFLAGS) -Wl,-rpath,'$$ORIGIN'

# differential ray fuzz + solid_count audit: links engine OBJECTS
# directly (internal entry points) with NW_API_EMPTY so the same
# objects serve both the shared library and this in-process test.
build/test_ray_fuzz: tests/test_ray_fuzz.c $(OBJ) | build
	$(CC) $(CFLAGS) -Iinclude -DNW_API_EMPTY=1 -o $@ $< $(OBJ) $(LDFLAGS)

build/bench_throughput: tests/bench_throughput.c $(LIB) | build
	$(CC) $(CFLAGS) -Iinclude -o $@ $< -Lbuild -lnexus_world $(LDFLAGS) -Wl,-rpath,'$$ORIGIN'

build/nexus_cli: tools/nexus_cli.c $(LIB) | build
	$(CC) $(CFLAGS) -Iinclude -o $@ $< -Lbuild -lnexus_world $(LDFLAGS) -Wl,-rpath,'$$ORIGIN'

%.o: %.c include/nexus_world.h include/nexus_shm.h src/internal.h | build
	$(CC) $(CFLAGS) -Iinclude -DNEXUS_WORLD_BUILD_DLL -c -o $@ $<

build:
	mkdir -p build

clean:
	rm -f $(OBJ) $(LIB) build/test_determinism build/test_ray_fuzz build/bench_throughput build/nexus_cli

test: all
	./build/test_determinism
	./build/test_ray_fuzz

bench: build/bench_throughput $(LIB)
	./build/bench_throughput

.PHONY: all clean test bench
