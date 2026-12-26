/*
 * bench_throughput.c -- micro-benchmarks for nexus_world v2:
 * physics-only (occ cube), +full 64x64 raycast, OpenMP batch, CoW fork.
 * Numbers are machine-relative; run on the target Ryzen 5 7535HS for the
 * budget table in README.md.
 */
#include "nexus_world.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h> /* GetTickCount64: MSVC CRT has no clock_gettime */
#endif

static double now_s(void)
{
#ifdef _WIN32
    return (double)GetTickCount64() * 1e-3;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
#endif
}

static NexusWorld *make_world(uint32_t seed, uint32_t max_ent)
{
    NexusWorldConfig cfg;
    NexusWorld *w = NULL;
    memset(&cfg, 0, sizeof(cfg));
    cfg.abi_version = NEXUS_WORLD_ABI_VERSION;
    cfg.seed = seed;
    cfg.max_entities = max_ent;
    cfg.max_chunks = 512;
    cfg.substeps = 4;
    if (nexus_world_create(&cfg, &w) != NW_OK) return NULL;
    return w;
}

static void bench(const char *label, int seconds_target, int batch_n,
                  uint32_t obs_flags, uint32_t entities_per_world)
{
    NexusWorld **worlds = (NexusWorld **)calloc((size_t)batch_n, sizeof(NexusWorld *));
    NexusAction *acts = (NexusAction *)calloc((size_t)batch_n, sizeof(NexusAction));
    NexusObs *obs_arr = (NexusObs *)calloc((size_t)batch_n, sizeof(NexusObs));
    NexusObs *single = (NexusObs *)calloc(1, sizeof(NexusObs));
    double t0, elapsed = 0;
    long steps = 0;
    int rounds = 0, i;
    uint32_t t;
    for (i = 0; i < batch_n; i++) {
        worlds[i] = make_world(1000 + (uint32_t)i, entities_per_world);
        /* scatter a few extra blocks for a less trivial contact set */
        for (t = 0; t < 12; t++) {
            NexusAction a;
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SPAWN_BLOCK;
            a.tool_param[3] = 2.0f;
            a.tool_param[0] = (float)(t % 4) - 1.5f;
            a.tool_param[2] = (float)(t / 4) - 1.0f;
            (void)nexus_world_step(worlds[i], &a, 1, (obs_flags & NW_OBS_FLAG_FULL_RAY)
                                   ? NW_OBS_FLAG_FULL_RAY : NW_OBS_FLAG_OCC_ONLY, single);
        }
        memset(&acts[i], 0, sizeof(acts[i]));
        acts[i].move[0] = 0.5f;
        acts[i].move[1] = 0.2f * (float)(i % 3 - 1);
    }
    t0 = now_s();
    while (elapsed < seconds_target) {
        if (batch_n == 1) {
            (void)nexus_world_step(worlds[0], &acts[0], 1, obs_flags, single);
            steps++;
        } else {
            (void)nexus_world_step_batch(worlds, (uint32_t)batch_n, acts, 1,
                                         obs_flags, obs_arr);
            steps += batch_n;
        }
        rounds++;
        elapsed = now_s() - t0;
    }
    printf("%-42s %10ld steps  %9.0f steps/s  (hash %016llx)\n", label, steps,
           steps / elapsed, (unsigned long long)nexus_world_state_hash(worlds[0]));
    for (i = 0; i < batch_n; i++) nexus_world_destroy(worlds[i]);
    free(worlds); free(acts); free(obs_arr); free(single);
}

int main(void)
{
    NexusWorld *w = make_world(42, 256);
    double t0;
    int i;
    printf("nexus_world v%u throughput (substeps=4, starter+12 blocks)\n",
           nexus_world_abi_version());
    bench("physics + 16^3 occ (single)", 2, 1, NW_OBS_FLAG_OCC_ONLY, 256);
    bench("physics + 64x64 raycast (single)", 2, 1, NW_OBS_FLAG_FULL_RAY, 256);
    bench("physics + occ (batch x12, OpenMP)", 2, 12, NW_OBS_FLAG_OCC_ONLY, 256);
    bench("physics + raycast (batch x12, OpenMP)", 2, 12, NW_OBS_FLAG_FULL_RAY, 256);
    /* CoW fork cost */
    t0 = now_s();
    for (i = 0; i < 200; i++) {
        NexusWorld *f = NULL;
        if (nexus_world_fork(w, &f) == NW_OK) nexus_world_destroy(f);
    }
    printf("%-42s %10d forks   %.1f us/fork\n", "CoW fork create+destroy", 200,
           (now_s() - t0) / 200.0 * 1e6);
    printf("hot-state size: %zu bytes\n", nexus_world_hot_state_size(w));
    nexus_world_destroy(w);
    return 0;
}
