/*
 * nexus_cli.c -- tiny scriptable front-end for nexus_world.
 *
 *   nexus_cli hash <seed> <steps> [move_fwd]
 *      Create a world, walk forward <steps> ticks, print its hash.
 *   nexus_cli glb <seed> <out.glb>
 *       Export the starter scene for <seed> as binary glTF.
 *   nexus_cli audit <replay>
 *       Re-simulate a flight-recorder replay; exit 0 iff hashes match.
 *   nexus_cli version
 *
 * Exit codes: 0 success, 2 audit mismatch, 1 usage/IO error.
 */
#include "nexus_world.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static NexusWorld *make(uint32_t seed)
{
    NexusWorldConfig cfg;
    NexusWorld *w = NULL;
    memset(&cfg, 0, sizeof(cfg));
    cfg.abi_version = NEXUS_WORLD_ABI_VERSION;
    cfg.seed = seed;
    cfg.substeps = 4;
    if (nexus_world_create(&cfg, &w) != NW_OK) return NULL;
    return w;
}

static int cmd_hash(int argc, char **argv)
{
    NexusWorld *w;
    NexusObs obs;
    NexusAction a;
    long steps, i;
    if (argc < 4) { fprintf(stderr, "usage: nexus_cli hash <seed> <steps> [move_fwd]\n"); return 1; }
    w = make((uint32_t)strtoul(argv[2], NULL, 0));
    if (!w) { fprintf(stderr, "create failed\n"); return 1; }
    memset(&a, 0, sizeof(a));
    a.move[0] = argc > 4 ? (float)atof(argv[4]) : 0.5f;
    steps = strtol(argv[3], NULL, 0);
    for (i = 0; i < steps; i++) {
        if (nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, &obs) != NW_OK) {
            fprintf(stderr, "step %ld failed: %s\n", i, nexus_world_last_error(w));
            nexus_world_destroy(w);
            return 1;
        }
    }
    printf("seed=%s steps=%ld tick=%llu hash=%016llx\n", argv[2], steps,
           (unsigned long long)obs.tick,
           (unsigned long long)nexus_world_state_hash(w));
    nexus_world_destroy(w);
    return 0;
}

static int cmd_glb(int argc, char **argv)
{
    NexusWorld *w;
    NwStatus st;
    if (argc < 4) { fprintf(stderr, "usage: nexus_cli glb <seed> <out.glb>\n"); return 1; }
    w = make((uint32_t)strtoul(argv[2], NULL, 0));
    if (!w) { fprintf(stderr, "create failed\n"); return 1; }
    st = nexus_world_export_glb(w, argv[3]);
    printf("glb %s -> %s\n", argv[3], st == NW_OK ? "ok" : nexus_world_last_error(w));
    nexus_world_destroy(w);
    return st == NW_OK ? 0 : 1;
}

static int cmd_audit(int argc, char **argv)
{
    uint64_t actual = 0, expected = 0;
    NwStatus st;
    if (argc < 3) { fprintf(stderr, "usage: nexus_cli audit <replay>\n"); return 1; }
    st = nexus_world_replay_verify(argv[2], &actual, &expected);
    if (st != NW_OK) {
        fprintf(stderr, "audit error %d for %s\n", (int)st, argv[2]);
        return 1;
    }
    printf("replay=%s actual=%016llx expected=%016llx %s\n", argv[2],
           (unsigned long long)actual, (unsigned long long)expected,
           actual == expected ? "MATCH" : "MISMATCH");
    return actual == expected ? 0 : 2;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr,
            "nexus_world CLI\n"
            "  nexus_cli hash <seed> <steps> [move_fwd]\n"
            "  nexus_cli glb <seed> <out.glb>\n"
            "  nexus_cli audit <replay>\n"
            "  nexus_cli version\n");
        return 1;
    }
    if (strcmp(argv[1], "hash") == 0) return cmd_hash(argc, argv);
    if (strcmp(argv[1], "glb") == 0) return cmd_glb(argc, argv);
    if (strcmp(argv[1], "audit") == 0) return cmd_audit(argc, argv);
    if (strcmp(argv[1], "version") == 0) {
        printf("nexus_world ABI v%u\n", nexus_world_abi_version());
        return 0;
    }
    fprintf(stderr, "unknown command %s\n", argv[1]);
    return 1;
}
