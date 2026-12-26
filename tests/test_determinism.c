/*
 * test_determinism.c -- Milestone 0 gate plus fork/CoW, GoalVM, blueprint
 * gate, WAL/replay/GLB and NaN-fuzz checks for nexus_world v2.
 * Exit code 0 iff every check passes.
 */
#include "nexus_world.h"
#include "nexus_shm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifdef _WIN32
#include <process.h> /* _getpid: MSVC has no unistd.h */
#define NW_TEST_PID() ((long)_getpid())
#define NW_TEST_TMP ""
#else
#include <unistd.h>
#define NW_TEST_PID() ((long)getpid())
#define NW_TEST_TMP "/tmp/"
#endif

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg) do { \
    if (cond) { g_pass++; printf("ok   %s\n", msg); } \
    else { g_fail++; printf("FAIL %s  (%s:%d)\n", msg, __FILE__, __LINE__); } \
} while (0)

static NexusWorld *make_world(uint32_t seed)
{
    NexusWorldConfig cfg;
    NexusWorld *w = NULL;
    memset(&cfg, 0, sizeof(cfg));
    cfg.abi_version = NEXUS_WORLD_ABI_VERSION;
    cfg.seed = seed;
    cfg.max_entities = 256;
    cfg.max_chunks = 512;
    cfg.substeps = 4;
    if (nexus_world_create(&cfg, &w) != NW_OK) return NULL;
    return w;
}

static NexusObs *obs_new(void) { return (NexusObs *)calloc(1, sizeof(NexusObs)); }

/* Deterministic scripted action for tick t. */
static void scripted_action(uint32_t t, NexusAction *a)
{
    memset(a, 0, sizeof(*a));
    a->move[0] = (t < 120) ? 0.6f : -0.2f;
    a->move[1] = ((t / 40) % 2) ? 0.3f : -0.3f;
    a->move[2] = (t % 90 == 0 && t > 0) ? 1.0f : 0.0f;
    a->look[0] = 0.005f * (float)((int)(t % 7) - 3);
    a->look[1] = 0.002f * (float)((int)(t % 5) - 2);
    if (t == 30) { a->tool_op = NW_TOOL_SPAWN_BLOCK; a->tool_param[3] = 2.0f; }
    if (t == 60) { a->tool_op = NW_TOOL_SCULPT_VOXEL; a->tool_param[0] = 2.0f; a->tool_param[1] = 1.0f; a->tool_param[3] = 1.0f; }
    if (t == 90) { a->tool_op = NW_TOOL_GRAB_DROP; }
    if (t == 140) { a->tool_op = NW_TOOL_GRAB_DROP; }
    if (t == 170) { a->tool_op = NW_TOOL_WIRE_SIGNAL; a->signal_out = 1; }
    if (t == 200) { a->tool_op = NW_TOOL_WELD_MERGE; }
    a->agent_id = 0;
}

static void run_script(NexusWorld *w, uint32_t t0, uint32_t t1, NexusObs *o)
{
    uint32_t t;
    for (t = t0; t < t1; t++) {
        NexusAction a;
        scripted_action(t, &a);
        if (nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, o) != NW_OK) {
            printf("step %u failed: %s\n", t, nexus_world_last_error(w));
            g_fail++;
            return;
        }
    }
}

/* Rope trial helper: spawn a metal block ahead, optionally rope it to the
 * agent, then walk backwards 90 ticks. Returns the agent's final z via obs. */
static void rope_trial(int do_rope, NexusObs *obs)
{
    NexusWorld *w = make_world(61);
    NexusAction a;
    int t;
    (void)nexus_world_reset(w, 61, NW_OBS_FLAG_OCC_ONLY, obs);
    memset(&a, 0, sizeof(a));
    a.tool_op = NW_TOOL_SPAWN_BLOCK; a.tool_param[3] = 3.0f;
    (void)nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
    if (do_rope) {
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_ROPE;
        (void)nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
    }
    for (t = 0; t < 90; t++) {
        memset(&a, 0, sizeof(a));
        a.move[0] = -1.0f;
        (void)nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
    }
    nexus_world_destroy(w);
}

/* World gust cell (wx,wy,wz) in an occ cube observation. */
static int occ_bit(const NexusObs *o, int wx, int wy, int wz)
{
    int lx = wx - ((int)floorf(o->proprio[2]) - 8);
    int ly = wy - ((int)floorf(o->proprio[3]) - 8);
    int lz = wz - ((int)floorf(o->proprio[4]) - 8);
    int bit;
    if (lx < 0 || lx >= 16 || ly < 0 || ly >= 16 || lz < 0 || lz >= 16) return 0;
    bit = lx + 16 * ly + 256 * lz;
    return (int)((o->occ_16x16x16[bit / 64] >> (bit % 64)) & 1ULL);
}

int main(void)
{
    NexusObs *obs = obs_new();
    NexusWorld *w;
    uint64_t h1, h2;
    size_t hot_size;
    void *hot;
    uint32_t t;

    CHECK(nexus_world_abi_version() == 2u, "abi version is 2");
    CHECK(sizeof(NexusObs) == 33560, "NexusObs is 33560 bytes");
    CHECK(sizeof(NexusAction) == 52, "NexusAction is 52 bytes");
    CHECK(sizeof(NexusGoalDesc) == 520, "NexusGoalDesc is 520 bytes");
    CHECK(sizeof(NexusWorldConfig) == 32, "NexusWorldConfig is 32 bytes");
    CHECK(sizeof(NexusVerifyReport) == 32, "NexusVerifyReport is 32 bytes");

    w = make_world(42);
    CHECK(w != NULL, "create world seed=42");
    if (!w) return 1;

    /* reset + occ-only observation sanity */
    CHECK(nexus_world_reset(w, 42, NW_OBS_FLAG_OCC_ONLY, obs) == NW_OK, "reset ok");
    {
        int any_occ = 0;
        uint32_t wi;
        for (wi = 0; wi < NW_LOCAL_OCC_WORDS; wi++)
            if (obs->occ_16x16x16[wi]) any_occ = 1;
        CHECK(any_occ, "occ cube has ground/structure bits set");
    }
    CHECK(obs->depth[0] == NW_FAR_DEPTH, "occ-only mode leaves depth at far sentinel");
    CHECK(obs->tick == 0, "tick 0 after reset");

    /* Milestone 0: save at 1000 -> step 500 -> load -> replay == same hash */
    run_script(w, 0, 1000, obs);
    hot_size = nexus_world_hot_state_size(w);
    CHECK(hot_size > 1000, "hot-state size is sane");
    hot = malloc(hot_size);
    CHECK(nexus_world_save_hot_state(w, hot, hot_size) == NW_OK, "save hot state");
    run_script(w, 1000, 1500, obs);
    h1 = nexus_world_state_hash(w);
    CHECK(nexus_world_load_hot_state(w, hot, hot_size) == NW_OK, "load hot state");
    run_script(w, 1000, 1500, obs);
    h2 = nexus_world_state_hash(w);
    printf("     hot=%zuB hash=%016llx replay=%016llx\n", hot_size,
           (unsigned long long)h1, (unsigned long long)h2);
    /* stable cross-platform comparison pin for the Windows CI job:
     * this exact M0 scenario hash on Linux/glibc (seed 42, scripted
     * 1500 ticks). CI greps M0HASH= and compares; a mismatch there
     * means libm/FP divergence to investigate, not a test failure. */
    printf("M0HASH=%016llx\n", (unsigned long long)h1);
    CHECK(h1 == h2 && h1 != 0, "hot-state reload replays to identical hash");

    /* Hot-state snapshots are 64-byte aligned and byte-deterministic,
     * padding tail included (v3.3.1): two saves into differently
     * pre-filled buffers must produce identical bytes (the hash itself
     * is field-wise and never sees padding; this pins the blob). */
    {
        size_t big = hot_size + 128;
        uint8_t *b1 = (uint8_t *)malloc(big);
        uint8_t *b2 = (uint8_t *)malloc(big);
        memset(b1, 0xAA, big);
        memset(b2, 0x55, big);
        CHECK(hot_size % 64 == 0, "hot-state size is 64-byte aligned");
        CHECK(nexus_world_save_hot_state(w, b1, big) == NW_OK &&
              nexus_world_save_hot_state(w, b2, big) == NW_OK,
              "save hot-state into oversized buffers");
        CHECK(memcmp(b1, b2, big) == 0,
              "hot-state blobs byte-identical incl. zeroed padding tail");
        CHECK(nexus_world_load_hot_state(w, b1, hot_size) == NW_OK &&
              nexus_world_state_hash(w) == h1,
              "aligned blob loads back to the same hash");
        free(b1); free(b2);
    }

    /* Fork determinism + CoW isolation + dirty sync.
     * Done on a fresh world so the fork's sculpted voxel lands in empty
     * space beside the agent (in the busy scripted world it could overlap
     * a block and legitimately move entities, which chunk-sync does not
     * merge -- sync_dirty_chunks merges chunk pages only, by design). */
    {
        NexusWorld *wf = make_world(3);
        NexusWorld *fork = NULL;
        uint64_t trunk_before, fork_hash;
        NexusAction idle;
        CHECK(wf != NULL, "create fresh world for fork test");
        (void)nexus_world_reset(wf, 3, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(nexus_world_fork(wf, &fork) == NW_OK && fork, "fork trunk");
        /* one aligned idle tick on the trunk so tick counts match */
        memset(&idle, 0, sizeof(idle));
        CHECK(nexus_world_step(wf, &idle, 1, NW_OBS_FLAG_OCC_ONLY, obs) == NW_OK,
              "trunk idle tick (aligns fork tick)");
        trunk_before = nexus_world_state_hash(wf);
        /* mutate only the fork: sculpt a voxel beside the agent */
        {
            NexusAction a;
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SCULPT_VOXEL;
            a.tool_param[0] = 1.0f; a.tool_param[1] = 0.0f; a.tool_param[2] = 0.0f;
            a.tool_param[3] = 3.0f; /* metal */
            CHECK(nexus_world_step(fork, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs) == NW_OK, "fork sculpt step");
        }
        CHECK(nexus_world_state_hash(wf) == trunk_before, "CoW: trunk unchanged after fork sculpt");
        fork_hash = nexus_world_state_hash(fork);
        CHECK(fork_hash != trunk_before, "fork hash diverges after sculpt");
        CHECK(nexus_world_sync_dirty_chunks(wf, fork) == NW_OK, "sync dirty chunks trunk<-fork");
        CHECK(nexus_world_state_hash(wf) == fork_hash, "synced trunk hash equals fork hash");
        /* identical steps on both keep hashes equal */
        {
            NexusAction a;
            memset(&a, 0, sizeof(a));
            a.move[0] = 0.5f;
            for (t = 0; t < 120; t++) {
                (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
                (void)nexus_world_step(fork, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            CHECK(nexus_world_state_hash(wf) == nexus_world_state_hash(fork),
                  "trunk/fork hashes stay equal under identical input");
        }
        nexus_world_destroy(fork);
        nexus_world_destroy(wf);
    }

    /* Full-ray observation: starter blocks in front must be hit. */
    CHECK(nexus_world_reset(w, 7, NW_OBS_FLAG_FULL_RAY, obs) == NW_OK, "reset full-ray");
    {
        int hits = 0, centre_hit = 0;
        uint32_t i;
        for (i = 0; i < NW_OBS_PIXELS; i++) if (obs->depth[i] < NW_FAR_DEPTH) hits++;
        if (obs->depth[32 * NW_OBS_W + 32] < NW_FAR_DEPTH) centre_hit = 1;
        printf("     ray hits %d/4096 centre=%d depth=%.2f sem=%u\n", hits, centre_hit,
               obs->depth[32 * NW_OBS_W + 32], obs->semantic[32 * NW_OBS_W + 32]);
        CHECK(hits > 100, "full raycast hits starter scene");
        CHECK(obs->semantic[32 * NW_OBS_W + 32] != 0 || hits > 1000, "centre semantic present");
    }

    /* GoalVM: REACH_POS straight ahead, walk into it */
    {
        NexusGoalDesc goal;
        int done = 0;
        memset(&goal, 0, sizeof(goal));
        goal.term_count = 1;
        goal.max_ticks = 600;
        goal.terms[0].op = NW_GOAL_REACH_POS;
        goal.terms[0].weight = 1.0f;
        goal.terms[0].threshold = 1.2f;
        goal.terms[0].target_xyz[0] = 0.0f;
        goal.terms[0].target_xyz[1] = 1.0f;
        goal.terms[0].target_xyz[2] = 6.0f;
        CHECK(nexus_world_set_goal(w, &goal) == NW_OK, "set REACH_POS goal");
        for (t = 0; t < 600 && !done; t++) {
            NexusAction a;
            memset(&a, 0, sizeof(a));
            a.move[0] = 1.0f;
            (void)nexus_world_step(w, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            if (obs->done_reason == 1) done = 1;
        }
        printf("     reach done=%d tick=%llu pos=(%.2f,%.2f)\n", done,
               (unsigned long long)obs->tick, obs->proprio[2], obs->proprio[4]);
        CHECK(done, "REACH_POS goal completes by walking forward");
    }

    /* Blueprint gate: clean world passes; sealing the agent fails egress */
    {
        NexusVerifyReport rep;
        NexusWorld *w2 = make_world(11);
        (void)nexus_world_reset(w2, 11, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&rep, 0, sizeof(rep));
        CHECK(nexus_world_verify_blueprint(w2, NULL, 0, &rep) == NW_OK, "verify clean runs");
        printf("     clean verify passed=%u viol=%u peak=%.3f margin=%.3f\n",
               rep.passed, rep.violation_code, rep.peak_stress_ratio, rep.min_com_margin);
        CHECK(rep.passed == 1, "clean starter blueprint passes gate");
        /* plan that walls the agent in at feet level + roof */
        {
            NexusAction plan[9];
            static const float offs[9][3] = {
                {1,0,0},{-1,0,0},{0,0,1},{0,0,-1},
                {1,1,0},{-1,1,0},{0,1,1},{0,1,-1},{0,2,0}
            };
            uint32_t k;
            uint64_t before = nexus_world_state_hash(w2);
            for (k = 0; k < 9; k++) {
                memset(&plan[k], 0, sizeof(NexusAction));
                plan[k].tool_op = NW_TOOL_SCULPT_VOXEL;
                plan[k].tool_param[0] = offs[k][0];
                plan[k].tool_param[1] = offs[k][1];
                plan[k].tool_param[2] = offs[k][2];
                plan[k].tool_param[3] = 1.0f;
            }
            memset(&rep, 0, sizeof(rep));
            CHECK(nexus_world_verify_blueprint(w2, plan, 9, &rep) == NW_OK, "verify trap plan runs");
            printf("     trap verify passed=%u viol=%u witness=%016llx peak=%.3f\n",
                   rep.passed, rep.violation_code,
                   (unsigned long long)rep.witness_state_hash, rep.peak_stress_ratio);
            CHECK(rep.passed == 0 && (rep.violation_code & NW_VIOL_EGRESS_BLOCKED),
                  "sealed-agent plan fails with EGRESS_BLOCKED counterexample");
            CHECK(nexus_world_state_hash(w2) == before, "verify does not mutate the trunk");
        }
        nexus_world_destroy(w2);
    }

    /* WAL round-trip + replay + GLB */
    {
        char path[128];
        snprintf(path, sizeof(path), NW_TEST_TMP "nw_test_%ld.wal", NW_TEST_PID());
        CHECK(nexus_world_save_wal(w, path) == NW_OK, "save WAL");
        {
            NexusWorld *w3 = make_world(999);
            uint64_t hw = nexus_world_state_hash(w);
            CHECK(nexus_world_load_wal(w3, path) == NW_OK, "load WAL into fresh world");
            CHECK(nexus_world_state_hash(w3) == hw, "WAL round-trip hash equality");
            nexus_world_destroy(w3);
        }
        {
            char rp[128], gl[128];
            FILE *f;
            unsigned char magic[4];
            snprintf(rp, sizeof(rp), NW_TEST_TMP "nw_test_%ld.replay", NW_TEST_PID());
            snprintf(gl, sizeof(gl), NW_TEST_TMP "nw_test_%ld.glb", NW_TEST_PID());
            CHECK(nexus_world_export_replay(w, rp) == NW_OK, "export replay");
            CHECK(nexus_world_export_glb(w, gl) == NW_OK, "export glb");
            f = fopen(gl, "rb");
            CHECK(f != NULL, "glb file exists");
            if (f) {
                CHECK(fread(magic, 1, 4, f) == 4 && memcmp(magic, "glTF", 4) == 0,
                      "glb magic is glTF");
                fclose(f);
                remove(gl);
            }
            remove(rp);
        }
        remove(path);
    }

    /* NaN fuzz: rejected, world untouched */
    {
        NexusAction bad;
        uint64_t before = nexus_world_state_hash(w);
        memset(&bad, 0, sizeof(bad));
        bad.move[0] = (float)NAN;
        CHECK(nexus_world_step(w, &bad, 1, NW_OBS_FLAG_OCC_ONLY, obs) == NW_ERR_NAN_DETECTED,
              "NaN action rejected");
        CHECK(nexus_world_state_hash(w) == before, "world unchanged after NaN action");
    }

    /* Batch stepping matches individual stepping */
    {
        enum { NB = 4 };
        NexusWorld *batch[NB];
        NexusAction acts[NB];
        NexusObs *bobs = (NexusObs *)calloc(NB, sizeof(NexusObs));
        uint64_t singles[NB];
        int i;
        for (i = 0; i < NB; i++) {
            batch[i] = make_world(100 + (uint32_t)i);
            memset(&acts[i], 0, sizeof(acts[i]));
            acts[i].move[0] = 0.4f + 0.1f * (float)i;
            acts[i].look[0] = 0.01f * (float)i;
        }
        CHECK(nexus_world_step_batch(batch, NB, acts, 1, NW_OBS_FLAG_OCC_ONLY, bobs) == NW_OK,
              "batch step runs");
        for (i = 0; i < NB; i++) singles[i] = nexus_world_state_hash(batch[i]);
        /* redo individually from reset */
        for (i = 0; i < NB; i++) {
            (void)nexus_world_reset(batch[i], 100 + (uint32_t)i, NW_OBS_FLAG_OCC_ONLY, obs);
            (void)nexus_world_step(batch[i], &acts[i], 1, NW_OBS_FLAG_OCC_ONLY, obs);
            CHECK(nexus_world_state_hash(batch[i]) == singles[i], "batch == single stepping hash");
        }
        for (i = 0; i < NB; i++) nexus_world_destroy(batch[i]);
        free(bobs);
    }

    /* SHM bus round-trip */
    {
        char name[64];
        NexusShm *shm;
        NexusShmSnapshot snap, back;
        snprintf(name, sizeof(name), "/nexus_world_test_%ld", NW_TEST_PID());
        shm = nexus_shm_open(name, 1);
        CHECK(shm != NULL, "shm create");
        if (shm) {
            memset(&snap, 0, sizeof(snap));
            snap.magic = NEXUS_SHM_MAGIC; snap.version = NEXUS_SHM_VERSION;
            snap.tick = obs->tick; snap.state_hash = obs->state_hash;
            memcpy(snap.occ, obs->occ_16x16x16, sizeof(snap.occ));
            memcpy(snap.proprio, obs->proprio, sizeof(snap.proprio));
            CHECK(nexus_shm_publish(shm, &snap) == 0, "shm publish");
            memset(&back, 0, sizeof(back));
            CHECK(nexus_shm_read(shm, &back) == 0, "shm read");
            CHECK(back.tick == snap.tick && back.state_hash == snap.state_hash &&
                  back.occ[0] == snap.occ[0], "shm payload matches");
            nexus_shm_close(shm);
        }
    }

    /* Signal network: sensor -> wire -> door (per-voxel propagation) */
    {
        NexusWorld *ws = make_world(21);
        int door_word = (11 + 16 * 8 + 256 * 8) / 64;       /* cell (3,0,0) local (11,8,8) */
        int door_bit = (11 + 16 * 8 + 256 * 8) % 64;
        NexusAction a;
        (void)nexus_world_reset(ws, 21, NW_OBS_FLAG_OCC_ONLY, obs);
        /* wire at (2,0,0), door at (3,0,0): no sources yet -> door shut */
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 2.0f; a.tool_param[3] = 4.0f; /* wire */
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 3.0f; a.tool_param[3] = 7.0f; /* door */
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK((obs->occ_16x16x16[door_word] >> door_bit) & 1ULL,
              "door is shut with an unpowered wire");
        /* sensor beside the agent at (1,0,0): emits, wire conducts, door opens */
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 1.0f; a.tool_param[3] = 5.0f; /* sensor */
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(!((obs->occ_16x16x16[door_word] >> door_bit) & 1ULL),
              "sensor->wire->door: door opens when powered");
        /* remove the sensor: the network de-powers and the door shuts again */
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 1.0f; a.tool_param[3] = 0.0f; /* remove */
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK((obs->occ_16x16x16[door_word] >> door_bit) & 1ULL,
              "door shuts again when the sensor is removed");
        nexus_world_destroy(ws);
    }

    /* Rotate tool: quarter-turn an elongated welded compound */
    {
        NexusWorld *wr = make_world(31);
        NexusAction a;
        uint64_t occ_before[64];
        int occ_changed = 0, k;
        (void)nexus_world_reset(wr, 31, NW_OBS_FLAG_OCC_ONLY, obs);
        /* turn around first: the -Z side is clear of the starter cluster,
         * so the weld pair below merges with each other, not a starter block */
        memset(&a, 0, sizeof(a));
        a.look[0] = 3.14159265f;
        (void)nexus_world_step(wr, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SPAWN_BLOCK; a.tool_param[3] = 3.0f; /* metal */
        (void)nexus_world_step(wr, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SPAWN_BLOCK;
        a.tool_param[0] = 1.0f; a.tool_param[3] = 3.0f; /* touching neighbour */
        (void)nexus_world_step(wr, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_WELD_MERGE;
        (void)nexus_world_step(wr, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        for (k = 0; k < 5; k++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wr, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        memcpy(occ_before, obs->occ_16x16x16, sizeof(occ_before));
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_ROTATE;
        (void)nexus_world_step(wr, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        for (k = 0; k < 64; k++)
            if (occ_before[k] != obs->occ_16x16x16[k]) occ_changed = 1;
        CHECK(occ_changed, "ROTATE quarter-turns the welded compound (occ footprint changes)");
        nexus_world_destroy(wr);
    }

    /* Replay audit: recorded flight recorder re-simulates to the same hash */
    {
        NexusWorld *wp = make_world(77);
        char rp[128];
        uint64_t actual = 0, expected = 0;
        FILE *f;
        long fsize = 0;
        (void)nexus_world_reset(wp, 77, NW_OBS_FLAG_OCC_ONLY, obs);
        for (t = 0; t < 80; t++) {
            NexusAction a;
            memset(&a, 0, sizeof(a));
            a.move[0] = 0.5f;
            a.look[0] = 0.01f;
            if (t == 40) { a.tool_op = NW_TOOL_SPAWN_BLOCK; a.tool_param[3] = 2.0f; }
            (void)nexus_world_step(wp, &a, 1,
                                   NW_OBS_FLAG_OCC_ONLY | NW_OBS_FLAG_RECORD, obs);
        }
        snprintf(rp, sizeof(rp), NW_TEST_TMP "nw_test_%ld.replay", NW_TEST_PID());
        CHECK(nexus_world_export_replay(wp, rp) == NW_OK, "export replay for audit");
        CHECK(nexus_world_replay_verify(rp, &actual, &expected) == NW_OK, "replay audit runs");
        printf("     replay audit actual=%016llx expected=%016llx\n",
               (unsigned long long)actual, (unsigned long long)expected);
        CHECK(actual == expected && actual == nexus_world_state_hash(wp),
              "replay audit hash matches the live world hash");
        /* v2 header integrity (v3.3.1): a corrupted action must diverge
         * (actual != expected), a corrupted magic must be rejected. Hash
         * mismatches are determinism failures -- never silent passes. */
        {
            FILE *bf = fopen(rp, "rb");
            long sz = 0;
            uint8_t *bytes = NULL;
            CHECK(bf != NULL, "replay file readable for corruption checks");
            if (bf) {
                fseek(bf, 0, SEEK_END); sz = ftell(bf); fseek(bf, 0, SEEK_SET);
                bytes = (uint8_t *)malloc((size_t)sz);
                CHECK(bytes && fread(bytes, 1, (size_t)sz, bf) == (size_t)sz,
                      "read replay bytes");
                fclose(bf);
            }
            if (bytes) {
                char cp[128];
                FILE *cf;
                uint64_t ca = 0, ce = 0;
                snprintf(cp, sizeof(cp), NW_TEST_TMP "nw_test_%ld.replay.bad", NW_TEST_PID());
                /* 60 B v2 header; flip action #3's tool_op to SPAWN_BLOCK */
                bytes[60 + 3 * 52 + 36] = 2;
                cf = fopen(cp, "wb");
                CHECK(cf && fwrite(bytes, 1, (size_t)sz, cf) == (size_t)sz,
                      "write corrupted replay");
                if (cf) fclose(cf);
                CHECK(nexus_world_replay_verify(cp, &ca, &ce) == NW_OK && ca != ce,
                      "corrupted replay action diverges (strict audit)");
                bytes[0] ^= 0xFF; /* bad magic */
                cf = fopen(cp, "wb");
                if (cf) { (void)fwrite(bytes, 1, (size_t)sz, cf); fclose(cf); }
                CHECK(nexus_world_replay_verify(cp, &ca, &ce) != NW_OK,
                      "corrupted replay magic is rejected");
                remove(cp);
                free(bytes);
            }
        }
        /* Unrecorded run: header-only v2 file (60 B). Stepping without
         * RECORD must audit as a divergence (init != final, 0 actions),
         * never as a pass -- this is what a bare export of a stepped but
         * unrecorded world looks like, and the header now says so. */
        {
            NexusWorld *wu = make_world(78);
            char rp2[128];
            uint64_t ua = 0, ue = 0;
            FILE *uf;
            long usz = 0;
            (void)nexus_world_reset(wu, 78, NW_OBS_FLAG_OCC_ONLY, obs);
            for (t = 0; t < 5; t++) {
                NexusAction a;
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(wu, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            snprintf(rp2, sizeof(rp2), NW_TEST_TMP "nw_test_%ld.replay.empty", NW_TEST_PID());
            CHECK(nexus_world_export_replay(wu, rp2) == NW_OK, "export unrecorded replay");
            uf = fopen(rp2, "rb");
            if (uf) { fseek(uf, 0, SEEK_END); usz = ftell(uf); fclose(uf); }
            CHECK(usz == 60, "v2 replay header is 60 bytes with zero actions");
            CHECK(nexus_world_replay_verify(rp2, &ua, &ue) == NW_OK && ua != ue,
                  "unrecorded steps audit as divergence, not a pass");
            remove(rp2);
            nexus_world_destroy(wu);
        }
        f = fopen(rp, "rb");
        if (f) { fseek(f, 0, SEEK_END); fsize = ftell(f); fclose(f); remove(rp); }
        CHECK(fsize > 80 * 52, "replay file contains the recorded actions");
        nexus_world_destroy(wp);
    }

    /* Raycast golden checksums (v3.3.1): pin depth/normal/semantic/
     * stress packing across the raycast optimisation pass. A scripted
     * FULL_RAY run (movement, yaw sweep, sculpt, wire-through-door,
     * wedge) hashed at three checkpoints; any behavioural drift in
     * voxel DDA, entity sweep, door logic or packing trips this. */
    {
        NexusWorld *wgr = make_world(11);
        uint64_t sums[3] = {0, 0, 0};
        uint32_t gt;
        (void)nexus_world_reset(wgr, 11, NW_OBS_FLAG_OCC_ONLY, obs);
        for (gt = 0; gt < 240; gt++) {
            NexusAction a;
            scripted_action(gt, &a);
            (void)nexus_world_step(wgr, &a, 1, NW_OBS_FLAG_FULL_RAY, obs);
            if (gt == 59 || gt == 119 || gt == 239) {
                uint64_t h = 1469598103934665603ull;
                uint32_t pi;
                int slot = (gt == 59) ? 0 : (gt == 119) ? 1 : 2;
                for (pi = 0; pi < NW_OBS_PIXELS; pi++) {
                    uint32_t db;
                    memcpy(&db, &obs->depth[pi], 4);
                    h ^= db; h *= 1099511628211ull;
                    h ^= obs->normal_oct[pi]; h *= 1099511628211ull;
                    h ^= obs->semantic[pi]; h *= 1099511628211ull;
                    h ^= obs->stress_afford[pi]; h *= 1099511628211ull;
                }
                sums[slot] = h;
            }
        }
        printf("     raycast goldens: %016llx %016llx %016llx world=%016llx\n",
               (unsigned long long)sums[0], (unsigned long long)sums[1],
               (unsigned long long)sums[2],
               (unsigned long long)nexus_world_state_hash(wgr));
        CHECK(sums[0] == 0x8fcfeb31e416e938ull, "raycast golden @60 pinned");
        CHECK(sums[1] == 0x24e7705c383db7d3ull, "raycast golden @120 pinned");
        /* @240 was re-pinned for the v3.3.1 jump optimisation: identical
         * hit voxels/materials/normals, but depth carries the <=2e-6 m
         * boundary-jump parametrization epsilon (verified pixel-diff:
         * 0 semantic/normal changes). @60/@120 are bit-unchanged. */
        CHECK(sums[2] == 0xe4bfbc36dabff5afull, "raycast golden @240 pinned");
        CHECK(nexus_world_state_hash(wgr) == 0xdad0f28f52591980ull,
              "golden world hash @240 pinned");
        nexus_world_destroy(wgr);
    }

    /* Greedy GLB: starter export must be far below the naive cube-per-voxel size */
    {
        char gl[128];
        FILE *f;
        long sz = 0;
        snprintf(gl, sizeof(gl), NW_TEST_TMP "nw_test_%ld.glb", NW_TEST_PID());
        (void)nexus_world_reset(w, 42, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(nexus_world_export_glb(w, gl) == NW_OK, "export greedy glb");
        f = fopen(gl, "rb");
        if (f) { fseek(f, 0, SEEK_END); sz = ftell(f); fclose(f); remove(gl); }
        printf("     greedy glb size=%ld bytes\n", sz);
        CHECK(sz > 1000 && sz < 200000, "greedy-meshed glb is compact (<200KB starter)");
    }

    /* Hazard material (v2.2): adjacency drains the agent, telemetry flags it */
    {
        NexusWorld *wh = make_world(55);
        NexusAction a;
        float energy_before;
        (void)nexus_world_reset(wh, 55, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 1.0f; a.tool_param[3] = 8.0f; /* hazard beside agent */
        (void)nexus_world_step(wh, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        energy_before = obs->proprio[23]; /* hazard damage channel */
        CHECK(obs->telemetry[3] == 1.0f, "hazard adjacency sets telemetry hazard = 1");
        for (t = 0; t < 20; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wh, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        printf("     hazard: damage %.2f -> %.2f\n", energy_before, obs->proprio[23]);
        CHECK(obs->proprio[23] - energy_before >= 2.0f,
              "hazard damage accumulates while standing next to hazard voxel");
        nexus_world_destroy(wh);
    }

    /* Blast tool (v2.2): carves voxels in a sphere ahead of the agent */
    {
        NexusWorld *wb = make_world(56);
        NexusAction a;
        /* cell (0,1,3): local (8,9,11) in the occ cube around the agent */
        int bit = 8 + 16 * 9 + 256 * 11;
        (void)nexus_world_reset(wb, 56, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[1] = 1.0f; a.tool_param[2] = 3.0f; a.tool_param[3] = 1.0f;
        (void)nexus_world_step(wb, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK((obs->occ_16x16x16[bit / 64] >> (bit % 64)) & 1ULL,
              "blast target voxel present before blast");
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_BLAST; a.tool_param[3] = 2.0f;
        (void)nexus_world_step(wb, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(!((obs->occ_16x16x16[bit / 64] >> (bit % 64)) & 1ULL),
              "BLAST carves the voxel in its sphere");
        CHECK(obs->telemetry[9] >= 4.0f, "blast charges tool energy (radius x2)");
        nexus_world_destroy(wb);
    }

    /* Restitution (v2.2): a dropped metal block bounces, then settles (no jitter) */
    {
        NexusWorld *wm = make_world(57);
        NexusAction a;
        uint64_t occ_a[64];
        int same = 1, k;
        (void)nexus_world_reset(wm, 57, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SPAWN_BLOCK;
        a.tool_param[1] = 5.0f; a.tool_param[3] = 3.0f; /* metal, dropped from ~5 m */
        (void)nexus_world_step(wm, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        for (t = 0; t < 300; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wm, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        memcpy(occ_a, obs->occ_16x16x16, sizeof(occ_a));
        for (t = 0; t < 30; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wm, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        for (k = 0; k < 64; k++)
            if (occ_a[k] != obs->occ_16x16x16[k]) same = 0;
        CHECK(same, "dropped metal block settles after bouncing (occ stable)");
        CHECK(obs->telemetry[1] < 1e6f, "post-bounce telemetry finite");
        nexus_world_destroy(wm);
    }

    /* Rope joint (v2.3): grappled block is dragged along; unroped stays behind */
    {
        float az;
        int basez, lz, lz0, any_rope = 0, any_ctrl = 0, d;
        rope_trial(1, obs);
        az = obs->proprio[4];
        basez = (int)floorf(az) - 8;
        lz0 = (int)floorf(az + 1.0f) - basez;
        for (d = -1; d <= 1; d++) {
            int bit = 8 + 16 * 8 + 256 * (lz0 + d);
            if (lz0 + d >= 0 && lz0 + d < 16 &&
                ((obs->occ_16x16x16[bit / 64] >> (bit % 64)) & 1ULL))
                any_rope = 1;
        }
        printf("     rope: agent z=%.2f block-zone lz=%d\n", az, lz0);
        CHECK(any_rope, "roped block is dragged to within rope length of the agent");
        rope_trial(0, obs);
        az = obs->proprio[4];
        basez = (int)floorf(az) - 8;
        lz = (int)floorf(az + 1.0f) - basez;
        for (d = -1; d <= 1; d++) {
            int bit = 8 + 16 * 8 + 256 * (lz + d);
            if (lz + d >= 0 && lz + d < 16 &&
                ((obs->occ_16x16x16[bit / 64] >> (bit % 64)) & 1ULL))
                any_ctrl = 1;
        }
        CHECK(!any_ctrl, "control: unroped block is left behind (not dragged)");
    }

    /* Water (v2.3): a sculpted cell falls into a walled basin and pools */
    {
        NexusWorld *ww = make_world(62);
        NexusAction a;
        static const float walls[4][3] = {{1,0,3},{-1,0,3},{0,0,2},{0,0,4}};
        int bit_top = 8 + 16 * 11 + 256 * 11;   /* cell (0,3,3) */
        int bit_pool = 8 + 16 * 8 + 256 * 11;   /* cell (0,0,3) */
        int k;
        (void)nexus_world_reset(ww, 62, NW_OBS_FLAG_OCC_ONLY, obs);
        for (k = 0; k < 4; k++) {
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SCULPT_VOXEL;
            a.tool_param[0] = walls[k][0]; a.tool_param[1] = walls[k][1];
            a.tool_param[2] = walls[k][2]; a.tool_param[3] = 1.0f; /* stone walls */
            (void)nexus_world_step(ww, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[1] = 3.0f; a.tool_param[2] = 3.0f; a.tool_param[3] = 9.0f; /* water */
        (void)nexus_world_step(ww, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        for (t = 0; t < 12; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(ww, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        CHECK(!((obs->occ_16x16x16[bit_top / 64] >> (bit_top % 64)) & 1ULL),
              "sculpted water falls out of its spawn cell");
        CHECK(((obs->occ_16x16x16[bit_pool / 64] >> (bit_pool % 64)) & 1ULL),
              "water pools in the basin cell");
        nexus_world_destroy(ww);
    }

    /* Procedural terrain (v2.4): same seed -> identical hash; different
     * seed -> different world; far columns actually rise above y=1. */
    {
        uint64_t th1, th2, th3;
        int tall = 0, wx, wy, wz;
        NexusWorld *wt;
        NexusAction a;
        wt = make_world(71);
        (void)nexus_world_reset(wt, 71, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(nexus_world_gen_terrain(wt, 1234u, 4u) == NW_OK, "gen_terrain ok");
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(wt, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        th1 = nexus_world_state_hash(wt);
        for (wz = -8; wz < 8; wz++)
            for (wx = -8; wx < 8; wx++) {
                if (wx * wx + wz * wz < 36) continue;
                for (wy = 2; wy <= 5; wy++)
                    if (occ_bit(obs, wx, wy, wz)) tall = 1;
            }
        printf("     terrain: tall-far-cells present=%d hash=%016llx\n",
               tall, (unsigned long long)th1);
        CHECK(tall, "terrain far columns rise above y=1 (heightmap varies)");
        nexus_world_destroy(wt);
        wt = make_world(71);
        (void)nexus_world_reset(wt, 71, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_gen_terrain(wt, 1234u, 4u);
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(wt, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        th2 = nexus_world_state_hash(wt);
        CHECK(th2 == th1, "same terrain seed reproduces identical hash");
        nexus_world_destroy(wt);
        wt = make_world(71);
        (void)nexus_world_reset(wt, 71, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_gen_terrain(wt, 999u, 4u);
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(wt, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        th3 = nexus_world_state_hash(wt);
        CHECK(th3 != th1, "different terrain seed gives a different world");
        nexus_world_destroy(wt);
    }

    /* Wind (v2.4): a settled loose wood block is blown +X across the row
     * z=-6 (which starts empty); calm control stays put. */
    {
        int trial;
        for (trial = 0; trial < 2; trial++) {
            NexusWorld *ww2 = make_world(72);
            NexusAction a;
            int maxx = -999, x;
            (void)nexus_world_reset(ww2, 72, NW_OBS_FLAG_OCC_ONLY, obs);
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SPAWN_BLOCK;
            a.tool_param[0] = -6.0f; a.tool_param[2] = -8.0f; a.tool_param[3] = 2.0f; /* wood at (-6,0,-6) */
            (void)nexus_world_step(ww2, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            for (t = 0; t < 60; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(ww2, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            if (trial == 1)
                CHECK(nexus_world_set_wind(ww2, 30.0f, 0.0f, 0.0f) == NW_OK, "set_wind ok");
            for (t = 0; t < 240; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(ww2, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            for (x = -8; x < 8; x++)
                if (occ_bit(obs, x, 0, -6)) maxx = x;
            printf("     wind trial %d: max x in row z=-6 -> %d\n", trial, maxx);
            if (trial == 0)
                CHECK(maxx <= -6, "control: calm block stays at spawn");
            else
                CHECK(maxx >= -3, "storm wind blows loose block across the ground");
            nexus_world_destroy(ww2);
        }
    }

    /* Day/night (v2.4): midnight sun channel reads ~-1; unsheltered
     * agent takes thermal drain, a stone-ring shelter mostly prevents it. */
    {
        NexusWorld *wn = make_world(73);
        NexusAction a;
        float d0;
        int dx, dz, lvl;
        (void)nexus_world_reset(wn, 73, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(nexus_world_set_time(wn, 0.75f) == NW_OK, "set_time ok");
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(wn, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        d0 = obs->proprio[23];
        CHECK(obs->proprio[24] < -0.9f, "midnight sun elevation channel ~ -1");
        for (t = 0; t < 100; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wn, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        printf("     night open: damage %.2f -> %.2f\n", d0, obs->proprio[23]);
        CHECK(obs->proprio[23] - d0 >= 3.0f, "unsheltered midnight drains the agent");
        nexus_world_destroy(wn);
        /* sheltered twin: two stone rings around the agent, then midnight */
        wn = make_world(73);
        (void)nexus_world_reset(wn, 73, NW_OBS_FLAG_OCC_ONLY, obs);
        for (lvl = 1; lvl <= 2; lvl++)
            for (dz = -1; dz <= 1; dz++)
                for (dx = -1; dx <= 1; dx++) {
                    if (!dx && !dz) continue;
                    memset(&a, 0, sizeof(a));
                    a.tool_op = NW_TOOL_SCULPT_VOXEL;
                    a.tool_param[0] = (float)dx; a.tool_param[1] = (float)lvl;
                    a.tool_param[2] = (float)dz; a.tool_param[3] = 1.0f;
                    (void)nexus_world_step(wn, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
                }
        (void)nexus_world_set_time(wn, 0.75f);
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(wn, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        d0 = obs->proprio[23];
        for (t = 0; t < 100; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wn, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        printf("     night sheltered: damage %.2f -> %.2f enclosure=%.2f\n",
               d0, obs->proprio[23], obs->telemetry[2]);
        CHECK(obs->proprio[23] - d0 <= 1.0f, "stone shelter largely prevents night drain");
        nexus_world_destroy(wn);
    }

    /* Inventory loop (v3.0): sculpt -> collect -> proprio count + goal,
     * place-from-inventory consumes, place-without-stock is a no-op. */
    {
        NexusWorld *wi = make_world(81);
        NexusAction a;
        NexusGoalDesc goal;
        (void)nexus_world_reset(wi, 81, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 1.0f; a.tool_param[3] = (float)NW_MAT_STONE;
        (void)nexus_world_step(wi, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(occ_bit(obs, 1, 0, 0) == 1, "inventory trial stone sculpted");
        memset(&goal, 0, sizeof(goal));
        goal.term_count = 1;
        goal.terms[0].op = NW_GOAL_INVENTORY_COUNT;
        goal.terms[0].weight = 1.0f;
        goal.terms[0].threshold = 1.0f;
        (void)nexus_world_set_goal(wi, &goal);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_COLLECT; a.tool_param[0] = 1.0f;
        (void)nexus_world_step(wi, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        printf("     inventory stone=%.0f done=%u\n", obs->proprio[25], obs->done_reason);
        CHECK(obs->proprio[25] == 1.0f && !occ_bit(obs, 1, 0, 0),
              "COLLECT harvests voxel into inventory channel");
        CHECK(obs->done_reason == 1, "INVENTORY_COUNT goal completes on collect");
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_PLACE_INVENTORY;
        a.tool_param[0] = 1.0f; a.tool_param[3] = (float)NW_MAT_STONE;
        (void)nexus_world_step(wi, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(obs->proprio[25] == 0.0f && occ_bit(obs, 1, 0, 0) == 1,
              "PLACE_INVENTORY consumes stock and rebuilds the voxel");
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_PLACE_INVENTORY;
        a.tool_param[2] = 1.0f; a.tool_param[3] = (float)NW_MAT_WOOD;
        (void)nexus_world_step(wi, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(!occ_bit(obs, 0, 0, 1), "PLACE_INVENTORY with no stock is a no-op");
        nexus_world_destroy(wi);
    }

    /* Fire (v3.0): ignited wood spreads to leaf above (leaf burns out,
     * wood still burning); fire next to the agent damages; water kills it. */
    {
        NexusWorld *wf = make_world(82);
        NexusAction a;
        float d0;
        (void)nexus_world_reset(wf, 82, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = -2.0f; a.tool_param[1] = 0.0f; a.tool_param[2] = -2.0f;
        a.tool_param[3] = (float)NW_MAT_WOOD;
        (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = -2.0f; a.tool_param[1] = 1.0f; a.tool_param[2] = -2.0f;
        a.tool_param[3] = (float)NW_MAT_LEAF;
        (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_IGNITE;
        a.tool_param[0] = -2.0f; a.tool_param[2] = -2.0f;
        (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        for (t = 0; t < 90; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        printf("     fire: leaf_bit=%d wood_bit=%d burning_cells=%.0f\n",
               occ_bit(obs, -2, 1, -2), occ_bit(obs, -2, 0, -2), obs->proprio[40]);
        CHECK(!occ_bit(obs, -2, 1, -2), "fire spreads to leaf and leaf burns out");
        CHECK(occ_bit(obs, -2, 0, -2) == 1 && obs->proprio[40] >= 1.0f,
              "ignited wood keeps burning after leaf is gone");
        nexus_world_destroy(wf);
        /* damage + extinguish twin */
        wf = make_world(82);
        (void)nexus_world_reset(wf, 82, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 1.0f; a.tool_param[3] = (float)NW_MAT_WOOD;
        (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_IGNITE; a.tool_param[0] = 1.0f;
        (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        for (t = 0; t < 4; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        d0 = obs->proprio[23];
        CHECK(d0 >= 1.0f, "adjacent fire damages the agent like hazard");
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SCULPT_VOXEL;
        a.tool_param[0] = 1.0f; a.tool_param[1] = 1.0f;
        a.tool_param[3] = (float)NW_MAT_WATER;
        (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(!occ_bit(obs, 1, 0, 0),
              "water dropped on a fire extinguishes it");
        for (t = 0; t < 10; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wf, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        CHECK(obs->proprio[23] == d0, "damage stops once the fire is out");
        nexus_world_destroy(wf);
    }

    /* Weather (v3.0): rain pools on the ground, snow piles up, storm
     * lightning flashes eventually; proprio weather channels report. */
    {
        int wx, wz, cnt;
        uint64_t wh;
        NexusWorld *ww3;
        NexusAction a;
        for (wz = 0; wz < 2; wz++) { /* 0=rain control pair handled below */
            (void)wz;
            break;
        }
        ww3 = make_world(83);
        (void)nexus_world_reset(ww3, 83, NW_OBS_FLAG_OCC_ONLY, obs);
        for (t = 0; t < 120; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(ww3, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        wh = nexus_world_state_hash(ww3);
        nexus_world_destroy(ww3);
        ww3 = make_world(83);
        (void)nexus_world_reset(ww3, 83, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(nexus_world_set_weather(ww3, NW_WEATHER_RAIN, 1.0f) == NW_OK, "set_weather rain ok");
        for (t = 0; t < 120; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(ww3, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        cnt = 0;
        for (wz = -8; wz <= -5; wz++)
            for (wx = 2; wx <= 7; wx++)
                if (occ_bit(obs, wx, 0, wz)) cnt++;
        printf("     rain: ground cells in dry region=%d weather=%.0f\n", cnt, obs->proprio[37]);
        CHECK(cnt > 0, "rain falls and pools on the ground");
        CHECK(obs->proprio[37] == (float)NW_WEATHER_RAIN && obs->proprio[38] == 1.0f,
              "proprio reports weather enum + intensity");
        CHECK(nexus_world_state_hash(ww3) != wh, "rainy world diverges from clear control");
        nexus_world_destroy(ww3);
        /* snow */
        ww3 = make_world(83);
        (void)nexus_world_reset(ww3, 83, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_set_weather(ww3, NW_WEATHER_SNOW, 1.0f);
        for (t = 0; t < 120; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(ww3, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        cnt = 0;
        for (wz = -8; wz <= -5; wz++)
            for (wx = 2; wx <= 7; wx++)
                if (occ_bit(obs, wx, 0, wz)) cnt++;
        printf("     snow: ground cells in dry region=%d\n", cnt);
        CHECK(cnt > 0, "snow falls and piles up on the ground");
        nexus_world_destroy(ww3);
        /* storm lightning */
        ww3 = make_world(84);
        (void)nexus_world_reset(ww3, 84, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_set_weather(ww3, NW_WEATHER_STORM, 1.0f);
        {
            int saw = 0;
            for (t = 0; t < 600 && !saw; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(ww3, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
                if (obs->telemetry[15] > 0.0f) saw = 1;
            }
            printf("     storm: lightning saw=%d at tick %u\n", saw, (unsigned)t);
            CHECK(saw, "storm produces lightning flashes");
        }
        nexus_world_destroy(ww3);
    }

    /* Creature (v3.0): spawns, reports in proprio, wanders off its cell. */
    {
        NexusWorld *wc = make_world(85);
        NexusAction a;
        double cx0 = 0, cz0 = 0, cx1 = 0, cz1 = 0;
        int n0 = 0, n1 = 0, x, z;
        (void)nexus_world_reset(wc, 85, NW_OBS_FLAG_OCC_ONLY, obs);
        memset(&a, 0, sizeof(a));
        a.tool_op = NW_TOOL_SPAWN_CREATURE;
        a.tool_param[0] = -2.0f; a.tool_param[2] = -8.0f;
        (void)nexus_world_step(wc, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        CHECK(obs->proprio[39] == 1.0f, "spawned creature counted in proprio");
        /* centroid of ground-plane bits excluding the known starter set */
        for (z = -8; z < 8; z++)
            for (x = -8; x < 8; x++) {
                if ((x == 0 && z == 2) || (x == 1 && z == 2) || (x == 0 && z == 3) ||
                    (x == -3 && z == 3) || (x == 4 && z == 2) || (x == 4 && z == 3) ||
                    (x == -6 && z == -2))
                    continue;
                if (occ_bit(obs, x, 0, z)) { cx0 += x; cz0 += z; n0++; }
            }
        if (n0) { cx0 /= n0; cz0 /= n0; }
        for (t = 0; t < 120; t++) {
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(wc, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        }
        for (z = -8; z < 8; z++)
            for (x = -8; x < 8; x++) {
                if ((x == 0 && z == 2) || (x == 1 && z == 2) || (x == 0 && z == 3) ||
                    (x == -3 && z == 3) || (x == 4 && z == 2) || (x == 4 && z == 3) ||
                    (x == -6 && z == -2))
                    continue;
                if (occ_bit(obs, x, 0, z)) { cx1 += x; cz1 += z; n1++; }
            }
        if (n1) { cx1 /= n1; cz1 /= n1; }
        printf("     creature: centroid (%.1f,%.1f)->(%.1f,%.1f) cells %d->%d\n",
               cx0, cz0, cx1, cz1, n0, n1);
        CHECK(n0 > 0 && (cx0 != cx1 || cz0 != cz1),
              "creature wanders away from its spawn cell");
        nexus_world_destroy(wc);
    }

    /* Structures (v3.0): same seed reproduces, different seed diverges,
     * and structures change the terrain-only world. */
    {
        uint64_t sh1, sh2, sh3, sh0;
        NexusWorld *ws;
        NexusAction a;
        ws = make_world(86);
        (void)nexus_world_reset(ws, 86, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_gen_terrain(ws, 555u, 3u);
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        sh0 = nexus_world_state_hash(ws);
        nexus_world_destroy(ws);
        ws = make_world(86);
        (void)nexus_world_reset(ws, 86, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_gen_terrain(ws, 555u, 3u);
        CHECK(nexus_world_gen_structures(ws, 777u) == NW_OK, "gen_structures ok");
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        sh1 = nexus_world_state_hash(ws);
        CHECK(sh1 != sh0, "structures change the terrain world");
        nexus_world_destroy(ws);
        ws = make_world(86);
        (void)nexus_world_reset(ws, 86, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_gen_terrain(ws, 555u, 3u);
        (void)nexus_world_gen_structures(ws, 777u);
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        sh2 = nexus_world_state_hash(ws);
        CHECK(sh2 == sh1, "same structure seed reproduces identical hash");
        nexus_world_destroy(ws);
        ws = make_world(86);
        (void)nexus_world_reset(ws, 86, NW_OBS_FLAG_OCC_ONLY, obs);
        (void)nexus_world_gen_terrain(ws, 555u, 3u);
        (void)nexus_world_gen_structures(ws, 778u);
        memset(&a, 0, sizeof(a));
        (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
        sh3 = nexus_world_state_hash(ws);
        CHECK(sh3 != sh1, "different structure seed diverges");
        nexus_world_destroy(ws);
    }

    /* Gravity + substeps + perf stats (v3.1) */
    {
        int trial, tops[2];
        uint64_t ghash[2];
        for (trial = 0; trial < 2; trial++) {
            NexusWorld *wg = make_world(87);
            NexusAction a;
            int topy = -1, x;
            (void)nexus_world_reset(wg, 87, NW_OBS_FLAG_OCC_ONLY, obs);
            if (trial == 0)
                CHECK(nexus_world_set_gravity(wg, 1.0f) == NW_OK, "set_gravity ok");
            else
                (void)nexus_world_set_gravity(wg, 9.81f);
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SPAWN_BLOCK;
            a.tool_param[0] = -6.0f; a.tool_param[1] = 5.0f; a.tool_param[2] = -6.0f;
            a.tool_param[3] = (float)NW_MAT_WOOD;
            (void)nexus_world_step(wg, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            for (t = 0; t < 30; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(wg, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            for (x = 0; x <= 10; x++)
                if (occ_bit(obs, -6, x, -4)) topy = x; /* spawn z = 2 fwd - 6 */
            tops[trial] = topy;
            ghash[trial] = nexus_world_state_hash(wg);
            nexus_world_destroy(wg);
        }
        printf("     gravity: moon top=%d earth top=%d\n", tops[0], tops[1]);
        CHECK(tops[0] > tops[1] && ghash[0] != ghash[1],
              "low gravity keeps the dropped block airborne longer");
        /* gravity round-trips through hot-state */
        {
            NexusWorld *wg = make_world(88);
            NexusWorld *wg2 = make_world(88);
            void *blob;
            size_t bs;
            (void)nexus_world_reset(wg, 88, NW_OBS_FLAG_OCC_ONLY, obs);
            (void)nexus_world_set_gravity(wg, 2.5f);
            bs = nexus_world_hot_state_size(wg);
            blob = malloc(bs);
            CHECK(nexus_world_save_hot_state(wg, blob, bs) == NW_OK, "save gravity hot-state");
            (void)nexus_world_reset(wg2, 88, NW_OBS_FLAG_OCC_ONLY, obs);
            CHECK(nexus_world_load_hot_state(wg2, blob, bs) == NW_OK &&
                  nexus_world_state_hash(wg2) == nexus_world_state_hash(wg),
                  "gravity survives hot-state round-trip (hash equal)");
            free(blob);
            nexus_world_destroy(wg);
            nexus_world_destroy(wg2);
        }
        /* substeps: validation + observable divergence */
        {
            NexusWorld *ws = make_world(89);
            uint64_t h1, h2;
            NexusAction a;
            (void)nexus_world_reset(ws, 89, NW_OBS_FLAG_OCC_ONLY, obs);
            CHECK(nexus_world_set_substeps(ws, 2u) == NW_OK, "set_substeps ok");
            CHECK(nexus_world_set_substeps(ws, 99u) == NW_ERR_INVALID_ARG,
                  "set_substeps rejects out-of-range");
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SPAWN_BLOCK;
            a.tool_param[1] = 5.0f; a.tool_param[3] = (float)NW_MAT_WOOD;
            (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            for (t = 0; t < 60; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            h1 = nexus_world_state_hash(ws);
            nexus_world_destroy(ws);
            ws = make_world(89);
            (void)nexus_world_reset(ws, 89, NW_OBS_FLAG_OCC_ONLY, obs);
            (void)nexus_world_set_substeps(ws, 1u);
            memset(&a, 0, sizeof(a));
            a.tool_op = NW_TOOL_SPAWN_BLOCK;
            a.tool_param[1] = 5.0f; a.tool_param[3] = (float)NW_MAT_WOOD;
            (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            for (t = 0; t < 60; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(ws, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            h2 = nexus_world_state_hash(ws);
            CHECK(h1 != h2, "substep count enters the state hash (config-divergent worlds)");
            nexus_world_destroy(ws);
        }
        /* perf stats: counters advance with simulated work */
        {
            NexusWorld *wp = make_world(90);
            NexusPerfStats s0, s1;
            NexusAction a;
            (void)nexus_world_reset(wp, 90, NW_OBS_FLAG_OCC_ONLY, obs);
            memset(&s0, 0, sizeof(s0));
            CHECK(nexus_world_perf_stats(wp, &s0) == NW_OK, "perf_stats callable");
            for (t = 0; t < 10; t++) {
                memset(&a, 0, sizeof(a));
                (void)nexus_world_step(wp, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
            memset(&s1, 0, sizeof(s1));
            (void)nexus_world_perf_stats(wp, &s1);
            printf("     perf: substeps +%llu lookups +%llu hits +%llu supports +%llu\n",
                   (unsigned long long)(s1.substeps - s0.substeps),
                   (unsigned long long)(s1.chunk_lookups - s0.chunk_lookups),
                   (unsigned long long)(s1.chunk_cache_hits - s0.chunk_cache_hits),
                   (unsigned long long)(s1.stress_supports - s0.stress_supports));
            CHECK(s1.substeps - s0.substeps == 40u,
                  "perf substeps counter tracks 4 substeps x 10 ticks");
            CHECK(s1.chunk_lookups > s0.chunk_lookups &&
                  s1.chunk_cache_hits > s0.chunk_cache_hits,
                  "chunk page cache serves repeated lookups");
            CHECK(s1.stress_supports > s0.stress_supports,
                  "stress supporter scans counted");
            nexus_world_destroy(wp);
        }
    }

    /* Stress fracture: a tall wood tower must crush its base eventually.
     * Spawn 14 wood blocks stacked at one spot via repeated spawn+lifts. */
    {
        NexusWorld *w4 = make_world(5);
        uint32_t fractured0;
        int cracks = 0;
        (void)nexus_world_reset(w4, 5, NW_OBS_FLAG_OCC_ONLY, obs);
        fractured0 = 0; (void)fractured0;
        {
            int k;
            for (k = 0; k < 14; k++) {
                NexusAction a;
                memset(&a, 0, sizeof(a));
                a.tool_op = NW_TOOL_SPAWN_BLOCK;
                a.tool_param[3] = 2.0f; /* wood */
                a.tool_param[0] = 2.0f; a.tool_param[2] = 0.0f;
                /* lift into a column: param y offsets from agent centre */
                a.tool_param[1] = -0.4f + (float)(k % 3) * 0.0f;
                (void)nexus_world_step(w4, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            }
        }
        for (t = 0; t < 400; t++) {
            NexusAction a;
            memset(&a, 0, sizeof(a));
            (void)nexus_world_step(w4, &a, 1, NW_OBS_FLAG_OCC_ONLY, obs);
            if (obs->telemetry[1] > 1.0f) cracks = 1;
        }
        printf("     stress: fractured=%u peak=%.3f saw_over=%d\n",
               (unsigned)obs->telemetry[6], obs->telemetry[1], cracks);
        /* informative, not fatal: spawn columns land apart; we only assert sane telemetry */
        CHECK(obs->telemetry[6] >= 1.0f, "overstressed wood tower fractures (collapse emerges)");
        CHECK(cracks, "peak stress ratio exceeded 1 during tower collapse");
        nexus_world_destroy(w4);
    }

    /* ---- Windows hardening (v3.3.1): NRP4 on-disk layout audit ----
     * Offsets are compile-time pinned in determinism.c (packed mirror
     * struct + static asserts); here we verify them against a real
     * exported file byte-for-byte and print the layout for the log. */
    {
        NexusWorld *wr = make_world(777);
        NexusWorld *wchk;
        char rp[128];
        char mag[5];
        FILE *f = NULL;
        unsigned char hdr[60];
        uint64_t init_from_file = 0, count_from_file = 0, seed_from_file = 0;
        uint32_t abi_from_file = 0, maxent_from_file = 0;
        long fsize = -1;
        memset(hdr, 0, sizeof(hdr));
        snprintf(rp, sizeof(rp), NW_TEST_TMP "nw_test_%ld.replay.hdr", NW_TEST_PID());
        CHECK(wr != NULL &&
              nexus_world_reset(wr, 777, NW_OBS_FLAG_OCC_ONLY, NULL) == NW_OK &&
              nexus_world_export_replay(wr, rp) == NW_OK,
              "export replay for NRP4 header audit");
        f = fopen(rp, "rb");
        CHECK(f != NULL, "NRP4 audit file opens");
        if (f) {
            CHECK(fread(hdr, 1, 60, f) == 60, "NRP4 header is 60 bytes");
            memcpy(mag, hdr, 4); mag[4] = '\0';
            memcpy(&abi_from_file, hdr + 4, 4);
            memcpy(&seed_from_file, hdr + 8, 8);
            memcpy(&count_from_file, hdr + 24, 8);
            memcpy(&init_from_file, hdr + 40, 8);
            memcpy(&maxent_from_file, hdr + 52, 4);
            fseek(f, 0, SEEK_END);
            fsize = ftell(f);
            fclose(f);
            printf("     NRP4 hdr: magic@0=%.4s abi@4=%u seed@8=%llu count@24=%llu init@40=%016llx maxent@52=%u (tick@16 final@32 cfg@48/56)\n",
                   mag, abi_from_file, (unsigned long long)seed_from_file,
                   (unsigned long long)count_from_file,
                   (unsigned long long)init_from_file, maxent_from_file);
            CHECK(memcmp(hdr, "NRP4", 4) == 0, "NRP4 magic at offset 0");
            CHECK(abi_from_file == NEXUS_WORLD_ABI_VERSION, "abi_version at offset 4");
            CHECK(seed_from_file == 777, "seed at offset 8");
            CHECK(count_from_file == 0, "action_count at offset 24 (fresh reset)");
            CHECK(maxent_from_file == 256, "cfg.max_entities at offset 52");
            CHECK(fsize == 60, "zero-action replay file is exactly the 60 B header");
            remove(rp);
        }
        wchk = make_world(777);
        CHECK(wchk != NULL &&
              nexus_world_reset(wchk, 777, NW_OBS_FLAG_OCC_ONLY, NULL) == NW_OK &&
              nexus_world_state_hash(wchk) == init_from_file,
              "init_hash@40 equals fresh reset(seed) state hash");
        if (wchk) nexus_world_destroy(wchk);
        if (wr) nexus_world_destroy(wr);
    }

    /* NW_OBS_FLAG_RECORD must record even when enable_wal=0: the flag
     * is OR-ed with the WAL gate at the record site (world.c). Pinned
     * here because Python defaults enable_wal=False -- auditable
     * replays must still be producible via the per-tick flag. */
    {
        NexusWorld *wr = make_world(1234); /* make_world leaves enable_wal=0 */
        char rp[128];
        uint64_t act_hash = 0, exp_hash = 0, want = 0;
        uint32_t t;
        NexusAction a;
        FILE *f = NULL;
        long fsize = -1;
        memset(&a, 0, sizeof(a));
        a.move[0] = 0.4f; a.move[1] = 0.1f; a.agent_id = 0;
        snprintf(rp, sizeof(rp), NW_TEST_TMP "nw_test_%ld.replay.rec", NW_TEST_PID());
        CHECK(wr != NULL &&
              nexus_world_reset(wr, 1234, NW_OBS_FLAG_OCC_ONLY, NULL) == NW_OK,
              "create wal-off world for RECORD audit");
        for (t = 0; t < 25; t++)
            nexus_world_step(wr, &a, 1, NW_OBS_FLAG_RECORD, NULL);
        if (wr) want = nexus_world_state_hash(wr);
        CHECK(wr != NULL && nexus_world_export_replay(wr, rp) == NW_OK,
              "export RECORD-only replay (enable_wal=0)");
        f = fopen(rp, "rb");
        if (f) { fseek(f, 0, SEEK_END); fsize = ftell(f); fclose(f); }
        CHECK(fsize == 60 + 25 * (long)sizeof(NexusAction),
              "RECORD flag appended 25 actions with enable_wal=0 (60+25*52 B)");
        CHECK(nexus_world_replay_verify(rp, &act_hash, &exp_hash) == NW_OK &&
              act_hash == want && want != 0,
              "RECORD-only replay verifies to identical hash");
        remove(rp);
        if (wr) nexus_world_destroy(wr);
    }

    /* public voxel accessor (v3.3.1): exported for bridge tooling;
     * must agree with the sculpted starter scene + absent regions */
    CHECK(nexus_world_voxel_get(NULL, 0, 0, 0) == 0 &&
          nexus_world_voxel_get(w, 100000, 100000, 100000) == 0,
          "public voxel_get: null world / absent chunk reads empty");
    {
        int32_t gm = nexus_world_voxel_get(w, 0, -1, 0);
        CHECK(gm == NW_MAT_STONE || gm == NW_MAT_WOOD || gm == NW_MAT_EMPTY,
              "public voxel_get: starter-scene ground cell is sane");
    }

    nexus_world_destroy(w);
    free(hot);
    free(obs);
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
