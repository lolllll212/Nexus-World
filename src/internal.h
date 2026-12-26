/* Internal shared definitions for nexus_world. Not installed. */
#ifndef NW_INTERNAL_H
#define NW_INTERNAL_H

#include "nexus_world.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#if defined(_MSC_VER) && defined(_M_X64)
#include <intrin.h>
#elif !defined(__x86_64__)
#include <time.h>
#endif

/* Cheap cycle counter for the raycast timing breakdown (v3.3.1).
 * Units: TSC cycles on x86_64, nanoseconds elsewhere -- use the
 * counters for relative shares, not absolute cross-platform math. */
static inline uint64_t nw_now_cycles(void)
{
#if !defined(_MSC_VER) && (defined(__x86_64__) || defined(_M_X64))
    return (uint64_t)__builtin_ia32_rdtsc();
#elif defined(_MSC_VER) && defined(_M_X64)
    return (uint64_t)__rdtsc();
#elif defined(_MSC_VER)
    /* 32-bit MSVC: no __rdtsc/clock_gettime path (shipped Windows
     * builds are x64). Sampled counters stay 0 -- phase shares only,
     * never simulation semantics. */
    return 0;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
#endif
}

#define NW_ENTITY_AGENT   0u
#define NW_ENTITY_BLOCK   1u
#define NW_ENTITY_COMPOUND 2u
#define NW_ENTITY_CREATURE 3u /* autonomous wandering body (v3.0) */

#define NW_FLAG_HELD     1u
#define NW_FLAG_SLEEPING 2u
#define NW_FLAG_WELDED   4u

#define NW_GRAVITY 9.81f
#define NW_AGENT_SPEED 4.0f
#define NW_AGENT_HALF_Y 0.9f
#define NW_STRESS_FRACTURE_TICKS 45u

/* Pointer-free entity record: safe to memcpy into hot-state snapshots.
 * id is stable across swap-removal; index 0 is always the agent. */
typedef struct {
    uint32_t id;
    uint32_t kind;      /* NW_ENTITY_* */
    uint32_t material;  /* NwMaterial */
    uint32_t flags;     /* NW_FLAG_* */
    float    pos[3];
    float    vel[3];
    float    half[3];
    float    prev[3];   /* XPBD previous position (per substep) */
    float    yaw;
    float    pitch;
    float    mass;
    float    inv_mass;  /* 0 = kinematic / static */
    float    stress_ratio;
    float    repaired;  /* ticks of boosted yield remaining */
    uint32_t stress_ticks;
    uint32_t sleep_ticks;
    uint32_t supported;
    uint32_t grounded;
    float    sub_frac;    /* submerged fraction, cached per tick (derived) */
} NwEntity;

/* XPBD rope joint (inequality distance constraint, v2.3): keeps the two
 * bodies within rest_length of each other. Pointer-free (entity ids). */
typedef struct {
    uint32_t a_id;
    uint32_t b_id;
    float    rest;
    uint32_t pad;
} NwJoint;

/* Reference-counted copy-on-write voxel chunk page (16^3). */
typedef struct NwChunk {
    int32_t  c[3];                       /* chunk coordinates */
    uint8_t  vox[NW_CHUNK_VOXELS];       /* index x + 16*z + 256*y */
    uint8_t  sigvox[NW_CHUNK_VOXELS];    /* per-voxel signal level (derived,
                                          * recomputed each tick; not hashed
                                          * or serialised -- see chunk_world.c) */
    uint8_t  burn[NW_CHUNK_VOXELS];      /* fire burn-down timer per voxel
                                          * (v3.0; hashed + serialised sparse) */
    uint8_t  sig;                        /* sticky injector level of this chunk */
    uint8_t  dirty;                      /* modified since last sync */
    int32_t  refcount;                   /* worlds sharing this page */
    uint32_t solid_count;                /* ray-blocking voxels (v3.3.1):
                                          * all but EMPTY/WATER/FIRE (doors
                                          * counted: signal-dependent) */
    uint32_t water_count;                /* maintained by voxel_set (v2.3 perf) */
    uint32_t conductor_count;            /* wire+sensor+actuator cells */
    uint32_t fire_count;                 /* burning cells (v3.0) */
    uint32_t snow_count;                 /* settled/falling snow cells (v3.0) */
} NwChunk;

/* Superchunk occupancy entry (v3.3.1 raycast level-2 skipping):
     * one per 4x4x4-chunk block (64^3 voxels) holding >=1 solid chunk.
     * refs==0 marks an empty hash slot. */
typedef struct {
    int32_t  c[3];   /* superchunk coords (chunk coord >> 2) */
    uint32_t refs;   /* solid chunks inside; 0 = empty slot */
} NwScEntry;

struct NexusWorld {
    NexusWorldConfig cfg;
    uint64_t tick;
    uint32_t seed;
    /* PCG32 */
    uint32_t rng_state;
    uint32_t rng_inc;
    float    yaw;
    float    pitch;

    NwEntity *entities;
    uint32_t  entity_count;
    uint32_t  next_entity_id;

    NwChunk **chunks;        /* unique coordinates per world */
    uint32_t  chunk_count;
    NwChunk **slots;         /* open-addressing coord -> chunk hash */
    uint32_t  slot_cap;

    NexusGoalDesc goal;
    float    goal_progress[NW_MAX_GOAL_TERMS];
    float    goal_prev[NW_MAX_GOAL_TERMS];
    uint32_t goal_satisfied[NW_MAX_GOAL_TERMS];
    uint32_t goal_done;

    NexusAction *replay;
    size_t       replay_len;
    size_t       replay_cap;
    uint64_t     replay_init_hash; /* state hash at last create/reset;
                                      replay v2 header origin (v3.3.1) */

    NwJoint *joints;
    uint32_t joint_count;
    uint32_t joint_cap;

    /* reusable per-world scratch buffer (v3.1 perf): tick solvers grow it
     * once and reuse it instead of malloc/free every tick. Never held
     * across calls into another scratch user; not hashed/serialised. */
    uint8_t *scratch;
    size_t   scratch_cap;
    /* one-entry chunk page cache (v3.1 perf), invalidated whenever the
     * page table changes (rebuild_slots / clear / sync replacement) */
    NwChunk *chunk_cache;
    /* superchunk table for raycast fan skipping (v3.3.1), rebuilt by
     * nw_raycast_fan_begin at every obs fan; sc_active gates its use */
    NwScEntry *sc_tab;
    uint32_t   sc_cap;
    uint32_t   sc_active;
    int32_t  chunk_cache_c[3];
    uint32_t chunk_cache_valid;
    uint32_t chunk_cache_present;
    /* diagnostics counters (v3.1): per-handle cumulative, not hashed */
    uint64_t perf_substeps;
    uint64_t perf_chunk_lookups;
    uint64_t perf_chunk_hits;
    uint64_t perf_raycasts;
    uint64_t perf_signal_cells;
    uint64_t perf_stress_supports;
    /* raycast phase cycles (v3.3.1; lookup is a subset of vox).
     * Sampled: only every 64th ray is timed (DDA cache misses are far
     * too frequent for full-rate rdtsc pairs), so cycle totals are
     * ~1/64 of true totals -- phase *shares* are unbiased. */
    uint32_t rc_sampling;
    uint64_t perf_rc_vox_cycles;
    uint64_t perf_rc_lookup_cycles;
    uint64_t perf_rc_ent_cycles;
    uint64_t perf_rc_pack_cycles;

    /* cached telemetry (refreshed every tick) */
    float    peak_stress_ratio;
    float    peak_stress_tick;
    float    enclosure_score;
    float    min_com_margin;
    float    agent_com_margin;
    float    slip_impulse;
    float    delta_energy;
    float    signal_current;  /* this tick */
    float    signal_sticky;   /* last WIRE_SIGNAL level */
    float    energy_used;
    float    hazard_damage;     /* accumulated adjacent-hazard damage (v2.2) */
    float    hazard_proximity;  /* 1 while a hazard voxel touches the agent */
    float    wind[3];           /* environment wind acceleration (v2.4) */
    float    time_frac;         /* day/night clock 0..1 (v2.4) */
    float    gravity;           /* world gravity m/s^2 (v3.1, default NW_GRAVITY) */
    uint32_t weather;           /* NwWeather (v3.0) */
    float    weather_intensity; /* 0..1 (v3.0) */
    uint32_t lightning;         /* ticks of lightning flash remaining (v3.0) */
    uint32_t inventory[NW_MAT_SNOW + 1]; /* collected voxel counts (v3.0) */
    uint32_t fractured_count;
    uint32_t last_fracture_id;
    uint32_t fractures_this_tick;
    uint32_t held_id;         /* 0 = none (agent id is also 0; see held flag) */
    uint32_t has_held;
    int32_t  nearest_defect_entity;
    float    nearest_defect_dist;
    char     last_error[128];
};

/* --- determinism.c --- */
void     nw_rng_seed(NexusWorld *w, uint32_t seed);
uint32_t nw_rng_next(NexusWorld *w);
float    nw_rng_float(NexusWorld *w); /* [0,1) */
uint64_t nw_hash_world(const NexusWorld *w);
void     nw_set_error(NexusWorld *w, const char *msg);
int      nw_finite_f(float f);
int      nw_action_finite(const NexusAction *a);

/* --- arena.c (chunk pool / CoW page table) --- */
NwChunk *nw_chunk_alloc(int32_t cx, int32_t cy, int32_t cz);
void     nw_chunk_retain(NwChunk *c);
void     nw_chunk_release(NwChunk *c); /* frees at refcount 0 */
NwChunk *nw_chunk_cow(NexusWorld *w, NwChunk *c); /* writable copy if shared */
int      nw_rebuild_slots(NexusWorld *w);

/* --- chunk_world.c --- */
NwChunk *nw_chunk_find(const NexusWorld *w, int32_t cx, int32_t cy, int32_t cz);
NwChunk *nw_chunk_find_or_create(NexusWorld *w, int32_t cx, int32_t cy, int32_t cz);
void     nw_world_clear_chunks(NexusWorld *w);
int      nw_voxel_get(const NexusWorld *w, int32_t x, int32_t y, int32_t z);
int      nw_voxel_set(NexusWorld *w, int32_t x, int32_t y, int32_t z, uint32_t mat);
int      nw_mat_solid_for_chunk(const NexusWorld *w, const NwChunk *c, int mat);
int      nw_voxel_solid(const NexusWorld *w, int32_t x, int32_t y, int32_t z);
int      nw_chunk_solid_at(const NexusWorld *w, const NwChunk *c, int lx, int ly, int lz);
int      nw_signal_at(const NexusWorld *w, int32_t x, int32_t y, int32_t z);
int      nw_door_powered(const NexusWorld *w, int32_t x, int32_t y, int32_t z);
void     nw_update_signals(NexusWorld *w); /* per-voxel sensor/wire network solve */
void     nw_update_water(NexusWorld *w);   /* cellular fluid flow (v2.3) + snow (v3.0) */
void     nw_update_fire(NexusWorld *w);    /* cellular burning/spread (v3.0) */
int      nw_burn_at(const NexusWorld *w, int32_t x, int32_t y, int32_t z);
void     nw_set_burn(NexusWorld *w, int32_t x, int32_t y, int32_t z, uint8_t ticks);
void     nw_prune_joints(NexusWorld *w);   /* drop ropes referencing dead entities */

float nw_mat_density(uint32_t mat);
float nw_mat_yield(uint32_t mat);      /* kg-force per m^2 at ratio 1.0 */
float nw_mat_affordance(uint32_t mat); /* 0..15 */
float nw_mat_restitution(uint32_t mat); /* 0..1 landing bounce coefficient */
void  nw_mat_color(uint32_t mat, float rgb[3]);
NwEntity *nw_entity_by_id(NexusWorld *w, uint32_t id);
int32_t  nw_entity_index_by_id(const NexusWorld *w, uint32_t id);
NwEntity *nw_spawn_entity(NexusWorld *w, uint32_t kind, uint32_t mat,
                          const float pos[3], const float half[3]);
void     nw_refresh_mass(NwEntity *e);
void     nw_remove_entity_at(NexusWorld *w, uint32_t idx);

/* --- xpbd_physics.c --- */
void nw_physics_tick(NexusWorld *w, const NexusAction *act, float dt);
void nw_exec_tool(NexusWorld *w, const NexusAction *act);
void nw_agent_forward(const NexusWorld *w, float fwd[3]);
float nw_kinetic_energy(const NexusWorld *w);

/* --- stress_shelter.c --- */
void  nw_update_stress(NexusWorld *w);
float nw_compute_enclosure(NexusWorld *w);
float nw_compute_min_com_margin(NexusWorld *w, const NwEntity *self, uint32_t *offender);
uint32_t nw_egress_reachable(const NexusWorld *w, int32_t *max_chebyshev);

/* --- goal_vm.c --- */
float nw_goal_evaluate(NexusWorld *w, int accumulate_reward);
void  nw_goal_reset_baseline(NexusWorld *w);

/* --- raycast_avx2.c --- */
int nw_raycast(NexusWorld *w, const float origin[3], const float dir[3],
               float max_dist, float *out_t, int32_t *out_mat,
               float out_normal[3], uint32_t *out_entity_id,
               int32_t *out_entity_index);
/* Two-level fan skipping (v3.3.1): build the superchunk table before a
 * ray fan (fill_raycast) and release it after. Single rays outside a
 * fan still get level-1 (empty-chunk) skipping. */
void nw_raycast_fan_begin(NexusWorld *w);
void nw_raycast_fan_end(NexusWorld *w);

/* --- local_occ.c --- */
void nw_fill_obs(NexusWorld *w, NexusObs *obs, uint32_t obs_flags,
                 float reward_accum, uint32_t done_reason);
void nw_build_occ(const NexusWorld *w, NexusObs *obs);

/* --- world.c --- */
int  nw_world_init_scene(NexusWorld *w, uint32_t seed);
void nw_posture_reset_telemetry(NexusWorld *w);
void *nw_scratch(NexusWorld *w, size_t bytes); /* grow-once reusable buffer */

/* --- determinism.c persistence helpers --- */
size_t nw_serialize_hot(const NexusWorld *w, void *dst, size_t cap);
NwStatus nw_deserialize_hot(NexusWorld *w, const void *src, size_t len);

#endif /* NW_INTERNAL_H */
