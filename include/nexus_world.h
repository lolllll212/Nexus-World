/*
 * nexus_world.h -- Nexus-World embodied research engine, flat C ABI v2.
 *
 * Single header, zero dependencies, C99 compatible.
 * All structs use fixed-width integers and natural alignment with no hidden
 * padding beyond the documented tail padding, so Python ctypes / NumPy
 * dtypes / Rust FFI map straight onto raw memory:
 *
 *   NexusObs        33560 bytes (fits one Zen 3+ L2 cache line set)
 *   NexusAction        52 bytes
 *   NexusGoalTerm      32 bytes
 *   NexusGoalDesc     520 bytes
 *   NexusWorldConfig   32 bytes
 *   NexusVerifyReport  32 bytes
 *
 * Determinism contract: compile WITHOUT fast-math
 *   MSVC:  /O2 /arch:AVX2 /fp:precise /W4 /openmp
 *   GCC:   -O3 -mavx2 -fno-fast-math -ffp-contract=off -Wall -Wextra -fopenmp
 * and identical (seed, goal, action stream) reproduces identical
 * nexus_world_state_hash() values on the same platform.
 */
#ifndef NEXUS_WORLD_H
#define NEXUS_WORLD_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(NW_API_EMPTY)
#  define NW_API
#elif defined(_WIN32) && defined(NEXUS_WORLD_BUILD_DLL)
#  define NW_API __declspec(dllexport)
#elif defined(_WIN32)
#  define NW_API __declspec(dllimport)
#else
#  define NW_API
#endif

#define NEXUS_WORLD_ABI_VERSION 2u

#define NW_OBS_W            64u
#define NW_OBS_H            64u
#define NW_OBS_PIXELS       (NW_OBS_W * NW_OBS_H)        /* 4096 */
#define NW_LOCAL_OCC_WORDS  64u                         /* 16^3 bits = 512 B */
#define NW_LOCAL_OCC_DIM    16u
#define NW_PROPRIO_DIM      48u
#define NW_TELEMETRY_DIM    16u
#define NW_MAX_GOAL_TERMS   16u
#define NW_CHUNK_DIM        16u
#define NW_CHUNK_VOXELS     (NW_CHUNK_DIM * NW_CHUNK_DIM * NW_CHUNK_DIM)
#define NW_TICK_DT          (1.0f / 60.0f)
#define NW_FAR_DEPTH        32.0f
#define NW_VERIFY_ENERGY_BUDGET 100.0f

/* ------------------------------------------------------------------ */
/* Return codes                                                        */
/* ------------------------------------------------------------------ */
typedef enum {
    NW_OK                    =  0,
    NW_ERR_INVALID_ARG       = -1,
    NW_ERR_OUT_OF_MEMORY     = -2,
    NW_ERR_VERSION_MISMATCH  = -3,
    NW_ERR_VERIFY_FAILED     = -4,
    NW_ERR_IO                = -5,
    NW_ERR_NAN_DETECTED      = -6
} NwStatus;

/* Observation flags: toggle the expensive part of perception per step. */
typedef enum {
    NW_OBS_FLAG_OCC_ONLY   = 1u << 0, /* Skip 64x64 raycast; 512 B cube + proprio */
    NW_OBS_FLAG_FULL_RAY   = 1u << 1, /* AVX2-packet DDA depth + normals + semantic + stress */
    NW_OBS_FLAG_RECORD     = 1u << 2  /* Append action(s) to the deterministic replay ring */
} NwObsFlags;

/* Tool operations carried by NexusAction.tool_op. */
typedef enum {
    NW_TOOL_NONE        = 0,
    NW_TOOL_GRAB_DROP   = 1, /* Toggle grab/release of nearest block */
    NW_TOOL_SPAWN_BLOCK = 2, /* Spawn material block near the agent */
    NW_TOOL_SCULPT_VOXEL= 3, /* Place/remove one voxel (material 0 removes) */
    NW_TOOL_WELD_MERGE  = 4, /* Fuse two blocks into one compound rigid body */
    NW_TOOL_WIRE_SIGNAL = 5, /* Inject signal into this chunk's wire network */
    NW_TOOL_REPAIR_STRESS = 6, /* Zero nearby stress timers, temporary yield boost */
    NW_TOOL_ROTATE        = 7, /* Rotate held (else nearest) block 90° about Y */
    NW_TOOL_BLAST         = 8, /* Carve a sphere of voxels + impulse nearby bodies.
                                  tool_param[3] = radius in metres (default 2) */
    NW_TOOL_ROPE          = 9, /* Toggle an XPBD rope: nearest block to the agent
                                  (tool_param[0] > 0.5: to its nearest neighbour
                                  block instead of to the agent) (v2.3) */
    NW_TOOL_COLLECT       = 10, /* Harvest the target voxel (sculpt offsets)
                                  into the agent inventory (v3.0) */
    NW_TOOL_PLACE_INVENTORY = 11, /* Place an inventoried material
                                  (tool_param[3]=material) at the target cell */
    NW_TOOL_SPAWN_CREATURE = 12, /* Spawn a wandering creature body near the
                                  agent (tool_param = spawn offsets) */
    NW_TOOL_IGNITE        = 13  /* Ignite a flammable target voxel (wood/leaf) */
} NwToolOp;

/* Voxel / block materials. Also used as per-pixel semantic IDs.
 * Yields (kg-force supported per m^2 before damage) are internal game-scale
 * constants calibrated so a ~11-high wooden tower begins to crush its base. */
typedef enum {
    NW_MAT_EMPTY   = 0,
    NW_MAT_STONE   = 1,
    NW_MAT_WOOD    = 2,
    NW_MAT_METAL   = 3,
    NW_MAT_WIRE    = 4,
    NW_MAT_SENSOR  = 5,
    NW_MAT_ACTUATOR= 6,
    NW_MAT_DOOR    = 7,  /* solid unless a neighbouring conductor is powered */
    NW_MAT_HAZARD  = 8,  /* solid; damages the agent while adjacent (v2.2) */
    NW_MAT_WATER   = 9,  /* flowing fluid: not solid, buoyancy (v2.3) */
    NW_MAT_FIRE    = 10, /* burning cell: not solid, spreads to wood/leaf,
                            extinguished by water, burns the agent (v3.0) */
    NW_MAT_LEAF    = 11, /* solid foliage: highly flammable (v3.0) */
    NW_MAT_SNOW    = 12  /* granular solid: falls and piles up (v3.0) */
} NwMaterial;

/* Weather systems (v3.0). Intensity is clamped to [0,1]. */
typedef enum {
    NW_WEATHER_CLEAR    = 0,
    NW_WEATHER_RAIN     = 1, /* water precipitation + gusts, dims the sun */
    NW_WEATHER_STORM    = 2, /* heavy rain, strong gusts, lightning flashes */
    NW_WEATHER_SNOW     = 3  /* falling snow that piles up, mild gusts */
} NwWeather;

/* GoalVM primitives (zero-recompile composable rewards). */
typedef enum {
    NW_GOAL_REACH_POS        = 1, /* dist(agent|target_entity, target_xyz) <= threshold */
    NW_GOAL_STACK_HEIGHT     = 2, /* top Y of target (or tallest block) >= threshold */
    NW_GOAL_BUILD_ENCLOSURE  = 3, /* ray-escape shelter score >= threshold (default .8) */
    NW_GOAL_SPAN_GAP         = 4, /* widest welded compound >= threshold */
    NW_GOAL_CARRY_TO_ZONE    = 5, /* dist(held|target_entity, target_xyz) <= threshold */
    NW_GOAL_KEEP_STRESS_BELOW= 6, /* peak_stress_ratio <= threshold (default 1) */
    NW_GOAL_ACTIVATE_SIGNAL  = 7, /* current signal level > 0 */
    NW_GOAL_SURVIVE_TICKS    = 8,  /* tick >= threshold */
    NW_GOAL_INVENTORY_COUNT  = 9,  /* total collected voxels >= threshold (v3.0) */
    NW_GOAL_CREATURE_NEAR    = 10  /* nearest creature within threshold m (v3.0) */
} NwGoalOp;

/* Blueprint-gate violation bitmask. */
typedef enum {
    NW_VIOL_COM_UNSTABLE   = 1u << 0, /* center of mass outside its support footprint */
    NW_VIOL_OVER_STRESS    = 1u << 1, /* peak stress ratio > 1 (or a fracture occurred) */
    NW_VIOL_EGRESS_BLOCKED = 1u << 2, /* agent is sealed in with no escape volume */
    NW_VIOL_ENERGY_OVER    = 1u << 3  /* plan tool energy > NW_VERIFY_ENERGY_BUDGET */
} NwViolation;

/* Opaque world handle. Internals are pointer-free arenas + refcounted
 * voxel chunks, so forked worlds safely share immutable chunk pages. */
typedef struct NexusWorld NexusWorld;

/*
 * 33,560-byte observation.
 *   depth[]         egocentric metric depth in metres (NW_FAR_DEPTH = miss)
 *   normal_oct[]    packed octahedral normal: lo byte u, hi byte v (0..255)
 *   semantic[]      NwMaterial of the hit surface (0 = miss)
 *   stress_afford[] hi nibble: quantised stress ratio 0..15
 *                   lo nibble: affordance class of the material 0..15
 *   occ_16x16x16    1 bit per cell of the 16^3 cube centred on the agent;
 *                   bit index = lx + 16*ly + 256*lz (local coords 0..15)
 *   proprio[48]     [0..1] yaw,pitch  [2..4] pos  [5..7] vel
 *                   [8] grounded  [9] yaw-rate placeholder 0
 *                   [10] held entity id (f32, -1 = none)  [11] held mass
 *                   [12] energy remaining  [13] agent support (CoM) margin
 *                   [14] signal level  [15] tick/3600  [16..17] fwd x,z
 *                   [18] pitch sin  [19] speed  [20..22] last move input
 *                   [23] accumulated hazard damage (25 = fatal; fire counts)
 *                   [24] sun elevation sin(2pi*day_frac), weather-dimmed (v2.4)
 *                   [25..36] inventory counts per material 1..12 (v3.0)
 *                   [37] weather enum  [38] weather intensity
 *                   [39] creature count  [40] burning voxel count
 *                   [41..47] reserved 0
 *   telemetry[16]   [0] slip impulse  [1] peak stress ratio  [2] enclosure
 *                   [3] hazard (max(1-enclosure, hazard-adjacency))  [4] delta kinetic energy
 *                   [5] min CoM margin (world)  [6] fracture count
 *                   [7] signal level  [8] nearest over-stressed entity dist
 *                   (999 if none)  [9] energy used  [10] sleeping entities
 *                   [11] held entity id  [12] goal progress of term 0
 *                   [13] entities above agent  [14] peak during this tick
 *                   [15] lightning flash brightness 0..1 (v3.0)
 */
typedef struct {
    float    depth[NW_OBS_PIXELS];              /* 16384 B */
    uint16_t normal_oct[NW_OBS_PIXELS];         /*  8192 B */
    uint8_t  semantic[NW_OBS_PIXELS];           /*  4096 B */
    uint8_t  stress_afford[NW_OBS_PIXELS];      /*  4096 B */
    uint64_t occ_16x16x16[NW_LOCAL_OCC_WORDS];  /*   512 B */
    float    proprio[NW_PROPRIO_DIM];           /*   192 B */
    float    telemetry[NW_TELEMETRY_DIM];       /*    64 B */
    float    reward;                            /*     4 B */
    uint32_t done_reason;                       /* 0 run, 1 goal, 2 catastrophic, 3 timeout, 4 NaN */
    uint64_t tick;                              /*     8 B */
    uint64_t state_hash;                        /*     8 B deterministic hash */
} NexusObs;                                     /* 33560 B */

/* 52-byte action. move/look are per-tick controls (not scaled by dt in C;
 * the Python wrapper documents the game-scale multipliers). */
typedef struct {
    float    move[3];        /* forward, strafe, jump (>0.5 while grounded) */
    float    look[2];        /* yaw, pitch delta in radians this tick */
    float    tool_param[4];  /* target offset xyz; [3] = material packed as float */
    int32_t  tool_op;        /* NwToolOp */
    uint32_t agent_id;       /* deterministic multi-agent sort key (reserved) */
    uint32_t flags;          /* reserved */
    uint16_t signal_out;     /* signal level emitted this tick (0 = none) */
    uint16_t reserved;
} NexusAction;               /* 52 B */

/* One composable GoalVM term. */
typedef struct {
    uint32_t op;             /* NwGoalOp */
    uint32_t target_entity;  /* entity id, 0 = agent / "any" per op */
    float    weight;         /* reward weight for progress delta + completion */
    float    threshold;      /* per-op satisfied threshold (radius for REACH) */
    float    target_xyz[3];
    float    reserved;
} NexusGoalTerm;             /* 32 B */

typedef struct {
    uint32_t      term_count;                 /* <= NW_MAX_GOAL_TERMS */
    uint32_t      max_ticks;                  /* 0 = no timeout */
    NexusGoalTerm terms[NW_MAX_GOAL_TERMS];
} NexusGoalDesc;                              /* 520 B */

/*
 * Config. Zero fields take defaults (max_entities 256, max_chunks 512,
 * substeps 4 -> 1/240 s XPBD, obs 64x64). abi_version must be 2, or 0 to
 * request defaults. obs_width/height other than 64 are rejected rather
 * than silently ignored.
 */
typedef struct {
    uint32_t abi_version;
    uint32_t seed;
    uint32_t max_entities;
    uint32_t max_chunks;
    uint32_t substeps;
    uint32_t obs_width;
    uint32_t obs_height;
    uint32_t enable_wal;     /* 1 = auto-record replay ring (Trunk mode) */
} NexusWorldConfig;          /* 32 B */

/* Netron-AGI / CEGIS blueprint pre-commit report. Returned in *out_report
 * with NW_OK when the check ran; `passed == 0` carries a deterministic
 * counterexample (witness hash + offending entity + violation bitmask). */
typedef struct {
    uint32_t passed;
    uint32_t violation_code;     /* NwViolation bitmask */
    uint32_t offending_entity_id;
    uint32_t reserved;
    float    peak_stress_ratio;
    float    min_com_margin;
    uint64_t witness_state_hash;
} NexusVerifyReport;             /* 32 B */

/* ABI / lifecycle */
NW_API uint32_t    nexus_world_abi_version(void);
NW_API const char* nexus_world_last_error(const NexusWorld *w);
NW_API NwStatus    nexus_world_create(const NexusWorldConfig *cfg, NexusWorld **out_world);
NW_API void        nexus_world_destroy(NexusWorld *w);
NW_API NwStatus    nexus_world_set_goal(NexusWorld *w, const NexusGoalDesc *goal);
NW_API NwStatus    nexus_world_reset(NexusWorld *w, uint32_t seed, uint32_t obs_flags, NexusObs *out_obs);

/* Stepping. obs_flags == 0 defaults to NW_OBS_FLAG_FULL_RAY.
 * frame_skip repeats the physics tick that many times (clamped 1..8)
 * and accumulates reward. action may be NULL (= idle). */
NW_API NwStatus    nexus_world_step(NexusWorld *w, const NexusAction *act,
                                    uint32_t frame_skip, uint32_t obs_flags,
                                    NexusObs *out_obs);
NW_API NwStatus    nexus_world_step_batch(NexusWorld * const *worlds, uint32_t count,
                                          const NexusAction *actions, uint32_t frame_skip,
                                          uint32_t obs_flags, NexusObs *out_obs_array);

/* Live Trunk <-> copy-on-write Dreaming Forks & fast snapshots */
NW_API NwStatus    nexus_world_fork(const NexusWorld *trunk, NexusWorld **out_fork);
/* Merge src's dirty voxel pages into dst (fork-commit). Also adopts src's
 * cumulative energy/signal accounting. Entity state is NOT merged -- use
 * hot-state save/load when you need a full-state transfer. */
NW_API NwStatus    nexus_world_sync_dirty_chunks(NexusWorld *dst, const NexusWorld *src);
/* Hot-state size, 64-byte aligned (v3.3.1): save zeroes the padding
 * tail; load also accepts legacy unpadded blobs. */
NW_API size_t      nexus_world_hot_state_size(const NexusWorld *w);
NW_API NwStatus    nexus_world_save_hot_state(const NexusWorld *w, void *dst, size_t dst_bytes);
NW_API NwStatus    nexus_world_load_hot_state(NexusWorld *w, const void *src, size_t src_bytes);
NW_API uint64_t    nexus_world_state_hash(const NexusWorld *w);
NW_API int32_t     nexus_world_voxel_get(const NexusWorld *w, int32_t x, int32_t y, int32_t z);
                   /* material id at a voxel (0 = empty/absent). Public
                    * read accessor (v3.3.1): the Python bridge binds this
                    * -- the internal nw_voxel_get is NOT exported from
                    * the Windows DLL, which broke save_prototype there. */

/* Netron-AGI physics shield: runs `plan` on a private fork, never mutates *w. */
NW_API NwStatus    nexus_world_verify_blueprint(const NexusWorld *w, const NexusAction *plan,
                                                uint32_t plan_len, NexusVerifyReport *out_report);

/* Environment systems (v2.4): wind acceleration vector (m/s^2, applied
 * mass-scaled to loose blocks; strong wind wakes sleepers) and the
 * day/night clock (frac 0=sunrise .25=noon .5=sunset .75=midnight;
 * unsheltered nights drain hazard damage). */
NW_API NwStatus    nexus_world_set_wind(NexusWorld *w, float x, float y, float z);
NW_API NwStatus    nexus_world_set_time(NexusWorld *w, float day_frac);
/* Procedural heightmap terrain over the starter platform region
 * ([-16,16)^2, flattened near spawn). Deterministic in (seed,max_height). */
NW_API NwStatus    nexus_world_gen_terrain(NexusWorld *w, uint32_t seed, uint32_t max_height);
/* Weather (v3.0): precipitation, gusts, lightning; hashed/serialised. */
NW_API NwStatus    nexus_world_set_weather(NexusWorld *w, uint32_t weather, float intensity);
/* Procedural structures (v3.0): trees, boulders and ruins scattered over
 * the current voxel surface (call after gen_terrain for best results).
 * Deterministic in seed; never overwrites existing voxels or spawn area. */
NW_API NwStatus    nexus_world_gen_structures(NexusWorld *w, uint32_t seed);

/* Simulation tuning (v3.1). Gravity is hashed/serialised/fork-copied
 * like wind/time; substeps is part of the config (hot-state stored). */
NW_API NwStatus    nexus_world_set_gravity(NexusWorld *w, float gravity);
NW_API NwStatus    nexus_world_set_substeps(NexusWorld *w, uint32_t substeps);

/* Diagnostics (v3.1): per-handle cumulative counters, never hashed. */
typedef struct NexusPerfStats {
    uint64_t ticks;
    uint64_t substeps;
    uint64_t chunk_lookups;
    uint64_t chunk_cache_hits;
    uint64_t raycasts;
    uint64_t signal_cells;
    uint64_t stress_supports;
    /* Raycast phase timing (v3.3.1), sampled 1/64 rays, in TSC cycles
     * on x86_64 (ns elsewhere): voxel DDA total, of which chunk-hash
     * lookup, entity sweep, and obs packing. Totals are ~1/64 of true
     * cycle counts; phase shares are unbiased. */
    uint64_t ray_vox_cycles;
    uint64_t ray_lookup_cycles;
    uint64_t ray_ent_cycles;
    uint64_t ray_pack_cycles;
} NexusPerfStats; /* 88 B */

NW_API NwStatus    nexus_world_perf_stats(const NexusWorld *w, NexusPerfStats *out);

/* Persistence, flight-recorder replay & glTF export */
NW_API NwStatus    nexus_world_save_wal(const NexusWorld *w, const char *path);
NW_API NwStatus    nexus_world_load_wal(NexusWorld *w, const char *path);
NW_API NwStatus    nexus_world_export_replay(const NexusWorld *w, const char *path);
/* Re-simulate a replay file from its seed and report the resulting hash
 * (*out_actual) vs the hash recorded at export (*out_expected). NW_OK means
 * the file parsed and replayed; equality of the two hashes is the audit.
 * v2 headers (magic 'NRP4') also carry the exporter's init_hash: if the
 * reconstructed post-reset world does not match it, NW_ERR_VERIFY_FAILED
 * is returned without stepping (seed/config drift is an integrity
 * failure, distinct from a mid-replay divergence). A hash mismatch after
 * stepping is a determinism bug -- treat it as such, never as data. */
NW_API NwStatus    nexus_world_replay_verify(const char *path,
                                             uint64_t *out_actual_hash,
                                             uint64_t *out_expected_hash);
NW_API NwStatus    nexus_world_export_glb(const NexusWorld *w, const char *path);

#ifdef __cplusplus
}
#endif
#endif /* NEXUS_WORLD_H */
