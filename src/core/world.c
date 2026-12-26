/*
 * world.c -- lifecycle, starter scene, reset/step/batch orchestration,
 * CoW dreaming forks and hot-state snapshot entry points.
 */
#include "../internal.h"
#include <stdio.h>

#ifdef _OPENMP
#include <omp.h>
#endif

#define NW_MIN_ENTITIES 16u
#define NW_MAX_ENTITIES_CAP 100000u
#define NW_MAX_CHUNKS_CAP 100000u

static uint32_t clamp_cfg_rt(uint32_t v, uint32_t lo, uint32_t hi, uint32_t dflt)
{
    if (v == 0) return dflt;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static NexusWorld *world_alloc(const NexusWorldConfig *cfg)
{
    NexusWorld *w = (NexusWorld *)calloc(1, sizeof(NexusWorld));
    uint32_t slot_cap = 1024;
    if (!w) return NULL;
    if (cfg) w->cfg = *cfg;
    w->cfg.abi_version = NEXUS_WORLD_ABI_VERSION;
    w->cfg.max_entities = clamp_cfg_rt(w->cfg.max_entities, NW_MIN_ENTITIES, NW_MAX_ENTITIES_CAP, 256);
    w->cfg.max_chunks   = clamp_cfg_rt(w->cfg.max_chunks, 16, NW_MAX_CHUNKS_CAP, 512);
    w->cfg.substeps     = clamp_cfg_rt(w->cfg.substeps, 1, 16, 4);
    while (slot_cap < w->cfg.max_chunks * 2u) slot_cap <<= 1;
    w->slot_cap = slot_cap;
    w->entities = (NwEntity *)calloc(w->cfg.max_entities, sizeof(NwEntity));
    w->chunks   = (NwChunk **)calloc(w->cfg.max_chunks, sizeof(NwChunk *));
    w->slots    = (NwChunk **)calloc(slot_cap, sizeof(NwChunk *));
    w->joint_cap = 64;
    w->joints    = (NwJoint *)calloc(w->joint_cap, sizeof(NwJoint));
    if (!w->entities || !w->chunks || !w->slots || !w->joints) {
        free(w->entities); free(w->chunks); free(w->slots); free(w->joints); free(w);
        return NULL;
    }
    nw_rng_seed(w, w->cfg.seed ? w->cfg.seed : 1u);
    return w;
}

void *nw_scratch(NexusWorld *w, size_t bytes)
{
    size_t cap;
    uint8_t *np;
    if (!w) return NULL;
    if (bytes <= w->scratch_cap) return w->scratch;
    cap = w->scratch_cap ? w->scratch_cap : 8192;
    while (cap < bytes) cap *= 2;
    np = (uint8_t *)realloc(w->scratch, cap);
    if (!np) return (bytes <= w->scratch_cap) ? w->scratch : NULL;
    w->scratch = np;
    w->scratch_cap = cap;
    return np;
}

void nexus_world_destroy(NexusWorld *w)
{
    if (!w) return;
    nw_world_clear_chunks(w);
    free(w->entities);
    free(w->chunks);
    free(w->slots);
    free(w->joints);
    free(w->replay);
    free(w->scratch);
    free(w->sc_tab);
    free(w);
}

uint32_t nexus_world_abi_version(void) { return NEXUS_WORLD_ABI_VERSION; }

const char *nexus_world_last_error(const NexusWorld *w)
{
    if (!w) return "null world";
    return ((const NexusWorld *)w)->last_error;
}

void nw_posture_reset_telemetry(NexusWorld *w)
{
    w->tick = 0;
    w->peak_stress_ratio = 0;
    w->peak_stress_tick = 0;
    w->enclosure_score = 0;
    w->min_com_margin = 0;
    w->agent_com_margin = 0;
    w->slip_impulse = 0;
    w->delta_energy = 0;
    w->signal_current = 0;
    w->signal_sticky = 0;
    w->energy_used = 0;
    w->hazard_damage = 0;
    w->hazard_proximity = 0;
    w->wind[0] = w->wind[1] = w->wind[2] = 0.0f;
    w->time_frac = 0.3f; /* morning */
    w->gravity = NW_GRAVITY;
    w->weather = NW_WEATHER_CLEAR;
    w->weather_intensity = 0.0f;
    w->lightning = 0;
    memset(w->inventory, 0, sizeof(w->inventory));
    w->fractured_count = 0;
    w->last_fracture_id = 0;
    w->fractures_this_tick = 0;
    w->held_id = 0; w->has_held = 0;
    w->joint_count = 0;
    w->nearest_defect_entity = -1;
    w->nearest_defect_dist = 999.0f;
    w->replay_len = 0;
    memset(&w->goal, 0, sizeof(w->goal));
    memset(w->goal_progress, 0, sizeof(w->goal_progress));
    memset(w->goal_prev, 0, sizeof(w->goal_prev));
    memset(w->goal_satisfied, 0, sizeof(w->goal_satisfied));
    w->goal_done = 0;
}

static void place_block(NexusWorld *w, uint32_t mat, float x, float y, float z)
{
    float p[3] = {x, y, z}, h[3] = {0.5f, 0.5f, 0.5f};
    (void)nw_spawn_entity(w, NW_ENTITY_BLOCK, mat, p, h);
}

/* Deterministic starter scene: stone platform at y<0, a wood cluster in
 * front of the spawn (+Z), a stone marker tower to the left, and a wired
 * door demo to the right. Layout jitter comes only from the seeded RNG. */
int nw_world_init_scene(NexusWorld *w, uint32_t seed)
{
    float ap[3] = {0.0f, NW_AGENT_HALF_Y, 0.0f};
    float ah[3] = {0.3f, NW_AGENT_HALF_Y, 0.3f};
    int32_t x, z;
    /* clear previous contents */
    w->entity_count = 0;
    w->next_entity_id = 1;
    nw_world_clear_chunks(w);
    nw_posture_reset_telemetry(w);
    w->seed = seed;
    nw_rng_seed(w, seed ? seed : 1u);
    w->yaw = 0.0f; w->pitch = 0.0f;
    /* ground platform: chunks (-1..0, -1, -1..0), top voxel layer y=-1 */
    for (z = -16; z < 16; z++)
        for (x = -16; x < 16; x++)
            (void)nw_voxel_set(w, x, -1, z, NW_MAT_STONE);
    (void)nw_spawn_entity(w, NW_ENTITY_AGENT, NW_MAT_STONE, ap, ah);
    w->entities[0].yaw = 0.0f;
    /* wood cluster straight ahead */
    place_block(w, NW_MAT_WOOD, 0.5f, 0.5f, 2.5f);
    place_block(w, NW_MAT_WOOD, 1.5f, 0.5f, 2.5f);
    place_block(w, NW_MAT_WOOD, 0.5f, 0.5f, 3.5f);
    place_block(w, NW_MAT_WOOD, 0.5f, 1.5f, 2.5f); /* one stacked */
    /* stone marker tower, left */
    place_block(w, NW_MAT_STONE, -2.5f, 0.5f, 3.5f);
    place_block(w, NW_MAT_STONE, -2.5f, 1.5f, 3.5f);
    /* wired-door demo, right: wire at (4,0,2), door above it */
    (void)nw_voxel_set(w, 4, 0, 2, NW_MAT_WIRE);
    (void)nw_voxel_set(w, 4, 0, 3, NW_MAT_DOOR);
    /* seeded jitter: one spare metal block somewhere on the platform */
    {
        float jx = -6.0f + nw_rng_float(w) * 4.0f;
        float jz = -4.0f + nw_rng_float(w) * 3.0f;
        place_block(w, NW_MAT_METAL, jx, 0.5f, jz);
    }
    nw_update_signals(w);
    nw_update_stress(w);
    (void)nw_compute_enclosure(w);
    return 0;
}

NwStatus nexus_world_create(const NexusWorldConfig *cfg, NexusWorld **out_world)
{
    NexusWorld *w;
    NexusWorldConfig local;
    if (!out_world) return NW_ERR_INVALID_ARG;
    *out_world = NULL;
    if (cfg) {
        if (cfg->abi_version != 0 && cfg->abi_version != NEXUS_WORLD_ABI_VERSION)
            return NW_ERR_VERSION_MISMATCH;
        if ((cfg->obs_width != 0 && cfg->obs_width != NW_OBS_W) ||
            (cfg->obs_height != 0 && cfg->obs_height != NW_OBS_H))
            return NW_ERR_INVALID_ARG;
        local = *cfg;
    } else {
        memset(&local, 0, sizeof(local));
    }
    w = world_alloc(&local);
    if (!w) return NW_ERR_OUT_OF_MEMORY;
    nw_set_error(w, "");
    if (nw_world_init_scene(w, local.seed ? local.seed : 1u) != 0) {
        nexus_world_destroy(w);
        return NW_ERR_OUT_OF_MEMORY;
    }
    w->replay_init_hash = nw_hash_world(w); /* replay v2 origin (v3.3.1) */
    *out_world = w;
    return NW_OK;
}

NwStatus nexus_world_set_goal(NexusWorld *w, const NexusGoalDesc *goal)
{
    if (!w || !goal) return NW_ERR_INVALID_ARG;
    if (goal->term_count > NW_MAX_GOAL_TERMS) {
        nw_set_error(w, "goal term_count exceeds NW_MAX_GOAL_TERMS");
        return NW_ERR_INVALID_ARG;
    }
    w->goal = *goal;
    for (uint32_t i = 0; i < goal->term_count; i++) {
        if (!nw_finite_f(goal->terms[i].weight) || !nw_finite_f(goal->terms[i].threshold)) {
            nw_set_error(w, "goal term is not finite");
            return NW_ERR_INVALID_ARG;
        }
    }
    nw_goal_reset_baseline(w);
    return NW_OK;
}

NwStatus nexus_world_set_wind(NexusWorld *w, float x, float y, float z)
{
    if (!w) return NW_ERR_INVALID_ARG;
    if (!nw_finite_f(x) || !nw_finite_f(y) || !nw_finite_f(z)) {
        nw_set_error(w, "wind vector is not finite");
        return NW_ERR_NAN_DETECTED;
    }
    w->wind[0] = x; w->wind[1] = y; w->wind[2] = z;
    return NW_OK;
}

NwStatus nexus_world_set_time(NexusWorld *w, float day_frac)
{
    if (!w) return NW_ERR_INVALID_ARG;
    if (!nw_finite_f(day_frac)) {
        nw_set_error(w, "day_frac is not finite");
        return NW_ERR_NAN_DETECTED;
    }
    day_frac -= floorf(day_frac);
    if (day_frac < 0.0f) day_frac = 0.0f;
    w->time_frac = day_frac;
    return NW_OK;
}

NwStatus nexus_world_set_weather(NexusWorld *w, uint32_t weather, float intensity)
{
    if (!w) return NW_ERR_INVALID_ARG;
    if (weather > NW_WEATHER_SNOW) {
        nw_set_error(w, "unknown weather system");
        return NW_ERR_INVALID_ARG;
    }
    if (!nw_finite_f(intensity)) {
        nw_set_error(w, "weather intensity is not finite");
        return NW_ERR_NAN_DETECTED;
    }
    if (intensity < 0.0f) intensity = 0.0f;
    if (intensity > 1.0f) intensity = 1.0f;
    w->weather = weather;
    w->weather_intensity = intensity;
    return NW_OK;
}

NwStatus nexus_world_set_gravity(NexusWorld *w, float gravity)
{
    if (!w) return NW_ERR_INVALID_ARG;
    if (!nw_finite_f(gravity)) {
        nw_set_error(w, "gravity is not finite");
        return NW_ERR_NAN_DETECTED;
    }
    if (gravity < 0.0f) gravity = 0.0f;
    if (gravity > 100.0f) gravity = 100.0f;
    w->gravity = gravity;
    return NW_OK;
}

NwStatus nexus_world_set_substeps(NexusWorld *w, uint32_t substeps)
{
    if (!w) return NW_ERR_INVALID_ARG;
    if (substeps < 1u || substeps > 16u) {
        nw_set_error(w, "substeps must be in [1,16]");
        return NW_ERR_INVALID_ARG;
    }
    w->cfg.substeps = substeps;
    return NW_OK;
}

NwStatus nexus_world_perf_stats(const NexusWorld *w, NexusPerfStats *out)
{
    if (!w || !out) return NW_ERR_INVALID_ARG;
    out->ticks = w->tick;
    out->substeps = w->perf_substeps;
    out->chunk_lookups = w->perf_chunk_lookups;
    out->chunk_cache_hits = w->perf_chunk_hits;
    out->raycasts = w->perf_raycasts;
    out->signal_cells = w->perf_signal_cells;
    out->stress_supports = w->perf_stress_supports;
    out->ray_vox_cycles = w->perf_rc_vox_cycles;
    out->ray_lookup_cycles = w->perf_rc_lookup_cycles;
    out->ray_ent_cycles = w->perf_rc_ent_cycles;
    out->ray_pack_cycles = w->perf_rc_pack_cycles;
    return NW_OK;
}

static uint32_t effective_flags(uint32_t flags)
{
    if ((flags & (NW_OBS_FLAG_OCC_ONLY | NW_OBS_FLAG_FULL_RAY)) == 0)
        return flags | NW_OBS_FLAG_FULL_RAY;
    return flags;
}

static int record_action(NexusWorld *w, const NexusAction *act)
{
    if (w->replay_len >= w->replay_cap) {
        size_t nc = w->replay_cap ? w->replay_cap * 2 : 1024;
        NexusAction *rp = (NexusAction *)realloc(w->replay, nc * sizeof(NexusAction));
        if (!rp) return 0;
        w->replay = rp; w->replay_cap = nc;
    }
    w->replay[w->replay_len++] = *act;
    return 1;
}

static int world_state_finite(const NexusWorld *w)
{
    uint32_t i;
    int k;
    for (i = 0; i < w->entity_count; i++) {
        for (k = 0; k < 3; k++) {
            if (!nw_finite_f(w->entities[i].pos[k])) return 0;
            if (!nw_finite_f(w->entities[i].vel[k])) return 0;
        }
    }
    return 1;
}

NwStatus nexus_world_reset(NexusWorld *w, uint32_t seed, uint32_t obs_flags, NexusObs *out_obs)
{
    if (!w) return NW_ERR_INVALID_ARG;
    nw_world_init_scene(w, seed ? seed : 1u);
    w->replay_init_hash = nw_hash_world(w); /* replay v2 origin (v3.3.1) */
    if (out_obs) {
        uint32_t f = effective_flags(obs_flags);
        nw_fill_obs(w, out_obs, f, 0.0f, 0);
    }
    return NW_OK;
}

NwStatus nexus_world_step(NexusWorld *w, const NexusAction *act, uint32_t frame_skip,
                          uint32_t obs_flags, NexusObs *out_obs)
{
    static const NexusAction kIdle;
    float reward_accum = 0.0f;
    uint32_t fs = frame_skip ? frame_skip : 1;
    uint32_t s;
    uint32_t done = 0;
    if (!w || !w->entities) return NW_ERR_INVALID_ARG;
    if (fs > 8) fs = 8;
    if (!act) act = &kIdle;
    if (!nw_action_finite(act)) {
        nw_set_error(w, "action contains NaN/Inf");
        if (out_obs) nw_fill_obs(w, out_obs, effective_flags(obs_flags), 0.0f, 4);
        return NW_ERR_NAN_DETECTED;
    }
    /* look deltas apply once per call, before physics */
    w->yaw += act->look[0];
    w->pitch += act->look[1];
    if (w->pitch > 1.45f) w->pitch = 1.45f;
    if (w->pitch < -1.45f) w->pitch = -1.45f;
    /* wrap yaw to [-pi, pi] deterministically */
    while (w->yaw > 3.14159265f) w->yaw -= 6.2831853f;
    while (w->yaw < -3.14159265f) w->yaw += 6.2831853f;
    if (w->entity_count) {
        w->entities[0].yaw = w->yaw;
        w->entities[0].pitch = w->pitch;
    }
    nw_exec_tool(w, act);
    for (s = 0; s < fs; s++) {
        if ((obs_flags & NW_OBS_FLAG_RECORD) || w->cfg.enable_wal)
            (void)record_action(w, act);
        nw_physics_tick(w, act, NW_TICK_DT);
        w->tick++;
        reward_accum += nw_goal_evaluate(w, 1);
        if (w->fractures_this_tick && w->goal.term_count &&
            w->goal.terms[0].op == NW_GOAL_KEEP_STRESS_BELOW) {
            /* fracture under a stress-managed goal is a failure signal,
             * but not terminal: done_reason stays 0 unless goal/timeout */
        }
    }
    if (!world_state_finite(w)) {
        done = 4;
        if (out_obs) nw_fill_obs(w, out_obs, effective_flags(obs_flags), reward_accum, done);
        nw_set_error(w, "non-finite entity state detected");
        return NW_ERR_NAN_DETECTED;
    }
    if (w->goal_done) done = 1;
    else if (w->goal.max_ticks && w->tick >= w->goal.max_ticks) done = 3;
    else if (w->entity_count && w->entities[0].pos[1] < -10.0f) done = 2;
    else if (w->hazard_damage >= 25.0f) done = 2; /* sustained hazard contact */
    if (out_obs) nw_fill_obs(w, out_obs, effective_flags(obs_flags), reward_accum, done);
    return NW_OK;
}

NwStatus nexus_world_step_batch(NexusWorld * const *worlds, uint32_t count,
                                const NexusAction *actions, uint32_t frame_skip,
                                uint32_t obs_flags, NexusObs *out_obs_array)
{
    int32_t i; /* signed: MSVC /openmp implements OpenMP 2.0, which
                * requires a signed integer iteration variable */
    if (!worlds || count == 0) return NW_ERR_INVALID_ARG;
    /* actions may be NULL (= all idle) and out_obs_array may be NULL.
     * Per-world failures are reported via nexus_world_last_error() on the
     * offending world; deliberately no shared error accumulator here --
     * writing one from parallel iterations would be a data race. */
#ifdef _OPENMP
    #pragma omp parallel for schedule(dynamic, 1)
#endif
    for (i = 0; i < (int32_t)count; i++) {
        NexusWorld *w = worlds[i];
        const NexusAction *a = actions ? &actions[i] : NULL;
        NexusObs *o = out_obs_array ? &out_obs_array[i] : NULL;
        (void)nexus_world_step(w, a, frame_skip, obs_flags, o);
    }
    return NW_OK;
}

/* ---------------------------------------------------------------- fork */
NwStatus nexus_world_fork(const NexusWorld *trunk, NexusWorld **out_fork)
{
    NexusWorld *src = (NexusWorld *)trunk;
    NexusWorld *f;
    uint32_t i;
    if (!trunk || !out_fork) return NW_ERR_INVALID_ARG;
    *out_fork = NULL;
    f = world_alloc(&src->cfg);
    if (!f) return NW_ERR_OUT_OF_MEMORY;
    /* do not run the starter scene: overwrite with trunk state */
    nw_posture_reset_telemetry(f);
    f->cfg = src->cfg;
    f->tick = src->tick;
    f->seed = src->seed;
    f->replay_init_hash = src->replay_init_hash;
    f->rng_state = src->rng_state;
    f->rng_inc = src->rng_inc;
    f->yaw = src->yaw; f->pitch = src->pitch;
    f->next_entity_id = src->next_entity_id;
    f->entity_count = src->entity_count;
    if (src->entity_count)
        memcpy(f->entities, src->entities, src->entity_count * sizeof(NwEntity));
    f->goal = src->goal;
    memcpy(f->goal_progress, src->goal_progress, sizeof(f->goal_progress));
    memcpy(f->goal_prev, src->goal_prev, sizeof(f->goal_prev));
    memcpy(f->goal_satisfied, src->goal_satisfied, sizeof(f->goal_satisfied));
    f->goal_done = src->goal_done;
    f->peak_stress_ratio = src->peak_stress_ratio;
    f->peak_stress_tick = src->peak_stress_tick;
    f->enclosure_score = src->enclosure_score;
    f->min_com_margin = src->min_com_margin;
    f->agent_com_margin = src->agent_com_margin;
    f->signal_current = src->signal_current;
    f->signal_sticky = src->signal_sticky;
    f->energy_used = src->energy_used;
    f->hazard_damage = src->hazard_damage;
    f->hazard_proximity = src->hazard_proximity;
    memcpy(f->wind, src->wind, sizeof(f->wind));
    f->time_frac = src->time_frac;
    f->gravity = src->gravity;
    f->perf_substeps = src->perf_substeps;
    f->perf_chunk_lookups = src->perf_chunk_lookups;
    f->perf_chunk_hits = src->perf_chunk_hits;
    f->perf_raycasts = src->perf_raycasts;
    f->perf_signal_cells = src->perf_signal_cells;
    f->perf_stress_supports = src->perf_stress_supports;
    f->perf_rc_vox_cycles = src->perf_rc_vox_cycles;
    f->perf_rc_lookup_cycles = src->perf_rc_lookup_cycles;
    f->perf_rc_ent_cycles = src->perf_rc_ent_cycles;
    f->perf_rc_pack_cycles = src->perf_rc_pack_cycles;
    f->weather = src->weather;
    f->weather_intensity = src->weather_intensity;
    f->lightning = src->lightning;
    memcpy(f->inventory, src->inventory, sizeof(f->inventory));
    f->fractured_count = src->fractured_count;
    f->last_fracture_id = src->last_fracture_id;
    f->has_held = src->has_held;
    f->held_id = src->held_id;
    f->joint_count = src->joint_count <= f->joint_cap ? src->joint_count : f->joint_cap;
    if (f->joint_count && src->joints)
        memcpy(f->joints, src->joints, f->joint_count * sizeof(NwJoint));
    f->nearest_defect_entity = src->nearest_defect_entity;
    f->nearest_defect_dist = src->nearest_defect_dist;
    memcpy(f->last_error, src->last_error, sizeof(f->last_error));
    /* share every chunk page (retain), write-through clones on demand */
    f->chunk_count = src->chunk_count;
    for (i = 0; i < src->chunk_count; i++) {
        f->chunks[i] = src->chunks[i];
        nw_chunk_retain(f->chunks[i]);
    }
    nw_rebuild_slots(f);
    *out_fork = f;
    return NW_OK;
}

NwStatus nexus_world_sync_dirty_chunks(NexusWorld *dst, const NexusWorld *src)
{
    NexusWorld *d = dst;
    const NexusWorld *s = src;
    uint32_t i;
    int changed = 0;
    if (!dst || !src) return NW_ERR_INVALID_ARG;
    for (i = 0; i < s->chunk_count; i++) {
        NwChunk *sc = s->chunks[i];
        NwChunk *dc = nw_chunk_find(d, sc->c[0], sc->c[1], sc->c[2]);
        if (!dc) {
            if (d->chunk_count >= d->cfg.max_chunks) continue;
            d->chunks[d->chunk_count++] = sc;
            nw_chunk_retain(sc);
            changed = 1;
        } else if (dc != sc && sc->dirty) {
            uint32_t k;
            for (k = 0; k < d->chunk_count; k++)
                if (d->chunks[k] == dc) { d->chunks[k] = sc; break; }
            nw_chunk_retain(sc);
            nw_chunk_release(dc);
            d->chunk_cache_valid = 0; /* cached page may have been freed */
            changed = 1;
        }
    }
    if (changed) nw_rebuild_slots(d);
    /* Commit semantics: adopting the fork's dirty pages also adopts its
     * cumulative tool-energy and sticky-signal accounting, so a chunk-only
     * dream (sculpt/wire with identical movement) hashes identically on
     * the trunk after sync. Entity state is deliberately NOT merged. */
    d->energy_used = s->energy_used;
    d->signal_sticky = s->signal_sticky;
    nw_update_stress(d);
    return NW_OK;
}

size_t nexus_world_hot_state_size(const NexusWorld *w)
{
    /* Snapshot allocations are 64-byte aligned (v3.3.1): the returned
     * size rounds the packed field stream up to a 64 B boundary so
     * callers can slab-allocate hot states without a ragged tail.
     * save_hot_state zeroes the padding; load accepts both the aligned
     * size and legacy unpadded blobs (the reader stops after the last
     * serialised field either way). Hashing is field-wise, so padding
     * bytes never enter the FNV stream. */
    size_t need;
    if (!w) return 0;
    need = nw_serialize_hot(w, NULL, 0);
    return (need + 63u) & ~(size_t)63u;
}

NwStatus nexus_world_save_hot_state(const NexusWorld *w, void *dst, size_t dst_bytes)
{
    size_t need;
    if (!w || !dst) return NW_ERR_INVALID_ARG;
    need = nw_serialize_hot(w, NULL, 0);
    if (dst_bytes < need) {
        nw_set_error((NexusWorld *)w, "hot-state destination buffer too small");
        return NW_ERR_INVALID_ARG;
    }
    if (nw_serialize_hot(w, dst, dst_bytes) != need) return NW_ERR_OUT_OF_MEMORY;
    /* zero the padding tail: identical worlds must serialise to
     * byte-identical blobs regardless of prior buffer contents */
    if (dst_bytes > need) memset((uint8_t *)dst + need, 0, dst_bytes - need);
    return NW_OK;
}

NwStatus nexus_world_load_hot_state(NexusWorld *w, const void *src, size_t src_bytes)
{
    if (!w || !src) return NW_ERR_INVALID_ARG;
    return nw_deserialize_hot(w, src, src_bytes);
}

uint64_t nexus_world_state_hash(const NexusWorld *w)
{
    if (!w) return 0;
    return nw_hash_world(w);
}
