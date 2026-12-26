/*
 * determinism.c -- PCG32 RNG, FNV-1a state hashing, hot-state
 * serialisation, the append-style WAL snapshot and the replay flight
 * recorder. Everything written here is field-by-field little-endian so
 * snapshots are stable across compilers on the same platform family.
 */
#include "../internal.h"
#include <stdio.h>

/* ---------------------------------------------------------------- RNG */
void nw_rng_seed(NexusWorld *w, uint32_t seed)
{
    w->rng_state = 0x853c49e6u ^ seed;
    w->rng_inc   = (seed << 1) | 1u;
    (void)nw_rng_next(w);
    w->rng_state += 0xda3e39cb3895u & 0xffffffffu;
    (void)nw_rng_next(w);
}

uint32_t nw_rng_next(NexusWorld *w)
{
    uint32_t old = w->rng_state;
    w->rng_state = old * 747796405u + (w->rng_inc | 1u);
    {
        uint32_t word = ((old >> ((old >> 28) + 4)) ^ old) * 277803737u;
        return (word >> 22) ^ word;
    }
}

float nw_rng_float(NexusWorld *w)
{
    return (float)(nw_rng_next(w) >> 8) * (1.0f / 16777216.0f);
}

/* -------------------------------------------------------------- errors */
void nw_set_error(NexusWorld *w, const char *msg)
{
    if (!w) return;
    strncpy(w->last_error, msg ? msg : "unknown error", sizeof(w->last_error) - 1);
    w->last_error[sizeof(w->last_error) - 1] = '\0';
}

int nw_finite_f(float f)
{
#ifdef NAN
    return f == f && f != (float)INFINITY && f != -(float)INFINITY;
#else
    return f == f;
#endif
}

int nw_action_finite(const NexusAction *a)
{
    int i;
    if (!a) return 1;
    for (i = 0; i < 3; i++) if (!nw_finite_f(a->move[i])) return 0;
    for (i = 0; i < 2; i++) if (!nw_finite_f(a->look[i])) return 0;
    for (i = 0; i < 4; i++) if (!nw_finite_f(a->tool_param[i])) return 0;
    return 1;
}

/* --------------------------------------------------------------- hash */
/* FNV-1a 64 over canonical fields. Chunks are hashed in coordinate order
 * so a fork->sync round trip hashes identically to the world it came from
 * regardless of page-table insertion order. */
typedef struct { uint64_t h; } Fnv;
static void fnv_bytes(Fnv *f, const void *p, size_t n)
{
    const uint8_t *b = (const uint8_t *)p;
    size_t i;
    for (i = 0; i < n; i++) { f->h ^= b[i]; f->h *= 1099511628211ULL; }
}
static void fnv_u32(Fnv *f, uint32_t v) { fnv_bytes(f, &v, 4); }
static void fnv_u64(Fnv *f, uint64_t v) { fnv_bytes(f, &v, 8); }
static void fnv_f32(Fnv *f, float v)
{
    uint32_t u;
    if (v == 0.0f) v = 0.0f; /* canonicalise -0.0 */
    memcpy(&u, &v, 4);
    fnv_u32(f, u);
}

static int chunk_cmp(const void *a, const void *b)
{
    const NwChunk *ca = *(NwChunk * const *)a;
    const NwChunk *cb = *(NwChunk * const *)b;
    int i;
    for (i = 0; i < 3; i++) {
        if (ca->c[i] < cb->c[i]) return -1;
        if (ca->c[i] > cb->c[i]) return 1;
    }
    return 0;
}

uint64_t nw_hash_world(const NexusWorld *w)
{
    Fnv f;
    uint32_t i;
    int k;
    NwChunk **sorted = NULL;
    if (!w) return 0;
    f.h = 1469598103934665603ULL;
    fnv_u32(&f, NEXUS_WORLD_ABI_VERSION);
    fnv_u64(&f, w->tick);
    fnv_u32(&f, w->rng_state);
    fnv_u32(&f, w->rng_inc);
    fnv_u32(&f, w->seed);
    fnv_f32(&f, w->yaw);
    fnv_f32(&f, w->pitch);
    fnv_f32(&f, w->signal_sticky);
    fnv_f32(&f, w->energy_used);
    fnv_f32(&f, w->hazard_damage);
    fnv_f32(&f, w->wind[0]); fnv_f32(&f, w->wind[1]); fnv_f32(&f, w->wind[2]);
    fnv_f32(&f, w->time_frac);
    fnv_f32(&f, w->gravity); /* v3.1 */
    fnv_u32(&f, w->cfg.substeps); /* v3.1 */
    fnv_u32(&f, w->weather); fnv_f32(&f, w->weather_intensity);
    fnv_u32(&f, w->lightning);
    { uint32_t mi; for (mi = 0; mi <= NW_MAT_SNOW; mi++) fnv_u32(&f, w->inventory[mi]); }
    fnv_u32(&f, w->fractured_count);
    fnv_u32(&f, w->entity_count);
    for (i = 0; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        fnv_u32(&f, e->id); fnv_u32(&f, e->kind);
        fnv_u32(&f, e->material); fnv_u32(&f, e->flags);
        for (k = 0; k < 3; k++) fnv_f32(&f, e->pos[k]);
        for (k = 0; k < 3; k++) fnv_f32(&f, e->vel[k]);
        for (k = 0; k < 3; k++) fnv_f32(&f, e->half[k]);
        fnv_f32(&f, e->mass); fnv_f32(&f, e->stress_ratio);
        fnv_u32(&f, e->stress_ticks);
    }
    fnv_u32(&f, w->joint_count);
    for (i = 0; i < w->joint_count; i++) {
        fnv_u32(&f, w->joints[i].a_id);
        fnv_u32(&f, w->joints[i].b_id);
        fnv_f32(&f, w->joints[i].rest);
    }
    fnv_u32(&f, w->chunk_count);
    if (w->chunk_count) {
        int heap_sorted = 0;
        /* v3.1 perf: reuse the per-world scratch instead of malloc/free
         * on every hash (fill_obs hashes every step). */
        sorted = (NwChunk **)nw_scratch((NexusWorld *)w,
                                        w->chunk_count * sizeof(NwChunk *));
        if (!sorted) {
            sorted = (NwChunk **)malloc(w->chunk_count * sizeof(NwChunk *));
            heap_sorted = 1;
        }
        if (sorted) {
            memcpy(sorted, w->chunks, w->chunk_count * sizeof(NwChunk *));
            qsort(sorted, w->chunk_count, sizeof(NwChunk *), chunk_cmp);
            for (i = 0; i < w->chunk_count; i++) {
                const NwChunk *c = sorted[i];
                for (k = 0; k < 3; k++) fnv_u32(&f, (uint32_t)c->c[k]);
                fnv_u32(&f, c->sig);
                fnv_bytes(&f, c->vox, NW_CHUNK_VOXELS);
                if (c->fire_count) { /* sparse burn timers (v3.0) */
                    uint32_t vi;
                    for (vi = 0; vi < NW_CHUNK_VOXELS; vi++)
                        if (c->burn[vi]) { fnv_u32(&f, vi); fnv_u32(&f, c->burn[vi]); }
                }
            }
            if (heap_sorted) free(sorted);
        }
    }
    return f.h;
}

/* ------------------------------------------------------- serialisation */
#define NW_HOT_MAGIC 0x324F484Eu /* 'NHO2' */
#define NW_WAL_MAGIC 0x4C41574Eu /* 'NWAL' */
#define NW_RPL_MAGIC 0x3350524Eu /* 'NRP3' (v1 header: no init_hash) */
#define NW_RPL_MAGIC_V2 0x3450524Eu /* 'NRP4' (v2 header: + init_hash) */

/* Replay v2 header layout (on-disk; the exporter writes field-wise in
 * exactly this order, all little-endian on supported targets):
 *   offset 0  magic        u32
 *           4  abi_version  u32
 *           8  seed         u64
 *          16  tick_count   u64
 *          24  action_count u64
 *          32  final_hash   u64
 *          40  init_hash    u64
 *          48  substeps     u32
 *          52  max_entities u32
 *          56  max_chunks   u32        -> 60 bytes, actions follow.
 * The packed mirror struct exists ONLY to pin these offsets at compile
 * time; if a future edit adds a field, the assert fails here instead
 * of silently corrupting every replay file. */
#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#define NW_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#else
#define NW_STATIC_ASSERT(cond, msg) typedef char nw_sa_##msg[(cond) ? 1 : -1]
#endif
#if defined(_MSC_VER)
#pragma pack(push, 1)
typedef struct {
    uint32_t magic; uint32_t abi_version;
    uint64_t seed; uint64_t tick_count; uint64_t action_count;
    uint64_t final_hash; uint64_t init_hash;
    uint32_t substeps; uint32_t max_entities; uint32_t max_chunks;
} NwReplayHeaderV2;
#pragma pack(pop)
#else
typedef struct __attribute__((packed)) {
    uint32_t magic; uint32_t abi_version;
    uint64_t seed; uint64_t tick_count; uint64_t action_count;
    uint64_t final_hash; uint64_t init_hash;
    uint32_t substeps; uint32_t max_entities; uint32_t max_chunks;
} NwReplayHeaderV2;
#endif
NW_STATIC_ASSERT(sizeof(NwReplayHeaderV2) == 60, nw_replay_header_v2_is_60b);
NW_STATIC_ASSERT(offsetof(NwReplayHeaderV2, seed) == 8, nw_replay_seed_off8);
NW_STATIC_ASSERT(offsetof(NwReplayHeaderV2, action_count) == 24, nw_replay_count_off24);
NW_STATIC_ASSERT(offsetof(NwReplayHeaderV2, init_hash) == 40, nw_replay_init_off40);
NW_STATIC_ASSERT(offsetof(NwReplayHeaderV2, max_chunks) == 56, nw_replay_maxch_off56);

typedef struct { uint8_t *dst; size_t cap; size_t len; int err; } Writer;
static void wr_bytes(Writer *w, const void *p, size_t n)
{
    if (w->err) return;
    if (w->len + n > w->cap) { w->err = 1; return; }
    if (w->dst) memcpy(w->dst + w->len, p, n);
    w->len += n;
}
static void wr_u32(Writer *w, uint32_t v) { wr_bytes(w, &v, 4); }
static void wr_i32(Writer *w, int32_t v)  { wr_bytes(w, &v, 4); }
static void wr_u64(Writer *w, uint64_t v) { wr_bytes(w, &v, 8); }
static void wr_f32(Writer *w, float v)    { wr_bytes(w, &v, 4); }
static void wr_u8(Writer *w, uint8_t v)   { wr_bytes(w, &v, 1); }

typedef struct { const uint8_t *src; size_t len; size_t pos; int err; } Reader;
static void rd_bytes(Reader *r, void *p, size_t n)
{
    if (r->err) return;
    if (r->pos + n > r->len) { r->err = 1; return; }
    memcpy(p, r->src + r->pos, n);
    r->pos += n;
}
static uint32_t rd_u32(Reader *r) { uint32_t v = 0; rd_bytes(r, &v, 4); return v; }
static int32_t  rd_i32(Reader *r) { int32_t v = 0; rd_bytes(r, &v, 4); return v; }
static uint64_t rd_u64(Reader *r) { uint64_t v = 0; rd_bytes(r, &v, 8); return v; }
static float    rd_f32(Reader *r) { float v = 0; rd_bytes(r, &v, 4); return v; }
static uint8_t  rd_u8(Reader *r)  { uint8_t v = 0; rd_bytes(r, &v, 1); return v; }

static void write_entity(Writer *w, const NwEntity *e)
{
    int k;
    wr_u32(w, e->id); wr_u32(w, e->kind); wr_u32(w, e->material); wr_u32(w, e->flags);
    for (k = 0; k < 3; k++) wr_f32(w, e->pos[k]);
    for (k = 0; k < 3; k++) wr_f32(w, e->half[k]);
    for (k = 0; k < 3; k++) wr_f32(w, e->vel[k]);
    wr_f32(w, e->yaw); wr_f32(w, e->pitch);
    wr_f32(w, e->mass); wr_f32(w, e->inv_mass);
    wr_f32(w, e->stress_ratio);
    wr_u32(w, e->stress_ticks); wr_u32(w, e->sleep_ticks);
    wr_u32(w, e->supported); wr_u32(w, e->grounded);
}
static void read_entity(Reader *r, NwEntity *e)
{
    int k;
    memset(e, 0, sizeof(*e));
    e->id = rd_u32(r); e->kind = rd_u32(r); e->material = rd_u32(r); e->flags = rd_u32(r);
    for (k = 0; k < 3; k++) e->pos[k] = rd_f32(r);
    for (k = 0; k < 3; k++) e->half[k] = rd_f32(r);
    for (k = 0; k < 3; k++) e->vel[k] = rd_f32(r);
    e->yaw = rd_f32(r); e->pitch = rd_f32(r);
    e->mass = rd_f32(r); e->inv_mass = rd_f32(r);
    e->stress_ratio = rd_f32(r);
    e->stress_ticks = rd_u32(r); e->sleep_ticks = rd_u32(r);
    e->supported = rd_u32(r); e->grounded = rd_u32(r);
    for (k = 0; k < 3; k++) e->prev[k] = e->pos[k];
    e->repaired = 0.0f;
}

/* Returns bytes needed (written if dst/cap sufficient). */
size_t nw_serialize_hot(const NexusWorld *w, void *dst, size_t cap)
{
    Writer wr;
    uint32_t i;
    int k;
    wr.dst = (uint8_t *)dst; wr.cap = dst ? cap : (size_t)-1;
    wr.len = 0; wr.err = 0;
    wr_u32(&wr, NW_HOT_MAGIC);
    wr_u32(&wr, NEXUS_WORLD_ABI_VERSION);
    wr_u32(&wr, w->cfg.substeps);
    wr_u64(&wr, w->tick);
    wr_u32(&wr, w->rng_state); wr_u32(&wr, w->rng_inc); wr_u32(&wr, w->seed);
    wr_u32(&wr, w->next_entity_id);
    wr_f32(&wr, w->yaw); wr_f32(&wr, w->pitch);
    wr_f32(&wr, w->signal_sticky); wr_f32(&wr, w->energy_used);
    wr_f32(&wr, w->hazard_damage);
    wr_f32(&wr, w->wind[0]); wr_f32(&wr, w->wind[1]); wr_f32(&wr, w->wind[2]);
    wr_f32(&wr, w->time_frac);
    wr_f32(&wr, w->gravity); /* v3.1 */
    wr_u32(&wr, w->weather); wr_f32(&wr, w->weather_intensity);
    wr_u32(&wr, w->lightning);
    for (i = 0; i <= NW_MAT_SNOW; i++) wr_u32(&wr, w->inventory[i]);
    wr_u32(&wr, w->fractured_count); wr_u32(&wr, w->last_fracture_id);
    /* goal */
    wr_u32(&wr, w->goal.term_count); wr_u32(&wr, w->goal.max_ticks);
    for (i = 0; i < NW_MAX_GOAL_TERMS; i++) {
        const NexusGoalTerm *t = &w->goal.terms[i];
        wr_u32(&wr, t->op); wr_u32(&wr, t->target_entity);
        wr_f32(&wr, t->weight); wr_f32(&wr, t->threshold);
        for (k = 0; k < 3; k++) wr_f32(&wr, t->target_xyz[k]);
        wr_f32(&wr, t->reserved);
    }
    wr_u32(&wr, w->has_held); wr_u32(&wr, w->held_id);
    /* entities */
    wr_u32(&wr, w->entity_count);
    for (i = 0; i < w->entity_count; i++) write_entity(&wr, &w->entities[i]);
    /* chunks */
    wr_u32(&wr, w->chunk_count);
    for (i = 0; i < w->chunk_count; i++) {
        const NwChunk *c = w->chunks[i];
        for (k = 0; k < 3; k++) wr_i32(&wr, c->c[k]);
        wr_u8(&wr, c->sig); wr_u8(&wr, c->dirty);
        wr_bytes(&wr, c->vox, NW_CHUNK_VOXELS);
        { /* sparse burn timers (v3.0) */
            uint32_t vi, nb = 0;
            for (vi = 0; vi < NW_CHUNK_VOXELS; vi++)
                if (c->burn[vi] && c->vox[vi] == NW_MAT_FIRE) nb++;
            wr_u32(&wr, nb);
            for (vi = 0; vi < NW_CHUNK_VOXELS; vi++)
                if (c->burn[vi] && c->vox[vi] == NW_MAT_FIRE) {
                    wr_u32(&wr, vi);
                    wr_u8(&wr, c->burn[vi]);
                }
        }
    }
    /* rope joints (v2.3) */
    wr_u32(&wr, w->joint_count);
    for (i = 0; i < w->joint_count; i++) {
        wr_u32(&wr, w->joints[i].a_id);
        wr_u32(&wr, w->joints[i].b_id);
        wr_f32(&wr, w->joints[i].rest);
    }
    if (wr.err) return 0;
    return wr.len;
}

NwStatus nw_deserialize_hot(NexusWorld *w, const void *src, size_t len)
{
    Reader rd;
    uint32_t i, nent, nchunk, nsub;
    if (!w || !src) return NW_ERR_INVALID_ARG;
    rd.src = (const uint8_t *)src; rd.len = len; rd.pos = 0; rd.err = 0;
    if (rd_u32(&rd) != NW_HOT_MAGIC) { nw_set_error(w, "bad hot-state magic"); return NW_ERR_INVALID_ARG; }
    if (rd_u32(&rd) != NEXUS_WORLD_ABI_VERSION) { nw_set_error(w, "hot-state ABI mismatch"); return NW_ERR_VERSION_MISMATCH; }
    nsub = rd_u32(&rd);
    if (nsub >= 1 && nsub <= 16) w->cfg.substeps = nsub;
    w->tick = rd_u64(&rd);
    w->rng_state = rd_u32(&rd); w->rng_inc = rd_u32(&rd); w->seed = rd_u32(&rd);
    w->next_entity_id = rd_u32(&rd);
    w->yaw = rd_f32(&rd); w->pitch = rd_f32(&rd);
    w->signal_sticky = rd_f32(&rd); w->energy_used = rd_f32(&rd);
    w->hazard_damage = rd_f32(&rd); w->hazard_proximity = 0;
    w->wind[0] = rd_f32(&rd); w->wind[1] = rd_f32(&rd); w->wind[2] = rd_f32(&rd);
    w->time_frac = rd_f32(&rd);
    if (!(w->time_frac >= 0.0f && w->time_frac < 1.0f)) w->time_frac = 0.3f;
    w->gravity = rd_f32(&rd); /* v3.1 */
    if (!(w->gravity >= 0.0f)) w->gravity = NW_GRAVITY;
    if (w->gravity > 100.0f) w->gravity = 100.0f;
    w->weather = rd_u32(&rd);
    if (w->weather > NW_WEATHER_SNOW) w->weather = NW_WEATHER_CLEAR;
    w->weather_intensity = rd_f32(&rd);
    if (!(w->weather_intensity >= 0.0f)) w->weather_intensity = 0.0f;
    if (w->weather_intensity > 1.0f) w->weather_intensity = 1.0f;
    w->lightning = rd_u32(&rd);
    if (w->lightning > 60u) w->lightning = 0;
    for (i = 0; i <= NW_MAT_SNOW; i++) {
        w->inventory[i] = rd_u32(&rd);
        if (w->inventory[i] > 999u) w->inventory[i] = 999u;
    }
    w->fractured_count = rd_u32(&rd); w->last_fracture_id = rd_u32(&rd);
    memset(&w->goal, 0, sizeof(w->goal));
    w->goal.term_count = rd_u32(&rd); w->goal.max_ticks = rd_u32(&rd);
    if (w->goal.term_count > NW_MAX_GOAL_TERMS) { nw_set_error(w, "goal term_count out of range"); return NW_ERR_INVALID_ARG; }
    for (i = 0; i < NW_MAX_GOAL_TERMS; i++) {
        NexusGoalTerm *t = &w->goal.terms[i];
        int k;
        t->op = rd_u32(&rd); t->target_entity = rd_u32(&rd);
        t->weight = rd_f32(&rd); t->threshold = rd_f32(&rd);
        for (k = 0; k < 3; k++) t->target_xyz[k] = rd_f32(&rd);
        t->reserved = rd_f32(&rd);
    }
    w->has_held = rd_u32(&rd); w->held_id = rd_u32(&rd);
    if (w->has_held) {
        /* re-link held flag against loaded entities below */
    }
    nent = rd_u32(&rd);
    if (nent > w->cfg.max_entities || nent == 0) { nw_set_error(w, "entity count out of range"); return NW_ERR_INVALID_ARG; }
    for (i = 0; i < nent; i++) read_entity(&rd, &w->entities[i]);
    w->entity_count = nent;
    if (w->has_held) {
        /* clear stale held flags, then restore the held link */
        for (i = 0; i < nent; i++) w->entities[i].flags &= ~NW_FLAG_HELD;
        for (i = 0; i < nent; i++) {
            if (w->entities[i].id == w->held_id && w->entities[i].id != 0) {
                w->entities[i].flags |= NW_FLAG_HELD;
                break;
            }
        }
        if (i == nent) { w->has_held = 0; w->held_id = 0; }
    }
    nchunk = rd_u32(&rd);
    if (nchunk > w->cfg.max_chunks) { nw_set_error(w, "chunk count out of range"); return NW_ERR_INVALID_ARG; }
    if (rd.err) { nw_set_error(w, "truncated hot-state"); return NW_ERR_INVALID_ARG; }
    nw_world_clear_chunks(w);
    for (i = 0; i < nchunk; i++) {
        int32_t cx = rd_i32(&rd), cy = rd_i32(&rd), cz = rd_i32(&rd);
        NwChunk *c = nw_chunk_alloc(cx, cy, cz);
        if (!c) { nw_set_error(w, "out of memory loading chunks"); return NW_ERR_OUT_OF_MEMORY; }
        c->sig = rd_u8(&rd); c->dirty = rd_u8(&rd);
        rd_bytes(&rd, c->vox, NW_CHUNK_VOXELS);
        {
            uint32_t vi;
            c->water_count = 0; c->conductor_count = 0;
            c->fire_count = 0; c->snow_count = 0; c->solid_count = 0;
            for (vi = 0; vi < NW_CHUNK_VOXELS; vi++) {
                uint8_t m = c->vox[vi];
                if (m == NW_MAT_WATER) c->water_count++;
                else if (m == NW_MAT_FIRE) c->fire_count++;
                else if (m == NW_MAT_SNOW) c->snow_count++;
                else if (m == NW_MAT_WIRE || m == NW_MAT_SENSOR || m == NW_MAT_ACTUATOR)
                    c->conductor_count++;
                if (m != NW_MAT_EMPTY && m != NW_MAT_WATER && m != NW_MAT_FIRE)
                    c->solid_count++;
            }
        }
        { /* sparse burn timers (v3.0) */
            uint32_t nb = rd_u32(&rd), bi;
            if (!rd.err && nb <= NW_CHUNK_VOXELS) {
                for (bi = 0; bi < nb; bi++) {
                    uint32_t idx = rd_u32(&rd);
                    uint8_t b = rd_u8(&rd);
                    if (idx < NW_CHUNK_VOXELS) c->burn[idx] = b;
                }
            } else if (!rd.err) {
                rd.err = 1;
            }
        }
        if (rd.err) { nw_chunk_release(c); nw_set_error(w, "truncated hot-state chunk"); return NW_ERR_INVALID_ARG; }
        w->chunks[w->chunk_count++] = c;
    }
    /* rope joints (v2.3) */
    {
        uint32_t nj = rd_u32(&rd);
        if (rd.err || nj > w->joint_cap) { nw_set_error(w, "bad joint count in hot-state"); return NW_ERR_INVALID_ARG; }
        w->joint_count = nj;
        for (i = 0; i < nj; i++) {
            w->joints[i].a_id = rd_u32(&rd);
            w->joints[i].b_id = rd_u32(&rd);
            w->joints[i].rest = rd_f32(&rd);
            w->joints[i].pad = 0;
        }
        if (rd.err) { nw_set_error(w, "truncated hot-state joints"); return NW_ERR_INVALID_ARG; }
        nw_prune_joints(w);
    }
    nw_rebuild_slots(w);
    nw_goal_reset_baseline(w);
    /* recompute derived fields (signal nets are not serialised) */
    nw_update_signals(w);
    nw_update_stress(w);
    (void)nw_compute_enclosure(w);
    return rd.err ? NW_ERR_INVALID_ARG : NW_OK;
}

/* ------------------------------------------------------------ WAL file */
NwStatus nexus_world_save_wal(const NexusWorld *w, const char *path)
{
    FILE *f;
    size_t hot_len;
    uint8_t *buf;
    uint32_t magic = NW_WAL_MAGIC, abi = NEXUS_WORLD_ABI_VERSION;
    uint64_t hl, rl;
    NexusWorld *mw = (NexusWorld *)w;
    if (!w || !path) return NW_ERR_INVALID_ARG;
    hot_len = nw_serialize_hot(w, NULL, 0);
    buf = (uint8_t *)malloc(hot_len ? hot_len : 1);
    if (!buf) { nw_set_error(mw, "out of memory saving WAL"); return NW_ERR_OUT_OF_MEMORY; }
    hl = (uint64_t)nw_serialize_hot(w, buf, hot_len);
    f = fopen(path, "wb");
    if (!f) { free(buf); nw_set_error(mw, "cannot open WAL path for writing"); return NW_ERR_IO; }
    rl = (uint64_t)w->replay_len;
    fwrite(&magic, 4, 1, f);
    fwrite(&abi, 4, 1, f);
    fwrite(&hl, 8, 1, f);
    fwrite(buf, 1, (size_t)hl, f);
    fwrite(&rl, 8, 1, f);
    if (rl) fwrite(w->replay, sizeof(NexusAction), (size_t)rl, f);
    fclose(f);
    free(buf);
    return NW_OK;
}

NwStatus nexus_world_load_wal(NexusWorld *w, const char *path)
{
    FILE *f;
    uint32_t magic = 0, abi = 0;
    uint64_t hl = 0, rl = 0;
    uint8_t *buf = NULL;
    NwStatus st;
    if (!w || !path) return NW_ERR_INVALID_ARG;
    f = fopen(path, "rb");
    if (!f) { nw_set_error(w, "cannot open WAL path for reading"); return NW_ERR_IO; }
    if (fread(&magic, 4, 1, f) != 1 || magic != NW_WAL_MAGIC) { fclose(f); nw_set_error(w, "bad WAL magic"); return NW_ERR_INVALID_ARG; }
    if (fread(&abi, 4, 1, f) != 1 || abi != NEXUS_WORLD_ABI_VERSION) { fclose(f); nw_set_error(w, "WAL ABI mismatch"); return NW_ERR_VERSION_MISMATCH; }
    if (fread(&hl, 8, 1, f) != 1 || hl == 0 || hl > (64ull << 20)) { fclose(f); nw_set_error(w, "bad WAL hot-state length"); return NW_ERR_INVALID_ARG; }
    buf = (uint8_t *)malloc((size_t)hl);
    if (!buf) { fclose(f); return NW_ERR_OUT_OF_MEMORY; }
    if (fread(buf, 1, (size_t)hl, f) != (size_t)hl) { free(buf); fclose(f); nw_set_error(w, "truncated WAL"); return NW_ERR_IO; }
    st = nw_deserialize_hot(w, buf, (size_t)hl);
    free(buf);
    if (st != NW_OK) { fclose(f); return st; }
    if (fread(&rl, 8, 1, f) != 1 || rl > (1ull << 22)) { fclose(f); nw_set_error(w, "bad WAL replay length"); return NW_ERR_INVALID_ARG; }
    if (rl) {
        NexusAction *rp = (NexusAction *)realloc(w->replay, (size_t)rl * sizeof(NexusAction));
        if (!rp) { fclose(f); return NW_ERR_OUT_OF_MEMORY; }
        w->replay = rp; w->replay_cap = (size_t)rl;
        if (fread(w->replay, sizeof(NexusAction), (size_t)rl, f) != (size_t)rl) {
            fclose(f); nw_set_error(w, "truncated WAL replay"); return NW_ERR_IO;
        }
        w->replay_len = (size_t)rl;
    }
    fclose(f);
    return NW_OK;
}

NwStatus nexus_world_replay_verify(const char *path,
                                   uint64_t *out_actual_hash,
                                   uint64_t *out_expected_hash)
{
    FILE *f;
    uint32_t magic = 0, abi = 0;
    uint64_t seed = 0, tick = 0, count = 0, expected = 0;
    NexusAction *acts = NULL;
    NexusWorld *w = NULL;
    NexusWorldConfig cfg;
    uint64_t i;
    uint32_t saved_substeps = 0, saved_maxent = 0, saved_maxch = 0;
    NwStatus st;
    if (!path || !out_actual_hash || !out_expected_hash) return NW_ERR_INVALID_ARG;
    *out_actual_hash = 0; *out_expected_hash = 0;
    f = fopen(path, "rb");
    if (!f) return NW_ERR_IO;
    int v2 = 0;
    uint64_t init_hash = 0;
    if (fread(&magic, 4, 1, f) != 1) { fclose(f); return NW_ERR_INVALID_ARG; }
    if (magic == NW_RPL_MAGIC_V2) v2 = 1;
    else if (magic != NW_RPL_MAGIC) { fclose(f); return NW_ERR_INVALID_ARG; }
    if (fread(&abi, 4, 1, f) != 1 || abi != NEXUS_WORLD_ABI_VERSION) { fclose(f); return NW_ERR_VERSION_MISMATCH; }
    {
        uint32_t substeps = 0, maxent = 0, maxch = 0;
        if (fread(&seed, 8, 1, f) != 1 || fread(&tick, 8, 1, f) != 1 ||
            fread(&count, 8, 1, f) != 1 || fread(&expected, 8, 1, f) != 1 ||
            count > (1ull << 22)) {
            fclose(f); return NW_ERR_INVALID_ARG;
        }
        if (v2 && fread(&init_hash, 8, 1, f) != 1) { fclose(f); return NW_ERR_INVALID_ARG; }
        /* config fingerprint written by current exporters; tolerate its
         * absence only if the file then fails the action read below */
        if (fread(&substeps, 4, 1, f) == 1 && fread(&maxent, 4, 1, f) == 1 &&
            fread(&maxch, 4, 1, f) == 1) {
            saved_substeps = substeps; saved_maxent = maxent; saved_maxch = maxch;
        }
    }
    (void)tick;
    *out_expected_hash = expected;
    if (count) {
        acts = (NexusAction *)malloc((size_t)count * sizeof(NexusAction));
        if (!acts) { fclose(f); return NW_ERR_OUT_OF_MEMORY; }
        if (fread(acts, sizeof(NexusAction), (size_t)count, f) != (size_t)count) {
            free(acts); fclose(f); return NW_ERR_IO;
        }
    }
    fclose(f);
    memset(&cfg, 0, sizeof(cfg));
    cfg.abi_version = NEXUS_WORLD_ABI_VERSION;
    cfg.seed = (uint32_t)seed;
    cfg.substeps = saved_substeps;
    cfg.max_entities = saved_maxent;
    cfg.max_chunks = saved_maxch;
    st = nexus_world_create(&cfg, &w);
    if (st != NW_OK) { free(acts); return st; }
    /* create() already built the starter scene for cfg.seed; reset for clarity */
    st = nexus_world_reset(w, (uint32_t)seed ? (uint32_t)seed : 1u,
                           NW_OBS_FLAG_OCC_ONLY, NULL);
    if (st == NW_OK && v2 && nw_hash_world(w) != init_hash) {
        /* The world reconstructed from the header seed does not match the
         * exporter's origin state: seed/config drift or a damaged header.
         * That is an integrity failure, not a replay divergence -- report
         * it strictly instead of stepping a known-wrong world. */
        *out_actual_hash = nw_hash_world(w);
        nexus_world_destroy(w);
        free(acts);
        return NW_ERR_VERIFY_FAILED;
    }
    if (st == NW_OK) {
        for (i = 0; i < count; i++) {
            st = nexus_world_step(w, &acts[i], 1, NW_OBS_FLAG_OCC_ONLY, NULL);
            if (st != NW_OK) break;
        }
    }
    *out_actual_hash = nw_hash_world(w);
    nexus_world_destroy(w);
    free(acts);
    return st;
}

NwStatus nexus_world_export_replay(const NexusWorld *w, const char *path)
{
    FILE *f;
    uint32_t magic = NW_RPL_MAGIC_V2, abi = NEXUS_WORLD_ABI_VERSION;
    uint64_t seed, tick, hash, rl;
    if (!w || !path) return NW_ERR_INVALID_ARG;
    f = fopen(path, "wb");
    if (!f) { nw_set_error((NexusWorld *)w, "cannot open replay path"); return NW_ERR_IO; }
    seed = w->seed; tick = w->tick; hash = nw_hash_world(w); rl = (uint64_t)w->replay_len;
    fwrite(&magic, 4, 1, f);
    fwrite(&abi, 4, 1, f);
    fwrite(&seed, 8, 1, f);
    fwrite(&tick, 8, 1, f);
    fwrite(&rl, 8, 1, f);
    fwrite(&hash, 8, 1, f);
    /* v2: origin-state hash so audits can detect seed/config drift
     * before stepping a single action (v3.3.1) */
    fwrite(&w->replay_init_hash, 8, 1, f);
    /* sim-config fingerprint so audits re-simulate under identical rules */
    fwrite(&w->cfg.substeps, 4, 1, f);
    fwrite(&w->cfg.max_entities, 4, 1, f);
    fwrite(&w->cfg.max_chunks, 4, 1, f);
    if (rl) fwrite(w->replay, sizeof(NexusAction), (size_t)rl, f);
    fclose(f);
    return NW_OK;
}
