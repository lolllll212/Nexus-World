/*
 * test_ray_fuzz.c -- differential raycast fuzz + solid_count audit
 * (Windows hardening pass on v3.3.1).
 *
 * The production nw_raycast (two-level empty-space skipping, bounding-
 * sphere broadphase, AVX2 packet sweep) is compared against an
 * independent reference implementation in this file: plain
 * Amanatides & Woo DDA with NO skipping, NO broadphase and scalar
 * slab tests. Within one hit kind, material / entity id+index and
 * surface normal must agree EXACTLY and t within the jump
 * re-parametrisation epsilon (voxel 2e-4 + 1e-6*t, entity 1e-5 +
 * 1e-7*t). A voxel face and an entity face within that epsilon of
 * each other are an intrinsic tie: the jump's nudged t may fall on
 * either side, so cross-kind flips inside the band are counted
 * separately (tie_flips) rather than failed -- any flip OUTSIDE the
 * band, or any same-kind identity drift, is a hard failure. The fuzz world
 * stresses the skipping paths on purpose: absent chunks, chunks with
 * solid_count == 0 full of water/fire, thin walls at chunk faces,
 * single corner voxels, entities straddling chunk and superchunk
 * boundaries, axis-aligned and face-grazing rays.
 *
 * solid_count is brute-force audited after every mutation class
 * (direct sculpt, public sculpt/weld tools, hot-state load, fork
 * sync) because a stale counter would let level-1 skipping jump
 * straight over real geometry.
 *
 * This test links the engine OBJECTS directly (not the shared
 * library) so internal entry points are reachable on every platform;
 * it is compiled with NW_API_EMPTY so dllspec decorations vanish
 * (see include/nexus_world.h). Exit code 0 iff every check passes.
 */
#include "../src/internal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg) do { \
    if (cond) { g_pass++; printf("ok   %s\n", msg); } \
    else { g_fail++; printf("FAIL %s  (%s:%d)\n", msg, __FILE__, __LINE__); } \
} while (0)

/* ------------------------------------------------------------ test RNG */
static uint32_t g_lcg = 0xC0FFEE11u;
static uint32_t lcg_next(void)
{
    g_lcg = g_lcg * 1664525u + 1013904223u;
    return g_lcg;
}
static float lcg_unit(void) /* [0,1) */
{
    return (float)(lcg_next() >> 8) * (1.0f / 16777216.0f);
}
static int32_t lcg_range(int32_t lo, int32_t hi) /* [lo,hi) */
{
    return lo + (int32_t)(lcg_unit() * (float)(hi - lo));
}

/* ------------------------------------------------- reference raycast */
/* Independent re-implementation: plain DDA + scalar slabs. Semantics
 * mirrored from the documented contract: origin cell is never a hit
 * (t must be > 0), step priority x < y < z on ties, voxel normal is
 * the entry face, entities win ties against voxels, slab returns the
 * entry t (or exit t when the origin is inside the box). */
static int32_t ref_floor(float v)
{
    int32_t i = (int32_t)v;
    if ((float)i > v) i--;
    return i;
}

static float ref_slab(const float o[3], const float d[3],
                      const float mn[3], const float mx[3], int *axis)
{
    float tmin = -1e30f, tmax = 1e30f;
    int ax, best_ax = 0;
    for (ax = 0; ax < 3; ax++) {
        float inv = 1.0f / d[ax];
        float t0 = (mn[ax] - o[ax]) * inv;
        float t1 = (mx[ax] - o[ax]) * inv;
        float lo = t0 < t1 ? t0 : t1;
        float hi = t0 < t1 ? t1 : t0;
        if (lo > tmin) { tmin = lo; best_ax = ax; }
        if (hi < tmax) tmax = hi;
        if (tmax < tmin) return -1.0f;
    }
    if (tmax < 0.0f) return -1.0f;
    if (axis) *axis = best_ax;
    return tmin >= 0.0f ? tmin : tmax;
}

typedef struct {
    int hit;
    float t;
    int32_t mat;
    float n[3];
    uint32_t eid;
    int32_t eidx;
} RefHit;

static RefHit ref_raycast(NexusWorld *w, const float o[3], const float d[3],
                          float max_dist)
{
    RefHit r;
    int32_t cx, cy, cz;
    int sx, sy, sz, axis = -1;
    float tdx, tdy, tdz, tmx, tmy, tmz, t = 0.0f;
    float tv = -1.0f;
    int32_t vmat = 0;
    float nv[3] = {0.0f, 0.0f, 0.0f};
    float best;
    uint32_t best_id = 0;
    int32_t best_idx = -1;
    int best_mat = 0, best_axis = -1, best_sign = 0, tie_ok;
    uint32_t i;
    memset(&r, 0, sizeof(r));
    r.eidx = -1;
    cx = ref_floor(o[0]); cy = ref_floor(o[1]); cz = ref_floor(o[2]);
    sx = d[0] > 0 ? 1 : -1; sy = d[1] > 0 ? 1 : -1; sz = d[2] > 0 ? 1 : -1;
    tdx = fabsf(d[0]) > 1e-12f ? fabsf(1.0f / d[0]) : 1e30f;
    tdy = fabsf(d[1]) > 1e-12f ? fabsf(1.0f / d[1]) : 1e30f;
    tdz = fabsf(d[2]) > 1e-12f ? fabsf(1.0f / d[2]) : 1e30f;
    tmx = d[0] > 0 ? ((float)(cx + 1) - o[0]) * tdx : (o[0] - (float)cx) * tdx;
    tmy = d[1] > 0 ? ((float)(cy + 1) - o[1]) * tdy : (o[1] - (float)cy) * tdy;
    tmz = d[2] > 0 ? ((float)(cz + 1) - o[2]) * tdz : (o[2] - (float)cz) * tdz;
    if (fabsf(d[0]) <= 1e-12f) tmx = 1e30f;
    if (fabsf(d[1]) <= 1e-12f) tmy = 1e30f;
    if (fabsf(d[2]) <= 1e-12f) tmz = 1e30f;
    for (;;) {
        int mat = nw_voxel_get(w, cx, cy, cz);
        if (mat != NW_MAT_EMPTY && t > 0.0f && nw_voxel_solid(w, cx, cy, cz)) {
            tv = t; vmat = mat;
            if (axis >= 0)
                nv[axis] = axis == 0 ? -(float)sx : axis == 1 ? -(float)sy : -(float)sz;
            break;
        }
        if (tmx <= tmy && tmx <= tmz) { t = tmx; tmx += tdx; cx += sx; axis = 0; }
        else if (tmy <= tmz) { t = tmy; tmy += tdy; cy += sy; axis = 1; }
        else { t = tmz; tmz += tdz; cz += sz; axis = 2; }
        if (t > max_dist || t > 1e29f) break;
    }
    best = (tv >= 0.0f) ? tv : max_dist;
    tie_ok = (tv >= 0.0f);
    for (i = 1; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        float mn[3], mx[3];
        int ax = 0;
        float t;
        mn[0] = e->pos[0] - e->half[0]; mx[0] = e->pos[0] + e->half[0];
        mn[1] = e->pos[1] - e->half[1]; mx[1] = e->pos[1] + e->half[1];
        mn[2] = e->pos[2] - e->half[2]; mx[2] = e->pos[2] + e->half[2];
        t = ref_slab(o, d, mn, mx, &ax);
        if (t >= 0.0f && (t < best || (tie_ok && t == best && best_id == 0))) {
            best = t; best_id = e->id; best_mat = (int)e->material;
            best_axis = ax; best_sign = d[ax] > 0.0f ? -1 : 1;
            best_idx = (int32_t)i;
        }
    }
    if (best_id != 0) {
        r.hit = 1; r.t = best; r.mat = best_mat; r.eid = best_id; r.eidx = best_idx;
        if (best_axis >= 0) r.n[best_axis] = (float)best_sign;
        return r;
    }
    if (tv >= 0.0f) {
        r.hit = 1; r.t = tv; r.mat = vmat;
        r.n[0] = nv[0]; r.n[1] = nv[1]; r.n[2] = nv[2];
        return r;
    }
    r.t = max_dist;
    return r;
}

/* -------------------------------------------------------- solid_count */
static int audit_solid_counts(const NexusWorld *w, const char *phase)
{
    uint32_t i, bad = 0;
    for (i = 0; i < w->chunk_count; i++) {
        const NwChunk *c = w->chunks[i];
        uint32_t brute = 0, k;
        if (!c) continue;
        for (k = 0; k < NW_CHUNK_VOXELS; k++) {
            uint8_t m = c->vox[k];
            if (m != NW_MAT_EMPTY && m != NW_MAT_WATER && m != NW_MAT_FIRE)
                brute++;
        }
        if (brute != c->solid_count) {
            if (bad < 5)
                printf("     [%s] chunk (%d,%d,%d) solid_count=%u brute=%u\n",
                       phase, c->c[0], c->c[1], c->c[2],
                       c->solid_count, brute);
            bad++;
        }
    }
    return (int)bad;
}

/* ------------------------------------------------------------- worlds */
static NexusWorld *make_fuzz_world(uint32_t seed)
{
    NexusWorldConfig cfg;
    NexusWorld *w = NULL;
    memset(&cfg, 0, sizeof(cfg));
    cfg.abi_version = NEXUS_WORLD_ABI_VERSION;
    cfg.seed = seed;
    cfg.max_entities = 512;
    cfg.max_chunks = 8192;
    cfg.substeps = 2;
    if (nexus_world_create(&cfg, &w) != NW_OK) return NULL;
    return w;
}

static const uint32_t k_block_mats[] = {
    NW_MAT_STONE, NW_MAT_WOOD, NW_MAT_METAL, NW_MAT_LEAF,
    NW_MAT_SNOW, NW_MAT_DOOR, NW_MAT_HAZARD, NW_MAT_WIRE, NW_MAT_SENSOR
};

static void build_fuzz_world(NexusWorld *w)
{
    int32_t qx, qy, qz;
    nw_world_clear_chunks(w);
    for (qy = -1; qy < 3; qy++)
    for (qx = -3; qx < 4; qx++)
    for (qz = -3; qz < 4; qz++) {
        uint32_t kind = lcg_next() % 6u;
        int32_t lx, ly, lz;
        if (kind == 0) continue; /* absent chunk: level-1 jump target */
        for (ly = 0; ly < (int32_t)NW_CHUNK_DIM; ly++)
        for (lz = 0; lz < (int32_t)NW_CHUNK_DIM; lz++)
        for (lx = 0; lx < (int32_t)NW_CHUNK_DIM; lx++) {
            uint32_t mat = NW_MAT_EMPTY;
            uint32_t r = lcg_next() % 100u;
            int32_t x = qx * 16 + lx, y = qy * 16 + ly, z = qz * 16 + lz;
            if (kind == 1) {          /* only non-blocking fluids/fire */
                if (r < 30u) mat = NW_MAT_WATER;
                else if (r < 45u) mat = NW_MAT_FIRE;
            } else if (kind == 2) {   /* sparse */
                if (r < 6u) mat = k_block_mats[lcg_next() % 9u];
            } else if (kind == 3) {   /* dense */
                if (r < 35u) mat = k_block_mats[lcg_next() % 9u];
            } else if (kind == 4) {   /* wall + floor planes inside chunk */
                if (lx == 8 || ly == 0) mat = NW_MAT_STONE;
            } else {                  /* kind 5: lone corner voxels */
                if ((lx == 0 && ly == 0 && lz == 0) ||
                    (lx == 15 && ly == 15 && lz == 15) ||
                    (lx == 15 && ly == 0 && lz == 15))
                    mat = NW_MAT_METAL;
            }
            if (mat != NW_MAT_EMPTY) nw_voxel_set(w, x, y, z, mat);
        }
    }
    /* a long wall crossing many chunk faces at x = 16 (qx 0 -> 1) */
    {
        int32_t y, z;
        for (y = 2; y < 14; y++)
            for (z = -20; z < 20; z++)
                nw_voxel_set(w, 16, y, z, NW_MAT_WOOD);
    }
}

static void spawn_fuzz_entities(NexusWorld *w)
{
    static const float hand_pos[][3] = {
        {16.0f, 8.0f, 16.0f},    /* corner where 8 chunks meet */
        {64.0f, 8.0f, 0.0f},     /* superchunk boundary x=64 */
        {0.0f, 0.0f, 0.0f},      /* giant, spans many chunks */
        {-16.0f, 24.0f, -16.0f},
        {31.7f, 5.3f, -0.2f},    /* tiny, near-boundary */
        {-48.0f, -4.0f, 48.0f}   /* region corner */
    };
    static const float hand_half[][3] = {
        {2.0f, 2.0f, 2.0f}, {3.0f, 3.0f, 3.0f}, {24.0f, 10.0f, 24.0f},
        {1.5f, 4.0f, 1.5f}, {0.3f, 0.3f, 0.3f}, {5.0f, 5.0f, 5.0f}
    };
    int i;
    for (i = 0; i < 6; i++)
        nw_spawn_entity(w, (i % 2) ? NW_ENTITY_COMPOUND : NW_ENTITY_BLOCK,
                        NW_MAT_WOOD, hand_pos[i], hand_half[i]);
    for (i = 0; i < 43; i++) {
        float pos[3], half[3];
        pos[0] = (lcg_unit() * 2.0f - 1.0f) * 56.0f;
        pos[1] = lcg_unit() * 48.0f - 4.0f;
        pos[2] = (lcg_unit() * 2.0f - 1.0f) * 56.0f;
        half[0] = 0.3f + lcg_unit() * 3.2f;
        half[1] = 0.3f + lcg_unit() * 3.2f;
        half[2] = 0.3f + lcg_unit() * 3.2f;
        nw_spawn_entity(w, (uint32_t)(1u + lcg_next() % 3u),
                        k_block_mats[lcg_next() % 9u], pos, half);
    }
}

/* ---------------------------------------------------------------- main */
int main(void)
{
    NexusWorld *w = make_fuzz_world(42);
    NexusWorld *w2 = NULL, *fork = NULL;
    uint32_t mismatches = 0, tie_flips = 0, nvox = 0, nent = 0, nmiss = 0;
    float max_dt_vox = 0.0f, max_dt_ent = 0.0f;
    uint32_t ray_i;
    const uint32_t n_rays = 20000;
    static const float special_dirs[][3] = {
        {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0},
        {0,0,1}, {0,0,-1}, {0.70710678f,0.70710678f,0},
        {0.57735027f,0.57735027f,0.57735027f}
    };
    static const float dists[] = {3.0f, 8.0f, 16.0f, 32.0f, 64.0f, 160.0f};

    printf("test_ray_fuzz -- differential DDA vs two-level jump DDA\n");
    CHECK(w != NULL, "create fuzz world");
    if (!w) return 1;
    build_fuzz_world(w);
    spawn_fuzz_entities(w);
    CHECK(audit_solid_counts(w, "sculpt") == 0,
          "solid_count brute-force audit after voxel sculpt");
    printf("     fuzz world: %u chunks, %u entities\n",
           w->chunk_count, w->entity_count);

    for (ray_i = 0; ray_i < n_rays; ray_i++) {
        float o[3], d[3];
        float max_dist = dists[(ray_i / 1000u) % 6u];
        int fan = ((ray_i / 1000u) % 2u) == 0u;
        float et = -1.0f;
        int32_t emat = 0, eidx = -2;
        float en[3] = {0,0,0};
        uint32_t eid = 0;
        int ehit;
        RefHit r;
        if ((ray_i % 1000u) == 0u && fan) nw_raycast_fan_begin(w);
        /* origin */
        o[0] = (lcg_unit() * 2.0f - 1.0f) * 64.0f;
        o[1] = lcg_unit() * 56.0f - 8.0f;
        o[2] = (lcg_unit() * 2.0f - 1.0f) * 64.0f;
        /* direction */
        {
            uint32_t bucket = lcg_next() % 100u;
            if (ray_i % 997u == 0u) {
                const float *sd = special_dirs[(ray_i / 997u) % 8u];
                d[0] = sd[0]; d[1] = sd[1]; d[2] = sd[2];
                o[0] = (float)ref_floor(o[0]) + 0.5f;
                o[1] = (float)ref_floor(o[1]) + 0.5f;
                o[2] = (float)ref_floor(o[2]) + 0.5f;
            } else if (bucket < 10u) {
                int ax = (int)(lcg_next() % 3u);
                d[0] = d[1] = d[2] = 0.0f;
                d[ax] = (lcg_next() & 1u) ? 1.0f : -1.0f;
            } else if (bucket < 20u) {
                int ax = (int)(lcg_next() % 3u);
                float len;
                do {
                    d[0] = lcg_unit() * 2.0f - 1.0f;
                    d[1] = lcg_unit() * 2.0f - 1.0f;
                    d[2] = lcg_unit() * 2.0f - 1.0f;
                } while ((len = sqrtf(d[0]*d[0] + d[1]*d[1] + d[2]*d[2])) < 1e-3f);
                d[ax] = 0.0f;
                len = sqrtf(d[0]*d[0] + d[1]*d[1] + d[2]*d[2]);
                if (len < 1e-6f) { d[0] = 1.0f; d[1] = 0.0f; d[2] = 0.0f; }
                else { d[0] /= len; d[1] /= len; d[2] /= len; }
            } else {
                float len;
                do {
                    d[0] = lcg_unit() * 2.0f - 1.0f;
                    d[1] = lcg_unit() * 2.0f - 1.0f;
                    d[2] = lcg_unit() * 2.0f - 1.0f;
                } while ((len = sqrtf(d[0]*d[0] + d[1]*d[1] + d[2]*d[2])) < 1e-3f);
                d[0] /= len; d[1] /= len; d[2] /= len;
            }
        }
        ehit = nw_raycast(w, o, d, max_dist, &et, &emat, en, &eid, &eidx);
        r = ref_raycast(w, o, d, max_dist);
        if ((ray_i % 1000u) == 999u && fan) nw_raycast_fan_end(w);
        /* compare: exact identity within a kind; cross-kind only
         * fails outside the epsilon tie band (see header). */
        {
            int hard = 0;
            float dt = fabsf(et - r.t);
            float vox_tol = 2e-4f + 1e-6f * r.t;
            float ent_tol = 1e-5f + 1e-7f * r.t;
            if (ehit != r.hit) {
                hard = 1;
            } else if (ehit) {
                int eng_ent = (eidx >= 0), ref_ent = (r.eidx >= 0);
                if (eng_ent != ref_ent) {
                    if (dt <= vox_tol) tie_flips++;
                    else hard = 1;
                } else if (eng_ent) {
                    nent++;
                    if (dt > max_dt_ent) max_dt_ent = dt;
                    if (eid != r.eid || emat != r.mat ||
                        en[0] != r.n[0] || en[1] != r.n[1] || en[2] != r.n[2] ||
                        dt > ent_tol)
                        hard = 1;
                } else {
                    nvox++;
                    if (dt > max_dt_vox) max_dt_vox = dt;
                    if (emat != r.mat ||
                        en[0] != r.n[0] || en[1] != r.n[1] || en[2] != r.n[2] ||
                        dt > vox_tol)
                        hard = 1;
                }
            } else {
                nmiss++;
            }
            if (hard) {
                mismatches++;
                if (mismatches <= 8u)
                    printf("     MISMATCH ray %u o=(%.4f,%.4f,%.4f) d=(%.4f,%.4f,%.4f) max=%.1f fan=%d\n"
                           "       engine hit=%d t=%.6f mat=%d eid=%u eidx=%d n=(%.1f,%.1f,%.1f)\n"
                           "       ref    hit=%d t=%.6f mat=%d eid=%u eidx=%d n=(%.1f,%.1f,%.1f)\n",
                           ray_i, o[0], o[1], o[2], d[0], d[1], d[2], max_dist, fan,
                           ehit, et, emat, eid, eidx, en[0], en[1], en[2],
                           r.hit, r.t, r.mat, r.eid, r.eidx, r.n[0], r.n[1], r.n[2]);
            }
        }
    }
    printf("     rays=%u voxel=%u entity=%u miss=%u tie_flips=%u max|dt| vox=%.3e ent=%.3e\n",
           n_rays, nvox, nent, nmiss, tie_flips, max_dt_vox, max_dt_ent);
    CHECK(mismatches == 0, "differential ray fuzz: engine == reference DDA");
    CHECK(tie_flips < 100u, "epsilon tie flips are rare (no systematic bias)");
    CHECK(nvox > 1000u && nent > 500u && nmiss > 1000u,
          "fuzz coverage spans voxel/entity/miss outcomes");

    /* ---- solid_count audits across mutation classes ---- */
    {
        NexusWorld *wt = make_fuzz_world(99);
        uint32_t t;
        CHECK(wt != NULL, "create tool-path world");
        if (wt) {
            nexus_world_reset(wt, 99, NW_OBS_FLAG_OCC_ONLY, NULL);
            for (t = 0; t < 220; t++) {
                NexusAction a;
                memset(&a, 0, sizeof(a));
                a.agent_id = 0;
                if (t == 30) { a.tool_op = NW_TOOL_SPAWN_BLOCK; a.tool_param[3] = 2.0f; }
                if (t == 60) { a.tool_op = NW_TOOL_SCULPT_VOXEL;
                               a.tool_param[0] = 2.0f; a.tool_param[1] = 1.0f; a.tool_param[3] = 1.0f; }
                if (t == 90) { a.tool_op = NW_TOOL_SCULPT_VOXEL;
                               a.tool_param[0] = 1.0f; a.tool_param[1] = 0.0f; a.tool_param[2] = 1.0f; a.tool_param[3] = 1.0f; }
                if (t == 200) { a.tool_op = NW_TOOL_WELD_MERGE; }
                nexus_world_step(wt, &a, 1, NW_OBS_FLAG_OCC_ONLY, NULL);
                if (t == 60 || t == 90)
                    CHECK(audit_solid_counts(wt, "tool-sculpt") == 0,
                          "solid_count audit after public sculpt tool");
                if (t == 200)
                    CHECK(audit_solid_counts(wt, "weld") == 0,
                          "solid_count audit after weld tool");
            }
            nexus_world_destroy(wt);
        }
    }
    {
        size_t hs = nexus_world_hot_state_size(w);
        uint8_t *blob = (uint8_t *)malloc(hs);
        CHECK(blob != NULL && nexus_world_save_hot_state(w, blob, hs) == NW_OK,
              "save fuzz world hot state");
        w2 = make_fuzz_world(4242);
        CHECK(w2 != NULL && nexus_world_load_hot_state(w2, blob, hs) == NW_OK,
              "load fuzz world hot state");
        if (w2) {
            CHECK(nexus_world_state_hash(w2) == nexus_world_state_hash(w),
                  "hot-loaded fuzz world hash matches");
            CHECK(audit_solid_counts(w2, "load") == 0,
                  "solid_count audit after hot-state load");
        }
        free(blob);
    }
    {
        int i;
        CHECK(nexus_world_fork(w, &fork) == NW_OK && fork != NULL, "fork fuzz world");
        if (fork) {
            for (i = 0; i < 200; i++) {
                int32_t x = lcg_range(-48, 64), y = lcg_range(-8, 48), z = lcg_range(-48, 64);
                uint32_t m = (lcg_next() % 4u == 0u)
                    ? NW_MAT_EMPTY : k_block_mats[lcg_next() % 9u];
                nw_voxel_set(fork, x, y, z, m);
            }
            CHECK(audit_solid_counts(fork, "fork-sculpt") == 0,
                  "solid_count audit in fork after sculpt");
            CHECK(nexus_world_sync_dirty_chunks(w, fork) == NW_OK,
                  "sync fork chunks into trunk");
            CHECK(audit_solid_counts(w, "sync") == 0,
                  "solid_count audit in trunk after sync");
            nexus_world_destroy(fork);
        }
    }

    if (w2) nexus_world_destroy(w2);
    nexus_world_destroy(w);
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
