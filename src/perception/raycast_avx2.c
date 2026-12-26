/*
 * raycast_avx2.c -- egocentric ray queries against voxels (Amanatides &
 * Woo DDA) and entity AABBs (slab test).
 *
 * The entity slab sweep runs an 8-wide packet: entities are tested eight
 * at a time with AVX2 intrinsics when the translation unit is compiled
 * with __AVX2__ (the shipped build flags enable it on x86_64); a scalar
 * path with identical semantics is used everywhere else. Voxel DDA is
 * inherently divergent per ray and stays scalar, but walks the sparse
 * chunk hash directly with two-level empty-space skipping (v3.3.1):
 * empty 16^3 chunks -- and, during an obs fan, whole empty 64^3
 * superchunks -- are jumped to their exit faces in a single DDA
 * advance. Voxels run first and bound the entity sweep (ties to the
 * entity, as before); a bounding-sphere broadphase prunes entities
 * before the AABB packet. Phase timing (sampled 1/64 rays) feeds
 * NexusPerfStats ray_*_cycles.
 */
#include "../internal.h"

#if defined(__AVX2__)
#include <immintrin.h>
#define NW_HAVE_AVX2 1
#endif

static int floori(float v)
{
    int i = (int)v;
    if ((float)i > v) i--;
    return i;
}

/* Slab intersection. Returns t (>=0) or -1 for miss; normal axis via out. */
static float slab(const float o[3], const float d[3],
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

#ifdef NW_HAVE_AVX2
/* Test 8 entities at once. mins/maxs are transposed scratch [3][8].
 * Returns the smallest valid t among the lane set, or +inf if none. */
static float packet8(const float o[3], const float d[3],
                     const float mnx[8], const float mny[8], const float mnz[8],
                     const float mxx[8], const float mxy[8], const float mxz[8],
                     int *best_lane)
{
    __m256 omin = _mm256_set1_ps(0.0f);
    __m256 dir = _mm256_setr_ps(d[0], d[0], d[0], d[0], d[0], d[0], d[0], d[0]);
    __m256 tminv = _mm256_set1_ps(-1e30f);
    __m256 tmaxv = _mm256_set1_ps(1e30f);
    __m256 neginf = _mm256_set1_ps(-1e30f);
    float ts[8];
    float best = 1e30f;
    int lane_best = -1, i;
    const float *mns[3] = {mnx, mny, mnz};
    const float *mxs[3] = {mxx, mxy, mxz};
    (void)omin; (void)neginf;
    for (i = 0; i < 3; i++) {
        __m256 dd = _mm256_set1_ps(d[i]);
        __m256 oo = _mm256_set1_ps(o[i]);
        __m256 inv = _mm256_div_ps(_mm256_set1_ps(1.0f), dd);
        __m256 mn = _mm256_loadu_ps(mns[i]);
        __m256 mx = _mm256_loadu_ps(mxs[i]);
        __m256 t0 = _mm256_mul_ps(_mm256_sub_ps(mn, oo), inv);
        __m256 t1 = _mm256_mul_ps(_mm256_sub_ps(mx, oo), inv);
        __m256 lo = _mm256_min_ps(t0, t1);
        __m256 hi = _mm256_max_ps(t0, t1);
        tminv = _mm256_max_ps(tminv, lo);
        tmaxv = _mm256_min_ps(tmaxv, hi);
    }
    _mm256_storeu_ps(ts, tminv);
    {
        __m256 tmaxs = tmaxv;
        float tmax_arr[8];
        _mm256_storeu_ps(tmax_arr, tmaxs);
        for (i = 0; i < 8; i++) {
            float t0 = ts[i], t1 = tmax_arr[i], t;
            if (t1 < t0 || t1 < 0.0f) continue;
            t = t0 >= 0.0f ? t0 : t1;
            if (t < best) { best = t; lane_best = i; }
        }
    }
    (void)dir;
    if (best_lane) *best_lane = lane_best;
    return best;
}
#endif

/* ------------------------------------------------- two-level skipping */
/* Level 1: an absent chunk, or one whose solid_count is 0 (only
 * EMPTY/WATER/FIRE voxels -- none can stop a ray), is jumped in one
 * step to its exit face. Level 2: the fan table (nw_raycast_fan_begin)
 * marks 64^3 superchunks holding no solid chunk at all; those are
 * jumped whole. Jumps recompute the DDA state from the ray equation at
 * the exit parameter (nudged one epsilon past the face) and refuse --
 * falling back to plain voxel stepping -- whenever the recomputed cell
 * would not leave the current block, so progress is always guaranteed
 * and thin geometry at block faces is still hit-tested on entry. */

static int32_t chunk_coord(int32_t v)
{
    return (v >= 0) ? (v >> 4) : -(((-v) + 15) >> 4);
}

static int32_t super_coord(int32_t q)
{
    return (q >= 0) ? (q >> 2) : -(((-q) + 3) >> 2);
}

static uint32_t sc_hash(const int32_t k[3])
{
    uint32_t h = (uint32_t)k[0] * 73856093u;
    h ^= (uint32_t)k[1] * 19349663u;
    h ^= (uint32_t)k[2] * 83492791u;
    h ^= h >> 16;
    return h;
}

/* 1 if the superchunk may contain a blocking voxel (table hit), 0 if
 * it is certainly empty. Unknown (no table) counts as "may block". */
static int sc_contains(const NexusWorld *w, int32_t sx, int32_t sy, int32_t sz)
{
    uint32_t h;
    int32_t key[3];
    if (!w->sc_active || !w->sc_tab || w->sc_cap == 0) return 1;
    key[0] = sx; key[1] = sy; key[2] = sz;
    h = sc_hash(key) & (w->sc_cap - 1u);
    while (w->sc_tab[h].refs) {
        if (w->sc_tab[h].c[0] == sx && w->sc_tab[h].c[1] == sy &&
            w->sc_tab[h].c[2] == sz)
            return 1;
        h = (h + 1u) & (w->sc_cap - 1u);
    }
    return 0;
}

void nw_raycast_fan_begin(NexusWorld *w)
{
    uint32_t cap = 64, i, need;
    if (!w) return;
    w->sc_active = 0;
    if (w->chunk_count > 4096) return; /* huge worlds: level-1 only */
    need = w->chunk_count * 2u + 16u;
    while (cap < need) cap <<= 1;
    if (cap != w->sc_cap) {
        NwScEntry *nt = (NwScEntry *)realloc(w->sc_tab, (size_t)cap * sizeof(NwScEntry));
        if (!nt) return;
        w->sc_tab = nt;
        w->sc_cap = cap;
    }
    memset(w->sc_tab, 0, (size_t)w->sc_cap * sizeof(NwScEntry));
    for (i = 0; i < w->chunk_count; i++) {
        const NwChunk *c = w->chunks[i];
        int32_t key[3];
        uint32_t h;
        if (!c || c->solid_count == 0) continue;
        key[0] = super_coord(c->c[0]);
        key[1] = super_coord(c->c[1]);
        key[2] = super_coord(c->c[2]);
        h = sc_hash(key) & (w->sc_cap - 1u);
        while (w->sc_tab[h].refs) {
            if (w->sc_tab[h].c[0] == key[0] && w->sc_tab[h].c[1] == key[1] &&
                w->sc_tab[h].c[2] == key[2]) break;
            h = (h + 1u) & (w->sc_cap - 1u);
        }
        if (!w->sc_tab[h].refs) {
            w->sc_tab[h].c[0] = key[0];
            w->sc_tab[h].c[1] = key[1];
            w->sc_tab[h].c[2] = key[2];
        }
        w->sc_tab[h].refs++;
    }
    w->sc_active = 1;
}

void nw_raycast_fan_end(NexusWorld *w)
{
    if (w) w->sc_active = 0;
}

/* Advance the DDA state past the exit face of the current BxBxB block.
 * Returns 1 on a committed jump, 0 when refusing (caller single-steps),
 * -1 when the rest of the block lies beyond max_dist (caller misses). */
static int ray_jump(const float o[3], const float d[3],
                    int32_t *cx, int32_t *cy, int32_t *cz, float *t,
                    float *tmx, float *tmy, float *tmz,
                    float tdx, float tdy, float tdz,
                    int sx, int sy, int sz,
                    int32_t bx, int32_t by, int32_t bz, int B,
                    float max_dist, int *axis)
{
    int32_t rx = (sx > 0) ? (bx + B - 1 - *cx) : (*cx - bx);
    int32_t ry = (sy > 0) ? (by + B - 1 - *cy) : (*cy - by);
    int32_t rz = (sz > 0) ? (bz + B - 1 - *cz) : (*cz - bz);
    float ex = (tdx >= 1e29f) ? 1e30f : *tmx + (float)rx * tdx;
    float ey = (tdy >= 1e29f) ? 1e30f : *tmy + (float)ry * tdy;
    float ez = (tdz >= 1e29f) ? 1e30f : *tmz + (float)rz * tdz;
    float te = ex;
    int ax = 0;
    int32_t steps;
    float tj, px, py, pz;
    int32_t ncx, ncy, ncz;
    if (ey < te) { te = ey; ax = 1; }
    if (ez < te) { te = ez; ax = 2; }
    if (!(te > *t) || te > 1e29f) return 0;   /* no progress to be made */
    if (te > max_dist) return -1;             /* empty to beyond reach */
    steps = (ax == 0) ? rx : (ax == 1) ? ry : rz;
    if (steps < 2) return 0;                  /* not worth the recompute */
    tj = te + te * 1e-7f + 1e-7f; /* nudge just past the face */
    if (tj > max_dist) tj = max_dist;
    ncx = floori(o[0] + d[0] * tj);
    ncy = floori(o[1] + d[1] * tj);
    ncz = floori(o[2] + d[2] * tj);
    if (B == 64) {
        if (super_coord(chunk_coord(ncx)) == super_coord(chunk_coord(*cx)) &&
            super_coord(chunk_coord(ncy)) == super_coord(chunk_coord(*cy)) &&
            super_coord(chunk_coord(ncz)) == super_coord(chunk_coord(*cz)))
            return 0;                          /* still inside: refuse */
    } else {
        if (chunk_coord(ncx) == chunk_coord(*cx) &&
            chunk_coord(ncy) == chunk_coord(*cy) &&
            chunk_coord(ncz) == chunk_coord(*cz))
            return 0;                          /* still inside: refuse */
    }
    px = o[0] + d[0] * tj;
    py = o[1] + d[1] * tj;
    pz = o[2] + d[2] * tj;
    *tmx = (tdx >= 1e29f) ? 1e30f
        : tj + ((sx > 0) ? ((float)(ncx + 1) - px) : (px - (float)ncx)) * tdx;
    *tmy = (tdy >= 1e29f) ? 1e30f
        : tj + ((sy > 0) ? ((float)(ncy + 1) - py) : (py - (float)ncy)) * tdy;
    *tmz = (tdz >= 1e29f) ? 1e30f
        : tj + ((sz > 0) ? ((float)(ncz + 1) - pz) : (pz - (float)ncz)) * tdz;
    *cx = ncx; *cy = ncy; *cz = ncz;
    *t = tj;
    if (axis) *axis = ax;
    return 1;
}

/* --------------------------------------------------------- entity sweep */
/* Voxels-first bound (`limit`, tie to the entity) plus a bounding-
 * sphere broadphase per entity: rejects everything behind the ray,
 * beyond limit+radius, or outside the ray cone before any AABB work.
 * Survivors stream through the AVX2 8-wide packet (or scalar slabs). */

#ifdef NW_HAVE_AVX2
static void ent_flush(NexusWorld *w, const float o[3], const float d[3],
                      const float mnx[8], const float mny[8], const float mnz[8],
                      const float mxx[8], const float mxy[8], const float mxz[8],
                      const uint32_t idxs[8], int tie_ok,
                      float *best, uint32_t *best_id, int *best_mat,
                      int *best_axis, int *best_sign, int32_t *best_idx)
{
    int lane = -1;
    float t = packet8(o, d, mnx, mny, mnz, mxx, mxy, mxz, &lane);
    if (lane >= 0 && t >= 0.0f &&
        (t < *best || (tie_ok && t == *best && *best_id == 0))) {
        const NwEntity *e = &w->entities[idxs[lane]];
        float mn[3], mx[3];
        int ax = 0;
        float tt;
        mn[0] = e->pos[0] - e->half[0]; mx[0] = e->pos[0] + e->half[0];
        mn[1] = e->pos[1] - e->half[1]; mx[1] = e->pos[1] + e->half[1];
        mn[2] = e->pos[2] - e->half[2]; mx[2] = e->pos[2] + e->half[2];
        tt = slab(o, d, mn, mx, &ax);
        if (tt >= 0.0f) {
            *best = tt; *best_id = e->id; *best_mat = (int)e->material;
            *best_axis = ax; *best_sign = d[ax] > 0.0f ? -1 : 1;
            *best_idx = (int32_t)idxs[lane];
        }
    }
}
#endif

/* Bounding-sphere broadphase test for one entity against the ray and
 * the current acceptance bound. Conservative: never rejects a hit. */
static int ent_broadphase(const NwEntity *e, const float o[3],
                          const float d[3], float bound)
{
    float rx = e->pos[0] - o[0], ry = e->pos[1] - o[1], rz = e->pos[2] - o[2];
    float r2 = e->half[0] * e->half[0] + e->half[1] * e->half[1] +
               e->half[2] * e->half[2];
    float rr = sqrtf(r2);
    float along = rx * d[0] + ry * d[1] + rz * d[2];
    float perp2;
    if (along < -rr || along > bound + rr) return 0;
    perp2 = rx * rx + ry * ry + rz * rz - along * along;
    return perp2 <= r2;
}

static float ray_entities(NexusWorld *w, const float o[3], const float d[3],
                          float limit, int tie_ok, uint32_t *out_id,
                          int *out_mat, float out_n[3], int32_t *out_idx)
{
    float best = limit;
    uint32_t best_id = 0;
    int best_mat = 0, best_axis = -1, best_sign = 0;
    int32_t best_idx = -1;
    uint32_t i;
#ifdef NW_HAVE_AVX2
    float mnx[8], mny[8], mnz[8], mxx[8], mxy[8], mxz[8];
    uint32_t idxs[8];
    int fill = 0;
    for (i = 1; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        if (!ent_broadphase(e, o, d, best)) continue;
        mnx[fill] = e->pos[0] - e->half[0]; mxx[fill] = e->pos[0] + e->half[0];
        mny[fill] = e->pos[1] - e->half[1]; mxy[fill] = e->pos[1] + e->half[1];
        mnz[fill] = e->pos[2] - e->half[2]; mxz[fill] = e->pos[2] + e->half[2];
        idxs[fill] = i;
        fill++;
        if (fill == 8) {
            ent_flush(w, o, d, mnx, mny, mnz, mxx, mxy, mxz, idxs, tie_ok,
                      &best, &best_id, &best_mat, &best_axis, &best_sign, &best_idx);
            fill = 0;
        }
    }
    if (fill) {
        int k;
        for (k = fill; k < 8; k++) {
            mnx[k] = 1e9f; mny[k] = 1e9f; mnz[k] = 1e9f;
            mxx[k] = -1e9f; mxy[k] = -1e9f; mxz[k] = -1e9f;
        }
        ent_flush(w, o, d, mnx, mny, mnz, mxx, mxy, mxz, idxs, tie_ok,
                  &best, &best_id, &best_mat, &best_axis, &best_sign, &best_idx);
    }
#else
    for (i = 1; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        float mn[3], mx[3];
        int ax = 0;
        float t;
        if (!ent_broadphase(e, o, d, best)) continue;
        mn[0] = e->pos[0] - e->half[0]; mx[0] = e->pos[0] + e->half[0];
        mn[1] = e->pos[1] - e->half[1]; mx[1] = e->pos[1] + e->half[1];
        mn[2] = e->pos[2] - e->half[2]; mx[2] = e->pos[2] + e->half[2];
        t = slab(o, d, mn, mx, &ax);
        if (t >= 0.0f && (t < best || (tie_ok && t == best && best_id == 0))) {
            best = t; best_id = e->id; best_mat = (int)e->material;
            best_axis = ax; best_sign = d[ax] > 0.0f ? -1 : 1;
            best_idx = (int32_t)i;
        }
    }
#endif
    if (best_id != 0) {
        if (best_axis >= 0) {
            out_n[0] = out_n[1] = out_n[2] = 0.0f;
            out_n[best_axis] = (float)best_sign;
        }
        if (out_id) *out_id = best_id;
        if (out_mat) *out_mat = best_mat;
        if (out_idx) *out_idx = best_idx;
        return best;
    }
    if (out_idx) *out_idx = -1;
    return -1.0f;
}

static float ray_voxels(NexusWorld *w, const float o[3], const float d[3],
                        float max_dist, int *out_mat, float out_n[3])
{
    int32_t cx = floori(o[0]), cy = floori(o[1]), cz = floori(o[2]);
    int32_t sx = d[0] > 0 ? 1 : -1, sy = d[1] > 0 ? 1 : -1, sz = d[2] > 0 ? 1 : -1;
    float tdx = fabsf(d[0]) > 1e-12f ? fabsf(1.0f / d[0]) : 1e30f;
    float tdy = fabsf(d[1]) > 1e-12f ? fabsf(1.0f / d[1]) : 1e30f;
    float tdz = fabsf(d[2]) > 1e-12f ? fabsf(1.0f / d[2]) : 1e30f;
    float tmx = d[0] > 0 ? ((float)(cx + 1) - o[0]) * tdx
                         : (o[0] - (float)cx) * tdx;
    float tmy = d[1] > 0 ? ((float)(cy + 1) - o[1]) * tdy
                         : (o[1] - (float)cy) * tdy;
    float tmz = d[2] > 0 ? ((float)(cz + 1) - o[2]) * tdz
                         : (o[2] - (float)cz) * tdz;
    float t = 0.0f;
    int axis = -1;
    /* one-chunk lookup cache: DDA steps usually stay in one chunk */
    NwChunk *cache = NULL;
    int32_t ccx = 0, ccy = 0, ccz = 0;
    if (fabsf(d[0]) <= 1e-12f) tmx = 1e30f;
    if (fabsf(d[1]) <= 1e-12f) tmy = 1e30f;
    if (fabsf(d[2]) <= 1e-12f) tmz = 1e30f;
    for (;;) {
        int mat = 0;
        int32_t qx = chunk_coord(cx), qy = chunk_coord(cy), qz = chunk_coord(cz);
        if (!cache || qx != ccx || qy != ccy || qz != ccz) {
            uint64_t lk0 = w->rc_sampling ? nw_now_cycles() : 0;
            cache = nw_chunk_find(w, qx, qy, qz);
            if (w->rc_sampling)
                w->perf_rc_lookup_cycles += nw_now_cycles() - lk0;
            ccx = qx; ccy = qy; ccz = qz;
        }
        if (!cache || cache->solid_count == 0) {
            /* empty chunk: jump to its boundary (level 1), or across
             * the whole 64^3 superchunk when the fan table marks it
             * empty too (level 2) */
            int B = 16;
            int32_t bx = qx * 16, by = qy * 16, bz = qz * 16;
            int jr;
            if (w->sc_active &&
                !sc_contains(w, super_coord(qx), super_coord(qy), super_coord(qz))) {
                B = 64;
                bx = super_coord(qx) * 64;
                by = super_coord(qy) * 64;
                bz = super_coord(qz) * 64;
            }
            jr = ray_jump(o, d, &cx, &cy, &cz, &t, &tmx, &tmy, &tmz,
                          tdx, tdy, tdz, sx, sy, sz, bx, by, bz, B,
                          max_dist, &axis);
            if (jr > 0) continue;
            if (jr < 0) return -1.0f;
            /* refused: fall through to the regular single step below */
        }
        if (cache) {
            int lx = cx - qx * 16, ly = cy - qy * 16, lz = cz - qz * 16;
            mat = cache->vox[lx + 16 * lz + 256 * ly];
        }
        if (mat != NW_MAT_EMPTY && t > 0.0f &&
            nw_voxel_solid(w, cx, cy, cz)) { /* door-aware (signal nets) */
            if (out_mat) *out_mat = mat;
            out_n[0] = out_n[1] = out_n[2] = 0.0f;
            if (axis >= 0) out_n[axis] = axis == 0 ? -(float)sx : axis == 1 ? -(float)sy : -(float)sz;
            return t;
        }
        if (tmx <= tmy && tmx <= tmz) {
            t = tmx; tmx += tdx; cx += sx; axis = 0;
        } else if (tmy <= tmz) {
            t = tmy; tmy += tdy; cy += sy; axis = 1;
        } else {
            t = tmz; tmz += tdz; cz += sz; axis = 2;
        }
        if (t > max_dist || t > 1e29f) return -1.0f;
    }
}

/* Voxels first, then entities bounded by the voxel hit: the sweep
 * prunes everything at/behind the voxel surface (ties still go to the
 * entity, matching the historical entities-first semantics bit-for-bit
 * on the compared outputs). */
int nw_raycast(NexusWorld *w, const float origin[3], const float dir[3],
               float max_dist, float *out_t, int32_t *out_mat,
               float out_normal[3], uint32_t *out_entity_id,
               int32_t *out_entity_index)
{
    float ne[3] = {0, 0, 0}, nv[3] = {0, 0, 0};
    uint32_t eid = 0;
    int emat = 0, vmat = 0;
    int32_t eidx = -1;
    uint64_t rc0 = 0, rc1 = 0, rc2 = 0;
    float tv, te, limit;
    if (w) {
        w->perf_raycasts++; /* v3.1 diagnostics */
        w->rc_sampling = ((w->perf_raycasts & 63u) == 0); /* 1/64 sampled timing */
    }
    if (w && w->rc_sampling) rc0 = nw_now_cycles();
    tv = ray_voxels(w, origin, dir, max_dist, &vmat, nv);
    if (w && w->rc_sampling) rc1 = nw_now_cycles();
    limit = (tv >= 0.0f) ? tv : max_dist;
    te = ray_entities(w, origin, dir, limit, tv >= 0.0f, &eid, &emat, ne, &eidx);
    if (w && w->rc_sampling) {
        rc2 = nw_now_cycles();
        w->perf_rc_vox_cycles += rc1 - rc0;
        w->perf_rc_ent_cycles += rc2 - rc1;
    }
    if (te >= 0.0f) {
        if (out_t) *out_t = te;
        if (out_mat) *out_mat = emat;
        if (out_normal) { out_normal[0] = ne[0]; out_normal[1] = ne[1]; out_normal[2] = ne[2]; }
        if (out_entity_id) *out_entity_id = eid;
        if (out_entity_index) *out_entity_index = eidx;
        return 1;
    }
    if (tv >= 0.0f) {
        if (out_t) *out_t = tv;
        if (out_mat) *out_mat = vmat;
        if (out_normal) { out_normal[0] = nv[0]; out_normal[1] = nv[1]; out_normal[2] = nv[2]; }
        if (out_entity_id) *out_entity_id = 0;
        if (out_entity_index) *out_entity_index = -1;
        return 1;
    }
    if (out_t) *out_t = max_dist;
    if (out_mat) *out_mat = 0;
    if (out_entity_id) *out_entity_id = 0;
    if (out_entity_index) *out_entity_index = -1;
    return 0;
}
