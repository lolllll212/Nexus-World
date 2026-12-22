/*
 * raycast_avx2.c -- egocentric ray queries against voxels (Amanatides &
 * Woo DDA) and entity AABBs (slab test).
 *
 * The entity slab sweep runs an 8-wide packet: entities are tested eight
 * at a time with AVX2 intrinsics when the translation unit is compiled
 * with __AVX2__ (the shipped build flags enable it on x86_64); a scalar
 * path with identical semantics is used everywhere else. Voxel DDA is
 * inherently divergent per ray and stays scalar, but it walks the sparse
 * chunk hash directly, so cost is proportional to ray length, not world
 * size.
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

static float ray_entities(NexusWorld *w, const float o[3], const float d[3],
                          float max_dist, uint32_t *out_id, int *out_mat,
                          float out_n[3])
{
    float best = max_dist;
    uint32_t best_id = 0;
    int best_mat = 0, best_axis = -1, best_sign = 0;
    uint32_t i;
#ifdef NW_HAVE_AVX2
    /* 8-ray-packet entity sweep (8 entities per packet along one ray). */
    for (i = 1; i < w->entity_count; i += 8) {
        float mnx[8], mny[8], mnz[8], mxx[8], mxy[8], mxz[8];
        uint32_t idxs[8];
        int lane = -1, k;
        float t;
        for (k = 0; k < 8; k++) {
            uint32_t ei = i + (uint32_t)k;
            idxs[k] = ei;
            if (ei < w->entity_count) {
                const NwEntity *e = &w->entities[ei];
                mnx[k] = e->pos[0] - e->half[0]; mxx[k] = e->pos[0] + e->half[0];
                mny[k] = e->pos[1] - e->half[1]; mxy[k] = e->pos[1] + e->half[1];
                mnz[k] = e->pos[2] - e->half[2]; mxz[k] = e->pos[2] + e->half[2];
            } else {
                mnx[k] = 1e9f; mny[k] = 1e9f; mnz[k] = 1e9f;
                mxx[k] = -1e9f; mxy[k] = -1e9f; mxz[k] = -1e9f;
            }
        }
        t = packet8(o, d, mnx, mny, mnz, mxx, mxy, mxz, &lane);
        if (lane >= 0 && t >= 0.0f && t < best) {
            const NwEntity *e = &w->entities[idxs[lane]];
            float mn[3], mx[3];
            int ax = 0;
            float tt;
            mn[0] = e->pos[0]-e->half[0]; mx[0] = e->pos[0]+e->half[0];
            mn[1] = e->pos[1]-e->half[1]; mx[1] = e->pos[1]+e->half[1];
            mn[2] = e->pos[2]-e->half[2]; mx[2] = e->pos[2]+e->half[2];
            tt = slab(o, d, mn, mx, &ax);
            if (tt >= 0.0f) {
                best = tt; best_id = e->id; best_mat = (int)e->material;
                best_axis = ax; best_sign = d[ax] > 0.0f ? -1 : 1;
            }
        }
    }
#else
    for (i = 1; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        float mn[3], mx[3];
        int ax = 0;
        float t;
        mn[0] = e->pos[0]-e->half[0]; mx[0] = e->pos[0]+e->half[0];
        mn[1] = e->pos[1]-e->half[1]; mx[1] = e->pos[1]+e->half[1];
        mn[2] = e->pos[2]-e->half[2]; mx[2] = e->pos[2]+e->half[2];
        t = slab(o, d, mn, mx, &ax);
        if (t >= 0.0f && t < best) {
            best = t; best_id = e->id; best_mat = (int)e->material;
            best_axis = ax; best_sign = d[ax] > 0.0f ? -1 : 1;
        }
    }
#endif
    if (best_id != 0 || best < max_dist) {
        if (best_axis >= 0) {
            out_n[0] = out_n[1] = out_n[2] = 0.0f;
            out_n[best_axis] = (float)best_sign;
        }
        if (out_id) *out_id = best_id;
        if (out_mat) *out_mat = best_mat;
        return best_id != 0 ? best : -1.0f;
    }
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
        int32_t qx = (cx >= 0) ? (cx >> 4) : -(((-cx) + 15) >> 4);
        int32_t qy = (cy >= 0) ? (cy >> 4) : -(((-cy) + 15) >> 4);
        int32_t qz = (cz >= 0) ? (cz >> 4) : -(((-cz) + 15) >> 4);
        if (!cache || qx != ccx || qy != ccy || qz != ccz) {
            cache = nw_chunk_find(w, qx, qy, qz);
            ccx = qx; ccy = qy; ccz = qz;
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

int nw_raycast(NexusWorld *w, const float origin[3], const float dir[3],
               float max_dist, float *out_t, int32_t *out_mat,
               float out_normal[3], uint32_t *out_entity_id)
{
    float ne[3] = {0, 0, 0}, nv[3] = {0, 0, 0};
    if (w) w->perf_raycasts++; /* v3.1 diagnostics */
    uint32_t eid = 0;
    int emat = 0, vmat = 0;
    float te = ray_entities(w, origin, dir, max_dist, &eid, &emat, ne);
    float tv = ray_voxels(w, origin, dir, max_dist, &vmat, nv);
    if (te >= 0.0f && (tv < 0.0f || te <= tv)) {
        if (out_t) *out_t = te;
        if (out_mat) *out_mat = emat;
        if (out_normal) { out_normal[0] = ne[0]; out_normal[1] = ne[1]; out_normal[2] = ne[2]; }
        if (out_entity_id) *out_entity_id = eid;
        return 1;
    }
    if (tv >= 0.0f) {
        if (out_t) *out_t = tv;
        if (out_mat) *out_mat = vmat;
        if (out_normal) { out_normal[0] = nv[0]; out_normal[1] = nv[1]; out_normal[2] = nv[2]; }
        if (out_entity_id) *out_entity_id = 0;
        return 1;
    }
    if (out_t) *out_t = max_dist;
    if (out_mat) *out_mat = 0;
    if (out_entity_id) *out_entity_id = 0;
    return 0;
}
