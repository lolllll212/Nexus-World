/*
 * stress_shelter.c -- load propagation / fracture, support & CoM margin,
 * ray-escape enclosure score, and BFS egress (used by the blueprint gate).
 *
 * Load model (game scale, intentionally cheap): every entity carries its
 * own mass plus everything stacked on it, propagated top-down to its
 * largest-overlap supporter. Stress ratio = load-from-above /
 * (material yield * support area). Ratio > 1 sustained for
 * NW_STRESS_FRACTURE_TICKS crushes the entity.
 */
#include "../internal.h"

static float overlap_area_xz(const NwEntity *a, const NwEntity *b)
{
    float ox = (a->half[0] + b->half[0]) -
               fabsf(a->pos[0] - b->pos[0]);
    float oz = (a->half[2] + b->half[2]) -
               fabsf(a->pos[2] - b->pos[2]);
    if (ox <= 0.0f || oz <= 0.0f) return 0.0f;
    return ox * oz;
}

/* Supporter area of entity e: overlap with the best entity directly below,
 * or with the voxel/ground surface below it. Also reports the supporter
 * entity index (-1 = voxel/ground/none). */
static float supporter_area(const NexusWorld *w, const NwEntity *e, int32_t *out_idx)
{
    float best = 0.0f;
    int32_t best_idx = -1;
    uint32_t i;
    float bottom = e->pos[1] - e->half[1];
    ((NexusWorld *)w)->perf_stress_supports++; /* v3.1 diagnostics */
    for (i = 0; i < w->entity_count; i++) {
        const NwEntity *s = &w->entities[i];
        float top, ov;
        if (s == e || (s->flags & NW_FLAG_HELD)) continue;
        top = s->pos[1] + s->half[1];
        if (top < bottom - 0.8f || top > bottom + 0.1f) continue;
        ov = overlap_area_xz(e, s);
        if (ov > best) { best = ov; best_idx = (int32_t)i; }
    }
    if (best_idx >= 0) { *out_idx = best_idx; return best; }
    /* voxel or ground-plane support under the footprint (single pass,
     * v3.1: ground-plane support counts every footprint cell) */
    {
        int32_t x0 = (int32_t)floorf(e->pos[0] - e->half[0]);
        int32_t x1 = (int32_t)floorf(e->pos[0] + e->half[0] - 1e-4f);
        int32_t z0 = (int32_t)floorf(e->pos[2] - e->half[2]);
        int32_t z1 = (int32_t)floorf(e->pos[2] + e->half[2] - 1e-4f);
        int32_t yb = (int32_t)floorf(bottom - 0.05f);
        int32_t x, z;
        float area = 0.0f;
        int ground = (bottom <= 0.05f);
        for (z = z0; z <= z1; z++)
            for (x = x0; x <= x1; x++)
                if (ground || nw_voxel_solid(w, x, yb, z)) area += 1.0f;
        if (area > 0.0f) { *out_idx = -1; return area; }
    }
    *out_idx = -1;
    return 0.0f;
}

/* CoM support margin for one entity given a precomputed supporter.
 * (v3.1: shared by the tick stress pass — which computes supporters once
 * — and the standalone margin query; semantics identical to the old
 * compute_min_com_margin branches.) */
static float entity_support_margin(NexusWorld *w, const NwEntity *e,
                                   uint32_t has_sup, uint32_t sup_id, float area)
{
    if (area <= 0.0f) {
        float bottom = e->pos[1] - e->half[1];
        return (e->kind == NW_ENTITY_AGENT || (e->flags & NW_FLAG_HELD))
                   ? 0.0f : -bottom;
    }
    if (!has_sup) {
        float mx = e->half[0], mz = e->half[2];
        return mx < mz ? mx : mz;
    }
    {
        const NwEntity *s = nw_entity_by_id(w, sup_id);
        float dx, dz, inside_x, inside_z;
        if (!s) { /* supporter fractured away after areas were computed:
                     recompute this entity's support fresh (rare) */
            int32_t idx = -1;
            float a2 = supporter_area(w, e, &idx);
            return entity_support_margin(w, e, idx >= 0,
                                         idx >= 0 ? w->entities[idx].id : 0u, a2);
        }
        dx = fabsf(e->pos[0] - s->pos[0]);
        dz = fabsf(e->pos[2] - s->pos[2]);
        inside_x = s->half[0] - dx;
        inside_z = s->half[2] - dz;
        if (inside_x >= 0.0f && inside_z >= 0.0f)
            return inside_x < inside_z ? inside_x : inside_z;
        {
            float ox = dx - s->half[0];
            float oz = dz - s->half[2];
            return -sqrtf(ox * ox + oz * oz);
        }
    }
}

float nw_compute_min_com_margin(NexusWorld *w, const NwEntity *self, uint32_t *offender)
{
    float best_margin = 1e30f;
    uint32_t i;
    if (offender) *offender = 0;
    for (i = 0; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        int32_t sup_idx = -1;
        float area, margin;
        if (self && e->id != self->id) continue; /* v3.1: filter before the scan */
        area = supporter_area(w, e, &sup_idx);
        margin = entity_support_margin(w, e, sup_idx >= 0,
                                       sup_idx >= 0 ? w->entities[sup_idx].id : 0u, area);
        if (margin < best_margin) { best_margin = margin; if (offender) *offender = e->id; }
    }
    return best_margin == 1e30f ? 0.0f : best_margin;
}

void nw_update_stress(NexusWorld *w)
{
    uint32_t n = w->entity_count, i, j;
    float *load, *areas;
    uint32_t *order, *sup_id, *sup_has;
    uint8_t *buf;
    float peak = 0.0f;
    if (n == 0) { w->peak_stress_ratio = 0; return; }
    /* v3.1 perf: one scratch block holds every per-tick array (was two
     * mallocs per tick), and supporter areas computed in the load loop
     * are reused for both CoM margins below (was 3x supporter scans). */
    buf = (uint8_t *)nw_scratch(w, (size_t)n * 5u * sizeof(float));
    if (!buf) return;
    load = (float *)buf;
    areas = load + n;
    order = (uint32_t *)(areas + n);
    sup_id = order + n;
    sup_has = sup_id + n;
    for (i = 0; i < n; i++) {
        load[i] = w->entities[i].mass;
        order[i] = i;
        sup_id[i] = 0; sup_has[i] = 0; areas[i] = 0.0f;
    }
    /* insertion sort indices by bottom-Y descending (top-down propagation).
     * n is small by design (default cap 256; slab rarely exceeds a few k). */
    for (i = 1; i < n; i++) {
        uint32_t key = order[i];
        float kb = w->entities[key].pos[1] - w->entities[key].half[1];
        j = i;
        while (j > 0) {
            uint32_t o = order[j - 1];
            float ob = w->entities[o].pos[1] - w->entities[o].half[1];
            if (ob >= kb) break;
            order[j] = o; j--;
        }
        order[j] = key;
    }
    for (i = 0; i < n; i++) {
        NwEntity *e = &w->entities[order[i]];
        int32_t sup = -1;
        float area = supporter_area(w, e, &sup);
        float above = load[order[i]] - e->mass;
        if (above < 0.0f) above = 0.0f;
        sup_has[order[i]] = (sup >= 0) ? 1u : 0u;
        sup_id[order[i]] = (sup >= 0) ? w->entities[sup].id : 0u;
        areas[order[i]] = area;
        if (e->kind == NW_ENTITY_AGENT) {
            e->stress_ratio = 0.0f;
        } else {
            float yld = nw_mat_yield(e->material);
            if (e->repaired > 0.0f) yld *= 3.0f;
            if (area <= 0.0f) area = (2.0f * e->half[0]) * (2.0f * e->half[2]);
            e->stress_ratio = above / (yld * (area > 0.01f ? area : 0.01f));
        }
        if (e->stress_ratio > peak) peak = e->stress_ratio;
        if (sup >= 0) load[sup] += load[order[i]];
    }
    /* fracture pass (deterministic order: entity index order). The
     * supporter arrays are swap-maintained alongside the entity slab so
     * the margin pass below sees post-fracture alignment. */
    w->fractures_this_tick = 0;
    for (i = 0; i < w->entity_count; i++) {
        NwEntity *e = &w->entities[i];
        if (e->repaired > 0.0f) e->repaired -= 1.0f;
        if (e->kind == NW_ENTITY_AGENT || (e->flags & NW_FLAG_HELD)) {
            e->stress_ticks = 0;
            continue;
        }
        if (e->stress_ratio > 1.0f) {
            if (++e->stress_ticks >= NW_STRESS_FRACTURE_TICKS) {
                uint32_t dead_id = e->id;
                uint32_t last;
                nw_remove_entity_at(w, i);
                w->fractured_count++;
                w->fractures_this_tick++;
                w->last_fracture_id = dead_id;
                last = w->entity_count; /* index of the swapped-in slot */
                if (i < last) {
                    sup_id[i] = sup_id[last];
                    sup_has[i] = sup_has[last];
                    areas[i] = areas[last];
                }
                i--; /* re-examine swapped-in entity */
                continue;
            }
        } else {
            e->stress_ticks = 0;
        }
    }
    w->peak_stress_ratio = peak;
    w->peak_stress_tick = peak;
    /* nearest over-stressed entity to the agent (telemetry defect distance) */
    w->nearest_defect_entity = -1;
    w->nearest_defect_dist = 999.0f;
    if (w->entity_count) {
        const NwEntity *a = &w->entities[0];
        for (i = 1; i < w->entity_count; i++) {
            float dx = w->entities[i].pos[0] - a->pos[0];
            float dy = w->entities[i].pos[1] - a->pos[1];
            float dz = w->entities[i].pos[2] - a->pos[2];
            float d = sqrtf(dx * dx + dy * dy + dz * dz);
            if (w->entities[i].stress_ratio > 0.5f && d < w->nearest_defect_dist) {
                w->nearest_defect_dist = d;
                w->nearest_defect_entity = (int32_t)w->entities[i].id;
            }
        }
    }
    /* CoM margins from the precomputed supporters (no extra scans) */
    {
        float best = 1e30f;
        for (i = 0; i < w->entity_count; i++) {
            float m = entity_support_margin(w, &w->entities[i],
                                            sup_has[i], sup_id[i], areas[i]);
            if (m < best) best = m;
        }
        w->min_com_margin = (w->entity_count && best < 1e29f) ? best : 0.0f;
        w->agent_com_margin = w->entity_count
            ? entity_support_margin(w, &w->entities[0], sup_has[0], sup_id[0], areas[0])
            : 0.0f;
    }
}

float nw_compute_enclosure(NexusWorld *w)
{
    static const float dirs[14][3] = {
        {1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1},
        {0.7071f,0,0.7071f},{0.7071f,0,-0.7071f},{-0.7071f,0,0.7071f},{-0.7071f,0,-0.7071f},
        {0.7071f,0.7071f,0},{-0.7071f,0.7071f,0},{0,0.7071f,0.7071f},{0,0.7071f,-0.7071f}
    };
    float origin[3], blocked = 0.0f;
    int i;
    if (!w->entity_count) return 0.0f;
    origin[0] = w->entities[0].pos[0];
    origin[1] = w->entities[0].pos[1] + 0.4f;
    origin[2] = w->entities[0].pos[2];
    for (i = 0; i < 14; i++) {
        float t = 0; int32_t mat = 0; float nrm[3]; uint32_t eid = 0;
        if (nw_raycast(w, origin, dirs[i], 4.0f, &t, &mat, nrm, &eid, NULL)) blocked += 1.0f;
    }
    w->enclosure_score = blocked / 14.0f;
    return w->enclosure_score;
}

static int cell_occupied(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    float cx = (float)x + 0.5f, cy = (float)y + 0.5f, cz = (float)z + 0.5f;
    uint32_t i;
    if (nw_voxel_solid(w, x, y, z)) return 1;
    for (i = 1; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        if (cx >= e->pos[0] - e->half[0] && cx <= e->pos[0] + e->half[0] &&
            cy >= e->pos[1] - e->half[1] && cy <= e->pos[1] + e->half[1] &&
            cz >= e->pos[2] - e->half[2] && cz <= e->pos[2] + e->half[2])
            return 1;
    }
    return 0;
}

uint32_t nw_egress_reachable(const NexusWorld *w, int32_t *max_chebyshev)
{
    /* BFS over a bounded 33^3 neighbourhood of the agent's cell. */
    enum { R = 16, N = 33 };
    /* v3.1 perf: BFS buffers come from the grow-once scratch (was four
     * heap allocations per call — egress runs inside the blueprint gate). */
    uint8_t *buf = (uint8_t *)nw_scratch((NexusWorld *)w,
                                         (size_t)N * N * N * 13u + 64u);
    uint8_t *visited;
    int32_t *qx, *qy, *qz;
    int32_t sx, sy, sz, head = 0, tail = 0, best = 0;
    uint32_t count = 0;
    if (!buf) {
        if (max_chebyshev) *max_chebyshev = 0;
        return 0;
    }
    visited = buf;
    memset(visited, 0, (size_t)N * N * N);
    qx = (int32_t *)(buf + (((size_t)N * N * N + 3u) & ~(size_t)3u));
    qy = qx + N * N * N;
    qz = qy + N * N * N;
    if (!w->entity_count) return 0;
    sx = (int32_t)floorf(w->entities[0].pos[0]);
    sy = (int32_t)floorf(w->entities[0].pos[1]);
    sz = (int32_t)floorf(w->entities[0].pos[2]);
    if (cell_occupied(w, sx, sy, sz)) {
        /* agent cell overlapped by a placed voxel: try eye cell above */
        if (!cell_occupied(w, sx, sy + 1, sz)) sy += 1;
        else {
            if (max_chebyshev) *max_chebyshev = 0;
            return 0;
        }
    }
    qx[tail] = sx; qy[tail] = sy; qz[tail] = sz; tail++;
    {
        static const int32_t d[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        while (head < tail) {
            int32_t x = qx[head], y = qy[head], z = qz[head];
            int32_t dx = x - sx, dy = y - sy, dz = z - sz;
            int32_t cheb = dx > 0 ? dx : -dx;
            int k;
            head++;
            count++;
            if (dy > cheb) cheb = dy; else if (-dy > cheb) cheb = -dy;
            if (dz > cheb) cheb = dz; else if (-dz > cheb) cheb = -dz;
            if (cheb > best) best = cheb;
            for (k = 0; k < 6; k++) {
                int32_t nx = x + d[k][0], ny = y + d[k][1], nz = z + d[k][2];
                int32_t rx = nx - (sx - R), ry = ny - (sy - R), rz = nz - (sz - R);
                size_t idx;
                if (rx < 0 || ry < 0 || rz < 0 || rx >= N || ry >= N || rz >= N) continue;
                idx = (size_t)(rx + N * (ry + N * rz));
                if (visited[idx]) continue;
                if (cell_occupied(w, nx, ny, nz)) continue;
                visited[idx] = 1;
                if (tail < (int32_t)(N * N * N)) {
                    qx[tail] = nx; qy[tail] = ny; qz[tail] = nz; tail++;
                }
            }
        }
    }
    if (max_chebyshev) *max_chebyshev = best;
    return count;
}
