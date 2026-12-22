/*
 * xpbd_physics.c -- fixed-dt XPBD-style positional dynamics.
 *
 * tick dt = 1/60 s split into cfg.substeps (default 4 -> 1/240 s).
 * Each substep: integrate forces -> predict positions -> sequentially
 * project contacts (ground plane, voxel AABBs, entity pairs visited in
 * deterministic (i<j) sorted order) -> derive velocities from positions.
 * Sleeping islands: supported, near-motionless bodies freeze until a
 * moving body touches them or their support disappears.
 */
#include "../internal.h"

void nw_agent_forward(const NexusWorld *w, float fwd[3])
{
    float cp = cosf(w->pitch);
    fwd[0] = sinf(w->yaw) * cp;
    fwd[1] = sinf(w->pitch);
    fwd[2] = cosf(w->yaw) * cp;
}

static void agent_basis(const NexusWorld *w, float fwd[3], float right[3])
{
    fwd[0] = sinf(w->yaw); fwd[1] = 0.0f; fwd[2] = cosf(w->yaw);
    right[0] = cosf(w->yaw); right[1] = 0.0f; right[2] = -sinf(w->yaw);
}

float nw_kinetic_energy(const NexusWorld *w)
{
    float e = 0.0f;
    uint32_t i;
    for (i = 0; i < w->entity_count; i++) {
        const NwEntity *en = &w->entities[i];
        float v2 = en->vel[0] * en->vel[0] + en->vel[1] * en->vel[1] + en->vel[2] * en->vel[2];
        e += 0.5f * en->mass * v2;
    }
    return e;
}

static void hold_point(const NexusWorld *w, float out[3])
{
    float fwd[3], right[3];
    const NwEntity *a = &w->entities[0];
    agent_basis(w, fwd, right);
    out[0] = a->pos[0] + fwd[0] * 1.3f;
    out[1] = a->pos[1] + 0.5f;
    out[2] = a->pos[2] + fwd[2] * 1.3f;
}

static int entity_is_held(const NexusWorld *w, const NwEntity *e)
{
    return (e->flags & NW_FLAG_HELD) != 0;
}

/* Push entity e out of solid voxel cells overlapping its AABB.
 * Returns 1 if a +Y push (support) happened. */
static int resolve_voxels(NexusWorld *w, NwEntity *e)
{
    int supported = 0;
    int iter, ix, iy, iz;
    for (iter = 0; iter < 3; iter++) {
        int32_t x0 = (int32_t)floorf(e->pos[0] - e->half[0]);
        int32_t x1 = (int32_t)floorf(e->pos[0] + e->half[0] - 1e-4f);
        int32_t y0 = (int32_t)floorf(e->pos[1] - e->half[1]);
        int32_t y1 = (int32_t)floorf(e->pos[1] + e->half[1] - 1e-4f);
        int32_t z0 = (int32_t)floorf(e->pos[2] - e->half[2]);
        int32_t z1 = (int32_t)floorf(e->pos[2] + e->half[2] - 1e-4f);
        int any = 0;
        for (iy = y0; iy <= y1; iy++)
        for (iz = z0; iz <= z1; iz++)
        for (ix = x0; ix <= x1; ix++) {
            float cx, cy, cz, dx, dy, dz, px, py, pz;
            if (!nw_voxel_solid(w, ix, iy, iz)) continue;
            cx = (float)ix + 0.5f; cy = (float)iy + 0.5f; cz = (float)iz + 0.5f;
            dx = e->half[0] + 0.5f - fabsf(e->pos[0] - cx);
            dy = e->half[1] + 0.5f - fabsf(e->pos[1] - cy);
            dz = e->half[2] + 0.5f - fabsf(e->pos[2] - cz);
            if (dx <= 0.0f || dy <= 0.0f || dz <= 0.0f) continue;
            any = 1;
            px = dx; py = dy; pz = dz;
            if (py <= px && py <= pz) {
                float s = (e->pos[1] >= cy) ? 1.0f : -1.0f;
                e->pos[1] += s * (py + 1e-4f);
                if (s > 0.0f) supported = 1;
            } else if (px <= pz) {
                float s = (e->pos[0] >= cx) ? 1.0f : -1.0f;
                e->pos[0] += s * (px + 1e-4f);
            } else {
                float s = (e->pos[2] >= cz) ? 1.0f : -1.0f;
                e->pos[2] += s * (pz + 1e-4f);
            }
            if (e->kind == NW_ENTITY_AGENT) w->slip_impulse += py;
        }
        if (!any) break;
    }
    return supported;
}

static int resolve_ground(NwEntity *e)
{
    if (e->pos[1] - e->half[1] < 0.0f) {
        e->pos[1] = e->half[1];
        return 1;
    }
    return 0;
}

static void resolve_pairs(NexusWorld *w)
{
    uint32_t i, j;
    for (i = 0; i < w->entity_count; i++) {
        for (j = i + 1; j < w->entity_count; j++) {
            NwEntity *a = &w->entities[i];
            NwEntity *b = &w->entities[j];
            float dx, dy, dz, px, py, pz, wa, wb, sum;
            int axis;
            if (entity_is_held(w, a) && entity_is_held(w, b)) continue;
            dx = (a->half[0] + b->half[0]) - fabsf(a->pos[0] - b->pos[0]);
            dy = (a->half[1] + b->half[1]) - fabsf(a->pos[1] - b->pos[1]);
            dz = (a->half[2] + b->half[2]) - fabsf(a->pos[2] - b->pos[2]);
            if (dx <= 0.0f || dy <= 0.0f || dz <= 0.0f) continue;
            /* wake a sleeper touched by a moving body */
            if ((a->flags & NW_FLAG_SLEEPING) && (b->flags & NW_FLAG_SLEEPING)) continue;
            if (a->flags & NW_FLAG_SLEEPING) {
                float sp = sqrtf(b->vel[0]*b->vel[0] + b->vel[1]*b->vel[1] + b->vel[2]*b->vel[2]);
                if (sp > 0.25f) a->flags &= ~NW_FLAG_SLEEPING;
            }
            if (b->flags & NW_FLAG_SLEEPING) {
                float sp = sqrtf(a->vel[0]*a->vel[0] + a->vel[1]*a->vel[1] + a->vel[2]*a->vel[2]);
                if (sp > 0.25f) b->flags &= ~NW_FLAG_SLEEPING;
            }
            wa = entity_is_held(w, a) ? 0.0f : a->inv_mass;
            wb = entity_is_held(w, b) ? 0.0f : b->inv_mass;
            if (a->flags & NW_FLAG_SLEEPING) wa = 0.0f;
            if (b->flags & NW_FLAG_SLEEPING) wb = 0.0f;
            sum = wa + wb;
            if (sum <= 0.0f) continue;
            axis = 0; px = dx; py = dy; pz = dz;
            if (dy <= px && dy <= pz) axis = 1;
            else if (dz < px && dz < pz) axis = 2;
            if (axis == 0) {
                float s = (a->pos[0] >= b->pos[0]) ? 1.0f : -1.0f;
                a->pos[0] += s * px * (wa / sum);
                b->pos[0] -= s * px * (wb / sum);
                if (i == 0) w->slip_impulse += px;
            } else if (axis == 1) {
                float s = (a->pos[1] >= b->pos[1]) ? 1.0f : -1.0f;
                a->pos[1] += s * py * (wa / sum);
                b->pos[1] -= s * py * (wb / sum);
                if (i == 0) w->slip_impulse += py;
            } else {
                float s = (a->pos[2] >= b->pos[2]) ? 1.0f : -1.0f;
                a->pos[2] += s * pz * (wa / sum);
                b->pos[2] -= s * pz * (wb / sum);
                if (i == 0) w->slip_impulse += pz;
            }
        }
    }
}

/* XPBD rope (inequality distance) projection: only pulls when taut. */
static void resolve_joints(NexusWorld *w)
{
    uint32_t ji;
    for (ji = 0; ji < w->joint_count; ji++) {
        const NwJoint *j = &w->joints[ji];
        int32_t ia = nw_entity_index_by_id(w, j->a_id);
        int32_t ib = nw_entity_index_by_id(w, j->b_id);
        NwEntity *a, *b;
        float dx, dy, dz, d, wa, wb, sum, diff;
        if (ia < 0 || ib < 0) continue;
        a = &w->entities[ia]; b = &w->entities[ib];
        dx = b->pos[0] - a->pos[0];
        dy = b->pos[1] - a->pos[1];
        dz = b->pos[2] - a->pos[2];
        d = sqrtf(dx*dx + dy*dy + dz*dz);
        if (d <= j->rest || d < 1e-6f) continue;
        if (a->flags & NW_FLAG_SLEEPING) {
            float sp = sqrtf(b->vel[0]*b->vel[0] + b->vel[1]*b->vel[1] + b->vel[2]*b->vel[2]);
            if (sp > 0.25f) a->flags &= ~NW_FLAG_SLEEPING;
        }
        if (b->flags & NW_FLAG_SLEEPING) {
            float sp = sqrtf(a->vel[0]*a->vel[0] + a->vel[1]*a->vel[1] + a->vel[2]*a->vel[2]);
            if (sp > 0.25f) b->flags &= ~NW_FLAG_SLEEPING;
        }
        wa = (a->flags & (NW_FLAG_HELD | NW_FLAG_SLEEPING)) ? 0.0f : a->inv_mass;
        wb = (b->flags & (NW_FLAG_HELD | NW_FLAG_SLEEPING)) ? 0.0f : b->inv_mass;
        sum = wa + wb;
        if (sum <= 0.0f) continue;
        diff = (d - j->rest) / d;
        a->pos[0] += dx * diff * (wa / sum);
        a->pos[1] += dy * diff * (wa / sum);
        a->pos[2] += dz * diff * (wa / sum);
        b->pos[0] -= dx * diff * (wb / sum);
        b->pos[1] -= dy * diff * (wb / sum);
        b->pos[2] -= dz * diff * (wb / sum);
    }
}

static float submerged_frac(const NexusWorld *w, const NwEntity *e)
{
    /* 27-point sample of the AABB (centre, faces, edges, corners) */
    static const float offs[3] = {-0.45f, 0.0f, 0.45f};
    int ix, iy, iz, hits = 0, total = 0;
    for (iy = 0; iy < 3; iy++)
    for (iz = 0; iz < 3; iz++)
    for (ix = 0; ix < 3; ix++) {
        float px = e->pos[0] + offs[ix] * 2.0f * e->half[0];
        float py = e->pos[1] + offs[iy] * 2.0f * e->half[1];
        float pz = e->pos[2] + offs[iz] * 2.0f * e->half[2];
        total++;
        if (nw_voxel_get(w, (int32_t)floorf(px), (int32_t)floorf(py),
                         (int32_t)floorf(pz)) == NW_MAT_WATER)
            hits++;
    }
    return total ? (float)hits / (float)total : 0.0f;
}

static int check_supported(NexusWorld *w, const NwEntity *e)
{
    float bottom = e->pos[1] - e->half[1];
    uint32_t i;
    int32_t x, z, x0, x1, z0, z1, yb;
    if (bottom <= 0.02f) return 1;
    yb = (int32_t)floorf(bottom - 0.05f);
    x0 = (int32_t)floorf(e->pos[0] - e->half[0] + 0.01f);
    x1 = (int32_t)floorf(e->pos[0] + e->half[0] - 0.01f);
    z0 = (int32_t)floorf(e->pos[2] - e->half[2] + 0.01f);
    z1 = (int32_t)floorf(e->pos[2] + e->half[2] - 0.01f);
    for (z = z0; z <= z1; z++)
        for (x = x0; x <= x1; x++)
            if (nw_voxel_solid(w, x, yb, z)) return 1;
    for (i = 0; i < w->entity_count; i++) {
        const NwEntity *s = &w->entities[i];
        float ox, oz;
        if (s == e || (s->flags & NW_FLAG_HELD)) continue;
        if (fabsf((s->pos[1] + s->half[1]) - bottom) > 0.08f) continue;
        ox = (e->half[0] + s->half[0]) - fabsf(e->pos[0] - s->pos[0]);
        oz = (e->half[2] + s->half[2]) - fabsf(e->pos[2] - s->pos[2]);
        if (ox > 0.01f && oz > 0.01f) return 1;
    }
    return 0;
}

/* Effective wind = base wind + deterministic weather gusts (v3.0). */
static void weather_gust(const NexusWorld *w, float out[3])
{
    float tt = (float)(w->tick % 100000u) * 0.01f;
    float wave = 0.55f + 0.45f * sinf(tt * 1.7f) * sinf(tt * 0.43f + 1.7f);
    float mag = 0.0f;
    out[0] = w->wind[0]; out[1] = w->wind[1]; out[2] = w->wind[2];
    if (w->weather_intensity <= 0.0f || wave < 0.0f) wave = 0.0f;
    if (w->weather == NW_WEATHER_STORM) mag = 20.0f * w->weather_intensity * wave;
    else if (w->weather == NW_WEATHER_RAIN) mag = 5.0f * w->weather_intensity * wave;
    else if (w->weather == NW_WEATHER_SNOW) mag = 3.0f * w->weather_intensity * wave;
    out[0] += mag;
    out[2] += mag * 0.35f;
}

/* Deterministic per-creature wander direction (no stored wander state:
 * derived from entity id + coarse tick phase, so forks/loads agree). */
static float creature_rand01(uint32_t id, uint32_t phase, uint32_t salt)
{
    uint32_t x = id * 0x9E3779B1u ^ phase * 0x85EBCA6Bu ^ salt * 0x27D4EB2Fu;
    x ^= x >> 16; x *= 0x7FEB352Du; x ^= x >> 15; x *= 0x846CA68Bu; x ^= x >> 16;
    return (float)(x >> 8) * (1.0f / 16777216.0f);
}

static void physics_substep(NexusWorld *w, const NexusAction *act, float h)
{
    float ew[3];
    w->perf_substeps++; /* v3.1 diagnostics */
    weather_gust(w, ew);
    uint32_t i;
    /* integrate */
    for (i = 0; i < w->entity_count; i++) {
        NwEntity *e = &w->entities[i];
        memcpy(e->prev, e->pos, sizeof(e->pos));
        if (entity_is_held(w, e)) {
            hold_point(w, e->pos);
            e->vel[0] = e->vel[1] = e->vel[2] = 0.0f;
            continue;
        }
        if (e->flags & NW_FLAG_SLEEPING) { e->vel[0] = e->vel[1] = e->vel[2] = 0.0f; continue; }
        {
            float sub = e->sub_frac; /* v2.3 buoyancy/drag (cached per tick) */
            float gscale = 1.0f - 0.9f * sub;
            if (i == 0) {
                float fwd[3], right[3], wishx, wishz, blend;
                agent_basis(w, fwd, right);
                wishx = (fwd[0] * act->move[0] + right[0] * act->move[1]) * NW_AGENT_SPEED;
                wishz = (fwd[2] * act->move[0] + right[2] * act->move[1]) * NW_AGENT_SPEED;
                blend = 12.0f * h; if (blend > 1.0f) blend = 1.0f;
                e->vel[0] += (wishx - e->vel[0]) * blend;
                e->vel[2] += (wishz - e->vel[2]) * blend;
                if (sub > 0.05f) {
                    float dragf = 1.0f - 2.0f * h * sub;
                    if (dragf < 0.0f) dragf = 0.0f;
                    e->vel[0] *= dragf; e->vel[2] *= dragf;
                }
                if (act->move[2] > 0.5f && e->grounded) {
                    e->vel[1] = 5.5f;
                    e->grounded = 0;
                }
                if (!e->grounded) {
                    e->vel[1] -= w->gravity * gscale * h;
                    if (act->move[2] > 0.5f && sub > 0.1f)
                        e->vel[1] += 25.0f * h * sub; /* swim up thrust */
                } else if (e->vel[1] < 0.0f) e->vel[1] = 0.0f;
            } else if (e->kind == NW_ENTITY_CREATURE) {
                /* autonomous wanderer (v3.0): new heading every 64 ticks,
                 * ground-speed blend, hop when a wall blocks the path. */
                uint32_t phase = (uint32_t)(w->tick >> 6);
                float ang = creature_rand01(e->id, phase, 1u) * 6.2831853f;
                float spd = 1.2f + creature_rand01(e->id, phase, 2u) * 1.4f;
                float cblend = 8.0f * h; if (cblend > 1.0f) cblend = 1.0f;
                float wa = 6.0f / (e->mass > 0.1f ? e->mass : 0.1f);
                if (wa > 1.5f) wa = 1.5f;
                if (wa < 0.05f) wa = 0.05f;
                e->yaw = ang;
                e->vel[0] += (sinf(ang) * spd - e->vel[0]) * cblend;
                e->vel[2] += (cosf(ang) * spd - e->vel[2]) * cblend;
                e->vel[0] += ew[0] * wa * h;
                e->vel[1] += ew[1] * wa * h;
                e->vel[2] += ew[2] * wa * h;
                if (sub > 0.05f) {
                    float dragf = 1.0f - 2.0f * h * sub;
                    if (dragf < 0.0f) dragf = 0.0f;
                    e->vel[0] *= dragf; e->vel[2] *= dragf;
                }
                if (e->grounded) {
                    int32_t px = (int32_t)floorf(e->pos[0] + sinf(ang) * (e->half[0] + 0.7f));
                    int32_t pz = (int32_t)floorf(e->pos[2] + cosf(ang) * (e->half[2] + 0.7f));
                    int32_t py = (int32_t)floorf(e->pos[1] - e->half[1] + 0.2f);
                    if (nw_voxel_solid(w, px, py, pz) || nw_voxel_solid(w, px, py + 1, pz))
                        e->vel[1] = 5.0f; /* hop the obstacle */
                }
                if (!e->grounded) {
                    e->vel[1] -= w->gravity * gscale * h;
                } else if (e->vel[1] < 0.0f) e->vel[1] = 0.0f;
                if (e->vel[1] < -30.0f) e->vel[1] = -30.0f;
            } else {
                /* wind (v2.4) + weather gusts (v3.0): mass-scaled accel */
                float wa = 6.0f / (e->mass > 0.1f ? e->mass : 0.1f);
                if (wa > 1.5f) wa = 1.5f;
                if (wa < 0.05f) wa = 0.05f;
                e->vel[0] += ew[0] * wa * h;
                e->vel[1] += ew[1] * wa * h;
                e->vel[2] += ew[2] * wa * h;
                e->vel[1] -= w->gravity * gscale * h;
                if (sub > 0.05f) {
                    float dragf = 1.0f - 4.0f * h * sub;
                    if (dragf < 0.0f) dragf = 0.0f;
                    e->vel[0] *= dragf; e->vel[1] *= dragf; e->vel[2] *= dragf;
                }
                if (e->vel[1] < -30.0f) e->vel[1] = -30.0f;
            }
        }
        e->pos[0] += e->vel[0] * h;
        e->pos[1] += e->vel[1] * h;
        e->pos[2] += e->vel[2] * h;
    }
    /* solve contacts (3 relaxation sweeps) */
    {
        int it;
        for (it = 0; it < 3; it++) {
            for (i = 0; i < w->entity_count; i++) {
                NwEntity *e = &w->entities[i];
                if (entity_is_held(w, e)) continue;
                if (e->flags & NW_FLAG_SLEEPING) continue;
                resolve_ground(e);
                resolve_voxels(w, e);
            }
            resolve_pairs(w);
            resolve_joints(w);
        }
    }
    /* velocity update from positions (XPBD) + friction / sleeping */
    for (i = 0; i < w->entity_count; i++) {
        NwEntity *e = &w->entities[i];
        float sup;
        if (entity_is_held(w, e) || (e->flags & NW_FLAG_SLEEPING)) {
            e->supported = check_supported(w, e);
            continue;
        }
        if (i == 0) {
            /* agent velocity comes from control; only fix vertical part */
            float vy = (e->pos[1] - e->prev[1]) / h;
            float g = resolve_ground(e);
            sup = (float)(g || check_supported(w, e));
            e->grounded = sup > 0.5f ? 1u : 0u;
            if (e->grounded && vy < 0.0f) {
                e->vel[1] = 0.0f;
            } else {
                e->vel[1] = vy;
                if (e->vel[1] < -30.0f) e->vel[1] = -30.0f;
            }
            e->supported = e->grounded;
            continue;
        }
        {
            float impact_vy = e->vel[1]; /* integrated velocity before solve */
            float rest = nw_mat_restitution(e->material);
            e->vel[0] = (e->pos[0] - e->prev[0]) / h;
            e->vel[1] = (e->pos[1] - e->prev[1]) / h;
            e->vel[2] = (e->pos[2] - e->prev[2]) / h;
            sup = check_supported(w, e) ? 1.0f : 0.0f;
            e->supported = sup > 0.5f ? 1u : 0u;
            e->grounded = e->supported;
            if (e->supported) {
                float damp = 1.0f - (e->kind == NW_ENTITY_CREATURE ? 2.0f : 10.0f) * h;
                if (damp < 0.0f) damp = 0.0f;
                e->vel[0] *= damp; e->vel[2] *= damp;
                if (impact_vy < -1.5f && rest > 0.0f) {
                    /* landing impact: bounce (decays geometrically, so
                     * stacks still settle and sleep; sub-threshold
                     * contacts never bounce) */
                    e->vel[1] = -impact_vy * rest;
                    e->sleep_ticks = 0;
                } else if (e->vel[1] < 0.0f) {
                    e->vel[1] = 0.0f;
                }
            /* sleeping island entry */
            {
                float sp2 = e->vel[0]*e->vel[0] + e->vel[2]*e->vel[2];
                if (sp2 < 0.0025f && fabsf(e->vel[1]) < 0.05f) {
                    if (++e->sleep_ticks >= 20u) {
                        e->flags |= NW_FLAG_SLEEPING;
                        e->vel[0] = e->vel[1] = e->vel[2] = 0.0f;
                    }
                } else e->sleep_ticks = 0;
            }
            } else {
                e->sleep_ticks = 0;
            }
        }
    }
}

/* Weather precipitation + lightning (v3.0), once per tick. Spawn
 * columns/hights come from the world PCG (seeded, serialised), so a
 * replayed action stream reproduces the exact same weather. */
static void nw_update_weather(NexusWorld *w)
{
    const NwEntity *a;
    int attempts, i;
    uint32_t mat;
    if (w->lightning) w->lightning--;
    if (!w->entity_count || w->weather == NW_WEATHER_CLEAR ||
        w->weather_intensity <= 0.0f)
        return;
    a = &w->entities[0];
    if (w->weather == NW_WEATHER_SNOW) {
        attempts = 2 + (int)(3.0f * w->weather_intensity);
        mat = NW_MAT_SNOW;
    } else if (w->weather == NW_WEATHER_STORM) {
        attempts = 5 + (int)(5.0f * w->weather_intensity);
        mat = NW_MAT_WATER;
        if (nw_rng_float(w) < 0.02f * w->weather_intensity) {
            float sx = a->pos[0] + (nw_rng_float(w) * 8.0f - 4.0f);
            float sz = a->pos[2] + (nw_rng_float(w) * 8.0f - 4.0f);
            float dx = sx - a->pos[0], dz = sz - a->pos[2];
            w->lightning = 6;
            if (w->enclosure_score < 0.5f && dx * dx + dz * dz < 2.25f)
                w->hazard_damage += 1.5f; /* near strike while exposed */
        }
    } else { /* RAIN */
        attempts = 2 + (int)(3.0f * w->weather_intensity);
        mat = NW_MAT_WATER;
    }
    for (i = 0; i < attempts; i++) {
        int32_t cx = (int32_t)floorf(a->pos[0]) + (int32_t)(nw_rng_float(w) * 17.0f) - 8;
        int32_t cz = (int32_t)floorf(a->pos[2]) + (int32_t)(nw_rng_float(w) * 17.0f) - 8;
        int32_t cy = (int32_t)floorf(a->pos[1]) + 9 + (int32_t)(nw_rng_float(w) * 3.0f);
        if (nw_voxel_get(w, cx, cy, cz) == NW_MAT_EMPTY)
            (void)nw_voxel_set(w, cx, cy, cz, mat);
    }
}

void nw_physics_tick(NexusWorld *w, const NexusAction *act, float dt)
{
    static const NexusAction kIdle; /* zeroed */
    uint32_t subs = w->cfg.substeps ? w->cfg.substeps : 4;
    uint32_t s;
    float h = dt / (float)subs;
    float ke0;
    if (!act) act = &kIdle;
    w->slip_impulse = 0.0f;
    w->signal_current = act->signal_out ? (float)act->signal_out : 0.0f;
    if (w->signal_sticky > 0.0f && act->tool_op == NW_TOOL_WIRE_SIGNAL)
        w->signal_current = w->signal_sticky;
    nw_update_signals(w); /* refresh sensor/wire/door field for this tick */
    nw_update_water(w);   /* cellular fluid step (v2.3) + snow (v3.0) */
    nw_update_fire(w);    /* cellular burning/spread (v3.0) */
    nw_update_weather(w); /* precipitation + lightning (v3.0) */
    nw_prune_joints(w);   /* drop ropes whose bodies fractured/were removed */
    {
        uint32_t ei;
        for (ei = 0; ei < w->entity_count; ei++)
            w->entities[ei].sub_frac =
                (w->entities[ei].flags & NW_FLAG_HELD) ? 0.0f
                                                       : submerged_frac(w, &w->entities[ei]);
    }
    ke0 = nw_kinetic_energy(w);
    for (s = 0; s < subs; s++)
        physics_substep(w, act, h);
    /* held body follows the agent exactly at tick end too */
    {
        uint32_t i;
        for (i = 1; i < w->entity_count; i++)
            if (w->entities[i].flags & NW_FLAG_HELD) {
                hold_point(w, w->entities[i].pos);
                memcpy(w->entities[i].prev, w->entities[i].pos, sizeof(w->entities[i].pos));
            }
    }
    /* waking: support removal wakes sleepers (checked in stress pass via
     * supported flag refresh) */
    {
        uint32_t i;
        float wmag2 = w->wind[0]*w->wind[0] + w->wind[1]*w->wind[1] + w->wind[2]*w->wind[2];
        int storm_wake = (w->weather == NW_WEATHER_STORM && w->weather_intensity > 0.6f);
        for (i = 1; i < w->entity_count; i++) {
            NwEntity *e = &w->entities[i];
            if ((e->flags & NW_FLAG_SLEEPING) &&
                (!check_supported(w, e) || wmag2 > 225.0f || storm_wake))
                e->flags &= ~NW_FLAG_SLEEPING;
        }
    }
    nw_update_stress(w);
    (void)nw_compute_enclosure(w);
    w->delta_energy = nw_kinetic_energy(w) - ke0;
    /* hazard field (v2.2): any hazard voxel in the agent AABB expanded by
     * one cell damages it 0.25/tick; 25.0 accumulated damage is fatal. */
    w->hazard_proximity = 0.0f;
    if (w->entity_count) {
        const NwEntity *a = &w->entities[0];
        int32_t x0 = (int32_t)floorf(a->pos[0] - a->half[0]) - 1;
        int32_t x1 = (int32_t)floorf(a->pos[0] + a->half[0] - 1e-4f) + 1;
        int32_t y0 = (int32_t)floorf(a->pos[1] - a->half[1]) - 1;
        int32_t y1 = (int32_t)floorf(a->pos[1] + a->half[1] - 1e-4f) + 1;
        int32_t z0 = (int32_t)floorf(a->pos[2] - a->half[2]) - 1;
        int32_t z1 = (int32_t)floorf(a->pos[2] + a->half[2] - 1e-4f) + 1;
        int32_t x, y, z;
        for (y = y0; y <= y1 && !w->hazard_proximity; y++)
            for (z = z0; z <= z1 && !w->hazard_proximity; z++)
                for (x = x0; x <= x1; x++)
                    if (nw_voxel_get(w, x, y, z) == NW_MAT_HAZARD ||
                        nw_voxel_get(w, x, y, z) == NW_MAT_FIRE) { /* fire burns too (v3.0) */
                        w->hazard_proximity = 1.0f;
                        break;
                    }
        if (w->hazard_proximity) w->hazard_damage += 0.25f;
    }
    /* day/night thermal drain (v2.4): unsheltered nights chill the agent;
     * enclosure (this tick's ray-escape score) is the insulation. */
    {
        float sun = sinf(6.2831853f * w->time_frac);
        float wmul = 1.0f; /* wet nights chill faster (v3.0) */
        if (w->weather == NW_WEATHER_RAIN) wmul = 1.0f + w->weather_intensity;
        else if (w->weather == NW_WEATHER_STORM) wmul = 1.0f + 1.5f * w->weather_intensity;
        else if (w->weather == NW_WEATHER_SNOW) wmul = 1.0f + 0.5f * w->weather_intensity;
        if (sun < 0.0f && w->enclosure_score < 0.5f)
            w->hazard_damage += 0.05f * (-sun) * (1.0f - w->enclosure_score) * wmul;
    }
    w->time_frac += 1.0f / 3600.0f; /* one full day = 3600 ticks = 60 s */
    if (w->time_frac >= 1.0f) w->time_frac -= 1.0f;
}

/* ---------------------------------------------------------------- tools */
static float dist3(const float a[3], const float b[3])
{
    float dx = a[0]-b[0], dy = a[1]-b[1], dz = a[2]-b[2];
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

static int32_t nearest_entity(const NexusWorld *w, const float from[3], float maxd, int exclude_agent)
{
    int32_t best = -1;
    float bd = maxd;
    uint32_t i;
    for (i = exclude_agent ? 1u : 0u; i < w->entity_count; i++) {
        float d = dist3(from, w->entities[i].pos);
        (void)w;
        if (d < bd) { bd = d; best = (int32_t)i; }
    }
    return best;
}

static int aabb_free(const NexusWorld *w, const float pos[3], const float half[3])
{
    uint32_t i;
    int32_t ix, iy, iz;
    if (pos[1] - half[1] < -0.01f) return 0;
    for (i = 0; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        if (fabsf(e->pos[0]-pos[0]) < e->half[0]+half[0]-1e-3f &&
            fabsf(e->pos[1]-pos[1]) < e->half[1]+half[1]-1e-3f &&
            fabsf(e->pos[2]-pos[2]) < e->half[2]+half[2]-1e-3f)
            return 0;
    }
    {
        int32_t x0 = (int32_t)floorf(pos[0]-half[0]), x1 = (int32_t)floorf(pos[0]+half[0]-1e-4f);
        int32_t y0 = (int32_t)floorf(pos[1]-half[1]), y1 = (int32_t)floorf(pos[1]+half[1]-1e-4f);
        int32_t z0 = (int32_t)floorf(pos[2]-half[2]), z1 = (int32_t)floorf(pos[2]+half[2]-1e-4f);
        for (iy = y0; iy <= y1; iy++)
            for (iz = z0; iz <= z1; iz++)
                for (ix = x0; ix <= x1; ix++)
                    if (nw_voxel_solid(w, ix, iy, iz)) return 0;
    }
    return 1;
}

static void tool_grab(NexusWorld *w)
{
    uint32_t i;
    if (w->has_held) {
        for (i = 1; i < w->entity_count; i++)
            if (w->entities[i].id == w->held_id) {
                w->entities[i].flags &= ~NW_FLAG_HELD;
                w->entities[i].flags &= ~NW_FLAG_SLEEPING;
            }
        w->has_held = 0; w->held_id = 0;
        return;
    }
    {
        float fwd[3], right[3], probe[3];
        int32_t idx;
        agent_basis(w, fwd, right);
        probe[0] = w->entities[0].pos[0] + fwd[0] * 1.2f;
        probe[1] = w->entities[0].pos[1] + 0.3f;
        probe[2] = w->entities[0].pos[2] + fwd[2] * 1.2f;
        (void)right;
        idx = nearest_entity(w, probe, 2.5f, 1);
        if (idx < 0) idx = nearest_entity(w, w->entities[0].pos, 3.5f, 1);
        if (idx >= 0) {
            NwEntity *e = &w->entities[idx];
            e->flags |= NW_FLAG_HELD;
            e->flags &= ~NW_FLAG_SLEEPING;
            e->vel[0] = e->vel[1] = e->vel[2] = 0.0f;
            w->has_held = 1;
            w->held_id = e->id;
        }
    }
}

static void tool_spawn(NexusWorld *w, const NexusAction *act)
{
    float fwd[3], right[3], base[3], half[3] = {0.5f, 0.5f, 0.5f};
    uint32_t mat = (uint32_t)(act->tool_param[3] + 0.5f);
    int lift;
    if (mat == 0) mat = NW_MAT_WOOD;
    if (mat > NW_MAT_SNOW || mat == NW_MAT_FIRE || mat == NW_MAT_WATER) mat = NW_MAT_WOOD;
    agent_basis(w, fwd, right);
    (void)right;
    base[0] = w->entities[0].pos[0] + fwd[0] * 2.0f + act->tool_param[0];
    base[1] = w->entities[0].pos[1] + act->tool_param[1];
    base[2] = w->entities[0].pos[2] + fwd[2] * 2.0f + act->tool_param[2];
    if (base[1] == w->entities[0].pos[1]) base[1] = 0.5f; /* rest on ground plane */
    for (lift = 0; lift < 8; lift++) {
        float p[3];
        p[0] = base[0]; p[1] = base[1] + (float)lift * 1.02f; p[2] = base[2];
        if (aabb_free(w, p, half)) {
            (void)nw_spawn_entity(w, NW_ENTITY_BLOCK, mat, p, half);
            w->energy_used += 3.0f;
            return;
        }
    }
}

/* Shared sculpt-offset target cell (tool_param[0..2] are offsets from
 * the agent's feet cell; all-zero targets 3 m ahead at feet+1). */
static void action_target_cell(const NexusWorld *w, const NexusAction *act,
                               int32_t *tx, int32_t *ty, int32_t *tz)
{
    float fwd[3], right[3];
    agent_basis(w, fwd, right);
    (void)right;
    if (act->tool_param[0] != 0.0f || act->tool_param[1] != 0.0f || act->tool_param[2] != 0.0f) {
        *tx = (int32_t)floorf(w->entities[0].pos[0] + act->tool_param[0]);
        *tz = (int32_t)floorf(w->entities[0].pos[2] + act->tool_param[2]);
        /* tool_param is an offset from the agent's feet cell */
        *ty = (int32_t)floorf(w->entities[0].pos[1] - w->entities[0].half[1]) + (int32_t)(act->tool_param[1] + (act->tool_param[1] >= 0 ? 0.5f : -0.5f));
    } else {
        *tx = (int32_t)floorf(w->entities[0].pos[0] + fwd[0] * 3.0f);
        *ty = (int32_t)floorf(w->entities[0].pos[1] - w->entities[0].half[1] + 1.0f);
        *tz = (int32_t)floorf(w->entities[0].pos[2] + fwd[2] * 3.0f);
    }
}

static void tool_sculpt(NexusWorld *w, const NexusAction *act)
{
    int32_t tx, ty, tz;
    uint32_t mat;
    action_target_cell(w, act, &tx, &ty, &tz);
    mat = (uint32_t)(act->tool_param[3] + 0.5f);
    if (mat > NW_MAT_SNOW) mat = NW_MAT_WOOD;
    if (nw_voxel_set(w, tx, ty, tz, mat)) w->energy_used += 1.0f;
}

static int target_in_reach(const NexusWorld *w, int32_t tx, int32_t ty, int32_t tz)
{
    const NwEntity *a = &w->entities[0];
    float dx = (float)tx + 0.5f - a->pos[0];
    float dy = (float)ty + 0.5f - a->pos[1];
    float dz = (float)tz + 0.5f - a->pos[2];
    return dx * dx + dy * dy + dz * dz <= 12.25f; /* 3.5 m */
}

/* Harvest a voxel into the inventory (v3.0). */
static void tool_collect(NexusWorld *w, const NexusAction *act)
{
    int32_t tx, ty, tz;
    int mat;
    action_target_cell(w, act, &tx, &ty, &tz);
    if (!target_in_reach(w, tx, ty, tz)) return;
    mat = nw_voxel_get(w, tx, ty, tz);
    switch (mat) {
    case NW_MAT_STONE: case NW_MAT_WOOD: case NW_MAT_METAL:
    case NW_MAT_WIRE: case NW_MAT_SENSOR: case NW_MAT_ACTUATOR:
    case NW_MAT_DOOR: case NW_MAT_LEAF: case NW_MAT_SNOW:
        break;
    default:
        return; /* empty / fluids / fire / hazard cannot be carried */
    }
    if (w->inventory[mat] >= 999u) return;
    if (nw_voxel_set(w, tx, ty, tz, NW_MAT_EMPTY)) {
        w->inventory[mat]++;
        w->energy_used += 0.5f;
    }
}

/* Place an inventoried voxel (v3.0); consumes one unit, needs an
 * empty target cell within reach. */
static void tool_place_inventory(NexusWorld *w, const NexusAction *act)
{
    int32_t tx, ty, tz;
    uint32_t mat = (uint32_t)(act->tool_param[3] + 0.5f);
    if (mat == 0 || mat > NW_MAT_SNOW) return;
    if (mat == NW_MAT_WATER || mat == NW_MAT_FIRE || mat == NW_MAT_HAZARD) return;
    if (w->inventory[mat] == 0) return;
    action_target_cell(w, act, &tx, &ty, &tz);
    if (!target_in_reach(w, tx, ty, tz)) return;
    if (nw_voxel_get(w, tx, ty, tz) != NW_MAT_EMPTY) return;
    if (nw_voxel_set(w, tx, ty, tz, mat)) {
        w->inventory[mat]--;
        w->energy_used += 1.0f;
    }
}

/* Ignite a flammable target voxel (v3.0). */
static void tool_ignite(NexusWorld *w, const NexusAction *act)
{
    int32_t tx, ty, tz;
    int mat;
    action_target_cell(w, act, &tx, &ty, &tz);
    if (!target_in_reach(w, tx, ty, tz)) return;
    mat = nw_voxel_get(w, tx, ty, tz);
    if (mat != NW_MAT_WOOD && mat != NW_MAT_LEAF) return;
    if (nw_voxel_set(w, tx, ty, tz, NW_MAT_FIRE)) {
        nw_set_burn(w, tx, ty, tz, mat == NW_MAT_LEAF ? (uint8_t)22 : (uint8_t)110);
        w->energy_used += 1.0f;
    }
}

/* Spawn a wandering creature body (v3.0). */
static void tool_spawn_creature(NexusWorld *w, const NexusAction *act)
{
    float fwd[3], right[3], base[3], half[3] = {0.35f, 0.45f, 0.35f};
    int lift;
    agent_basis(w, fwd, right);
    (void)right;
    base[0] = w->entities[0].pos[0] + fwd[0] * 2.0f + act->tool_param[0];
    base[1] = w->entities[0].pos[1] + act->tool_param[1];
    base[2] = w->entities[0].pos[2] + fwd[2] * 2.0f + act->tool_param[2];
    if (base[1] == w->entities[0].pos[1]) base[1] = 0.5f;
    for (lift = 0; lift < 8; lift++) {
        float p[3];
        p[0] = base[0]; p[1] = base[1] + (float)lift * 1.02f; p[2] = base[2];
        if (aabb_free(w, p, half)) {
            (void)nw_spawn_entity(w, NW_ENTITY_CREATURE, NW_MAT_ACTUATOR, p, half);
            w->energy_used += 5.0f;
            return;
        }
    }
}

static void tool_weld(NexusWorld *w)
{
    int32_t ia = nearest_entity(w, w->entities[0].pos, 3.5f, 1);
    int32_t ib = -1;
    uint32_t k;
    float bd = 1e30f;
    NwEntity *a, *b;
    float mn[3], mx[3];
    int d;
    if (ia < 0) return;
    a = &w->entities[ia];
    for (k = 1; k < w->entity_count; k++) {
        float dd;
        if ((int32_t)k == ia) continue;
        dd = dist3(a->pos, w->entities[k].pos);
        if (dd < bd) { bd = dd; ib = (int32_t)k; }
    }
    if (ib < 0) return;
    b = &w->entities[ib];
    /* must be near-touching (expanded AABBs within 0.75 m centre gap) */
    if (bd > (a->half[0]+b->half[0]+a->half[1]+b->half[1]+a->half[2]+b->half[2]) * 0.5f + 1.0f)
        return;
    for (d = 0; d < 3; d++) {
        float amin = a->pos[d] - a->half[d], amax = a->pos[d] + a->half[d];
        float bmin = b->pos[d] - b->half[d], bmax = b->pos[d] + b->half[d];
        mn[d] = amin < bmin ? amin : bmin;
        mx[d] = amax > bmax ? amax : bmax;
    }
    /* compound-body merge: union AABB + summed mass, no stiff springs */
    a->pos[0] = (mn[0]+mx[0]) * 0.5f;
    a->pos[1] = (mn[1]+mx[1]) * 0.5f;
    a->pos[2] = (mn[2]+mx[2]) * 0.5f;
    a->half[0] = (mx[0]-mn[0]) * 0.5f;
    a->half[1] = (mx[1]-mn[1]) * 0.5f;
    a->half[2] = (mx[2]-mn[2]) * 0.5f;
    if (b->material == NW_MAT_METAL || a->material == NW_MAT_METAL) a->material = NW_MAT_METAL;
    a->kind = NW_ENTITY_COMPOUND;
    a->flags |= NW_FLAG_WELDED;
    a->flags &= ~NW_FLAG_SLEEPING;
    /* refresh mass with heavier material if partner was denser */
    nw_refresh_mass(a);
    memcpy(a->prev, a->pos, sizeof(a->pos));
    nw_remove_entity_at(w, (uint32_t)ib);
    /* note: if ib < ia the swap-remove moved `a`; recompute is unnecessary
     * because we already wrote through the pre-removal pointer only. */
    w->energy_used += 2.0f;
}

static void tool_wire(NexusWorld *w, const NexusAction *act)
{
    float lvl = act->signal_out ? (float)act->signal_out : 1.0f;
    int32_t cx, cy, cz;
    NwChunk *c;
    w->signal_sticky = lvl;
    cx = (int32_t)floorf(w->entities[0].pos[0] / 16.0f);
    cy = (int32_t)floorf(w->entities[0].pos[1] / 16.0f);
    cz = (int32_t)floorf(w->entities[0].pos[2] / 16.0f);
    /* floor-division chunk coords for negative positions: adjust */
    if (w->entities[0].pos[0] < 0.0f && cx * 16 != (int32_t)w->entities[0].pos[0]) { /* scan fallback below */ }
    c = nw_chunk_find(w, cx, cy, cz);
    if (!c) {
        /* brute-force nearest chunk fallback (keeps wiring robust) */
        float bd = 1e30f;
        uint32_t i;
        for (i = 0; i < w->chunk_count; i++) {
            float cc[3], d;
            cc[0] = (float)w->chunks[i]->c[0] * 16.0f + 8.0f;
            cc[1] = (float)w->chunks[i]->c[1] * 16.0f + 8.0f;
            cc[2] = (float)w->chunks[i]->c[2] * 16.0f + 8.0f;
            d = dist3(w->entities[0].pos, cc);
            if (d < bd) { bd = d; c = w->chunks[i]; }
        }
        if (bd > 24.0f) c = NULL;
    }
    if (c) {
        NwChunk *wc = nw_chunk_cow(w, c);
        if (wc) { wc->sig = (uint8_t)(lvl > 255.0f ? 255 : (uint8_t)lvl); wc->dirty = 1; }
    }
    w->energy_used += 1.0f;
}

static void tool_repair(NexusWorld *w)
{
    uint32_t i;
    for (i = 1; i < w->entity_count; i++) {
        if (dist3(w->entities[0].pos, w->entities[i].pos) < 4.0f) {
            w->entities[i].stress_ticks = 0;
            w->entities[i].repaired = 60.0f;
            w->entities[i].stress_ratio = 0.0f;
        }
    }
    w->energy_used += 1.0f;
}

static void tool_rotate(NexusWorld *w)
{
    /* Yaw-only quarter-turn of the held block (or the nearest block):
     * swaps X/Z half-extents so elongated compounds can be re-oriented
     * to span gaps in either axis. Wake the body after the turn. */
    NwEntity *e = NULL;
    float tmp;
    if (w->has_held) {
        int32_t idx = nw_entity_index_by_id(w, w->held_id);
        if (idx >= 0) e = &w->entities[idx];
    }
    if (!e) {
        int32_t idx = nearest_entity(w, w->entities[0].pos, 3.5f, 1);
        if (idx >= 0) e = &w->entities[idx];
    }
    if (!e) return;
    tmp = e->half[0]; e->half[0] = e->half[2]; e->half[2] = tmp;
    e->yaw += 1.5707963f;
    if (e->yaw > 3.14159265f) e->yaw -= 6.2831853f;
    e->flags &= ~NW_FLAG_SLEEPING;
    e->sleep_ticks = 0;
    w->energy_used += 1.0f;
}

static void tool_blast(NexusWorld *w, const NexusAction *act)
{
    /* Carve a sphere of voxels and fling nearby loose bodies. Centre is
     * 3 m ahead of the agent plus tool_param xyz offset; radius comes
     * from tool_param[3] (default 2 m, clamped 0.5..4). Deterministic:
     * cells visited in fixed lexicographic order, bodies in index order. */
    float fwd[3], right[3], c[3];
    float radius = act->tool_param[3];
    int32_t x0, x1, y0, y1, z0, z1, x, y, z;
    uint32_t i;
    agent_basis(w, fwd, right);
    (void)right;
    if (!(radius > 0.0f)) radius = 2.0f;
    if (radius > 4.0f) radius = 4.0f;
    if (radius < 0.5f) radius = 0.5f;
    c[0] = w->entities[0].pos[0] + fwd[0] * 3.0f + act->tool_param[0];
    c[1] = w->entities[0].pos[1] + act->tool_param[1];
    c[2] = w->entities[0].pos[2] + fwd[2] * 3.0f + act->tool_param[2];
    x0 = (int32_t)floorf(c[0] - radius); x1 = (int32_t)floorf(c[0] + radius);
    y0 = (int32_t)floorf(c[1] - radius); y1 = (int32_t)floorf(c[1] + radius);
    z0 = (int32_t)floorf(c[2] - radius); z1 = (int32_t)floorf(c[2] + radius);
    for (y = y0; y <= y1; y++)
        for (z = z0; z <= z1; z++)
            for (x = x0; x <= x1; x++) {
                float dx = (float)x + 0.5f - c[0];
                float dy = (float)y + 0.5f - c[1];
                float dz = (float)z + 0.5f - c[2];
                if (dx*dx + dy*dy + dz*dz <= radius * radius)
                    (void)nw_voxel_set(w, x, y, z, NW_MAT_EMPTY);
            }
    for (i = 1; i < w->entity_count; i++) {
        NwEntity *e = &w->entities[i];
        float dx, dy, dz, d, fall;
        if (e->flags & NW_FLAG_HELD) continue;
        dx = e->pos[0] - c[0]; dy = e->pos[1] - c[1]; dz = e->pos[2] - c[2];
        d = sqrtf(dx*dx + dy*dy + dz*dz);
        if (d > radius + 1.0f || d < 1e-6f) continue;
        fall = 1.0f - d / (radius + 1.0f);
        e->vel[0] += (dx / d) * 8.0f * fall;
        e->vel[1] += (dy / d) * 8.0f * fall + 2.0f * fall;
        e->vel[2] += (dz / d) * 8.0f * fall;
        e->flags &= ~NW_FLAG_SLEEPING;
        e->sleep_ticks = 0;
    }
    w->energy_used += radius * 2.0f;
}

static void tool_rope(NexusWorld *w, const NexusAction *act)
{
    /* Toggle a rope between the nearest loose block and either the agent
     * (default grapple) or that block's nearest neighbour
     * (tool_param[0] > 0.5). Rest length = 60% of the current centre
     * distance (min 0.8 m): slack until taut, then XPBD pulls it tight. */
    int32_t ia = nearest_entity(w, w->entities[0].pos, 3.5f, 1);
    NwEntity *a;
    uint32_t b_id;
    float d, rest;
    uint32_t ji;
    if (ia < 0) return;
    a = &w->entities[ia];
    if (act->tool_param[0] > 0.5f) {
        int32_t ib = -1;
        float bd = 1e30f;
        uint32_t k;
        for (k = 0; k < w->entity_count; k++) {
            float dd;
            if ((int32_t)k == ia) continue;
            dd = dist3(a->pos, w->entities[k].pos);
            if (dd < bd) { bd = dd; ib = (int32_t)k; }
        }
        if (ib < 0) return;
        b_id = w->entities[ib].id;
        d = bd;
    } else {
        b_id = 0u; /* the agent */
        d = dist3(a->pos, w->entities[0].pos);
    }
    for (ji = 0; ji < w->joint_count; ji++) {
        if ((w->joints[ji].a_id == a->id && w->joints[ji].b_id == b_id) ||
            (w->joints[ji].b_id == a->id && w->joints[ji].a_id == b_id)) {
            w->joints[ji] = w->joints[w->joint_count - 1];
            w->joint_count--;
            w->energy_used += 1.0f;
            return;
        }
    }
    if (w->joint_count >= w->joint_cap) return;
    rest = d * 0.6f;
    if (rest < 0.8f) rest = 0.8f;
    w->joints[w->joint_count].a_id = a->id;
    w->joints[w->joint_count].b_id = b_id;
    w->joints[w->joint_count].rest = rest;
    w->joints[w->joint_count].pad = 0;
    w->joint_count++;
    a->flags &= ~NW_FLAG_SLEEPING;
    w->energy_used += 1.0f;
}

void nw_exec_tool(NexusWorld *w, const NexusAction *act)
{
    if (!w->entity_count) return;
    switch (act->tool_op) {
    case NW_TOOL_GRAB_DROP:     tool_grab(w); w->energy_used += 0.0f; break;
    case NW_TOOL_SPAWN_BLOCK:   tool_spawn(w, act); break;
    case NW_TOOL_SCULPT_VOXEL:  tool_sculpt(w, act); break;
    case NW_TOOL_WELD_MERGE:    tool_weld(w); break;
    case NW_TOOL_WIRE_SIGNAL:   tool_wire(w, act); break;
    case NW_TOOL_REPAIR_STRESS: tool_repair(w); break;
    case NW_TOOL_ROTATE:        tool_rotate(w); break;
    case NW_TOOL_BLAST:         tool_blast(w, act); break;
    case NW_TOOL_ROPE:          tool_rope(w, act); break;
    case NW_TOOL_COLLECT:         tool_collect(w, act); break;
    case NW_TOOL_PLACE_INVENTORY:  tool_place_inventory(w, act); break;
    case NW_TOOL_SPAWN_CREATURE:  tool_spawn_creature(w, act); break;
    case NW_TOOL_IGNITE:          tool_ignite(w, act); break;
    default: break;
    }
}
