/*
 * local_occ.c -- 512-byte egocentric 16^3 occupancy cube builder plus
 * proprioception / telemetry / full-observation assembly.
 */
#include "../internal.h"

static void occ_set_bit(NexusObs *obs, int lx, int ly, int lz)
{
    uint32_t bit = (uint32_t)(lx + 16 * ly + 256 * lz);
    obs->occ_16x16x16[bit >> 6] |= (1ULL << (bit & 63));
}

static int32_t floordiv16_occ(int32_t v)
{
    return (v >= 0) ? (v >> 4) : -(((-v) + 15) >> 4);
}

void nw_build_occ(const NexusWorld *w, NexusObs *obs)
{
    int32_t bx, by, bz;
    uint32_t i;
    if (!w->entity_count || !obs) return;
    memset(obs->occ_16x16x16, 0, sizeof(obs->occ_16x16x16));
    bx = (int32_t)floorf(w->entities[0].pos[0]) - 8;
    by = (int32_t)floorf(w->entities[0].pos[1]) - 8;
    bz = (int32_t)floorf(w->entities[0].pos[2]) - 8;
    /* entities: stamp each AABB's cell range (<= a few cells per block) */
    for (i = 1; i < w->entity_count; i++) {
        const NwEntity *e = &w->entities[i];
        int32_t x0 = (int32_t)floorf(e->pos[0] - e->half[0]) - bx;
        int32_t x1 = (int32_t)floorf(e->pos[0] + e->half[0]) - bx;
        int32_t y0 = (int32_t)floorf(e->pos[1] - e->half[1]) - by;
        int32_t y1 = (int32_t)floorf(e->pos[1] + e->half[1]) - by;
        int32_t z0 = (int32_t)floorf(e->pos[2] - e->half[2]) - bz;
        int32_t z1 = (int32_t)floorf(e->pos[2] + e->half[2]) - bz;
        int32_t lx, ly, lz;
        if (x0 < 0) x0 = 0;
        if (y0 < 0) y0 = 0;
        if (z0 < 0) z0 = 0;
        if (x1 > 15) x1 = 15;
        if (y1 > 15) y1 = 15;
        if (z1 > 15) z1 = 15;
        {
            int stamped = 0;
            for (lz = z0; lz <= z1; lz++)
            for (ly = y0; ly <= y1; ly++)
            for (lx = x0; lx <= x1; lx++) {
                float cx = (float)(bx + lx) + 0.5f;
                float cy = (float)(by + ly) + 0.5f;
                float cz = (float)(bz + lz) + 0.5f;
                if (cx >= e->pos[0] - e->half[0] && cx <= e->pos[0] + e->half[0] &&
                    cy >= e->pos[1] - e->half[1] && cy <= e->pos[1] + e->half[1] &&
                    cz >= e->pos[2] - e->half[2] && cz <= e->pos[2] + e->half[2]) {
                    occ_set_bit(obs, (int)lx, (int)ly, (int)lz);
                    stamped = 1;
                }
            }
            if (!stamped) { /* sub-cell body straddling corners (v3.0):
                              stamp the cell containing its centre */
                int32_t clx = (int32_t)floorf(e->pos[0]) - bx;
                int32_t cly = (int32_t)floorf(e->pos[1]) - by;
                int32_t clz = (int32_t)floorf(e->pos[2]) - bz;
                if (clx >= 0 && clx <= 15 && cly >= 0 && cly <= 15 &&
                    clz >= 0 && clz <= 15)
                    occ_set_bit(obs, (int)clx, (int)cly, (int)clz);
            }
        }
    }
    /* voxels: walk only chunks overlapping the cube (no per-cell hash) */
    {
        int32_t cx0 = floordiv16_occ(bx), cx1 = floordiv16_occ(bx + 15);
        int32_t cy0 = floordiv16_occ(by), cy1 = floordiv16_occ(by + 15);
        int32_t cz0 = floordiv16_occ(bz), cz1 = floordiv16_occ(bz + 15);
        int32_t cx, cy, cz;
        for (cz = cz0; cz <= cz1; cz++)
        for (cy = cy0; cy <= cy1; cy++)
        for (cx = cx0; cx <= cx1; cx++) {
            const NwChunk *c = nw_chunk_find(w, cx, cy, cz);
            int lx, ly, lz;
            if (!c) continue;
            for (lz = 0; lz < 16; lz++) {
                int32_t oz = cz * 16 + lz - bz;
                if (oz < 0 || oz > 15) continue;
                for (ly = 0; ly < 16; ly++) {
                    int32_t oy = cy * 16 + ly - by;
                    if (oy < 0 || oy > 15) continue;
                    for (lx = 0; lx < 16; lx++) {
                        int32_t ox = cx * 16 + lx - bx;
                        int mat;
                        if (ox < 0 || ox > 15) continue;
                        mat = c->vox[lx + 16 * lz + 256 * ly];
                        if (mat == NW_MAT_WATER || mat == NW_MAT_FIRE
                                ? 1 /* fluid/flames occupy their cell in the cube */
                                : mat == NW_MAT_DOOR
                                ? !nw_door_powered(w, cx * 16 + lx, cy * 16 + ly, cz * 16 + lz)
                                : nw_mat_solid_for_chunk(w, c, mat))
                            occ_set_bit(obs, (int)ox, (int)oy, (int)oz);
                    }
                }
            }
        }
    }
}

static uint16_t encode_oct(const float n[3])
{
    /* Standard octahedral encoding: project onto the L1 octahedron,
     * fold the lower hemisphere, then map [-1,1] to bytes. */
    float s = fabsf(n[0]) + fabsf(n[1]) + fabsf(n[2]);
    float px, py, pz, u, v;
    uint32_t uu, vv;
    if (s < 1e-9f) return 0;
    px = n[0] / s; py = n[1] / s; pz = n[2] / s;
    if (pz < 0.0f) {
        float ox = px, oy = py;
        px = (1.0f - fabsf(oy)) * (ox >= 0.0f ? 1.0f : -1.0f);
        py = (1.0f - fabsf(ox)) * (oy >= 0.0f ? 1.0f : -1.0f);
    }
    u = px * 0.5f + 0.5f;
    v = py * 0.5f + 0.5f;
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    uu = (uint32_t)(u * 255.0f + 0.5f);
    vv = (uint32_t)(v * 255.0f + 0.5f);
    return (uint16_t)(uu | (vv << 8));
}

static void fill_raycast(NexusWorld *w, NexusObs *obs)
{
    float fwd[3], right[3], up[3], origin[3];
    float tan_h = 1.0f;                    /* 90 deg horizontal FOV */
    float tan_v = 1.0f * (float)NW_OBS_H / (float)NW_OBS_W * 49.0f / 50.0f;
    uint32_t px, py;
    nw_agent_forward(w, fwd);
    /* right = (cos yaw, 0, -sin yaw); up = fwd x right (normalised below) */
    right[0] = cosf(w->yaw); right[1] = 0.0f; right[2] = -sinf(w->yaw);
    up[0] = fwd[1] * right[2] - fwd[2] * right[1];
    up[1] = fwd[2] * right[0] - fwd[0] * right[2];
    up[2] = fwd[0] * right[1] - fwd[1] * right[0];
    {
        float l = sqrtf(up[0]*up[0] + up[1]*up[1] + up[2]*up[2]);
        if (l > 1e-6f) { up[0] /= l; up[1] /= l; up[2] /= l; }
    }
    origin[0] = w->entities[0].pos[0] + fwd[0] * 0.35f;
    origin[1] = w->entities[0].pos[1] + 0.65f + fwd[1] * 0.35f;
    origin[2] = w->entities[0].pos[2] + fwd[2] * 0.35f;
    tan_v = tan_h * 0.75f; /* 4:3-ish vertical FOV within 64x64 (square pixels) */
    nw_raycast_fan_begin(w); /* level-2 superchunk table (v3.3.1) */
    for (py = 0; py < NW_OBS_H; py++) {
        for (px = 0; px < NW_OBS_W; px++) {
            float ndx = (2.0f * ((float)px + 0.5f) / (float)NW_OBS_W - 1.0f) * tan_h;
            float ndy = (1.0f - 2.0f * ((float)py + 0.5f) / (float)NW_OBS_H) * tan_v;
            float dir[3];
            float t = 0.0f, nrm[3] = {0, 0, 0};
            int32_t mat = 0;
            uint32_t eid = 0, idx;
            int32_t eidx = -1;
            float len;
            uint32_t scheck;
            dir[0] = fwd[0] + right[0] * ndx + up[0] * ndy;
            dir[1] = fwd[1] + right[1] * ndx + up[1] * ndy;
            dir[2] = fwd[2] + right[2] * ndx + up[2] * ndy;
            len = sqrtf(dir[0]*dir[0] + dir[1]*dir[1] + dir[2]*dir[2]);
            if (len < 1e-9f) continue;
            dir[0] /= len; dir[1] /= len; dir[2] /= len;
            idx = py * NW_OBS_W + px;
            {
                int sample_pk = ((idx & 63u) == 0); /* 1/64 sampled timing */
                int hit = nw_raycast(w, origin, dir, NW_FAR_DEPTH, &t, &mat, nrm, &eid, &eidx);
                uint64_t pk1 = sample_pk ? nw_now_cycles() : 0;
                if (hit) {
                uint32_t stress_q = 0;
                obs->depth[idx] = t;
                obs->normal_oct[idx] = encode_oct(nrm);
                obs->semantic[idx] = (uint8_t)(mat > 255 ? 255 : mat);
                if (eidx >= 0) { /* index carried by the sweep (v3.3.1) */
                    float sr = w->entities[eidx].stress_ratio;
                    if (sr > 0.0f) {
                        stress_q = (uint32_t)(sr * 15.0f);
                        if (stress_q > 15) stress_q = 15;
                    }
                }
                scheck = (uint32_t)nw_mat_affordance((uint32_t)mat);
                obs->stress_afford[idx] = (uint8_t)((stress_q << 4) | (scheck & 15u));
                }
                if (sample_pk) w->perf_rc_pack_cycles += nw_now_cycles() - pk1;
            }
        }
    }
    nw_raycast_fan_end(w);
}

void nw_fill_obs(NexusWorld *w, NexusObs *obs, uint32_t obs_flags,
                 float reward_accum, uint32_t done_reason)
{
    const NwEntity *a;
    uint32_t i, sleeping = 0, above_agent = 0;
    float *pr, *te;
    int k;
    if (!obs) return;
    memset(obs, 0, sizeof(NexusObs));
    if (!w || !w->entity_count) { obs->state_hash = w ? nw_hash_world(w) : 0; return; }
    a = &w->entities[0];
    /* defaults for a skipped raycast */
    for (i = 0; i < NW_OBS_PIXELS; i++) obs->depth[i] = NW_FAR_DEPTH;
    nw_build_occ(w, obs);
    if (obs_flags & NW_OBS_FLAG_FULL_RAY) fill_raycast(w, obs);

    pr = obs->proprio;
    memset(pr, 0, NW_PROPRIO_DIM * sizeof(float));
    pr[0] = w->yaw; pr[1] = w->pitch;
    pr[2] = a->pos[0]; pr[3] = a->pos[1]; pr[4] = a->pos[2];
    pr[5] = a->vel[0]; pr[6] = a->vel[1]; pr[7] = a->vel[2];
    pr[8] = a->grounded ? 1.0f : 0.0f;
    pr[10] = w->has_held ? (float)w->held_id : -1.0f;
    if (w->has_held) {
        int32_t hi = nw_entity_index_by_id(w, w->held_id);
        if (hi >= 0) pr[11] = w->entities[hi].mass;
    }
    pr[12] = 100.0f - w->energy_used; if (pr[12] < 0.0f) pr[12] = 0.0f;
    pr[13] = w->agent_com_margin;
    pr[14] = w->signal_current > 0.0f ? w->signal_current : w->signal_sticky;
    pr[15] = (float)w->tick / 3600.0f;
    {
        float fwd[3];
        nw_agent_forward(w, fwd);
        pr[16] = fwd[0]; pr[17] = fwd[2];
        pr[18] = fwd[1];
    }
    pr[19] = sqrtf(a->vel[0]*a->vel[0] + a->vel[1]*a->vel[1] + a->vel[2]*a->vel[2]);
    pr[23] = w->hazard_damage; /* v2.2: accumulated hazard damage (25 = fatal) */
    { /* v2.4 sun elevation, dimmed by cloud cover (v3.0) */
        float sun = sinf(6.2831853f * w->time_frac);
        float cloud = 0.0f;
        if (w->weather == NW_WEATHER_RAIN) cloud = 0.3f;
        else if (w->weather == NW_WEATHER_STORM) cloud = 0.6f;
        else if (w->weather == NW_WEATHER_SNOW) cloud = 0.15f;
        pr[24] = sun * (1.0f - cloud * w->weather_intensity);
    }
    { /* v3.0 inventory + weather + population channels */
        uint32_t mi, ci, creatures = 0, fires = 0;
        for (mi = 1; mi <= NW_MAT_SNOW; mi++)
            pr[24 + mi] = (float)w->inventory[mi];
        pr[37] = (float)w->weather;
        pr[38] = w->weather_intensity;
        for (ci = 1; ci < w->entity_count; ci++)
            if (w->entities[ci].kind == NW_ENTITY_CREATURE) creatures++;
        pr[39] = (float)creatures;
        for (ci = 0; ci < w->chunk_count; ci++) fires += w->chunks[ci]->fire_count;
        pr[40] = (float)fires;
    }
    /* pr[20..22] last move input is not retained by the sim tick; reserved */

    te = obs->telemetry;
    memset(te, 0, NW_TELEMETRY_DIM * sizeof(float));
    for (i = 1; i < w->entity_count; i++) {
        if (w->entities[i].flags & NW_FLAG_SLEEPING) sleeping++;
        if (w->entities[i].pos[1] > a->pos[1] &&
            fabsf(w->entities[i].pos[0] - a->pos[0]) < 1.5f &&
            fabsf(w->entities[i].pos[2] - a->pos[2]) < 1.5f) above_agent++;
    }
    te[0] = w->slip_impulse;
    te[1] = w->peak_stress_ratio;
    te[2] = w->enclosure_score;
    te[3] = 1.0f - w->enclosure_score;
    if (w->hazard_proximity > te[3]) te[3] = w->hazard_proximity;
    te[4] = w->delta_energy;
    te[5] = w->min_com_margin;
    te[6] = (float)w->fractured_count;
    te[7] = pr[14];
    te[8] = w->nearest_defect_dist;
    te[9] = w->energy_used;
    te[10] = (float)sleeping;
    te[11] = pr[10];
    te[12] = w->goal.term_count ? w->goal_progress[0] : 0.0f;
    te[13] = (float)above_agent;
    te[14] = w->peak_stress_tick;
    te[15] = (float)w->lightning / 6.0f; /* v3.0 lightning flash 0..1 */
    (void)k;

    obs->reward = reward_accum;
    obs->done_reason = done_reason;
    obs->tick = w->tick;
    obs->state_hash = nw_hash_world(w);
}
