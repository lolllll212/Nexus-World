/*
 * chunk_world.c -- sparse 16^3 voxel chunks, materials, entity slab helpers.
 * Voxel (x,y,z) occupies [x,x+1)^3. Chunk-local index = lx + 16*lz + 256*ly.
 */
#include "../internal.h"

static const float kDensity[NW_MAT_SNOW + 1] = {
    0.0f, 45.0f, 12.0f, 70.0f, 8.0f, 10.0f, 25.0f, 15.0f, 30.0f, 0.0f,
    0.0f, 4.0f, 6.0f
};
/* kg-force per m^2 of supported footprint at stress ratio 1.0 */
static const float kYield[NW_MAT_SNOW + 1] = {
    1e30f, 400.0f, 120.0f, 800.0f, 10.0f, 40.0f, 150.0f, 30.0f, 5.0f, 0.0f,
    1e30f, 25.0f, 20.0f
};
static const float kAfford[NW_MAT_SNOW + 1] = {
    0.0f, 6.0f, 10.0f, 4.0f, 14.0f, 12.0f, 8.0f, 7.0f, 15.0f, 13.0f,
    15.0f, 2.0f, 1.0f
};
/* coefficient of restitution for landing impacts (v2.2) */
static const float kRestitution[NW_MAT_SNOW + 1] = {
    0.0f, 0.15f, 0.05f, 0.25f, 0.0f, 0.0f, 0.1f, 0.1f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f
};
static const float kColor[NW_MAT_SNOW + 1][3] = {
    {0, 0, 0}, {0.45f, 0.45f, 0.48f}, {0.72f, 0.5f, 0.25f},
    {0.55f, 0.6f, 0.7f}, {1.0f, 0.85f, 0.2f}, {0.2f, 0.9f, 0.9f},
    {0.9f, 0.35f, 0.2f}, {0.4f, 0.8f, 0.3f}, {1.0f, 0.45f, 0.05f},
    {0.2f, 0.4f, 1.0f}, {1.0f, 0.55f, 0.1f}, {0.25f, 0.6f, 0.25f},
    {0.95f, 0.97f, 1.0f}
};

float nw_mat_density(uint32_t mat)   { return mat <= NW_MAT_SNOW ? kDensity[mat] : 20.0f; }
float nw_mat_yield(uint32_t mat)     { return mat <= NW_MAT_SNOW ? kYield[mat] : 100.0f; }
float nw_mat_affordance(uint32_t mat){ return mat <= NW_MAT_SNOW ? kAfford[mat] : 5.0f; }
float nw_mat_restitution(uint32_t mat){ return mat <= NW_MAT_SNOW ? kRestitution[mat] : 0.0f; }
void nw_mat_color(uint32_t mat, float rgb[3])
{
    int k;
    if (mat > NW_MAT_SNOW) mat = NW_MAT_WOOD;
    for (k = 0; k < 3; k++) rgb[k] = kColor[mat][k];
}

static int floordiv16(int32_t v)
{
    /* floor division by 16 for possibly-negative world coords */
    return (v >= 0) ? (v >> 4) : -(((-v) + 15) >> 4);
}
static int local16(int32_t v) { int r = v & 15; return r < 0 ? r + 16 : r; }

NwChunk *nw_chunk_find(const NexusWorld *w0, int32_t cx, int32_t cy, int32_t cz)
{
    NexusWorld *w = (NexusWorld *)w0; /* cache/counters are mutable diagnostics */
    uint32_t cap, h;
    if (!w || !w->slots || !w->slot_cap) return NULL;
    w->perf_chunk_lookups++;
    /* v3.1 one-entry page cache: voxel scans mostly stay inside one page */
    if (w->chunk_cache_valid && w->chunk_cache_c[0] == cx &&
        w->chunk_cache_c[1] == cy && w->chunk_cache_c[2] == cz) {
        if (w->chunk_cache_present) w->perf_chunk_hits++;
        return w->chunk_cache;
    }
    cap = w->slot_cap;
    h = ((uint32_t)cx * 0x8da6b343u) ^ ((uint32_t)cy * 0xd8163841u) ^ ((uint32_t)cz * 0xcb1ab31fu);
    h ^= h >> 16;
    h &= (cap - 1);
    while (w->slots[h]) {
        NwChunk *c = w->slots[h];
        if (c->c[0] == cx && c->c[1] == cy && c->c[2] == cz) {
            w->chunk_cache = c;
            w->chunk_cache_c[0] = cx; w->chunk_cache_c[1] = cy; w->chunk_cache_c[2] = cz;
            w->chunk_cache_present = 1; w->chunk_cache_valid = 1;
            return c;
        }
        h = (h + 1) & (cap - 1);
    }
    w->chunk_cache = NULL;
    w->chunk_cache_c[0] = cx; w->chunk_cache_c[1] = cy; w->chunk_cache_c[2] = cz;
    w->chunk_cache_present = 0; w->chunk_cache_valid = 1;
    return NULL;
}

NwChunk *nw_chunk_find_or_create(NexusWorld *w, int32_t cx, int32_t cy, int32_t cz)
{
    NwChunk *c = nw_chunk_find(w, cx, cy, cz);
    if (c) return c;
    if (w->chunk_count >= w->cfg.max_chunks) return NULL;
    c = nw_chunk_alloc(cx, cy, cz);
    if (!c) return NULL;
    w->chunks[w->chunk_count++] = c;
    nw_rebuild_slots(w);
    return c;
}

void nw_world_clear_chunks(NexusWorld *w)
{
    uint32_t i;
    w->chunk_cache_valid = 0;
    w->chunk_cache = NULL;
    for (i = 0; i < w->chunk_count; i++) nw_chunk_release(w->chunks[i]);
    w->chunk_count = 0;
    if (w->slots && w->slot_cap) memset(w->slots, 0, w->slot_cap * sizeof(NwChunk *));
}

int nw_voxel_get(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    NwChunk *c = nw_chunk_find(w, floordiv16(x), floordiv16(y), floordiv16(z));
    if (!c) return 0;
    return c->vox[local16(x) + 16 * local16(z) + 256 * local16(y)];
}

/* Public voxel read accessor (v3.3.1): exported for bridge/editor
 * tooling. Additive to the ABI (no layout change). */
int32_t nexus_world_voxel_get(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    if (!w) return 0;
    return (int32_t)nw_voxel_get(w, x, y, z);
}

int nw_voxel_set(NexusWorld *w, int32_t x, int32_t y, int32_t z, uint32_t mat)
{
    NwChunk *c = nw_chunk_find_or_create(w, floordiv16(x), floordiv16(y), floordiv16(z));
    int lx, ly, lz;
    size_t idx;
    if (!c) return (mat == NW_MAT_EMPTY) ? 1 : 0;
    c = nw_chunk_cow(w, c);
    if (!c) return 0;
    lx = local16(x); ly = local16(y); lz = local16(z);
    idx = (size_t)(lx + 16 * lz + 256 * ly);
    if (mat > NW_MAT_SNOW) mat = NW_MAT_WOOD;
    {
        uint8_t oldm = c->vox[idx];
        if (oldm == NW_MAT_WATER && mat != NW_MAT_WATER && c->water_count) c->water_count--;
        if (mat == NW_MAT_WATER && oldm != NW_MAT_WATER) c->water_count++;
        if (oldm == NW_MAT_SNOW && mat != NW_MAT_SNOW && c->snow_count) c->snow_count--;
        if (mat == NW_MAT_SNOW && oldm != NW_MAT_SNOW) c->snow_count++;
        if (oldm == NW_MAT_FIRE && mat != NW_MAT_FIRE && c->fire_count) c->fire_count--;
        if (mat == NW_MAT_FIRE && oldm != NW_MAT_FIRE) {
            c->fire_count++;
            c->burn[idx] = 40; /* default burn-down; spread overrides per fuel */
        } else if (mat != NW_MAT_FIRE && oldm == NW_MAT_FIRE) {
            c->burn[idx] = 0;
        }
        if ((oldm == NW_MAT_WIRE || oldm == NW_MAT_SENSOR || oldm == NW_MAT_ACTUATOR) &&
            !(mat == NW_MAT_WIRE || mat == NW_MAT_SENSOR || mat == NW_MAT_ACTUATOR) &&
            c->conductor_count) c->conductor_count--;
        if ((mat == NW_MAT_WIRE || mat == NW_MAT_SENSOR || mat == NW_MAT_ACTUATOR) &&
            !(oldm == NW_MAT_WIRE || oldm == NW_MAT_SENSOR || oldm == NW_MAT_ACTUATOR))
            c->conductor_count++;
        { /* raycast level-1 skipping (v3.3.1): doors count as blocking
           * (their solidity is signal-dependent, decided at hit time) */
            int ob = (oldm != NW_MAT_EMPTY && oldm != NW_MAT_WATER && oldm != NW_MAT_FIRE);
            int nb = (mat != NW_MAT_EMPTY && mat != NW_MAT_WATER && mat != NW_MAT_FIRE);
            if (ob && !nb && c->solid_count) c->solid_count--;
            else if (nb && !ob) c->solid_count++;
        }
    }
    c->vox[idx] = (uint8_t)mat;
    c->dirty = 1;
    return 1;
}

int nw_burn_at(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    NwChunk *c = nw_chunk_find(w, floordiv16(x), floordiv16(y), floordiv16(z));
    if (!c) return 0;
    return c->burn[local16(x) + 16 * local16(z) + 256 * local16(y)];
}

void nw_set_burn(NexusWorld *w, int32_t x, int32_t y, int32_t z, uint8_t ticks)
{
    NwChunk *c = nw_chunk_find_or_create(w, floordiv16(x), floordiv16(y), floordiv16(z));
    if (!c) return;
    c = nw_chunk_cow(w, c);
    if (!c) return;
    c->burn[local16(x) + 16 * local16(z) + 256 * local16(y)] = ticks;
    c->dirty = 1;
}

int nw_mat_solid_for_chunk(const NexusWorld *w, const NwChunk *c, int mat)
{
    float sig;
    if (mat == NW_MAT_EMPTY) return 0;
    if (mat == NW_MAT_WATER) return 0; /* fluid: flows, buoyifies, never blocks */
    if (mat == NW_MAT_FIRE) return 0;  /* flames: occupy space, never block */
    if (mat == NW_MAT_DOOR) {
        sig = w->signal_current;
        if (c && (float)c->sig > sig) sig = (float)c->sig;
        if (sig > 0.5f) return 0; /* powered door is open */
    }
    return 1;
}

int nw_chunk_solid_at(const NexusWorld *w, const NwChunk *c, int lx, int ly, int lz)
{
    int mat = c->vox[lx + 16 * lz + 256 * ly];
    if (mat == NW_MAT_DOOR) {
        int32_t wx = c->c[0] * 16 + lx, wy = c->c[1] * 16 + ly, wz = c->c[2] * 16 + lz;
        return !nw_door_powered(w, wx, wy, wz);
    }
    return nw_mat_solid_for_chunk(w, c, mat);
}

/* --------------------------------------------------------- signal nets */
/*
 * Per-voxel signal field, recomputed from scratch every tick (derived
 * state: excluded from the state hash and from hot-state serialisation,
 * rebuilt by nw_update_signals after load/reset):
 *   - SENSOR voxels emit 255 while any entity centre is within 2.0 m.
 *   - WIRE voxels in a chunk with an injector level (WIRE_SIGNAL tool =
 *     chunk->sig, or the agent's transient signal_current in its chunk)
 *     are sources at that level.
 *   - WIRE / ACTUATOR / SENSOR voxels conduct: level relaxes across the
 *     6-neighbourhood (crossing chunk boundaries) to a fixpoint.
 *   - DOOR voxels are open iff their own cell or any neighbour is powered.
 */
int nw_signal_at(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    NwChunk *c = nw_chunk_find(w, floordiv16(x), floordiv16(y), floordiv16(z));
    if (!c) return 0;
    return c->sigvox[local16(x) + 16 * local16(z) + 256 * local16(y)];
}

int nw_door_powered(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    static const int32_t d[7][3] = {
        {0,0,0},{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}
    };
    int i;
    for (i = 0; i < 7; i++) {
        int32_t nx = x + d[i][0], ny = y + d[i][1], nz = z + d[i][2];
        int mat = nw_voxel_get(w, nx, ny, nz);
        /* Only conductor cells carry meaningful signal; ignoring stale
         * field values on other materials keeps door logic correct even
         * for chunks whose field we decline to rewrite (CoW sharing). */
        if (mat == NW_MAT_WIRE || mat == NW_MAT_SENSOR || mat == NW_MAT_ACTUATOR) {
            if (nw_signal_at(w, nx, ny, nz) > 0) return 1;
        }
    }
    return 0;
}

typedef struct {
    int32_t x, y, z;
    uint8_t mat;
    int32_t lx, ly, lz;   /* chunk-local coords (v3.1: fast neighbour reads) */
    NwChunk *chunk;
} SigCell;

void nw_update_signals(NexusWorld *w)
{
    SigCell *cells = NULL;
    size_t ncells = 0, cap = 0, i;
    int32_t acx = 0, acy = 0, acz = 0;
    uint32_t ci;
    if (!w) return;
    for (ci = 0; ci < w->chunk_count; ci++) {
        NwChunk *c = w->chunks[ci];
        /* CoW forks share pages: the signal field is per-world derived
         * state, so never write it into a shared page -- clone first if
         * this chunk is shared and we are about to stamp it. Chunks with
         * no conductors (the vast majority) are skipped via the maintained
         * conductor_count -- no per-tick page scan. */
        int lx, ly, lz;
        if (!c->conductor_count) continue; /* field ignored via nw_door_powered */
        if (c->refcount > 1) c = nw_chunk_cow(w, c);
        if (!c) continue;
        memset(c->sigvox, 0, sizeof(c->sigvox));
        for (ly = 0; ly < 16; ly++)
        for (lz = 0; lz < 16; lz++)
        for (lx = 0; lx < 16; lx++) {
            uint8_t m = c->vox[lx + 16 * lz + 256 * ly];
            if (m == NW_MAT_WIRE || m == NW_MAT_SENSOR || m == NW_MAT_ACTUATOR) {
                if (ncells >= cap) { /* v3.1: grow-once per-world scratch */
                    size_t ncap = cap ? cap * 2 : 256;
                    SigCell *np = (SigCell *)nw_scratch(w, ncap * sizeof(SigCell));
                    if (!np) return;
                    cells = np; cap = ncap;
                }
                cells[ncells].x = c->c[0] * 16 + lx;
                cells[ncells].y = c->c[1] * 16 + ly;
                cells[ncells].z = c->c[2] * 16 + lz;
                cells[ncells].mat = m;
                cells[ncells].lx = lx; cells[ncells].ly = ly; cells[ncells].lz = lz;
                cells[ncells].chunk = c;
                ncells++;
            }
        }
    }
    w->perf_signal_cells += (uint64_t)ncells;
    if (ncells == 0) return;
    if (w->entity_count) {
        acx = floordiv16((int32_t)floorf(w->entities[0].pos[0]));
        acy = floordiv16((int32_t)floorf(w->entities[0].pos[1]));
        acz = floordiv16((int32_t)floorf(w->entities[0].pos[2]));
    }
    /* sources */
    for (i = 0; i < ncells; i++) {
        SigCell *s = &cells[i];
        NwChunk *c = s->chunk; /* v3.1: stored page, no hash lookup */
        uint8_t lvl = 0;
        if (!c) continue;
        if (s->mat == NW_MAT_SENSOR) {
            float cx = (float)s->x + 0.5f, cy = (float)s->y + 0.5f, cz = (float)s->z + 0.5f;
            uint32_t e;
            for (e = 0; e < w->entity_count; e++) {
                float dx = w->entities[e].pos[0] - cx;
                float dy = w->entities[e].pos[1] - cy;
                float dz = w->entities[e].pos[2] - cz;
                if (dx*dx + dy*dy + dz*dz <= 2.0f * 2.0f) { lvl = 255; break; }
            }
        } else if (s->mat == NW_MAT_WIRE) {
            lvl = c->sig;
            if (floordiv16(s->x) == acx && floordiv16(s->y) == acy && floordiv16(s->z) == acz &&
                w->signal_current > (float)lvl) {
                lvl = (uint8_t)(w->signal_current > 255.0f ? 255 : (uint8_t)w->signal_current);
            }
        }
        if (lvl) {
            c->sigvox[s->lx + 16 * s->lz + 256 * s->ly] = lvl;
        }
    }
    /* relaxation to fixpoint (bounded sweeps; wires are short by design) */
    {
        static const int32_t d[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
        int sweep;
        for (sweep = 0; sweep < 64; sweep++) {
            int changed = 0;
            for (i = 0; i < ncells; i++) {
                SigCell *s = &cells[i];
                int cur = s->chunk->sigvox[s->lx + 16 * s->lz + 256 * s->ly];
                int best = cur, k;
                for (k = 0; k < 6; k++) {
                    int32_t nlx = s->lx + d[k][0], nly = s->ly + d[k][1], nlz = s->lz + d[k][2];
                    int v;
                    if (nlx >= 0 && nlx < 16 && nly >= 0 && nly < 16 && nlz >= 0 && nlz < 16)
                        v = s->chunk->sigvox[nlx + 16 * nlz + 256 * nly];
                    else /* boundary: fall back to the hashed lookup (rare) */
                        v = nw_signal_at(w, s->x + d[k][0], s->y + d[k][1], s->z + d[k][2]);
                    if (v > best) best = v;
                }
                if (best > cur) {
                    s->chunk->sigvox[s->lx + 16 * s->lz + 256 * s->ly] = (uint8_t)best;
                    changed = 1;
                }
            }
            if (!changed) break;
        }
    }
}

int nw_voxel_solid(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    NwChunk *c = nw_chunk_find(w, floordiv16(x), floordiv16(y), floordiv16(z));
    if (!c) return 0;
    return nw_chunk_solid_at(w, c, local16(x), local16(y), local16(z));
}

/* ------------------------------------------------------------ entities */
void nw_refresh_mass(NwEntity *e)
{
    if (e->kind == NW_ENTITY_AGENT) {
        e->mass = 80.0f;
    } else {
        float vol = (2.0f * e->half[0]) * (2.0f * e->half[1]) * (2.0f * e->half[2]);
        float d = nw_mat_density(e->material);
        e->mass = vol * d;
        if (e->mass < 0.1f) e->mass = 0.1f;
    }
    e->inv_mass = (e->kind == NW_ENTITY_AGENT || e->mass <= 0.0f) ? 0.0f : 1.0f / e->mass;
}

NwEntity *nw_spawn_entity(NexusWorld *w, uint32_t kind, uint32_t mat,
                          const float pos[3], const float half[3])
{
    NwEntity *e;
    if (w->entity_count >= w->cfg.max_entities) return NULL;
    e = &w->entities[w->entity_count++];
    memset(e, 0, sizeof(*e));
    e->id = (kind == NW_ENTITY_AGENT) ? 0u : w->next_entity_id++;
    if (kind == NW_ENTITY_AGENT) w->next_entity_id = 1;
    e->kind = kind;
    e->material = mat;
    memcpy(e->pos, pos, sizeof(e->pos));
    memcpy(e->prev, pos, sizeof(e->pos));
    memcpy(e->half, half, sizeof(e->half));
    nw_refresh_mass(e);
    e->inv_mass = (kind == NW_ENTITY_AGENT) ? 0.0f : e->inv_mass;
    return e;
}

int32_t nw_entity_index_by_id(const NexusWorld *w, uint32_t id)
{
    uint32_t i;
    for (i = 0; i < w->entity_count; i++)
        if (w->entities[i].id == id) return (int32_t)i;
    return -1;
}

NwEntity *nw_entity_by_id(NexusWorld *w, uint32_t id)
{
    int32_t i = nw_entity_index_by_id(w, id);
    return i >= 0 ? &w->entities[i] : NULL;
}

void nw_remove_entity_at(NexusWorld *w, uint32_t idx)
{
    if (idx >= w->entity_count) return;
    if (w->has_held && w->entities[idx].id == w->held_id) {
        w->has_held = 0; w->held_id = 0;
    }
    if (idx + 1 < w->entity_count)
        w->entities[idx] = w->entities[w->entity_count - 1];
    w->entity_count--;
}

/* ------------------------------------------------------------ joints */
void nw_prune_joints(NexusWorld *w)
{
    uint32_t i = 0;
    while (i < w->joint_count) {
        if (nw_entity_index_by_id(w, w->joints[i].a_id) < 0 ||
            nw_entity_index_by_id(w, w->joints[i].b_id) < 0) {
            w->joints[i] = w->joints[w->joint_count - 1];
            w->joint_count--;
        } else {
            i++;
        }
    }
}

/* -------------------------------------------------------------- water */
/*
 * Cellular fluid over voxel water cells, one step per tick, processed
 * bottom-up in a fixed lexicographic order (deterministic; the sideways
 * direction rotates with the tick so pools spread evenly). Water only
 * flows into cells of already-allocated chunks, so it cannot grow the
 * world unboundedly. Movement priority: straight down, down-diagonals,
 * then sideways across a supported floor.
 */
typedef struct { int32_t x, y, z; uint8_t mat; } WaterCell;
static int water_cmp(const void *a, const void *b)
{
    const WaterCell *va = (const WaterCell *)a;
    const WaterCell *vb = (const WaterCell *)b;
    if (va->y != vb->y) return va->y < vb->y ? -1 : 1;
    if (va->x != vb->x) return va->x < vb->x ? -1 : 1;
    if (va->z != vb->z) return va->z < vb->z ? -1 : 1;
    return 0;
}

static int chunk_exists_at(const NexusWorld *w, int32_t x, int32_t y, int32_t z)
{
    return nw_chunk_find(w, floordiv16(x), floordiv16(y), floordiv16(z)) != NULL;
}

static void water_move(NexusWorld *w, int32_t x, int32_t y, int32_t z,
                       int32_t tx, int32_t ty, int32_t tz)
{
    (void)nw_voxel_set(w, tx, ty, tz, NW_MAT_WATER);
    (void)nw_voxel_set(w, x, y, z, NW_MAT_EMPTY);
}

static void cell_move(NexusWorld *w, int32_t x, int32_t y, int32_t z,
                      int32_t tx, int32_t ty, int32_t tz, uint32_t mat)
{
    (void)nw_voxel_set(w, tx, ty, tz, mat);
    (void)nw_voxel_set(w, x, y, z, NW_MAT_EMPTY);
}

/* ------------------------------------------------------- terrain gen */
static uint64_t sm64(uint64_t x)
{
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}
static int floordivn(int32_t v, int32_t d)
{
    return (v >= 0) ? (v / d) : -(((-v) + d - 1) / d);
}
static float terrain_grid(uint32_t seed, int32_t gx, int32_t gz, uint32_t maxh)
{
    uint64_t h = sm64((uint64_t)seed * 0xD6E8FEB86659FD93ULL +
                      (uint64_t)(uint32_t)gx * 0x9E3779B1ULL +
                      (uint64_t)(uint32_t)gz * 0xC2B2AE3DULL);
    return (float)(h % (uint64_t)(maxh + 1));
}

NwStatus nexus_world_gen_terrain(NexusWorld *w, uint32_t seed, uint32_t max_height)
{
    int32_t x, z;
    int32_t y;
    if (!w) return NW_ERR_INVALID_ARG;
    if (max_height > 4) max_height = 4;
    for (z = -16; z < 16; z++) {
        for (x = -16; x < 16; x++) {
            int32_t gx = floordivn(x, 4), gz = floordivn(z, 4);
            float fx = (float)(x - gx * 4) / 4.0f;
            float fz = (float)(z - gz * 4) / 4.0f;
            float sx = fx * fx * (3.0f - 2.0f * fx);
            float sz = fz * fz * (3.0f - 2.0f * fz);
            float h00 = terrain_grid(seed, gx, gz, max_height);
            float h10 = terrain_grid(seed, gx + 1, gz, max_height);
            float h01 = terrain_grid(seed, gx, gz + 1, max_height);
            float h11 = terrain_grid(seed, gx + 1, gz + 1, max_height);
            float hgt = (h00 * (1.0f - sx) + h10 * sx) * (1.0f - sz) +
                        (h01 * (1.0f - sx) + h11 * sx) * sz;
            float dcx = (float)x + 0.5f, dcz = (float)z + 0.5f;
            float dist = sqrtf(dcx * dcx + dcz * dcz);
            int32_t h;
            if (dist < 3.0f) {
                h = 0;
            } else if (dist < 6.0f) {
                float f = (dist - 3.0f) / 3.0f;
                f = f * f * (3.0f - 2.0f * f);
                h = (int32_t)(hgt * f + 0.5f);
            } else {
                h = (int32_t)(hgt + 0.5f);
            }
            if (h < 0) h = 0;
            if (h > (int32_t)max_height) h = (int32_t)max_height;
            for (y = -1; y <= (int32_t)max_height; y++) {
                uint32_t mat = (y < 0 || y < h) ? NW_MAT_STONE : NW_MAT_EMPTY;
                (void)nw_voxel_set(w, x, y, z, mat);
            }
        }
    }
    nw_update_signals(w);
    nw_update_stress(w);
    return NW_OK;
}

void nw_update_water(NexusWorld *w)
{
    WaterCell *cells = NULL;
    size_t n = 0, cap = 0, i;
    uint32_t ci;
    static const int32_t diag[4][3] = {{1,-1,0},{-1,-1,0},{0,-1,1},{0,-1,-1}};
    static const int32_t side[4][3] = {{1,0,0},{-1,0,0},{0,0,1},{0,0,-1}};
    if (!w) return;
    for (ci = 0; ci < w->chunk_count; ci++) {
        const NwChunk *c = w->chunks[ci];
        int lx, ly, lz;
        if (!c->water_count && !c->snow_count) continue; /* maintained counts */
        for (ly = 0; ly < 16; ly++)
        for (lz = 0; lz < 16; lz++)
        for (lx = 0; lx < 16; lx++) {
            uint8_t m = c->vox[lx + 16 * lz + 256 * ly];
            if (m != NW_MAT_WATER && m != NW_MAT_SNOW) continue;
            if (n >= cap) {
                size_t ncap = cap ? cap * 2 : 256;
                WaterCell *np = (WaterCell *)nw_scratch(w, ncap * sizeof(WaterCell));
                if (!np) return;
                cells = np; cap = ncap;
            }
            cells[n].x = c->c[0] * 16 + lx;
            cells[n].y = c->c[1] * 16 + ly;
            cells[n].z = c->c[2] * 16 + lz;
            cells[n].mat = m;
            n++;
        }
    }
    if (!n) return;
    qsort(cells, n, sizeof(WaterCell), water_cmp);
    for (i = 0; i < n; i++) {
        int32_t x = cells[i].x, y = cells[i].y, z = cells[i].z;
        int rot, moved = 0;
        int cur = nw_voxel_get(w, x, y, z);
        if (cur != NW_MAT_WATER && cur != NW_MAT_SNOW) continue; /* already moved */
        if (cur == NW_MAT_SNOW) {
            /* snow (v3.0): melts next to water, otherwise falls straight
             * down / down-diagonals and piles up where it lands. */
            static const int32_t nb[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
            int k, melt = 0;
            for (k = 0; k < 6; k++)
                if (nw_voxel_get(w, x + nb[k][0], y + nb[k][1], z + nb[k][2]) == NW_MAT_WATER) melt = 1;
            if (melt) { (void)nw_voxel_set(w, x, y, z, NW_MAT_WATER); continue; }
            if (chunk_exists_at(w, x, y - 1, z) && nw_voxel_get(w, x, y - 1, z) == NW_MAT_EMPTY &&
                !nw_voxel_solid(w, x, y - 1, z)) {
                cell_move(w, x, y, z, x, y - 1, z, NW_MAT_SNOW);
                continue;
            }
            rot = (int)((w->tick + (uint64_t)(x * 31 + z * 17)) & 3);
            for (k = 0; k < 4 && !moved; k++) {
                int32_t tx = x + diag[(rot + k) & 3][0];
                int32_t tz = z + diag[(rot + k) & 3][2];
                if (nw_voxel_get(w, tx, y - 1, tz) == NW_MAT_EMPTY &&
                    chunk_exists_at(w, tx, y - 1, tz) &&
                    (nw_voxel_get(w, tx, y, tz) == NW_MAT_EMPTY ||
                     nw_voxel_get(w, tx, y, tz) == NW_MAT_SNOW)) {
                    cell_move(w, x, y, z, tx, y - 1, tz, NW_MAT_SNOW);
                    moved = 1;
                }
            }
            continue;
        }
        /* down */
        if (chunk_exists_at(w, x, y - 1, z) && nw_voxel_get(w, x, y - 1, z) == NW_MAT_EMPTY &&
            !nw_voxel_solid(w, x, y - 1, z)) {
            water_move(w, x, y, z, x, y - 1, z);
            moved = 1;
        }
        /* down-diagonals (rotated by tick for even spreading) */
        rot = (int)((w->tick + (uint64_t)(x * 31 + z * 17)) & 3);
        {
            int k;
            for (k = 0; k < 4 && !moved; k++) {
                int32_t dx = diag[(rot + k) & 3][0];
                int32_t dz = diag[(rot + k) & 3][2];
                int32_t tx = x + dx, tz = z + dz;
                if (nw_voxel_get(w, tx, y - 1, tz) == NW_MAT_EMPTY &&
                    chunk_exists_at(w, tx, y - 1, tz) &&
                    (nw_voxel_get(w, tx, y, tz) == NW_MAT_EMPTY ||
                     nw_voxel_get(w, tx, y, tz) == NW_MAT_WATER)) {
                    water_move(w, x, y, z, tx, y - 1, tz);
                    moved = 1;
                }
            }
        }
        /* sideways across a supported floor */
        {
            int k;
            for (k = 0; k < 4 && !moved; k++) {
                int32_t dx = side[(rot + k) & 3][0];
                int32_t dz = side[(rot + k) & 3][2];
                int32_t tx = x + dx, tz = z + dz;
                int below = nw_voxel_get(w, tx, y - 1, tz);
                if (nw_voxel_get(w, tx, y, tz) == NW_MAT_EMPTY &&
                    chunk_exists_at(w, tx, y, tz) &&
                    (below == NW_MAT_WATER || (below != NW_MAT_EMPTY && below != NW_MAT_WATER))) {
                    water_move(w, x, y, z, tx, y, tz);
                    moved = 1;
                }
            }
        }
        (void)moved;
    }
}

/* ---------------------------------------------------------------- fire */
/*
 * Cellular burning (v3.0), one step per tick over burning chunks.
 * Each FIRE cell: extinguishes next to water; burns down its timer and
 * dies; otherwise may ignite neighbouring fuel (WOOD/LEAF) with a
 * deterministic per-(tick,cell) hash probability (stronger upward and
 * into leaf). Ignited fuel becomes FIRE with a fuel-specific timer.
 */
static uint32_t fire_hash01(uint64_t tick, int32_t x, int32_t y, int32_t z, uint32_t salt)
{
    uint64_t h = sm64(tick * 0x9E3779B97F4A7C15ULL + salt * 0xD6E8FEB8ULL +
                      (uint64_t)(uint32_t)x * 0x9E3779B1ULL +
                      (uint64_t)(uint32_t)y * 0xC2B2AE3DULL +
                      (uint64_t)(uint32_t)z * 0x27D4EB2FULL);
    return (uint32_t)(h % 100u);
}

void nw_update_fire(NexusWorld *w)
{
    WaterCell *cells = NULL;
    size_t n = 0, cap = 0, i;
    uint32_t ci;
    static const int32_t nb[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    if (!w) return;
    for (ci = 0; ci < w->chunk_count; ci++) {
        const NwChunk *c = w->chunks[ci];
        int lx, ly, lz;
        if (!c->fire_count) continue;
        for (ly = 0; ly < 16; ly++)
        for (lz = 0; lz < 16; lz++)
        for (lx = 0; lx < 16; lx++) {
            if (c->vox[lx + 16 * lz + 256 * ly] != NW_MAT_FIRE) continue;
            if (n >= cap) {
                size_t ncap = cap ? cap * 2 : 256;
                WaterCell *np = (WaterCell *)nw_scratch(w, ncap * sizeof(WaterCell));
                if (!np) return;
                cells = np; cap = ncap;
            }
            cells[n].x = c->c[0] * 16 + lx;
            cells[n].y = c->c[1] * 16 + ly;
            cells[n].z = c->c[2] * 16 + lz;
            cells[n].mat = NW_MAT_FIRE;
            n++;
        }
    }
    if (!n) return;
    qsort(cells, n, sizeof(WaterCell), water_cmp);
    for (i = 0; i < n; i++) {
        int32_t x = cells[i].x, y = cells[i].y, z = cells[i].z;
        int k, wet = 0, burn;
        if (nw_voxel_get(w, x, y, z) != NW_MAT_FIRE) continue;
        for (k = 0; k < 6; k++)
            if (nw_voxel_get(w, x + nb[k][0], y + nb[k][1], z + nb[k][2]) == NW_MAT_WATER) wet = 1;
        if (wet) { (void)nw_voxel_set(w, x, y, z, NW_MAT_EMPTY); continue; }
        burn = nw_burn_at(w, x, y, z);
        if (burn <= 1) { (void)nw_voxel_set(w, x, y, z, NW_MAT_EMPTY); continue; }
        nw_set_burn(w, x, y, z, (uint8_t)(burn - 1));
        for (k = 0; k < 6; k++) {
            int32_t tx = x + nb[k][0], ty = y + nb[k][1], tz = z + nb[k][2];
            int tm = nw_voxel_get(w, tx, ty, tz);
            uint32_t prob;
            if (tm != NW_MAT_WOOD && tm != NW_MAT_LEAF) continue;
            prob = (tm == NW_MAT_LEAF) ? 26u : 9u;
            if (nb[k][1] > 0) prob += 10u;       /* flames crawl upward */
            if (fire_hash01(w->tick, tx, ty, tz, (uint32_t)k + (tm == NW_MAT_LEAF ? 77u : 0u)) < prob) {
                (void)nw_voxel_set(w, tx, ty, tz, NW_MAT_FIRE);
                nw_set_burn(w, tx, ty, tz, tm == NW_MAT_LEAF ? (uint8_t)22 : (uint8_t)110);
            }
        }
    }
}

/* ---------------------------------------------------------- structures */
static void put_if_empty(NexusWorld *w, int32_t x, int32_t y, int32_t z, uint32_t mat)
{
    if (nw_voxel_get(w, x, y, z) == NW_MAT_EMPTY)
        (void)nw_voxel_set(w, x, y, z, mat);
}

NwStatus nexus_world_gen_structures(NexusWorld *w, uint32_t seed)
{
    int i;
    if (!w) return NW_ERR_INVALID_ARG;
    for (i = 0; i < 26; i++) {
        uint64_t h = sm64((uint64_t)seed * 0xA0761D6478BD642FULL +
                          (uint64_t)(uint32_t)(i + 1) * 0x9E3779B97F4A7C15ULL);
        int32_t x = (int32_t)(h % 31u) - 15;
        int32_t z = (int32_t)((h >> 17) % 31u) - 15;
        uint32_t kind = (uint32_t)((h >> 33) % 4u);
        int32_t top = -100, y, base;
        float dcx = (float)x + 0.5f, dcz = (float)z + 0.5f;
        uint32_t ei;
        int blocked = 0;
        if (dcx * dcx + dcz * dcz < 16.0f) continue; /* keep spawn playable */
        for (ei = 0; ei < w->entity_count; ei++) {
            float dx = w->entities[ei].pos[0] - ((float)x + 0.5f);
            float dz = w->entities[ei].pos[2] - ((float)z + 0.5f);
            if (dx * dx + dz * dz < 2.25f) { blocked = 1; break; }
        }
        if (blocked) continue;
        for (y = 10; y >= -2; y--) {
            if (nw_voxel_solid(w, x, y, z)) { top = y; break; }
        }
        if (top == -100) continue;
        base = top + 1;
        if (kind == 0) {
            /* tree: wood trunk, leaf canopy */
            int lvl, dx, dz;
            for (y = 0; y < 3; y++) put_if_empty(w, x, base + y, z, NW_MAT_WOOD);
            for (lvl = 2; lvl <= 3; lvl++)
                for (dz = -1; dz <= 1; dz++)
                    for (dx = -1; dx <= 1; dx++) {
                        uint64_t hh = sm64(h ^ (uint64_t)(lvl * 31 + dx * 7 + dz * 13));
                        if (lvl == 2 && !dx && !dz) continue; /* trunk top */
                        if ((hh & 3u) == 0u && (dx || dz)) continue; /* ragged edge */
                        put_if_empty(w, x + dx, base + lvl, z + dz, NW_MAT_LEAF);
                    }
            put_if_empty(w, x, base + 4, z, NW_MAT_LEAF);
        } else if (kind == 1) {
            /* boulder */
            put_if_empty(w, x, base, z, NW_MAT_STONE);
            if (((h >> 41) & 1u)) put_if_empty(w, x, base + 1, z, NW_MAT_STONE);
            if (((h >> 42) & 1u)) put_if_empty(w, x + 1, base, z, NW_MAT_STONE);
        } else if (kind == 2) {
            /* ruined pillar */
            int hh2 = 2 + (int)((h >> 45) % 3u);
            for (y = 0; y < hh2; y++) put_if_empty(w, x, base + y, z, NW_MAT_STONE);
            if (((h >> 47) & 1u)) put_if_empty(w, x, base + hh2, z, NW_MAT_LEAF);
        } else {
            /* snow/wood scatter mound on the surface */
            put_if_empty(w, x, base, z, ((h >> 43) & 1u) ? NW_MAT_WOOD : NW_MAT_SNOW);
        }
    }
    nw_update_signals(w);
    nw_update_stress(w);
    return NW_OK;
}
