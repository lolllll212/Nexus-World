/*
 * chunk_world.c -- sparse 16^3 voxel chunks, materials, entity slab helpers.
 * Voxel (x,y,z) occupies [x,x+1)^3. Chunk-local index = lx + 16*lz + 256*ly.
 */
#include "../internal.h"

static const float kDensity[NW_MAT_DOOR + 1] = {
    0.0f, 45.0f, 12.0f, 70.0f, 8.0f, 10.0f, 25.0f, 15.0f
};
/* kg-force per m^2 of supported footprint at stress ratio 1.0 */
static const float kYield[NW_MAT_DOOR + 1] = {
    1e30f, 400.0f, 120.0f, 800.0f, 10.0f, 40.0f, 150.0f, 30.0f
};
static const float kAfford[NW_MAT_DOOR + 1] = {
    0.0f, 6.0f, 10.0f, 4.0f, 14.0f, 12.0f, 8.0f, 7.0f
};
static const float kColor[NW_MAT_DOOR + 1][3] = {
    {0, 0, 0}, {0.45f, 0.45f, 0.48f}, {0.72f, 0.5f, 0.25f},
    {0.55f, 0.6f, 0.7f}, {1.0f, 0.85f, 0.2f}, {0.2f, 0.9f, 0.9f},
    {0.9f, 0.35f, 0.2f}, {0.4f, 0.8f, 0.3f}
};

float nw_mat_density(uint32_t mat)   { return mat <= NW_MAT_DOOR ? kDensity[mat] : 20.0f; }
float nw_mat_yield(uint32_t mat)     { return mat <= NW_MAT_DOOR ? kYield[mat] : 100.0f; }
float nw_mat_affordance(uint32_t mat){ return mat <= NW_MAT_DOOR ? kAfford[mat] : 5.0f; }
void nw_mat_color(uint32_t mat, float rgb[3])
{
    int k;
    if (mat > NW_MAT_DOOR) mat = NW_MAT_WOOD;
    for (k = 0; k < 3; k++) rgb[k] = kColor[mat][k];
}

static int floordiv16(int32_t v)
{
    /* floor division by 16 for possibly-negative world coords */
    return (v >= 0) ? (v >> 4) : -(((-v) + 15) >> 4);
}
static int local16(int32_t v) { int r = v & 15; return r < 0 ? r + 16 : r; }

NwChunk *nw_chunk_find(const NexusWorld *w, int32_t cx, int32_t cy, int32_t cz)
{
    uint32_t cap, h;
    if (!w->slots || !w->slot_cap) return NULL;
    cap = w->slot_cap;
    h = ((uint32_t)cx * 0x8da6b343u) ^ ((uint32_t)cy * 0xd8163841u) ^ ((uint32_t)cz * 0xcb1ab31fu);
    h ^= h >> 16;
    h &= (cap - 1);
    while (w->slots[h]) {
        NwChunk *c = w->slots[h];
        if (c->c[0] == cx && c->c[1] == cy && c->c[2] == cz) return c;
        h = (h + 1) & (cap - 1);
    }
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
    if (mat > NW_MAT_DOOR) mat = NW_MAT_WOOD;
    c->vox[idx] = (uint8_t)mat;
    c->dirty = 1;
    return 1;
}

int nw_mat_solid_for_chunk(const NexusWorld *w, const NwChunk *c, int mat)
{
    float sig;
    if (mat == NW_MAT_EMPTY) return 0;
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
    return nw_mat_solid_for_chunk(w, c, mat);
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
