/*
 * arena.c -- chunk page pool + copy-on-write page table.
 *
 * Entities live in one flat pointer-free slab (owned by the world).
 * Voxel chunks are 4 KiB pages shared between a Trunk and its Dreaming
 * Forks by reference count: a fork retains every page, and the first
 * write through nw_chunk_cow() clones the page so the Trunk page is never
 * mutated. Short MCTS rollouts therefore only pay for pages they touch.
 */
#include "../internal.h"

NwChunk *nw_chunk_alloc(int32_t cx, int32_t cy, int32_t cz)
{
    NwChunk *c = (NwChunk *)calloc(1, sizeof(NwChunk));
    if (!c) return NULL;
    c->c[0] = cx; c->c[1] = cy; c->c[2] = cz;
    c->refcount = 1;
    return c;
}

void nw_chunk_retain(NwChunk *c)
{
    if (c) c->refcount++;
}

void nw_chunk_release(NwChunk *c)
{
    if (!c) return;
    if (--c->refcount <= 0) free(c);
}

static uint32_t chunk_hash(int32_t x, int32_t y, int32_t z)
{
    uint32_t h = (uint32_t)x * 0x8da6b343u;
    h ^= (uint32_t)y * 0xd8163841u;
    h ^= (uint32_t)z * 0xcb1ab31fu;
    h ^= h >> 16;
    return h;
}

int nw_rebuild_slots(NexusWorld *w)
{
    uint32_t cap = w->slot_cap;
    uint32_t i;
    w->chunk_cache_valid = 0; /* v3.1: page table changed, drop cached page */
    if (!cap || !w->slots) return -1;
    memset(w->slots, 0, cap * sizeof(NwChunk *));
    for (i = 0; i < w->chunk_count; i++) {
        NwChunk *c = w->chunks[i];
        uint32_t h = chunk_hash(c->c[0], c->c[1], c->c[2]) & (cap - 1);
        while (w->slots[h]) h = (h + 1) & (cap - 1);
        w->slots[h] = c;
    }
    return 0;
}

NwChunk *nw_chunk_cow(NexusWorld *w, NwChunk *c)
{
    NwChunk *copy;
    uint32_t i;
    if (!c) return NULL;
    if (c->refcount <= 1) return c;
    copy = (NwChunk *)malloc(sizeof(NwChunk));
    if (!copy) return NULL;
    memcpy(copy, c, sizeof(NwChunk));
    copy->refcount = 1;
    copy->dirty = 1;
    /* Replace in this world's page table (shared page keeps other forks). */
    for (i = 0; i < w->chunk_count; i++) {
        if (w->chunks[i] == c) { w->chunks[i] = copy; break; }
    }
    nw_chunk_release(c);
    nw_rebuild_slots(w);
    return copy;
}
