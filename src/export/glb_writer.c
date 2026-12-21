/*
 * glb_writer.c -- binary glTF 2.0 (.glb) export of the live world.
 * One cube (24 vertices, per-vertex COLOR_0) per solid voxel and per
 * non-agent entity, capped to keep exports inspectable. Pure C99, no deps.
 */
#include "../internal.h"
#include <stdio.h>

typedef struct {
    float *pos;     /* 3 per vertex */
    float *nrm;     /* 3 per vertex */
    float *col;     /* 3 per vertex */
    uint32_t *idx;  /* 6 per cube */
    size_t vcap, icap, nv, ni;
    int oom;
} MeshBuilder;

static void mb_cube(MeshBuilder *m, const float c[3], const float h[3],
                    const float rgb[3]);
static void mb_push_vert(MeshBuilder *m, const float p[3], const float n[3], const float rgb[3])
{
    if (m->oom) return;
    if (m->nv + 1 > m->vcap) {
        size_t nc = m->vcap ? m->vcap * 2 : 1024;
        float *np = (float *)realloc(m->pos, nc * 3 * sizeof(float));
        float *nn = (float *)realloc(m->nrm, nc * 3 * sizeof(float));
        float *ncol = (float *)realloc(m->col, nc * 3 * sizeof(float));
        if (!np || !nn || !ncol) { m->oom = 1; return; }
        m->pos = np; m->nrm = nn; m->col = ncol; m->vcap = nc;
    }
    memcpy(&m->pos[m->nv * 3], p, 3 * sizeof(float));
    memcpy(&m->nrm[m->nv * 3], n, 3 * sizeof(float));
    memcpy(&m->col[m->nv * 3], rgb, 3 * sizeof(float));
    m->nv++;
}
static void mb_push_idx(MeshBuilder *m, uint32_t a)
{
    if (m->oom) return;
    if (m->ni + 1 > m->icap) {
        size_t nc = m->icap ? m->icap * 2 : 4096;
        uint32_t *np = (uint32_t *)realloc(m->idx, nc * sizeof(uint32_t));
        if (!np) { m->oom = 1; return; }
        m->idx = np; m->icap = nc;
    }
    m->idx[m->ni++] = a;
}

static void mb_cube(MeshBuilder *m, const float c[3], const float h[3], const float rgb[3])
{
    /* 6 faces, outward CCW */
    uint32_t base = (uint32_t)m->nv;
    int f, k;
    for (f = 0; f < 6; f++) {
        float n[3];
        float quad[4][3];
        int ax = f / 2, sign = (f % 2 == 0) ? 1 : -1;
        int u = (ax + 1) % 3, v = (ax + 2) % 3;
        n[0] = n[1] = n[2] = 0.0f; n[ax] = (float)sign;
        for (k = 0; k < 4; k++) {
            float du = (k == 1 || k == 2) ? 1.0f : -1.0f;
            float dv = (k >= 2) ? 1.0f : -1.0f;
            quad[k][ax] = c[ax] + (float)sign * h[ax];
            quad[k][u] = c[u] + du * h[u];
            quad[k][v] = c[v] + dv * h[v];
            mb_push_vert(m, quad[k], n, rgb);
        }
        if (sign > 0) {
            mb_push_idx(m, base); mb_push_idx(m, base+1); mb_push_idx(m, base+2);
            mb_push_idx(m, base); mb_push_idx(m, base+2); mb_push_idx(m, base+3);
        } else {
            mb_push_idx(m, base); mb_push_idx(m, base+2); mb_push_idx(m, base+1);
            mb_push_idx(m, base); mb_push_idx(m, base+3); mb_push_idx(m, base+2);
        }
        base += 4;
    }
}

static void put_u32le(FILE *f, uint32_t v) { fwrite(&v, 4, 1, f); }
static void put_u32le_buf(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

NwStatus nexus_world_export_glb(const NexusWorld *w, const char *path)
{
    MeshBuilder m;
    uint32_t i;
    size_t cubes = 0;
    const size_t kMaxCubes = 20000;
    FILE *f;
    char json[1024];
    int jlen;
    uint8_t *binbuf = NULL;
    size_t bin_len = 0;
    NexusWorld *mw = (NexusWorld *)w;
    if (!w || !path) return NW_ERR_INVALID_ARG;
    memset(&m, 0, sizeof(m));
    /* voxels */
    for (i = 0; i < w->chunk_count && cubes < kMaxCubes; i++) {
        const NwChunk *c = w->chunks[i];
        int lx, ly, lz;
        for (ly = 0; ly < 16 && cubes < kMaxCubes; ly++)
        for (lz = 0; lz < 16 && cubes < kMaxCubes; lz++)
        for (lx = 0; lx < 16; lx++) {
            int mat = c->vox[lx + 16 * lz + 256 * ly];
            float ctr[3], half[3] = {0.5f, 0.5f, 0.5f}, rgb[3];
            if (!mat) continue;
            ctr[0] = (float)(c->c[0] * 16 + lx) + 0.5f;
            ctr[1] = (float)(c->c[1] * 16 + ly) + 0.5f;
            ctr[2] = (float)(c->c[2] * 16 + lz) + 0.5f;
            nw_mat_color((uint32_t)mat, rgb);
            mb_cube(&m, ctr, half, rgb);
            cubes++;
            if (cubes >= kMaxCubes) break;
        }
    }
    /* entities (agent in white) */
    for (i = 0; i < w->entity_count && cubes < kMaxCubes; i++) {
        const NwEntity *e = &w->entities[i];
        float rgb[3];
        if (e->kind == NW_ENTITY_AGENT) {
            rgb[0] = 1.0f; rgb[1] = 1.0f; rgb[2] = 1.0f;
        } else {
            nw_mat_color(e->material, rgb);
        }
        mb_cube(&m, e->pos, e->half, rgb);
        cubes++;
    }
    if (m.oom) {
        free(m.pos); free(m.nrm); free(m.col); free(m.idx);
        nw_set_error(mw, "out of memory building glb mesh");
        return NW_ERR_OUT_OF_MEMORY;
    }
    /* binary buffer: pos | nrm | col | idx */
    bin_len = m.nv * 3 * 4 * 3 + m.ni * 4;
    binbuf = (uint8_t *)calloc(bin_len + 4, 1);
    if (!binbuf) {
        free(m.pos); free(m.nrm); free(m.col); free(m.idx);
        return NW_ERR_OUT_OF_MEMORY;
    }
    memcpy(binbuf, m.pos, m.nv * 3 * 4);
    memcpy(binbuf + m.nv * 3 * 4, m.nrm, m.nv * 3 * 4);
    memcpy(binbuf + m.nv * 6 * 4, m.col, m.nv * 3 * 4);
    memcpy(binbuf + m.nv * 9 * 4, m.idx, m.ni * 4);
    {
        float mn[3] = {1e30f, 1e30f, 1e30f}, mxv[3] = {-1e30f, -1e30f, -1e30f};
        size_t vi;
        uint32_t pos_off = 0, nrm_off = (uint32_t)(m.nv * 12), col_off = (uint32_t)(m.nv * 24);
        uint32_t idx_off = (uint32_t)(m.nv * 36);
        for (vi = 0; vi < m.nv; vi++) {
            int k;
            for (k = 0; k < 3; k++) {
                float v = m.pos[vi * 3 + k];
                if (v < mn[k]) mn[k] = v;
                if (v > mxv[k]) mxv[k] = v;
            }
        }
        if (m.nv == 0) { mn[0]=mn[1]=mn[2]=0; mxv[0]=mxv[1]=mxv[2]=0; }
        jlen = snprintf(json, sizeof(json),
            "{\"asset\":{\"version\":\"2.0\",\"generator\":\"nexus_world\"},"
            "\"meshes\":[{\"primitives\":[{"
            "\"attributes\":{\"POSITION\":0,\"NORMAL\":1,\"COLOR_0\":2},"
            "\"indices\":3,\"material\":0}]}],"
            "\"materials\":[{\"pbrMetallicRoughness\":{\"metallicFactor\":0.0,\"roughnessFactor\":0.9},\"doubleSided\":true}],"
            "\"accessors\":["
            "{\"bufferView\":0,\"componentType\":5126,\"count\":%u,\"type\":\"VEC3\",\"min\":[%g,%g,%g],\"max\":[%g,%g,%g]},"
            "{\"bufferView\":1,\"componentType\":5126,\"count\":%u,\"type\":\"VEC3\"},"
            "{\"bufferView\":2,\"componentType\":5126,\"count\":%u,\"type\":\"VEC3\"},"
            "{\"bufferView\":3,\"componentType\":5125,\"count\":%u,\"type\":\"SCALAR\"}],"
            "\"bufferViews\":["
            "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":%u},"
            "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":%u},"
            "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":%u},"
            "{\"buffer\":0,\"byteOffset\":%u,\"byteLength\":%u}],"
            "\"buffers\":[{\"byteLength\":%u}]}",
            (unsigned)m.nv, mn[0], mn[1], mn[2], mxv[0], mxv[1], mxv[2],
            (unsigned)m.nv, (unsigned)m.nv, (unsigned)m.ni,
            pos_off, (unsigned)(m.nv * 12),
            nrm_off, (unsigned)(m.nv * 12),
            col_off, (unsigned)(m.nv * 12),
            idx_off, (unsigned)(m.ni * 4),
            (unsigned)bin_len);
        f = fopen(path, "wb");
        if (!f) {
            free(binbuf); free(m.pos); free(m.nrm); free(m.col); free(m.idx);
            nw_set_error(mw, "cannot open glb path");
            return NW_ERR_IO;
        }
        {
            uint32_t json_padded = ((uint32_t)jlen + 3u) & ~3u;
            uint32_t bin_padded = ((uint32_t)bin_len + 3u) & ~3u;
            uint32_t total = 12u + 8u + json_padded + 8u + bin_padded;
            uint8_t pad[3] = {0x20, 0x20, 0x20};
            put_u32le_buf(binbuf + bin_len, 0);
            /* header */
            fwrite("glTF", 1, 4, f);
            put_u32le(f, 2u);
            put_u32le(f, total);
            /* JSON chunk */
            put_u32le(f, json_padded);
            fwrite("JSON", 1, 4, f);
            fwrite(json, 1, (size_t)jlen, f);
            if (json_padded > (uint32_t)jlen) fwrite(pad, 1, json_padded - (uint32_t)jlen, f);
            /* BIN chunk */
            put_u32le(f, bin_padded);
            fwrite("BIN\0", 1, 4, f);
            fwrite(binbuf, 1, (size_t)bin_len, f);
            if (bin_padded > (uint32_t)bin_len) fwrite(pad, 1, bin_padded - (uint32_t)bin_len, f);
        }
        fclose(f);
    }
    free(binbuf);
    free(m.pos); free(m.nrm); free(m.col); free(m.idx);
    return NW_OK;
}
