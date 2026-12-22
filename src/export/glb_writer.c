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

/* Greedy meshing: merge coplanar same-material voxel faces into maximal
 * rectangles (per chunk, per axis). A flat 16x16 floor layer goes from
 * 256 cubes (6144 verts) to 24 verts; the starter world's export shrinks
 * by roughly an order of magnitude. */
static void mb_quad(MeshBuilder *m, int axis, float sign, float plane,
                    float u0, float u1, float v0, float v1, const float rgb[3])
{
    int u = (axis + 1) % 3, v = (axis + 2) % 3;
    uint32_t base = (uint32_t)m->nv;
    int k;
    if (m->nv > 24u * 20000u) return; /* export cap, same order as before */
    for (k = 0; k < 4; k++) {
        float p[3], n[3] = {0.0f, 0.0f, 0.0f};
        float du = (k == 1 || k == 2) ? u1 : u0;
        float dv = (k >= 2) ? v1 : v0;
        p[axis] = plane; p[u] = du; p[v] = dv;
        n[axis] = sign;
        mb_push_vert(m, p, n, rgb);
    }
    if (sign > 0.0f) {
        mb_push_idx(m, base); mb_push_idx(m, base+1); mb_push_idx(m, base+2);
        mb_push_idx(m, base); mb_push_idx(m, base+2); mb_push_idx(m, base+3);
    } else {
        mb_push_idx(m, base); mb_push_idx(m, base+2); mb_push_idx(m, base+1);
        mb_push_idx(m, base); mb_push_idx(m, base+3); mb_push_idx(m, base+2);
    }
}

static void greedy_chunk(const NexusWorld *w, const NwChunk *c, MeshBuilder *m)
{
    int axis, si, s, p, q;
    for (axis = 0; axis < 3; axis++) {
        int u = (axis + 1) % 3, v = (axis + 2) % 3;
        for (si = 0; si < 2; si++) {
            float sign = si == 0 ? 1.0f : -1.0f;
            for (s = 0; s < 16; s++) {
                int mask[16][16];
                uint8_t seen[16][16];
                memset(seen, 0, sizeof(seen));
                for (q = 0; q < 16; q++)
                for (p = 0; p < 16; p++) {
                    int cell[3], mat;
                    int32_t wx, wy, wz, nx, ny, nz;
                    int wcell[3];
                    cell[axis] = s; cell[u] = p; cell[v] = q;
                    mat = c->vox[cell[0] + 16 * cell[2] + 256 * cell[1]];
                    mask[p][q] = 0;
                    if (!mat) continue;
                    wcell[0] = c->c[0] * 16 + cell[0];
                    wcell[1] = c->c[1] * 16 + cell[1];
                    wcell[2] = c->c[2] * 16 + cell[2];
                    wx = wcell[0]; wy = wcell[1]; wz = wcell[2];
                    if (!nw_voxel_solid(w, wx, wy, wz)) continue;
                    nx = wx + (axis == 0 ? (int)sign : 0);
                    ny = wy + (axis == 1 ? (int)sign : 0);
                    nz = wz + (axis == 2 ? (int)sign : 0);
                    if (!nw_voxel_solid(w, nx, ny, nz)) mask[p][q] = mat;
                }
                for (q = 0; q < 16; q++)
                for (p = 0; p < 16; p++) {
                    int mat = mask[p][q];
                    int p1, q1, pp, qq;
                    float rgb[3], plane, ou, ov;
                    if (!mat || seen[p][q]) continue;
                    p1 = p;
                    while (p1 + 1 < 16 && mask[p1 + 1][q] == mat && !seen[p1 + 1][q]) p1++;
                    q1 = q;
                    for (;;) {
                        int ok = 1;
                        if (q1 + 1 >= 16) break;
                        for (pp = p; pp <= p1; pp++)
                            if (mask[pp][q1 + 1] != mat || seen[pp][q1 + 1]) { ok = 0; break; }
                        if (!ok) break;
                        q1++;
                    }
                    for (qq = q; qq <= q1; qq++)
                        for (pp = p; pp <= p1; pp++) seen[pp][qq] = 1;
                    nw_mat_color((uint32_t)mat, rgb);
                    plane = (float)(c->c[axis] * 16 + s) + (sign > 0.0f ? 1.0f : 0.0f);
                    ou = (float)(c->c[u] * 16);
                    ov = (float)(c->c[v] * 16);
                    mb_quad(m, axis, sign, plane,
                            ou + (float)p, ou + (float)(p1 + 1),
                            ov + (float)q, ov + (float)(q1 + 1), rgb);
                }
            }
        }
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
    /* voxels: greedy meshing (coplanar faces merged into rectangles) */
    for (i = 0; i < w->chunk_count; i++)
        greedy_chunk(w, w->chunks[i], &m);
    cubes = m.nv / 4;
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
