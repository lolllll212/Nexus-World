/*
 * nexus_shm.h -- lock-free shared-memory snapshot bus (SPSC/SPMC friendly).
 *
 * A tiny named segment carries the latest compact telemetry snapshot
 * (512 B occupancy cube + proprio + telemetry + tick + state hash) so a
 * Python trainer, MCP bridge or read-only viewer can attach without
 * stalling simulation ticks. Sequence counter protocol: writer increments
 * seq to odd, writes payload, increments to even; readers retry while odd
 * or changed (classic seqlock). No locks are ever taken by readers.
 *
 * Backends: Win32 CreateFileMapping/MapViewOfFile, POSIX shm_open/mmap.
 */
#ifndef NEXUS_SHM_H
#define NEXUS_SHM_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(NW_API_EMPTY)
#  define NW_SHM_API
#elif defined(_WIN32) && defined(NEXUS_WORLD_BUILD_DLL)
#  define NW_SHM_API __declspec(dllexport)
#elif defined(_WIN32)
#  define NW_SHM_API __declspec(dllimport)
#else
#  define NW_SHM_API
#endif

#define NEXUS_SHM_MAGIC   0x4D58534Eu /* 'NXSM' */
#define NEXUS_SHM_VERSION 1u

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint64_t seq;        /* seqlock: odd = write in progress */
    uint64_t tick;
    uint64_t state_hash;
    uint64_t occ[64];    /* 16^3 occupancy cube, see nexus_world.h */
    float    proprio[48];
    float    telemetry[16];
    uint32_t done_reason;
    uint32_t reserved;
} NexusShmSnapshot;      /* 8*67 + 48*4 + 16*4 + ... padded to 8 */

typedef struct NexusShm NexusShm;

/* create != 0: create-or-open segment (writer side). create == 0: attach
 * read-only-ish to an existing segment (viewer side). `name` may carry a
 * leading '/' on POSIX; it is stripped on Win32. */
NW_SHM_API NexusShm *nexus_shm_open(const char *name, int create);
NW_SHM_API void      nexus_shm_close(NexusShm *shm);
NW_SHM_API int       nexus_shm_publish(NexusShm *shm, const NexusShmSnapshot *snap);
NW_SHM_API int       nexus_shm_read(NexusShm *shm, NexusShmSnapshot *out_snap);

#ifdef __cplusplus
}
#endif
#endif /* NEXUS_SHM_H */
