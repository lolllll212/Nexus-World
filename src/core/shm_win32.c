/*
 * shm_win32.c -- lock-free shared-memory snapshot segment.
 * Win32: CreateFileMappingA / MapViewOfFile.
 * POSIX: shm_open / mmap (Linux, macOS, WSL).
 * Readers use the seqlock protocol documented in nexus_shm.h and never
 * block the simulation writer.
 */
#include "nexus_shm.h"
#include <stdlib.h>
#include <string.h>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

#if defined(_WIN32)
#include <windows.h>
struct NexusShm {
    HANDLE mapping;
    void *view;
    NexusShmSnapshot *snap;
    int created;
    int writable;
};
static void normalize_name(const char *in, char *out, size_t cap)
{
    /* Win32 object names must not contain '/'; strip a leading slash. */
    if (in && in[0] == '/') in++;
    strncpy(out, in ? in : "NexusWorldSnap", cap - 1);
    out[cap - 1] = '\0';
}
NexusShm *nexus_shm_open(const char *name, int create)
{
    char buf[128];
    NexusShm *s;
    DWORD access = create ? FILE_MAP_ALL_ACCESS : FILE_MAP_READ;
    HANDLE h;
    void *view;
    normalize_name(name, buf, sizeof(buf));
    if (create) {
        h = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE,
                               0, (DWORD)sizeof(NexusShmSnapshot), buf);
    } else {
        /* True read-only attach: never create the segment as a side
         * effect (the viewer falls back to create=1 interactively). */
        h = OpenFileMappingA(FILE_MAP_READ, FALSE, buf);
    }
    if (!h) return NULL;
    view = MapViewOfFile(h, access, 0, 0, sizeof(NexusShmSnapshot));
    if (!view) { CloseHandle(h); return NULL; }
    s = (NexusShm *)calloc(1, sizeof(NexusShm));
    if (!s) { UnmapViewOfFile(view); CloseHandle(h); return NULL; }
    s->mapping = h; s->view = view; s->snap = (NexusShmSnapshot *)view;
    s->created = create ? 1 : 0;
    s->writable = create ? 1 : 0;
    if (create) {
        NexusShmSnapshot *sn = s->snap;
        if (sn->magic != NEXUS_SHM_MAGIC || sn->version != NEXUS_SHM_VERSION) {
            memset(sn, 0, sizeof(*sn));
            sn->magic = NEXUS_SHM_MAGIC;
            sn->version = NEXUS_SHM_VERSION;
            sn->seq = 0;
        }
    }
    return s;
}
void nexus_shm_close(NexusShm *s)
{
    if (!s) return;
    if (s->view) UnmapViewOfFile(s->view);
    if (s->mapping) CloseHandle(s->mapping);
    free(s);
}
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>
struct NexusShm {
    void *view;
    NexusShmSnapshot *snap;
    char name[128];
    int created;
    int writable;
};
static void normalize_name(const char *in, char *out, size_t cap)
{
    /* POSIX shm names must start with '/' and contain no other slashes. */
    const char *p = in ? in : "nexus_world_snap";
    if (p[0] != '/') { out[0] = '/'; strncpy(out + 1, p, cap - 2); }
    else strncpy(out, p, cap - 1);
    out[cap - 1] = '\0';
    /* strip any inner slashes */
    {
        size_t i;
        for (i = 1; out[i]; i++) if (out[i] == '/') out[i] = '_';
    }
}
NexusShm *nexus_shm_open(const char *name, int create)
{
    char buf[128];
    int fd;
    void *view;
    NexusShm *s;
    normalize_name(name, buf, sizeof(buf));
    fd = shm_open(buf, create ? (O_CREAT | O_RDWR) : O_RDONLY, 0600);
    if (fd < 0) return NULL;
    if (create) {
        struct stat st;
        if (fstat(fd, &st) == 0 && st.st_size < (off_t)sizeof(NexusShmSnapshot)) {
            if (ftruncate(fd, (off_t)sizeof(NexusShmSnapshot)) != 0) { close(fd); return NULL; }
        }
    }
    view = mmap(NULL, sizeof(NexusShmSnapshot),
                create ? (PROT_READ | PROT_WRITE) : PROT_READ,
                MAP_SHARED, fd, 0);
    close(fd);
    if (view == MAP_FAILED) return NULL;
    s = (NexusShm *)calloc(1, sizeof(NexusShm));
    if (!s) { munmap(view, sizeof(NexusShmSnapshot)); return NULL; }
    s->view = view;
    s->snap = (NexusShmSnapshot *)view;
    s->created = create ? 1 : 0;
    s->writable = create ? 1 : 0;
    {
        size_t nl = strlen(buf);
        if (nl >= sizeof(s->name)) nl = sizeof(s->name) - 1;
        memcpy(s->name, buf, nl);
        s->name[nl] = '\0';
    }
    if (create) {
        NexusShmSnapshot *sn = s->snap;
        if (sn->magic != NEXUS_SHM_MAGIC || sn->version != NEXUS_SHM_VERSION) {
            memset(sn, 0, sizeof(*sn));
            sn->magic = NEXUS_SHM_MAGIC;
            sn->version = NEXUS_SHM_VERSION;
            sn->seq = 0;
        }
    }
    return s;
}
void nexus_shm_close(NexusShm *s)
{
    if (!s) return;
    if (s->view) munmap(s->view, sizeof(NexusShmSnapshot));
    if (s->created && s->name[0]) shm_unlink(s->name);
    free(s);
}
#endif

int nexus_shm_publish(NexusShm *s, const NexusShmSnapshot *snap)
{
    uint64_t seq;
    if (!s || !s->snap || !snap) return -1;
    if (!s->writable) return -1; /* read-only attach must never publish */
    seq = s->snap->seq;
    s->snap->seq = seq + 1; /* odd: write in progress */
#if defined(_MSC_VER)
    _ReadWriteBarrier();
#elif defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    s->snap->tick = snap->tick;
    s->snap->state_hash = snap->state_hash;
    memcpy(s->snap->occ, snap->occ, sizeof(s->snap->occ));
    memcpy(s->snap->proprio, snap->proprio, sizeof(s->snap->proprio));
    memcpy(s->snap->telemetry, snap->telemetry, sizeof(s->snap->telemetry));
    s->snap->done_reason = snap->done_reason;
#if defined(_MSC_VER)
    _ReadWriteBarrier();
#elif defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    s->snap->seq = seq + 2; /* even: stable */
    return 0;
}

int nexus_shm_read(NexusShm *s, NexusShmSnapshot *out_snap)
{
    int tries;
    if (!s || !s->snap || !out_snap) return -1;
    for (tries = 0; tries < 100; tries++) {
        uint64_t seq0 = s->snap->seq;
        uint64_t seq1;
        if (seq0 & 1ull) continue;
        memcpy(out_snap, s->snap, sizeof(NexusShmSnapshot));
#if defined(_MSC_VER)
        _ReadWriteBarrier();
#elif defined(__GNUC__) || defined(__clang__)
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
        seq1 = s->snap->seq;
        if (seq0 == seq1 && out_snap->magic == NEXUS_SHM_MAGIC) return 0;
    }
    return -1;
}
