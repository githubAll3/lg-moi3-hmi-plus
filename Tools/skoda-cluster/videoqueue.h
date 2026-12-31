/* Copyright 2026 lurii
 * Shared-memory video queue between the phone process and the root-side output (one writer, one reader).
 * The layout is fixed by the prebuilt receiver and decoder libraries. */
#ifndef SK_VIDEOQUEUE_H
#define SK_VIDEOQUEUE_H
#include <stdint.h>
#include <string.h>
#include <pthread.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <sys/syscall.h>
#define VQ_MAGIC 0x4d4f493353513031ull
#define VQ_SLOTS 64
#define VQ_BYTES 0x1000000u
struct vq_frame { uint64_t sequence, offset, arrival, stamp; uint32_t length, generation, idr, reserved; };
struct vq {
    uint64_t magic; pthread_mutex_t lock; uint32_t wake, generation, ended, reserved;
    uint64_t tail, sequence, repairs; struct vq_frame frames[VQ_SLOTS]; uint8_t bytes[VQ_BYTES];
};
_Static_assert(sizeof(struct vq_frame) == 48, "queue frame ABI");
#ifdef __aarch64__
_Static_assert(sizeof(struct vq) == 0x1000c60, "queue ABI");
#endif
static inline uint64_t vq_now(void){ struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec; }
/* Robust lock: a peer that died inside the lock leaves an empty queue behind, never a dead one. */
static inline int vq_lock(struct vq *q, uint64_t wait_ns){
    uint64_t end = vq_now() + wait_ns;
    for (;;) {
        int r = pthread_mutex_trylock(&q->lock);
        if (r == EOWNERDEAD) {
            memset(q->frames, 0, sizeof q->frames); q->tail = 0; q->repairs++;
            r = pthread_mutex_consistent(&q->lock); if (r) pthread_mutex_unlock(&q->lock);
        }
        if (r != EBUSY) return r;
        if (vq_now() >= end) return EBUSY;
        struct timespec w = { 0, 200000 }; nanosleep(&w, 0);
    }
}
static inline void vq_wake(struct vq *q){ __atomic_add_fetch(&q->wake, 1, __ATOMIC_SEQ_CST); syscall(SYS_futex, &q->wake, 1 /* FUTEX_WAKE */, 1, 0, 0, 0); }
#endif
