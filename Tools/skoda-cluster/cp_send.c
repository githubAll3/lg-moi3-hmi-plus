/* Copyright 2026 lurii
 * CarPlay cluster map: sends the phone's own H.264 (already 1280x480) to the instrument cluster as MPEG-TS/RTP.
 * Nothing is decoded or encoded.  Reads the receiver's shared video queue; the Python side owns the route and the socket. */
#define _GNU_SOURCE
#include <stdlib.h>
#include <stdio.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/resource.h>
#include "videoqueue.h"
#include "tsrtp.h"
#define API __attribute__((visibility("default")))
#define MAXAU (4u << 20)
enum { S_FRAMES, S_IDRS, S_DGRAMS, S_BYTES, S_ERRORS, S_GAPS, S_NEED, S_SEQ, S_WIDTH, S_HEIGHT, S_PROFILE, S_RUNNING, S_LAST, S_BADSIZE, S_MAXAU, S_PTS, S_RTPSEQ, S_BEAT, S_N };
struct cps {
    struct vq *q; pthread_t th; int running; volatile int stop; int fd; unsigned gen; int raw_port, dport; uint64_t pts0; uint8_t *au;
    volatile uint64_t s[S_N]; struct tsmux mux; uint64_t gap, next;
};
static void rest_until(uint64_t t){ uint64_t n = vq_now(); if (t > n) { struct timespec w = { (time_t)((t - n) / 1000000000ull), (long)((t - n) % 1000000000ull) }; nanosleep(&w, 0); } }
static int emit(void *c, const uint8_t *d, int n, uint32_t ts, int last){
    struct cps *h = c; uint8_t b[8 + RTP_DGRAM_MAX]; (void)ts; (void)last; int o = 0;
    if (h->stop) return -1;
    rest_until(h->next); uint64_t t = vq_now(); h->next = t + h->gap;
    if (h->raw_port) { int l = n + 8; b[0] = h->raw_port >> 8; b[1] = h->raw_port; b[2] = h->dport >> 8; b[3] = h->dport; b[4] = l >> 8; b[5] = l; b[6] = b[7] = 0; o = 8; }
    memcpy(b + o, d, (size_t)n);
    uint32_t ms = (uint32_t)(t / 1000000ull); b[o + 4] = ms >> 24; b[o + 5] = ms >> 16; b[o + 6] = ms >> 8; b[o + 7] = ms;    /* factory RTP clock: milliseconds at the time of sending */
    if (send(h->fd, b, (size_t)(n + o), MSG_DONTWAIT | MSG_NOSIGNAL) != n + o) { h->s[S_ERRORS]++; return 0; }
    h->s[S_DGRAMS]++; return 0;
}
/* ------------------------------------------------ picture size from the parameter set */
struct br { const uint8_t *p; int n, i; };
static unsigned bit(struct br *b){ if (b->i >= b->n * 8) return 0; unsigned v = b->p[b->i >> 3] >> (7 - (b->i & 7)) & 1; b->i++; return v; }
static unsigned bits(struct br *b, int n){ unsigned v = 0; while (n--) v = v << 1 | bit(b); return v; }
static unsigned ue(struct br *b){ int z = 0; while (z < 32 && b->i < b->n * 8 && !bit(b)) z++; return z ? (1u << z) - 1 + bits(b, z) : 0; }
static int se(struct br *b){ unsigned v = ue(b); return v & 1 ? (int)(v / 2 + 1) : -(int)(v / 2); }
static int sps_size(const uint8_t *p, int n, int *w, int *h, int *prof, int *crop){
    uint8_t r[256]; int m = 0, z = 0;
    for (int i = 0; i < n && m < 256; i++) { if (z >= 2 && p[i] == 3) { z = 0; continue; } z = p[i] ? 0 : z + 1; r[m++] = p[i]; }
    struct br b = { r, m, 8 }; int pr = (int)bits(&b, 8); bits(&b, 16); ue(&b); int cf = 1;
    if (pr == 100 || pr == 110 || pr == 122 || pr == 244 || pr == 44 || pr == 83 || pr == 86 || pr == 118 || pr == 128) {
        cf = (int)ue(&b); if (cf == 3) bit(&b); ue(&b); ue(&b); bit(&b);
        if (bit(&b)) for (int i = 0; i < (cf == 3 ? 12 : 8); i++) if (bit(&b)) { int last = 8, next = 8; for (int j = 0; j < (i < 6 ? 16 : 64); j++) { if (next) next = (last + se(&b) + 256) % 256; last = next ? next : last; } }
    }
    ue(&b); unsigned pt = ue(&b);
    if (pt == 0) ue(&b); else if (pt == 1) { bit(&b); se(&b); se(&b); unsigned k = ue(&b); if (k > 255) return -1; while (k--) se(&b); }
    ue(&b); bit(&b); int mw = (int)ue(&b) + 1, mh = (int)ue(&b) + 1, fr = (int)bit(&b); if (!fr) { mh *= 2; bit(&b); } bit(&b); *crop = (int)bit(&b);
    if (b.i >= m * 8 || mw > 512 || mh > 512) return -1;
    *w = mw * 16; *h = mh * 16; *prof = pr; return 0;
}
static int check_au(struct cps *h, const uint8_t *d, int n, int *has_sps){
    *has_sps = 0;
    for (int i = 0; i + 4 < n; i++) if (!d[i] && !d[i + 1] && d[i + 2] == 1) {
        int t = d[i + 3] & 31;
        if (t == 7) { int w, g, p, c; *has_sps = 1; if (sps_size(d + i + 3, n - i - 3 > 200 ? 200 : n - i - 3, &w, &g, &p, &c)) return -1; h->s[S_WIDTH] = (uint64_t)w; h->s[S_HEIGHT] = (uint64_t)g; h->s[S_PROFILE] = (uint64_t)p; }
        if (t == 1 || t == 5) break;
        i += 3;
    }
    return h->s[S_WIDTH] == 1280 && h->s[S_HEIGHT] == 480 ? 0 : -1;
}
/* Next frame after `seq` in this session; when a keyframe is needed, the newest one. 1 found, 0 none, 2 gap, -1 session over. */
static int take(struct cps *h, uint64_t seq, int need, struct vq_frame *out){
    struct vq *q = h->q; int r = vq_lock(q, 5000000ull); if (r) return r == EBUSY ? 0 : -1;
    if (q->ended || q->generation != h->gen) { pthread_mutex_unlock(&q->lock); return -1; }
    const struct vq_frame *b = 0;
    for (int i = 0; i < VQ_SLOTS; i++) {
        const struct vq_frame *f = &q->frames[i];
        if (!f->length || f->generation != h->gen || f->length > MAXAU || f->sequence <= seq || q->tail - f->offset > VQ_BYTES || q->tail - f->offset < f->length) continue;
        if (need ? f->idr && (!b || f->sequence > b->sequence) : !b || f->sequence < b->sequence) b = f;
    }
    if (!b) { pthread_mutex_unlock(&q->lock); return 0; }
    if (!need && b->sequence != seq + 1) { pthread_mutex_unlock(&q->lock); return 2; }
    *out = *b; uint32_t o = (uint32_t)(b->offset & (VQ_BYTES - 1)), k = VQ_BYTES - o; if (k > b->length) k = b->length;
    memcpy(h->au, q->bytes + o, k); memcpy(h->au + k, q->bytes, b->length - k);
    pthread_mutex_unlock(&q->lock); return 1;
}
static void *run(void *arg){
    struct cps *h = arg; uint64_t seq = 0, t0 = vq_now(), pts_last = 0, psi = 0; int need = 1;
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -5);
    while (!h->stop) {
        uint32_t wake = __atomic_load_n(&h->q->wake, __ATOMIC_ACQUIRE); struct vq_frame f; int r = take(h, seq, need, &f); h->s[S_NEED] = (uint64_t)need; h->s[S_BEAT] = vq_now();
        if (r < 0) break;
        if (r == 2) { need = 1; h->s[S_GAPS]++; continue; }
        if (!r) { struct timespec w = { 0, 50000000 }; syscall(SYS_futex, &h->q->wake, 0 /* FUTEX_WAIT */, wake, &w, 0, 0); continue; }
        int sps; seq = f.sequence; h->s[S_SEQ] = seq;
        if (check_au(h, h->au, (int)f.length, &sps) || (f.idr && !sps)) { h->s[S_BADSIZE]++; need = 1; continue; }
        uint64_t t = vq_now(), pts = h->pts0 + (t - t0) / 1000 * 9 / 100; if (pts <= pts_last) pts = pts_last + 1; pts_last = pts;
        int p = f.idr || t - psi > 500000000ull; if (p) psi = t;
        h->gap = 24000000ull / (f.length / 1128 + 2); if (h->gap < 400000ull) h->gap = 400000ull;      /* spread over most of a 30 fps slot */
        if (h->gap > 3000000ull) h->gap = 3000000ull;
        uint64_t e = h->s[S_ERRORS]; h->mux.ms = (uint32_t)(t / 1000000ull);
        if (ts_write_au(&h->mux, h->au, (int)f.length, pts & 0x1ffffffffull, (int)f.idr, p) < 0) break;
        h->s[S_PTS] = pts; h->s[S_RTPSEQ] = h->mux.seq; h->s[S_FRAMES]++; h->s[S_BYTES] += f.length; h->s[S_LAST] = vq_now(); if (f.idr) h->s[S_IDRS]++; if (f.length > h->s[S_MAXAU]) h->s[S_MAXAU] = f.length;
        need = h->s[S_ERRORS] != e;                                                                       /* a lost datagram breaks every later picture */
    }
    h->s[S_RUNNING] = 0; return 0;
}
API void *cps_open(const char *path){
    int fd = open(path, O_RDWR | O_CLOEXEC | O_NOFOLLOW); struct stat st; if (fd < 0) return 0;
    if (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_nlink != 1 || (st.st_mode & 022) || st.st_size != (off_t)sizeof(struct vq)) { close(fd); return 0; }
    void *m = mmap(0, sizeof(struct vq), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0); close(fd); if (m == MAP_FAILED) return 0;
    struct cps *h = calloc(1, sizeof *h); uint8_t *au = malloc(MAXAU);
    if (!h || !au || __atomic_load_n(&((struct vq *)m)->magic, __ATOMIC_ACQUIRE) != VQ_MAGIC) { free(h); free(au); munmap(m, sizeof(struct vq)); return 0; }
    h->q = m; h->au = au; return h;
}
/* fd: connected UDP (raw_port 0) or raw socket; pts90/seq continue the factory stream. */
API int cps_start(void *p, int fd, int raw_port, int dport, unsigned gen, unsigned seq, uint64_t pts90){
    struct cps *h = p; if (!h || h->running) return -1;
    h->stop = 0; h->fd = fd; h->gen = gen; h->raw_port = raw_port; h->dport = dport; h->pts0 = pts90; h->next = 0;
    memset((void *)h->s, 0, sizeof h->s); memset(&h->mux, 0, sizeof h->mux); h->mux.ssrc = 100000; h->mux.seq = (uint16_t)seq; h->mux.emit = emit; h->mux.ctx = h;
    h->s[S_RUNNING] = 1; h->s[S_NEED] = 1; h->s[S_BEAT] = vq_now(); if (pthread_create(&h->th, 0, run, h)) { h->s[S_RUNNING] = 0; return -1; } h->running = 1; return 0;
}
API int cps_snapshot(void *p, uint64_t *out, int n){ struct cps *h = p; if (!h || n != S_N) return -1; for (int i = 0; i < n; i++) out[i] = h->s[i]; return 0; }
API int cps_stop(void *p){
    struct cps *h = p; if (!h || !h->running) return 0; h->stop = 1; vq_wake(h->q);
    struct timespec t; clock_gettime(CLOCK_REALTIME, &t); t.tv_sec += 2; int r = pthread_timedjoin_np(h->th, 0, &t); if (!r) h->running = 0; return r;
}
API int cps_close(void *p){ struct cps *h = p; if (!h) return 0; int r = cps_stop(h); if (r) return r; munmap(h->q, sizeof(struct vq)); free(h->au); free(h); return 0; }
