/* libandroidauto for Skoda MOI3 (MUVersion 1989, receiver-lib 1.5):
 * Android Auto cluster map as a second video service (id 40) plus a cluster
 * input stub (id 41) and 4.3 -> 1.5 navigation message translation.  The
 * phone's 1280x720 stream goes into a shared-memory queue; the root-side output
 * decodes it in hardware onto a Wayland surface that the factory encoder sends
 * to the cluster.  Fallback (only while /run/.../target exists): decode, cut and
 * encode on the CPU and send MPEG-TS/RTP directly.  Loaded into `androidauto` via DT_NEEDED.
 *
 * Everything is gated: the library only acts when the receiver-lib it finds is
 * byte-identical to the one it was written for (size + SHA-256), and the enable
 * file exists.  Otherwise every hook is a pass-through.
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include <pthread.h>
#include <dlfcn.h>
#include <link.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <net/if.h>
#include "h264dec.h"
#include "h264enc.h"
#include "tsrtp.h"
#include "nav.h"
#include "videoqueue.h"

#ifndef SK_RUN
#define SK_RUN "/run/smartlink/androidauto-overlay"
#endif
#ifndef SK_ENABLE
#define SK_ENABLE "/run/smartlink/androidauto-overlay/enable"
#endif
#define SK_TARGET SK_RUN "/target"
#ifndef SK_STATUS_DIR
#define SK_STATUS_DIR "/tmp"
#endif

#ifdef SK_TESTHOOKS
#define DBG(...) do{fprintf(stderr,"[sk] " __VA_ARGS__);fputc(10,stderr);}while(0)
#else
#define DBG(...) ((void)0)
#endif
#define RECEIVER_SIZE 2607168u
/* Accepted stock libreceiver-lib builds: R9890L (MU1989) and R9410L (MU1941). */
static const uint8_t RECEIVER_SHA[2][32] = {
  { 0xbf,0x9b,0xb6,0xe7,0x56,0xb7,0xe3,0xb3,0x2b,0x0d,0x5f,0x53,0x56,0x6f,0x68,0x13,
    0xea,0x3c,0xbb,0xb3,0xa6,0x6d,0x8a,0x95,0xc0,0x01,0x4c,0xb7,0x2b,0xaf,0x17,0xd5 },
  { 0x83,0xea,0x83,0x36,0x28,0x86,0xd0,0x16,0x92,0xde,0x97,0x04,0xb1,0x01,0x6b,0x0d,
    0x6d,0x04,0x5f,0x17,0xcc,0x0b,0x69,0x72,0xe5,0x51,0xc2,0x5a,0x96,0xbf,0xe9,0x02 } };

typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64; typedef int64_t i64;
#define PTR(b, o) (*(void **)((u8 *)(b) + (o)))
#define U32(b, o) (*(u32 *)((u8 *)(b) + (o)))

/* ---------------------------------------------------------------- sha256 */
struct sha { u32 h[8]; u8 buf[64]; u64 len; u32 n; };
static const u32 K256[64] = {
0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2 };
#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
static void sha_block(struct sha *s, const u8 *p){
    u32 w[64], a, b, c, d, e, f, g, h;
    for (int i = 0; i < 16; i++) w[i] = (u32)p[4*i] << 24 | p[4*i+1] << 16 | p[4*i+2] << 8 | p[4*i+3];
    for (int i = 16; i < 64; i++) {
        u32 s0 = ROR(w[i-15], 7) ^ ROR(w[i-15], 18) ^ (w[i-15] >> 3), s1 = ROR(w[i-2], 17) ^ ROR(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    a = s->h[0]; b = s->h[1]; c = s->h[2]; d = s->h[3]; e = s->h[4]; f = s->h[5]; g = s->h[6]; h = s->h[7];
    for (int i = 0; i < 64; i++) {
        u32 t1 = h + (ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25)) + ((e & f) ^ (~e & g)) + K256[i] + w[i];
        u32 t2 = (ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    s->h[0] += a; s->h[1] += b; s->h[2] += c; s->h[3] += d; s->h[4] += e; s->h[5] += f; s->h[6] += g; s->h[7] += h;
}
static void sha_init(struct sha *s){
    static const u32 iv[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    memcpy(s->h, iv, sizeof iv); s->len = 0; s->n = 0;
}
static void sha_upd(struct sha *s, const u8 *p, size_t n){
    s->len += n;
    while (n) { u32 k = 64 - s->n; if (k > n) k = (u32)n; memcpy(s->buf + s->n, p, k); s->n += k; p += k; n -= k; if (s->n == 64) { sha_block(s, s->buf); s->n = 0; } }
}
static void sha_fin(struct sha *s, u8 out[32]){
    u64 bits = s->len * 8; u8 pad = 0x80; sha_upd(s, &pad, 1); pad = 0;
    while (s->n != 56) sha_upd(s, &pad, 1);
    u8 l[8]; for (int i = 0; i < 8; i++) l[i] = (u8)(bits >> (56 - 8 * i));
    sha_upd(s, l, 8);
    for (int i = 0; i < 8; i++) { out[4*i] = s->h[i] >> 24; out[4*i+1] = s->h[i] >> 16; out[4*i+2] = s->h[i] >> 8; out[4*i+3] = s->h[i]; }
}
static int file_sha(const char *path, u8 out[32], u64 *size){
    int fd = open(path, O_RDONLY | O_CLOEXEC); if (fd < 0) return -1;
    struct sha s; sha_init(&s); static u8 buf[65536]; ssize_t r; u64 tot = 0;
    while ((r = read(fd, buf, sizeof buf)) > 0) { sha_upd(&s, buf, (size_t)r); tot += (u64)r; }
    close(fd); if (r < 0) return -1;
    sha_fin(&s, out); *size = tot; return 0;
}

/* ------------------------------------------------------------- bookkeeping */
static struct {
    int armed;                 /* receiver-lib verified and hooks installed */
    u8 *base; char path[256];
    void **video_vt_src, **base_vt_src;
    int in_router;
    /* statistics */
    volatile int session;
    volatile u64 queued, queue_err, frames, idrs, bytes, dgrams, dropped, send_err, nav_turn, nav_dist, nav_bad, codec_cfg, focus_req, ver_bump, coded, late, dec_err; volatile unsigned dec_us, enc_us, peak_us;
    char phase[24];
} G;

static unsigned live_gen(void);
static char STATUS_PATH[128];
static void note_status(void){
    char tmp[160], buf[1100];
    if (!STATUS_PATH[0]) {
        char d[96]; snprintf(d, sizeof d, SK_STATUS_DIR "/smartlink-receiver-%d", (int)getpid());
        mkdir(d, 0755); snprintf(STATUS_PATH, sizeof STATUS_PATH, "%s/aa-cluster.status", d);
    }
    snprintf(tmp, sizeof tmp, "%s.t", STATUS_PATH);
    int n = snprintf(buf, sizeof buf,
        "armed=%d\nsession=%d\nphase=%s\nframes=%llu\nidr=%llu\nbytes=%llu\ndatagrams=%llu\ndropped=%llu\nsend_errors=%llu\nnav_turn=%llu\nnav_distance=%llu\nnav_rejected=%llu\ncodec_cfg=%llu\nfocus=%llu\nver_bump=%llu\ncoded=%llu\nlate=%llu\ndecode_errors=%llu\ndecode_us=%u\nencode_us=%u\npeak_us=%u\nqueued=%llu\nqueue_errors=%llu\nlive=%u\n",
        G.armed, G.session, G.phase, (unsigned long long)G.frames, (unsigned long long)G.idrs, (unsigned long long)G.bytes,
        (unsigned long long)G.dgrams, (unsigned long long)G.dropped, (unsigned long long)G.send_err,
        (unsigned long long)G.nav_turn, (unsigned long long)G.nav_dist, (unsigned long long)G.nav_bad,
        (unsigned long long)G.codec_cfg, (unsigned long long)G.focus_req, (unsigned long long)G.ver_bump,
        (unsigned long long)G.coded, (unsigned long long)G.late, (unsigned long long)G.dec_err, G.dec_us, G.enc_us, G.peak_us, (unsigned long long)G.queued, (unsigned long long)G.queue_err, live_gen());
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0644);
    if (fd < 0) return;
    ssize_t w = write(fd, buf, (size_t)n); close(fd);
    if (w == n) rename(tmp, STATUS_PATH); else unlink(tmp);
}
static void phase(const char *p){ if (strcmp(G.phase, p)) { snprintf(G.phase, sizeof G.phase, "%s", p); note_status(); } }

/* Session event log next to the status file; names the reason when the phone or the unit ends a session. */
static void ev(const char *fmt, ...){
    static volatile int lines;
    if (!STATUS_PATH[0] || __sync_fetch_and_add(&lines, 1) > 600) return;
    char path[160], b[200]; struct timespec ts; va_list ap;
    snprintf(path, sizeof path, "%.*sevents", (int)(strlen(STATUS_PATH) - 6), STATUS_PATH);   /* aa-cluster.status -> .events */
    clock_gettime(CLOCK_REALTIME, &ts);
    int n = snprintf(b, sizeof b, "%ld.%03ld ", (long)ts.tv_sec, ts.tv_nsec / 1000000);
    va_start(ap, fmt); int m = vsnprintf(b + n, sizeof b - (size_t)n - 1, fmt, ap); va_end(ap);
    if (m < 0) return;
    n += m; if (n > (int)sizeof b - 2) n = (int)sizeof b - 2;
    b[n++] = '\n';
    int fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC | O_NOFOLLOW, 0644);
    if (fd < 0) return;
    ssize_t w = write(fd, b, (size_t)n); (void)w; close(fd);
}

static int root_file_ok(const char *path){
    struct stat st;
    if (lstat(path, &st) || !S_ISREG(st.st_mode) || st.st_uid != 0 || st.st_nlink != 1 || (st.st_mode & 022) || st.st_size > 512) return 0;
    return 1;
}
/* The enable file is written by the launcher for this boot only: it holds the boot id. */
static int enabled(void){
    if (!G.armed || !root_file_ok(SK_ENABLE)) return 0;
    char a[80], b[80]; ssize_t n; int fd = open(SK_ENABLE, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return 0;
    n = read(fd, a, sizeof a - 1); close(fd); if (n <= 0) return 0; a[n] = 0;
    fd = open("/proc/sys/kernel/random/boot_id", O_RDONLY | O_CLOEXEC); if (fd < 0) return 0;
    ssize_t m = read(fd, b, sizeof b - 1); close(fd); if (m <= 0) return 0; b[m] = 0;
    while (n > 0 && (a[n-1] == '\n' || a[n-1] == ' ')) a[--n] = 0;
    while (m > 0 && (b[m-1] == '\n' || b[m-1] == ' ')) b[--m] = 0;
    return n == m && !memcmp(a, b, (size_t)n);
}

/* ------------------------------------------------------- stock symbols */
#define SYM(name) dlsym(RTLD_DEFAULT, name)

/* Interposed logging and socket output of the androidauto process (this library is first in lookup order).
 * AA_log_error: copy the unit's own disconnect reason into the event log, then pass the line on unchanged.
 * send: the stock turn-by-turn code writes 1000-byte records to /tmp/Simple_Socket with a blocking send() on the
 * thread that also handles ping replies; 3 s without a handled reply make the unit drop Android Auto. */
static u64 now_ns(void);
static int log_wanted(const char *b){
    static const char *const k[] = { "ing Response", "CHANGE_", "BYEBYE", "UNRECOVERABLE", "atal error", "raming error", "read err", "Error when reading",
                                     "imeout", "DISCONNECT", "disconnect", "nexpected", "SOCKET_ERROR", "SSL_", "shutdown client", "crashed" };
    for (unsigned i = 0; i < sizeof k / sizeof *k; i++) if (strstr(b, k[i])) return 1;
    return 0;
}
static void log_forward(const char *name, void (**next)(const char *, ...), const char *fmt, va_list ap){
    char b[512]; vsnprintf(b, sizeof b, fmt, ap);
    if (!*next) *(void **)next = dlsym(RTLD_NEXT, name);
    static volatile int unit_lines;
    if (G.armed && unit_lines < 300 && log_wanted(b) && __sync_fetch_and_add(&unit_lines, 1) < 300) ev("unit: %.150s", b);
    if (*next) (*next)("%s", b);
}
__attribute__((visibility("default"))) void AA_log_error(const char *fmt, ...){
    static void (*next)(const char *, ...); va_list ap; va_start(ap, fmt); log_forward("AA_log_error", &next, fmt, ap); va_end(ap);
}
__attribute__((visibility("default"))) void AA_log_info(const char *fmt, ...){
    static void (*next)(const char *, ...); va_list ap; va_start(ap, fmt); log_forward("AA_log_info", &next, fmt, ap); va_end(ap);
}
static volatile unsigned long nav_sock_full;
__attribute__((visibility("default"))) ssize_t send(int fd, const void *buf, size_t n, int flags){
    static ssize_t (*next)(int, const void *, size_t, int);
    if (!next) *(void **)&next = dlsym(RTLD_NEXT, "send");
    if (n == 1000 && flags == 0 && G.armed) {
        int dom = 0; socklen_t l = sizeof dom, e = errno;
        if (!getsockopt(fd, SOL_SOCKET, SO_DOMAIN, &dom, &l) && dom == AF_UNIX) {
            errno = (int)e;
            ssize_t r = next(fd, buf, n, MSG_DONTWAIT | MSG_NOSIGNAL);
            if (r < 0 && nav_sock_full++ % 50 == 0) ev("turn socket: record dropped, errno %d (total %lu)", errno, nav_sock_full);
            return r;
        }
        errno = (int)e;
    }
    return next(fd, buf, n, flags);
}
static struct {
    void (*pop)(void *, void *);                    /* MessageRouter::populateServiceDiscoveryResponse */
    void (*shut)(void *);                           /* MessageRouter::shutdown */
    int (*qou)(void *, u8, void *, u64);            /* MessageRouter::queueOutgoingUnencrypted */
    int (*route)(void *, u8, const void *);         /* MessageRouter::routeMessage (receive thread) */
    void (*fatal)(void *, int);                     /* MessageRouter::unrecoverableError */
    int (*nav_route)(void *, u8, u16, const void *);/* NavigationStatusEndpoint::routeMessage */
    void (*vs_discovery)(void *, void *);
    int (*vs_add_cfg)(void *, int, int, int, int, int, int, int, int);
    void (*vs_focus)(void *, int, int);
    void (*ack)(void *, int, u32);
    int (*parse)(void *, const void *, int);
    int (*queue)(void *, u8, void *, u64);          /* MessageRouter::queueOutgoing */
    void (*unexp)(void *, u8);                      /* MessageRouter::sendUnexpectedMessage */
    void (*c_media)(void *), (*m_media)(void *, const void *), (*d_media)(void *);
    void (*c_vcfg)(void *), (*m_vcfg)(void *, const void *), (*d_vcfg)(void *);
    void (*c_insrc)(void *), (*m_insrc)(void *, const void *), (*d_insrc)(void *);
    void (*c_resp)(void *), (*m_resp)(void *, const void *), (*d_resp)(void *);
    void (*c_kbr)(void *), (*d_kbr)(void *);
    void (*c_turn)(void *), (*d_turn)(void *), (*h_turn)(void *, const void *);
    void (*c_dist)(void *), (*d_dist)(void *), (*h_dist)(void *, const void *);
    void **vt_video, **vt_base, **vt_nav, **vt_input;           /* vtable arrays (first virtual slot) */
} S;

static int resolve_all(void){
#define R(f, n) do { *(void **)&S.f = SYM(n); if (!S.f) return -1; } while (0)
    R(pop, "_ZN13MessageRouter32populateServiceDiscoveryResponseEP24ServiceDiscoveryResponse");
    R(shut, "_ZN13MessageRouter8shutdownEv");
    R(qou, "_ZN13MessageRouter24queueOutgoingUnencryptedEhPvm");
    R(route, "_ZN13MessageRouter12routeMessageEhRK10shared_ptrI8IoBufferE");
    R(fatal, "_ZN13MessageRouter18unrecoverableErrorE13MessageStatus");
    R(nav_route, "_ZN24NavigationStatusEndpoint12routeMessageEhtRK10shared_ptrI8IoBufferE");
    R(vs_discovery, "_ZN9VideoSink16addDiscoveryInfoEP24ServiceDiscoveryResponse");
    R(vs_add_cfg, "_ZN9VideoSink25addSupportedConfigurationEiiiiiiii");
    R(vs_focus, "_ZN9VideoSink13setVideoFocusEib");
    R(ack, "_ZN13MediaSinkBase9ackFramesEij");
    R(parse, "_ZN6google8protobuf11MessageLite14ParseFromArrayEPKvi");
    R(queue, "_ZN13MessageRouter13queueOutgoingEhPvm"); R(unexp, "_ZN13MessageRouter21sendUnexpectedMessageEh");
    R(c_media, "_ZN16MediaSinkServiceC1Ev"); R(m_media, "_ZN16MediaSinkService9MergeFromERKS_"); R(d_media, "_ZN16MediaSinkServiceD1Ev");
    R(c_vcfg, "_ZN18VideoConfigurationC1Ev"); R(m_vcfg, "_ZN18VideoConfiguration9MergeFromERKS_"); R(d_vcfg, "_ZN18VideoConfigurationD1Ev");
    R(c_insrc, "_ZN18InputSourceServiceC1Ev"); R(m_insrc, "_ZN18InputSourceService9MergeFromERKS_"); R(d_insrc, "_ZN18InputSourceServiceD1Ev");
    R(c_resp, "_ZN24ServiceDiscoveryResponseC1Ev"); R(m_resp, "_ZN24ServiceDiscoveryResponse9MergeFromERKS_"); R(d_resp, "_ZN24ServiceDiscoveryResponseD1Ev");
    R(c_kbr, "_ZN17KeyBindingRequestC1Ev"); R(d_kbr, "_ZN17KeyBindingRequestD1Ev");
    R(c_turn, "_ZN23NavigationNextTurnEventC1Ev"); R(d_turn, "_ZN23NavigationNextTurnEventD1Ev");
    R(h_turn, "_ZN24NavigationStatusEndpoint29handleNavigationNextTurnEventERK23NavigationNextTurnEvent");
    R(c_dist, "_ZN31NavigationNextTurnDistanceEventC1Ev"); R(d_dist, "_ZN31NavigationNextTurnDistanceEventD1Ev");
    R(h_dist, "_ZN24NavigationStatusEndpoint29handleNavigationDistanceEventERK31NavigationNextTurnDistanceEvent");
    u8 *v;
    if (!(v = SYM("_ZTV9VideoSink"))) return -1; S.vt_video = (void **)(v + 16);
    if (!(v = SYM("_ZTV20ProtocolEndpointBase"))) return -1; S.vt_base = (void **)(v + 16);
    if (!(v = SYM("_ZTV11InputSource"))) return -1; S.vt_input = (void **)(v + 16);
    if (!(v = SYM("_ZTV24NavigationStatusEndpoint"))) return -1; S.vt_nav = (void **)(v + 16);
    return 0;
#undef R
}

/* ----------------------------------------------- page protection helper */
static int map_prot(void *addr){
    FILE *f = fopen("/proc/self/maps", "r"); if (!f) return -1;
    char line[256]; int prot = -1; uintptr_t a = (uintptr_t)addr;
    while (fgets(line, sizeof line, f)) {
        unsigned long lo, hi; char pr[8];
        if (sscanf(line, "%lx-%lx %7s", &lo, &hi, pr) == 3 && a >= lo && a < hi) {
            prot = (pr[0] == 'r' ? PROT_READ : 0) | (pr[1] == 'w' ? PROT_WRITE : 0) | (pr[2] == 'x' ? PROT_EXEC : 0); break;
        }
    }
    fclose(f); return prot;
}
static int patch_slot(void **slot, void *value, void **old){
    long ps = sysconf(_SC_PAGESIZE); void *pg = (void *)((uintptr_t)slot & ~(uintptr_t)(ps - 1));
    int prot = map_prot(slot); if (prot < 0) return -1;
    if (mprotect(pg, (size_t)ps, PROT_READ | PROT_WRITE)) return -1;
    if (old) *old = *slot;
    *slot = value;
    mprotect(pg, (size_t)ps, prot);
    return 0;
}

/* Find the .rela.plt slot of `name` inside the receiver-lib image. */
struct plt_find { const char *lib; const char *name; void **slot; u8 *base; char path[256]; };
static int plt_cb(struct dl_phdr_info *info, size_t sz, void *arg){
    struct plt_find *f = arg; (void)sz;
    size_t l = strlen(info->dlpi_name), m = strlen(f->lib);
    if (l < m || strcmp(info->dlpi_name + l - m, f->lib)) return 0;
    f->base = (u8 *)info->dlpi_addr; snprintf(f->path, sizeof f->path, "%s", info->dlpi_name);
    const ElfW(Dyn) *dyn = 0;
    for (int i = 0; i < info->dlpi_phnum; i++) if (info->dlpi_phdr[i].p_type == PT_DYNAMIC) dyn = (void *)(info->dlpi_addr + info->dlpi_phdr[i].p_vaddr);
    if (!dyn) return 1;
    uintptr_t jmprel = 0, pltsz = 0, symtab = 0, strtab = 0;
    for (; dyn->d_tag != DT_NULL; dyn++) {
        switch (dyn->d_tag) {
        case DT_JMPREL: jmprel = dyn->d_un.d_ptr; break; case DT_PLTRELSZ: pltsz = dyn->d_un.d_val; break;
        case DT_SYMTAB: symtab = dyn->d_un.d_ptr; break; case DT_STRTAB: strtab = dyn->d_un.d_ptr; break;
        }
    }
    uintptr_t b = (uintptr_t)f->base;   /* glibc may or may not have relocated these in place */
    if (jmprel < b) jmprel += b; if (symtab < b) symtab += b; if (strtab < b) strtab += b;
    const ElfW(Rela) *r = (const void *)jmprel;
    for (size_t i = 0; i < pltsz / sizeof *r; i++) {
        const ElfW(Sym) *s = (const ElfW(Sym) *)symtab + ELF64_R_SYM(r[i].r_info);
        if (ELF64_R_TYPE(r[i].r_info) == 1026 && !strcmp((const char *)strtab + s->st_name, f->name)) { f->slot = (void **)(b + r[i].r_offset); break; }
    }
    return 1;
}
static int find_plt(const char *name, void ***slot){
    struct plt_find f = { "libreceiver-lib.so", name, 0, 0, {0} };
    if (!dl_iterate_phdr(plt_cb, &f) || !f.slot) return -1;
    *slot = f.slot; return 0;
}

/* ------------------------------------------------------- protobuf merge */
static int merge_fragment(void *dst, const u8 *wire, int n, void (*ctor)(void *), void (*merge)(void *, const void *), void (*dtor)(void *)){
    u64 scratch[96]; memset(scratch, 0, sizeof scratch);
    ctor(scratch);
    int ok = S.parse(scratch, wire, n) & 0xff;
    if (ok) merge(dst, scratch);
    dtor(scratch);
    return ok;
}

/* ----------------------------------------------- cluster stream settings */
struct target {
    int valid; char relay[108]; int src_port, dport; char dst[64], iface[IFNAMSIZ];
    int fps, top, bottom; int have_seed; unsigned seq; u64 pts90;
    unsigned key; int refresh;                      /* keyframe request serial from the route owner; refresh period, s */
    time_t mtime; ino_t ino;
};
static struct { pthread_mutex_t mu; struct target t; } T = { PTHREAD_MUTEX_INITIALIZER };

static void load_target(void){
    struct stat st;
    if (stat(SK_TARGET, &st) || !S_ISREG(st.st_mode) || st.st_uid != 0 || (st.st_mode & 022) || st.st_size > 512) { pthread_mutex_lock(&T.mu); T.t.valid = 0; pthread_mutex_unlock(&T.mu); return; }
    if (st.st_mtime == T.t.mtime && st.st_ino == T.t.ino && T.t.valid) return;
    FILE *f = fopen(SK_TARGET, "r"); if (!f) return;
    struct target n; memset(&n, 0, sizeof n);
    n.dport = 42800; n.fps = 20; n.top = 120; n.bottom = 120;
    snprintf(n.dst, sizeof n.dst, "ff14::2:4"); snprintf(n.iface, sizeof n.iface, "eth0.3");
    char line[128]; n.src_port = 0;
    while (fgets(line, sizeof line, f)) {
        char k[24], v[112];
        if (sscanf(line, "%23[a-z0-9_]=%111s", k, v) != 2) continue;
        if (!strcmp(k, "src_port")) n.src_port = atoi(v);
        else if (!strcmp(k, "relay")) snprintf(n.relay, sizeof n.relay, "%s", v);
        else if (!strcmp(k, "dport")) n.dport = atoi(v);
        else if (!strcmp(k, "dst")) snprintf(n.dst, sizeof n.dst, "%s", v);
        else if (!strcmp(k, "iface")) snprintf(n.iface, sizeof n.iface, "%s", v);
        else if (!strcmp(k, "fps")) n.fps = atoi(v);
        else if (!strcmp(k, "key")) n.key = (unsigned)strtoul(v, 0, 10);
        else if (!strcmp(k, "refresh")) n.refresh = atoi(v);
        else if (!strcmp(k, "crop_top")) n.top = atoi(v);
        else if (!strcmp(k, "crop_bottom")) n.bottom = atoi(v);
        else if (!strcmp(k, "seq")) { n.seq = (unsigned)strtoul(v, 0, 10); n.have_seed = 1; }
        else if (!strcmp(k, "pts90")) n.pts90 = strtoull(v, 0, 10);
    }
    fclose(f);
    if (n.fps < 5 || n.fps > 30 || n.top < 0 || n.bottom < 0 || n.top > 240 || n.bottom > 240 || (n.top & 1) || (n.bottom & 1)) return;
    if (!n.relay[0] && (n.src_port < 1024 || n.src_port > 65535 || n.dport < 1 || n.dport > 65535 || !if_nametoindex(n.iface))) return;
    n.valid = 1; n.mtime = st.st_mtime; n.ino = st.st_ino;
    pthread_mutex_lock(&T.mu); T.t = n; pthread_mutex_unlock(&T.mu);
}

/* ---------------------------------------------------------- sender worker */
#define QN 48
struct au { u8 *d; int n; int idr; u64 t_ns; };          /* idr: 1 keyframe, 2 parameter sets */
static struct {
    pthread_mutex_t mu; pthread_cond_t cv; pthread_t th; int started, stop;
    struct au q[QN]; int head, cnt;
    int need_idr;
    void *video_ep;
} Q = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER };

static u64 now_ns(void){ struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (u64)ts.tv_sec * 1000000000ull + (u64)ts.tv_nsec; }

/* Keyframe requests. The phone sends one IDR when its encoder starts and then almost none, and a repeated
 * "projected" focus is a no-op for it. Only a short focus loss (native, then projected again) restarts the
 * encoder. The worker raises `want`; the focus messages are sent by the receive thread only. */
#define KEY_OFF_NS    250000000ull
#define KEY_WAIT_NS  4000000000ull
#define KEY_RETRY_NS 5000000000ull
#define KEY_MIN_NS   2000000000ull
static struct { volatile int want; volatile int st; int stopped; u64 t, next; } K;   /* st: 0 idle, 1 focus off, 2 focus on */

static int key_focus(int mode){
    int ok = 0;
    pthread_mutex_lock(&Q.mu); if (Q.video_ep) { S.vs_focus(Q.video_ep, mode, 1); ok = 1; } pthread_mutex_unlock(&Q.mu);
    return ok;
}
static void live_session(int on);
static void live_poll(void);
static void key_tick(void){
    live_poll();
    if (!K.st && !K.want) return;
    u64 t = now_ns();
    if (K.st == 0) {
        if (!G.session || t < K.next || !key_focus(2)) return;
        K.st = 1; K.stopped = 0; K.t = t; G.focus_req++; ev("key: focus off");
    } else if (K.st == 1) {
        if (t - K.t < KEY_OFF_NS) return;
        key_focus(1); K.st = 2; K.t = t; ev("key: focus on");
    } else if (t - K.t > KEY_WAIT_NS) {
        key_focus(1); K.st = 0; K.next = t + KEY_RETRY_NS; ev("key: no IDR, stream %s", K.stopped ? "stopped" : "running");
        if (K.stopped) { G.session = 0; live_session(0); }
    }
}
static void key_got(void){                                  /* receive thread: an IDR arrived */
    if (K.st == 1) return;                                  /* still the old stream */
    if (K.st == 2) { ev("key: IDR after %llu ms", (unsigned long long)((now_ns() - K.t) / 1000000ull)); K.st = 0; }
    K.next = now_ns() + KEY_MIN_NS; K.want = 0;
}

static int relay_ok(const char *path){
    struct stat st;
    /* The root-side relay chowns its socket to the uid of this process so that it can connect (mode 0600);
       accept root or our own euid as owner, never anybody else. */
    return !lstat(path, &st) && S_ISSOCK(st.st_mode) && (st.st_uid == 0 || st.st_uid == geteuid()) && !(st.st_mode & 022);
}
static int sock_open(const struct target *t){
    if (t->relay[0]) {          /* root-side relay owns the cluster socket */
        if (!relay_ok(t->relay)) return -1;
        int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
        struct timeval tv = { 0, 300000 };      /* a stalled relay must not block forever */
        if (fd >= 0) setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        return fd;
    }
    int v6 = strchr(t->dst, ':') != 0;
    int fd = socket(v6 ? AF_INET6 : AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0); if (fd < 0) return -1;
    int one = 1; setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (v6) {
        struct sockaddr_in6 a; memset(&a, 0, sizeof a); a.sin6_family = AF_INET6; a.sin6_port = htons((u16)t->src_port);
        if (bind(fd, (struct sockaddr *)&a, sizeof a)) { close(fd); return -1; }
        unsigned idx = if_nametoindex(t->iface); int hops = 1;
        setsockopt(fd, IPPROTO_IPV6, IPV6_MULTICAST_IF, &idx, sizeof idx);
        setsockopt(fd, IPPROTO_IPV6, IPV6_MULTICAST_HOPS, &hops, sizeof hops);
        int loop = 0; setsockopt(fd, IPPROTO_IPV6, IPV6_MULTICAST_LOOP, &loop, sizeof loop);
    } else {   /* IPv4 is only a diagnostic/test path; the cluster uses IPv6 multicast */
        struct sockaddr_in a; memset(&a, 0, sizeof a); a.sin_family = AF_INET; a.sin_port = htons((u16)t->src_port);
        if (bind(fd, (struct sockaddr *)&a, sizeof a)) { close(fd); return -1; }
    }
    return fd;
}

struct emit_ctx { int fd; int v6; int unix_mode; struct sockaddr_un dstu; struct sockaddr_in6 dst6; struct sockaddr_in dst4; u64 gap_ns; u64 next_ns; };
static int emit_dgram(void *c, const u8 *d, int n, u32 ts, int last){
    struct emit_ctx *e = c; (void)ts; (void)last;
    u64 t = now_ns();
    if (e->next_ns > t) { struct timespec w = { (time_t)((e->next_ns - t) / 1000000000ull), (long)((e->next_ns - t) % 1000000000ull) }; nanosleep(&w, 0); }
    e->next_ns = (t > e->next_ns ? t : e->next_ns) + e->gap_ns;
    ssize_t r = e->unix_mode ? sendto(e->fd, d, (size_t)n, 0, (struct sockaddr *)&e->dstu, sizeof e->dstu) : e->v6 ? sendto(e->fd, d, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&e->dst6, sizeof e->dst6)
                      : sendto(e->fd, d, (size_t)n, MSG_DONTWAIT, (struct sockaddr *)&e->dst4, sizeof e->dst4);
    if (r != n) { G.send_err++; return -1; }
    G.dgrams++; return 0;
}

/* ------------------------------------------------ shared queue for the root-side decoder */
static struct { pthread_mutex_t mu; struct vq *q; unsigned gen; int open; u64 seq, key_seen, resume_seen, next_poll; u8 cfg[1024]; int cfg_n; } L = { .mu = PTHREAD_MUTEX_INITIALIZER };
static unsigned live_gen(void){ return L.gen; }
static void live_path(char *out, size_t n, const char *name){ snprintf(out, n, "%.*s%s", (int)(strlen(STATUS_PATH) - strlen("aa-cluster.status")), STATUS_PATH, name); }
static struct vq *queue_create(void){
    char p[160]; live_path(p, sizeof p, "video.queue"); unlink(p);
    int fd = open(p, O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600); if (fd < 0) return 0;
    struct vq *q = MAP_FAILED; pthread_mutexattr_t at;
    if (!ftruncate(fd, sizeof *q) && !posix_fallocate(fd, 0, sizeof *q)) q = mmap(0, sizeof *q, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd); if (q == MAP_FAILED) { unlink(p); return 0; }
    if (pthread_mutexattr_init(&at)) goto bad;
    int r = pthread_mutexattr_setpshared(&at, PTHREAD_PROCESS_SHARED) || pthread_mutexattr_setrobust(&at, PTHREAD_MUTEX_ROBUST) || pthread_mutex_init(&q->lock, &at);
    pthread_mutexattr_destroy(&at); if (r) goto bad;
    __atomic_store_n(&q->magic, VQ_MAGIC, __ATOMIC_RELEASE); return q;
bad: munmap(q, sizeof *q); unlink(p); return 0;
}
/* live.state tells the root side which session the queue belongs to; written after the queue is ready. */
static int live_publish(int ended){
    char p[160], t[160], b[64]; if (!STATUS_PATH[0]) return -1;
    if (!L.q && !(L.q = queue_create())) return -1;
    if (vq_lock(L.q, 20000000ull)) return -1;
    if (L.q->generation != L.gen) memset(L.q->frames, 0, sizeof L.q->frames);
    L.q->generation = L.gen; L.q->ended = (u32)ended; pthread_mutex_unlock(&L.q->lock); vq_wake(L.q);
    live_path(p, sizeof p, "live.state"); live_path(t, sizeof t, "live-part.tmp");
    int n = snprintf(b, sizeof b, "SMARTLINK-SESSION 1 %u %s\n", L.gen, ended ? "ended" : "started"), fd = open(t, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) return -1;
    ssize_t w = write(fd, b, (size_t)n); close(fd); if (w == n && !rename(t, p)) return 0;
    unlink(t); return -1;
}
static void live_session(int on){
    pthread_mutex_lock(&L.mu);
    if (on != L.open) {
        if (on) { L.gen++; L.key_seen = L.resume_seen = 0; }
        if (live_publish(!on)) { G.queue_err++; ev("queue: session %s not published (%d)", on ? "start" : "end", errno); }
        L.open = on;
    }
    pthread_mutex_unlock(&L.mu);
}
static void live_config(const u8 *p, u64 n){ pthread_mutex_lock(&L.mu); if (n <= sizeof L.cfg) { memcpy(L.cfg, p, n); L.cfg_n = (int)n; } pthread_mutex_unlock(&L.mu); }
/* One access unit; a keyframe carries its parameter sets.  Returns nonzero when the reader will miss a frame. */
static int live_frame(const u8 *p, u32 n, int idr, u64 us){
    int bad = 1, pre = 0; pthread_mutex_lock(&L.mu);
    if (!L.open || !L.q) { pthread_mutex_unlock(&L.mu); return 0; }
    if (idr) { int sps = 0; for (u32 i = 0; i + 4 < n && i < 512; i++) if (!p[i] && !p[i+1] && p[i+2] == 1 && (p[i+3] & 31) == 7) { sps = 1; break; } if (!sps) pre = L.cfg_n; }
    u64 seq = ++L.seq; u32 len = n + (u32)pre;
    if (len <= 4u << 20 && !vq_lock(L.q, 20000000ull)) {
        struct vq *q = L.q; u64 end = q->tail + len;
        for (int i = 0; i < VQ_SLOTS; i++) if (q->frames[i].length && end - q->frames[i].offset > VQ_BYTES) q->frames[i].length = 0;
        const u8 *part[2] = { L.cfg, p }; u32 size[2] = { (u32)pre, n }; u64 at = q->tail;
        for (int k = 0; k < 2; k++) { u32 o = (u32)(at & (VQ_BYTES - 1)), c = VQ_BYTES - o; if (c > size[k]) c = size[k]; memcpy(q->bytes + o, part[k], c); memcpy(q->bytes, part[k] + c, size[k] - c); at += size[k]; }
        q->frames[seq % VQ_SLOTS] = (struct vq_frame){ seq, q->tail, now_ns(), (us / 1000000ull) << 32 | ((us % 1000000ull) << 32) / 1000000ull, len, L.gen, (u32)idr, 0 };
        q->tail = end; q->sequence = seq; pthread_mutex_unlock(&q->lock); vq_wake(q); G.queued++; bad = 0;
    } else G.queue_err++;
    pthread_mutex_unlock(&L.mu); return bad;
}
/* Requests of the root side: a fresh keyframe, or a restart of a silent stream. */
static int live_request(const char *name, const char *fmt, u64 *seen){
    char p[160], b[128]; struct stat st; live_path(p, sizeof p, name); int fd = open(p, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK); if (fd < 0) return 0;
    ssize_t n = fstat(fd, &st) || !S_ISREG(st.st_mode) || (st.st_mode & 022) ? -1 : read(fd, b, sizeof b - 1); close(fd); if (n <= 0) return 0; b[n] = 0;
    unsigned g; unsigned long s; if (sscanf(b, fmt, &g, &s) != 2 || g != L.gen || s <= *seen) return 0;
    *seen = s; return 1;
}
static void live_poll(void){
    u64 t = now_ns(); if (!L.open || t < L.next_poll) return; L.next_poll = t + 100000000ull;
    int k = live_request("keyframe.req", "SMARTLINK-KEYFRAME 2 %u %lu", &L.key_seen), r = live_request("resume.req", "SMARTLINK-ZOOM 1 %u %lu", &L.resume_seen);
    if (k || r) { ev("%s requested by the decoder", k ? "keyframe" : "restart"); K.want = 1; }
}

/* Encoded pictures wait here for the paced sender thread. */
#define ON 3
struct out { u8 *d; int n, idr; u64 t_ns; unsigned gen; struct target t; };
static struct { pthread_mutex_t mu; pthread_cond_t cv; struct out q[ON]; int head, cnt; volatile int fail; } O = { PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER };

static void *sender(void *arg){
    (void)arg; struct emit_ctx ec; memset(&ec, 0, sizeof ec); ec.fd = -1; unsigned gen = 0; struct tsmux mux; u64 t0 = 0, pts0 = 0, last_psi = 0;
    for (;;) {
        pthread_mutex_lock(&O.mu); while (!O.cnt) pthread_cond_wait(&O.cv, &O.mu); struct out o = O.q[O.head]; pthread_mutex_unlock(&O.mu);
        if (!o.d) { if (ec.fd >= 0) { close(ec.fd); ec.fd = -1; ev("route closed"); } }
        else {
            if (ec.fd < 0 || gen != o.gen) {
                if (ec.fd >= 0) { close(ec.fd); ec.fd = -1; }
                gen = o.gen; const struct target *tg = &o.t; ec.unix_mode = tg->relay[0] != 0; ec.v6 = strchr(tg->dst, ':') != 0; ec.next_ns = 0; int okp = 1;
                if (ec.unix_mode) { memset(&ec.dstu, 0, sizeof ec.dstu); ec.dstu.sun_family = AF_UNIX; snprintf(ec.dstu.sun_path, sizeof ec.dstu.sun_path, "%s", tg->relay); }
                memset(&ec.dst6, 0, sizeof ec.dst6); memset(&ec.dst4, 0, sizeof ec.dst4);
                ec.dst6.sin6_family = AF_INET6; ec.dst6.sin6_port = htons((u16)tg->dport); ec.dst4.sin_family = AF_INET; ec.dst4.sin_port = htons((u16)tg->dport);
                if (!ec.unix_mode) { okp = ec.v6 ? inet_pton(AF_INET6, tg->dst, &ec.dst6.sin6_addr) : inet_pton(AF_INET, tg->dst, &ec.dst4.sin_addr); ec.dst6.sin6_scope_id = if_nametoindex(tg->iface); }
                if (okp == 1 && o.idr) ec.fd = sock_open(tg);
                if (ec.fd >= 0) { memset(&mux, 0, sizeof mux); mux.ssrc = 100000; mux.seq = tg->have_seed ? (u16)tg->seq : 0; mux.emit = emit_dgram; mux.ctx = &ec; t0 = o.t_ns; pts0 = tg->pts90; last_psi = 0; ev("route open"); }
            }
            if (ec.fd < 0) O.fail = 1;
            else {
                ec.gap_ns = 800000000ull / (u64)o.t.fps / (u64)(o.n / 1128 + 2); if (ec.gap_ns < 500000ull) ec.gap_ns = 500000ull;   /* the cluster cannot take a large frame in one burst */
                u64 pts = pts0 + ((o.t_ns - t0) / 1000ull) * 9 / 100; int psi = o.idr || o.t_ns - last_psi > 500000000ull; if (psi) last_psi = o.t_ns;
                mux.ms = (u32)(now_ns() / 1000000ull);
                if (ts_write_au(&mux, o.d, o.n, pts & 0x1ffffffffull, o.idr, psi) < 0) O.fail = 2;
            }
        }
        free(o.d); pthread_mutex_lock(&O.mu); O.head = (O.head + 1) % ON; O.cnt--; pthread_mutex_unlock(&O.mu);
    }
    return 0;
}
static int out_room(void){ pthread_mutex_lock(&O.mu); int n = ON - O.cnt; pthread_mutex_unlock(&O.mu); return n; }
static int out_put(const struct out *o){
    pthread_mutex_lock(&O.mu); int ok = O.cnt < ON; if (ok) { O.q[(O.head + O.cnt) % ON] = *o; O.cnt++; pthread_cond_signal(&O.cv); } pthread_mutex_unlock(&O.mu); return ok;
}

#define KEEP_NS  500000000ull                             /* a still map is repeated, so that the cluster sees a live stream */
#define GOP_NS  2000000000ull                             /* own keyframes: a lost datagram is repaired without asking the phone */
#define BLACK_NS 1500000000ull
static int picture_blank(const HPic *p, int top){
    for (int y = top + 8; y < top + 480; y += 16) for (int x = 8; x < 1280; x += 16) if (p->p[0][y * p->st[0] + x] > 28) return 0;
    return 1;
}
static void *worker(void *arg){
    (void)arg;
    static HDec dec; static HEnc enc; static u8 buf[1 << 20];
    u64 last_load = 0, last_stat = 0, last_enc = 0, last_key = 0, idr_at = 0; unsigned last_req = 0, gen = 0; int routed = 0, need_key = 1, fresh = 0, bad = 0, qp = 24, codec = 0, cold = 1;
    const HPic *pic = 0;
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), 5);                   /* the unit's own threads come first */
    for (;;) {
        pthread_mutex_lock(&Q.mu);
        if (!Q.stop && !Q.cnt) { struct timespec ts; clock_gettime(CLOCK_REALTIME, &ts); ts.tv_nsec += 100000000; if (ts.tv_nsec >= 1000000000) { ts.tv_nsec -= 1000000000; ts.tv_sec++; } pthread_cond_timedwait(&Q.cv, &Q.mu, &ts); }
        if (Q.stop) { pthread_mutex_unlock(&Q.mu); break; }
        struct au a = { 0, 0, 0, 0 }; int left = 0;
        if (Q.cnt) { a = Q.q[Q.head]; Q.head = (Q.head + 1) % QN; Q.cnt--; left = Q.cnt; }
        pthread_mutex_unlock(&Q.mu);
        u64 t = now_ns();
        if (t - last_load > 1000000000ull) { last_load = t; load_target(); }
        if (t - last_stat > 2000000000ull) { last_stat = t; note_status(); }
        if (!G.session) { pic = 0; bad = 0; }
        struct target tg; pthread_mutex_lock(&T.mu); tg = T.t; pthread_mutex_unlock(&T.mu);
        if (a.d && !tg.valid && a.idr != 2) { free(a.d); a.d = 0; pic = 0; cold = 1; }
        if (a.d && tg.valid && cold && a.idr != 2) { cold = 0; if (codec > 0 && a.idr != 1) K.want = 1; }
        if (a.d && !codec) { codec = hd_init(&dec) || he_init(&enc, 80, 30) ? -1 : 1; if (codec < 0) ev("codec: no memory"); }
        if (a.d && codec > 0) {                                               /* every frame is decoded: later ones refer to it */
            const HPic *np = 0; int r = hd_decode(&dec, a.d, a.n, &np); u64 u = (now_ns() - t) / 1000;
            if (r > 0) {
                G.dec_us = (unsigned)((G.dec_us * 15 + u) / 16); if (u > G.peak_us) G.peak_us = (unsigned)u;
                if (a.idr == 1) idr_at = t;
                if (dec.w != 80 || dec.h * 16 < 480) { if (bad++ == 0) ev("codec: unexpected picture %dx%d", dec.w * 16, dec.h * 16); pic = 0; }
                else { pic = np; fresh = 1; bad = 0; if (dec.qp_n > 60) qp = h_clip(dec.qp_sum / dec.qp_n, 18, 32); }
            } else if (r < 0) {
                pic = 0; G.dec_err++; if (bad < 4 || bad % 200 == 0) ev("codec: %s", dec.err ? dec.err : "?");
                if (bad++ < 300) K.want = 1;                                  /* the phone sends keyframes rarely: ask for one */
            }
        }
        free(a.d);
        if (!enabled() || !tg.valid) {
            if (routed) { struct out o = { 0, 0, 0, 0, 0, { 0 } }; if (out_put(&o)) routed = 0; }
            phase(!enabled() ? "disabled" : L.open ? "queue" : "no-target"); continue;
        }
        if (!routed) { routed = 1; gen++; need_key = 1; last_req = tg.key; O.fail = 0; }
        if (O.fail) { phase(O.fail == 1 ? "bind-wait" : "send-error"); O.fail = 0; gen++; need_key = 1; }
        if (tg.key != last_req) { last_req = tg.key; need_key = 1; }          /* the cluster asked for a decodable picture */
        if (!pic) { if (G.session) phase("wait-idr"); continue; }
        u64 since = t - last_enc, step = 1000000000ull / (u64)tg.fps;
        if (!(fresh ? since + 4000000ull >= step : since >= KEEP_NS) && !(need_key && since > 50000000ull)) continue;
        if (left > 6 && since < 400000000ull) { G.late++; continue; }         /* behind the phone: decode first */
        if (out_room() < 2) continue;                                         /* one slot stays free for the close marker */
        int top = tg.top; if (top + 480 > dec.h * 16) top = dec.h * 16 - 480;
        if (t - idr_at < BLACK_NS && picture_blank(pic, top)) continue;       /* the phone starts with black pictures */
        int key = need_key || t - last_key >= GOP_NS;
        HSrc src = { { pic->p[0] + top * pic->st[0], pic->p[1] + top / 2 * pic->st[1], pic->p[2] + top / 2 * pic->st[2] }, { pic->st[0], pic->st[1], pic->st[2] }, dec.c.mb, dec.w, dec.h, top };
        u64 t1 = now_ns(); int n = he_encode(&enc, &src, qp, key, buf, sizeof buf); u64 u = (now_ns() - t1) / 1000;
        G.enc_us = (unsigned)((G.enc_us * 15 + u) / 16); if (u > G.peak_us) G.peak_us = (unsigned)u;
        if (n <= 0) { need_key = 1; G.dropped++; continue; }
        struct out o = { malloc((size_t)n), n, key, t, gen, tg }; if (!o.d) { need_key = 1; continue; } memcpy(o.d, buf, (size_t)n);
        if (!out_put(&o)) { free(o.d); need_key = 1; continue; }
        last_enc = t; fresh = 0; need_key = 0; if (key) last_key = t; G.coded++;
        phase("streaming");
    }
    return 0;
}

static void worker_start(void){
    if (Q.started) return;
    Q.started = 1;
    pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    pthread_t snd; if (pthread_create(&snd, &at, sender, 0) || pthread_create(&Q.th, &at, worker, 0)) Q.started = 0;
    pthread_attr_destroy(&at);
}

static void enqueue(const u8 *d, int n, int idr){
    if (!Q.started) return;
    u8 *c = malloc((size_t)n); if (!c) return; memcpy(c, d, (size_t)n);
    pthread_mutex_lock(&Q.mu);
    if (Q.cnt == QN) {   /* overload: drop everything up to the next IDR */
        for (int i = 0; i < Q.cnt; i++) free(Q.q[(Q.head + i) % QN].d);
        Q.cnt = 0; Q.need_idr = 1; G.dropped += QN; K.want = 1;
    }
    if (!(Q.need_idr && !idr)) { if (idr == 1) Q.need_idr = 0; Q.q[(Q.head + Q.cnt) % QN] = (struct au){ c, n, idr, now_ns() }; Q.cnt++; c = 0; }
    pthread_cond_signal(&Q.cv);
    pthread_mutex_unlock(&Q.mu);
    free(c);
}

/* ---------------------------------------------------------- the endpoints */
struct pair {
    u8 video[0x80] __attribute__((aligned(16))), input[0x80] __attribute__((aligned(16)));
    void *video_vt[16], *input_vt[8];
    void *cb_vt[10]; void *handler;
    void *cfgs[8];
    int built;
};
static struct pair P;   /* static, never freed; stock teardown never sees it (see shutdown hook) */

static u64 noop(void *self){ (void)self; return 0; }

static int iobuf_view(const void *sp, u64 skip, const u8 **p, u64 *n){
    if (!sp) return -1;
    const u8 *io = *(const u8 *const *)((const u8 *)sp + 8); if (!io) return -1;
    const u8 *base = *(const u8 *const *)io; u64 off = *(const u64 *)(io + 16), lim = *(const u64 *)(io + 24);
    if (!base || off > lim || skip > lim - off) return -1;
    *p = base + off + skip; *n = lim - off - skip; return 0;
}

static int cb_codec(void *self, const void *data, u64 len){
    (void)self; G.codec_cfg++;
    if (data && len && len < 512 && enabled()) { live_config(data, len); enqueue(data, (int)len, 2); }
    return 0;
}
static int cb_frame(void *self, u64 ts, const void *sp, u64 skip){
    const u8 *p; u64 n;
    if (iobuf_view(sp, skip, &p, &n) == 0 && n > 4 && n < (1 << 21)) {
        int idr = 0;
        for (u64 i = 0; i + 4 < n && i < 4096; i++) if (p[i] == 0 && p[i+1] == 0 && p[i+2] == 1 && (p[i+3] & 0x1f) == 5) { idr = 1; break; }
        G.frames++; G.bytes += n; if (idr) { G.idrs++; key_got(); }
        if (enabled()) { if (live_frame(p, (u32)n, idr, ts)) K.want = 1; enqueue(p, (int)n, idr); }
    }
    S.ack(self, (int)U32(self, 0x24), 1);
    return 0;
}
static int cb_start(void *self, int session){
    (void)session; if (!K.st) ev("video start"); K.stopped = 0; G.session = 1; pthread_mutex_lock(&Q.mu); Q.video_ep = self; Q.need_idr = 1; pthread_mutex_unlock(&Q.mu);
    if (enabled()) live_session(1);
    phase("sink-started"); return 0;
}
static int cb_stop(void *self, int session){ (void)self; (void)session;
    if (K.st) K.stopped = 1; else { ev("video stop by the phone"); G.session = 0; live_session(0); }   /* our own focus toggle is not a session end */
    pthread_mutex_lock(&Q.mu); Q.need_idr = 1; pthread_mutex_unlock(&Q.mu); if (!K.st) phase("sink-stopped"); return 0; }
static int cb_config(void *self, int index){ (void)self; return index == 0 ? 0 : -8; }
static int cb_focus(void *self, const void *request){ S.vs_focus(self, (int)U32(request, 0x28), 0); return 1; }

/* What is announced to the phone.  After every two sessions in a row that break off within a minute without a goodbye the next,
 * plainer offer is made; it then stays until the unit restarts. */
enum { OFFER_FULL, OFFER_TURN_CARD, OFFER_NO_UI, OFFER_15 };
static const char *const OFFER[] = { "4.3, phone turn card hidden", "4.3, phone turn card left on", "4.3 without screen layout", "1.5" };
static struct { int strikes, offer, modern; u64 unexpected; } V;

/* Discovery tagging: cluster display type/id on our service, main display on stock ones. */
static void tag_service(void *resp, u32 id, int cluster){
    DBG("tag_service id=%u cluster=%d", id, cluster);
    u32 count = U32(resp, 0x28); void *rep = PTR(resp, 0x30);
    if (!rep || count > 255) return;
    for (u32 i = 0; i < count; i++) {
        void *s = PTR(rep, 8 + (u64)i * 8);
        if (!s || U32(s, 0x88) != id) continue;
        u32 bits = U32(s, 0x18);
        if (bits & 4) {
            const u8 video[] = { 0x30, (u8)cluster, 0x38, (u8)cluster };
            merge_fragment(PTR(s, 0x28), video, sizeof video, S.c_media, S.m_media, S.d_media);
            if (cluster) {
                void *media = PTR(s, 0x28), *cfgs = PTR(media, 0x48); u32 n = U32(media, 0x40);
                if (cfgs && n <= 8) for (u32 j = 0; j < n; j++) {
                    /* UiConfig: 120+120 px borders of the coded frame; hide the phone's own turn card (element 5) */
                    const u8 ui[] = { 0x5a, 0x08, 0x0a, 0x04, 0x08, 0x78, 0x10, 0x78, 0x28, 0x05 };
                    u8 w[sizeof ui]; int z = V.offer == OFFER_FULL ? sizeof ui : sizeof ui - 2;
                    if (V.offer >= OFFER_NO_UI) break;
                    memcpy(w, ui, sizeof ui); w[1] = (u8)(z - 2);
                    merge_fragment(PTR(cfgs, 8 + (u64)j * 8), w, z, S.c_vcfg, S.m_vcfg, S.d_vcfg);
                }
            }
        }
        if (bits & 8) {
            const u8 in[] = { 0x28, (u8)cluster };
            merge_fragment(PTR(s, 0x30), in, sizeof in, S.c_insrc, S.m_insrc, S.d_insrc);
        }
    }
}
static void video_discovery(void *self, void *resp){ S.vs_discovery(self, resp); tag_service(resp, 40, 1); }
static void input_discovery(void *self, void *resp){
    (void)self;
    static const u8 entry[] = { 0x0a, 0x0c, 0x08, 0x29, 0x22, 0x08, 0x0a, 0x04, 0x17, 0x80, 0x80, 0x04, 0x28, 0x01 };
    merge_fragment(resp, entry, sizeof entry, S.c_resp, S.m_resp, S.d_resp);
}
static int input_route(void *self, u8 ch, u16 type, const void *sp){
    if (type != 0x8002) return -253;
    if (!((u8 *)self)[8] || ((u8 *)self)[9] != ch) return -253;
    const u8 *p; u64 n; if (iobuf_view(sp, 2, &p, &n) || n > 4096) return -8;
    u64 req[64]; memset(req, 0, sizeof req); S.c_kbr(req);
    int ok = S.parse(req, p, (int)n) & 0xff, status = 0;
    if (ok) {
        u32 cnt = U32(req, 0x20); void *rep = PTR(req, 0x28);
        if (cnt > 64 || (cnt && !rep)) status = -18;
        else for (u32 i = 0; i < cnt; i++) { u32 k = U32(rep, 8 + (u64)i * 4); if (k != 23 && k != 65536) status = -18; }
    }
    S.d_kbr(req);
    if (!ok) return -8;
    u8 reply[13] = { 0x80, 0x03, 0x08 }; u32 sz = 3; u64 v = (u64)(i64)status;
    do { u8 b = v & 127; v >>= 7; reply[sz++] = b | (v ? 128 : 0); } while (v);
    S.queue(PTR(self, 0x10), ch, reply, sz);
    return 0;
}

static int build_pair(void *router){
    DBG("build_pair router=%p", router);
    void **slots = (void **)((u8 *)router + 0x100);
    if (slots[40] || slots[41]) return 0;                    /* id collision: do nothing */
    memset(&P, 0, sizeof P);
    for (int i = 0; i < 16; i++) P.video_vt[i] = S.vt_video[i];
    for (int i = 0; i < 8; i++) P.input_vt[i] = S.vt_base[i];
    for (int i = 0; i < 10; i++) P.cb_vt[i] = (void *)noop;
    P.handler = P.cb_vt;
    P.video_vt[0] = P.video_vt[1] = (void *)noop;            /* never destroyed by anybody */
    P.video_vt[7] = (void *)video_discovery; P.video_vt[9] = (void *)cb_codec; P.video_vt[10] = (void *)cb_frame;
    P.video_vt[11] = (void *)cb_start; P.video_vt[12] = (void *)cb_stop; P.video_vt[13] = (void *)cb_config; P.video_vt[14] = (void *)cb_focus;
    PTR(P.video, 0) = P.video_vt; PTR(P.video, 0x10) = router; U32(P.video, 0x18) = 40; U32(P.video, 0x20) = 3; U32(P.video, 0x24) = 0xffffffffu;
    U32(P.video, 0x28) = 8; P.video[0x48] = 1; PTR(P.video, 0x58) = &P.handler;
    PTR(P.video, 0x60) = P.cfgs; PTR(P.video, 0x68) = P.cfgs; PTR(P.video, 0x70) = P.cfgs + 8;
    /* stock setter -> stock discovery and media setup: 720p H.264, 240 px vertical margin, 160 dpi */
    DBG("add_cfg");
    if (S.vs_add_cfg(P.video, 2, 30, 0, 240, 160, 160, 3, 10000) != 0) return 0;
    DBG("add_cfg done");
    P.input_vt[0] = P.input_vt[1] = (void *)noop; P.input_vt[5] = (void *)input_route; P.input_vt[7] = (void *)input_discovery;
    PTR(P.input, 0) = P.input_vt; PTR(P.input, 0x10) = router; U32(P.input, 0x18) = 41;
    slots[40] = P.video; slots[41] = P.input; P.built = 1;
    return 1;
}

static void hook_populate(void *router, void *resp){
    int pair = 0;
    if (enabled()) pair = build_pair(router);
    DBG("pair=%d, calling stock populate", pair);
    S.pop(router, resp);
    DBG("stock populate done");
    if (!pair) return;
    void **slots = (void **)((u8 *)router + 0x100);
    for (u32 id = 0; id < 255; id++) {                       /* stock services are the main display */
        void *s = slots[id]; if (!s || id == 40 || id == 41) continue;
        if (*(void **)s == (void *)S.vt_video || *(void **)s == (void *)S.vt_input) tag_service(resp, id, 0);
    }
    phase("registered");
}
static struct { u64 rx, pong, nav, start; int ch, type, bye; } RX;
/* Last control traffic of the session, dumped when it ends: direction, channel, type, size, age.  No contents. */
static struct { u64 t; u32 n; u16 type; u8 ch, out; } TR[96]; static volatile unsigned TRN;
static void trace_msg(int out, u8 ch, int type, u64 n){
    if (type < 0 || (type <= 1 && ch) || type == 0x8004 || (out && type == 0x8003)) return;                                            /* media data, acks, sensor batches */
    unsigned i = __atomic_fetch_add(&TRN, 1, __ATOMIC_RELAXED) % 96; TR[i].t = now_ns(); TR[i].n = (u32)n; TR[i].type = (u16)type; TR[i].ch = ch; TR[i].out = (u8)out;
}
static void trace_dump(void){
    u64 t = now_ns(); unsigned e = TRN, b = e > 96 ? e - 96 : 0; char l[220]; int n = 0;
    for (unsigned i = b; i < e; i++) {
        n += snprintf(l + n, sizeof l - (size_t)n, " %c%u:%x/%u@%lld", TR[i % 96].out ? '>' : '<', TR[i % 96].ch, TR[i % 96].type, TR[i % 96].n, -(long long)((t - TR[i % 96].t) / 1000000ull));
        if (n > 130 || i + 1 == e) { ev("last messages:%s", l); n = 0; }
    }
    TRN = 0;
}
static void nav_seen_reset(void);
static void hook_shutdown(void *router){
    void **slots = (void **)((u8 *)router + 0x100);
    if (slots[40] == P.video) slots[40] = 0;                 /* stock teardown must not touch static objects */
    if (slots[41] == P.input) slots[41] = 0;
    { u64 t = now_ns();
#define AGO(x) (x ? (long)((t - x) / 1000000ull) : -1L)
      ev("router shutdown (frames %llu; ms since last: message %ld, ping reply %ld, navigation %ld)", (unsigned long long)G.frames, AGO(RX.rx), AGO(RX.pong), AGO(RX.nav));
#undef AGO
      if (V.unexpected) ev("unknown messages not answered: %llu", (unsigned long long)V.unexpected);
      trace_dump();
      if (G.session && RX.start) { if (!RX.bye && t - RX.start < 60000000000ull) V.strikes++; else V.strikes = 0; }
      if (V.strikes >= 2 && V.offer < OFFER_15) { V.strikes = 0; V.offer++; ev("two short sessions in a row, next offer: %s", OFFER[V.offer]); }
      V.unexpected = 0; V.modern = 0;
      memset(&RX, 0, sizeof RX); nav_seen_reset(); }
    G.session = 0; K.st = 0; K.want = 0; live_session(0); pthread_mutex_lock(&Q.mu); Q.video_ep = 0; Q.need_idr = 1; pthread_mutex_unlock(&Q.mu);
    S.shut(router); phase("idle");
}


/* The unit announces protocol 1.5 (00 01 | 00 01 | 00 05). Phones only send the newer navigation messages
 * (0x8006/0x8007) and honour the UI configuration when they are told 4.3 (00 01 | 00 04 | 00 03). Only this exact
 * stock frame is rewritten; everything else passes through. */
static int hook_qou(void *router, u8 ch, void *data, u64 len){
    static const u8 stock[6] = {0, 1, 0, 1, 0, 5}, newer[6] = {0, 1, 0, 4, 0, 3};
    if (len == 6 && data && !memcmp(data, stock, 6) && enabled()) { V.modern = V.offer != OFFER_15; ev("offer: %s", OFFER[V.offer]); if (V.modern) { memcpy(data, newer, 6); G.ver_bump++; } }
    return S.qou(router, ch, data, len);
}

/* A 4.3 phone may send messages the stock 1.5 receiver does not know.  The stock reply "unexpected message" (255) makes the
 * phone give up the whole connection, so such messages are only noted. */
static void hook_unexpected(void *router, u8 ch){
    if (!V.modern) { S.unexp(router, ch); return; }
    if (V.unexpected++ < 12) ev("unknown message ch %d type 0x%x: not answered", ch, RX.type);
}
static int hook_queue(void *router, u8 ch, void *data, u64 len){
    if (data && len >= 2) trace_msg(1, ch, ((u8 *)data)[0] << 8 | ((u8 *)data)[1], len);
    return S.queue(router, ch, data, len);
}

/* Receive path of every channel: log the end-of-session messages, then run the keyframe state machine. */
static int hook_route(void *router, u8 ch, const void *sp){
    const u8 *p; u64 n, t = now_ns(); int type = -1;
    if (!iobuf_view(sp, 0, &p, &n) && n >= 2) type = p[0] << 8 | p[1];
    if (RX.rx && t - RX.rx > 1500000000ull) ev("receive gap %llu ms after ch %d type 0x%x", (unsigned long long)((t - RX.rx) / 1000000ull), RX.ch, RX.type);
    RX.rx = t; RX.ch = ch; RX.type = type; if (!RX.start && G.session) RX.start = t; trace_msg(0, ch, type, type < 0 ? 0 : n);
    if (ch == 0 && type == 12) RX.pong = t;
    if (type == 0x8006 || type == 0x8007) RX.nav = t;
    if (ch == 0 && !iobuf_view(sp, 0, &p, &n) && n >= 2 && p[0] == 0 && (p[1] == 15 || p[1] == 16)) {
        RX.bye = 1;
        ev("%s from the phone, payload %02x %02x", p[1] == 15 ? "ByeByeRequest" : "ByeByeResponse", n > 2 ? p[2] : 0, n > 3 ? p[3] : 0); }
    int r = S.route(router, ch, sp);
    u64 dt = now_ns() - t; if (dt > 500000000ull) ev("handler ch %d type 0x%x took %llu ms", ch, type, (unsigned long long)(dt / 1000000ull));
    key_tick();
    return r;
}
static void hook_fatal(void *router, int status){ ev("unrecoverable error %d", status); S.fatal(router, status); }

/* The 4.3 protocol repeats the full state about once a second; the stock 1.5 path expects an event only on change.
 * Pass changes at once, identical state at most every 10 s. */
static struct { struct nav_out last; u64 t; } SEEN[2];
static void nav_seen_reset(void){ memset(SEEN, 0, sizeof SEEN); }
static int nav_changed(int i, const struct nav_out *o){
    u64 t = now_ns();
    if (SEEN[i].t && SEEN[i].last.n == o->n && !memcmp(SEEN[i].last.w, o->w, o->n) && t - SEEN[i].t < 10000000000ull) return 0;
    SEEN[i].last = *o; SEEN[i].t = t; return 1;
}
static int hook_nav_route(void *self, u8 ch, u16 type, const void *sp){
    if ((type == 0x8006 || type == 0x8007) && enabled()) {
        const u8 *p; u64 n; struct nav_out o;
        if (iobuf_view(sp, 2, &p, &n) || n > 8192) { G.nav_bad++; return -8; }
        int r = type == 0x8006 ? nav_turn_event(p, (u32)n, &o) : nav_distance_event(p, (u32)n, &o);
        if (r <= 0) { if (r < 0) G.nav_bad++; return 0; }
        if (!nav_changed(type == 0x8007, &o)) return 0;
        u64 obj[64]; memset(obj, 0, sizeof obj);
        if (type == 0x8006) {
            S.c_turn(obj); if (S.parse(obj, o.w, (int)o.n) & 0xff) { S.h_turn(self, obj); G.nav_turn++; } else G.nav_bad++; S.d_turn(obj);
        } else {
            S.c_dist(obj); if (S.parse(obj, o.w, (int)o.n) & 0xff) { S.h_dist(self, obj); G.nav_dist++; } else G.nav_bad++; S.d_dist(obj);
        }
        return 0;
    }
    return S.nav_route(self, ch, type, sp);
}

/* -------------------------------------------------------------- bring-up */
static int verify_receiver(void){
    struct plt_find f = { "libreceiver-lib.so", "", 0, 0, {0} };
    if (!dl_iterate_phdr(plt_cb, &f) || !f.path[0]) return -1;
    u8 h[32]; u64 size;
    if (file_sha(f.path, h, &size) || size != RECEIVER_SIZE || (memcmp(h, RECEIVER_SHA[0], 32) && memcmp(h, RECEIVER_SHA[1], 32))) return -1;
    G.base = f.base; snprintf(G.path, sizeof G.path, "%s", f.path); return 0;
}

static int install(void){
    struct { const char *name; void *stock, *hook; void **slot; void *old; } h[] = {
        { "_ZN13MessageRouter32populateServiceDiscoveryResponseEP24ServiceDiscoveryResponse", (void *)S.pop, (void *)hook_populate, 0, 0 },
        { "_ZN13MessageRouter8shutdownEv", (void *)S.shut, (void *)hook_shutdown, 0, 0 },
        { "_ZN13MessageRouter24queueOutgoingUnencryptedEhPvm", (void *)S.qou, (void *)hook_qou, 0, 0 },
        { "_ZN13MessageRouter12routeMessageEhRK10shared_ptrI8IoBufferE", (void *)S.route, (void *)hook_route, 0, 0 },
        { "_ZN13MessageRouter18unrecoverableErrorE13MessageStatus", (void *)S.fatal, (void *)hook_fatal, 0, 0 },
        { "_ZN13MessageRouter21sendUnexpectedMessageEh", (void *)S.unexp, (void *)hook_unexpected, 0, 0 },
        { "_ZN13MessageRouter13queueOutgoingEhPvm", (void *)S.queue, (void *)hook_queue, 0, 0 },
        { 0, (void *)S.nav_route, (void *)hook_nav_route, 0, 0 } };              /* vtable slot */
    enum { N = sizeof h / sizeof *h };
    for (int i = 0; i < N; i++) {
        if (h[i].name) { if (find_plt(h[i].name, &h[i].slot) || *h[i].slot != h[i].stock) return -1; }
        else { for (int j = 0; j < 12; j++) if (S.vt_nav[j] == h[i].stock) { h[i].slot = &S.vt_nav[j]; break; } if (!h[i].slot) return -1; }
    }
    for (int i = 0; i < N; i++)
        if (patch_slot(h[i].slot, h[i].hook, &h[i].old)) { while (i--) patch_slot(h[i].slot, h[i].old, 0); return -1; }
    return 0;
}

#ifndef SK_NO_CTOR
__attribute__((constructor))
#endif
__attribute__((visibility("default"))) void sk_aa_init(void){
    snprintf(G.phase, sizeof G.phase, "off");
    if (verify_receiver()) { return; }
    if (resolve_all()) { return; }
    if (install()) { return; }
    G.armed = 1; worker_start(); phase("armed");
}

#ifdef SK_TESTHOOKS
void sk_aa_test_focus(void (*f)(void *, int, int)){ S.vs_focus = f; }
int sk_aa_test_route(void *r, u8 ch, const void *sp, int (*stock)(void *, u8, const void *)){ S.route = stock; return hook_route(r, ch, sp); }
int sk_aa_test_armed(void){ return G.armed; }
int sk_aa_test_qou(void *r, u8 ch, void *d, u64 n, int (*rec)(void *, u8, void *, u64)){ S.qou = rec; return hook_qou(r, ch, d, n); }
unsigned sk_aa_test_vbump(void){ return G.ver_bump; }
void sk_aa_test_offer(int o){ V.offer = o; }
void sk_aa_test_shutdown(void *r, void (*stock)(void *)){ S.shut = stock; G.session = 1; if (!RX.start) RX.start = now_ns(); hook_shutdown(r); }
int sk_aa_test_get_offer(void){ return V.offer; }
void sk_aa_test_unexp(void *r, void (*stock)(void *, u8), int modern){ S.unexp = stock; V.modern = modern; hook_unexpected(r, 9); }
void sk_aa_test_populate(void *router, void *resp){
    void **slot; if (find_plt("_ZN13MessageRouter32populateServiceDiscoveryResponseEP24ServiceDiscoveryResponse", &slot)) return;
    ((void (*)(void *, void *))*slot)(router, resp);
}
#endif
