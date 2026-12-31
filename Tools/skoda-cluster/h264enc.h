/* Copyright 2026 lurii */
/* Small H.264 Baseline encoder for the cluster: 1280x480, one slice, one reference, CAVLC, I16x16/I4x4/P16x16/P16x8/P_Skip.
 * Motion vectors of the decoded phone picture serve as search candidates. */
#ifndef SK_H264ENC_H
#define SK_H264ENC_H
#include "h264common.h"
typedef struct { hu8 *p; int cap, o; hu64 v; int n; int ovf; } HW;
static inline void hw_put(HW *w, int n, hu32 x){ w->v = w->v << n | (hu64)x; w->n += n; while (w->n >= 8) { w->n -= 8; if (w->o < w->cap) w->p[w->o++] = (hu8)(w->v >> w->n); else w->ovf = 1; } }
static inline void hw_ue(HW *w, hu32 x){ x++; int l = 31 - __builtin_clz(x); hw_put(w, l, 0); hw_put(w, l + 1, x); }
static inline void hw_se(HW *w, int x){ hw_ue(w, x > 0 ? (hu32)(2 * x - 1) : (hu32)(-2 * x)); }
static inline void hw_trail(HW *w){ hw_put(w, 1, 1); if (w->n) hw_put(w, 8 - w->n, 0); }
typedef struct {
    int w, h, qp, qpc, fn, idrid, cur, frames; HPic rec[2]; HCtx c; hu8 *last, *settled; hu8 *raw; int rawcap; hu8 inv_i[48], inv_p[48]; int have_last;
    int n_skip, n_inter, n_intra;
} HEnc;
typedef struct { const hu8 *p[3]; int st[3]; HMb *mb; int mbw, mbh, top; } HSrc;   /* top: luma row of the crop, for the vector hints; mb may be 0 */

static int he_init(HEnc *e, int mbw, int mbh){
    memset(e, 0, sizeof *e); e->w = e->c.w = mbw; e->h = e->c.h = mbh; e->rawcap = mbw * mbh * 800; e->fn = 0;
    e->c.mb = calloc((size_t)(mbw * mbh), sizeof(HMb)); e->raw = malloc((size_t)e->rawcap); e->last = calloc((size_t)(mbw * mbh), 384); e->settled = calloc((size_t)(mbw * mbh), 1);
    if (!e->c.mb || !e->raw || !e->last || !e->settled || hpic_alloc(&e->rec[0], mbw, mbh) || hpic_alloc(&e->rec[1], mbw, mbh)) return -1;
    for (int i = 0; i < 48; i++) { e->inv_i[H_CBP_I[i]] = (hu8)i; e->inv_p[H_CBP_P[i]] = (hu8)i; }
    return 0;
}
static void he_free(HEnc *e){ free(e->c.mb); free(e->raw); free(e->last); free(e->settled); hpic_free(&e->rec[0]); hpic_free(&e->rec[1]); memset(e, 0, sizeof *e); }

static void he_residual(HW *w, int nc, int maxc, const hi16 *lv){          /* lv in scan order */
    int idx[16], n = 0, t1 = 0; for (int i = 0; i < maxc; i++) if (lv[i]) idx[n++] = i;
    while (t1 < 3 && t1 < n && h_abs(lv[idx[n - 1 - t1]]) == 1) t1++;
    int k = n * 4 + t1; if (nc < 0) hw_put(w, H_CDC_LEN[k], H_CDC_BITS[k]); else { int t = h_ncidx(nc); hw_put(w, H_CT_LEN[t][k], H_CT_BITS[t][k]); }
    if (!n) return;
    int sl = n > 10 && t1 < 3;
    for (int i = 0; i < n; i++) {
        int v = lv[idx[n - 1 - i]]; if (i < t1) { hw_put(w, 1, v < 0); continue; }
        int c = v > 0 ? 2 * v - 2 : -2 * v - 1; if (i == t1 && t1 < 3) c -= 2;
        if (!sl) { if (c < 14) hw_put(w, c + 1, 1); else if (c < 30) { hw_put(w, 15, 1); hw_put(w, 4, (hu32)(c - 14)); } else { hw_put(w, 16, 1); hw_put(w, 12, (hu32)(c - 30)); } }
        else if (c < 15 << sl) { hw_put(w, (c >> sl) + 1, 1); hw_put(w, sl, (hu32)c & ((1u << sl) - 1)); }
        else { hw_put(w, 16, 1); hw_put(w, 12, (hu32)(c - (15 << sl))); }
        if (!sl) sl = 1;
        if (h_abs(v) > (3 << (sl - 1)) && sl < 6) sl++;
    }
    int zl = idx[n - 1] + 1 - n;
    if (n < maxc) { if (nc < 0) hw_put(w, H_CTZ_LEN[n-1][zl], H_CTZ_BITS[n-1][zl]); else hw_put(w, H_TZ_LEN[n-1][zl], H_TZ_BITS[n-1][zl]); }
    for (int i = n - 1; i > 0 && zl > 0; i--) { int run = idx[i] - idx[i-1] - 1, t = zl > 6 ? 6 : zl - 1; hw_put(w, H_RUN_LEN[t][run], H_RUN_BITS[t][run]); zl -= run; }
}
static inline void he_fdct(const hu8 *s, int ss, const hu8 *p, int ps, hi16 *o){
    int t[16];
    for (int i = 0; i < 4; i++) { int d0 = s[i*ss] - p[i*ps], d1 = s[i*ss+1] - p[i*ps+1], d2 = s[i*ss+2] - p[i*ps+2], d3 = s[i*ss+3] - p[i*ps+3]; int a = d0 + d3, b = d1 + d2, c = d1 - d2, d = d0 - d3; t[i*4] = a + b; t[i*4+1] = 2*d + c; t[i*4+2] = a - b; t[i*4+3] = d - 2*c; }
    for (int i = 0; i < 4; i++) { int a = t[i] + t[12+i], b = t[4+i] + t[8+i], c = t[4+i] - t[8+i], d = t[i] - t[12+i]; o[i] = (hi16)(a + b); o[4+i] = (hi16)(2*d + c); o[8+i] = (hi16)(a - b); o[12+i] = (hi16)(d - 2*c); }
}
static inline int he_q(int c, int mf, int f, int sh){ int a = (h_abs(c) * mf + f) >> sh; if (a > 2047) a = 2047; return c < 0 ? -a : a; }
/* quantise c (raster) into lv (scan order, from position `first`); returns the count and leaves dequantised values in c */
static inline int he_quant(hi16 *c, hi16 *lv, int qp, int intra, int first){
    int n = 0, sh = 15 + qp / 6, f = (1 << sh) / (intra ? 3 : 6); const hu16 *mf = H_MF[qp % 6]; const hu8 *dq = H_DQ[qp % 6]; int mul = 1 << (qp / 6);
    for (int j = first; j < 16; j++) { int r = H_SCAN[j], k = h_cls(r), v = he_q(c[r], mf[k], f, sh); lv[j - first] = (hi16)v; n += v != 0; c[r] = (hi16)(v * dq[k] * mul); }
    return n;
}
static inline int he_sad(const hu8 *a, int as, const hu8 *b, int bs, int w, int h){ hu32 s = 0; for (int y = 0; y < h; y++) { hu32 r = 0; for (int x = 0; x < w; x++) r += (hu32)h_abs(a[y*as+x] - b[y*bs+x]); s += r; } return (int)s; }
static inline int he_sad16h(const hu8 *a, int as, const hu8 *b, int h){ hu32 s = 0; for (int y = 0; y < h; y++) { const hu8 *p = a + y * as, *q = b + y * 16; hu32 r = 0; for (int x = 0; x < 16; x++) r += (hu32)(p[x] > q[x] ? p[x] - q[x] : q[x] - p[x]); s += r; } return (int)s; }
static inline int he_bits(int v){ hu32 u = v > 0 ? (hu32)(2 * v) : (hu32)(-2 * v + 1); return 2 * (31 - __builtin_clz(u)) + 1; }

typedef struct { int best, top, bot; HMv mv, mt, mb; hu8 pb[2][256]; int pi; HMv seen[48]; int ns; HMv pm; int lam; } HMe;
static void he_try(HMe *s, const HPic *r, const hu8 *y, int st, int mx, int my, HMv v){
    int lx = -(mx * 16 + 24) * 4, hx = ((r->sw - mx) * 16 + 8) * 4, ly = -(my * 16 + 24) * 4, hy = ((r->sh - my) * 16 + 8) * 4;
    v.x = (hi16)h_clip(v.x, lx, hx); v.y = (hi16)h_clip(v.y, ly > -500 ? ly : -500, hy < 500 ? hy : 500);          /* level 3.1: +-512 */
    for (int i = 0; i < s->ns; i++) if (s->seen[i].x == v.x && s->seen[i].y == v.y) return;
    if (s->ns < 48) s->seen[s->ns++] = v;
    hu8 *p = s->pb[!s->pi]; h_luma(r, mx * 16, my * 16, v, 16, 16, p, 16);
    int mc = s->lam * (he_bits(v.x - s->pm.x) + he_bits(v.y - s->pm.y)), a = he_sad16h(y, st, p, 8), b = he_sad16h(y + 8 * st, st, p + 128, 8);
    if (a + mc < s->top) { s->top = a + mc; s->mt = v; } if (b + mc < s->bot) { s->bot = b + mc; s->mb = v; }
    if (a + b + mc < s->best) { s->best = a + b + mc; s->mv = v; s->pi = !s->pi; }
}
/* Chroma of one macroblock: prediction already in the reconstruction. Returns the chroma cbp (0..2). */
static int he_chroma(HEnc *e, const HSrc *s, HPic *o, HMb *m, int mx, int my, int intra, hi16 dc[2][4], hi16 ac[2][4][15]){
    int qp = e->qpc, any = 0, dcs = 0, sh = 16 + qp / 6, f = (1 << sh) / (intra ? 3 : 6); hi16 c[2][4][16];
    for (int k = 0; k < 2; k++) {
        const hu8 *y = s->p[k+1] + my * 8 * s->st[k+1] + mx * 8; hu8 *r = o->p[k+1] + my * 8 * o->st[k+1] + mx * 8; int d[4];
        for (int i = 0; i < 4; i++) { int off = (i >> 1) * 4, x = (i & 1) * 4; he_fdct(y + off * s->st[k+1] + x, s->st[k+1], r + off * o->st[k+1] + x, o->st[k+1], c[k][i]); d[i] = c[k][i][0]; int n = he_quant(c[k][i], ac[k][i], qp, intra, 1); m->nnz[16 + k * 4 + i] = (hu8)n; any |= n; }
        int a = d[0]+d[1], b = d[0]-d[1], g = d[2]+d[3], h = d[2]-d[3], t[4] = { a+g, b+h, a-g, b-h };
        for (int i = 0; i < 4; i++) { dc[k][i] = (hi16)he_q(t[i], H_MF[qp % 6][0], f, sh); dcs |= dc[k][i]; }
    }
    if (!any && !dcs) return 0;
    for (int k = 0; k < 2; k++) { int d[4]; h_dcc(dc[k], qp, d); hu8 *r = o->p[k+1] + my * 8 * o->st[k+1] + mx * 8;
        for (int i = 0; i < 4; i++) { hu8 *q = r + (i >> 1) * 4 * o->st[k+1] + (i & 1) * 4; c[k][i][0] = (hi16)d[i]; if (m->nnz[16+k*4+i]) h_idct(c[k][i], q, o->st[k+1]); else if (d[i]) h_dcadd(d[i], q, o->st[k+1]); } }
    return any ? 2 : 1;
}
static void he_wchroma(HEnc *e, HW *w, HMb *m, int mx, int my, int cc, hi16 dc[2][4], hi16 ac[2][4][15]){
    if (cc) for (int k = 0; k < 2; k++) he_residual(w, -1, 4, dc[k]);
    if (cc == 2) for (int k = 0; k < 2; k++) for (int i = 0; i < 4; i++) he_residual(w, h_nc(&e->c, mx, my, k + 1, i & 1, i >> 1), 15, ac[k][i]);
    (void)m;
}
static int he_chroma_mode(const HSrc *s, HPic *o, int mx, int my, int av){
    int best = 1 << 30, mode = 0; hu8 pr[64];
    for (int md = 0; md < 4; md++) { int c = 0, ok = 1; for (int k = 1; k < 3 && ok; k++) { if (h_pred8c(o->p[k] + my * 8 * o->st[k] + mx * 8, o->st[k], md, av, pr)) ok = 0; else c += he_sad(s->p[k] + my * 8 * s->st[k] + mx * 8, s->st[k], pr, 8, 8, 8); } if (ok && c < best) { best = c; mode = md; } }
    for (int k = 1; k < 3; k++) { hu8 *q = o->p[k] + my * 8 * o->st[k] + mx * 8; h_pred8c(q, o->st[k], mode, av, pr); for (int j = 0; j < 8; j++) memcpy(q + j * o->st[k], pr + j * 8, 8); }
    return mode;
}
static void he_mb(HEnc *e, const HSrc *s, HPic *o, const HPic *r, HW *w, int mx, int my, int pslice, int *run){
    HCtx *c = &e->c; int a = my * c->w + mx, lam = 1 << h_clip((e->qp - 12) / 6, 0, 5); HMb *m = &c->mb[a];
    memset(m, 0, sizeof *m); m->slice = 1; m->qp = (hu8)e->qp; m->qpc = (hu8)e->qpc; memset(m->ref, -1, 4); memset(m->refid, -1, 4); memset(m->ipm, 2, 16);
    const hu8 *y = s->p[0] + my * 16 * s->st[0] + mx * 16; int ss = s->st[0], os = o->st[0]; hu8 *ry = o->p[0] + my * 16 * os + mx * 16;
    /* changed since the previously encoded picture? */
    hu8 *l = e->last + a * 384; int same = e->have_last;
    for (int j = 0; j < 16; j++) { if (same && memcmp(l + j * 16, y + j * ss, 16)) same = 0; if (!same) memcpy(l + j * 16, y + j * ss, 16); }
    for (int k = 1; k < 3; k++) for (int j = 0; j < 8; j++) { hu8 *q = l + 256 + (k - 1) * 64 + j * 8; const hu8 *z = s->p[k] + (my * 8 + j) * s->st[k] + mx * 8; if (memcmp(q, z, 8)) { same = 0; memcpy(q, z, 8); } }
    if (!same) e->settled[a] = 0;
    hi16 lv[16][16], dc[2][4], ac[2][4][15]; HMv sk = { 0, 0 }; int inter = 1 << 30, two = 0; HMe me;
    if (pslice) {
        HMv z = { 0, 0 }; sk = h_skipmv(c, mx, my); me.pm = h_mvpred(c, mx, my, 0, 0, 4, 4, 0, 0); me.lam = lam; me.best = me.top = me.bot = 1 << 30; me.ns = me.pi = 0;
        if (same && e->settled[a]) { he_try(&me, r, y, ss, mx, my, z); }
        else {
            he_try(&me, r, y, ss, mx, my, sk); he_try(&me, r, y, ss, mx, my, me.pm); he_try(&me, r, y, ss, mx, my, z);
            if (s->mb) for (int q = 0; q < 4; q++) { int dy = s->top + my * 16 + 2 + q * 4, by = dy >> 4; if (by >= s->mbh || mx >= s->mbw) continue; HMb *h = &s->mb[by * s->mbw + mx]; if (h->slice && !h->intra) { he_try(&me, r, y, ss, mx, my, h->mv[(dy & 15) / 4 * 4]); he_try(&me, r, y, ss, mx, my, h->mv[(dy & 15) / 4 * 4 + 2]); } }
            for (int step = 8; step && me.best > 256 * 2; step >>= 1) for (int it = 0; it < (step >= 4 ? 6 : 1); it++) { HMv b = me.mv; int old = me.best; HMv n[4] = { {(hi16)(b.x+step),b.y}, {(hi16)(b.x-step),b.y}, {b.x,(hi16)(b.y+step)}, {b.x,(hi16)(b.y-step)} }; for (int k = 0; k < 4; k++) he_try(&me, r, y, ss, mx, my, n[k]); if (me.best == old) break; }
        }
        inter = me.best; two = me.top + me.bot + 6 * lam < me.best; if (two) inter = me.top + me.bot + 6 * lam;
    }
    int av = h_iavail(c, mx, my);
    if (inter > 256 * 4 && !(same && e->settled[a] && pslice)) {                                                 /* intra candidate; always for I pictures */
        hu8 p16[256], t16[256]; int b16 = 1 << 30, m16 = 2; for (int md = 0; md < 4; md++) { if (h_pred16(ry, os, md, av, t16)) continue; int k = he_sad16h(y, ss, t16, 16) + 4 * lam; if (k < b16) { b16 = k; m16 = md; memcpy(p16, t16, 256); } }
        int lim = pslice ? inter - 12 * lam : 1 << 29, cost = 24 * lam, n4 = 0; hu8 save[256];
        m->intra = 1; hi16 l4[16][16]; hi8 fl[16];
        int try4 = b16 > 256 * 2;
        if (try4) for (int i = 0; i < 16 && cost < lim && cost < b16; i++) {
            int q = H_BLK[i], bx = q & 3, by = q >> 2, v4 = h_av4(av, bx, by), pm = h_ipred(c, mx, my, bx, by), bc = 1 << 30, bm = 2; hu8 pr[16], bp[16]; hu8 *p = ry + by * 4 * os + bx * 4; const hu8 *yy = y + by * 4 * ss + bx * 4;
            for (int md = 0; md < 9; md++) { if (h_pred4(p, os, md, v4, pr)) continue; int k = he_sad(yy, ss, pr, 4, 4, 4) + (md == pm ? lam : 4 * lam); if (k < bc) { bc = k; bm = md; memcpy(bp, pr, 16); } }
            m->ipm[q] = (hi8)bm; fl[i] = (hi8)(bm == pm ? -1 : bm < pm ? bm : bm - 1); cost += bc;
            hi16 cf[16]; he_fdct(yy, ss, bp, 4, cf); int n = he_quant(cf, l4[i], e->qp, 1, 0); m->nnz[q] = (hu8)n; n4 |= n ? 1 << (i >> 2) : 0; for (int j = 0; j < 4; j++) memcpy(p + j * os, bp + j * 4, 4); if (n) h_idct(cf, p, os);
        }
        (void)save;
        if (try4 && cost < lim && cost < b16) {                            /* Intra4x4 */
            for (int k = 0; k < 4; k++) if (!(n4 >> k & 1)) for (int i = 0; i < 4; i++) m->nnz[H_BLK[k * 4 + i]] = 0;
            int cm = he_chroma_mode(s, o, mx, my, av), cc = he_chroma(e, s, o, m, mx, my, 1, dc, ac); if (pslice) { hw_ue(w, (hu32)*run); *run = 0; }
            hw_ue(w, pslice ? 5 : 0); for (int i = 0; i < 16; i++) if (fl[i] < 0) hw_put(w, 1, 1); else hw_put(w, 4, (hu32)fl[i]);
            hw_ue(w, (hu32)cm); hw_ue(w, e->inv_i[n4 | cc << 4]); if (n4 | cc) hw_se(w, 0);
            for (int i = 0; i < 16; i++) if (n4 >> (i >> 2) & 1) { int q = H_BLK[i]; he_residual(w, h_nc(c, mx, my, 0, q & 3, q >> 2), 16, l4[i]); }
            he_wchroma(e, w, m, mx, my, cc, dc, ac); e->n_intra++; return;
        }
        if (b16 < lim) {                                                   /* Intra16x16 */
            memset(m->ipm, 2, 16); hi16 cf[16][16], d[16], q16[16], ds[16]; int t[16], rd[16], acn = 0, sh = 16 + e->qp / 6;
            for (int q = 0; q < 16; q++) { he_fdct(y + (q >> 2) * 4 * ss + (q & 3) * 4, ss, p16 + (q >> 2) * 64 + (q & 3) * 4, 16, cf[q]); d[q] = cf[q][0]; int n = he_quant(cf[q], lv[q], e->qp, 1, 1); m->nnz[q] = (hu8)n; acn |= n; }
            h_had4(d, t); for (int q = 0; q < 16; q++) q16[q] = (hi16)he_q((t[q] + (t[q] > 0)) >> 1, H_MF[e->qp % 6][0], (1 << sh) / 3, sh);
            for (int j = 0; j < 16; j++) ds[j] = q16[H_SCAN[j]];
            h_dc16(q16, e->qp, rd); for (int j = 0; j < 16; j++) memcpy(ry + j * os, p16 + j * 16, 16);
            for (int q = 0; q < 16; q++) { hu8 *p = ry + (q >> 2) * 4 * os + (q & 3) * 4; cf[q][0] = (hi16)rd[q]; if (m->nnz[q]) h_idct(cf[q], p, os); else if (rd[q]) h_dcadd(rd[q], p, os); }
            int cm = he_chroma_mode(s, o, mx, my, av), cc = he_chroma(e, s, o, m, mx, my, 1, dc, ac); if (pslice) { hw_ue(w, (hu32)*run); *run = 0; }
            hw_ue(w, (hu32)((pslice ? 5 : 0) + 1 + m16 + cc * 4 + (acn ? 12 : 0))); hw_ue(w, (hu32)cm); hw_se(w, 0);
            he_residual(w, h_nc(c, mx, my, 0, 0, 0), 16, ds); if (acn) for (int i = 0; i < 16; i++) { int q = H_BLK[i]; he_residual(w, h_nc(c, mx, my, 0, q & 3, q >> 2), 15, lv[q]); }
            he_wchroma(e, w, m, mx, my, cc, dc, ac); e->n_intra++; return;
        }
        m->intra = 0; memset(m->ipm, 2, 16); memset(m->nnz, 0, 24);
    }
    memset(m->ref, 0, 4); memset(m->refid, 0, 4);
    if (two && me.mt.x == me.mb.x && me.mt.y == me.mb.y) { two = 0; me.mv = me.mt; h_luma(r, mx * 16, my * 16, me.mv, 16, 16, me.pb[me.pi], 16); }
    HMv v0 = two ? me.mt : me.mv, v1 = two ? me.mb : me.mv; hu8 *pb = me.pb[me.pi];
    if (two) { h_luma(r, mx * 16, my * 16, v0, 16, 8, pb, 16); h_luma(r, mx * 16, my * 16 + 8, v1, 16, 8, pb + 128, 16); }
    for (int j = 0; j < 16; j++) memcpy(ry + j * os, pb + j * 16, 16);
    for (int k = 1; k < 3; k++) { hu8 *q = o->p[k] + my * 8 * o->st[k] + mx * 8; if (two) { h_chroma(r, k, mx * 8, my * 8, v0, 8, 4, q, o->st[k]); h_chroma(r, k, mx * 8, my * 8 + 4, v1, 8, 4, q + 4 * o->st[k], o->st[k]); } else h_chroma(r, k, mx * 8, my * 8, v0, 8, 8, q, o->st[k]); }
    int cbp = 0, cc = 0;
    if (!(same && e->settled[a])) {
        hi16 cf[16][16];
        for (int i = 0; i < 16; i++) { int q = H_BLK[i]; he_fdct(y + (q >> 2) * 4 * ss + (q & 3) * 4, ss, pb + (q >> 2) * 64 + (q & 3) * 4, 16, cf[q]); int n = he_quant(cf[q], lv[q], e->qp, 0, 0); m->nnz[q] = (hu8)n; if (n) cbp |= 1 << (i >> 2); }
        for (int i = 0; i < 16; i++) { int q = H_BLK[i]; if (m->nnz[q]) h_idct(cf[q], ry + (q >> 2) * 4 * os + (q & 3) * 4, os); }
        cc = he_chroma(e, s, o, m, mx, my, 0, dc, ac);
        if (same && !cbp && !cc && !two && !v0.x && !v0.y) e->settled[a] = 1;
    }
    if (!two && !cbp && !cc && v0.x == sk.x && v0.y == sk.y) { for (int i = 0; i < 16; i++) m->mv[i] = v0; m->skip = 1; ++*run; e->n_skip++; return; }
    e->n_inter++; hw_ue(w, (hu32)*run); *run = 0; hw_ue(w, two ? 1 : 0);
    if (two) {
        HMv p = h_mvpred(c, mx, my, 0, 0, 4, 2, 0, 0); hw_se(w, v0.x - p.x); hw_se(w, v0.y - p.y); for (int i = 0; i < 8; i++) m->mv[i] = v0;
        p = h_mvpred(c, mx, my, 0, 2, 4, 2, 0, 0xff); hw_se(w, v1.x - p.x); hw_se(w, v1.y - p.y); for (int i = 8; i < 16; i++) m->mv[i] = v1;
    } else { hw_se(w, v0.x - me.pm.x); hw_se(w, v0.y - me.pm.y); for (int i = 0; i < 16; i++) m->mv[i] = v0; }
    hw_ue(w, e->inv_p[cbp | cc << 4]); if (cbp | cc) hw_se(w, 0);
    for (int i = 0; i < 16; i++) if (cbp >> (i >> 2) & 1) { int q = H_BLK[i]; he_residual(w, h_nc(c, mx, my, 0, q & 3, q >> 2), 16, lv[q]); }
    he_wchroma(e, w, m, mx, my, cc, dc, ac);
}
static int he_nal(hu8 *o, int cap, int hdr, const hu8 *p, int n){          /* start code, header, emulation prevention */
    if (cap < n + n / 2 + 8) return -1;
    int k = 0, z = 0; o[k++] = 0; o[k++] = 0; o[k++] = 0; o[k++] = 1; o[k++] = (hu8)hdr;
    for (int i = 0; i < n; i++) { if (z >= 2 && p[i] <= 3) { o[k++] = 3; z = 0; } o[k++] = p[i]; z = p[i] ? 0 : z + 1; }
    return k;
}
static int he_encode(HEnc *e, const HSrc *s, int qp, int idr, hu8 *out, int cap){   /* one access unit; returns its size or -1 */
    int k = 0; if (!e->frames) idr = 1;
    e->qp = h_clip(qp, 12, 44); e->qpc = H_QPC[e->qp];
    if (idr) {
        hu8 t[64]; HW w = { t, 64, 0, 0, 0, 0 };                           /* SPS: factory values, without its 10 fps timing */
        hw_put(&w, 8, 66); hw_put(&w, 8, 0x80); hw_put(&w, 8, 31); hw_ue(&w, 0); hw_ue(&w, 0); hw_ue(&w, 2); hw_ue(&w, 1); hw_put(&w, 1, 0);
        hw_ue(&w, (hu32)(e->w - 1)); hw_ue(&w, (hu32)(e->h - 1)); hw_put(&w, 1, 1); hw_put(&w, 1, 1); hw_put(&w, 1, 0); hw_put(&w, 1, 1);
        hw_put(&w, 7, 0); hw_put(&w, 1, 0); hw_put(&w, 1, 1); hw_put(&w, 1, 1); hw_ue(&w, 2); hw_ue(&w, 1); hw_ue(&w, 9); hw_ue(&w, 8); hw_ue(&w, 0); hw_ue(&w, 1); hw_trail(&w);
        int n = he_nal(out, cap, 0x67, t, w.o); if (n < 0) return -1; k = n;
        HW q = { t, 64, 0, 0, 0, 0 }; hw_ue(&q, 0); hw_ue(&q, 0); hw_put(&q, 2, 0); hw_ue(&q, 0); hw_ue(&q, 0); hw_ue(&q, 0); hw_put(&q, 3, 0); hw_se(&q, 0); hw_se(&q, 0); hw_se(&q, 0); hw_put(&q, 3, 0); hw_trail(&q);
        n = he_nal(out + k, cap - k, 0x68, t, q.o); if (n < 0) return -1; k += n; e->fn = 0; e->idrid ^= 1;
    }
    HW w = { e->raw, e->rawcap, 0, 0, 0, 0 }; HPic *o = &e->rec[e->cur]; const HPic *r = &e->rec[!e->cur]; int run = 0;
    hw_ue(&w, 0); hw_ue(&w, idr ? 7 : 5); hw_ue(&w, 0); hw_put(&w, 4, (hu32)e->fn); if (idr) hw_ue(&w, (hu32)e->idrid); else { hw_put(&w, 1, 0); hw_put(&w, 1, 0); }
    if (idr) hw_put(&w, 2, 0); else hw_put(&w, 1, 0);
    hw_se(&w, e->qp - 26);
    for (int i = 0; i < e->w * e->h; i++) e->c.mb[i].slice = 0;
    e->n_skip = e->n_inter = e->n_intra = 0; if (idr) memset(e->settled, 0, (size_t)(e->w * e->h));
    for (int my = 0; my < e->h; my++) for (int mx = 0; mx < e->w; mx++) he_mb(e, s, o, r, &w, mx, my, !idr, &run);
    if (run) hw_ue(&w, (hu32)run);
    hw_trail(&w); if (w.ovf) { e->frames = 0; return -1; }
    h_deblock(o, &e->c); e->have_last = 1;
    int n = he_nal(out + k, cap - k, idr ? 0x65 : 0x61, e->raw, w.o); if (n < 0) { e->frames = 0; return -1; }
    e->cur = !e->cur; e->fn = (e->fn + 1) & 15; e->frames++; return k + n;
}
#endif
