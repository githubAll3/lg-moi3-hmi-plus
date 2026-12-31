/* Copyright 2026 lurii */
/* H.264 Baseline decoder for the phone's map stream (progressive, CAVLC, P with up to 4 short-term references). */
#ifndef SK_H264DEC_H
#define SK_H264DEC_H
#include "h264common.h"
#define HD_REFS 5
typedef struct { const hu8 *p, *e; hu64 v; int n; int bad; } HBits;      /* v: top-aligned cache of n bits */
static inline void hb_fill(HBits *b){ while (b->n <= 56) { hu64 c = 0; if (b->p < b->e) c = *b->p; else if (b->p > b->e + 8) { b->bad = 1; } b->p++; b->v |= c << (56 - b->n); b->n += 8; } }
static inline hu32 hb_peek(HBits *b, int n){ if (b->n < n) hb_fill(b); return (hu32)(b->v >> (64 - n)); }
static inline void hb_skip(HBits *b, int n){ if (b->n < n) hb_fill(b); b->v <<= n; b->n -= n; }
static inline hu32 hb_u(HBits *b, int n){ if (!n) return 0; hu32 r = hb_peek(b, n); hb_skip(b, n); return r; }
static inline hu32 hb_ue(HBits *b){ hu32 w = hb_peek(b, 32); if (!w) { b->bad = 1; return 0; } int z = __builtin_clz(w); if (z > 15) { hb_skip(b, z); return hb_u(b, z + 1) - 1; } w >>= 31 - 2 * z; hb_skip(b, 2 * z + 1); return w - 1; }
static inline int hb_se(HBits *b){ hu32 k = hb_ue(b); return (k & 1) ? (int)((k + 1) >> 1) : -(int)(k >> 1); }
static inline int hb_more(HBits *b){                                      /* more_rbsp_data; e excludes trailing zero bytes */
    long left = (long)(b->e - b->p) * 8 + b->n; if (left <= 0) return 0; if (left > 8) return 1;
    hu32 w = hb_peek(b, 8); w &= 0xffu << (8 - left) & 0xff; return (w & (w - 1)) != 0;
}
typedef struct {
    int ok, sps_ok, pps_ok, w, h; int fn_bits, poc_type, poc_bits, dpoa, refs;
    int qp0, cqo, dbctl, cip, rpc, nref, picpres, wp;
    HPic pic[HD_REFS + 1]; int ref[HD_REFS], ref_fn[HD_REFS], nrefs, cur; HCtx c; int have_ref, next_id, prev_fn, slice, mbs, cur_fn;
    hu8 *rbsp; int rcap; const char *err; int qp_sum, qp_n;
} HDec;

/* coeff_token lookup: 8-bit first level for speed, linear search otherwise */
static hu8 HD_CT[4][256][3]; static hu8 HD_TZ[15][512][2]; static int HD_READY;
static void hd_tables(void){
    if (HD_READY) return;
    for (int t = 0; t < 4; t++) for (int i = 0; i < 68; i++) { int l = H_CT_LEN[t][i]; if ((i & 3) > (i >> 2) || !l || l > 8) continue; for (int k = 0; k < 1 << (8 - l); k++) { hu8 *o = HD_CT[t][(H_CT_BITS[t][i] << (8 - l)) | k]; o[0] = (hu8)(i >> 2); o[1] = i & 3; o[2] = (hu8)l; } }
    for (int t = 0; t < 15; t++) for (int i = 0; i < 16 - t; i++) { int l = H_TZ_LEN[t][i]; for (int k = 0; k < 1 << (9 - l); k++) { hu8 *o = HD_TZ[t][(H_TZ_BITS[t][i] << (9 - l)) | k]; o[0] = (hu8)i; o[1] = (hu8)l; } }
    HD_READY = 1;
}
/* Returns the number of coefficients; lv[] in scan order (index 0 = first scan position), or -1. nc: -1 chroma DC, else 0..16 */
static int hd_residual(HBits *b, int nc, int maxc, hi16 *lv){
    int total = -1, t1 = 0; hu32 w = hb_peek(b, 16);
    if (nc < 0) { for (int i = 0; i < 20; i++) { int l = H_CDC_LEN[i]; if (l && (i & 3) <= (i >> 2) && w >> (16 - l) == H_CDC_BITS[i]) { total = i >> 2; t1 = i & 3; hb_skip(b, l); break; } } }
    else {
        int t = h_ncidx(nc); const hu8 *o = HD_CT[t][w >> 8];
        if (o[2]) { total = o[0]; t1 = o[1]; hb_skip(b, o[2]); }
        else for (int i = 0; i < 68; i++) { int l = H_CT_LEN[t][i]; if (l > 8 && (i & 3) <= (i >> 2) && w >> (16 - l) == H_CT_BITS[t][i]) { total = i >> 2; t1 = i & 3; hb_skip(b, l); break; } }
    }
    if (total < 0 || total > maxc) return -1;
    if (!total) return 0;
    int level[16], sl = total > 10 && t1 < 3;
    for (int i = 0; i < total; i++) {
        if (i < t1) { level[i] = hb_u(b, 1) ? -1 : 1; continue; }
        hu32 x = hb_peek(b, 32); if (!x) return -1; int pf = __builtin_clz(x); hb_skip(b, pf + 1);
        int code = (pf < 15 ? pf : 15) << sl, sz = pf == 14 && !sl ? 4 : pf >= 15 ? pf - 3 : sl;
        if (sz > 24) return -1;
        if (sz) code += (int)hb_u(b, sz);
        if (pf >= 15 && !sl) code += 15;
        if (pf >= 16) code += (1 << (pf - 3)) - 4096;
        if (i == t1 && t1 < 3) code += 2;
        level[i] = (code & 1) ? (-code - 1) >> 1 : (code + 2) >> 1;
        if (!sl) sl = 1;
        if (h_abs(level[i]) > (3 << (sl - 1)) && sl < 6) sl++;
    }
    int zl = 0;
    if (total < maxc) {
        if (nc < 0) { hu32 y = hb_peek(b, 3); int f = 0; for (int i = 0; i <= 4 - total; i++) { int l = H_CTZ_LEN[total-1][i]; if (l && y >> (3 - l) == H_CTZ_BITS[total-1][i]) { zl = i; hb_skip(b, l); f = 1; break; } } if (!f) return -1; }
        else { const hu8 *o = HD_TZ[total-1][hb_peek(b, 9)]; if (!o[1]) return -1; zl = o[0]; hb_skip(b, o[1]); }
    }
    int pos = total + zl - 1; if (pos >= maxc) return -1;
    for (int i = 0; i < total; i++) {
        lv[pos] = (hi16)level[i];
        if (i == total - 1) break;
        int run = 0;
        if (zl > 0) { int t = zl > 6 ? 6 : zl - 1; hu32 y = hb_peek(b, 11); int f = 0; for (int k = 0; k <= zl && k < 15; k++) { int l = H_RUN_LEN[t][k]; if (l && y >> (11 - l) == H_RUN_BITS[t][k]) { run = k; hb_skip(b, l); f = 1; break; } } if (!f) return -1; zl -= run; }
        pos -= 1 + run; if (pos < 0) return -1;
    }
    return total;
}
#define HDE(s) do { d->err = s; return -1; } while (0)
static int hd_init(HDec *d){ memset(d, 0, sizeof *d); hd_tables(); return 0; }
static void hd_free(HDec *d){ for (int i = 0; i <= HD_REFS; i++) hpic_free(&d->pic[i]); free(d->c.mb); free(d->rbsp); memset(d, 0, sizeof *d); }
static int hd_sps(HDec *d, HBits *b){
    int prof = (int)hb_u(b, 8); hb_u(b, 8); hb_u(b, 8); hb_ue(b);
    if (prof != 66 && prof != 77 && prof != 88) HDE("profile");           /* Main is accepted as long as it uses Baseline tools */
    int fb = (int)hb_ue(b) + 4, pt = (int)hb_ue(b), pb = 0, dz = 0;
    if (pt == 0) pb = (int)hb_ue(b) + 4; else if (pt == 1) { dz = (int)hb_u(b, 1); hb_se(b); hb_se(b); int n = (int)hb_ue(b); if (n > 255) HDE("poc"); while (n--) hb_se(b); }
    int refs = (int)hb_ue(b); hb_u(b, 1); int w = (int)hb_ue(b) + 1, h = (int)hb_ue(b) + 1;
    if (!hb_u(b, 1)) HDE("interlaced");
    if (b->bad || fb > 16 || refs > HD_REFS - 1 || w > 120 || h > 68 || w * h > 8160) HDE("sps limits");
    if (w != d->w || h != d->h || !d->c.mb) {
        for (int i = 0; i <= HD_REFS; i++) hpic_free(&d->pic[i]);
        free(d->c.mb); d->c.mb = calloc((size_t)(w * h), sizeof(HMb)); if (!d->c.mb) HDE("memory");
        for (int i = 0; i <= HD_REFS; i++) if (hpic_alloc(&d->pic[i], w, h)) HDE("memory");
        d->w = d->c.w = w; d->h = d->c.h = h; d->have_ref = 0; d->nrefs = 0;
    }
    d->fn_bits = fb; d->poc_type = pt; d->poc_bits = pb; d->dpoa = dz; d->refs = refs ? refs : 1; d->sps_ok = 1; return 0;
}
static int hd_pps(HDec *d, HBits *b){
    hb_ue(b); hb_ue(b); if (hb_u(b, 1)) HDE("cabac"); d->picpres = (int)hb_u(b, 1); if (hb_ue(b)) HDE("slice groups");
    d->nref = (int)hb_ue(b) + 1; hb_ue(b); if (hb_u(b, 1)) HDE("weighted"); hb_u(b, 2);
    d->qp0 = 26 + hb_se(b); hb_se(b); d->cqo = hb_se(b); d->dbctl = (int)hb_u(b, 1); d->cip = d->c.cp = (int)hb_u(b, 1); d->rpc = (int)hb_u(b, 1);
    if (b->bad || d->nref > 16) HDE("pps"); d->pps_ok = 1; return 0;
}
static inline void hd_mc(HDec *d, HPic *o, const HPic *r, int mx, int my, int bx, int by, int bw, int bh, HMv mv){
    h_luma(r, mx * 16 + bx * 4, my * 16 + by * 4, mv, bw * 4, bh * 4, o->p[0] + (my * 16 + by * 4) * o->st[0] + mx * 16 + bx * 4, o->st[0]);
    for (int k = 1; k < 3; k++) h_chroma(r, k, mx * 8 + bx * 2, my * 8 + by * 2, mv, bw * 2, bh * 2, o->p[k] + (my * 8 + by * 2) * o->st[k] + mx * 8 + bx * 2, o->st[k]);
    (void)d;
}
static int hd_chroma(HDec *d, HBits *b, HPic *o, HMb *m, int mx, int my, int cbp){
    if (!(cbp & 0x30)) return 0;
    hi16 lv[16]; int dc[2][4];
    for (int k = 0; k < 2; k++) { memset(lv, 0, 8); if (hd_residual(b, -1, 4, lv) < 0) return -1; h_dcc(lv, m->qpc, dc[k]); }
    int s = m->qpc / 6; const hu8 *dq = H_DQ[m->qpc % 6];
    for (int k = 0; k < 2; k++) for (int i = 0; i < 4; i++) {
        hi16 c[16] = {0}; int bx = i & 1, by = i >> 1, n = 0;
        if (cbp & 0x20) {
            memset(lv, 0, sizeof lv); n = hd_residual(b, h_nc(&d->c, mx, my, k + 1, bx, by), 15, lv); if (n < 0) return -1;
            if (n) for (int j = 0; j < 15; j++) if (lv[j]) { int r = H_SCAN[j + 1]; c[r] = (hi16)(lv[j] * dq[h_cls(r)] * (1 << s)); }
        }
        m->nnz[16 + k * 4 + i] = (hu8)n; c[0] = (hi16)dc[k][i];
        hu8 *p = o->p[k + 1] + (my * 8 + by * 4) * o->st[1] + mx * 8 + bx * 4;
        if (n) h_idct(c, p, o->st[1]); else if (c[0]) h_dcadd(c[0], p, o->st[1]);
    }
    return 0;
}
static int hd_luma4(HDec *d, HBits *b, HMb *m, int mx, int my, int r, hi16 *c){   /* one 4x4 luma block, returns count */
    hi16 lv[16] = {0}; int n = hd_residual(b, h_nc(&d->c, mx, my, 0, r & 3, r >> 2), 16, lv); if (n < 0) return -1;
    m->nnz[r] = (hu8)n; if (!n) return 0;
    int s = m->qp / 6; const hu8 *dq = H_DQ[m->qp % 6]; memset(c, 0, 32);
    for (int j = 0; j < 16; j++) if (lv[j]) { int q = H_SCAN[j]; c[q] = (hi16)(lv[j] * dq[h_cls(q)] * (1 << s)); }
    return n;
}
static int hd_mb(HDec *d, HBits *b, HPic *o, int mx, int my, int pslice, int *qp, const int *rl, int nref, int oa, int ob, int dbf){
    HCtx *c = &d->c; HMb *m = &c->mb[my * c->w + mx]; int sl = d->slice;
    memset(m, 0, sizeof *m); m->slice = sl; m->oa = (hi8)oa; m->ob = (hi8)ob; m->dbf = (hu8)dbf; memset(m->ref, -1, 4); memset(m->refid, -1, 4); memset(m->ipm, 2, 16);
    int t = (int)hb_ue(b), cbp; hu8 *y = o->p[0] + my * 16 * o->st[0] + mx * 16; int st = o->st[0];
    if (pslice && t < 5) {
        static const hu8 PW[3] = { 4, 4, 2 }, PH[3] = { 4, 2, 4 };
        m->qp = (hu8)*qp; unsigned done = 0; int r[4] = {0};
        if (t < 3) {
            int n = t ? 2 : 1; for (int i = 0; i < n; i++) { if (nref > 1 && 1) r[i] = nref == 2 ? !hb_u(b, 1) : (int)hb_ue(b); if (r[i] >= nref) return -1; }
            for (int i = 0; i < n; i++) {
                int bx = t == 2 ? i * 2 : 0, by = t == 1 ? i * 2 : 0; HMv p = h_mvpred(c, mx, my, bx, by, PW[t], PH[t], r[i], done);
                int dx = hb_se(b), dy = hb_se(b); HMv v = { (hi16)(p.x + dx), (hi16)(p.y + dy) };
                for (int yy = by; yy < by + PH[t]; yy++) for (int x = bx; x < bx + PW[t]; x++) { m->mv[yy * 4 + x] = v; done |= 1u << (yy * 4 + x); m->ref[(yy >> 1) * 2 + (x >> 1)] = (hi8)r[i]; m->refid[(yy >> 1) * 2 + (x >> 1)] = (hi8)rl[r[i]]; }
                hd_mc(d, o, &d->pic[rl[r[i]]], mx, my, bx, by, PW[t], PH[t], v);
            }
        } else {
            int sub[4]; for (int i = 0; i < 4; i++) { sub[i] = (int)hb_ue(b); if (sub[i] > 3) return -1; }
            for (int i = 0; i < 4; i++) { if (nref > 1 && t == 3) r[i] = nref == 2 ? !hb_u(b, 1) : (int)hb_ue(b); if (r[i] >= nref) return -1; }
            for (int i = 0; i < 4; i++) {
                m->ref[i] = (hi8)r[i]; m->refid[i] = (hi8)rl[r[i]];
                int w = sub[i] & 2 ? 1 : 2, h = sub[i] & 1 ? 1 : 2; if (sub[i] == 3) w = h = 1;
                for (int yy = 0; yy < 2; yy += h) for (int x = 0; x < 2; x += w) {
                    int bx = (i & 1) * 2 + x, by = (i >> 1) * 2 + yy; HMv p = h_mvpred(c, mx, my, bx, by, w, h, r[i], done); int dx = hb_se(b), dy = hb_se(b); HMv v = { (hi16)(p.x + dx), (hi16)(p.y + dy) };
                    for (int j = by; j < by + h; j++) for (int k = bx; k < bx + w; k++) { m->mv[j * 4 + k] = v; done |= 1u << (j * 4 + k); }
                    hd_mc(d, o, &d->pic[rl[r[i]]], mx, my, bx, by, w, h, v);
                }
            }
        }
        hu32 k = hb_ue(b); if (k > 47) return -1; cbp = H_CBP_P[k];
        if (cbp) { *qp = (*qp + hb_se(b) + 52) % 52; m->qp = (hu8)*qp; }
        m->qpc = H_QPC[h_clip(m->qp + d->cqo, 0, 51)];
        for (int i = 0; i < 16; i++) if (cbp >> (i >> 2) & 1) { int q = H_BLK[i]; hi16 cf[16]; int n = hd_luma4(d, b, m, mx, my, q, cf); if (n < 0) return -1; if (n) h_idct(cf, y + (q >> 2) * 4 * st + (q & 3) * 4, st); }
        if (hd_chroma(d, b, o, m, mx, my, cbp)) return -1;
        return b->bad ? -1 : 0;
    }
    if (pslice) t -= 5;
    if (t > 25) return -1;
    m->intra = 1;
    if (t == 25) {
        hb_skip(b, b->n & 7);
        for (int k = 0; k < 3; k++) { int n = k ? 8 : 16; hu8 *p = o->p[k] + my * n * o->st[k] + mx * n; for (int j = 0; j < n; j++) for (int i = 0; i < n; i++) p[j * o->st[k] + i] = (hu8)hb_u(b, 8); }
        memset(m->nnz, 16, 24); m->pcm = 1; m->qp = 0; m->qpc = H_QPC[h_clip(d->cqo, 0, 51)]; return b->bad ? -1 : 0;
    }
    int av = h_iavail(c, mx, my), cm; hu8 pr[256];
    if (t == 0) {
        for (int i = 0; i < 16; i++) { int q = H_BLK[i], p = h_ipred(c, mx, my, q & 3, q >> 2); if (!hb_u(b, 1)) { int e = (int)hb_u(b, 3); p = e < p ? e : e + 1; } m->ipm[q] = (hi8)p; }
        cm = (int)hb_ue(b); hu32 k = hb_ue(b); if (k > 47 || cm > 3) return -1; cbp = H_CBP_I[k];
        if (cbp) *qp = (*qp + hb_se(b) + 52) % 52;
    } else { cm = (int)hb_ue(b); if (cm > 3) return -1; cbp = (t >= 13 ? 15 : 0) | ((t - 1) / 4 % 3) << 4; *qp = (*qp + hb_se(b) + 52) % 52; }
    m->qp = (hu8)*qp; m->qpc = H_QPC[h_clip(*qp + d->cqo, 0, 51)];
    if (t == 0) for (int i = 0; i < 16; i++) {
        int q = H_BLK[i], bx = q & 3, by = q >> 2; hu8 *p = y + by * 4 * st + bx * 4; if (h_pred4(p, st, m->ipm[q], h_av4(av, bx, by), pr)) return -1;
        for (int j = 0; j < 4; j++) memcpy(p + j * st, pr + j * 4, 4);
        if (cbp >> (i >> 2) & 1) { hi16 cf[16]; int n = hd_luma4(d, b, m, mx, my, q, cf); if (n < 0) return -1; if (n) h_idct(cf, p, st); }
    } else {
        hi16 lv[16] = {0}, rs[16]; int dc[16]; if (hd_residual(b, h_nc(c, mx, my, 0, 0, 0), 16, lv) < 0) return -1;
        for (int j = 0; j < 16; j++) rs[H_SCAN[j]] = lv[j];
        h_dc16(rs, m->qp, dc); if (h_pred16(y, st, (t - 1) & 3, av, pr)) return -1; for (int j = 0; j < 16; j++) memcpy(y + j * st, pr + j * 16, 16);
        int s = m->qp / 6; const hu8 *dq = H_DQ[m->qp % 6];
        for (int i = 0; i < 16; i++) { int q = H_BLK[i], n = 0; hi16 cf[16] = {0};
            if (cbp & 15) { memset(lv, 0, sizeof lv); n = hd_residual(b, h_nc(c, mx, my, 0, q & 3, q >> 2), 15, lv); if (n < 0) return -1; m->nnz[q] = (hu8)n; if (n) for (int j = 0; j < 15; j++) if (lv[j]) { int r = H_SCAN[j + 1]; cf[r] = (hi16)(lv[j] * dq[h_cls(r)] * (1 << s)); } }
            cf[0] = (hi16)dc[q]; hu8 *p = y + (q >> 2) * 4 * st + (q & 3) * 4; if (n) h_idct(cf, p, st); else if (cf[0]) h_dcadd(cf[0], p, st); }
    }
    for (int k = 1; k < 3; k++) { hu8 *p = o->p[k] + my * 8 * o->st[k] + mx * 8; if (h_pred8c(p, o->st[k], cm, av, pr)) return -1; for (int j = 0; j < 8; j++) memcpy(p + j * o->st[k], pr + j * 8, 8); }
    if (hd_chroma(d, b, o, m, mx, my, cbp)) return -1;
    return b->bad ? -1 : 0;
}
static void hd_begin(HDec *d){                                            /* pick a free picture for the new frame */
    for (int i = 0; i <= HD_REFS; i++) { int used = 0; for (int j = 0; j < d->nrefs; j++) used |= d->ref[j] == i; if (!used) { d->cur = i; break; } }
    for (int i = 0; i < d->w * d->h; i++) d->c.mb[i].slice = 0;
    d->slice = 0; d->mbs = 0; d->qp_sum = d->qp_n = 0;
}
static int hd_slice(HDec *d, HBits *b, int nal){
    int type = nal & 31, idr = type == 5, first = (int)hb_ue(b), st = (int)hb_ue(b) % 5; hb_ue(b);
    if (st != 0 && st != 2) HDE("slice type");
    int fn = (int)hb_u(b, d->fn_bits); if (idr) hb_ue(b);
    if (d->poc_type == 0) { hb_u(b, d->poc_bits); if (d->picpres) hb_se(b); } else if (d->poc_type == 1 && !d->dpoa) { hb_se(b); if (d->picpres) hb_se(b); }
    if (d->rpc) hb_ue(b);
    if (!first) hd_begin(d);
    if (idr) d->nrefs = 0;
    d->cur_fn = fn;
    int rl[16], nref = d->nref;
    if (st == 0) {
        if (!d->have_ref || !d->nrefs) HDE("no reference");
        if (hb_u(b, 1)) nref = (int)hb_ue(b) + 1;
        if (nref > 16) HDE("reference count");
        int maxfn = 1 << d->fn_bits, pn[HD_REFS], ord[HD_REFS];           /* short-term list: descending PicNum */
        for (int i = 0; i < d->nrefs; i++) { pn[i] = d->ref_fn[i] > fn ? d->ref_fn[i] - maxfn : d->ref_fn[i]; ord[i] = i; }
        for (int i = 0; i < d->nrefs; i++) for (int j = i + 1; j < d->nrefs; j++) if (pn[ord[j]] > pn[ord[i]]) { int x = ord[i]; ord[i] = ord[j]; ord[j] = x; }
        int list[17]; for (int i = 0; i < 17; i++) list[i] = i < d->nrefs ? ord[i] : ord[0];
        if (hb_u(b, 1)) { int pred = fn, k = 0; for (;;) { int op = (int)hb_ue(b); if (op == 3) break; if (op > 1 || b->bad || k >= nref) HDE("reordering"); int a = (int)hb_ue(b) + 1; pred = op ? pred + a : pred - a; if (pred < 0) pred += maxfn; if (pred >= maxfn) pred -= maxfn;
                int want = pred > fn ? pred - maxfn : pred, f = -1; for (int i = 0; i < d->nrefs; i++) if (pn[i] == want) f = i; if (f < 0) HDE("reordering target");
                for (int i = nref; i > k; i--) list[i] = list[i - 1]; list[k++] = f; int w = k; for (int i = k; i <= nref; i++) if (list[i] != f) list[w++] = list[i]; } }
        for (int i = 0; i < nref; i++) rl[i] = d->ref[list[i]];
    }
    if (nal >> 5 & 3) { if (idr) { hb_u(b, 2); } else if (hb_u(b, 1)) HDE("mmco"); }
    int qp = d->qp0 + hb_se(b), dbf = 0, oa = 0, ob = 0;
    if (d->dbctl) { dbf = (int)hb_ue(b); if (dbf > 2) HDE("deblocking"); if (dbf != 1) { oa = hb_se(b) * 2; ob = hb_se(b) * 2; } }
    if (qp < 0 || qp > 51 || b->bad) HDE("slice header");
    d->slice++; HPic *o = &d->pic[d->cur]; HCtx *c = &d->c; int n = c->w * c->h;
    for (int a = first; a < n;) {
        if (st == 0) {
            int run = (int)hb_ue(b); if (run > n - a || b->bad) HDE("skip run");
            for (; run > 0; run--, a++) {
                int mx = a % c->w, my = a / c->w; HMb *m = &c->mb[a]; memset(m, 0, sizeof *m); m->slice = d->slice; m->skip = 1; m->qp = (hu8)qp; m->qpc = H_QPC[h_clip(qp + d->cqo, 0, 51)]; m->oa = (hi8)oa; m->ob = (hi8)ob; m->dbf = (hu8)dbf;
                memset(m->ipm, 2, 16); memset(m->ref, -1, 4); HMv v = h_skipmv(c, mx, my); for (int i = 0; i < 16; i++) m->mv[i] = v; memset(m->ref, 0, 4); memset(m->refid, rl[0], 4); hd_mc(d, o, &d->pic[rl[0]], mx, my, 0, 0, 4, 4, v); d->mbs++;
            }
            if (a >= n || !hb_more(b)) break;
        }
        if (hd_mb(d, b, o, a % c->w, a / c->w, st == 0, &qp, rl, nref, oa, ob, dbf)) HDE("macroblock");
        if (!c->mb[a].pcm) { d->qp_sum += c->mb[a].qp; d->qp_n++; }
        a++; d->mbs++;
        if (!hb_more(b)) break;
    }
    return 0;
}
/* Decode one access unit (Annex B). Returns 1 with d->out set when a complete picture was decoded, 0 nothing, -1 error (needs an IDR). */
static int hd_decode(HDec *d, const hu8 *p, int n, const HPic **out){
    int i = 0, got = 0, isref = 0; d->err = 0;
    while (i + 3 < n) {
        const hu8 *q = p + i; int s = -1;
        for (int j = i; j + 3 < n; j++, q++) if (!q[0] && !q[1] && q[2] == 1) { s = j + 3; break; }
        if (s < 0) break;
        int e = n; for (int j = s; j + 2 < n; j++) if (!p[j] && !p[j+1] && p[j+2] <= 1) { e = j; break; }
        i = e; while (e > s && !p[e-1]) e--;
        int len = e - s, t = p[s] & 31; if (len < 2 || (t != 1 && t != 5 && t != 7 && t != 8)) continue;
        if (d->rcap < len + 16) { free(d->rbsp); d->rcap = len * 2 + 4096; d->rbsp = malloc((size_t)d->rcap); if (!d->rbsp) { d->rcap = 0; HDE("memory"); } }
        int k = 0, z = 0; for (int j = s + 1; j < e; j++) { hu8 v = p[j]; if (z >= 2 && v == 3) { z = 0; continue; } d->rbsp[k++] = v; z = v ? 0 : z + 1; }
        HBits b = { d->rbsp, d->rbsp + k, 0, 0, 0 };
        if (t == 7) { if (hd_sps(d, &b)) goto bad; }
        else if (t == 8) { if (hd_pps(d, &b)) goto bad; }
        else { if (!d->sps_ok || !d->pps_ok) { d->err = "no parameter sets"; goto bad; } if (t == 1 && !d->have_ref) { d->err = "waiting for IDR"; return -1; } if (hd_slice(d, &b, p[s])) goto bad; got = 1; isref |= p[s] >> 5 & 3; }
    }
    if (!got) return 0;
    if (d->mbs < d->w * d->h) { d->err = "incomplete picture"; goto bad; }
    h_deblock(&d->pic[d->cur], &d->c);
    if (isref) { if (d->nrefs >= d->refs) { memmove(d->ref, d->ref + 1, sizeof(int) * (HD_REFS - 1)); memmove(d->ref_fn, d->ref_fn + 1, sizeof(int) * (HD_REFS - 1)); d->nrefs = d->refs - 1; } d->ref[d->nrefs] = d->cur; d->ref_fn[d->nrefs++] = d->cur_fn; }
    d->have_ref = 1; *out = &d->pic[d->cur]; return 1;
bad:
    d->have_ref = 0; d->nrefs = 0; return -1;
}
#undef HDE
#endif
