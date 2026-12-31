/* Copyright 2026 lurii */
/* Shared parts of the small H.264 Baseline transcoder (progressive, CAVLC, one reference list):
 * pictures, macroblock state, CAVLC tables, motion prediction, intra prediction, motion compensation, deblocking. */
#ifndef SK_H264COMMON_H
#define SK_H264COMMON_H
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t hu8; typedef int8_t hi8; typedef uint16_t hu16; typedef int16_t hi16; typedef uint32_t hu32; typedef uint64_t hu64;

typedef struct { hi16 x, y; } HMv;
typedef struct { int sw, sh; hu8 *mem, *p[3]; int st[3]; int id; } HPic;       /* sw/sh: size in macroblocks */
typedef struct {
    HMv mv[16]; hi8 ref[4]; hi8 refid[4];                 /* refid: picture identity, for deblocking */
    hi8 ipm[16]; hu8 nnz[24];                             /* 16 luma (raster), 4 Cb, 4 Cr */
    hu8 qp, qpc, intra, skip, pcm, dbf; hi8 oa, ob; hu8 changed;
    int slice;                                            /* 0: not decoded yet */
} HMb;

static inline int h_clip(int v, int lo, int hi){ return v < lo ? lo : v > hi ? hi : v; }
static inline hu8 h_c8(int v){ return (hu8)((v & ~255) ? (~v >> 31) : v); }
static inline int h_abs(int v){ return v < 0 ? -v : v; }
static inline int h_med(int a, int b, int c){ int mn = a < b ? a : b, mx = a < b ? b : a; return c < mn ? mn : c > mx ? mx : c; }

static int hpic_alloc(HPic *f, int mbw, int mbh){
    size_t y = (size_t)mbw * mbh * 256; memset(f, 0, sizeof *f);
    f->mem = malloc(y * 3 / 2 + 64); if (!f->mem) return -1;
    f->sw = mbw; f->sh = mbh; f->p[0] = f->mem; f->p[1] = f->mem + y; f->p[2] = f->p[1] + y / 4; f->st[0] = mbw * 16; f->st[1] = f->st[2] = mbw * 8;
    memset(f->p[0], 16, y); memset(f->p[1], 128, y / 2); return 0;
}
static void hpic_free(HPic *f){ free(f->mem); memset(f, 0, sizeof *f); }

/* ---------------------------------------------------------------- tables */
static const hu8 H_SCAN[16] = { 0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15 };          /* zigzag -> raster */
static const hu8 H_BLK[16] = { 0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15 };            /* coding order -> raster */
static const hu8 H_ORD[16] = { 0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15 };            /* raster -> coding order (same involution) */
static const hu8 H_DQ[6][3] = { {10,16,13}, {11,18,14}, {13,20,16}, {14,23,18}, {16,25,20}, {18,29,23} };
static const hu16 H_MF[6][3] = { {13107,5243,8066}, {11916,4660,7490}, {10082,4194,6554}, {9362,3647,5825}, {8192,3355,5243}, {7282,2893,4559} };
static inline int h_cls(int r){ int o = (r & 1) + ((r >> 2) & 1); return o == 0 ? 0 : o == 2 ? 1 : 2; }
static const hu8 H_QPC[52] = { 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,29,30,31,32,32,33,34,34,35,35,36,36,37,37,37,38,38,38,39,39,39,39 };
static const hu8 H_CT_LEN[4][68] = {
 { 1,0,0,0, 6,2,0,0, 8,6,3,0, 9,8,7,5, 10,9,8,6, 11,10,9,7, 13,11,10,8, 13,13,11,9, 13,13,13,10, 14,14,13,11, 14,14,14,13, 15,15,14,14, 15,15,15,14, 16,15,15,15, 16,16,16,15, 16,16,16,16, 16,16,16,16 },
 { 2,0,0,0, 6,2,0,0, 6,5,3,0, 7,6,6,4, 8,6,6,4, 8,7,7,5, 9,8,8,6, 11,9,9,6, 11,11,11,7, 12,11,11,9, 12,12,12,11, 12,12,12,11, 13,13,13,12, 13,13,13,13, 13,14,13,13, 14,14,14,13, 14,14,14,14 },
 { 4,0,0,0, 6,4,0,0, 6,5,4,0, 6,5,5,4, 7,5,5,4, 7,5,5,4, 7,6,6,4, 7,6,6,4, 8,7,7,5, 8,8,7,6, 9,8,8,7, 9,9,8,8, 9,9,9,8, 10,9,9,9, 10,10,10,10, 10,10,10,10, 10,10,10,10 },
 { 6,0,0,0, 6,6,0,0, 6,6,6,0, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6, 6,6,6,6 } };
static const hu8 H_CT_BITS[4][68] = {
 { 1,0,0,0, 5,1,0,0, 7,4,1,0, 7,6,5,3, 7,6,5,3, 7,6,5,4, 15,6,5,4, 11,14,5,4, 8,10,13,4, 15,14,9,4, 11,10,13,12, 15,14,9,12, 11,10,13,8, 15,1,9,12, 11,14,13,8, 7,10,9,12, 4,6,5,8 },
 { 3,0,0,0, 11,2,0,0, 7,7,3,0, 7,10,9,5, 7,6,5,4, 4,6,5,6, 7,6,5,8, 15,6,5,4, 11,14,13,4, 15,10,9,4, 11,14,13,12, 8,10,9,8, 15,14,13,12, 11,10,9,12, 7,11,6,8, 9,8,10,1, 7,6,5,4 },
 { 15,0,0,0, 15,14,0,0, 11,15,13,0, 8,12,14,12, 15,10,11,11, 11,8,9,10, 9,14,13,9, 8,10,9,8, 15,14,13,13, 11,14,10,12, 15,10,13,12, 11,14,9,12, 8,10,13,8, 13,7,9,12, 9,12,11,10, 5,8,7,6, 1,4,3,2 },
 { 3,0,0,0, 0,1,0,0, 4,5,6,0, 8,9,10,11, 12,13,14,15, 16,17,18,19, 20,21,22,23, 24,25,26,27, 28,29,30,31, 32,33,34,35, 36,37,38,39, 40,41,42,43, 44,45,46,47, 48,49,50,51, 52,53,54,55, 56,57,58,59, 60,61,62,63 } };
static const hu8 H_CDC_LEN[20] = { 2,0,0,0, 6,1,0,0, 6,6,3,0, 6,7,7,6, 6,8,8,7 };
static const hu8 H_CDC_BITS[20] = { 1,0,0,0, 7,1,0,0, 4,6,1,0, 3,3,2,5, 2,3,2,0 };
static const hu8 H_TZ_LEN[15][16] = {
 {1,3,3,4,4,5,5,6,6,7,7,8,8,9,9,9}, {3,3,3,3,3,4,4,4,4,5,5,6,6,6,6}, {4,3,3,3,4,4,3,3,4,5,5,6,5,6}, {5,3,4,4,3,3,3,4,3,4,5,5,5}, {4,4,4,3,3,3,3,3,4,5,4,5},
 {6,5,3,3,3,3,3,3,4,3,6}, {6,5,3,3,3,2,3,4,3,6}, {6,4,5,3,2,2,3,3,6}, {6,6,4,2,2,3,2,5}, {5,5,3,2,2,2,4}, {4,4,3,3,1,3}, {4,4,2,1,3}, {3,3,1,2}, {2,2,1}, {1,1} };
static const hu8 H_TZ_BITS[15][16] = {
 {1,3,2,3,2,3,2,3,2,3,2,3,2,3,2,1}, {7,6,5,4,3,5,4,3,2,3,2,3,2,1,0}, {5,7,6,5,4,3,4,3,2,3,2,1,1,0}, {3,7,5,4,6,5,4,3,3,2,2,1,0}, {5,4,3,7,6,5,4,3,2,1,1,0},
 {1,1,7,6,5,4,3,2,1,1,0}, {1,1,5,4,3,3,2,1,1,0}, {1,1,1,3,3,2,2,1,0}, {1,0,1,3,2,1,1,1}, {1,0,1,3,2,1,1}, {0,1,1,2,1,3}, {0,1,1,1,1}, {0,1,1,1}, {0,1,1}, {0,1} };
static const hu8 H_CTZ_LEN[3][4] = { {1,2,3,3}, {1,2,2,0}, {1,1,0,0} }, H_CTZ_BITS[3][4] = { {1,1,1,0}, {1,1,0,0}, {1,0,0,0} };
static const hu8 H_RUN_LEN[7][15] = { {1,1}, {1,2,2}, {2,2,2,2}, {2,2,2,3,3}, {2,2,3,3,3,3}, {2,3,3,3,3,3,3}, {3,3,3,3,3,3,3,4,5,6,7,8,9,10,11} };
static const hu8 H_RUN_BITS[7][15] = { {1,0}, {1,1,0}, {3,2,1,0}, {3,2,1,1,0}, {3,2,3,2,1,0}, {3,0,1,3,2,5,4}, {7,6,5,4,3,2,1,1,1,1,1,1,1,1,1} };
static const hu8 H_CBP_I[48] = { 47,31,15,0,23,27,29,30,7,11,13,14,39,43,45,46,16,3,5,10,12,19,21,26,28,35,37,42,44,1,2,4,8,17,18,20,24,6,9,22,25,32,33,34,36,40,38,41 };
static const hu8 H_CBP_P[48] = { 0,16,1,2,4,8,32,3,5,10,12,15,47,7,11,13,14,6,9,31,35,37,42,44,33,34,36,40,39,43,45,46,17,18,20,24,19,21,26,28,23,27,29,30,22,25,38,41 };

/* ---------------------------------------------------- neighbours and mv prediction */
typedef struct { HMb *mb; int w, h; int cp; } HCtx;       /* cp: constrained_intra_pred */
/* 4x4 block at (bx,by) relative to macroblock m; done: coding-order mask of blocks already known inside m. */
static inline HMb *h_nb(HCtx *c, int mx, int my, int bx, int by, int *b, unsigned done){
    int slice = c->mb[my * c->w + mx].slice, x = mx, y = my;
    if (by < 0) { y--; by += 4; if (bx < 0) { x--; bx += 4; } else if (bx > 3) { x++; bx -= 4; } }
    else if (bx < 0) { x--; bx += 4; }
    else if (bx > 3) return 0;
    if (x < 0 || y < 0 || x >= c->w) return 0;
    *b = by * 4 + bx;
    if (x == mx && y == my) return (done >> *b & 1) ? &c->mb[y * c->w + x] : 0;
    HMb *m = &c->mb[y * c->w + x]; return m->slice == slice ? m : 0;
}
static inline int h_nbmv(HCtx *c, int mx, int my, int bx, int by, unsigned done, HMv *mv){
    int b; HMb *m = h_nb(c, mx, my, bx, by, &b, done);
    mv->x = mv->y = 0; if (!m) return -2;
    int r = m->ref[(b >> 3) * 2 + ((b >> 1) & 1)]; if (r >= 0) *mv = m->mv[b];
    return r;
}
static HMv h_mvpred(HCtx *c, int mx, int my, int bx, int by, int bw, int bh, int ref, unsigned done){
    HMv a, b, d; int ra = h_nbmv(c, mx, my, bx - 1, by, done, &a), rb = h_nbmv(c, mx, my, bx, by - 1, done, &b), rc = h_nbmv(c, mx, my, bx + bw, by - 1, done, &d);
    if (rc == -2) rc = h_nbmv(c, mx, my, bx - 1, by - 1, done, &d);
    if (bw == 4 && bh == 2) { if (by == 0) { if (rb == ref) return b; } else if (ra == ref) return a; }
    if (bw == 2 && bh == 4) { if (bx == 0) { if (ra == ref) return a; } else if (rc == ref) return d; }
    int n = (ra == ref) + (rb == ref) + (rc == ref);
    if (rb == -2 && rc == -2 && ra != -2) return a;
    if (n == 1) return ra == ref ? a : rb == ref ? b : d;
    HMv r = { (hi16)h_med(a.x, b.x, d.x), (hi16)h_med(a.y, b.y, d.y) }; return r;
}
static HMv h_skipmv(HCtx *c, int mx, int my){
    HMv a, b, z = { 0, 0 }; int ra = h_nbmv(c, mx, my, -1, 0, 0, &a), rb = h_nbmv(c, mx, my, 0, -1, 0, &b);
    if (ra == -2 || rb == -2 || (ra == 0 && !a.x && !a.y) || (rb == 0 && !b.x && !b.y)) return z;
    return h_mvpred(c, mx, my, 0, 0, 4, 4, 0, 0);
}
static inline int h_nc(HCtx *c, int mx, int my, int comp, int bx, int by){   /* comp 0 luma, 1 Cb, 2 Cr */
    HMb *m = &c->mb[my * c->w + mx], *a = m, *b = m; int na, nb;
    if (comp == 0) {
        if (bx) na = m->nnz[by * 4 + bx - 1]; else { a = mx ? m - 1 : 0; if (a && a->slice != m->slice) a = 0; na = a ? a->nnz[by * 4 + 3] : -1; }
        if (by) nb = m->nnz[by * 4 - 4 + bx]; else { b = my ? m - c->w : 0; if (b && b->slice != m->slice) b = 0; nb = b ? b->nnz[12 + bx] : -1; }
    } else {
        int o = 12 + comp * 4;
        if (bx) na = m->nnz[o + by * 2]; else { a = mx ? m - 1 : 0; if (a && a->slice != m->slice) a = 0; na = a ? a->nnz[o + by * 2 + 1] : -1; }
        if (by) nb = m->nnz[o + bx]; else { b = my ? m - c->w : 0; if (b && b->slice != m->slice) b = 0; nb = b ? b->nnz[o + 2 + bx] : -1; }
    }
    return na >= 0 && nb >= 0 ? (na + nb + 1) >> 1 : na >= 0 ? na : nb >= 0 ? nb : 0;
}
static inline int h_ncidx(int nc){ return nc < 2 ? 0 : nc < 4 ? 1 : nc < 8 ? 2 : 3; }

/* availability for intra prediction: bit0 left, bit1 top, bit2 top-left, bit3 top-right macroblock */
static inline int h_iavail(HCtx *c, int mx, int my){
    HMb *m = &c->mb[my * c->w + mx]; int r = 0;
#define OK(p) ((p)->slice == m->slice && (!c->cp || (p)->intra))
    if (mx && OK(m - 1)) r |= 1;
    if (my && OK(m - c->w)) r |= 2;
    if (mx && my && OK(m - c->w - 1)) r |= 4;
    if (my && mx + 1 < c->w && OK(m - c->w + 1)) r |= 8;
#undef OK
    return r;
}
static inline int h_ipred(HCtx *c, int mx, int my, int bx, int by){        /* predicted Intra4x4PredMode */
    HMb *m = &c->mb[my * c->w + mx], *a, *b; int pa, pb;
    if (bx) pa = m->ipm[by * 4 + bx - 1]; else { a = mx && m[-1].slice == m->slice ? m - 1 : 0; pa = !a ? -1 : !a->intra ? (c->cp ? -1 : 2) : a->ipm[by * 4 + 3]; }
    if (by) pb = m->ipm[by * 4 - 4 + bx]; else { b = my && m[-c->w].slice == m->slice ? m - c->w : 0; pb = !b ? -1 : !b->intra ? (c->cp ? -1 : 2) : b->ipm[12 + bx]; }
    return pa < 0 || pb < 0 ? 2 : pa < pb ? pa : pb;
}

/* ------------------------------------------------------------ intra prediction */
/* d: destination inside the picture; av: bit0 left, bit1 top, bit2 top-left, bit3 top-right (for this block) */
static int h_pred4(const hu8 *s, int st, int mode, int av, hu8 *o /*16*/){
    int e[13]; int *p = e + 4;                     /* p[-4..-1]=left bottom..top, p[0]=corner, p[1..8]=top */
#define L(i) p[-1-(i)]
#define T(i) p[1+(i)]
    if (av & 1) for (int i = 0; i < 4; i++) L(i) = s[i * st - 1];
    if (av & 4) p[0] = s[-st - 1];
    if (av & 2) { for (int i = 0; i < 4; i++) T(i) = s[i - st]; for (int i = 4; i < 8; i++) T(i) = (av & 8) ? s[i - st] : s[3 - st]; }
    static const hu8 need[9] = { 2, 1, 0, 2, 7, 7, 7, 2, 1 };
    if ((av & need[mode]) != need[mode]) return -1;
#define P(x, y) o[(y) * 4 + (x)]
#define F3(a, b, c) (hu8)(((a) + 2 * (b) + (c) + 2) >> 2)
#define F2(a, b) (hu8)(((a) + (b) + 1) >> 1)
    switch (mode) {
    case 0: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) P(x, y) = (hu8)T(x); break;
    case 1: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) P(x, y) = (hu8)L(y); break;
    case 2: { int v = 128; if ((av & 3) == 3) v = (T(0)+T(1)+T(2)+T(3)+L(0)+L(1)+L(2)+L(3)+4) >> 3; else if (av & 1) v = (L(0)+L(1)+L(2)+L(3)+2) >> 2; else if (av & 2) v = (T(0)+T(1)+T(2)+T(3)+2) >> 2; memset(o, v, 16); break; }
    case 3: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) P(x, y) = x + y == 6 ? F3(T(6), T(7), T(7)) : F3(T(x+y), T(x+y+1), T(x+y+2)); break;
    case 4: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { int i = x - y; P(x, y) = F3(p[i-1], p[i], p[i+1]); } break;
    case 5: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { int z = 2*x - y; P(x, y) = z >= 0 ? ((z & 1) ? F3(p[x-(y>>1)-1], p[x-(y>>1)], p[x-(y>>1)+1]) : F2(p[x-(y>>1)], p[x-(y>>1)+1])) : z == -1 ? F3(L(0), p[0], T(0)) : F3(L(y-1), L(y-2), y == 2 ? p[0] : L(y-3)); } break;
    case 6: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { int z = 2*y - x, i = y - (x >> 1);
            /* left column seen as p[-i]: L(i-1)=p[-i] */
            P(x, y) = z >= 0 ? ((z & 1) ? F3(p[-i+1], p[-i], p[-i-1]) : F2(p[-i], p[-i-1])) : z == -1 ? F3(L(0), p[0], T(0)) : F3(T(x-1), T(x-2), x == 2 ? p[0] : T(x-3)); } break;
    case 7: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { int i = x + (y >> 1); P(x, y) = (y & 1) ? F3(T(i), T(i+1), T(i+2)) : F2(T(i), T(i+1)); } break;
    case 8: for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { int z = x + 2*y, i = y + (x >> 1); P(x, y) = z > 5 ? (hu8)L(3) : z == 5 ? F3(L(2), L(3), L(3)) : (z & 1) ? F3(L(i), L(i+1), L(i+2)) : F2(L(i), L(i+1)); } break;
    }
#undef L
#undef T
#undef P
    return 0;
}
static inline int h_av4(int mav, int bx, int by){   /* availability of one 4x4 block from the macroblock mask */
    static const hu16 tr = 1u<<0|1u<<1|1u<<2 | 1u<<4|0u<<5|1u<<6 | 1u<<8|1u<<9|1u<<10 | 1u<<12|0u<<13|1u<<14;
    int r = 0, b = by * 4 + bx;
    if (bx || (mav & 1)) r |= 1;
    if (by || (mav & 2)) r |= 2;
    if (bx && by) r |= 4; else if (bx) r |= (mav & 2) ? 4 : 0; else if (by) r |= (mav & 1) ? 4 : 0; else r |= mav & 4;
    if (by) { if (tr >> b & 1) r |= 8; } else if (bx < 3) r |= (mav & 2) ? 8 : 0; else r |= mav & 8;
    return r;
}
static int h_pred16(const hu8 *s, int st, int mode, int av, hu8 *o /*256*/){
    static const hu8 need[4] = { 2, 1, 0, 7 };
    if ((av & need[mode]) != need[mode]) return -1;
    if (mode == 0) for (int y = 0; y < 16; y++) memcpy(o + y * 16, s - st, 16);
    else if (mode == 1) for (int y = 0; y < 16; y++) memset(o + y * 16, s[y * st - 1], 16);
    else if (mode == 2) {
        int v = 0, n = 0; if (av & 1) { for (int i = 0; i < 16; i++) v += s[i * st - 1]; n++; } if (av & 2) { for (int i = 0; i < 16; i++) v += s[i - st]; n++; }
        v = n == 2 ? (v + 16) >> 5 : n ? (v + 8) >> 4 : 128; memset(o, v, 256);
    } else {
        int H = 0, V = 0; for (int i = 1; i <= 8; i++) { H += i * (s[7 + i - st] - s[7 - i - st]); V += i * (s[(7 + i) * st - 1] - s[(7 - i) * st - 1]); }
        int b = (5 * H + 32) >> 6, c = (5 * V + 32) >> 6, a = 16 * (s[15 * st - 1] + s[15 - st]);
        for (int y = 0; y < 16; y++) for (int x = 0; x < 16; x++) o[y * 16 + x] = h_c8((a + b * (x - 7) + c * (y - 7) + 16) >> 5);
    }
    return 0;
}
static int h_pred8c(const hu8 *s, int st, int mode, int av, hu8 *o /*64*/){   /* 0 DC, 1 H, 2 V, 3 plane */
    static const hu8 need[4] = { 0, 1, 2, 7 };
    if ((av & need[mode]) != need[mode]) return -1;
    if (mode == 0) for (int by = 0; by < 2; by++) for (int bx = 0; bx < 2; bx++) {
        int l = 0, t = 0, v; for (int i = 0; i < 4; i++) { if (av & 1) l += s[(by * 4 + i) * st - 1]; if (av & 2) t += s[bx * 4 + i - st]; }
        int L = av & 1, T = av & 2;
        if (bx == by) v = L && T ? (l + t + 4) >> 3 : L ? (l + 2) >> 2 : T ? (t + 2) >> 2 : 128;
        else if (bx) v = T ? (t + 2) >> 2 : L ? (l + 2) >> 2 : 128;
        else v = L ? (l + 2) >> 2 : T ? (t + 2) >> 2 : 128;
        for (int y = 0; y < 4; y++) memset(o + (by * 4 + y) * 8 + bx * 4, v, 4);
    } else if (mode == 1) for (int y = 0; y < 8; y++) memset(o + y * 8, s[y * st - 1], 8);
    else if (mode == 2) for (int y = 0; y < 8; y++) memcpy(o + y * 8, s - st, 8);
    else {
        int H = 0, V = 0; for (int i = 1; i <= 4; i++) { H += i * (s[3 + i - st] - s[3 - i - st]); V += i * (s[(3 + i) * st - 1] - s[(3 - i) * st - 1]); }
        int b = (34 * H + 32) >> 6, c = (34 * V + 32) >> 6, a = 16 * (s[7 * st - 1] + s[7 - st]);
        for (int y = 0; y < 8; y++) for (int x = 0; x < 8; x++) o[y * 8 + x] = h_c8((a + b * (x - 3) + c * (y - 3) + 16) >> 5);
    }
    return 0;
}

/* -------------------------------------------------------- motion compensation */
static const hu8 *h_edge(const hu8 *p, int st, int pw, int ph, int x, int y, int w, int h, hu8 *t, int *ts){
    if (x >= 0 && y >= 0 && x + w <= pw && y + h <= ph) { *ts = st; return p + y * st + x; }
    for (int j = 0; j < h; j++) { const hu8 *r = p + h_clip(y + j, 0, ph - 1) * st; for (int i = 0; i < w; i++) t[j * 32 + i] = r[h_clip(x + i, 0, pw - 1)]; }
    *ts = 32; return t;
}
static inline __attribute__((always_inline)) void h_luma_n(const HPic *f, int x, int y, HMv mv, const int w, const int h, hu8 *restrict d, int ds){
    hu8 tb[32 * 24]; int st, dx = mv.x & 3, dy = mv.y & 3; x += mv.x >> 2; y += mv.y >> 2;
    int l = dx ? 2 : 0, u = dy ? 2 : 0;
    const hu8 *s = h_edge(f->p[0], f->st[0], f->sw * 16, f->sh * 16, x - l, y - u, w + (dx ? 5 : 0), h + (dy ? 5 : 0), tb, &st); s += u * st + l;
    if (!dx && !dy) { for (int j = 0; j < h; j++) memcpy(d + j * ds, s + j * st, (size_t)w); return; }
#define T6(a,b,c,e,f_,g) ((a) - 5 * (b) + 20 * (c) + 20 * (e) - 5 * (f_) + (g))
    hu8 A[256] __attribute__((aligned(16))), B[256] __attribute__((aligned(16))); int two = 0;
#define HH(o, sp) for (int j = 0; j < h; j++) { const hu8 *r = (sp) + j * st; for (int i = 0; i < w; i++) { hi16 v = (hi16)T6(r[i-2], r[i-1], r[i], r[i+1], r[i+2], r[i+3]); (o)[j*16+i] = h_c8((v + 16) >> 5); } }
#define VV(o, sp) for (int j = 0; j < h; j++) { const hu8 *r = (sp) + j * st; for (int i = 0; i < w; i++) { hi16 v = (hi16)T6(r[i-2*st], r[i-st], r[i], r[i+st], r[i+2*st], r[i+3*st]); (o)[j*16+i] = h_c8((v + 16) >> 5); } }
#define CC(o, sp) { hi16 m[21][16]; for (int j = 0; j < h + 5; j++) { const hu8 *r = (sp) + (j - 2) * st; for (int i = 0; i < w; i++) m[j][i] = (hi16)T6(r[i-2], r[i-1], r[i], r[i+1], r[i+2], r[i+3]); } \
      for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) (o)[j*16+i] = h_c8((T6(m[j][i], m[j+1][i], m[j+2][i], m[j+3][i], m[j+4][i], m[j+5][i]) + 512) >> 10); }
#define GG(o, sp) for (int j = 0; j < h; j++) memcpy((o) + j * 16, (sp) + j * st, (size_t)w);
    if (!dy) { HH(A, s) if (dx != 2) { two = 1; GG(B, s + (dx == 3)) } }
    else if (!dx) { VV(A, s) if (dy != 2) { two = 1; GG(B, s + (dy == 3) * st) } }
    else if (dx == 2 && dy == 2) { CC(A, s) }
    else if (dx == 2) { two = 1; CC(A, s) HH(B, s + (dy == 3) * st) }
    else if (dy == 2) { two = 1; CC(A, s) VV(B, s + (dx == 3)) }
    else { two = 1; HH(A, s + (dy == 3) * st) VV(B, s + (dx == 3)) }
    if (two) for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) d[j * ds + i] = (hu8)((A[j * 16 + i] + B[j * 16 + i] + 1) >> 1);
    else for (int j = 0; j < h; j++) memcpy(d + j * ds, A + j * 16, (size_t)w);
#undef HH
#undef VV
#undef CC
#undef GG
#undef T6
}
static void h_luma(const HPic *f, int x, int y, HMv mv, int w, int h, hu8 *d, int ds){
    if (w == 16) h_luma_n(f, x, y, mv, 16, h, d, ds); else if (w == 8) h_luma_n(f, x, y, mv, 8, h, d, ds); else h_luma_n(f, x, y, mv, 4, h, d, ds);
}
static void h_chroma(const HPic *f, int c, int x, int y, HMv mv, int w, int h, hu8 *restrict d, int ds){
    hu8 tb[32 * 12]; int st, dx = mv.x & 7, dy = mv.y & 7;
    const hu8 *s = h_edge(f->p[c], f->st[c], f->sw * 8, f->sh * 8, x + (mv.x >> 3), y + (mv.y >> 3), w + 1, h + 1, tb, &st);
    if (!dx && !dy) { for (int j = 0; j < h; j++) memcpy(d + j * ds, s + j * st, (size_t)w); return; }
    const int a = (8 - dx) * (8 - dy), b = dx * (8 - dy), e = (8 - dx) * dy, g = dx * dy;
    for (int j = 0; j < h; j++) { const hu8 *r = s + j * st, *q = r + st; for (int i = 0; i < w; i++) d[j * ds + i] = (hu8)((a * r[i] + b * r[i+1] + e * q[i] + g * q[i+1] + 32) >> 6); }
}

/* ---------------------------------------------------------- inverse transform */
static inline void h_idct(hi16 *c, hu8 *d, int ds){
    int t[16];
    for (int i = 0; i < 4; i++) { int *o = t + i * 4; const hi16 *r = c + i * 4; int a = r[0] + r[2], b = r[0] - r[2], e = (r[1] >> 1) - r[3], f = r[1] + (r[3] >> 1); o[0] = a + f; o[1] = b + e; o[2] = b - e; o[3] = a - f; }
    for (int i = 0; i < 4; i++) { int a = t[i] + t[8+i], b = t[i] - t[8+i], e = (t[4+i] >> 1) - t[12+i], f = t[4+i] + (t[12+i] >> 1);
        d[i] = h_c8(d[i] + ((a + f + 32) >> 6)); d[ds+i] = h_c8(d[ds+i] + ((b + e + 32) >> 6)); d[2*ds+i] = h_c8(d[2*ds+i] + ((b - e + 32) >> 6)); d[3*ds+i] = h_c8(d[3*ds+i] + ((a - f + 32) >> 6)); }
}
static inline void h_dcadd(int dc, hu8 *d, int ds){ dc = (dc + 32) >> 6; for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) d[y*ds+x] = h_c8(d[y*ds+x] + dc); }
static void h_had4(const hi16 *c, int *o){
    int t[16];
    for (int i = 0; i < 4; i++) { const hi16 *r = c + i * 4; int a = r[0]+r[1], b = r[0]-r[1], e = r[2]+r[3], f = r[2]-r[3]; t[i*4] = a+e; t[i*4+1] = a-e; t[i*4+2] = b-f; t[i*4+3] = b+f; }
    for (int i = 0; i < 4; i++) { int a = t[i]+t[4+i], b = t[i]-t[4+i], e = t[8+i]+t[12+i], f = t[8+i]-t[12+i]; o[i] = a+e; o[4+i] = a-e; o[8+i] = b-f; o[12+i] = b+f; }
}
/* dequantise the 16 luma DC levels (raster order) of an Intra16x16 macroblock into dc[16] */
static void h_dc16(const hi16 *lv, int qp, int *dc){
    int t[16]; h_had4(lv, t); int v = H_DQ[qp % 6][0] * 16, s = qp / 6;
    for (int i = 0; i < 16; i++) dc[i] = s >= 6 ? (t[i] * v) * (1 << (s - 6)) : (t[i] * v + (1 << (5 - s))) >> (6 - s);
}
static void h_dcc(const hi16 *lv, int qpc, int *dc){
    int a = lv[0]+lv[1], b = lv[0]-lv[1], e = lv[2]+lv[3], f = lv[2]-lv[3], v = H_DQ[qpc % 6][0] * 16, s = qpc / 6;
    int t[4] = { a+e, b+f, a-e, b-f }; for (int i = 0; i < 4; i++) dc[i] = ((t[i] * v) * (1 << s)) >> 5;
}

/* ------------------------------------------------------------------ deblocking */
static const hu8 H_ALPHA[52] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,4,5,6,7,8,9,10,12,13,15,17,20,22,25,28,32,36,40,45,50,56,63,71,80,90,101,113,127,144,162,182,203,226,255,255 };
static const hu8 H_BETA[52] = { 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,2,2,2,3,3,3,3,4,4,4,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13,14,14,15,15,16,16,17,17,18,18 };
static const hu8 H_TC0[52][3] = { {0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},
 {0,0,1},{0,0,1},{0,0,1},{0,0,1},{0,1,1},{0,1,1},{1,1,1},{1,1,1},{1,1,1},{1,1,1},{1,1,2},{1,1,2},{1,1,2},{1,1,2},{1,2,3},{1,2,3},{2,2,3},{2,2,4},{2,3,4},{2,3,4},{3,3,5},{3,4,6},{3,4,6},
 {4,5,7},{4,5,8},{4,6,9},{5,7,10},{6,8,11},{6,8,13},{7,10,14},{8,11,16},{9,12,18},{10,13,20},{11,15,23},{13,17,25} };
/* one edge segment: n samples along the edge (step sa), across step sx */
static inline void h_fluma(hu8 *p, int sx, int sa, int a, int b, int bs, int tc0){
    for (int i = 0; i < 4; i++, p += sa) {
        int p0 = p[-sx], p1 = p[-2*sx], q0 = p[0], q1 = p[sx];
        if (h_abs(p0 - q0) >= a || h_abs(p1 - p0) >= b || h_abs(q1 - q0) >= b) continue;
        int p2 = p[-3*sx], q2 = p[2*sx], ap = h_abs(p2 - p0) < b, aq = h_abs(q2 - q0) < b;
        if (bs < 4) {
            int tc = tc0 + ap + aq, dl = h_clip((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);
            p[-sx] = h_c8(p0 + dl); p[0] = h_c8(q0 - dl);
            if (ap) p[-2*sx] = (hu8)(p1 + h_clip((p2 + ((p0 + q0 + 1) >> 1) - 2 * p1) >> 1, -tc0, tc0));
            if (aq) p[sx] = (hu8)(q1 + h_clip((q2 + ((p0 + q0 + 1) >> 1) - 2 * q1) >> 1, -tc0, tc0));
        } else {
            int sm = h_abs(p0 - q0) < ((a >> 2) + 2);
            if (sm && ap) { int p3 = p[-4*sx]; p[-sx] = (hu8)((p2 + 2*p1 + 2*p0 + 2*q0 + q1 + 4) >> 3); p[-2*sx] = (hu8)((p2 + p1 + p0 + q0 + 2) >> 2); p[-3*sx] = (hu8)((2*p3 + 3*p2 + p1 + p0 + q0 + 4) >> 3); }
            else p[-sx] = (hu8)((2*p1 + p0 + q1 + 2) >> 2);
            if (sm && aq) { int q3 = p[3*sx]; p[0] = (hu8)((p1 + 2*p0 + 2*q0 + 2*q1 + q2 + 4) >> 3); p[sx] = (hu8)((p0 + q0 + q1 + q2 + 2) >> 2); p[2*sx] = (hu8)((2*q3 + 3*q2 + q1 + q0 + p0 + 4) >> 3); }
            else p[0] = (hu8)((2*q1 + q0 + p1 + 2) >> 2);
        }
    }
}
static inline void h_fchroma(hu8 *p, int sx, int sa, int a, int b, int bs, int tc0){
    for (int i = 0; i < 2; i++, p += sa) {
        int p0 = p[-sx], p1 = p[-2*sx], q0 = p[0], q1 = p[sx];
        if (h_abs(p0 - q0) >= a || h_abs(p1 - p0) >= b || h_abs(q1 - q0) >= b) continue;
        if (bs < 4) { int tc = tc0 + 1, dl = h_clip((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc); p[-sx] = h_c8(p0 + dl); p[0] = h_c8(q0 - dl); }
        else { p[-sx] = (hu8)((2*p1 + p0 + q1 + 2) >> 2); p[0] = (hu8)((2*q1 + q0 + p1 + 2) >> 2); }
    }
}
static void h_deblock_mb(HPic *f, HCtx *c, int mx, int my){
    HMb *m = &c->mb[my * c->w + mx]; if (m->dbf == 1) return;
    for (int dir = 0; dir < 2; dir++) {                                   /* 0: vertical edges, 1: horizontal */
        HMb *n = dir ? (my ? m - c->w : 0) : (mx ? m - 1 : 0);
        if (n && m->dbf == 2 && n->slice != m->slice) n = 0;
        if (n && !n->slice) n = 0;
        for (int e = 0; e < 4; e++) {
            HMb *q = m, *p = e ? m : n; if (!p) continue;
            if (e && m->skip) break;                                      /* no residual, one vector: nothing inside */
            hu8 bs[4]; int any = 0;
            for (int i = 0; i < 4; i++) {
                int qb = dir ? e * 4 + i : i * 4 + e, pb = e ? (dir ? qb - 4 : qb - 1) : (dir ? 12 + i : i * 4 + 3);
                if (p->intra || q->intra) bs[i] = e ? 3 : 4;
                else if (p->nnz[pb] || q->nnz[qb]) bs[i] = 2;
                else { int rp = p->refid[(pb >> 3) * 2 + ((pb >> 1) & 1)], rq = q->refid[(qb >> 3) * 2 + ((qb >> 1) & 1)];
                    bs[i] = rp != rq || h_abs(p->mv[pb].x - q->mv[qb].x) >= 4 || h_abs(p->mv[pb].y - q->mv[qb].y) >= 4; }
                any |= bs[i];
            }
            if (!any) continue;
            int qa = (p->qp + q->qp + 1) >> 1, ia = h_clip(qa + m->oa, 0, 51), ib = h_clip(qa + m->ob, 0, 51), a = H_ALPHA[ia], b = H_BETA[ib], st = f->st[0];
            hu8 *y = f->p[0] + (my * 16 + (dir ? e * 4 : 0)) * st + mx * 16 + (dir ? 0 : e * 4);
            if (a && b) for (int i = 0; i < 4; i++) if (bs[i]) h_fluma(y + (dir ? i * 4 : i * 4 * st), dir ? st : 1, dir ? 1 : st, a, b, bs[i], bs[i] < 4 ? H_TC0[ia][bs[i]-1] : 0);
            if (e & 1) continue;
            qa = (p->qpc + q->qpc + 1) >> 1; ia = h_clip(qa + m->oa, 0, 51); ib = h_clip(qa + m->ob, 0, 51); a = H_ALPHA[ia]; b = H_BETA[ib]; st = f->st[1];
            if (a && b) for (int k = 1; k < 3; k++) { hu8 *u = f->p[k] + (my * 8 + (dir ? e * 2 : 0)) * st + mx * 8 + (dir ? 0 : e * 2);
                for (int i = 0; i < 4; i++) if (bs[i]) h_fchroma(u + (dir ? i * 2 : i * 2 * st), dir ? st : 1, dir ? 1 : st, a, b, bs[i], bs[i] < 4 ? H_TC0[ia][bs[i]-1] : 0); }
        }
    }
}
static void h_deblock(HPic *f, HCtx *c){ for (int y = 0; y < c->h; y++) for (int x = 0; x < c->w; x++) h_deblock_mb(f, c, x, y); }
#endif
