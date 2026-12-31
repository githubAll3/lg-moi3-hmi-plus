/* Copyright 2026 lurii */
/* Bounded H.264 SPS rewriter: adds frame_cropping so a 1280x720 AA frame is
 * presented as the 1280x480 cluster window. Own implementation. */
#ifndef SK_H264CROP_H
#define SK_H264CROP_H
#include <stdint.h>
#include <string.h>

struct bitr { const uint8_t *p; uint32_t n, pos; int err; };
static inline uint32_t br_bit(struct bitr *r){
    if (r->pos >= r->n * 8u) { r->err = 1; return 0; }
    uint32_t v = (r->p[r->pos >> 3] >> (7 - (r->pos & 7))) & 1; r->pos++; return v;
}
static inline uint32_t br_bits(struct bitr *r, int k){ uint32_t v = 0; while (k-- > 0) v = (v << 1) | br_bit(r); return v; }
static inline uint32_t br_ue(struct bitr *r){
    int z = 0; while (!br_bit(r)) { if (r->err || ++z > 31) { r->err = 1; return 0; } }
    return z ? ((1u << z) - 1 + br_bits(r, z)) : 0;
}
static inline int32_t br_se(struct bitr *r){ uint32_t k = br_ue(r); return (k & 1) ? (int32_t)((k + 1) >> 1) : -(int32_t)(k >> 1); }

struct bitw { uint8_t *p; uint32_t cap, pos; int err; };
static inline void bw_bit(struct bitw *w, uint32_t b){
    if (w->pos >= w->cap * 8u) { w->err = 1; return; }
    if (b) w->p[w->pos >> 3] |= (uint8_t)(0x80 >> (w->pos & 7));
    else w->p[w->pos >> 3] &= (uint8_t)~(0x80 >> (w->pos & 7));
    w->pos++;
}
static inline void bw_bits(struct bitw *w, uint32_t v, int k){ while (k-- > 0) bw_bit(w, (v >> k) & 1); }
static inline void bw_ue(struct bitw *w, uint32_t v){
    uint32_t x = v + 1; int len = 0; while ((x >> len) > 1) len++;
    bw_bits(w, 0, len); bw_bits(w, x, len + 1);
}

/* Remove emulation prevention bytes. Returns length or -1. */
static inline int h264_unescape(const uint8_t *in, int n, uint8_t *out, int cap){
    int o = 0, zeros = 0;
    for (int i = 0; i < n; i++) {
        if (zeros >= 2 && in[i] == 3) { zeros = 0; continue; }
        if (o >= cap) return -1;
        out[o++] = in[i]; zeros = in[i] == 0 ? zeros + 1 : 0;
    }
    return o;
}
static inline int h264_escape(const uint8_t *in, int n, uint8_t *out, int cap){
    int o = 0, zeros = 0;
    for (int i = 0; i < n; i++) {
        if (zeros >= 2 && in[i] <= 3) { if (o >= cap) return -1; out[o++] = 3; zeros = 0; }
        if (o >= cap) return -1;
        out[o++] = in[i]; zeros = in[i] == 0 ? zeros + 1 : 0;
    }
    return o;
}

struct sps_info { uint32_t width, height, chroma, fmo, had_crop; int ok; };

static inline void skip_scaling(struct bitr *r, int size){
    int last = 8, next = 8;
    for (int j = 0; j < size; j++) {
        if (next != 0) { int d = br_se(r); next = (last + d + 256) % 256; }
        last = next ? next : last;
    }
}

/* sps: NAL payload WITHOUT start code, including the 1-byte NAL header.
 * Writes a new NAL (with header, escaped) into out. top/bottom in pixels.
 * Returns output length, or -1 (unsupported / malformed). */
static inline int h264_sps_set_crop(const uint8_t *sps, int n, uint32_t top_px, uint32_t bottom_px,
                                    uint8_t *out, int cap, struct sps_info *info)
{
    uint8_t raw[256], res[320];
    if (n < 5 || n > 250 || (sps[0] & 0x1f) != 7) return -1;
    int rn = h264_unescape(sps + 1, n - 1, raw, sizeof raw);
    if (rn < 4) return -1;
    struct bitr r = { raw, (uint32_t)rn, 0, 0 };
    uint32_t profile = br_bits(&r, 8); br_bits(&r, 8); br_bits(&r, 8); br_ue(&r);
    uint32_t chroma = 1;
    switch (profile) {
    case 100: case 110: case 122: case 244: case 44: case 83: case 86: case 118: case 128: case 138: case 139: case 134: case 135:
        chroma = br_ue(&r);
        if (chroma == 3) br_bit(&r);
        br_ue(&r); br_ue(&r); br_bit(&r);
        if (br_bit(&r)) {
            int lists = chroma != 3 ? 8 : 12;
            for (int i = 0; i < lists; i++) if (br_bit(&r)) skip_scaling(&r, i < 6 ? 16 : 64);
        }
        break;
    default: break;
    }
    br_ue(&r);
    uint32_t poc = br_ue(&r);
    if (poc == 0) br_ue(&r);
    else if (poc == 1) {
        br_bit(&r); br_se(&r); br_se(&r);
        uint32_t cyc = br_ue(&r); if (cyc > 255) return -1;
        for (uint32_t i = 0; i < cyc; i++) br_se(&r);
    }
    br_ue(&r); br_bit(&r);
    uint32_t wm = br_ue(&r), hm = br_ue(&r), fmo = br_bit(&r);
    if (!fmo) br_bit(&r);
    br_bit(&r);
    uint32_t crop_pos = r.pos, had = br_bit(&r);
    uint32_t cl = 0, cr = 0, ct = 0, cb = 0;
    if (had) { cl = br_ue(&r); cr = br_ue(&r); ct = br_ue(&r); cb = br_ue(&r); }
    if (r.err) return -1;
    uint32_t after = r.pos;
    uint32_t cux = (chroma == 0 || chroma == 3) ? 1 : 2;
    uint32_t cuy = ((chroma == 1) ? 2 : 1) * (2 - fmo);
    if (chroma == 0) { cux = 1; cuy = 2 - fmo; }
    uint32_t w = (wm + 1) * 16, h = (2 - fmo) * (hm + 1) * 16;
    if (info) { info->width = w - (cl + cr) * cux; info->height = h - (ct + cb) * cuy; info->chroma = chroma; info->fmo = fmo; info->had_crop = had; info->ok = 1; }
    if (top_px % cuy || bottom_px % cuy || top_px + bottom_px >= h) return -1;
    /* last set bit of the RBSP = stop bit */
    int last = rn - 1; while (last >= 0 && raw[last] == 0) last--;
    if (last < 0) return -1;
    int tz = 0; while (!((raw[last] >> tz) & 1)) tz++;
    uint32_t stop = (uint32_t)last * 8 + (7 - tz);
    if (stop < after) return -1;
    memset(res, 0, sizeof res);
    struct bitw w2 = { res, sizeof res, 0, 0 };
    for (uint32_t i = 0; i < crop_pos; i++) bw_bit(&w2, (raw[i >> 3] >> (7 - (i & 7))) & 1);
    bw_bit(&w2, 1); bw_ue(&w2, cl); bw_ue(&w2, cr); bw_ue(&w2, ct + top_px / cuy); bw_ue(&w2, cb + bottom_px / cuy);
    for (uint32_t i = after; i < stop; i++) bw_bit(&w2, (raw[i >> 3] >> (7 - (i & 7))) & 1);
    bw_bit(&w2, 1);
    if (w2.err) return -1;
    int bytes = (int)((w2.pos + 7) / 8);
    if (cap < 2) return -1;
    out[0] = sps[0];
    int e = h264_escape(res, bytes, out + 1, cap - 1);
    return e < 0 ? -1 : e + 1;
}
#endif
