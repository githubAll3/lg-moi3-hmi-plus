/* Android Auto navigation: protocol 4.3 messages (0x8006 state, 0x8007 current
 * position) -> the 1.5 NextTurn / NextTurnDistance events that the stock
 * NavigationStatusEndpoint understands. Bounded protobuf walker, own code. */
#ifndef SK_NAV_H
#define SK_NAV_H
#include <stdint.h>
#include <string.h>

struct pb { const uint8_t *p; uint32_t n; };
struct pbf { uint32_t no, wt; struct pb data; uint64_t v; };

static inline int pb_varint(struct pb *s, uint64_t *v){
    *v = 0;
    for (int i = 0; i < 10; i++) {
        if (!s->n) return -1;
        uint8_t b = *s->p++; s->n--;
        if (i == 9 && b > 1) return -1;
        *v |= (uint64_t)(b & 127) << (7 * i);
        if (!(b & 128)) return 0;
    }
    return -1;
}
/* 1 = field read, 0 = end, -1 = malformed */
static inline int pb_next(struct pb *s, struct pbf *f){
    if (!s->n) return 0;
    uint64_t tag, len;
    if (pb_varint(s, &tag) || !(tag >> 3) || (tag >> 3) > 0x1fffffff) return -1;
    f->no = (uint32_t)(tag >> 3); f->wt = (uint32_t)(tag & 7); f->v = 0; f->data.p = 0; f->data.n = 0;
    switch (f->wt) {
    case 0: return pb_varint(s, &f->v) ? -1 : 1;
    case 1: len = 8; break;
    case 5: len = 4; break;
    case 2: if (pb_varint(s, &len)) return -1; break;
    default: return -1;
    }
    if (len > s->n) return -1;
    f->data.p = s->p; f->data.n = (uint32_t)len; s->p += len; s->n -= (uint32_t)len;
    return 1;
}
/* first occurrence of field `no` with wire type `wt`; 1 found, 0 absent, -1 malformed */
static inline int pb_get(struct pb s, uint32_t no, uint32_t wt, struct pb *bytes, uint64_t *val){
    struct pbf f; int r, found = 0;
    while ((r = pb_next(&s, &f)) > 0) {
        if (f.no != no) continue;
        if (f.wt != wt) return -1;
        if (!found) { if (bytes) *bytes = f.data; if (val) *val = f.v; found = 1; }
    }
    return r < 0 ? -1 : found;
}

struct nav_out { uint8_t w[400]; uint32_t n; };
static inline void no_varint(struct nav_out *o, uint64_t v){ do { uint8_t b = v & 127; v >>= 7; o->w[o->n++] = b | (v ? 128 : 0); } while (v); }
static inline void no_field(struct nav_out *o, uint32_t no, uint64_t v){ no_varint(o, (uint64_t)no << 3); no_varint(o, v); }

/* maneuver type of the 4.3 schema -> (legacy event, legacy side: 1 left, 2 right, 3 unspecified) */
static inline void nav_map_maneuver(uint32_t m, uint32_t *ev, uint32_t *side){
    *ev = 0; *side = 3;
    if (m <= 2) { *ev = m; return; }
    if (m >= 5 && m <= 12) { *ev = 3 + (m - 5) / 2; *side = (m & 1) ? 1 : 2; return; }
    if (m >= 13 && m <= 20) { *ev = 7; *side = (m & 1) ? 1 : 2; return; }
    if (m >= 21 && m <= 24) { *ev = 8; *side = (m & 1) ? 1 : 2; return; }
    if (m >= 25 && m <= 28) { *ev = m < 27 ? 9 : 10; *side = (m & 1) ? 1 : 2; return; }
    if (m == 29) { *ev = 10; return; }
    if (m >= 32 && m <= 35) { *ev = 13; return; }
    if (m == 36) { *ev = 14; return; }
    if (m == 37 || m == 38) { *ev = m == 37 ? 16 : 17; return; }
    if (m >= 39 && m <= 42) { *ev = 19; if (m >= 41) *side = m == 41 ? 1 : 2; return; }
    if (m >= 43 && m <= 46) { *ev = (m & 1) ? 11 : 12; return; }
    if (m >= 47 && m <= 50) { *ev = m < 49 ? 16 : 17; *side = (m & 1) ? 1 : 2; return; }
}

/* 0x8006 -> NextTurnEvent. returns 1 ok, 0 nothing, -1 malformed */
static inline int nav_turn_event(const uint8_t *p, uint32_t n, struct nav_out *o){
    struct pb in = { p, n }, step = {0}, man = {0}, rinfo = {0}, road = {0}, instr = {0}, text = {0};
    uint64_t type = 0, num = 0, ang = 0; int have_num = 0, have_ang = 0;
    int r = pb_get(in, 1, 2, &step, 0); if (r < 0) return -1;
    if (r) {
        r = pb_get(step, 1, 2, &man, 0); if (r < 0) return -1;
        if (r) {
            if (pb_get(man, 1, 0, 0, &type) < 0) return -1;
            have_num = pb_get(man, 2, 0, 0, &num); have_ang = pb_get(man, 3, 0, 0, &ang);
            if (have_num < 0 || have_ang < 0 || type > 0x7fffffff || num > 255 || (have_ang && ang > 360)) return -1;
        }
        r = pb_get(step, 4, 2, &rinfo, 0); if (r < 0) return -1;
        if (r && pb_get(rinfo, 1, 2, &road, 0) < 0) return -1;
        r = pb_get(step, 2, 2, &instr, 0); if (r < 0) return -1;
        if (r && pb_get(instr, 1, 2, &text, 0) < 0) return -1;
        if (!road.n) road = text;
    }
    if (road.n > 256) return -1;
    for (uint32_t i = 0; i < road.n; i++) if (!road.p[i]) return -1;
    uint32_t ev, side; nav_map_maneuver((uint32_t)type, &ev, &side);
    o->n = 0; no_varint(o, 10); no_varint(o, road.n);
    for (uint32_t i = 0; i < road.n; i++) o->w[o->n++] = road.p[i];
    no_field(o, 2, side); no_field(o, 3, ev);
    if (have_num && ev >= 11 && ev <= 13) no_field(o, 5, (uint32_t)num);
    if (have_ang && ev >= 11 && ev <= 13) no_field(o, 6, (uint32_t)ang);
    return 1;
}

/* 0x8007 -> NextTurnDistanceEvent: meters, seconds, display value in 1/1000 of `unit`.
 * units: 1 m, 2 km, 3 km (1 decimal), 4 mi, 5 mi (1 decimal), 6 ft, 7 yd */
static inline int nav_distance_event(const uint8_t *p, uint32_t n, struct nav_out *o){
    struct pb in = { p, n }, step = {0}, dist = {0};
    uint64_t meters = 0, secs = 0, unit = 0;
    int r = pb_get(in, 1, 2, &step, 0); if (r <= 0) return r;
    r = pb_get(step, 1, 2, &dist, 0); if (r <= 0) return r;
    int have_m = pb_get(dist, 1, 0, 0, &meters);
    if (have_m < 0 || pb_get(dist, 3, 0, 0, &unit) < 0 || pb_get(step, 2, 0, 0, &secs) < 0) return -1;
    if (!have_m) return 0;
    if (unit < 1 || unit > 7) return 0;
    if (meters > 2147483 || secs > 2147483647) return -1;
    uint64_t disp;
    switch (unit) {
    case 1: disp = meters * 1000; break;
    case 2: case 3: disp = meters; break;
    case 4: case 5: disp = meters * 1000000 / 1609344; break;
    case 6: disp = meters * 10000000 / 3048; break;
    default: disp = meters * 10000000 / 9144; break;
    }
    o->n = 0; no_field(o, 1, (uint32_t)meters); no_field(o, 2, (uint32_t)secs); no_field(o, 3, (uint32_t)disp); no_field(o, 4, (uint32_t)unit);
    return 1;
}
#endif
