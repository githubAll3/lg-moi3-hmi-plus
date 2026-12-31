/* MPEG-TS over RTP muxer for the cluster stream (PT 33, SSRC 100000,
 * PAT PID 0 -> PMT PID 1000 -> H.264 PID 17). Own implementation. */
#ifndef SK_TSRTP_H
#define SK_TSRTP_H
#include <stdint.h>
#include <string.h>

#define TS_PID_PMT 1000
#define TS_PID_VIDEO 17
#define TS_PER_DGRAM 6
#define RTP_DGRAM_MAX (12 + 188 * TS_PER_DGRAM)

static inline uint32_t mpeg_crc(const uint8_t *p, int n){
    uint32_t crc = 0xffffffffu;
    for (int i = 0; i < n; i++) {
        crc ^= (uint32_t)p[i] << 24;
        for (int b = 0; b < 8; b++) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04c11db7u : crc << 1;
    }
    return crc;
}

struct tsmux {
    uint8_t cc_pat, cc_pmt, cc_vid;
    uint16_t seq; uint32_t ssrc;
    uint8_t dg[RTP_DGRAM_MAX]; int ndg;   /* datagram being assembled */
    int (*emit)(void *ctx, const uint8_t *d, int n, uint32_t rtp_ts, int last);
    void *ctx; uint32_t rtp_ts; uint32_t ms;   /* ms: RTP clock for the next access unit, 0 = derive from PTS */
};

static inline void ts_begin_dg(struct tsmux *m){
    m->dg[0] = 0x80; m->dg[1] = 33; m->dg[2] = m->seq >> 8; m->dg[3] = m->seq & 255;
    m->dg[4] = m->rtp_ts >> 24; m->dg[5] = m->rtp_ts >> 16; m->dg[6] = m->rtp_ts >> 8; m->dg[7] = m->rtp_ts;
    m->dg[8] = m->ssrc >> 24; m->dg[9] = m->ssrc >> 16; m->dg[10] = m->ssrc >> 8; m->dg[11] = m->ssrc;
    m->ndg = 0;
}
static inline int ts_flush_dg(struct tsmux *m, int last){
    if (!m->ndg) return 0;
    while (m->ndg < TS_PER_DGRAM) {          /* the factory sender always emits 6 TS packets (1140 bytes): pad with null packets */
        uint8_t *t = m->dg + 12 + 188 * m->ndg++; memset(t, 0xff, 188); t[0] = 0x47; t[1] = 0x1f; t[3] = 0x10;
    }
    int rc = m->emit(m->ctx, m->dg, 12 + 188 * m->ndg, m->rtp_ts, last);
    m->seq++; ts_begin_dg(m); return rc;
}
static inline uint8_t *ts_slot(struct tsmux *m){ return m->dg + 12 + 188 * m->ndg; }
static inline int ts_commit(struct tsmux *m){ m->ndg++; return m->ndg == TS_PER_DGRAM ? ts_flush_dg(m, 0) : 0; }

static inline int ts_psi(struct tsmux *m, int pid, const uint8_t *sec, int sn, uint8_t *cc){
    uint8_t *t = ts_slot(m); memset(t, 0xff, 188);
    t[0] = 0x47; t[1] = 0x40 | (pid >> 8); t[2] = pid & 255; t[3] = 0x10 | (*cc & 15); (*cc)++;
    t[4] = 0; memcpy(t + 5, sec, sn);
    return ts_commit(m);
}
static inline int ts_write_psi(struct tsmux *m){
    uint8_t pat[16] = { 0x00, 0xb0, 0x0d, 0x00, 0x64, 0xdb, 0x00, 0x00, 0x00, 0x01, 0xe0 | (TS_PID_PMT >> 8), TS_PID_PMT & 255 };
    uint32_t c = mpeg_crc(pat, 12); pat[12] = c >> 24; pat[13] = c >> 16; pat[14] = c >> 8; pat[15] = c;
    uint8_t pmt[21] = { 0x02, 0xb0, 0x12, 0x00, 0x01, 0xc3, 0x00, 0x00, 0xe0 | (TS_PID_VIDEO >> 8), TS_PID_VIDEO & 255,
                        0xf0, 0x00, 0x1b, 0xe0 | (TS_PID_VIDEO >> 8), TS_PID_VIDEO & 255, 0xf0, 0x00 };
    c = mpeg_crc(pmt, 17); pmt[17] = c >> 24; pmt[18] = c >> 16; pmt[19] = c >> 8; pmt[20] = c;
    int rc = ts_psi(m, 0, pat, 16, &m->cc_pat);
    return rc ? rc : ts_psi(m, TS_PID_PMT, pmt, 21, &m->cc_pmt);
}

/* One access unit (Annex-B incl. start codes) as one PES. pts90: 33-bit. */
static inline int ts_write_au(struct tsmux *m, const uint8_t *au, int n, uint64_t pts90, int idr, int psi_first){
    uint8_t pes[19]; int ph = 0;
    pes[ph++] = 0; pes[ph++] = 0; pes[ph++] = 1; pes[ph++] = 0xe0; pes[ph++] = 0; pes[ph++] = 0;
    pes[ph++] = 0x80; pes[ph++] = 0x80; pes[ph++] = 5;
    pes[ph++] = 0x20 | (((pts90 >> 30) & 7) << 1) | 1; pes[ph++] = (pts90 >> 22) & 255;
    pes[ph++] = (((pts90 >> 15) & 127) << 1) | 1; pes[ph++] = (pts90 >> 7) & 255; pes[ph++] = ((pts90 & 127) << 1) | 1;
    m->rtp_ts = m->ms ? m->ms : (uint32_t)(pts90 / 90);   /* the factory RTP clock counts milliseconds, PCR/PTS stay at 90 kHz */
    if (m->ndg == 0) ts_begin_dg(m); else m->dg[4] = m->rtp_ts >> 24, m->dg[5] = m->rtp_ts >> 16, m->dg[6] = m->rtp_ts >> 8, m->dg[7] = m->rtp_ts;
    int rc;
    if (psi_first && (rc = ts_write_psi(m))) return rc;
    int off = 0, total = ph + n, first = 1;
    while (off < total) {
        uint8_t *t = ts_slot(m); int pos = 4, room;
        t[0] = 0x47; t[1] = (first ? 0x40 : 0) | (TS_PID_VIDEO >> 8); t[2] = TS_PID_VIDEO & 255;
        int remain = total - off, af = 0;
        if (first) {
            af = 8; /* flags + PCR */
        }
        room = 184 - (af ? af + 1 - 0 : 0) ;
        if (first) {
            t[3] = 0x30 | (m->cc_vid & 15);
            t[4] = 7; t[5] = 0x50; (void)idr;                /* the factory marks every access unit as a random access point */
            uint64_t pcr = pts90;       /* factory stream: PCR == PTS */
            t[6] = pcr >> 25; t[7] = pcr >> 17; t[8] = pcr >> 9; t[9] = pcr >> 1; t[10] = ((pcr & 1) << 7) | 0x7e; t[11] = 0;
            pos = 12; room = 188 - pos;
            if (remain < room) { /* stuff via adaptation */
                int stuff = room - remain; t[4] = 7 + stuff; memmove(t + 12 + stuff, t + 12, 0);
                for (int i = 0; i < stuff; i++) t[12 + i] = 0xff;
                pos = 12 + stuff; room = remain;
            }
        } else if (remain < 184) {
            int stuff = 184 - remain;
            t[3] = 0x30 | (m->cc_vid & 15);
            t[4] = stuff - 1; if (stuff > 1) { t[5] = 0; for (int i = 6; i < 4 + stuff; i++) t[i] = 0xff; }
            pos = 4 + stuff; room = remain;
        } else { t[3] = 0x10 | (m->cc_vid & 15); pos = 4; room = 184; }
        m->cc_vid++;
        int take = room < remain ? room : remain;
        for (int i = 0; i < take; i++, off++) t[pos + i] = off < ph ? pes[off] : au[off - ph];
        if ((rc = ts_commit(m))) return rc;
        first = 0;
    }
    return ts_flush_dg(m, 1);
}
#endif
