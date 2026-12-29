// Radio channel energy scan (include/zb_scan.h): limits, per-chip scan over a command transport, Z-Stack UART transport.
#include "zb_scan.h"
#include "zb_radio_int.h"
#include "mt.h"
#include "zb_nv_int.h"
#include <string.h>

#define EZSP_START_SCAN 0x001A
#define EZSP_SCAN_COMPLETE 0x001C
#define EZSP_STOP_SCAN 0x001D
#define EZSP_ENERGY_RESULT 0x0048
#define ZNP_NWK_UPDATE_REQ 0x2537    // ZDO_MGMT_NWK_UPDATE_REQ (TI MT id)
#define ZNP_NWK_UPDATE_NOTIFY 0x45B8 // ZDO_MGMT_NWK_UPDATE_NOTIFY
#define ZNP_MSG_CB_INCOMING 0x45FF   // ZDO_MSG_CB_INCOMING (when the host registered cluster 0x8038)
#define ZNP_DEV_ZB_COORD 9

static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8), p[2] = (uint8_t)(v >> 16), p[3] = (uint8_t)(v >> 24); }

int zb_scan_channels(uint32_t mask)
{
    int n = 0;
    for (int c = ZB_SCAN_CH_FIRST; c <= ZB_SCAN_CH_LAST; c++)
        n += (mask >> c) & 1;
    return n;
}

zb_scan_limits_t zb_scan_limits(zb_radio_proto_t p)
{
    if (p == ZB_RADIO_EZSP)
        return (zb_scan_limits_t){.dur_max = 14, .dur_default = 3, .supported = true};
    if (p == ZB_RADIO_ZSTACK)
        return (zb_scan_limits_t){.dur_max = 5, .dur_default = 3, .relative = true, .supported = true};
    return (zb_scan_limits_t){0};
}

int zb_scan_check(zb_radio_proto_t p, uint32_t mask, uint8_t dur)
{
    zb_scan_limits_t l = zb_scan_limits(p);
    if (!l.supported)
        return ZB_SCAN_ERR_UNSUPPORTED;
    return !mask || (mask & ~ZB_SCAN_MASK_ALL) || dur > l.dur_max ? ZB_SCAN_ERR_PARAM : ZB_SCAN_OK;
}

int8_t zb_scan_relative_to_dbm(uint8_t raw) { return (int8_t)(-100 + (raw * 80 + 127) / 255); }

// ED scan of one channel: 15.36 ms * (2^dur + 1); twice that + slack, max 300 s
int zb_scan_timeout_ms(zb_radio_proto_t p, uint32_t mask, uint8_t dur)
{
    long t = zb_scan_channels(mask) * ((1L << (dur > 14 ? 14 : dur)) + 1) * 1536 / 100;
    t = 2 * t + (p == ZB_RADIO_ZSTACK ? 15000 : 10000);
    return (int)(t > 300000 ? 300000 : t);
}

const char *zb_scan_err_str(int e)
{
    static const char *n[] = {"ok", "unsupported", "busy", "timeout", "aborted", "io", "bad_param", "no_network", "radio"};
    return e <= 0 && e >= -8 ? n[-e] : "error";
}

// ZDO_MGMT_NWK_UPDATE_NOTIFY body: src2 status scanned4 totalTx2 txFail2 n energy[n] (energy per set bit of scanned)
static int znp_notify(const uint8_t *d, int n, zb_scan_cb_t cb, void *ctx)
{
    if (n < 12)
        return ZB_SCAN_ERR_IO;
    if (d[2])
        return ZB_SCAN_ERR_RADIO;
    uint32_t scanned = mt_le32(d + 3);
    int cnt = d[11], i = 0;
    if (n < 12 + cnt)
        return ZB_SCAN_ERR_IO;
    for (int ch = 0; ch < 32 && i < cnt; ch++) {
        if (!((scanned >> ch) & 1))
            continue;
        uint8_t raw = d[12 + i++];
        if (ch >= ZB_SCAN_CH_FIRST && ch <= ZB_SCAN_CH_LAST && cb)
            cb((uint8_t)ch, zb_scan_relative_to_dbm(raw), raw, ctx);
    }
    return ZB_SCAN_OK;
}

// a notify answering our request: complete, scanned channels == the requested mask (a late one of a previous pass differs
// only by chance of the same mask: harmless, same kind of data)
static bool ours(const uint8_t *d, int n, uint32_t mask) { return n >= 12 && n >= 12 + d[11] && mt_le32(d + 3) == mask; }

int zb_scan_cmd(zb_radio_proto_t p, const zb_radio_cmd_t *t, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx,
                int timeout_ms, volatile bool *abort)
{
    int r = zb_scan_check(p, mask, dur);
    if (r)
        return r;
    if (timeout_ms <= 0)
        timeout_ms = zb_scan_timeout_ms(p, mask, dur);
    uint8_t q[11] = {0}, rsp[8], d[64];
    int qn;
    if (p == ZB_RADIO_EZSP) {
        q[0] = 0x00; // ENERGY_SCAN
        put32(q + 1, mask);
        q[5] = dur;
        qn = 6;
    } else {
        q[2] = 0x02; // dst 0x0000 (own NWK), addr mode 16 bit
        put32(q + 3, mask);
        q[7] = dur;  // 0..5 = ED scan only (0xFE/0xFF would change the channel)
        q[8] = 1;    // scanCount
        qn = 11;
    }
    int n = t->request(t->ctx, p == ZB_RADIO_EZSP ? EZSP_START_SCAN : ZNP_NWK_UPDATE_REQ, q, (size_t)qn, rsp, sizeof(rsp), 3000);
    if (n < 1)
        return ZB_SCAN_ERR_IO;
    if (rsp[0]) // EmberStatus / sl_status_t low byte / ZNP status
        return ZB_SCAN_ERR_RADIO;
    int64_t dl = zr_now_ms() + timeout_ms;
    for (r = ZB_SCAN_ERR_TIMEOUT;;) {
        int left = (int)(dl - zr_now_ms());
        if (left <= 0)
            break;
        uint16_t id;
        n = t->next(t->ctx, &id, d, sizeof(d), left < 100 ? left : 100);
        if (n < 0) {
            r = ZB_SCAN_ERR_IO;
            break;
        }
        if (n == 0 && abort && *abort) { // results already received still count
            r = ZB_SCAN_ERR_ABORTED;
            break;
        }
        if (p == ZB_RADIO_EZSP && id == EZSP_ENERGY_RESULT && n >= 2) {
            if (d[0] >= ZB_SCAN_CH_FIRST && d[0] <= ZB_SCAN_CH_LAST && cb)
                cb(d[0], (int8_t)d[1], 0, ctx);
        } else if (p == ZB_RADIO_EZSP && id == EZSP_SCAN_COMPLETE && n >= 2) {
            return d[1] ? ZB_SCAN_ERR_RADIO : ZB_SCAN_OK;
        } else if (p == ZB_RADIO_ZSTACK && id == ZNP_NWK_UPDATE_NOTIFY && ours(d, n, mask)) {
            return znp_notify(d, n, cb, ctx);
        } else if (p == ZB_RADIO_ZSTACK && id == ZNP_MSG_CB_INCOMING && n >= 19 && mt_le16(d + 3) == 0x8038) {
            // src2 bcast cluster2 sec seq macDst2 | [tsn] payload -> notify layout src2 + payload (with / without the ZDO tsn)
            for (int o = 7; o <= 8; o++) {
                d[o] = d[0], d[o + 1] = d[1];
                if (ours(d + o, n - o, mask))
                    return znp_notify(d + o, n - o, cb, ctx);
            }
        } // anything else (stale / foreign notify, other frames): ignored
    }
    if (p == ZB_RADIO_EZSP) // Z-Stack has no stop: its notify is dropped later
        t->request(t->ctx, EZSP_STOP_SCAN, NULL, 0, rsp, sizeof(rsp), 1000);
    return r;
}

// ---------------------------------------------------------------- Z-Stack over a raw UART
static int znp_req(void *c, uint16_t id, const uint8_t *pl, size_t n, uint8_t *rsp, size_t max, int tmo)
{
    return zb_radio_znp_request((const zb_radio_io_t *)c, (uint8_t)(id >> 8), (uint8_t)id, pl, (uint8_t)n, rsp, max, tmo);
}

static int znp_frame(const zb_radio_io_t *io, uint16_t *id, uint8_t *d, size_t max, int tmo, bool any);
static int znp_next(void *c, uint16_t *id, uint8_t *d, size_t max, int tmo) // next AREQ
{
    return znp_frame((const zb_radio_io_t *)c, id, d, max, tmo, false);
}

// next frame (any: SRSP too, else AREQ only); payload length, 0 = timeout
static int znp_frame(const zb_radio_io_t *io, uint16_t *id, uint8_t *d, size_t max, int tmo, bool any)
{
    uint8_t f[MT_MAX_DATA + 5];
    int len = 0;
    for (int64_t dl = zr_now_ms() + tmo;;) {
        int b = zr_rd(io, dl);
        if (b < 0)
            return 0;
        if (len == 0 && b != MT_SOF)
            continue;
        f[len++] = (uint8_t)b;
        if (len >= 5 && len == f[1] + 5) {
            if (mt_fcs(f + 1, len - 2) == f[len - 1] && (any || (f[2] & 0xE0) == MT_TYPE_AREQ)) {
                int n = len - 5 > (int)max ? (int)max : len - 5;
                memcpy(d, f + 4, n);
                *id = (uint16_t)(f[2] << 8 | f[3]);
                return n;
            }
            len = 0;
        } else if (len >= (int)sizeof(f)) {
            len = 0;
        }
    }
}

void zb_radio_znp_cmd(const zb_radio_io_t *io, zb_radio_cmd_t *out)
{
    *out = (zb_radio_cmd_t){.request = znp_req, .next = znp_next, .ctx = (void *)io};
}

bool zb_radio_led(zb_radio_proto_t p, const zb_radio_cmd_t *t, uint8_t led, bool on)
{
    uint8_t q[2] = {led, on ? 1 : 0}, r[4];
    return p == ZB_RADIO_ZSTACK && t->request(t->ctx, 0x270A, q, 2, r, sizeof(r), 1000) >= 1 && r[0] == 0;
}

// NV item into d (SYS_OSAL_NV_READ, offset 0); length or -1 (read error / missing item)
static int nv_read(const zb_radio_io_t *io, uint16_t id, uint8_t *d, int max)
{
    uint8_t q[3] = {(uint8_t)id, (uint8_t)(id >> 8), 0}, r[MT_MAX_DATA];
    int n = zb_radio_znp_request(io, 0x21, 0x08, q, 3, r, sizeof(r), 1000);
    if (n < 2 || r[0] || r[1] > n - 2 || r[1] > max)
        return -1;
    memcpy(d, r + 2, r[1]);
    return r[1];
}

// fail closed: true only when every read succeeds and NV holds one consistent coordinator network; *pan = its PAN ID
static bool znp_saved_network(const zb_radio_io_t *io, uint16_t *pan)
{
    uint8_t nib[MT_MAX_DATA], v[16], ext[8], key[16];
    if (nv_read(io, ZCD_NV_LOGICAL_TYPE, v, 1) != 1 || v[0] != 0)    // coordinator
        return false;
    if (nv_read(io, ZCD_NV_STARTUP_OPTION, v, 1) != 1 || v[0] != 0)  // a start would clear state / config otherwise
        return false;
    if (nv_read(io, ZCD_NV_PANID, v, 2) != 2 || nv_read(io, ZCD_NV_EXTENDED_PAN_ID, ext, 8) != 8)
        return false;
    if (nv_read(io, ZCD_NV_PRECFGKEY, key, 16) != 16)
        return false;
    int n = nv_read(io, ZCD_NV_NIB, nib, sizeof(nib));
    if (n < MT_NIB_MIN_LEN)
        return false;
    *pan = mt_le16(nib + MT_NIB_OFF_PANID);
    uint8_t ch = nib[MT_NIB_OFF_CHANNEL];
    static const uint8_t none[8] = {0}, ff[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    return ch >= ZB_SCAN_CH_FIRST && ch <= ZB_SCAN_CH_LAST && *pan != 0xFFFF && *pan == mt_le16(v) &&
           !memcmp(nib + MT_NIB_OFF_EXTPAN, ext, 8) && memcmp(ext, none, 8) && memcmp(ext, ff, 8);
}

// ZDO_STARTUP_FROM_APP; its SRSP may come only when the start is done (herdsman allows 40 s): wait for both the SRSP
// (status 0 restored / 1 new network: never, NV was checked) and ZDO_STATE_CHANGE_IND coordinator (9)
static bool znp_resume(const zb_radio_io_t *io)
{
    uint8_t q[2] = {100, 0}, f[8], d[MT_MAX_DATA];
    size_t fl = mt_encode(0x2540, q, 2, f, sizeof(f));
    if (!fl || io->write(io->ctx, f, fl) < 0)
        return false;
    bool rsp = false, up = false;
    uint16_t id;
    for (int64_t dl = zr_now_ms() + 40000; zr_now_ms() < dl && !(rsp && up);) {
        int n = znp_frame(io, &id, d, sizeof(d), 500, true);
        if (n > 0 && id == 0x6540) {
            if (d[0] > 1)
                return false;
            rsp = true;
        } else if (n > 0 && id == 0x45C0 && d[0] == ZNP_DEV_ZB_COORD) {
            up = true;
        }
    }
    return rsp && up;
}

// Blank chip snapshot: hash + length of the items a temporary network could leave behind. Not compared: PRECFGKEY
// 0x0062 and the TCLK seed 0x0101 (every config clear writes fresh random keys) and the NIB sequence byte 0.
static const uint16_t blank_items[] = {0x0001, 0x0003, 0x0021, 0x002D, 0x003A, 0x003B, 0x0055, 0x0063, 0x0082, 0x0083, 0x0084, 0x0087};
#define BLANK_N (sizeof(blank_items) / sizeof(blank_items[0]))
static uint32_t fnv(const uint8_t *d, int n)
{
    uint32_t h = 2166136261u;
    while (n-- > 0)
        h = (h ^ *d++) * 16777619u;
    return h;
}

static bool blank_snap(const zb_radio_cmd_t *t, uint32_t *crc)
{
    uint8_t d[MT_MAX_DATA];
    for (size_t i = 0; i < BLANK_N; i++) {
        int n = zr_znp_nv_read(t, blank_items[i], d, sizeof(d));
        if (n == ZR_NV_IOERR)
            return false;
        int o = blank_items[i] == ZCD_NV_NIB && n > 0; // skip nwkSequenceNum
        crc[i] = n < 0 ? 0xFFFFFFFFu : (uint32_t)n << 24 ^ fnv(d + o, n - o);
    }
    return true;
}

// fail closed: proven blank (no network, clear-state pending, every read ok) or nothing is written
// returns ZB_SCAN_*; ZB_SCAN_ERR_RADIO + *dirty when the chip did not come back to the state before
int zr_znp_blank_scan(const zb_radio_cmd_t *tp, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx, int timeout_ms,
                      volatile bool *abort, bool *dirty)
{
    const zb_radio_cmd_t t = *tp;
    zb_nv_net_t s;
    *dirty = false;
    uint8_t so;
    uint32_t before[BLANK_N], after[BLANK_N];
    if (zb_nv_net_state(ZB_RADIO_ZSTACK, &t, &s) || s.kind != ZB_NV_NET_NONE ||
        zr_znp_nv_read(&t, ZCD_NV_STARTUP_OPTION, &so, 1) != 1 || !(so & 0x02) || !blank_snap(&t, before))
        return ZB_SCAN_ERR_NO_NETWORK;
    int r = zr_znp_start(&t) ? ZB_SCAN_ERR_RADIO : zb_scan_cmd(ZB_RADIO_ZSTACK, &t, mask, dur, cb, ctx, timeout_ms, abort);
    // cleanup = the full erase cycle: clear + reset, one start (the stack applies the pending clear-state and writes
    // a default NIB), clear + reset again; then everything compared must equal the state before
    if (zr_znp_clear_reset(&t) || zr_znp_start(&t) || zr_znp_clear_reset(&t) || zb_nv_net_state(ZB_RADIO_ZSTACK, &t, &s) || s.kind != ZB_NV_NET_NONE ||
        !blank_snap(&t, after) || memcmp(before, after, sizeof(before))) {
        *dirty = true;
        return ZB_SCAN_ERR_RADIO;
    }
    return r;
}

static int znp_blank_scan(const zb_radio_io_t *io, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx,
                          int timeout_ms, volatile bool *abort)
{
    zb_radio_cmd_t t;
    bool dirty;
    zb_radio_znp_cmd(io, &t);
    zr_log(io, "scan: blank chip check, temporary network only if proven blank");
    int r = zr_znp_blank_scan(&t, mask, dur, cb, ctx, timeout_ms, abort, &dirty);
    if (dirty)
        zr_log(io, "scan: chip NOT back to blank");
    return r;
}

int zb_scan_uart(const zb_radio_io_t *io, zb_radio_proto_t p, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx,
                 int timeout_ms, volatile bool *abort, unsigned flags)
{
    int r = zb_scan_check(p, mask, dur);
    if (r)
        return r;
    if (p == ZB_RADIO_EZSP)
        return zr_ezsp_scan(io, mask, dur, cb, ctx, timeout_ms, abort);
    uint8_t ieee[8], st = 0;
    zr_drain(io);
    if (!zb_radio_znp_ieee(io, ieee, &st))
        return ZB_SCAN_ERR_IO;
    zr_log(io, "scan: ZNP device state %u", st);
    bool resumed = false;
    if (st != ZNP_DEV_ZB_COORD) {
        uint16_t pan = 0, pan2;
        if (st == 0 && (flags & ZB_SCAN_BLANK) && !znp_saved_network(io, &pan))
            return znp_blank_scan(io, mask, dur, cb, ctx, timeout_ms, abort);
        if (st != 0 || !(flags & ZB_SCAN_RESUME) || !znp_saved_network(io, &pan))
            return ZB_SCAN_ERR_NO_NETWORK;
        zr_log(io, "scan: resuming saved network %04x", pan);
        resumed = true;
        uint8_t nib[MT_MAX_DATA];
        if (!znp_resume(io) || nv_read(io, ZCD_NV_NIB, nib, sizeof(nib)) < MT_NIB_MIN_LEN ||
            (pan2 = mt_le16(nib + MT_NIB_OFF_PANID)) != pan)
            r = ZB_SCAN_ERR_RADIO;
    }
    if (!r) {
        zb_radio_cmd_t t;
        zb_radio_znp_cmd(io, &t);
        r = zb_scan_cmd(p, &t, mask, dur, cb, ctx, timeout_ms, abort);
    }
    if (resumed) { // back to HOLD as found: soft reset (no NV change), wait for SYS_RESET_IND
        static const uint8_t soft = 1;
        uint8_t f[8], d[MT_MAX_DATA];
        uint16_t id;
        size_t fl = mt_encode(0x4100, &soft, 1, f, sizeof(f));
        io->write(io->ctx, f, fl);
        for (int64_t dl = zr_now_ms() + 5000; zr_now_ms() < dl;)
            if (znp_next((void *)io, &id, d, sizeof(d), 500) > 0 && id == 0x4180)
                break;
    }
    return r;
}
