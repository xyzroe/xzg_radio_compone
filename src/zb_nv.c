// Network state, NV erase and the raw-UART command session (include/zb_nv.h). TI ZNP + Silabs EZSP.
#include "zb_nv.h"
#include "zb_nv_int.h"
#include "zb_radio_int.h"
#include "mt.h"
#include <string.h>

#define ZB_NV_CH_FIRST 11
#define ZB_NV_CH_LAST 26

const char *zb_nv_err_str(int e)
{
    static const char *n[] = {"ok", "unsupported", "busy", "timeout", "aborted", "io", "bad_param", "no_network",
                              "radio", "confirm_required", "has_network", "verify"};
    return e <= 0 && e >= -11 ? n[-e] : "error";
}

static void prog(zb_nv_progress_t cb, void *ctx, int pct, const char *step)
{
    if (cb)
        cb(pct, step, ctx);
}

static bool all_is(const uint8_t *d, int n, uint8_t v)
{
    for (int i = 0; i < n; i++)
        if (d[i] != v)
            return false;
    return true;
}

// ---------------------------------------------------------------- TI ZNP helpers (shared with zb_ieee.c / zb_scan.c)
// legacy NV item: length, ZR_NV_ABSENT (status != 0: item not there), ZR_NV_IOERR (no / short answer)
int zr_znp_nv_read(const zb_radio_cmd_t *t, uint16_t id, uint8_t *d, int max)
{
    uint8_t q[3] = {(uint8_t)id, (uint8_t)(id >> 8), 0}, r[MT_MAX_DATA];
    int n = t->request(t->ctx, MT_SYS_OSAL_NV_READ, q, 3, r, sizeof(r), 1500);
    if (n < 1)
        return ZR_NV_IOERR;
    if (r[0])
        return ZR_NV_ABSENT;
    if (n < 2 || r[1] > n - 2 || r[1] > max)
        return ZR_NV_IOERR;
    memcpy(d, r + 2, r[1]);
    return r[1];
}

int zr_znp_nv_write(const zb_radio_cmd_t *t, uint16_t id, const uint8_t *d, int n) // whole item, chunks of 200
{
    for (int o = 0; o < n; o += 200) {
        uint8_t q[4 + 200], r[4];
        int c = n - o > 200 ? 200 : n - o;
        q[0] = (uint8_t)id, q[1] = (uint8_t)(id >> 8), q[2] = (uint8_t)o, q[3] = (uint8_t)c;
        memcpy(q + 4, d + o, c);
        if (t->request(t->ctx, MT_SYS_OSAL_NV_WRITE, q, (size_t)(4 + c), r, sizeof(r), 2000) < 1 || r[0])
            return -1;
    }
    return 0;
}

// SYS_RESET_REQ (hard) and wait for SYS_RESET_IND
int zr_znp_reset(const zb_radio_cmd_t *t)
{
    uint8_t q = 0, d[MT_MAX_DATA];
    uint16_t id;
    t->request(t->ctx, MT_SYS_RESET_REQ, &q, 1, d, sizeof(d), 0); // AREQ: no SRSP (transport returns at once)
    for (int64_t dl = zr_now_ms() + 6000; zr_now_ms() < dl;)
        if (t->next(t->ctx, &id, d, sizeof(d), 500) > 0 && id == MT_SYS_RESET_IND)
            return 0;
    return -1;
}

int zr_znp_dev_state(const zb_radio_cmd_t *t, uint8_t ieee[8])
{
    uint8_t r[32];
    int n = t->request(t->ctx, MT_UTIL_GET_DEVICE_INFO, NULL, 0, r, sizeof(r), 1500);
    if (n < 13 || r[0]) // status ieee8 short2 devType devState ...
        return -1;
    if (ieee)
        memcpy(ieee, r + 1, 8);
    return r[12];
}

// ZDO_STARTUP_FROM_APP, wait for the SRSP and device state coordinator (9)
int zr_znp_start(const zb_radio_cmd_t *t)
{
    uint8_t q[2] = {100, 0}, r[4], d[MT_MAX_DATA];
    uint16_t id;
    if (t->request(t->ctx, MT_ZDO_STARTUP_FROM_APP, q, 2, r, sizeof(r), 40000) < 1 || r[0] > 1)
        return -1;
    for (int64_t dl = zr_now_ms() + 40000; zr_now_ms() < dl;) {
        int n = t->next(t->ctx, &id, d, sizeof(d), 500);
        if (n > 0 && id == MT_ZDO_STATE_CHANGE_IND && d[0] == 9)
            return 0;
        if (n == 0 && zr_znp_dev_state(t, NULL) == 9) // the indication may have been taken by the SRSP wait
            return 0;
    }
    return -1;
}

int zr_znp_clear_reset(const zb_radio_cmd_t *t)
{
    static const uint8_t so = 0x03; // ZCD_STARTUP_CLEAR_CONFIG | ZCD_STARTUP_CLEAR_STATE
    return zr_znp_nv_write(t, ZCD_NV_STARTUP_OPTION, &so, 1) || zr_znp_reset(t) ? -1 : 0;
}

// Restorable proof: (a) an extended item (sysid APP 3, item 0x0001) can be created, written, read back, deleted;
// (b) the NIB exists and takes a rewrite of its own bytes. Z-Stack after one-by-one deletes fails (a) / (b).
int zr_znp_restorable(const zb_radio_cmd_t *t)
{
    static const uint8_t key[5] = {3, 0x01, 0x00, 0, 0}; // sysid APP, item 1, sub 0 (ZNP has no app items)
    static const uint8_t pat[4] = {0x5A, 0xA5, 0x3C, 0xC3};
    uint8_t q[16], r[MT_MAX_DATA], nib[MT_MAX_DATA];
    memcpy(q, key, 5);
    q[5] = 4, q[6] = q[7] = q[8] = 0; // create: len u32
    int n = t->request(t->ctx, MT_SYS_NV_CREATE, q, 9, r, sizeof(r), 2000);
    bool ok = n >= 1 && (r[0] == 0 || r[0] == 9);
    memcpy(q, key, 5);
    q[5] = q[6] = 0, q[7] = 4; // write: offset u16, len u8
    memcpy(q + 8, pat, 4);
    ok = ok && t->request(t->ctx, MT_SYS_NV_WRITE, q, 12, r, sizeof(r), 2000) >= 1 && r[0] == 0;
    memcpy(q, key, 5);
    q[5] = q[6] = 0, q[7] = 4;
    ok = ok && t->request(t->ctx, MT_SYS_NV_READ, q, 8, r, sizeof(r), 2000) >= 6 && r[0] == 0 && r[1] == 4 &&
         !memcmp(r + 2, pat, 4);
    // always try to remove the scratch item, success of the delete is part of the proof
    bool del = t->request(t->ctx, MT_SYS_NV_DELETE, key, 5, r, sizeof(r), 2000) >= 1 && r[0] == 0;
    if (!ok || !del)
        return -1;
    n = zr_znp_nv_read(t, ZCD_NV_NIB, nib, sizeof(nib));
    if (n < MT_NIB_MIN_LEN || zr_znp_nv_write(t, ZCD_NV_NIB, nib, n))
        return -1;
    return zr_znp_nv_read(t, ZCD_NV_NIB, r, sizeof(r)) == n && !memcmp(r, nib, n) ? 0 : -1;
}

static int znp_net_state(const zb_radio_cmd_t *t, zb_nv_net_t *o)
{
    uint8_t v[4], nib[MT_MAX_DATA], key[17];
    int st = zr_znp_dev_state(t, NULL);
    if (st < 0)
        return ZB_NV_ERR_IO;
    int so = zr_znp_nv_read(t, ZCD_NV_STARTUP_OPTION, v, 1);
    int nn = zr_znp_nv_read(t, ZCD_NV_NIB, nib, sizeof(nib));
    int kn = zr_znp_nv_read(t, ZCD_NV_NWK_ACTIVE_KEY_INFO, key, sizeof(key));
    if (so == ZR_NV_IOERR || nn == ZR_NV_IOERR || kn == ZR_NV_IOERR || so != 1)
        return ZB_NV_OK; // UNKNOWN
    if (nn >= MT_NIB_MIN_LEN) {
        o->pan = mt_le16(nib + MT_NIB_OFF_PANID);
        o->channel = nib[MT_NIB_OFF_CHANNEL];
        memcpy(o->ext, nib + MT_NIB_OFF_EXTPAN, 8);
    }
    if (st == 9) {
        o->kind = ZB_NV_NET_UP;
        return ZB_NV_OK;
    }
    if (st != 0) // joining / router / end device states: not ours to judge
        return ZB_NV_OK;
    // HOLD: a pending clear-state wipes whatever is stored on the next start -> nothing resumable
    bool key_zero = kn == ZR_NV_ABSENT || (kn > 0 && all_is(key, kn, 0));
    bool nib_empty = nn == ZR_NV_ABSENT || (nn >= MT_NIB_MIN_LEN && o->pan == 0xFFFF &&
                                            (o->channel < ZB_NV_CH_FIRST || o->channel > ZB_NV_CH_LAST));
    if (key_zero && ((v[0] & 0x02) || nib_empty))
        o->kind = ZB_NV_NET_NONE;
    else if (nn >= MT_NIB_MIN_LEN && !key_zero)
        o->kind = ZB_NV_NET_SAVED;
    return ZB_NV_OK; // anything else stays UNKNOWN
}

static int znp_erase(const zb_radio_cmd_t *t, zb_nv_level_t lv, zb_nv_progress_t cb, void *ctx)
{
    prog(cb, ctx, 5, "reset");
    if (zr_znp_clear_reset(t))
        return ZB_NV_ERR_IO;
    if (lv == ZB_NV_ERASE_FULL) {
        // the stack applies "clear state" only when it starts: one start wipes NIB / keys / tables itself
        // (no item deletes), it forms a throw-away network with fresh keys, then the clear is set again
        prog(cb, ctx, 25, "clear state");
        if (zr_znp_start(t))
            return ZB_NV_ERR_RADIO;
        prog(cb, ctx, 60, "reset");
        if (zr_znp_clear_reset(t))
            return ZB_NV_ERR_IO;
    }
    prog(cb, ctx, 80, "verify");
    zb_nv_net_t s = {0};
    if (znp_net_state(t, &s) || s.kind != ZB_NV_NET_NONE)
        return ZB_NV_ERR_VERIFY;
    if (lv == ZB_NV_ERASE_FULL && zr_znp_restorable(t))
        return ZB_NV_ERR_VERIFY;
    prog(cb, ctx, 100, "done");
    return ZB_NV_OK;
}

// ---------------------------------------------------------------- Silabs EZSP
#define EZSP_NETWORK_INIT 0x0017
#define EZSP_SET_CONFIG_VALUE 0x0053
#define EZSP_CONFIG_STACK_PROFILE 0x0C
#define EZSP_NETWORK_STATE 0x0018
#define EZSP_STACK_STATUS 0x0019
#define EZSP_LEAVE_NETWORK 0x0020
#define EZSP_GET_NETWORK_PARAMS 0x0028
#define EZSP_TOKEN_FACTORY_RESET 0x0077
#define EZSP_GET_TOKEN_INFO 0x0101

// status of an EZSP response (EmberStatus u8 before v14, sl_status_t u32 since); -1 short
int zr_ezsp_status(const zb_radio_cmd_t *t, const uint8_t *r, int n, int *width)
{
    int w = t->ezsp_ver >= 14 ? 4 : 1;
    if (width)
        *width = w;
    if (n < w)
        return -1;
    return w == 4 ? (int)(mt_le32(r) & 0x7FFFFFFF) : r[0];
}

// token interface present: getTokenInfo(0) answers with status 0 and a token info (a firmware without the library
// answers every token frame with one status byte EMBER_LIBRARY_NOT_PRESENT 0xB5)
int zr_ezsp_tokens(const zb_radio_cmd_t *t)
{
    uint8_t ix = 0, r[24];
    int w, n = t->request(t->ctx, EZSP_GET_TOKEN_INFO, &ix, 1, r, sizeof(r), 1500);
    if (n == 1 && r[0] == 0xB5)
        return ZB_NV_ERR_UNSUPPORTED; // short "library not present" answer, whatever the status width
    int st = zr_ezsp_status(t, r, n, &w);
    return st < 0 ? ZB_NV_ERR_IO : st || n < w + 8 ? ZB_NV_ERR_UNSUPPORTED : ZB_NV_OK;
}

static bool ezsp_not_joined(const zb_radio_cmd_t *t, int st) { return st == (t->ezsp_ver >= 14 ? 0x17 : 0x93); }

static int ezsp_net_state(const zb_radio_cmd_t *t, zb_nv_net_t *o)
{
    uint8_t r[64];
    int n = t->request(t->ctx, EZSP_NETWORK_STATE, NULL, 0, r, sizeof(r), 1500);
    if (n < 1)
        return ZB_NV_ERR_IO;
    bool up = r[0] == 2; // EMBER_JOINED_NETWORK
    if (!up && r[0] != 0)
        return ZB_NV_OK; // joining / leaving: UNKNOWN
    if (!up) { // nothing running: networkInit tells whether tokens hold a network (it resumes it)
        // STACK_PROFILE 2 first: without it EmberZNet 7.4.5 answers "not joined" although tokens hold a network.
        // Refused (NCP configured already) -> a "not joined" can not be trusted: UNKNOWN.
        uint8_t cq[3] = {EZSP_CONFIG_STACK_PROFILE, 2, 0}, q[2] = {0, 0};
        n = t->request(t->ctx, EZSP_SET_CONFIG_VALUE, cq, 3, r, sizeof(r), 1500);
        bool prof = zr_ezsp_status(t, r, n, NULL) == 0;
        n = t->request(t->ctx, EZSP_NETWORK_INIT, q, t->ezsp_ver >= 14 ? 2 : 0, r, sizeof(r), 3000); // v14+: bitmask
        int st = zr_ezsp_status(t, r, n, NULL);
        if (st < 0)
            return ZB_NV_ERR_IO;
        if (ezsp_not_joined(t, st) && prof) {
            o->kind = ZB_NV_NET_NONE;
            return ZB_NV_OK;
        }
        if (st)
            return ZB_NV_OK; // UNKNOWN
        uint16_t id;
        uint8_t d[16];
        for (int64_t dl = zr_now_ms() + 5000; zr_now_ms() < dl && !up;)
            up = t->next(t->ctx, &id, d, sizeof(d), 500) > 0 && id == EZSP_STACK_STATUS;
        o->kind = ZB_NV_NET_SAVED;
    }
    int w;
    n = t->request(t->ctx, EZSP_GET_NETWORK_PARAMS, NULL, 0, r, sizeof(r), 1500);
    if (zr_ezsp_status(t, r, n, &w) == 0 && n >= w + 1 + 8 + 2 + 1 + 1) { // status, nodeType, ext8, pan2, txpw, ch
        memcpy(o->ext, r + w + 1, 8);
        o->pan = mt_le16(r + w + 9);
        o->channel = r[w + 12];
        if (up && o->kind != ZB_NV_NET_SAVED)
            o->kind = ZB_NV_NET_UP;
    }
    return ZB_NV_OK;
}

static int ezsp_erase(const zb_radio_cmd_t *t, zb_nv_level_t lv, zb_nv_progress_t cb, void *ctx)
{
    uint8_t r[16];
    if (!t->ezsp_ver)
        return ZB_NV_ERR_UNSUPPORTED; // frame layout depends on the version
    if (lv == ZB_NV_ERASE_FULL) {
        prog(cb, ctx, 10, "tokens");
        int e = zr_ezsp_tokens(t);
        if (e)
            return e; // no token interface in this NCP (EMBER_LIBRARY_NOT_PRESENT) or no answer
        uint8_t q[2] = {0, 0}; // excludeOutgoingFC, excludeBootCounter
        if (t->request(t->ctx, EZSP_TOKEN_FACTORY_RESET, q, 2, r, sizeof(r), 10000) < 0)
            return ZB_NV_ERR_IO;
        prog(cb, ctx, 100, "done"); // the NCP must be reset now (session end / coordinator restart)
        return ZB_NV_OK;
    }
    prog(cb, ctx, 10, "leave");
    zb_nv_net_t s = {0};
    int e = ezsp_net_state(t, &s);
    if (e)
        return e;
    if (s.kind == ZB_NV_NET_NONE)
        return ZB_NV_OK;
    uint8_t opt = 0;
    int n = t->request(t->ctx, EZSP_LEAVE_NETWORK, &opt, t->ezsp_ver >= 14 ? 1 : 0, r, sizeof(r), 3000);
    int st = zr_ezsp_status(t, r, n, NULL);
    if (st < 0)
        return ZB_NV_ERR_IO;
    if (st)
        return ZB_NV_ERR_RADIO;
    uint16_t id;
    uint8_t d[16];
    for (int64_t dl = zr_now_ms() + 5000; zr_now_ms() < dl;)
        if (t->next(t->ctx, &id, d, sizeof(d), 500) > 0 && id == EZSP_STACK_STATUS)
            break;
    prog(cb, ctx, 100, "done");
    return ZB_NV_OK;
}

// ---------------------------------------------------------------- public
int zb_nv_net_state(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_nv_net_t *o)
{
    memset(o, 0, sizeof(*o));
    o->pan = 0xFFFF;
    if (p == ZB_RADIO_ZSTACK)
        return znp_net_state(t, o);
    if (p == ZB_RADIO_EZSP)
        return ezsp_net_state(t, o);
    return ZB_NV_ERR_UNSUPPORTED;
}

int zb_nv_erase(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_nv_level_t lv, uint32_t confirm,
                zb_nv_progress_t cb, void *ctx)
{
    if (p != ZB_RADIO_ZSTACK && p != ZB_RADIO_EZSP)
        return ZB_NV_ERR_UNSUPPORTED;
    if (lv != ZB_NV_ERASE_FULL && lv != ZB_NV_ERASE_QUICK)
        return ZB_NV_ERR_PARAM;
    if (confirm != ZB_NV_CONFIRM_ERASE)
        return ZB_NV_ERR_CONFIRM;
    return p == ZB_RADIO_ZSTACK ? znp_erase(t, lv, cb, ctx) : ezsp_erase(t, lv, cb, ctx);
}

typedef struct {
    zb_nv_level_t lv;
    zb_nv_progress_t cb;
    void *ctx;
} erase_arg_t;

static int erase_fn(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    erase_arg_t *e = a;
    return zb_nv_erase(p, t, e->lv, ZB_NV_CONFIRM_ERASE, e->cb, e->ctx);
}

static int state_fn(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a) { return zb_nv_net_state(p, t, a); }

int zb_nv_erase_uart(const zb_radio_io_t *io, zb_radio_proto_t p, zb_nv_level_t lv, uint32_t confirm,
                     zb_nv_progress_t cb, void *ctx)
{
    if (p != ZB_RADIO_ZSTACK && p != ZB_RADIO_EZSP)
        return ZB_NV_ERR_UNSUPPORTED;
    if (lv != ZB_NV_ERASE_FULL && lv != ZB_NV_ERASE_QUICK)
        return ZB_NV_ERR_PARAM;
    if (confirm != ZB_NV_CONFIRM_ERASE)
        return ZB_NV_ERR_CONFIRM;
    erase_arg_t a = {lv, cb, ctx};
    int r = zb_radio_session(io, p, erase_fn, &a);
    if (r || p != ZB_RADIO_EZSP)
        return r;
    // EZSP: the session ended with an NCP reset; a fresh session must find no network
    zb_nv_net_t s;
    r = zb_radio_session(io, p, state_fn, &s);
    return r ? r : s.kind == ZB_NV_NET_NONE ? ZB_NV_OK : ZB_NV_ERR_VERIFY;
}

int zb_radio_session(const zb_radio_io_t *io, zb_radio_proto_t p, zb_radio_session_fn_t fn, void *arg)
{
    if (p == ZB_RADIO_EZSP)
        return zr_ezsp_session(io, fn, arg);
    if (p != ZB_RADIO_ZSTACK)
        return ZB_NV_ERR_UNSUPPORTED;
    zb_radio_cmd_t t;
    zr_drain(io);
    zb_radio_znp_cmd(io, &t);
    return fn(p, &t, arg);
}
