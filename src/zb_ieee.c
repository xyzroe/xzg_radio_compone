// IEEE address read / write (include/zb_ieee.h): TI NV 0x0001, Silabs NVM3 RESTORED_EUI64 + MFG_CUSTOM_EUI_64.
#include "zb_ieee.h"
#include "zb_nv_int.h"
#include "zb_radio_int.h"
#include "mt.h"
#include <string.h>

#define ZCD_NV_EXTADDR 0x0001
#define EZSP_GET_MFG_TOKEN 0x000B
#define EZSP_SET_MFG_TOKEN 0x000C
#define EZSP_GET_EUI64 0x0026
#define EZSP_GET_TOKEN_DATA 0x0102
#define EZSP_SET_TOKEN_DATA 0x0103
#define MFG_CUSTOM_EUI_64 0x0C
static const uint32_t restored_key[2] = {0x0000E12A, 0x0001E12A}; // NCP creator, RCP NVM3 key

const char *zb_ieee_src_str(zb_ieee_src_t s)
{
    static const char *n[] = {"unknown", "factory", "nv", "ccfg", "mfg"};
    return (unsigned)s < 5 ? n[s] : "unknown";
}

static bool all_is(const uint8_t *d, int n, uint8_t v)
{
    for (int i = 0; i < n; i++)
        if (d[i] != v)
            return false;
    return true;
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8), p[2] = (uint8_t)(v >> 16), p[3] = (uint8_t)(v >> 24);
}

// ---------------------------------------------------------------- Silabs
// getTokenData(key, 0): 8 bytes into d; 0 ok, 1 token answered with an error status, -1 no answer
static int sl_token_get(const zb_radio_cmd_t *t, uint32_t key, uint8_t d[8])
{
    uint8_t q[8], r[80];
    put32(q, key), put32(q + 4, 0);
    int w, n = t->request(t->ctx, EZSP_GET_TOKEN_DATA, q, 8, r, sizeof(r), 2000);
    int st = zr_ezsp_status(t, r, n, &w);
    if (st < 0)
        return -1;
    if (st || n < w + 4 + 8 || mt_le32(r + w) != 8)
        return 1;
    memcpy(d, r + w + 4, 8);
    return 0;
}

static int sl_token_set(const zb_radio_cmd_t *t, uint32_t key, const uint8_t d[8])
{
    uint8_t q[20], r[8];
    put32(q, key), put32(q + 4, 0), put32(q + 8, 8);
    memcpy(q + 12, d, 8);
    int n = t->request(t->ctx, EZSP_SET_TOKEN_DATA, q, 20, r, sizeof(r), 3000);
    int st = zr_ezsp_status(t, r, n, NULL);
    return st < 0 ? ZB_NV_ERR_IO : st ? ZB_NV_ERR_RADIO : ZB_NV_OK;
}

static int sl_read(const zb_radio_cmd_t *t, zb_ieee_info_t *o, uint32_t *key)
{
    uint8_t r[16], q = MFG_CUSTOM_EUI_64;
    if (!t->ezsp_ver)
        return ZB_NV_ERR_UNSUPPORTED;
    if (t->request(t->ctx, EZSP_GET_EUI64, NULL, 0, r, sizeof(r), 1500) < 8)
        return ZB_NV_ERR_IO;
    memcpy(o->active, r, 8);
    *key = 0;
    for (int i = 0; i < 2 && !*key; i++)
        if (sl_token_get(t, restored_key[i], o->nv) == 0) {
            *key = restored_key[i];
            o->can_nv = true;
            o->has_nv = !all_is(o->nv, 8, 0xFF);
        }
    int n = t->request(t->ctx, EZSP_GET_MFG_TOKEN, &q, 1, r, sizeof(r), 1500);
    if (n >= 9 && r[0] == 8) { // RCP firmwares answer without data: no MFG tokens
        memcpy(o->mfg, r + 1, 8);
        o->has_mfg = o->mfg_used = !all_is(o->mfg, 8, 0xFF);
        o->can_mfg = !o->mfg_used;
    }
    o->source = o->has_nv && !memcmp(o->active, o->nv, 8)     ? ZB_IEEE_SRC_NV
                : o->has_mfg && !memcmp(o->active, o->mfg, 8) ? ZB_IEEE_SRC_MFG
                                                              : ZB_IEEE_SRC_FACTORY;
    return ZB_NV_OK;
}

// ---------------------------------------------------------------- TI
static int ti_read(const zb_radio_cmd_t *t, zb_ieee_info_t *o)
{
    if (zr_znp_dev_state(t, o->active) < 0)
        return ZB_NV_ERR_IO;
    int n = zr_znp_nv_read(t, ZCD_NV_EXTADDR, o->nv, 8);
    if (n == ZR_NV_IOERR)
        return ZB_NV_ERR_IO;
    // Z-Stack keeps 0x0001 = the address in use (it writes the CCFG / factory one there at first init), so NV alone
    // does not tell an override from the factory address: zb_ieee_ccfg_read() decides (source stays UNKNOWN here)
    o->has_nv = n == 8 && !all_is(o->nv, 8, 0xFF);
    o->can_nv = n == 8; // the item exists: a rewrite needs no create
    return ZB_NV_OK;
}

int zb_ieee_read(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_ieee_info_t *o)
{
    memset(o, 0, sizeof(*o));
    uint32_t key;
    return p == ZB_RADIO_ZSTACK ? ti_read(t, o) : p == ZB_RADIO_EZSP ? sl_read(t, o, &key) : ZB_NV_ERR_UNSUPPORTED;
}

static int net_guard(zb_radio_proto_t p, const zb_radio_cmd_t *t, unsigned flags)
{
    if (flags & ZB_IEEE_ALLOW_NETWORK)
        return ZB_NV_OK;
    zb_nv_net_t s;
    int e = zb_nv_net_state(p, t, &s);
    return e ? e : s.kind == ZB_NV_NET_NONE ? ZB_NV_OK : ZB_NV_ERR_HAS_NETWORK;
}

static int ti_apply(const zb_radio_cmd_t *t, const uint8_t want[8]) // reset, then the stack must use want
{
    uint8_t a[8];
    if (zr_znp_reset(t) || zr_znp_dev_state(t, a) < 0)
        return ZB_NV_ERR_IO;
    return !want || !memcmp(a, want, 8) ? ZB_NV_OK : ZB_NV_ERR_VERIFY;
}

int zb_ieee_write(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_ieee_method_t m, const uint8_t ieee[8],
                  const uint8_t again[8], uint32_t confirm, uint32_t confirm2, unsigned flags)
{
    if (confirm != ZB_IEEE_CONFIRM)
        return ZB_NV_ERR_CONFIRM;
    if (!ieee || all_is(ieee, 8, 0) || all_is(ieee, 8, 0xFF))
        return ZB_NV_ERR_PARAM;
    if (p == ZB_RADIO_ZSTACK) {
        if (m != ZB_IEEE_NV)
            return ZB_NV_ERR_UNSUPPORTED; // CCFG: zb_ieee_ccfg_write (BSL)
        int e = net_guard(p, t, flags);
        if (e)
            return e;
        zb_ieee_info_t o;
        if ((e = ti_read(t, &o)))
            return e;
        if (!o.can_nv)
            return ZB_NV_ERR_UNSUPPORTED;
        // a pending clear (startup option 0x02 / 0x01, left by an erase) makes Z-Stack rewrite 0x0001 from CCFG /
        // FCFG at every boot: drop it - only on a chip proven empty (zero key, default NIB: nothing to resume)
        uint8_t so;
        if (zr_znp_nv_read(t, ZCD_NV_STARTUP_OPTION, &so, 1) != 1)
            return ZB_NV_ERR_IO;
        if (so & 0x03) {
            zb_nv_net_t s;
            static const uint8_t zero = 0;
            if ((e = zb_nv_net_state(p, t, &s)))
                return e;
            if (s.kind != ZB_NV_NET_NONE)
                return ZB_NV_ERR_HAS_NETWORK;
            if (zr_znp_nv_write(t, ZCD_NV_STARTUP_OPTION, &zero, 1))
                return ZB_NV_ERR_RADIO;
        }
        if (zr_znp_nv_write(t, ZCD_NV_EXTADDR, ieee, 8))
            return ZB_NV_ERR_RADIO;
        return ti_apply(t, ieee);
    }
    if (p != ZB_RADIO_EZSP)
        return ZB_NV_ERR_UNSUPPORTED;
    if (m != ZB_IEEE_NV && m != ZB_IEEE_MFG)
        return ZB_NV_ERR_PARAM;
    if (m == ZB_IEEE_MFG && (confirm2 != ZB_IEEE_CONFIRM_PERMANENT || !again || memcmp(again, ieee, 8)))
        return ZB_NV_ERR_CONFIRM;
    int e = net_guard(p, t, flags);
    if (e)
        return e;
    zb_ieee_info_t o;
    uint32_t key;
    memset(&o, 0, sizeof(o));
    if ((e = sl_read(t, &o, &key)))
        return e;
    if (m == ZB_IEEE_NV) {
        if (!key)
            return ZB_NV_ERR_UNSUPPORTED;
        if ((e = sl_token_set(t, key, ieee)))
            return e;
        uint8_t b[8];
        return sl_token_get(t, key, b) == 0 && !memcmp(b, ieee, 8) ? ZB_NV_OK : ZB_NV_ERR_VERIFY;
    }
    if (!o.can_mfg) // already written once (or no MFG tokens): never a second write
        return ZB_NV_ERR_UNSUPPORTED;
    uint8_t q[10] = {MFG_CUSTOM_EUI_64, 8}, r[8], b[16];
    memcpy(q + 2, ieee, 8);
    int n = t->request(t->ctx, EZSP_SET_MFG_TOKEN, q, 10, r, sizeof(r), 3000);
    int st = zr_ezsp_status(t, r, n, NULL);
    if (st)
        return st < 0 ? ZB_NV_ERR_IO : ZB_NV_ERR_RADIO;
    uint8_t id = MFG_CUSTOM_EUI_64;
    n = t->request(t->ctx, EZSP_GET_MFG_TOKEN, &id, 1, b, sizeof(b), 1500);
    return n >= 9 && !memcmp(b + 1, ieee, 8) ? ZB_NV_OK : ZB_NV_ERR_VERIFY;
}

int zb_ieee_clear(zb_radio_proto_t p, const zb_radio_cmd_t *t, uint32_t confirm, unsigned flags)
{
    if (confirm != ZB_IEEE_CONFIRM)
        return ZB_NV_ERR_CONFIRM;
    int e = p == ZB_RADIO_ZSTACK || p == ZB_RADIO_EZSP ? net_guard(p, t, flags) : ZB_NV_ERR_UNSUPPORTED;
    if (e)
        return e;
    if (p == ZB_RADIO_ZSTACK) {
        // delete 0x0001: Z-Stack writes the CCFG / factory address back at the next init
        uint8_t q[4] = {(uint8_t)ZCD_NV_EXTADDR, ZCD_NV_EXTADDR >> 8, 8, 0}, r[4], a[8];
        if (t->request(t->ctx, MT_SYS_OSAL_NV_DELETE, q, 4, r, sizeof(r), 2000) < 1 || r[0])
            return ZB_NV_ERR_RADIO;
        if ((e = ti_apply(t, NULL)))
            return e;
        return zr_znp_nv_read(t, ZCD_NV_EXTADDR, a, 8) == 8 ? ZB_NV_OK : ZB_NV_ERR_VERIFY; // recreated
    }
    zb_ieee_info_t o;
    uint32_t key;
    memset(&o, 0, sizeof(o));
    if ((e = sl_read(t, &o, &key)))
        return e;
    if (!key)
        return ZB_NV_ERR_UNSUPPORTED;
    static const uint8_t ff[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    return sl_token_set(t, key, ff);
}
