// Host unit tests: NV erase, network state, IEEE read/write, TI blank-chip scan, TI CCFG IEEE.
// Fakes: Z-Stack at the zb_radio_cmd_t level (NV store, reset / start semantics as measured on a CC2652P7, optional
// "trap" = item creates that report success and create nothing), EZSP at the zb_radio_cmd_t level (v13 / v14 status
// widths, tokens, MFG token), TI ROM bootloader behind zb_radio_io_t (CCFG sector).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mt.h"
#include "zb_ieee.h"
#include "zb_nv_int.h"
#include "zb_scan.h"
#include "zb_flash_int.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

// ---------------------------------------------------------------- fake Z-Stack
#define NI 0x110
static struct {
    uint8_t v[NI][120];
    uint8_t len[NI];
    bool has[NI];
    uint8_t state, rnd;
    bool trap, ext_has, leak, read_err;
    uint16_t read_err_id;
    uint8_t ext[4];
    int writes, starts, resets, scans;
    uint16_t q[8];
    uint8_t qd[8][32], qn[8], qh, qc;
} Z;
static const uint8_t factory[8] = {0x7F, 0xEE, 0x2E, 0x2A, 0x00, 0x4B, 0x12, 0x00};

static void z_set(uint16_t id, const void *d, int n) { memcpy(Z.v[id], d, n), Z.len[id] = (uint8_t)n, Z.has[id] = true; }
static void z_fill(uint16_t id, uint8_t b, int n)
{
    uint8_t t[120];
    memset(t, b, n);
    z_set(id, t, n);
}
static void z_push(uint16_t id, const uint8_t *d, int n)
{
    int i = (Z.qh + Z.qc++) % 8;
    Z.q[i] = id, Z.qn[i] = (uint8_t)n;
    memcpy(Z.qd[i], d, n);
}
static void nib_default(void)
{
    uint8_t n[116] = {0};
    n[MT_NIB_OFF_CHANNEL] = 0;
    n[MT_NIB_OFF_PANID] = n[MT_NIB_OFF_PANID + 1] = 0xFF;
    memcpy(n + MT_NIB_OFF_EXTPAN, factory, 8);
    n[0] = Z.rnd++; // sequence byte changes
    z_set(ZCD_NV_NIB, n, 116);
}
static void nib_net(uint16_t pan, uint8_t ch)
{
    uint8_t n[116] = {0};
    n[0] = Z.rnd++;
    n[MT_NIB_OFF_CHANNEL] = ch;
    n[MT_NIB_OFF_PANID] = (uint8_t)pan, n[MT_NIB_OFF_PANID + 1] = (uint8_t)(pan >> 8);
    n[MT_NIB_OFF_EXTPAN] = 0xAB;
    z_set(ZCD_NV_NIB, n, 116);
}
static void key_set(bool zero)
{
    uint8_t k[17] = {0};
    if (!zero)
        for (int i = 1; i < 17; i++)
            k[i] = (uint8_t)(Z.rnd + i);
    z_set(0x3A, k, 17), z_set(0x3B, k, 17);
}
// a coordinator with a running network (state 9) or saved (state 0)
static void z_init(bool net, uint8_t state)
{
    memset(&Z, 0, sizeof(Z));
    z_set(0x0001, factory, 8);
    uint8_t so = 0, lt = 0;
    z_set(3, &so, 1), z_set(0x87, &lt, 1);
    z_fill(0x2D, 0x11, 8), z_fill(0x55, 0, 1), z_fill(0x62, 0x22, 16), z_fill(0x63, 0, 1), z_fill(0x82, 0, 24);
    z_fill(0x101, 0x33, 16);
    if (net) {
        nib_net(0x1234, 15), key_set(false);
        uint8_t pan[2] = {0x34, 0x12}, cl[4] = {0, 0x80, 0, 0};
        z_set(0x83, pan, 2), z_set(0x84, cl, 4);
    } else {
        nib_default(), key_set(true), z_fill(0x83, 0xFF, 2), z_fill(0x84, 0, 4);
    }
    Z.state = state;
}
static void z_reset(void)
{
    Z.resets++;
    if (Z.v[3][0] & 1) { // clear config: config items to defaults, fresh random seeds, keys zeroed
        z_fill(0x83, 0xFF, 2), z_fill(0x84, 0, 4), key_set(true);
        z_fill(0x62, Z.rnd++, 16), z_fill(0x101, Z.rnd++, 16);
        Z.v[3][0] &= (uint8_t)~1;
    }
    if (!Z.has[1] || (Z.v[3][0] & 3))
        z_set(1, factory, 8); // the stack writes the CCFG / factory address back (also at every boot with a pending clear)
    Z.state = 0;
    uint8_t ri[6] = {0, 2, 1, 2, 7, 1};
    z_push(MT_SYS_RESET_IND, ri, 6);
}
static int z_req(void *c, uint16_t id, const uint8_t *p, size_t n, uint8_t *r, size_t max, int tmo)
{
    uint16_t it = n >= 2 ? (uint16_t)(p[0] | p[1] << 8) : 0;
    if (id == MT_UTIL_GET_DEVICE_INFO) {
        memset(r, 0, 14);
        memcpy(r + 1, Z.has[1] ? Z.v[1] : factory, 8);
        r[11] = 7, r[12] = Z.state;
        return 14;
    }
    if (id == MT_SYS_OSAL_NV_READ) {
        if (Z.read_err && it == Z.read_err_id)
            return -1;
        if (it >= NI || !Z.has[it])
            return r[0] = 2, r[1] = 0, 2;
        r[0] = 0, r[1] = Z.len[it];
        memcpy(r + 2, Z.v[it], Z.len[it]);
        return 2 + Z.len[it];
    }
    if (id == MT_SYS_OSAL_NV_WRITE) {
        Z.writes++;
        if (it >= NI || !Z.has[it] || (Z.trap && it == ZCD_NV_NIB) || p[2] + p[3] > Z.len[it])
            return r[0] = 0x0A, 1;
        memcpy(Z.v[it] + p[2], p + 4, p[3]);
        return r[0] = 0, 1;
    }
    if (id == MT_SYS_OSAL_NV_DELETE) {
        Z.writes++;
        if (it < NI)
            Z.has[it] = false;
        return r[0] = 0, 1;
    }
    if (id == MT_SYS_NV_CREATE) { // sysid 3 item 1 only
        Z.writes++;
        r[0] = Z.ext_has ? 9 : 0;
        if (!Z.trap)
            Z.ext_has = true;
        return 1;
    }
    if (id == MT_SYS_NV_WRITE) {
        Z.writes++;
        if (!Z.ext_has)
            return r[0] = 0x0A, 1;
        memcpy(Z.ext, p + 8, 4);
        return r[0] = 0, 1;
    }
    if (id == MT_SYS_NV_READ) {
        if (!Z.ext_has)
            return r[0] = 0x0A, r[1] = 0, 2;
        r[0] = 0, r[1] = 4;
        memcpy(r + 2, Z.ext, 4);
        return 6;
    }
    if (id == MT_SYS_NV_DELETE) {
        Z.writes++;
        r[0] = Z.ext_has ? 0 : 0x0A;
        Z.ext_has = false;
        return 1;
    }
    if (id == MT_SYS_RESET_REQ) {
        z_reset();
        return -1; // AREQ: no SRSP
    }
    if (id == MT_ZDO_STARTUP_FROM_APP) {
        Z.starts++;
        if (Z.v[3][0] & 2) { // pending clear state: the stack wipes its state and writes a default NIB
            nib_default();
            Z.v[3][0] &= (uint8_t)~2;
        }
        key_set(false); // forms a network with a fresh key
        if (Z.leak)
            z_fill(0x87, 1, 1); // a firmware that leaves something behind
        Z.state = 9;
        uint8_t s = 9;
        z_push(MT_ZDO_STATE_CHANGE_IND, &s, 1);
        return r[0] = 0, 1;
    }
    if (id == 0x2537) { // energy scan request -> notify for the mask
        Z.scans++;
        if (Z.state != 9)
            return r[0] = 1, 1;
        uint8_t d[12 + 16] = {0, 0, 0};
        memcpy(d + 3, p + 3, 4);
        d[11] = 16;
        for (int i = 0; i < 16; i++)
            d[12 + i] = (uint8_t)(i * 10);
        z_push(0x45B8, d, sizeof(d));
        return r[0] = 0, 1;
    }
    return -1;
}
static int z_next(void *c, uint16_t *id, uint8_t *d, size_t max, int tmo)
{
    if (!Z.qc)
        return 0;
    int i = Z.qh;
    Z.qh = (Z.qh + 1) % 8, Z.qc--;
    *id = Z.q[i];
    memcpy(d, Z.qd[i], Z.qn[i]);
    return Z.qn[i];
}
static const zb_radio_cmd_t ZT = {.request = z_req, .next = z_next};

static int g_prog, g_last;
static void on_prog(int pct, const char *step, void *c) { g_prog++, g_last = pct; }
static int g_ch;
static void on_ch(uint8_t ch, int8_t dbm, uint8_t raw, void *c) { g_ch++; }

static void test_ti_erase(void)
{
    zb_nv_net_t s;
    // state reads
    z_init(true, 9);
    CHECK(zb_nv_net_state(ZB_RADIO_ZSTACK, &ZT, &s) == 0 && s.kind == ZB_NV_NET_UP && s.pan == 0x1234 && s.channel == 15);
    z_init(true, 0);
    CHECK(zb_nv_net_state(ZB_RADIO_ZSTACK, &ZT, &s) == 0 && s.kind == ZB_NV_NET_SAVED);
    Z.read_err = true, Z.read_err_id = ZCD_NV_NWK_ACTIVE_KEY_INFO;
    CHECK(zb_nv_net_state(ZB_RADIO_ZSTACK, &ZT, &s) == 0 && s.kind == ZB_NV_NET_UNKNOWN);
    CHECK(zb_nv_net_state(ZB_RADIO_ZBOSS, &ZT, &s) == ZB_NV_ERR_UNSUPPORTED);
    // guards: nothing written
    z_init(true, 9);
    CHECK(zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_FULL, 0, NULL, NULL) == ZB_NV_ERR_CONFIRM && Z.writes == 0);
    CHECK(zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, (zb_nv_level_t)7, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_ERR_PARAM);
    CHECK(zb_nv_erase(ZB_RADIO_ZBOSS, &ZT, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED);
    CHECK(Z.writes == 0);
    // full: clear + reset, one start, clear + reset, verify (restorable proof leaves no scratch item)
    g_prog = 0;
    CHECK(zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, on_prog, NULL) == ZB_NV_OK);
    CHECK(Z.starts == 1 && Z.resets == 2 && Z.state == 0 && !Z.ext_has && g_prog >= 4 && g_last == 100);
    CHECK(zb_nv_net_state(ZB_RADIO_ZSTACK, &ZT, &s) == 0 && s.kind == ZB_NV_NET_NONE && Z.v[3][0] == 2);
    CHECK(Z.v[ZCD_NV_NIB][MT_NIB_OFF_PANID] == 0xFF && Z.v[0x3A][5] == 0 && Z.has[1]); // default NIB, IEEE kept
    // quick: clear + reset only
    z_init(true, 9);
    CHECK(zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_QUICK, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_OK);
    CHECK(Z.starts == 0 && Z.resets == 1 && Z.v[3][0] == 2);
    // a chip that lost the ability to create items: reported, never "ok"
    z_init(true, 9);
    Z.trap = true;
    CHECK(zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_ERR_VERIFY);
    CHECK(zr_znp_restorable(&ZT) != 0);
}

static void test_ti_blank_scan(void)
{
    bool dirty;
    // proven blank (state after a full erase)
    z_init(true, 9);
    zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL);
    g_ch = 0, Z.starts = Z.resets = 0;
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_OK);
    CHECK(g_ch == 16 && !dirty && Z.starts == 2 && Z.resets == 2 && Z.state == 0 && Z.v[3][0] == 2);
    zb_nv_net_t s;
    CHECK(zb_nv_net_state(ZB_RADIO_ZSTACK, &ZT, &s) == 0 && s.kind == ZB_NV_NET_NONE);
    // a saved network (startup 0, key set): refused, nothing written, never started
    z_init(true, 0);
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_ERR_NO_NETWORK);
    CHECK(Z.writes == 0 && Z.starts == 0 && Z.resets == 0);
    // running network: refused (the normal scan path handles it)
    z_init(true, 9);
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_ERR_NO_NETWORK && Z.writes == 0);
    // blank but one read fails: refused, nothing written
    z_init(true, 9);
    zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL);
    Z.writes = Z.starts = 0, Z.read_err = true, Z.read_err_id = 0x0084;
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_ERR_NO_NETWORK && Z.writes == 0 && Z.starts == 0);
    // factory-style chip (no NIB, startup 0, no key): no pending clear -> refused (run a full erase first)
    z_init(false, 0);
    Z.has[ZCD_NV_NIB] = false;
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_ERR_NO_NETWORK && Z.writes == 0);
    // firmware leaves a difference behind: reported as dirty
    z_init(true, 9);
    zb_nv_erase(ZB_RADIO_ZSTACK, &ZT, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL);
    Z.leak = true;
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_ERR_RADIO && dirty);
}

static void test_ti_ieee(void)
{
    zb_ieee_info_t o;
    static const uint8_t ni[8] = {1, 2, 3, 4, 5, 6, 7, 8}, ff[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    z_init(false, 0);
    Z.v[3][0] = 2; // blank
    CHECK(zb_ieee_read(ZB_RADIO_ZSTACK, &ZT, &o) == 0 && o.can_nv && o.has_nv && !o.can_mfg && !memcmp(o.active, factory, 8));
    CHECK(o.source == ZB_IEEE_SRC_UNKNOWN);
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_NV, ni, NULL, 0, 0, 0) == ZB_NV_ERR_CONFIRM && Z.writes == 0);
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_NV, ff, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_ERR_PARAM);
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_MFG, ni, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_PERMANENT, 0) == ZB_NV_ERR_UNSUPPORTED);
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_OK);
    CHECK(zb_ieee_read(ZB_RADIO_ZSTACK, &ZT, &o) == 0 && !memcmp(o.active, ni, 8) && Z.resets == 1);
    CHECK(Z.v[3][0] == 0); // pending clear dropped on the proven-empty chip, so the override survives resets
    zb_nv_net_t s;
    CHECK(zb_nv_net_state(ZB_RADIO_ZSTACK, &ZT, &s) == 0 && s.kind == ZB_NV_NET_NONE); // zero key + default NIB
    bool dirty;
    CHECK(zr_znp_blank_scan(&ZT, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, &dirty) == ZB_SCAN_ERR_NO_NETWORK); // no pending clear
    CHECK(zb_ieee_clear(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_CONFIRM, 0) == ZB_NV_OK);
    CHECK(zb_ieee_read(ZB_RADIO_ZSTACK, &ZT, &o) == 0 && !memcmp(o.active, factory, 8));
    // network on the chip: refused unless allowed
    z_init(true, 9);
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_ERR_HAS_NETWORK && Z.writes == 0);
    CHECK(zb_ieee_clear(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_CONFIRM, 0) == ZB_NV_ERR_HAS_NETWORK && Z.writes == 0);
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, ZB_IEEE_ALLOW_NETWORK) == ZB_NV_OK);
    // CCFG is never a command-transport method
    CHECK(zb_ieee_write(ZB_RADIO_ZSTACK, &ZT, ZB_IEEE_CCFG, ni, NULL, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_CCFG, ZB_IEEE_ALLOW_NETWORK) == ZB_NV_ERR_UNSUPPORTED);
    CHECK(strcmp(zb_ieee_src_str(ZB_IEEE_SRC_CCFG), "ccfg") == 0 && strcmp(zb_nv_err_str(ZB_NV_ERR_VERIFY), "verify") == 0);
}

// ---------------------------------------------------------------- fake EZSP
static struct {
    uint8_t eui[8], tok[8], mfg[8];
    bool has_tok, has_mfg_tokens, joined, saved, tokens_iface, profile, configured;
    uint8_t init_len;
    uint32_t tok_key;
    int mfg_writes, tok_writes, leaves, factory_resets, inits;
    uint8_t leave_len;
    uint16_t q;
    bool qd;
} E;
static int st_put(const zb_radio_cmd_t *t, uint8_t *r, uint32_t st)
{
    if (t->ezsp_ver >= 14) {
        r[0] = (uint8_t)st, r[1] = (uint8_t)(st >> 8), r[2] = r[3] = 0;
        return 4;
    }
    r[0] = (uint8_t)st;
    return 1;
}
static zb_radio_cmd_t ET;
static int e_req(void *c, uint16_t id, const uint8_t *p, size_t n, uint8_t *r, size_t max, int tmo)
{
    const zb_radio_cmd_t *t = &ET;
    uint32_t nj = t->ezsp_ver >= 14 ? 0x17 : 0x93;
    switch (id) {
    case 0x0026:
        memcpy(r, E.has_tok ? E.tok : E.eui, 8);
        return 8;
    case 0x0102: { // getTokenData
        uint32_t key = mt_le32(p);
        if (!E.tokens_iface)
            return r[0] = 0xB5, 1;
        int w = st_put(t, r, key == E.tok_key ? 0 : 0x0C);
        if (key != E.tok_key)
            return w;
        r[w] = 8, r[w + 1] = r[w + 2] = r[w + 3] = 0;
        if (E.has_tok)
            memcpy(r + w + 4, E.tok, 8);
        else
            memset(r + w + 4, 0xFF, 8);
        return w + 12;
    }
    case 0x0103: {
        E.tok_writes++;
        if (!E.tokens_iface)
            return r[0] = 0xB5, 1;
        if (mt_le32(p) != E.tok_key || mt_le32(p + 8) != 8)
            return st_put(t, r, 0x0C);
        memcpy(E.tok, p + 12, 8);
        E.has_tok = memcmp(E.tok, "\xFF\xFF\xFF\xFF\xFF\xFF\xFF\xFF", 8) != 0;
        return st_put(t, r, 0);
    }
    case 0x000B:
        if (!E.has_mfg_tokens)
            return r[0] = 0, 1;
        r[0] = 8;
        memcpy(r + 1, E.mfg, 8);
        return 9;
    case 0x000C:
        E.mfg_writes++;
        memcpy(E.mfg, p + 2, 8);
        return st_put(t, r, 0);
    case 0x0018:
        return r[0] = E.joined ? 2 : 0, 1;
    case 0x0053: // setConfigurationValue
        if (E.configured)
            return st_put(t, r, 0x35); // EZSP_ERROR_INVALID_CALL: NCP already up
        if (p[0] == 0x0C && p[1] == 2)
            E.profile = true;
        return st_put(t, r, 0);
    case 0x0017:
        E.inits++, E.init_len = (uint8_t)n;
        if (!E.saved || !E.profile) // 7.4.5: "not joined" without stack profile 2 even with a stored network
            return st_put(t, r, nj);
        E.joined = true, E.q = 0x0019, E.qd = true;
        return st_put(t, r, 0);
    case 0x0028: {
        int w = st_put(t, r, E.joined ? 0 : nj);
        r[w] = 1;
        memset(r + w + 1, 0xAB, 8);
        r[w + 9] = 0x34, r[w + 10] = 0x12, r[w + 11] = 8, r[w + 12] = 20;
        return w + 13;
    }
    case 0x0020:
        E.leaves++, E.leave_len = (uint8_t)n;
        E.joined = E.saved = false, E.q = 0x0019, E.qd = true;
        return st_put(t, r, 0);
    case 0x0101: { // getTokenInfo(index): no library -> one status byte 0xB5 (as on a real EmberZNet 7.4 NCP)
        if (!E.tokens_iface)
            return r[0] = 0xB5, 1;
        int w = st_put(t, r, 0);
        memset(r + w, 0, 8);
        r[w] = 0x2A, r[w + 1] = 0xE1, r[w + 6] = 8, r[w + 7] = 1;
        return w + 8;
    }
    case 0x0077:
        E.factory_resets++;
        E.saved = E.joined = E.has_tok = false;
        return 0;
    }
    return -1;
}
static int e_next(void *c, uint16_t *id, uint8_t *d, size_t max, int tmo)
{
    if (!E.qd)
        return 0;
    E.qd = false, *id = E.q, d[0] = 0x90;
    return 1;
}
static void e_init(uint8_t ver)
{
    memset(&E, 0, sizeof(E));
    memcpy(E.eui, factory, 8), E.eui[5] = 0x0B;
    memset(E.mfg, 0xFF, 8);
    E.tok_key = 0x0000E12A, E.has_mfg_tokens = E.tokens_iface = true;
    ET = (zb_radio_cmd_t){.request = e_req, .next = e_next, .ezsp_ver = ver};
}

static void test_ezsp(void)
{
    static const uint8_t ni[8] = {1, 2, 3, 4, 5, 6, 7, 8}, other[8] = {9, 9, 9, 9, 9, 9, 9, 9};
    zb_ieee_info_t o;
    zb_nv_net_t s;
    for (uint8_t ver = 13; ver <= 14; ver++) {
        e_init(ver);
        CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == 0 && o.can_nv && !o.has_nv && o.can_mfg && !o.mfg_used);
        CHECK(o.source == ZB_IEEE_SRC_FACTORY && !memcmp(o.active, E.eui, 8));
        CHECK(zb_nv_net_state(ZB_RADIO_EZSP, &ET, &s) == 0 && s.kind == ZB_NV_NET_NONE && E.inits == 1);
        CHECK(E.profile && E.init_len == (ver >= 14 ? 2 : 0));
        e_init(ver); // stored network found only with the stack profile set first
        E.saved = true;
        CHECK(zb_nv_net_state(ZB_RADIO_EZSP, &ET, &s) == 0 && s.kind == ZB_NV_NET_SAVED && s.pan == 0x1234 && s.channel == 20);
        e_init(ver); // stack profile refused: "not joined" is not trusted
        E.configured = true;
        CHECK(zb_nv_net_state(ZB_RADIO_EZSP, &ET, &s) == 0 && s.kind == ZB_NV_NET_UNKNOWN);
        e_init(ver);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_OK);
        CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == 0 && o.has_nv && o.source == ZB_IEEE_SRC_NV);
        CHECK(zb_ieee_clear(ZB_RADIO_EZSP, &ET, ZB_IEEE_CONFIRM, 0) == ZB_NV_OK && !E.has_tok);
        // write-once: every confirm needed, address twice; never a second write
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_MFG, ni, NULL, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_PERMANENT, 0) == ZB_NV_ERR_CONFIRM);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_MFG, ni, other, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_PERMANENT, 0) == ZB_NV_ERR_CONFIRM);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_MFG, ni, ni, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_ERR_CONFIRM);
        CHECK(E.mfg_writes == 0);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_MFG, ni, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_PERMANENT, 0) == ZB_NV_OK);
        CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == 0 && o.mfg_used && !o.can_mfg && o.has_mfg);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_MFG, other, other, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_PERMANENT, 0) == ZB_NV_ERR_UNSUPPORTED);
        CHECK(E.mfg_writes == 1);
        // no token interface (EMBER_LIBRARY_NOT_PRESENT, seen on the ZB-GW03 EmberZNet 7.4.5): NV method not offered
        e_init(ver);
        E.tokens_iface = false;
        CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == 0 && !o.can_nv);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_ERR_UNSUPPORTED && E.tok_writes == 0);
        // token interface, but no RESTORED_EUI64 token in this firmware
        e_init(ver);
        E.tok_key = 0x77777777;
        CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == 0 && !o.can_nv);
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_ERR_UNSUPPORTED && E.tok_writes == 0);
        // RCP-style: no MFG tokens
        e_init(ver);
        E.has_mfg_tokens = false;
        CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == 0 && !o.can_mfg && !o.mfg_used);
        // saved network: guard
        e_init(ver);
        E.saved = true;
        CHECK(zb_ieee_write(ZB_RADIO_EZSP, &ET, ZB_IEEE_NV, ni, NULL, ZB_IEEE_CONFIRM, 0, 0) == ZB_NV_ERR_HAS_NETWORK && E.tok_writes == 0);
        // erase quick: networkInit resumes, leave (option byte from v14)
        e_init(ver);
        E.saved = true;
        CHECK(zb_nv_erase(ZB_RADIO_EZSP, &ET, ZB_NV_ERASE_QUICK, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_OK);
        CHECK(E.leaves == 1 && E.leave_len == (ver >= 14 ? 1 : 0));
        e_init(ver); // nothing stored: no leave
        CHECK(zb_nv_erase(ZB_RADIO_EZSP, &ET, ZB_NV_ERASE_QUICK, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_OK && E.leaves == 0);
        // erase full: tokenFactoryReset; without token interface unsupported
        e_init(ver);
        E.saved = true;
        CHECK(zb_nv_erase(ZB_RADIO_EZSP, &ET, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_OK && E.factory_resets == 1);
        e_init(ver);
        E.tokens_iface = false;
        CHECK(zb_nv_erase(ZB_RADIO_EZSP, &ET, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED && E.factory_resets == 0);
    }
    e_init(0); // unknown protocol version: refuse instead of guessing frame layouts
    CHECK(zb_nv_erase(ZB_RADIO_EZSP, &ET, ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED);
    CHECK(zb_ieee_read(ZB_RADIO_EZSP, &ET, &o) == ZB_NV_ERR_UNSUPPORTED);
}

// ---------------------------------------------------------------- fake TI ROM bootloader (CCFG)
#define FS (88 * 8192u)
static struct {
    uint8_t *flash; // only the last sector is modelled
    uint8_t sect_cnt;
    bool cc2538, bl_off, bad_crc, in_bsl;
    int erases, writes;
    uint32_t dl_addr, dl_left;
    uint8_t in[300], out[64];
    int inn, outn, outp;
} B;
static uint8_t *bmem(uint32_t a) { return a >= FS - 8192 && a < FS ? B.flash + (a - (FS - 8192)) : NULL; }
static void bput(const uint8_t *d, int n) { memcpy(B.out + B.outn, d, n), B.outn += n; }
static void back(void) { bput((const uint8_t[]){0x00, 0xCC}, 2); }
static void bresp(const uint8_t *d, int n)
{
    uint8_t h[2] = {(uint8_t)(n + 2), 0};
    for (int i = 0; i < n; i++)
        h[1] += d[i];
    bput(h, 2), bput(d, n);
}
static uint32_t rbe(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static int b_write(void *c, const uint8_t *d, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (B.inn == 0 && d[i] == 0x55)
            continue;
        if (B.inn == 0 && d[i] == 0x00)
            continue; // host ACK
        B.in[B.inn++] = d[i];
        if (B.inn == 1 && B.in[0] == 0xCC) { // host ACK second byte
            B.inn = 0;
            continue;
        }
        if (B.inn >= 3 && B.inn == B.in[0]) {
            uint8_t cmd = B.in[2], *p = B.in + 3, st = 0x40;
            back();
            if (cmd == 0x28) {
                uint8_t id[4] = {0, 0, B.cc2538 ? 0xB9 : 0x30, B.cc2538 ? 0x64 : 0x00};
                bresp(id, 4);
            } else if (cmd == 0x23) {
                bresp(&st, 1);
            } else if (cmd == 0x2A) {
                uint32_t a = rbe(p);
                uint8_t w[4] = {B.sect_cnt, 0, 0, 0};
                if (a == 0x500012F0)
                    memcpy(w, factory, 4);
                else if (a == 0x500012F4)
                    memcpy(w, factory + 4, 4);
                else if (bmem(a))
                    memcpy(w, bmem(a), 4);
                bresp(w, 4);
            } else if (cmd == 0x27) {
                uint32_t a = rbe(p), n2 = rbe(p + 4), crc = bmem(a) ? zb_crc32_update(0, bmem(a), n2) : 0;
                if (B.bad_crc)
                    crc ^= 1;
                uint8_t r[4] = {(uint8_t)(crc >> 24), (uint8_t)(crc >> 16), (uint8_t)(crc >> 8), (uint8_t)crc};
                bresp(r, 4);
            } else if (cmd == 0x26) {
                B.erases++;
                if (bmem(rbe(p)))
                    memset(bmem(rbe(p)), 0xFF, 8192);
            } else if (cmd == 0x21) {
                B.dl_addr = rbe(p), B.dl_left = rbe(p + 4);
            } else if (cmd == 0x24) {
                int len = B.in[0] - 3;
                B.writes++;
                for (int k = 0; k < len; k++)
                    if (bmem(B.dl_addr + k))
                        *bmem(B.dl_addr + k) &= p[k];
                B.dl_addr += len;
            }
            B.inn = 0;
        }
    }
    return (int)n;
}
static int b_read(void *c, uint8_t *d, size_t max, int tmo)
{
    if (B.outp == 0 && B.outn == 0 && B.inn == 0 && B.in_bsl == false) {
    }
    if (B.outp >= B.outn) {
        B.outp = B.outn = 0;
        return 0;
    }
    int n = B.outn - B.outp < (int)max ? B.outn - B.outp : (int)max;
    memcpy(d, B.out + B.outp, n);
    B.outp += n;
    if (B.outp >= B.outn)
        B.outp = B.outn = 0;
    return n;
}
static bool b_line(void *c, zb_radio_line_t l, int s) { return true; }
static int bsync_write(void *c, const uint8_t *d, size_t n)
{
    if (n == 2 && d[0] == 0x55 && d[1] == 0x55) {
        back();
        return 2;
    }
    return b_write(c, d, n);
}
static void b_init(void)
{
    free(B.flash);
    memset(&B, 0, sizeof(B));
    B.flash = malloc(8192);
    for (int i = 0; i < 8192; i++)
        B.flash[i] = (uint8_t)(i * 7);
    uint8_t *ccfg = B.flash + 8192 - 88;
    memset(ccfg + 0x20, 0xFF, 8);                                  // secondary IEEE not set
    ccfg[0x30] = 0xC5, ccfg[0x31] = 0x0F, ccfg[0x32] = 0, ccfg[0x33] = 0xC5; // BL_CONFIG enabled
    B.sect_cnt = 88;
}
static void b_noop_delay(void *c, int ms) {}
static const zb_radio_io_t BIO = {.write = bsync_write, .read = b_read, .line = b_line, .delay_ms = b_noop_delay};

static void test_ccfg(void)
{
    uint8_t f[8], c[8], snap[8192];
    static const uint8_t ni[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    b_init();
    CHECK(zb_ieee_ccfg_read(&BIO, f, c) == ZB_NV_OK && !memcmp(f, factory, 8) && c[0] == 0xFF && c[7] == 0xFF);
    // guards: no erase without both confirms
    CHECK(zb_ieee_ccfg_write(&BIO, ni, ZB_IEEE_CONFIRM, 0, NULL, NULL) == ZB_NV_ERR_CONFIRM && B.erases == 0);
    CHECK(zb_ieee_ccfg_write(&BIO, ni, 0, ZB_IEEE_CONFIRM_CCFG, NULL, NULL) == ZB_NV_ERR_CONFIRM && B.erases == 0);
    memcpy(snap, B.flash, 8192);
    g_prog = 0;
    CHECK(zb_ieee_ccfg_write(&BIO, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_CCFG, on_prog, NULL) == ZB_NV_OK);
    CHECK(B.erases == 1 && g_last == 100 && !memcmp(B.flash + 8192 - 88 + 0x20, ni, 8));
    CHECK(!memcmp(B.flash, snap, 8192 - 88 + 0x20) && !memcmp(B.flash + 8192 - 88 + 0x28, snap + 8192 - 88 + 0x28, 88 - 0x28)); // rest untouched
    CHECK(zb_ieee_ccfg_read(&BIO, f, c) == ZB_NV_OK && !memcmp(c, ni, 8));
    CHECK(zb_ieee_ccfg_write(&BIO, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_CCFG, NULL, NULL) == ZB_NV_OK && B.erases == 1); // same: no erase
    // refusals before any erase
    b_init();
    B.flash[8192 - 88 + 0x33] = 0x00; // bootloader disabled in CCFG
    CHECK(zb_ieee_ccfg_write(&BIO, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_CCFG, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED && B.erases == 0);
    b_init();
    B.bad_crc = true; // the read copy does not match the chip
    CHECK(zb_ieee_ccfg_write(&BIO, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_CCFG, NULL, NULL) == ZB_NV_ERR_IO && B.erases == 0);
    b_init();
    B.sect_cnt = 128; // unknown layout (CC26x4 / other)
    CHECK(zb_ieee_ccfg_write(&BIO, ni, ZB_IEEE_CONFIRM, ZB_IEEE_CONFIRM_CCFG, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED && B.erases == 0);
    b_init();
    B.cc2538 = true;
    CHECK(zb_ieee_ccfg_read(&BIO, f, c) == ZB_NV_ERR_UNSUPPORTED);
    free(B.flash);
    B.flash = NULL;
}

int main(void)
{
    test_ti_erase();
    test_ti_blank_scan();
    test_ti_ieee();
    test_ezsp();
    test_ccfg();
    printf("test_nv_ieee: %d/%d checks passed\n", checks - fails, checks);
    return fails != 0;
}
