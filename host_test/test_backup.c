// Host unit tests: open coordinator backup (include/zb_backup.h). Canned frames at the zb_radio_cmd_t level:
// a fake Z-Stack 3.x.0 (legacy + extended NV items, CC26xx aligned layout, start / reset as seen on a CC2652P7) and a
// fake EZSP v13 / v14 NCP (network params, key export, key table, form, tokens). Plus parser / writer edge cases.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mt.h"
#include "zb_backup.h"
#include "zb_nv_int.h"
#include "zb_backup_items.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

// ---------------------------------------------------------------- output / input buffers
static char out[16384];
static int outn, wfail_at = -1;
static int wr(void *c, const char *d, size_t n)
{
    if (wfail_at >= 0 && outn + (int)n > wfail_at)
        return -1;
    if (outn + n >= sizeof(out))
        return -1;
    memcpy(out + outn, d, n), outn += (int)n, out[outn] = 0;
    return 0;
}
typedef struct { const char *s; int pos, chunk; } src_t;
static int rd(void *c, char *d, size_t max)
{
    src_t *s = c;
    int left = (int)strlen(s->s) - s->pos, n = s->chunk && s->chunk < (int)max ? s->chunk : (int)max;
    if (n > left)
        n = left;
    memcpy(d, s->s + s->pos, n), s->pos += n;
    return n;
}

// ---------------------------------------------------------------- fake Z-Stack 3.x.0
#define LI 0x200
#define EXT_N 8 // entries per extended table
static struct {
    uint8_t v[LI][128];
    uint8_t len[LI];
    bool has[LI];
    uint8_t ex[8][EXT_N][24]; // item -> sub -> data
    uint8_t exlen[8];
    uint8_t ieee[8];
    uint8_t state, so;
    int writes, starts, resets, form_pan;
    bool no_ext, ignore_cfg;
    uint16_t pend;
} Z;
static const uint8_t factory[8] = {0x7F, 0xEE, 0x2E, 0x2A, 0x00, 0x4B, 0x12, 0x00};
static void zs(uint16_t id, const void *d, int n) { memcpy(Z.v[id], d, n), Z.len[id] = (uint8_t)n, Z.has[id] = true; }
static void z_nib(uint16_t pan, uint8_t ch, const uint8_t ext[8])
{
    uint8_t n[116] = {0};
    n[12] = 5;
    n[MT_NIB_OFF_CHANNEL] = ch;
    mt_put16(n + MT_NIB_OFF_PANID, pan);
    mt_put32(n + MT_NIB_OFF_CHANLIST, 1u << ch);
    memcpy(n + MT_NIB_OFF_EXTPAN, ext, 8);
    n[114] = 0;
    zs(0x21, n, 116);
}
static void z_form(uint16_t pan) // a coordinator network formed by the stack (config + NIB + keys + tables)
{
    uint8_t k[17] = {0, 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF};
    uint8_t ext[8];
    memcpy(ext, Z.ieee, 8);
    k[1] = (uint8_t)pan;
    z_nib(pan, 15, ext);
    zs(0x3A, k, 17), zs(0x3B, k, 17);
    uint8_t p2[2];
    mt_put16(p2, pan);
    zs(0x83, p2, 2);
    for (int s = 0; s < EXT_N; s++) {
        memset(Z.ex[1][s], 0xFF, 12);
        memset(Z.ex[4][s], 0, 20), memset(Z.ex[6][s], 0, 24), memset(Z.ex[7][s], 0, 12);
    }
    mt_put32(Z.ex[7][0], 0x1000), memcpy(Z.ex[7][0] + 4, ext, 8);
    uint8_t one = 1;
    zs(0x55, &one, 1);
}
static void z_init(bool net)
{
    memset(&Z, 0, sizeof(Z));
    memcpy(Z.ieee, factory, 8);
    zs(0x0001, factory, 8);
    Z.exlen[1] = 12, Z.exlen[4] = 20, Z.exlen[6] = 24, Z.exlen[7] = 12;
    uint8_t seed[16];
    for (int i = 0; i < 16; i++)
        seed[i] = (uint8_t)(0x30 + i);
    zs(0x101, seed, 16);
    uint8_t sm[2 + 4 * 6] = {0};
    for (int i = 0; i < 4; i++)
        mt_put16(sm + 2 + i * 6, 0xFFFE);
    zs(0x4C, sm, sizeof(sm));
    uint8_t z8[8] = {0}, z16[16] = {0}, b0 = 0, m4[4] = {0, 0x80, 0, 0};
    zs(0x2D, z8, 8), zs(0x47, z8, 8), zs(0x62, z16, 16), zs(0x84, m4, 4), zs(0x55, &b0, 1), zs(3, &b0, 1);
    uint8_t ff[2] = {0xFF, 0xFF};
    zs(0x83, ff, 2);
    z_nib(0xFFFF, 0, factory);
    uint8_t k0[17] = {0};
    zs(0x3A, k0, 17);
    if (net)
        z_form(0x1234), Z.state = 9;
}
static void z_push(uint16_t id) { Z.pend = id; }
static int z_req(void *c, uint16_t id, const uint8_t *p, size_t n, uint8_t *r, size_t max, int tmo)
{
    uint16_t it = n >= 2 ? (uint16_t)(p[0] | p[1] << 8) : 0;
    switch (id) {
    case MT_UTIL_GET_DEVICE_INFO:
        memset(r, 0, 14), memcpy(r + 1, Z.ieee, 8), r[11] = 7, r[12] = Z.state;
        return 14;
    case MT_SYS_OSAL_NV_READ:
        if (it >= LI || !Z.has[it])
            return r[0] = 2, r[1] = 0, 2;
        r[0] = 0, r[1] = Z.len[it], memcpy(r + 2, Z.v[it], Z.len[it]);
        return 2 + Z.len[it];
    case MT_SYS_OSAL_NV_WRITE:
        if (it >= LI || !Z.has[it] || p[2] + p[3] > Z.len[it])
            return r[0] = 1, 1;
        memcpy(Z.v[it] + p[2], p + 4, p[3]), Z.writes++;
        if (it == 3)
            Z.so = p[4];
        return r[0] = 0, 1;
    case MT_SYS_OSAL_NV_ITEM_INIT:
        if (it < LI && !Z.has[it])
            Z.has[it] = true, Z.len[it] = p[2];
        return r[0] = 0, 1;
    case 0x2132: { // SYS_NV_LENGTH
        uint16_t item = (uint16_t)(p[1] | p[2] << 8), sub = (uint16_t)(p[3] | p[4] << 8);
        uint32_t l = !Z.no_ext && item < 8 && Z.exlen[item] && sub < EXT_N ? Z.exlen[item] : 0;
        mt_put32(r, l);
        return 4;
    }
    case MT_SYS_NV_READ: case MT_SYS_NV_WRITE: {
        uint16_t item = (uint16_t)(p[1] | p[2] << 8), sub = (uint16_t)(p[3] | p[4] << 8);
        uint8_t l = p[7];
        if (Z.no_ext || item >= 8 || !Z.exlen[item] || sub >= EXT_N || l > Z.exlen[item])
            return r[0] = 2, 1;
        if (id == MT_SYS_NV_READ)
            return r[0] = 0, r[1] = l, memcpy(r + 2, Z.ex[item][sub], l), 2 + l;
        memcpy(Z.ex[item][sub], p + 8, l), Z.writes++;
        return r[0] = 0, 1;
    }
    case MT_SYS_RESET_REQ:
        Z.resets++, Z.state = 0;
        if (Z.so & 1) { // clear: config defaults, NIB default
            uint8_t ff[2] = {0xFF, 0xFF}, k0[17] = {0};
            zs(0x83, ff, 2), zs(0x3A, k0, 17), z_nib(0xFFFF, 0, factory);
            Z.so = 0, Z.v[3][0] = 0;
        }
        if (Z.has[1])
            memcpy(Z.ieee, Z.v[1], 8);
        z_push(MT_SYS_RESET_IND);
        return 0;
    case MT_ZDO_STARTUP_FROM_APP:
        Z.starts++;
        // resume when the stack is on a network and the config matches the NIB, else form from the config
        if (Z.v[0x55][0] == 1 && (Z.ignore_cfg || mt_le16(Z.v[0x83]) == mt_le16(Z.v[0x21] + MT_NIB_OFF_PANID)))
            ;
        else
            z_form(Z.form_pan ? (uint16_t)Z.form_pan : 0x5A5A);
        Z.state = 9;
        z_push(MT_ZDO_STATE_CHANGE_IND);
        return r[0] = 0, 1;
    }
    return r[0] = 0, 1;
}
static int z_next(void *c, uint16_t *id, uint8_t *d, size_t max, int tmo)
{
    if (!Z.pend)
        return 0;
    *id = Z.pend, Z.pend = 0;
    d[0] = 9;
    return 1;
}
static const zb_radio_cmd_t ZT = {z_req, z_next, NULL, 0};

// ---------------------------------------------------------------- fake EZSP
static struct {
    uint8_t ver, net; // net: 0 none, 1 saved, 2 up
    uint8_t ieee[8], ext[8], key[16], tc[16], seq, ch, upd;
    uint16_t pan;
    uint32_t fc, mask;
    bool tokens;
    uint8_t kt[12][24]; // eui[8] key[16]
    int kts;
    uint8_t restored[8], tctok[26], nm[8], nonce[4];
    bool async_up;
    int forms;
} E;
static int est(uint8_t *r, int st) // status in the version's width, returns its length
{
    if (E.ver >= 14)
        return mt_put32(r, (uint32_t)st), 4;
    return r[0] = (uint8_t)st, 1;
}
static int e_req(void *c, uint16_t id, const uint8_t *p, size_t n, uint8_t *r, size_t max, int tmo)
{
    int w;
    switch (id) {
    case 0x0018: // networkState
        return r[0] = E.net == 2 ? 2 : 0, 1;
    case 0x0053: return est(r, 0);
    case 0x0017: // networkInit
        if (!E.net)
            return est(r, E.ver >= 14 ? 0x17 : 0x93);
        E.net = 2, E.async_up = true;
        return est(r, 0);
    case 0x0020: // leaveNetwork
        E.net = 0, E.async_up = true;
        return est(r, 0);
    case 0x0028: // getNetworkParameters
        w = est(r, E.net == 2 ? 0 : 0x93);
        r[w] = 1, memcpy(r + w + 1, E.ext, 8), mt_put16(r + w + 9, E.pan), r[w + 11] = 3, r[w + 12] = E.ch;
        r[w + 13] = 0, mt_put16(r + w + 14, 0), r[w + 16] = E.upd, mt_put32(r + w + 17, E.mask);
        return w + 21;
    case 0x000B: // getMfgToken (EUI)
        return r[0] = 8, memcpy(r + 1, E.ieee, 8), 9;
    case 0x0026:
        return memcpy(r, E.ieee, 8), 8;
    case 0x0101: // getTokenInfo
        if (!E.tokens)
            return r[0] = 0xB5, 1;
        w = est(r, 0), memset(r + w, 0, 8), r[w + 6] = 8, r[w + 7] = 1;
        return w + 8;
    case 0x0102: { // getTokenData
        if (!E.tokens)
            return r[0] = 0xB5, 1;
        uint32_t k = mt_le32(p);
        const uint8_t *src = k == 0x1E124 ? E.tctok : k == 0x1E125 ? E.nm : (k & 0xFFFF) == 0xE12A ? E.restored
                           : k == 0x1E563 ? E.nonce : NULL;
        int l = k == 0x1E124 ? 26 : k == 0x1E563 ? 4 : 8;
        if (!src)
            return est(r, 1);
        w = est(r, 0), mt_put32(r + w, (uint32_t)l), memcpy(r + w + 4, src, l);
        return w + 4 + l;
    }
    case 0x0103: { // setTokenData
        if (!E.tokens)
            return r[0] = 0xB5, 1;
        uint32_t k = mt_le32(p), l = mt_le32(p + 8);
        uint8_t *dst = k == 0x1E124 ? E.tctok : k == 0x1E125 ? E.nm : (k & 0xFFFF) == 0xE12A ? E.restored
                     : k == 0x1E563 ? E.nonce : NULL;
        if (!dst)
            return est(r, 1);
        memcpy(dst, p + 12, l);
        if ((k & 0xFFFF) == 0xE12A)
            memcpy(E.ieee, p + 12, 8); // applies at the next reset; the fake takes it at once
        return est(r, 0);
    }
    case 0x0114: { // exportKey
        const uint8_t *k = p[0] == 1 ? E.key : E.tc;
        if (E.ver == 13)
            return memcpy(r, k, 16), mt_put32(r + 16, 0), 20;
        return mt_put32(r, 0), memcpy(r + 4, k, 16), 20;
    }
    case 0x0116: // getNetworkKeyInfo
        mt_put32(r, 0), r[4] = 1, r[5] = 0, r[6] = E.seq, r[7] = 0, mt_put32(r + 8, E.fc);
        return 12;
    case 0x0052: // getConfigurationValue: status in the version's width + u16
        w = est(r, 0), mt_put16(r + w, 12);
        return w + 2;
    case 0x010F: { // exportLinkKeyByIndex
        int i = p[0];
        uint8_t b[40] = {0};
        bool ok = i < E.kts;
        if (ok)
            memcpy(b, E.kt[i], 24), mt_put32(b + 26, 77), mt_put32(b + 30, 66);
        if (E.ver >= 14) { // status, context[18] (eui at 4), key, metadata (frame as captured from 8.2.2 / v18)
            memset(r, 0, 50), mt_put32(r, ok ? 0 : 0x2D), r[4] = 4;
            if (ok)
                memcpy(r + 8, E.kt[i], 8), memcpy(r + 22, E.kt[i] + 8, 16), mt_put32(r + 40, 77), mt_put32(r + 44, 66);
            return 50;
        }
        return memcpy(r, b, 36), mt_put32(r + 36, ok ? 0 : 0x0C), 40;
    }
    case 0x00B1: E.kts = 0; return est(r, 0);
    case 0x006B: return est(r, 0);
    case 0x0068: // setInitialSecurityState
        if (mt_le16(p) != 0x1B84)
            return est(r, 1);
        memcpy(E.tc, p + 2, 16), memcpy(E.key, p + 18, 16), E.seq = p[34];
        return est(r, 0);
    case 0x00AB: // setValue
        if (p[0] == 0x23) // like EmberZNet: persisted in units of 4096, rounded down; after a reset units << 12 | 1
            E.fc = (mt_le32(p + 2) >> 12) << 12 | 1;
        return est(r, 0);
    case 0x001E: // formNetwork
        memcpy(E.ext, p, 8), E.pan = mt_le16(p + 8), E.ch = p[11], E.net = 2, E.async_up = true, E.forms++;
        E.upd = 0, E.mask = 0x07FFF800; // the NCP ignores updateId / channel list for a coordinator
        memcpy(E.tctok + 2, E.ieee, 8);
        return est(r, 0);
    case 0x006A: { // getKey (< v13): status, EmberKeyStruct {bitmask u16, type, key[16], outFC, inFC, seq, eui[8]}
        memset(r, 0, 37);
        memcpy(r + 4, p[0] == 3 ? E.key : E.tc, 16), mt_put32(r + 20, E.fc), r[28] = E.seq;
        return 37;
    }
    case 0x0071: { // getKeyTableEntry (< v13)
        int i = p[0];
        if (i >= E.kts)
            return r[0] = 0x0C, 1;
        memset(r, 0, 37), memcpy(r + 4, E.kt[i] + 8, 16), mt_put32(r + 20, 77), mt_put32(r + 24, 66);
        memcpy(r + 29, E.kt[i], 8);
        return 37;
    }
    case 0x0066: // addOrUpdateKeyTableEntry (< v13): eui, linkKey, key
        memcpy(E.kt[E.kts], p, 8), memcpy(E.kt[E.kts] + 8, p + 9, 16), E.kts++;
        return r[0] = 0, 1;
    case 0x010E: // importLinkKey
        memcpy(E.kt[p[0]], p + 1, 24), E.kts = p[0] + 1 > E.kts ? p[0] + 1 : E.kts;
        return mt_put32(r, 0), 4;
    }
    return est(r, 0);
}
static int e_next(void *c, uint16_t *id, uint8_t *d, size_t max, int tmo)
{
    if (!E.async_up)
        return 0;
    // stackStatusHandler: EmberStatus NETWORK_UP 0x90 / DOWN 0x91 before v14, sl_status 0x15 / 0x16 from v14 on
    E.async_up = false, *id = 0x0019, d[0] = E.ver >= 14 ? (E.net ? 0x15 : 0x16) : (E.net ? 0x90 : 0x91);
    return 1;
}
static zb_radio_cmd_t ET = {e_req, e_next, NULL, 13};
static void e_init(uint8_t ver, bool net, bool tokens)
{
    memset(&E, 0, sizeof(E));
    E.ver = ver, ET.ezsp_ver = ver, E.tokens = tokens;
    uint8_t ie[8] = {0x4A, 0xF6, 0xEE, 0xFE, 0xFF, 0x9E, 0x9B, 0xC0};
    memcpy(E.ieee, ie, 8);
    memset(E.restored, 0xFF, 8);
    if (net) {
        E.net = 1, E.pan = 0x8202, E.ch = 20, E.upd = 4, E.mask = 1u << 20, E.seq = 1, E.fc = 123456;
        for (int i = 0; i < 8; i++)
            E.ext[i] = (uint8_t)(0xD0 + i);
        for (int i = 0; i < 16; i++)
            E.key[i] = (uint8_t)(0x10 + i), E.tc[i] = (uint8_t)(0x60 + i);
        uint8_t eui[8] = {8, 7, 6, 5, 4, 3, 2, 1};
        memcpy(E.kt[0], eui, 8);
        for (int i = 0; i < 16; i++)
            E.kt[0][8 + i] = (uint8_t)(0x90 + i);
        E.kts = 1;
    }
}

// ---------------------------------------------------------------- helpers
static bool has(const char *s) { return strstr(out, s) != NULL; }
static int restore_str(zb_radio_proto_t p, const zb_radio_cmd_t *t, const char *json, bool cross, int chunk,
                       zb_backup_info_t *i)
{
    src_t s = {json, 0, chunk};
    zb_restore_opts_t o = {.cross = cross};
    return zb_backup_restore(p, t, &o, rd, &s, ZB_BACKUP_CONFIRM_RESTORE, NULL, NULL, i);
}
static int steps;
static void pg(int pct, const char *s, void *c) { steps++; }

static const char *OCB_TI =
    "{\"metadata\":{\"format\":\"zigpy/open-coordinator-backup\",\"version\":1,\"source\":\"zigbee-herdsman@1.0\","
    "\"internal\":{\"date\":\"x\",\"znpVersion\":2,\"xzg\":{\"chip\":\"ti\",\"fw\":\"zstack3x0\"}}},"
    "\"stack_specific\":{\"zstack\":{\"tclk_seed\":\"303132333435363738393a3b3c3d3e3f\"}},"
    "\"coordinator_ieee\":\"00124b002a2eee7f\",\"pan_id\":\"9f75\",\"extended_pan_id\":\"dd00000000000001\","
    "\"nwk_update_id\":2,\"security_level\":5,\"channel\":11,\"channel_mask\":[11,15],"
    "\"network_key\":{\"key\":\"0102030405060708090a0b0c0d0e0f10\",\"sequence_number\":3,\"frame_counter\":1000},"
    "\"devices\":[{\"nwk_address\":\"1a2b\",\"ieee_address\":\"00158d0001020304\",\"is_child\":true},"
    "{\"nwk_address\":\"3c4d\",\"ieee_address\":\"00158d0005060708\",\"is_child\":true,\"link_key\":{\"key\":"
    "\"000102030405060708090a0b0c0d0e0f\",\"rx_counter\":5,\"tx_counter\":100}},"
    "{\"nwk_address\":null,\"ieee_address\":\"0017880100aabbcc\",\"is_child\":false}]}";

// ================================================================ tests
static void test_ti_backup(void)
{
    z_init(true);
    // two devices: child without key, router with a unique APS key, and one seed-derived
    uint8_t *a = Z.ex[1][0];
    a[0] = 1, mt_put16(a + 2, 0x1A2B);
    for (int i = 0; i < 8; i++)
        a[4 + i] = (uint8_t)(0x11 * (i + 1));
    a = Z.ex[1][1];
    a[0] = 2, mt_put16(a + 2, 0x3C4D);
    for (int i = 0; i < 8; i++)
        a[4 + i] = (uint8_t)(0xA0 + i);
    a = Z.ex[1][2];
    a[0] = 2, mt_put16(a + 2, 0x5E6F);
    for (int i = 0; i < 8; i++)
        a[4 + i] = (uint8_t)(0xB0 + i);
    uint8_t *sm = Z.v[0x4C];
    mt_put16(sm, 1), mt_put16(sm + 2, 1), mt_put16(sm + 4, 0), sm[6] = 1;
    for (int i = 0; i < 16; i++)
        Z.ex[6][0][i] = (uint8_t)(0xC0 + i);
    mt_put32(Z.ex[6][0] + 16, 11), mt_put32(Z.ex[6][0] + 20, 22);
    memcpy(Z.ex[4][0] + 8, Z.ex[1][2] + 4, 8), Z.ex[4][0][18] = 3, mt_put32(Z.ex[4][0], 7), mt_put32(Z.ex[4][0] + 4, 8);
    outn = 0, steps = 0;
    zb_backup_opts_t o = {.source = "XZG \"test\"", .created = 1798622820}; // 2026-12-30T09:27:00Z
    zb_backup_info_t i;
    int w0 = Z.writes;
    CHECK(zb_backup_read(ZB_RADIO_ZSTACK, &ZT, &o, wr, NULL, pg, NULL, &i) == ZB_NV_OK);
    CHECK(Z.writes == w0); // read only
    CHECK(steps > 3);
    CHECK(has("\"format\": \"zigpy/open-coordinator-backup\", \"version\": 1"));
    CHECK(has("\"source\": \"XZG test\""));
    CHECK(has("\"date\": \"2026-12-30T09:27:00Z\""));
    CHECK(has("\"chip\": \"ti\", \"fw\": \"zstack3x0\""));
    CHECK(has("\"coordinator_ieee\": \"00124b002a2eee7f\""));
    CHECK(has("\"pan_id\": \"1234\""));
    CHECK(has("\"extended_pan_id\": \"00124b002a2eee7f\""));
    CHECK(has("\"channel\": 15") && has("\"channel_mask\": [15]"));
    CHECK(has("\"key\": \"34a1a2a3a4a5a6a7a8a9aaabacadaeaf\", \"sequence_number\": 0, \"frame_counter\": 4096"));
    CHECK(has("\"tclk_seed\": \"303132333435363738393a3b3c3d3e3f\""));
    CHECK(has("{\"nwk_address\": \"1a2b\", \"ieee_address\": \"8877665544332211\", \"is_child\": true}"));
    CHECK(has("\"ieee_address\": \"a7a6a5a4a3a2a1a0\", \"is_child\": false, \"link_key\": {\"key\": "
              "\"c0c1c2c3c4c5c6c7c8c9cacbcccdcecf\", \"rx_counter\": 22, \"tx_counter\": 11}"));
    // seed-derived: seed rotated by 3 XOR ieee (LE)
    char want[33];
    for (int q = 0; q < 16; q++)
        snprintf(want + 2 * q, 3, "%02x", (0x30 + (q + 3) % 16) ^ (0xB0 + q % 8));
    CHECK(has(want));
    CHECK(i.devices == 3 && i.link_keys == 2 && i.net.pan == 0x1234 && i.net.channel == 15 && i.frame_counter == 4096);
    CHECK(!strcmp(i.family, "ti") && !strcmp(i.fw, "zstack3x0"));
    // the writer callback failing aborts
    outn = 0, wfail_at = 100;
    CHECK(zb_backup_read(ZB_RADIO_ZSTACK, &ZT, NULL, wr, NULL, NULL, NULL, NULL) == ZB_BK_ERR_WRITE);
    wfail_at = -1;
    // no network, Z-Stack 3.0.x (no extended items)
    z_init(false);
    CHECK(zb_backup_read(ZB_RADIO_ZSTACK, &ZT, NULL, wr, NULL, NULL, NULL, NULL) == ZB_NV_ERR_NO_NETWORK);
    z_init(true), Z.no_ext = true;
    CHECK(zb_backup_read(ZB_RADIO_ZSTACK, &ZT, NULL, wr, NULL, NULL, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED);
    CHECK(zb_backup_read(ZB_RADIO_ZBOSS, &ZT, NULL, wr, NULL, NULL, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED);
}

static void test_ti_restore(void)
{
    zb_backup_info_t i;
    z_init(false);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, OCB_TI, false, 7, &i) == ZB_NV_OK);
    const uint8_t *nib = Z.v[0x21];
    CHECK(mt_le16(nib + MT_NIB_OFF_PANID) == 0x9F75 && nib[MT_NIB_OFF_CHANNEL] == 11);
    CHECK(mt_le32(nib + MT_NIB_OFF_CHANLIST) == ((1u << 11) | (1u << 15)) && nib[114] == 2 && nib[12] == 5);
    CHECK(nib[MT_NIB_OFF_EXTPAN] == 0x01 && nib[MT_NIB_OFF_EXTPAN + 7] == 0xDD); // stored LE
    CHECK(Z.v[0x3A][0] == 3 && Z.v[0x3A][1] == 1 && Z.v[0x3A][16] == 0x10 && !memcmp(Z.v[0x3A], Z.v[0x3B], 17));
    CHECK(!memcmp(Z.v[0x62], Z.v[0x3A] + 1, 16) && mt_le16(Z.v[0x83]) == 0x9F75 && Z.v[0x55][0] == 1);
    CHECK(Z.v[0x2D][7] == 0xDD && Z.v[0x47][7] == 0xDD);
    CHECK(mt_le32(Z.ex[7][0]) == 3500 && Z.ex[7][0][4] == 0x01 && mt_le32(Z.ex[7][EXT_N - 1]) == 3500 &&
          Z.ex[7][EXT_N - 1][4] == 0xFF);
    // child without key: user 1; child with key (not seed-derived): user 3 + APS key + secmgr entry
    CHECK(Z.ex[1][0][0] == 1 && mt_le16(Z.ex[1][0] + 2) == 0x1A2B && Z.ex[1][0][4] == 0x04 && Z.ex[1][0][11] == 0x00);
    CHECK(Z.ex[1][1][0] == 3 && mt_le16(Z.ex[1][1] + 2) == 0x3C4D);
    CHECK(Z.ex[1][2][0] == 0xFF); // router without key skipped (herdsman)
    CHECK(Z.ex[6][0][0] == 0x00 && Z.ex[6][0][15] == 0x0F && mt_le32(Z.ex[6][0] + 16) == 2600 &&
          mt_le32(Z.ex[6][0] + 20) == 5);
    CHECK(mt_le16(Z.v[0x4C]) == 1 && mt_le16(Z.v[0x4C] + 2) == 1 && mt_le16(Z.v[0x4C] + 4) == 0 && Z.v[0x4C][6] == 1);
    CHECK(mt_le16(Z.v[0x4C] + 8) == 0xFFFE);
    CHECK(Z.so == 0 && Z.v[3][0] == 0);
    CHECK(i.devices == 3 && i.link_keys == 1 && i.frame_counter == 3500 && i.net.pan == 0x9F75);
    // the restored network survives a start (resume, no new form)
    uint8_t q[2] = {100, 0}, r[4];
    Z.form_pan = 0x7777;
    z_req(NULL, MT_ZDO_STARTUP_FROM_APP, q, 2, r, 4, 0);
    CHECK(mt_le16(Z.v[0x21] + MT_NIB_OFF_PANID) == 0x9F75);
    // seed-derived key goes to the TCLK table with its shift
    char buf[2048];
    char key[33];
    uint8_t ie[8] = {0x08, 0x07, 0x06, 0x05, 0x01, 0x8d, 0x15, 0x00}; // 00158d0105060708 LE
    for (int k = 0; k < 16; k++)
        snprintf(key + 2 * k, 3, "%02x", (0x30 + (k + 5) % 16) ^ ie[k % 8]);
    snprintf(buf, sizeof(buf),
             "{\"metadata\":{\"format\":\"zigpy/open-coordinator-backup\",\"version\":1},\"stack_specific\":{\"zstack\":"
             "{\"tclk_seed\":\"303132333435363738393a3b3c3d3e3f\"}},\"coordinator_ieee\":\"00124b002a2eee7f\","
             "\"pan_id\":\"0101\",\"extended_pan_id\":\"dd00000000000002\",\"nwk_update_id\":0,\"security_level\":5,"
             "\"channel\":25,\"network_key\":{\"key\":\"0102030405060708090a0b0c0d0e0f10\",\"sequence_number\":0,"
             "\"frame_counter\":4294967000},\"devices\":[{\"nwk_address\":\"0001\",\"ieee_address\":\"00158d0105060708\","
             "\"is_child\":false,\"link_key\":{\"key\":\"%s\",\"rx_counter\":1,\"tx_counter\":2}}]}",
             key);
    z_init(true);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, buf, false, 0, &i) == ZB_NV_OK);
    CHECK(!memcmp(Z.ex[4][0] + 8, ie, 8) && Z.ex[4][0][18] == 5 && Z.ex[4][0][16] == 2 && mt_le32(Z.ex[4][0]) == 2502);
    CHECK(Z.ex[1][0][0] == 2 && mt_le16(Z.v[0x4C]) == 0);
    CHECK(mt_le32(Z.ex[7][0]) == 0xFFFFFFFFu); // margin saturates
    CHECK(Z.v[0x21][MT_NIB_OFF_CHANNEL] == 25 && mt_le32(Z.v[0x21] + MT_NIB_OFF_CHANLIST) == 1u << 25);
    // other coordinator IEEE: NV override written, chip uses it after the reset
    z_init(false);
    char other[4096];
    snprintf(other, sizeof(other), "%s", OCB_TI);
    memcpy(strstr(other, "00124b002a2eee7f"), "00124b00aabbcc01", 16);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, other, false, 0, &i) == ZB_NV_OK);
    CHECK(Z.ieee[0] == 0x01 && Z.ieee[1] == 0xCC);
}

static void test_refusals(void)
{
    zb_backup_info_t i;
    // nothing is written for a bad file, a mismatching file or a missing confirm
    const char *bad[] = {
        "", "{", "[]", "{\"metadata\":{\"format\":\"other\",\"version\":1}}",
        "{\"metadata\":{\"format\":\"zigpy/open-coordinator-backup\",\"version\":2}}",
        "{\"metadata\":{\"format\":\"zigpy/open-coordinator-backup\",\"version\":1},\"pan_id\":\"1234\"}",
    };
    for (unsigned k = 0; k < sizeof(bad) / sizeof(bad[0]); k++) {
        z_init(true);
        int w0 = Z.writes, r0 = Z.resets;
        CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, bad[k], false, 3, &i) == ZB_BK_ERR_FORMAT);
        CHECK(Z.writes == w0 && Z.resets == r0);
    }
    // field errors: channel out of range, short key, bad hex, truncated, trailing garbage, float
    const char *subst[][2] = {{"\"channel\":11", "\"channel\":27"},
                              {"0102030405060708090a0b0c0d0e0f10", "0102030405060708090a0b0c0d0e0f"},
                              {"\"pan_id\":\"9f75\"", "\"pan_id\":\"9g75\""},
                              {"\"frame_counter\":1000", "\"frame_counter\":1000.5"},
                              {"\"frame_counter\":1000", "\"frame_counter\":4294967296"},
                              {"\"pan_id\":\"9f75\"", "\"pan_id\":\"ffff\""},
                              {"]}", "]}x"},
                              {"\"is_child\":false}]}", "\"is_child\":false}"}};
    for (unsigned k = 0; k < sizeof(subst) / sizeof(subst[0]); k++) {
        char b[4096], *p;
        snprintf(b, sizeof(b), "%s", OCB_TI);
        p = strstr(b, subst[k][0]);
        CHECK(p != NULL);
        if (!p)
            continue;
        char tail[4096];
        snprintf(tail, sizeof(tail), "%s", p + strlen(subst[k][0]));
        snprintf(p, sizeof(b) - (size_t)(p - b), "%s%s", subst[k][1], tail);
        z_init(true);
        int w0 = Z.writes;
        CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, b, false, 5, &i) == ZB_BK_ERR_FORMAT);
        CHECK(Z.writes == w0);
    }
    // chip family stamp: TI file on Silabs refused unless cross; Silabs file on TI too
    e_init(13, true, false);
    int f0 = E.forms;
    CHECK(restore_str(ZB_RADIO_EZSP, &ET, OCB_TI, false, 0, &i) == ZB_BK_ERR_MISMATCH && E.forms == f0 && E.net);
    // cross allowed, but another IEEE and no token interface: refused before anything is written
    CHECK(restore_str(ZB_RADIO_EZSP, &ET, OCB_TI, true, 0, &i) == ZB_NV_ERR_UNSUPPORTED && E.forms == f0 && E.net);
    char b[4096];
    snprintf(b, sizeof(b), "%s", OCB_TI);
    memcpy(strstr(b, "\"ti\""), "\"xx\"", 4);
    z_init(true);
    int w0 = Z.writes;
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, b, false, 0, &i) == ZB_BK_ERR_MISMATCH && Z.writes == w0);
    snprintf(b, sizeof(b), "%s", OCB_TI);
    memcpy(strstr(b, "zstack3x0"), "zstack300", 9);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, b, false, 0, &i) == ZB_BK_ERR_MISMATCH && Z.writes == w0);
    // file without stamp (Z2M / ZHA / XZG-MT): accepted
    snprintf(b, sizeof(b), "%s", OCB_TI);
    char *x = strstr(b, ",\"xzg\"");
    memmove(x, x + strlen(",\"xzg\":{\"chip\":\"ti\",\"fw\":\"zstack3x0\"}"), strlen(x) + 1 - strlen(",\"xzg\":{\"chip\":\"ti\",\"fw\":\"zstack3x0\"}"));
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, b, false, 1, &i) == ZB_NV_OK);
    // confirm word
    src_t s = {OCB_TI, 0, 0};
    CHECK(zb_backup_restore(ZB_RADIO_ZSTACK, &ZT, NULL, rd, &s, 0, NULL, NULL, NULL) == ZB_NV_ERR_CONFIRM);
    CHECK(zb_backup_restore_uart(NULL, ZB_RADIO_ZSTACK, NULL, rd, &s, 1, NULL, NULL, NULL) == ZB_NV_ERR_CONFIRM);
    // too small target table: refused before the network is touched
    char big[8192];
    int n = snprintf(big, sizeof(big), "%.*s", (int)(strstr(OCB_TI, "\"devices\":[") - OCB_TI + 11), OCB_TI);
    for (int d = 0; d < EXT_N + 1; d++)
        n += snprintf(big + n, sizeof(big) - n, "%s{\"nwk_address\":\"00%02x\",\"ieee_address\":\"00158d00000000%02x\"}",
                      d ? "," : "", d + 1, d + 1);
    snprintf(big + n, sizeof(big) - n, "]}");
    z_init(true);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, big, false, 0, &i) == ZB_BK_ERR_TOO_BIG);
    CHECK(mt_le16(Z.v[0x21] + MT_NIB_OFF_PANID) != 0x9F75); // network part not written
    CHECK(zb_backup_err_str(ZB_BK_ERR_MISMATCH)[0] == 'm' && !strcmp(zb_backup_err_str(ZB_NV_ERR_CONFIRM), "confirm_required"));
}

static void test_ezsp(void)
{
    zb_backup_info_t i;
    for (int v = 13; v <= 18; v += 5) { // v13 (EmberZNet 7.4) and v18 (8.2): the two frame families
        e_init((uint8_t)v, true, false);
        outn = 0;
        CHECK(zb_backup_read(ZB_RADIO_EZSP, &ET, NULL, wr, NULL, NULL, NULL, &i) == ZB_NV_OK);
        CHECK(has("\"chip\": \"silabs\""));
        CHECK(has(v == 13 ? "\"fw\": \"ezsp13\"" : "\"fw\": \"ezsp18\""));
        CHECK(has("\"coordinator_ieee\": \"c09b9efffeeef64a\"") && has("\"pan_id\": \"8202\""));
        CHECK(has("\"extended_pan_id\": \"d0d1d2d3d4d5d6d7\"")); // network parameters bytes as-is (XZG-MT)
        CHECK(has("\"hashed_tclk\": \"606162636465666768696a6b6c6d6e6f\""));
        CHECK(has("\"key\": \"101112131415161718191a1b1c1d1e1f\", \"sequence_number\": 1, \"frame_counter\": 123456"));
        CHECK(has("\"nwk_update_id\": 4") && has("\"channel\": 20") && has("\"channel_mask\": [20]"));
        CHECK(has("{\"nwk_address\": null, \"ieee_address\": \"0102030405060708\", \"is_child\": false, \"link_key\": "
                  "{\"key\": \"909192939495969798999a9b9c9d9e9f\", \"rx_counter\": 66, \"tx_counter\": 77}}"));
        CHECK(i.devices == 1 && i.link_keys == 1);
        // restore it on a blank NCP of the same chip
        static char file[sizeof(out)];
        memcpy(file, out, sizeof(out));
        e_init((uint8_t)v, false, true);
        CHECK(restore_str(ZB_RADIO_EZSP, &ET, file, false, 9, &i) == ZB_NV_OK);
        CHECK(E.forms == 1 && E.pan == 0x8202 && E.ch == 20 && E.ext[0] == 0xD0 && E.fc >= 125956 && E.seq == 1);
        CHECK(E.key[0] == 0x10 && E.tc[0] == 0x60 && E.kts == 1 && E.kt[0][0] == 8 && E.kt[0][8] == 0x90);
        CHECK(E.nm[6] == 4 && mt_le32(E.nm) == 1u << 20); // NETWORK_MANAGEMENT patched (token interface)
        CHECK(mt_le32(E.nonce) == (125956 + 4095) / 4096);  // NONCE_COUNTER raised (units of 4096)
        CHECK(i.frame_counter >= 125956 && i.frame_counter % 4096 == 0);
    }
    // v8 (EmberZNet 6.x): getKey / getKeyTableEntry / addOrUpdateKeyTableEntry, no token interface
    e_init(8, true, false);
    outn = 0;
    CHECK(zb_backup_read(ZB_RADIO_EZSP, &ET, NULL, wr, NULL, NULL, NULL, &i) == ZB_NV_OK);
    CHECK(has("\"fw\": \"ezsp8\"") && has("\"sequence_number\": 1, \"frame_counter\": 123456"));
    CHECK(has("\"hashed_tclk\": \"606162636465666768696a6b6c6d6e6f\""));
    CHECK(has("\"ieee_address\": \"0102030405060708\"") && has("\"rx_counter\": 66, \"tx_counter\": 77"));
    static char f8[sizeof(out)];
    memcpy(f8, out, sizeof(out));
    e_init(8, false, false);
    CHECK(restore_str(ZB_RADIO_EZSP, &ET, f8, false, 0, &i) == ZB_NV_OK);
    CHECK(E.forms == 1 && E.pan == 0x8202 && E.kts == 1 && E.kt[0][8] == 0x90 && E.fc >= 125956);
    // TI file -> Silabs with tokens, cross: IEEE via RESTORED_EUI64 + trust center EUI, random TC key
    e_init(14, false, true);
    CHECK(restore_str(ZB_RADIO_EZSP, &ET, OCB_TI, true, 0, &i) == ZB_NV_OK);
    CHECK(E.restored[0] == 0x7F && E.restored[7] == 0x00 && E.tctok[2] == 0x7F && E.ieee[0] == 0x7F);
    CHECK(E.ext[0] == 0xDD && E.kts == 1 && E.pan == 0x9F75);
    // no network
    e_init(13, false, false);
    CHECK(zb_backup_read(ZB_RADIO_EZSP, &ET, NULL, wr, NULL, NULL, NULL, NULL) == ZB_NV_ERR_NO_NETWORK);
    zb_radio_cmd_t old = ET;
    old.ezsp_ver = 0;
    CHECK(zb_backup_read(ZB_RADIO_EZSP, &old, NULL, wr, NULL, NULL, NULL, NULL) == ZB_NV_ERR_UNSUPPORTED);
}

// frame counter never goes backward on EZSP (setValue and NONCE token are persisted in units of 4096)
static void test_ezsp_fc(void)
{
    CHECK(zr_bk_fc_units(0) == 0 && zr_bk_fc_units(1) == 1 && zr_bk_fc_units(4095) == 1);
    CHECK(zr_bk_fc_units(4096) == 1 && zr_bk_fc_units(4097) == 2 && zr_bk_fc_units(502500) == 123);
    CHECK(zr_bk_fc_units(0xFFFFF000u) == 0xFFFFF && zr_bk_fc_units(0xFFFFF001u) == 0xFFFFF &&
          zr_bk_fc_units(0xFFFFFFFFu) == 0xFFFFF);
    static const uint32_t fcs[] = {0, 4095, 4096, 4097, 500000, 0xFFFFFFFFu - 2500, 0xFFFFFFFFu};
    static const uint8_t vers[] = {8, 13, 18, 19};
    for (unsigned vi = 0; vi < sizeof(vers); vi++)
        for (int tok = 0; tok < 2; tok++)
            for (unsigned k = 0; k < sizeof(fcs) / sizeof(fcs[0]); k++) {
                char b[4096], fcstr[16];
                snprintf(b, sizeof(b), "%s", OCB_TI);
                snprintf(fcstr, sizeof(fcstr), "%u", (unsigned)fcs[k]);
                char *p = strstr(b, "\"frame_counter\":1000") + 16, tail[4096];
                snprintf(tail, sizeof(tail), "%s", p + 4);
                snprintf(p, sizeof(b) - (size_t)(p - b), "%s%s", fcstr, tail);
                e_init(vers[vi], false, vers[vi] >= 13 && tok);
                memcpy(E.ieee, factory, 8); // same IEEE as the file: no token needed for the address
                zb_backup_info_t i;
                CHECK(restore_str(ZB_RADIO_EZSP, &ET, b, true, 0, &i) == ZB_NV_OK);
                uint64_t want = (uint64_t)fcs[k] + 2500 > 0xFFFFF001u ? 0xFFFFF001u : (uint64_t)fcs[k] + 2500;
                if (E.fc < want)
                    printf("  v%u tok%d fc %u -> %u (want >= %u)\n", vers[vi], tok, (unsigned)fcs[k], (unsigned)E.fc,
                           (unsigned)want);
                CHECK(E.fc >= want); // counter after the NCP reset
                if (vers[vi] >= 13 && tok)
                    CHECK(((uint64_t)mt_le32(E.nonce) << 12 | 1) >= want);
            }
}

static void test_parser_misc(void)
{
    // whitespace, unknown members, nested unknown values, escaped strings, colons in hex, keys in any order
    const char *j =
        " {\r\n \"devices\" : [ ] , \"x\":{\"a\":[1,{\"b\":null},true,false,\"s\\\"q\\u0041\"]},"
        "\"network_key\":{\"frame_counter\":0,\"sequence_number\":0,\"key\":\"01:02:03:04:05:06:07:08:09:0a:0b:0c:0d:0e:0f:10\"},"
        "\"channel\":26,\"security_level\":5,\"nwk_update_id\":255,\"extended_pan_id\":\"DD00000000000001\","
        "\"pan_id\":\"ABCD\",\"coordinator_ieee\":\"00124B002A2EEE7F\","
        "\"metadata\":{\"version\":1,\"format\":\"zigpy/open-coordinator-backup\"}}\n";
    zb_backup_info_t i;
    z_init(false);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, j, false, 1, &i) == ZB_NV_OK);
    CHECK(mt_le16(Z.v[0x21] + MT_NIB_OFF_PANID) == 0xABCD && Z.v[0x21][114] == 255 && i.devices == 0);
    // too many devices for CONFIG_XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES (200 on the host)
    static char big[64 * 1024];
    int n = snprintf(big, sizeof(big), "%.*s", (int)(strstr(OCB_TI, "\"devices\":[") - OCB_TI + 11), OCB_TI);
    for (int d = 0; d < 201; d++)
        n += snprintf(big + n, sizeof(big) - n, "%s{\"ieee_address\":\"00158d0000%06x\"}", d ? "," : "", d + 1);
    snprintf(big + n, sizeof(big) - n, "]}");
    z_init(true);
    int w0 = Z.writes;
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, big, false, 0, &i) == ZB_BK_ERR_TOO_BIG && Z.writes == w0);
    // a long string where a hex value is expected
    char b[4096];
    snprintf(b, sizeof(b), "%s", OCB_TI);
    char *p = strstr(b, "\"9f75\"");
    char tail[4096];
    snprintf(tail, sizeof(tail), "%s", p + 6);
    snprintf(p, sizeof(b) - (size_t)(p - b), "\"%0100d\"%s", 0, tail);
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, b, false, 0, &i) == ZB_BK_ERR_FORMAT);
    // deep nesting refused
    char deep[256] = "{\"x\":";
    for (int k = 0; k < 20; k++)
        strcat(deep, "[");
    CHECK(restore_str(ZB_RADIO_ZSTACK, &ZT, deep, false, 0, &i) == ZB_BK_ERR_FORMAT);
}

int main(void)
{
    test_ti_backup();
    test_ti_restore();
    test_refusals();
    test_ezsp();
    test_ezsp_fc();
    test_parser_misc();
    printf("test_backup: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
