// Host unit tests: energy scan (src/zb_scan.c, zr_ezsp_scan): limits, per-chip scan over zb_radio_cmd_t, and
// zb_scan_uart() against a fake EZSP NCP (ASH) and a fake Z-Stack (MT) behind zb_radio_io_t.
#include <stdio.h>
#include <string.h>
#include "mt.h"
#include "zb_ash_codec.h"
#include "zb_scan.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static int8_t g_dbm[27];
static uint8_t g_raw[27];
static int g_n;
static void on_ch(uint8_t ch, int8_t dbm, uint8_t raw, void *ctx)
{
    (void)ctx;
    if (ch < 27)
        g_dbm[ch] = dbm, g_raw[ch] = raw;
    g_n++;
}
static void clear(void) { memset(g_dbm, 0, sizeof(g_dbm)), memset(g_raw, 0, sizeof(g_raw)), g_n = 0; }

static void test_helpers(void)
{
    CHECK(zb_scan_channels(ZB_SCAN_MASK_ALL) == 16 && zb_scan_channels(1u << 15 | 1u << 25 | 1u << 5) == 2);
    CHECK(zb_scan_check(ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 14) == ZB_SCAN_OK);
    CHECK(zb_scan_check(ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 15) == ZB_SCAN_ERR_PARAM);
    CHECK(zb_scan_check(ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 5) == ZB_SCAN_OK);
    CHECK(zb_scan_check(ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 6) == ZB_SCAN_ERR_PARAM);
    CHECK(zb_scan_check(ZB_RADIO_EZSP, 0, 3) == ZB_SCAN_ERR_PARAM && zb_scan_check(ZB_RADIO_EZSP, 1u << 10, 3) == ZB_SCAN_ERR_PARAM);
    CHECK(zb_scan_check(ZB_RADIO_ZBOSS, ZB_SCAN_MASK_ALL, 3) == ZB_SCAN_ERR_UNSUPPORTED);
    CHECK(zb_scan_check(ZB_RADIO_ANY, ZB_SCAN_MASK_ALL, 3) == ZB_SCAN_ERR_UNSUPPORTED);
    CHECK(zb_scan_limits(ZB_RADIO_ZSTACK).relative && !zb_scan_limits(ZB_RADIO_EZSP).relative);
    CHECK(zb_scan_relative_to_dbm(0) == -100 && zb_scan_relative_to_dbm(255) == -20 && zb_scan_relative_to_dbm(128) == -60);
    CHECK(zb_scan_timeout_ms(ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 3) == 2 * 2211 + 10000);
    CHECK(zb_scan_timeout_ms(ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 14) == 300000);
    CHECK(!strcmp(zb_scan_err_str(ZB_SCAN_ERR_PARAM), "bad_param") && !strcmp(zb_scan_err_str(ZB_SCAN_ERR_NO_NETWORK), "no_network"));
}

// ---------------------------------------------------------------- fake radio output buffer
static uint8_t g_out[16384];
static size_t g_on, g_opos;
static void put(const uint8_t *d, size_t n) { memcpy(g_out + g_on, d, n), g_on += n; }
static int io_read(void *ctx, uint8_t *d, size_t n, int ms)
{
    (void)ctx, (void)ms;
    size_t a = g_on - g_opos;
    a = a > n ? n : a;
    a = a > 7 ? 7 : a; // frames split over reads
    memcpy(d, g_out + g_opos, a);
    g_opos += a;
    return (int)a;
}
static void nodelay(void *c, int ms) { (void)c, (void)ms; }

// ---------------------------------------------------------------- fake EZSP NCP
static struct {
    uint8_t ver, frm, ack;
    int mode; // 0 normal, 1 silent after startScan, 2 results before the response + abort after 3, 3 refuse
    int rst, scans, stops;
    uint32_t mask;
    uint8_t dur, in[512];
    size_t inn;
    volatile bool abort;
} N;
static void ncp_data(uint8_t seq, uint8_t fc, uint16_t id, const uint8_t *d, size_t n, bool legacy)
{
    uint8_t b[64], w[160];
    size_t h = 1;
    b[h++] = seq, b[h++] = fc;
    if (legacy)
        b[h++] = (uint8_t)id;
    else
        b[h++] = 0x01, b[h++] = (uint8_t)id, b[h++] = (uint8_t)(id >> 8);
    memcpy(b + h, d, n);
    ash_randomize(b + 1, h - 1 + n);
    b[0] = (uint8_t)((N.frm << 4) | N.ack);
    N.frm = (N.frm + 1) & 7;
    put(w, (size_t)ash_build(b, h + n, w, sizeof(w)));
}
static void ncp_status(uint8_t seq, uint16_t id, uint8_t st, bool legacy)
{
    uint8_t s[4] = {st, 0, 0, 0};
    ncp_data(seq, 0x80, id, s, N.ver < 14 ? 1 : 4, legacy);
}
static void ncp_results(uint8_t seq, bool legacy)
{
    int k = 0;
    for (int ch = 11; ch <= 26; ch++) {
        if (!((N.mask >> ch) & 1))
            continue;
        uint8_t r[2] = {(uint8_t)ch, (uint8_t)(int8_t)(-100 + ch)};
        ncp_data(seq, 0x90, 0x0048, r, 2, legacy);
        if (N.mode == 2 && ++k == 3) {
            N.abort = true;
            return;
        }
    }
    uint8_t c[5] = {26, 0, 0, 0, 0};
    ncp_data(seq, 0x90, 0x001C, c, N.ver < 14 ? 2 : 5, legacy);
}
static void ncp_frame(uint8_t *f, int n)
{
    if (f[0] == 0xC0) { // RST
        N.rst++;
        N.frm = N.ack = 0;
        uint8_t b[3] = {0xC1, 0x02, 0x0B}, w[16];
        put(w, (size_t)ash_build(b, 3, w, sizeof(w)));
        return;
    }
    if (f[0] & 0x80)
        return; // ACK / NAK
    N.ack = (uint8_t)((((f[0] >> 4) & 7) + 1) & 7);
    ash_randomize(f + 1, (size_t)(n - 1));
    uint8_t seq, fc;
    uint16_t id;
    int off;
    if (!ezsp_split(f + 1, n - 1, &seq, &fc, &id, &off))
        return;
    const uint8_t *d = f + 1 + off;
    bool legacy = off == 3;
    if (id == 0x0000) {
        uint8_t v[4] = {N.ver, 2, 0x10, 0x91};
        ncp_data(seq, 0x80, 0, v, 4, legacy);
    } else if (id == 0x001A) {
        N.scans++;
        CHECK(n - 1 - off == 6 && d[0] == 0x00);
        N.mask = mt_le32(d + 1);
        N.dur = d[5];
        if (N.mode == 2)
            ncp_results(seq, legacy); // callbacks ahead of the response
        ncp_status(seq, id, N.mode == 3 ? 0x35 : 0, legacy);
        if (N.mode == 0)
            ncp_results(seq, legacy);
    } else if (id == 0x001D) {
        N.stops++;
        ncp_status(seq, id, 0, legacy);
    }
}
static int ncp_write(void *ctx, const uint8_t *d, size_t n)
{
    (void)ctx;
    for (size_t i = 0; i < n; i++) {
        if (d[i] == ASH_CANCEL)
            N.inn = 0;
        else if (d[i] == ASH_FLAG) {
            int r = N.inn ? ash_unstuff_check(N.in, N.inn) : -1;
            if (r > 0)
                ncp_frame(N.in, r);
            N.inn = 0;
        } else if (N.inn < sizeof(N.in))
            N.in[N.inn++] = d[i];
    }
    return (int)n;
}
static const zb_radio_io_t EZ = {.write = ncp_write, .read = io_read, .delay_ms = nodelay};
static void ncp_init(uint8_t ver, int mode)
{
    memset(&N, 0, sizeof(N));
    g_on = g_opos = 0;
    N.ver = ver, N.mode = mode;
    clear();
}

static void test_ezsp(void)
{
    static const uint8_t vers[] = {4, 7, 8, 13, 14, 19};
    for (size_t i = 0; i < sizeof(vers); i++) {
        ncp_init(vers[i], 0);
        CHECK(zb_scan_uart(&EZ, ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 5000, NULL, 0) == ZB_SCAN_OK);
        CHECK(g_n == 16 && g_dbm[11] == -89 && g_dbm[26] == -74 && g_raw[20] == 0);
        CHECK(N.mask == ZB_SCAN_MASK_ALL && N.dur == 3 && N.scans == 1 && N.rst >= 2); // reset before and after
    }
    ncp_init(13, 0);
    CHECK(zb_scan_uart(&EZ, ZB_RADIO_EZSP, 1u << 15 | 1u << 20 | 1u << 25, 2, on_ch, NULL, 5000, NULL, 0) == ZB_SCAN_OK && g_n == 3);
    ncp_init(13, 1);
    CHECK(zb_scan_uart(&EZ, ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 1, on_ch, NULL, 300, NULL, 0) == ZB_SCAN_ERR_TIMEOUT && N.stops == 1 && N.rst >= 2);
    ncp_init(13, 2);
    CHECK(zb_scan_uart(&EZ, ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 5000, &N.abort, 0) == ZB_SCAN_ERR_ABORTED && g_n == 3 && N.stops == 1);
    ncp_init(14, 3);
    CHECK(zb_scan_uart(&EZ, ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 5000, NULL, 0) == ZB_SCAN_ERR_RADIO && g_n == 0);
    ncp_init(13, 0);
    CHECK(zb_scan_uart(&EZ, ZB_RADIO_EZSP, ZB_SCAN_MASK_ALL, 15, on_ch, NULL, 5000, NULL, 0) == ZB_SCAN_ERR_PARAM && N.rst == 0);
    CHECK(zb_scan_uart(&EZ, ZB_RADIO_ZBOSS, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 5000, NULL, 0) == ZB_SCAN_ERR_UNSUPPORTED && N.rst == 0);
}

// ---------------------------------------------------------------- fake Z-Stack (MT)
static struct {
    uint8_t state; // ZDO device state
    int mode;      // 0 notify AREQ, 1 via ZDO_MSG_CB_INCOMING, 2 silent
    int reqs, resets, starts, nvreads;
    uint8_t led[4];
    bool nv_bad[8];   // per item index: read error
    uint8_t nv_type, nv_start, nib[116], pan[2], ext[8];
    bool new_pan;     // the start "forms" another network
    uint8_t req[16], in[300];
    size_t inn;
} Z;
static void znp_send(uint16_t cmd, const uint8_t *d, uint8_t n)
{
    uint8_t f[300];
    put(f, mt_encode(cmd, d, n, f, sizeof(f)));
}
static void znp_notify(void)
{
    uint8_t b[9 + 12 + 16], *p = b + (Z.mode == 1 ? 7 : 0); // MSG_CB: src2 bcast cluster2 sec seq macDst2 | payload
    uint8_t nt[12 + 16] = {0x00, 0x00, 0x00, 0x00, 0xF8, 0xFF, 0x07, 0x10, 0x00, 0x01, 0x00, 16};
    for (int i = 0; i < 16; i++)
        nt[12 + i] = (uint8_t)(i * 17);
    if (Z.mode == 1) {
        memset(b, 0, 9);
        b[3] = 0x38, b[4] = 0x80;
        memcpy(b + 9, nt + 2, sizeof(nt) - 2);
        znp_send(0x45FF, b, (uint8_t)(9 + sizeof(nt) - 2));
    } else {
        memcpy(p, nt, sizeof(nt));
        znp_send(0x45B8, p, sizeof(nt));
    }
}
static int znp_write(void *ctx, const uint8_t *d, size_t n)
{
    (void)ctx;
    for (size_t i = 0; i < n; i++) {
        if (Z.inn == 0 && d[i] != MT_SOF)
            continue;
        Z.in[Z.inn++] = d[i];
        if (Z.inn >= 5 && Z.inn == (size_t)Z.in[1] + 5) {
            uint16_t cmd = (uint16_t)(Z.in[2] << 8 | Z.in[3]);
            if (cmd == 0x2700) { // UTIL_GET_DEVICE_INFO: status ieee8 short2 type state
                uint8_t r[14] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 0, 0, 7, Z.state, 0};
                znp_send(0x6700, r, 14);
            } else if (cmd == 0x2537) {
                Z.reqs++;
                memcpy(Z.req, Z.in + 4, 11);
                uint8_t st = 0;
                znp_send(0x6537, &st, 1);
                znp_send(0x4480, (const uint8_t[]){0, 1, 2}, 3); // unrelated AREQ first
                if (Z.mode == 3) { // foreign notify first (other mask) and a malformed MSG_CB: both ignored
                    uint8_t f[12 + 2] = {0, 0, 0, 0x00, 0x80, 0, 0, 0, 0, 0, 0, 2, 9, 9}, m[19] = {0, 0, 0, 0x38, 0x80, 0, 0, 0, 0, 1, 2, 3};
                    znp_send(0x45B8, f, sizeof(f));
                    znp_send(0x45FF, m, sizeof(m)); // n >= 19, garbage payload
                }
                if (Z.mode != 2)
                    znp_notify();
            } else if (cmd == 0x270A) { // UTIL_LED_CONTROL led mode
                Z.led[Z.in[4] & 3] = Z.in[5];
                uint8_t st = Z.in[4] == 9 ? 1 : 0; // unknown LED id: failure status
                znp_send(0x670A, &st, 1);
            } else if (cmd == 0x2108) { // SYS_OSAL_NV_READ id2 off -> status len data
                Z.nvreads++;
                uint16_t id = (uint16_t)(Z.in[4] | Z.in[5] << 8);
                static const uint16_t ids[] = {0x0087, 0x0003, 0x0083, 0x002D, 0x0062, 0x0021};
                uint8_t r[2 + 116] = {0}, len = 0;
                int k = -1;
                for (int j = 0; j < 6; j++) if (ids[j] == id) k = j;
                const uint8_t key[16] = {1};
                const uint8_t *src = k == 0 ? &Z.nv_type : k == 1 ? &Z.nv_start : k == 2 ? Z.pan : k == 3 ? Z.ext : k == 4 ? key : Z.nib;
                len = (uint8_t)(k == 0 || k == 1 ? 1 : k == 2 ? 2 : k == 3 ? 8 : k == 4 ? 16 : 116);
                if (k < 0 || Z.nv_bad[k]) { r[0] = 0x0A; znp_send(0x6108, r, 2); }
                else { r[1] = len; memcpy(r + 2, src, len); znp_send(0x6108, r, (uint8_t)(2 + len)); }
            } else if (cmd == 0x2540) { // ZDO_STARTUP_FROM_APP
                Z.starts++;
                uint8_t st = 0;
                if (Z.new_pan) Z.nib[36] ^= 0x55;
                Z.state = 9;
                znp_send(0x45C0, &Z.state, 1); // as on a CC2652 (Z-Stack 3.x): the SRSP only after the start
                znp_send(0x6540, &st, 1);
            } else if ((cmd & 0xFF00) == 0x4100) {
                Z.resets++;
                Z.state = 0;
                uint8_t ind[6] = {0};
                znp_send(0x4180, ind, 6);
            }
            Z.inn = 0;
        }
    }
    return (int)n;
}
static const zb_radio_io_t ZN = {.write = znp_write, .read = io_read, .delay_ms = nodelay};
static void znp_init(uint8_t state, int mode)
{
    memset(&Z, 0, sizeof(Z));
    g_on = g_opos = 0;
    Z.state = state, Z.mode = mode;
    clear();
}

static void test_zstack(void)
{
    static const uint8_t want[11] = {0x00, 0x00, 0x02, 0x00, 0xF8, 0xFF, 0x07, 0x03, 0x01, 0x00, 0x00};
    for (int m = 0; m < 2; m++) {
        znp_init(9, m);
        CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, 0) == ZB_SCAN_OK);
        CHECK(Z.reqs == 1 && !memcmp(Z.req, want, 11) && Z.resets == 0);
        CHECK(g_n == 16 && g_raw[11] == 0 && g_raw[26] == 255 && g_dbm[11] == -100 && g_dbm[26] == -20 && g_raw[15] == 68);
    }
    znp_init(9, 3); // stale / foreign notifies ignored
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, 0) == ZB_SCAN_OK && g_n == 16 && g_raw[26] == 255);
    znp_init(0, 0); // stack not started (HOLD): nothing sent but the state query
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, 0) == ZB_SCAN_ERR_NO_NETWORK && Z.reqs == 0 && Z.resets == 0);
    znp_init(7, 0); // router state: not ours
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, 0) == ZB_SCAN_ERR_NO_NETWORK);
    znp_init(9, 2);
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 0, on_ch, NULL, 300, NULL, 0) == ZB_SCAN_ERR_TIMEOUT && g_n == 0);
    znp_init(9, 0);
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 6, on_ch, NULL, 3000, NULL, 0) == ZB_SCAN_ERR_PARAM && Z.reqs == 0);
}

static void nv_good(void)
{
    Z.nv_type = 0, Z.nv_start = 0;
    Z.pan[0] = 0x9A, Z.pan[1] = 0x86;
    const uint8_t e[8] = {0x6c, 0x8e, 0x69, 0x47, 0x6e, 0x3d, 0x6e, 0x8d};
    memcpy(Z.ext, e, 8);
    memset(Z.nib, 0, sizeof(Z.nib));
    Z.nib[24] = 11, Z.nib[36] = 0x9A, Z.nib[37] = 0x86;
    memcpy(Z.nib + 57, e, 8);
}

static void test_resume(void)
{
    znp_init(0, 0);
    nv_good();
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, 0) == ZB_SCAN_ERR_NO_NETWORK && Z.nvreads == 0 && Z.starts == 0);
    znp_init(0, 0);
    nv_good();
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, ZB_SCAN_RESUME) == ZB_SCAN_OK);
    CHECK(Z.starts == 1 && Z.reqs == 1 && Z.resets == 1 && Z.state == 0 && g_n == 16); // resumed, scanned, back to HOLD
    for (int c = 0; c < 9; c++) { // every doubt refuses before anything is sent
        znp_init(0, 0);
        nv_good();
        if (c < 6) Z.nv_bad[c] = true;
        else if (c == 6) Z.nv_type = 1;          // router
        else if (c == 7) Z.nv_start = 2;         // clear-state startup option
        else memset(Z.ext, 0, 8), memset(Z.nib + 57, 0, 8); // no extended PAN
        CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, ZB_SCAN_RESUME) == ZB_SCAN_ERR_NO_NETWORK);
        CHECK(Z.starts == 0 && Z.reqs == 0 && Z.resets == 0);
    }
    znp_init(0, 0); // PAN ID mismatch NIB vs item
    nv_good();
    Z.pan[0] = 0x11;
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, ZB_SCAN_RESUME) == ZB_SCAN_ERR_NO_NETWORK && Z.starts == 0);
    znp_init(0, 0); // blank NIB (pan 0xFFFF): blank chip, not scanned
    nv_good();
    Z.nib[36] = Z.nib[37] = 0xFF, Z.pan[0] = Z.pan[1] = 0xFF;
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, ZB_SCAN_RESUME) == ZB_SCAN_ERR_NO_NETWORK && Z.starts == 0);
    znp_init(7, 0); // router state: never touched
    nv_good();
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, ZB_SCAN_RESUME) == ZB_SCAN_ERR_NO_NETWORK && Z.nvreads == 0);
    znp_init(0, 0); // the start ends on another PAN: no scan, error, reset
    nv_good();
    Z.new_pan = true;
    CHECK(zb_scan_uart(&ZN, ZB_RADIO_ZSTACK, ZB_SCAN_MASK_ALL, 3, on_ch, NULL, 3000, NULL, ZB_SCAN_RESUME) == ZB_SCAN_ERR_RADIO && Z.reqs == 0 && Z.resets == 1);
}

static void test_led(void)
{
    zb_radio_cmd_t t;
    znp_init(9, 0);
    zb_radio_znp_cmd(&ZN, &t);
    CHECK(zb_radio_led(ZB_RADIO_ZSTACK, &t, 1, true) && Z.led[1] == 1);
    CHECK(zb_radio_led(ZB_RADIO_ZSTACK, &t, 1, false) && Z.led[1] == 0);
    CHECK(!zb_radio_led(ZB_RADIO_ZSTACK, &t, 9, true)); // radio reports failure
    CHECK(!zb_radio_led(ZB_RADIO_EZSP, &t, 1, true) && !zb_radio_led(ZB_RADIO_ZBOSS, &t, 1, true));
    g_on = g_opos = 0; // silent radio: no SRSP
    zb_radio_io_t mute = ZN;
    mute.write = ncp_write;
    zb_radio_znp_cmd(&mute, &t);
    CHECK(!zb_radio_led(ZB_RADIO_ZSTACK, &t, 1, true));
}

int main(void)
{
    test_helpers();
    test_ezsp();
    test_zstack();
    test_led();
    test_resume();
    printf("test_scan: %d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
