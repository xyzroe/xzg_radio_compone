// Bench tool (not a unit test): run the NV / IEEE / scan functions against a real radio behind an XZG TCP bridge.
//   make hwtool && build/hwtool <ip> <zstack|ezsp> state|ieee|erase-quick|erase-full|blank-scan|ieee-nv <16hex>|ieee-clear
//                                                 |backup <file>|restore <file>|form|raw <id hex> [payload hex]
// backup writes the open coordinator backup JSON (holds the network key: keep the file private).
// Destructive commands need the environment variable HW_CONFIRM=yes. There is no command for the Silabs write-once
// MFG IEEE or the TI CCFG rewrite on purpose.
#include "zb_ieee.h"
#include "zb_backup.h"
#include "zb_scan.h"
#include "zb_nv_int.h"
#include "mt.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include <time.h>

static int sk = -1;
static int w(void *c, const uint8_t *d, size_t n) { return (int)send(sk, d, n, 0); }
static int r(void *c, uint8_t *d, size_t max, int tmo)
{
    struct pollfd p = {sk, POLLIN, 0};
    if (poll(&p, 1, tmo) <= 0)
        return 0;
    int n = (int)recv(sk, d, max, 0);
    return n <= 0 ? -1 : n;
}
static void lg(void *c, const char *m) { fprintf(stderr, "  [%s]\n", m); }
static void pr(int pct, const char *step, void *c) { fprintf(stderr, "  %3d%% %s\n", pct, step); }
static void ch(uint8_t c, int8_t dbm, uint8_t raw, void *x) { printf("  ch%u %d dBm (raw %u)\n", c, dbm, raw); }
static void hex8(const char *k, const uint8_t *d)
{
    printf("%s ", k);
    for (int i = 7; i >= 0; i--)
        printf("%02x", d[i]);
    printf("\n");
}

static int f_state(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    zb_nv_net_t s;
    int e = zb_nv_net_state(p, t, &s);
    static const char *k[] = {"unknown", "none", "saved", "up"};
    printf("net_state: %s kind=%s ch=%u pan=%04x\n", zb_nv_err_str(e), k[s.kind], s.channel, s.pan);
    return e;
}
static int f_ieee(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    zb_ieee_info_t o;
    int e = zb_ieee_read(p, t, &o);
    printf("ieee_read: %s source=%s can_nv=%d can_mfg=%d mfg_used=%d has_nv=%d has_mfg=%d\n", zb_nv_err_str(e),
           zb_ieee_src_str(o.source), o.can_nv, o.can_mfg, o.mfg_used, o.has_nv, o.has_mfg);
    hex8("  active", o.active);
    if (o.has_nv)
        hex8("  nv    ", o.nv);
    if (o.has_mfg)
        hex8("  mfg   ", o.mfg);
    return e;
}
static int f_check(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    uint8_t d[256];
    int so = zr_znp_nv_read(t, 3, d, 1);
    printf("startup option len %d val %02x, NIB len %d, dev state %d\n", so, so == 1 ? d[0] : 0,
           zr_znp_nv_read(t, ZCD_NV_NIB, d, sizeof(d)), zr_znp_dev_state(t, NULL));
    int e = zr_znp_restorable(t);
    printf("restorable: %d\n", e);
    return e;
}
static int f_ezdbg(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    uint8_t r[80], q[8] = {0};
    printf("ezsp v%u\n", t->ezsp_ver);
    int n = t->request(t->ctx, 0x0100, NULL, 0, r, sizeof(r), 1500);
    printf("getTokenCount: n=%d val=%d\n", n, n > 0 ? r[0] : -1);
    for (int k = 0; k < 2; k++) {
        uint32_t key = k ? 0x0001E12A : 0x0000E12A;
        q[0] = (uint8_t)key, q[1] = (uint8_t)(key >> 8), q[2] = (uint8_t)(key >> 16), q[3] = 0;
        n = t->request(t->ctx, 0x0102, q, 8, r, sizeof(r), 2000);
        printf("getTokenData %05x: n=%d", (unsigned)key, n);
        for (int i = 0; i < n && i < 20; i++)
            printf(" %02x", r[i]);
        printf("\n");
    }
    for (int i = 0; i < 40; i++) { // token table: key list
        uint8_t ix = (uint8_t)i, b[4] = {ix, 0, 0, 0};
        n = t->request(t->ctx, 0x0101, b, 1, r, sizeof(r), 1500);
        if (n < 1) break;
        if (n >= 5) printf(" tok[%d] n=%d %02x %02x%02x%02x%02x\n", i, n, r[0], r[4], r[3], r[2], r[1]);
    }
    return 0;
}
static uint8_t g_ieee[8];
static int f_ieee_nv(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    int e = zb_ieee_write(p, t, ZB_IEEE_NV, g_ieee, NULL, ZB_IEEE_CONFIRM, 0, 0);
    printf("ieee_write nv: %s\n", zb_nv_err_str(e));
    return e;
}
static int f_ieee_clear(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    int e = zb_ieee_clear(p, t, ZB_IEEE_CONFIRM, 0);
    printf("ieee_clear: %s\n", zb_nv_err_str(e));
    return e;
}

static int fw_file(void *c, const char *d, size_t n) { return fwrite(d, 1, n, c) == n ? 0 : -1; }
static int fr_file(void *c, char *d, size_t max) { return (int)fread(d, 1, max, c); }
static void info(const zb_backup_info_t *i)
{
    printf("  %s %s pan %04x ch %u devices %u (link keys %u) frame counter %u\n", i->family, i->fw, i->net.pan,
           i->net.channel, i->devices, i->link_keys, (unsigned)i->frame_counter);
}
static int f_form(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    int e = zr_znp_clear_reset(t) || zr_znp_start(t) ? -1 : 0;
    printf("form: %s\n", e ? "failed" : "ok");
    return e;
}
static uint8_t g_raw[128];
static int g_rawn, g_rawid;
static int f_raw(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    uint8_t r[256];
    int n = t->request(t->ctx, (uint16_t)g_rawid, g_raw, (size_t)g_rawn, r, sizeof(r), 3000);
    printf("raw %04x (ezsp v%u): n=%d", g_rawid, t->ezsp_ver, n);
    for (int i = 0; i < n; i++)
        printf(" %02x", r[i]);
    printf("\n");
    return n < 0;
}

int main(int argc, char **argv)
{
    if (argc < 4)
        return fprintf(stderr, "usage: hwtool <ip> <zstack|ezsp> <cmd> [arg]\n"), 2;
    zb_radio_proto_t p = !strcmp(argv[2], "ezsp") ? ZB_RADIO_EZSP : ZB_RADIO_ZSTACK;
    const char *c = argv[3];
    bool destructive = strcmp(c, "state") && strcmp(c, "ieee") && strcmp(c, "check") && strcmp(c, "ezdbg") && strcmp(c, "backup");
    const char *ok = getenv("HW_CONFIRM");
    if (destructive && (!ok || strcmp(ok, "yes")))
        return fprintf(stderr, "destructive: set HW_CONFIRM=yes\n"), 2;
    struct sockaddr_in sa = {.sin_family = AF_INET, .sin_port = htons(6638)};
    inet_pton(AF_INET, argv[1], &sa.sin_addr);
    sk = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(sk, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    if (connect(sk, (struct sockaddr *)&sa, sizeof(sa)))
        return perror("connect"), 1;
    zb_radio_io_t io = {.write = w, .read = r, .log = lg};
    int e;
    if (!strcmp(c, "state"))
        e = zb_radio_session(&io, p, f_state, NULL);
    else if (!strcmp(c, "ezdbg"))
        e = zb_radio_session(&io, p, f_ezdbg, NULL);
    else if (!strcmp(c, "check"))
        e = zb_radio_session(&io, p, f_check, NULL);
    else if (!strcmp(c, "ieee"))
        e = zb_radio_session(&io, p, f_ieee, NULL);
    else if (!strcmp(c, "erase-quick") || !strcmp(c, "erase-full")) {
        e = zb_nv_erase_uart(&io, p, c[6] == 'q' ? ZB_NV_ERASE_QUICK : ZB_NV_ERASE_FULL, ZB_NV_CONFIRM_ERASE, pr, NULL);
        printf("erase: %s\n", zb_nv_err_str(e));
    } else if (!strcmp(c, "blank-scan")) {
        e = zb_scan_uart(&io, p, ZB_SCAN_MASK_ALL, 3, ch, NULL, 0, NULL, ZB_SCAN_BLANK);
        printf("blank scan: %s\n", zb_scan_err_str(e));
    } else if (!strcmp(c, "ieee-nv") && argc > 4 && strlen(argv[4]) == 16) {
        for (int i = 0; i < 8; i++) {
            unsigned v;
            sscanf(argv[4] + 2 * i, "%2x", &v);
            g_ieee[7 - i] = (uint8_t)v;
        }
        e = zb_radio_session(&io, p, f_ieee_nv, NULL);
    } else if (!strcmp(c, "ieee-clear"))
        e = zb_radio_session(&io, p, f_ieee_clear, NULL);
    else if (!strcmp(c, "backup") && argc > 4) {
        FILE *f = fopen(argv[4], "wb");
        if (!f)
            return perror(argv[4]), 1;
        zb_backup_opts_t o = {.source = "xzg_radio_component hwtool", .created = (uint32_t)time(NULL)};
        zb_backup_info_t i;
        e = zb_backup_read_uart(&io, p, &o, fw_file, f, pr, NULL, &i);
        fclose(f);
        printf("backup: %s\n", zb_backup_err_str(e));
        if (!e)
            info(&i);
    } else if (!strcmp(c, "restore") && argc > 4) {
        FILE *f = fopen(argv[4], "rb");
        if (!f)
            return perror(argv[4]), 1;
        zb_restore_opts_t o = {.cross = getenv("HW_CROSS") != NULL};
        zb_backup_info_t i;
        e = zb_backup_restore_uart(&io, p, &o, fr_file, f, ZB_BACKUP_CONFIRM_RESTORE, pr, NULL, &i);
        fclose(f);
        printf("restore: %s\n", zb_backup_err_str(e));
        if (!e)
            info(&i);
    } else if (!strcmp(c, "form"))
        e = zb_radio_session(&io, p, f_form, NULL);
    else if (!strcmp(c, "raw") && argc > 4) {
        g_rawid = (int)strtol(argv[4], NULL, 16);
        for (const char *h = argc > 5 ? argv[5] : ""; h[0] && h[1] && g_rawn < (int)sizeof(g_raw); h += 2) {
            unsigned v;
            sscanf(h, "%2x", &v);
            g_raw[g_rawn++] = (uint8_t)v;
        }
        e = zb_radio_session(&io, p, f_raw, NULL);
    } else
        return fprintf(stderr, "unknown command\n"), 2;
    close(sk);
    return e ? 1 : 0;
}
