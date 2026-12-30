// Network backup / restore in the open coordinator backup format (include/zb_backup.h). TI Z-Stack 3.x.0 + EZSP.
// Never logs key material: only counts, sizes and step names leave this file (progress callback).
#include "zb_backup.h"
#include "zb_ieee.h"
#include "zb_nv_int.h"
#include "zb_radio_int.h"
#include "zb_backup_items.h"
#include "mt.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef ZB_HOST
static uint32_t bk_rand(void) { return (uint32_t)rand() << 16 ^ (uint32_t)rand(); }
#else
#include "esp_random.h"
static uint32_t bk_rand(void) { return esp_random(); }
#endif
#ifndef CONFIG_XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES
#define CONFIG_XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES 200
#endif
#define MAXDEV CONFIG_XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES

const char *zb_backup_err_str(int e)
{
    static const char *n[] = {"format", "mismatch", "too_big", "write", "no_memory"};
    return e <= ZB_BK_ERR_FORMAT && e >= ZB_BK_ERR_NOMEM ? n[ZB_BK_ERR_FORMAT - e] : zb_nv_err_str(e);
}

// ---------------------------------------------------------------- in-memory network (no JSON, compact)
#define DV_CHILD 1
#define DV_KEY 2
#define DV_NWK 4
typedef struct {
    uint8_t ieee[8]; // LE (as on the air / in NV)
    uint16_t nwk;
    uint8_t flags;
    uint8_t key[16];
    uint32_t rx, tx;
} bk_dev_t;

typedef struct {
    uint8_t coord[8], ext[8]; // coord LE; ext: TI LE (NIB order), Silabs as getNetworkParameters (see bk_ext_be)
    uint8_t key[16], seq, upd, sec, ch;
    uint16_t pan;
    uint32_t mask, fc;
    uint8_t seed[16], htclk[16];
    bool has_seed, has_htclk, has[12];
    char chip[8], fw[12];
    uint16_t ndev, cap;
    bk_dev_t *dev;
} bk_net_t;
enum { H_FMT, H_VER, H_IEEE, H_PAN, H_EXT, H_UPD, H_SEC, H_CH, H_KEY, H_SEQ, H_FC }; // required fields seen

static void prog(zb_nv_progress_t cb, void *c, int pct, const char *s)
{
    if (cb)
        cb(pct, s, c);
}
static bool all_is(const uint8_t *d, int n, uint8_t v)
{
    for (int i = 0; i < n; i++)
        if (d[i] != v)
            return false;
    return true;
}
static void rev8(uint8_t *o, const uint8_t *i)
{
    for (int k = 0; k < 8; k++)
        o[k] = i[7 - k];
}
static bk_dev_t *dev_add(bk_net_t *n)
{
    if (n->ndev >= MAXDEV)
        return NULL;
    if (n->ndev == n->cap) {
        uint16_t c = n->cap ? n->cap * 2 : 16;
        if (c > MAXDEV)
            c = MAXDEV;
        bk_dev_t *d = realloc(n->dev, c * sizeof(bk_dev_t));
        if (!d)
            return NULL;
        n->dev = d, n->cap = c;
    }
    bk_dev_t *d = &n->dev[n->ndev++];
    memset(d, 0, sizeof(*d));
    return d;
}
static bk_dev_t *dev_find(bk_net_t *n, const uint8_t ieee[8])
{
    for (int i = 0; i < n->ndev; i++)
        if (!memcmp(n->dev[i].ieee, ieee, 8))
            return &n->dev[i];
    return NULL;
}
static void net_free(bk_net_t *n)
{
    if (n->dev) {
        memset(n->dev, 0, n->cap * sizeof(bk_dev_t)); // link keys
        free(n->dev);
    }
    memset(n, 0, sizeof(*n));
}
static uint32_t chmask_ok(uint32_t m) { return m & 0x07FFF800u; }

// ---------------------------------------------------------------- JSON writer (small buffer, flushed to the callback)
typedef struct {
    zb_backup_write_t w;
    void *c;
    int err, n;
    char b[200];
} jw_t;
static void jw_flush(jw_t *j)
{
    if (j->n && !j->err && j->w(j->c, j->b, (size_t)j->n) < 0)
        j->err = ZB_BK_ERR_WRITE;
    memset(j->b, 0, sizeof(j->b)), j->n = 0; // keys pass through here
}
static void jw_s(jw_t *j, const char *s)
{
    for (; *s; s++) {
        if (j->n == (int)sizeof(j->b))
            jw_flush(j);
        j->b[j->n++] = *s;
    }
}
static void jw_u(jw_t *j, uint32_t v)
{
    char t[12];
    snprintf(t, sizeof(t), "%lu", (unsigned long)v);
    jw_s(j, t);
}
static void jw_hex(jw_t *j, const uint8_t *d, int n, bool rev)
{
    static const char hx[] = "0123456789abcdef";
    char t[3] = {0};
    jw_s(j, "\"");
    for (int i = 0; i < n; i++) {
        uint8_t v = d[rev ? n - 1 - i : i];
        t[0] = hx[v >> 4], t[1] = hx[v & 15];
        jw_s(j, t);
    }
    jw_s(j, "\"");
    memset(t, 0, sizeof(t));
}
static void jw_str(jw_t *j, const char *s) // plain ASCII, quotes / backslashes / controls dropped
{
    char t[2] = {0};
    jw_s(j, "\"");
    for (; *s; s++)
        if (*s >= 0x20 && *s != '"' && *s != '\\')
            t[0] = *s, jw_s(j, t);
    jw_s(j, "\"");
}
static void iso_date(uint32_t ts, char o[40]) // unix -> 2026-12-30T09:47:00Z
{
    uint32_t d = ts / 86400, s = ts % 86400;
    int64_t z = d + 719468, era = z / 146097; // H. Hinnant, civil_from_days
    unsigned doe = (unsigned)(z - era * 146097), yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int y = (int)(yoe + era * 400);
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
    unsigned dd = doy - (153 * mp + 2) / 5 + 1, mm = mp < 10 ? mp + 3 : mp - 9;
    y += mm <= 2;
    snprintf(o, 40, "%04d-%02u-%02uT%02u:%02u:%02uZ", y % 10000, mm % 100, dd % 100, (unsigned)(s / 3600),
             (unsigned)(s / 60 % 60), (unsigned)(s % 60));
}

// TI NIB ext PAN is LE -> OCB BE (reverse); Silabs: getNetworkParameters bytes as-is (XZG-MT nvm3ToOcb / herdsman)
static bool ext_rev(const bk_net_t *n) { return !strcmp(n->chip, "ti"); }

static int emit(const bk_net_t *n, const zb_backup_opts_t *o, zb_backup_write_t w, void *c)
{
    jw_t *j = calloc(1, sizeof(jw_t));
    if (!j)
        return ZB_BK_ERR_NOMEM;
    j->w = w, j->c = c;
    jw_s(j, "{\n  \"metadata\": {\"format\": \"zigpy/open-coordinator-backup\", \"version\": 1, \"source\": ");
    jw_str(j, o && o->source ? o->source : "xzg_radio_component");
    jw_s(j, ", \"internal\": {");
    if (o && o->created) {
        char d[40];
        iso_date(o->created, d);
        jw_s(j, "\"date\": \""), jw_s(j, d), jw_s(j, "\", ");
    }
    jw_s(j, "\"xzg\": {\"chip\": "), jw_str(j, n->chip), jw_s(j, ", \"fw\": "), jw_str(j, n->fw);
    jw_s(j, "}}},\n  \"stack_specific\": {");
    if (n->has_seed)
        jw_s(j, "\"zstack\": {\"tclk_seed\": "), jw_hex(j, n->seed, 16, false), jw_s(j, "}");
    if (n->has_htclk)
        jw_s(j, n->has_seed ? ", " : ""), jw_s(j, "\"ezsp\": {\"hashed_tclk\": "), jw_hex(j, n->htclk, 16, false),
            jw_s(j, "}");
    jw_s(j, "},\n  \"coordinator_ieee\": "), jw_hex(j, n->coord, 8, true);
    uint8_t p[2] = {(uint8_t)n->pan, (uint8_t)(n->pan >> 8)};
    jw_s(j, ",\n  \"pan_id\": "), jw_hex(j, p, 2, true);
    jw_s(j, ",\n  \"extended_pan_id\": "), jw_hex(j, n->ext, 8, ext_rev(n));
    jw_s(j, ",\n  \"nwk_update_id\": "), jw_u(j, n->upd);
    jw_s(j, ",\n  \"security_level\": "), jw_u(j, n->sec);
    jw_s(j, ",\n  \"channel\": "), jw_u(j, n->ch);
    jw_s(j, ",\n  \"channel_mask\": [");
    bool first = true;
    for (int ch = 11; ch <= 26; ch++)
        if (n->mask & (1u << ch))
            jw_s(j, first ? "" : ", "), jw_u(j, (uint32_t)ch), first = false;
    jw_s(j, "],\n  \"network_key\": {\"key\": "), jw_hex(j, n->key, 16, false);
    jw_s(j, ", \"sequence_number\": "), jw_u(j, n->seq), jw_s(j, ", \"frame_counter\": "), jw_u(j, n->fc);
    jw_s(j, "},\n  \"devices\": [");
    for (int i = 0; i < n->ndev && !j->err; i++) {
        const bk_dev_t *d = &n->dev[i];
        jw_s(j, i ? ",\n    {" : "\n    {");
        jw_s(j, "\"nwk_address\": ");
        if (d->flags & DV_NWK) {
            uint8_t a[2] = {(uint8_t)d->nwk, (uint8_t)(d->nwk >> 8)};
            jw_hex(j, a, 2, true);
        } else
            jw_s(j, "null");
        jw_s(j, ", \"ieee_address\": "), jw_hex(j, d->ieee, 8, true);
        jw_s(j, ", \"is_child\": "), jw_s(j, d->flags & DV_CHILD ? "true" : "false");
        if (d->flags & DV_KEY) {
            jw_s(j, ", \"link_key\": {\"key\": "), jw_hex(j, d->key, 16, false);
            jw_s(j, ", \"rx_counter\": "), jw_u(j, d->rx), jw_s(j, ", \"tx_counter\": "), jw_u(j, d->tx), jw_s(j, "}");
        }
        jw_s(j, "}");
    }
    jw_s(j, n->ndev ? "\n  ]\n}\n" : "]\n}\n");
    jw_flush(j);
    int e = j->err;
    free(j);
    return e;
}

// ---------------------------------------------------------------- JSON reader (pull parser for this schema)
typedef struct {
    zb_backup_read_t r;
    void *c;
    int err, depth;
    int pos, len;
    bool eof;
    char b[128];
    char s[72]; // last string (hex keys are 32 chars)
} jr_t;
static int jr_peek(jr_t *j)
{
    if (j->err)
        return -1;
    if (j->pos == j->len) {
        if (j->eof)
            return -1;
        int n = j->r(j->c, j->b, sizeof(j->b));
        if (n < 0)
            return j->err = ZB_NV_ERR_IO, -1;
        if (n == 0)
            return j->eof = true, -1;
        j->pos = 0, j->len = n;
    }
    return (unsigned char)j->b[j->pos];
}
static int jr_get(jr_t *j)
{
    int c = jr_peek(j);
    if (c >= 0)
        j->pos++;
    return c;
}
static int jr_ws(jr_t *j)
{
    int c;
    while ((c = jr_peek(j)) == ' ' || c == '\n' || c == '\r' || c == '\t')
        j->pos++;
    return c;
}
static bool jr_fail(jr_t *j, int e)
{
    if (!j->err)
        j->err = e;
    return false;
}
static bool jr_expect(jr_t *j, char ch) { return jr_ws(j) == ch ? (jr_get(j), true) : jr_fail(j, ZB_BK_ERR_FORMAT); }
static bool jr_string(jr_t *j) // into j->s; too long -> TOO_BIG (only for values we keep); escapes kept simple
{
    if (!jr_expect(j, '"'))
        return false;
    int n = 0, c;
    bool over = false;
    while ((c = jr_get(j)) != '"') {
        if (c < 0)
            return jr_fail(j, ZB_BK_ERR_FORMAT);
        if (c == '\\') {
            c = jr_get(j);
            if (c == 'u')
                for (int i = 0; i < 4; i++)
                    jr_get(j);
            if (c < 0)
                return jr_fail(j, ZB_BK_ERR_FORMAT);
            c = '?';
        }
        if (n < (int)sizeof(j->s) - 1)
            j->s[n++] = (char)c;
        else
            over = true;
    }
    j->s[n] = 0;
    if (over)
        j->s[0] = 1, j->s[1] = 0; // marks "too long": never a valid hex / name
    return true;
}
static bool jr_lit(jr_t *j, const char *w)
{
    for (; *w; w++)
        if (jr_get(j) != *w)
            return jr_fail(j, ZB_BK_ERR_FORMAT);
    return true;
}
// number (integer only, as every OCB field) -> *v; non-integers are a format error for fields we read
static bool jr_num(jr_t *j, int64_t *v)
{
    int c = jr_ws(j);
    bool neg = c == '-', any = false;
    if (neg)
        jr_get(j);
    int64_t x = 0;
    while ((c = jr_peek(j)) >= '0' && c <= '9') {
        jr_get(j), any = true;
        if (x > 0xFFFFFFFFFFll)
            return jr_fail(j, ZB_BK_ERR_FORMAT);
        x = x * 10 + (c - '0');
    }
    if (!any || c == '.' || c == 'e' || c == 'E')
        return jr_fail(j, ZB_BK_ERR_FORMAT);
    *v = neg ? -x : x;
    return true;
}
static bool jr_skip(jr_t *j) // any value
{
    int c = jr_ws(j);
    if (c == '"')
        return jr_string(j);
    if (c == 't')
        return jr_lit(j, "true");
    if (c == 'f')
        return jr_lit(j, "false");
    if (c == 'n')
        return jr_lit(j, "null");
    if (c == '{' || c == '[') {
        char close = c == '{' ? '}' : ']';
        jr_get(j);
        if (++j->depth > 16)
            return jr_fail(j, ZB_BK_ERR_FORMAT);
        if (jr_ws(j) == close)
            return jr_get(j), j->depth--, true;
        for (;;) {
            if (close == '}' && !(jr_string(j) && jr_expect(j, ':')))
                return false;
            if (!jr_skip(j))
                return false;
            c = jr_ws(j);
            jr_get(j);
            if (c == close)
                return j->depth--, true;
            if (c != ',')
                return jr_fail(j, ZB_BK_ERR_FORMAT);
        }
    }
    int64_t v;
    return jr_num(j, &v);
}
// iterate object members: call with first=true, returns true with the key in j->s, false at '}' or on error
static bool jr_member(jr_t *j, bool *first)
{
    if (*first) {
        *first = false;
        if (!jr_expect(j, '{'))
            return false;
        if (jr_ws(j) == '}')
            return jr_get(j), false;
    } else {
        int c = jr_ws(j);
        jr_get(j);
        if (c == '}')
            return false;
        if (c != ',')
            return jr_fail(j, ZB_BK_ERR_FORMAT);
    }
    return jr_string(j) && jr_expect(j, ':');
}
static bool jr_elem(jr_t *j, bool *first) // array elements, same pattern
{
    if (*first) {
        *first = false;
        if (!jr_expect(j, '['))
            return false;
        if (jr_ws(j) == ']')
            return jr_get(j), false;
        return true;
    }
    int c = jr_ws(j);
    jr_get(j);
    if (c == ']')
        return false;
    return c == ',' ? true : jr_fail(j, ZB_BK_ERR_FORMAT);
}
static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : (c | 32) >= 'a' && (c | 32) <= 'f' ? (c | 32) - 'a' + 10 : -1; }
static bool jr_hex(jr_t *j, uint8_t *o, int n, bool rev) // exactly n bytes of hex (":" separators allowed)
{
    if (!jr_string(j))
        return false;
    uint8_t t[16];
    int k = 0, i = 0;
    for (const char *p = j->s; *p; p++) {
        if (*p == ':')
            continue;
        int a = hexv(p[0]), b = p[1] ? hexv(p[1]) : -1;
        if (a < 0 || b < 0 || k >= n)
            return memset(j->s, 0, sizeof(j->s)), jr_fail(j, ZB_BK_ERR_FORMAT);
        t[k++] = (uint8_t)(a << 4 | b), p++;
    }
    memset(j->s, 0, sizeof(j->s));
    if (k != n)
        return jr_fail(j, ZB_BK_ERR_FORMAT);
    for (i = 0; i < n; i++)
        o[i] = t[rev ? n - 1 - i : i];
    memset(t, 0, sizeof(t));
    return true;
}
static bool jr_range(jr_t *j, int64_t lo, int64_t hi, uint32_t *o)
{
    int64_t v;
    if (!jr_num(j, &v))
        return false;
    if (v < lo || v > hi)
        return jr_fail(j, ZB_BK_ERR_FORMAT);
    *o = (uint32_t)v;
    return true;
}
static bool jr_bool(jr_t *j, bool *o)
{
    int c = jr_ws(j);
    if (c == 't')
        return *o = true, jr_lit(j, "true");
    if (c == 'f')
        return *o = false, jr_lit(j, "false");
    return jr_skip(j); // herdsman: a non-boolean is_child counts as true (o stays)
}
static bool jr_null(jr_t *j)
{
    if (jr_ws(j) != 'n')
        return false;
    return jr_lit(j, "null");
}
static bool rd_u16hex(jr_t *j, uint16_t *o) // "1a2b" BE
{
    uint8_t b[2];
    if (!jr_hex(j, b, 2, true))
        return false;
    *o = (uint16_t)(b[0] | b[1] << 8);
    return true;
}

static bool rd_device(jr_t *j, bk_net_t *n)
{
    bk_dev_t d = {.flags = DV_CHILD};
    bool f = true, has_ieee = false;
    while (jr_member(j, &f)) {
        if (!strcmp(j->s, "nwk_address")) {
            if (!jr_null(j)) {
                if (j->err || !rd_u16hex(j, &d.nwk))
                    return false;
                d.flags |= DV_NWK;
            }
        } else if (!strcmp(j->s, "ieee_address")) {
            if (!jr_hex(j, d.ieee, 8, true))
                return false;
            has_ieee = true;
        } else if (!strcmp(j->s, "is_child")) {
            bool c = true;
            if (!jr_bool(j, &c))
                return false;
            d.flags = (uint8_t)(c ? d.flags | DV_CHILD : d.flags & ~DV_CHILD);
        } else if (!strcmp(j->s, "link_key")) {
            if (jr_null(j))
                continue;
            if (j->err)
                return false;
            bool g = true, hk = false;
            while (jr_member(j, &g)) {
                if (!strcmp(j->s, "key")) {
                    if (!jr_hex(j, d.key, 16, false))
                        return false;
                    hk = true;
                } else if (!strcmp(j->s, "rx_counter")) {
                    if (!jr_range(j, 0, 0xFFFFFFFFll, &d.rx))
                        return false;
                } else if (!strcmp(j->s, "tx_counter")) {
                    if (!jr_range(j, 0, 0xFFFFFFFFll, &d.tx))
                        return false;
                } else if (!jr_skip(j))
                    return false;
            }
            if (j->err || !hk)
                return jr_fail(j, ZB_BK_ERR_FORMAT);
            d.flags |= DV_KEY;
        } else if (!jr_skip(j))
            return false;
    }
    if (j->err || !has_ieee)
        return jr_fail(j, ZB_BK_ERR_FORMAT);
    bk_dev_t *o = dev_add(n);
    if (!o)
        return jr_fail(j, n->ndev >= MAXDEV ? ZB_BK_ERR_TOO_BIG : ZB_BK_ERR_NOMEM);
    *o = d;
    memset(&d, 0, sizeof(d));
    return true;
}

static bool rd_meta(jr_t *j, bk_net_t *n)
{
    bool f = true;
    uint32_t v;
    while (jr_member(j, &f)) {
        if (!strcmp(j->s, "format")) {
            if (!jr_string(j))
                return false;
            if (strcmp(j->s, "zigpy/open-coordinator-backup"))
                return jr_fail(j, ZB_BK_ERR_FORMAT);
            n->has[H_FMT] = true;
        } else if (!strcmp(j->s, "version")) {
            if (!jr_range(j, 0, 255, &v))
                return false;
            if (v != 1)
                return jr_fail(j, ZB_BK_ERR_FORMAT);
            n->has[H_VER] = true;
        } else if (!strcmp(j->s, "internal")) {
            bool g = true;
            while (jr_member(j, &g)) {
                if (strcmp(j->s, "xzg")) {
                    if (!jr_skip(j))
                        return false;
                    continue;
                }
                bool h = true;
                while (jr_member(j, &h)) {
                    char *dst = !strcmp(j->s, "chip") ? n->chip : !strcmp(j->s, "fw") ? n->fw : NULL;
                    if (!dst) {
                        if (!jr_skip(j))
                            return false;
                        continue;
                    }
                    if (!jr_string(j))
                        return false;
                    size_t cap = dst == n->chip ? sizeof(n->chip) : sizeof(n->fw), l = strlen(j->s);
                    l = l < cap - 1 ? l : cap - 1;
                    memcpy(dst, j->s, l), dst[l] = 0;
                }
                if (j->err)
                    return false;
            }
            if (j->err)
                return false;
        } else if (!jr_skip(j))
            return false;
    }
    return !j->err;
}

static bool rd_stack(jr_t *j, bk_net_t *n)
{
    bool f = true;
    while (jr_member(j, &f)) {
        bool zs = !strcmp(j->s, "zstack"), ez = !strcmp(j->s, "ezsp");
        if (!zs && !ez) {
            if (!jr_skip(j))
                return false;
            continue;
        }
        bool g = true;
        while (jr_member(j, &g)) {
            if (zs && !strcmp(j->s, "tclk_seed")) {
                if (!jr_hex(j, n->seed, 16, false))
                    return false;
                n->has_seed = true;
            } else if (ez && !strcmp(j->s, "hashed_tclk")) {
                if (!jr_hex(j, n->htclk, 16, false))
                    return false;
                n->has_htclk = true;
            } else if (!jr_skip(j))
                return false;
        }
        if (j->err)
            return false;
    }
    return !j->err;
}

// whole file -> n. The ext PAN is kept as BE text bytes here (ext[] = file order, reversed later per chip).
static int parse(zb_backup_read_t r, void *c, bk_net_t *n)
{
    jr_t *j = calloc(1, sizeof(jr_t));
    if (!j)
        return ZB_BK_ERR_NOMEM;
    j->r = r, j->c = c;
    bool f = true;
    uint32_t v;
    while (jr_member(j, &f)) {
        const char *k = j->s;
        if (!strcmp(k, "metadata")) {
            if (!rd_meta(j, n))
                break;
        } else if (!strcmp(k, "stack_specific")) {
            if (!rd_stack(j, n))
                break;
        } else if (!strcmp(k, "coordinator_ieee")) {
            if (!jr_hex(j, n->coord, 8, true))
                break;
            n->has[H_IEEE] = true;
        } else if (!strcmp(k, "pan_id")) {
            if (!rd_u16hex(j, &n->pan))
                break;
            n->has[H_PAN] = true;
        } else if (!strcmp(k, "extended_pan_id")) {
            if (!jr_hex(j, n->ext, 8, false))
                break;
            n->has[H_EXT] = true;
        } else if (!strcmp(k, "nwk_update_id")) {
            if (!jr_range(j, 0, 255, &v))
                break;
            n->upd = (uint8_t)v, n->has[H_UPD] = true;
        } else if (!strcmp(k, "security_level")) {
            if (!jr_range(j, 0, 7, &v))
                break;
            n->sec = (uint8_t)v, n->has[H_SEC] = true;
        } else if (!strcmp(k, "channel")) {
            if (!jr_range(j, 11, 26, &v))
                break;
            n->ch = (uint8_t)v, n->has[H_CH] = true;
        } else if (!strcmp(k, "channel_mask")) {
            bool g = true;
            while (jr_elem(j, &g)) {
                if (!jr_range(j, 11, 26, &v))
                    break;
                n->mask |= 1u << v;
            }
            if (j->err)
                break;
        } else if (!strcmp(k, "network_key")) {
            bool g = true;
            while (jr_member(j, &g)) {
                if (!strcmp(j->s, "key")) {
                    if (!jr_hex(j, n->key, 16, false))
                        break;
                    n->has[H_KEY] = true;
                } else if (!strcmp(j->s, "sequence_number")) {
                    if (!jr_range(j, 0, 255, &v))
                        break;
                    n->seq = (uint8_t)v, n->has[H_SEQ] = true;
                } else if (!strcmp(j->s, "frame_counter")) {
                    if (!jr_range(j, 0, 0xFFFFFFFFll, &n->fc))
                        break;
                    n->has[H_FC] = true;
                } else if (!jr_skip(j))
                    break;
            }
            if (j->err)
                break;
        } else if (!strcmp(k, "devices")) {
            bool g = true;
            while (jr_elem(j, &g))
                if (!rd_device(j, n))
                    break;
            if (j->err)
                break;
        } else if (!jr_skip(j))
            break;
    }
    if (!j->err && jr_ws(j) >= 0) // trailing garbage
        j->err = ZB_BK_ERR_FORMAT;
    int e = j->err;
    memset(j, 0, sizeof(*j));
    free(j);
    if (e)
        return e;
    for (int i = H_FMT; i <= H_FC; i++)
        if (!n->has[i])
            return ZB_BK_ERR_FORMAT;
    if (all_is(n->key, 16, 0) || all_is(n->coord, 8, 0) || all_is(n->coord, 8, 0xFF) || n->pan >= 0xFFFF ||
        all_is(n->ext, 8, 0) || all_is(n->ext, 8, 0xFF))
        return ZB_BK_ERR_FORMAT;
    n->mask = chmask_ok(n->mask) | (1u << n->ch); // herdsman: the channel is always in the mask
    return ZB_NV_OK;
}

// ================================================================ TI Z-Stack 3.x.0
static void nib_layout(bool al, bk_nib_t *o)
{
    // u8 x15 (SecurityLevel = #12), TransactionPersistenceTime u16, u8 x3, nwkDevAddress u16, nwkLogicalChannel,
    // nwkCoordAddress u16, nwkCoordExtAddress[8], nwkPanId u16, nwkState, channelList u32, u8 x4, u32 x2, nodeDepth,
    // extendedPANID[8], nwkKeyLoaded, keyDescriptor[17] x2, u8 x9, nwkManagerAddr u16, nwkTotalTransmissions u16,
    // nwkUpdateId (herdsman structs/entries/nib.ts)
    static const char t[] = "bbbbbbbbbbbbbbbwbbbwbw8wbl" "bbbbllb8bkkbbbbbbbbbwwb";
    int off = 0;
    for (int i = 0; t[i]; i++) {
        char c = t[i];
        if (al && (c == 'w' || c == 'l'))
            off += off & 1;
        if (i == 12) o->sec = (uint8_t)off;
        if (i == 19) o->devaddr = (uint8_t)off;
        if (i == 20) o->ch = (uint8_t)off;
        if (i == 23) o->pan = (uint8_t)off;
        if (i == 25) o->chlist = (uint8_t)off;
        if (i == 33) o->ext = (uint8_t)off;
        if (i == 48) o->upd = (uint8_t)off;
        off += c == 'b' ? 1 : c == 'w' ? 2 : c == 'l' ? 4 : c == '8' ? 8 : 17;
    }
    if (al)
        off += off & 1;
    o->len = (uint8_t)off;
}
static void tbl_layout(bool al, bk_tbl_t *o)
{
    o->am_nwk = al ? 2 : 1, o->am_ext = al ? 4 : 3, o->am_len = al ? 12 : 11;
    o->sm_len = al ? 6 : 5;
    o->tc_len = al ? 20 : 19;
    o->smat_len = 12;
}

static int ex_len(const zb_radio_cmd_t *t, uint16_t item, uint16_t sub)
{
    uint8_t q[5] = {BK_SYSID_ZSTACK, (uint8_t)item, (uint8_t)(item >> 8), (uint8_t)sub, (uint8_t)(sub >> 8)}, r[8];
    int n = t->request(t->ctx, BK_MT_SYS_NV_LENGTH, q, 5, r, sizeof(r), 1500);
    return n < 4 ? -1 : (int)mt_le32(r);
}
static int ex_read(const zb_radio_cmd_t *t, uint16_t item, uint16_t sub, uint8_t *d, int len)
{
    uint8_t q[8] = {BK_SYSID_ZSTACK, (uint8_t)item, (uint8_t)(item >> 8), (uint8_t)sub, (uint8_t)(sub >> 8), 0, 0,
                    (uint8_t)len},
            r[MT_MAX_DATA];
    int n = t->request(t->ctx, MT_SYS_NV_READ, q, 8, r, sizeof(r), 1500);
    if (n < 2 || r[0] || r[1] != len || n < 2 + len)
        return -1;
    memcpy(d, r + 2, len);
    memset(r, 0, sizeof(r));
    return len;
}
static int ex_write(const zb_radio_cmd_t *t, uint16_t item, uint16_t sub, const uint8_t *d, int len)
{
    uint8_t q[8 + 64], r[4];
    if (len > 64)
        return -1;
    q[0] = BK_SYSID_ZSTACK, q[1] = (uint8_t)item, q[2] = (uint8_t)(item >> 8), q[3] = (uint8_t)sub;
    q[4] = (uint8_t)(sub >> 8), q[5] = q[6] = 0, q[7] = (uint8_t)len;
    memcpy(q + 8, d, len);
    int n = t->request(t->ctx, MT_SYS_NV_WRITE, q, (size_t)(8 + len), r, sizeof(r), 2000);
    memset(q, 0, sizeof(q));
    return n >= 1 && !r[0] ? 0 : -1;
}
// entries of an extended table (all subids with a length), capacity in *cap; entry length checked
static int ex_count(const zb_radio_cmd_t *t, uint16_t item, int elen)
{
    int i = 0;
    for (; i < BK_TABLE_MAX; i++) {
        int l = ex_len(t, item, (uint16_t)i);
        if (l < 0)
            return -1;
        if (l == 0)
            break;
        if (l != elen)
            return -2;
    }
    return i;
}

typedef struct {
    bk_nib_t nib;
    bk_tbl_t tb;
    int am, tc, akd, smat, sm; // capacities
    int smlen;                 // security manager item length
} ti_tpl_t;

// what this chip holds: NIB (alignment), Z-Stack 3.x.0 extended tables. Fills fw. UNSUPPORTED = 3.0.x / 1.2.
static int ti_template(const zb_radio_cmd_t *t, ti_tpl_t *p, uint8_t *nib, int *nlen)
{
    memset(p, 0, sizeof(*p));
    int n = zr_znp_nv_read(t, BK_NV_NIB, nib, MT_MAX_DATA);
    if (n == ZR_NV_IOERR)
        return ZB_NV_ERR_IO;
    bk_nib_t a, u;
    nib_layout(true, &a), nib_layout(false, &u);
    bool al = n == a.len;
    if (n != a.len && n != u.len)
        return ZB_NV_ERR_NO_NETWORK; // no NIB (never started) or unknown layout
    p->nib = al ? a : u;
    tbl_layout(al, &p->tb);
    *nlen = n;
    if ((p->am = ex_count(t, BK_EX_ADDRMGR, p->tb.am_len)) < 0)
        return p->am == -1 ? ZB_NV_ERR_IO : ZB_NV_ERR_UNSUPPORTED;
    if (!p->am)
        return ZB_NV_ERR_UNSUPPORTED; // no extended items: Z-Stack 3.0.x / 1.2 (legacy tables) - not handled here
    if ((p->smat = ex_count(t, BK_EX_NWK_SEC_MATERIAL, p->tb.smat_len)) < 1 ||
        (p->akd = ex_count(t, BK_EX_APS_KEY_DATA, 24)) < 0 || (p->tc = ex_count(t, BK_EX_TCLK_TABLE, p->tb.tc_len)) < 0)
        return ZB_NV_ERR_UNSUPPORTED;
    uint8_t sm[MT_MAX_DATA];
    p->smlen = zr_znp_nv_read(t, BK_NV_APS_LINK_KEY_TABLE, sm, sizeof(sm));
    p->sm = p->smlen >= 2 ? (p->smlen - 2) / p->tb.sm_len : 0;
    return ZB_NV_OK;
}

static int ti_backup(const zb_radio_cmd_t *t, bk_net_t *n, zb_nv_progress_t cb, void *pc)
{
    uint8_t nib[MT_MAX_DATA], b[64];
    int nl, e;
    ti_tpl_t p;
    prog(cb, pc, 5, "nib");
    zb_nv_net_t s = {0};
    if ((e = zb_nv_net_state(ZB_RADIO_ZSTACK, t, &s)))
        return e;
    if (s.kind == ZB_NV_NET_NONE)
        return ZB_NV_ERR_NO_NETWORK;
    if ((e = ti_template(t, &p, nib, &nl)))
        return e;
    strcpy(n->chip, "ti"), strcpy(n->fw, "zstack3x0");
    if (zr_znp_dev_state(t, n->coord) < 0)
        return ZB_NV_ERR_IO;
    n->pan = mt_le16(nib + p.nib.pan), n->ch = nib[p.nib.ch], n->mask = chmask_ok(mt_le32(nib + p.nib.chlist));
    n->sec = nib[p.nib.sec], n->upd = nib[p.nib.upd];
    memcpy(n->ext, nib + p.nib.ext, 8);
    if (n->ch < 11 || n->ch > 26 || n->pan == 0xFFFF)
        return ZB_NV_ERR_NO_NETWORK;
    prog(cb, pc, 15, "keys");
    if (zr_znp_nv_read(t, BK_NV_ACTIVE_KEY, b, sizeof(b)) < 17)
        return ZB_NV_ERR_IO;
    n->seq = b[0];
    memcpy(n->key, b + 1, 16);
    if (all_is(n->key, 16, 0))
        return ZB_NV_ERR_NO_NETWORK;
    if (zr_znp_nv_read(t, BK_NV_TCLK_SEED, n->seed, 16) == 16)
        n->has_seed = true;
    // frame counter: entry with our ext PAN, else the generic FF.. one (herdsman), else 1250
    bool found = false, gen = false;
    uint32_t gfc = BK_FC_DEFAULT;
    for (int i = 0; i < p.smat && !found; i++) {
        if (ex_read(t, BK_EX_NWK_SEC_MATERIAL, (uint16_t)i, b, p.tb.smat_len) < 0)
            return ZB_NV_ERR_IO;
        if (!memcmp(b + 4, n->ext, 8))
            n->fc = mt_le32(b), found = true;
        else if (!gen && all_is(b + 4, 8, 0xFF))
            gfc = mt_le32(b), gen = true;
    }
    if (!found)
        n->fc = gfc;
    prog(cb, pc, 25, "devices");
    uint8_t sm[MT_MAX_DATA];
    int sml = zr_znp_nv_read(t, BK_NV_APS_LINK_KEY_TABLE, sm, sizeof(sm));
    int nsm = sml >= 2 ? (sml - 2) / p.tb.sm_len : 0;
    for (int i = 0; i < p.am; i++) {
        prog(cb, pc, 25 + 60 * i / p.am, "devices");
        if (ex_read(t, BK_EX_ADDRMGR, (uint16_t)i, b, p.tb.am_len) < 0)
            return ZB_NV_ERR_IO;
        uint8_t user = b[0], *ex = b + p.tb.am_ext;
        if (!user || user == 0xFF || all_is(ex, 8, 0) || all_is(ex, 8, 0xFF) || !(user & (BK_AM_ASSOC | BK_AM_SECURITY)))
            continue;
        bk_dev_t *d = dev_add(n);
        if (!d)
            return n->ndev >= MAXDEV ? ZB_BK_ERR_TOO_BIG : ZB_BK_ERR_NOMEM;
        memcpy(d->ieee, ex, 8);
        d->nwk = mt_le16(b + p.tb.am_nwk);
        d->flags = (uint8_t)((user & BK_AM_ASSOC ? DV_CHILD : 0) | (d->nwk < 0xFFF8 ? DV_NWK : 0));
        int smi = -1;
        for (int k = 0; k < nsm; k++) {
            const uint8_t *s2 = sm + 2 + k * p.tb.sm_len;
            uint16_t ami = mt_le16(s2);
            if (ami == i && !(ami == 0 && s2[4] == 0))
                smi = k;
        }
        uint8_t kd[24];
        if (smi >= 0) { // unique APS key
            uint16_t kid = mt_le16(sm + 2 + smi * p.tb.sm_len + 2);
            if (kid < p.akd && ex_read(t, BK_EX_APS_KEY_DATA, kid, kd, 24) == 24 && !all_is(kd, 16, 0)) {
                memcpy(d->key, kd, 16), d->tx = mt_le32(kd + 16), d->rx = mt_le32(kd + 20);
                d->flags |= DV_KEY;
            }
        } else if (n->has_seed) { // seed-derived TCLK: key = seed rotated by shift, XOR IEEE (LE)
            for (int k = 0; k < p.tc; k++) {
                uint8_t tc[24];
                if (ex_read(t, BK_EX_TCLK_TABLE, (uint16_t)k, tc, p.tb.tc_len) < 0)
                    return ZB_NV_ERR_IO;
                if (memcmp(tc + 8, ex, 8))
                    continue;
                int sh = tc[18] & 0x0F;
                for (int q = 0; q < 16; q++)
                    d->key[q] = (uint8_t)(n->seed[(q + sh) % 16] ^ ex[q % 8]);
                d->tx = mt_le32(tc), d->rx = mt_le32(tc + 4), d->flags |= DV_KEY;
                break;
            }
        }
        memset(kd, 0, sizeof(kd));
    }
    memset(b, 0, sizeof(b)), memset(nib, 0, sizeof(nib));
    return ZB_NV_OK;
}

static uint32_t fc_add(uint32_t v, uint32_t m) { return v > 0xFFFFFFFFu - m ? 0xFFFFFFFFu : v + m; }
// EmberZNet keeps the outgoing NWK frame counter in units of 4096 (NONCE_COUNTER token = counter >> 12; after a reset
// the counter is token << 12 | 1). A counter written with setValue is persisted rounded DOWN (.86 7.4.5: 502500 came
// back as 499713). So write ceil(fc / 4096) units: the counter after any reset is then >= fc, never lower.
// Saturates at 0xFFFFF units (0xFFFFF001 after a reset): the most the token can hold.
uint32_t zr_bk_fc_units(uint32_t fc) { return fc > 0xFFFFF000u ? 0xFFFFFu : (fc >> 12) + ((fc & 0xFFFu) != 0); }

static int ti_restore(const zb_radio_cmd_t *t, bk_net_t *n, uint32_t margin, zb_nv_progress_t cb, void *pc)
{
    uint8_t nib[MT_MAX_DATA], b[64], ext_le[8];
    int nl, e;
    ti_tpl_t p;
    rev8(ext_le, n->ext);
    // clean template: clear state + start once (the stack forms a throw-away network: NIB and tables exist and are
    // laid out by this firmware), then stop it again with a reset
    prog(cb, pc, 5, "prepare");
    if (zr_znp_clear_reset(t))
        return ZB_NV_ERR_IO;
    if (zr_znp_start(t))
        return ZB_NV_ERR_RADIO;
    if (zr_znp_reset(t))
        return ZB_NV_ERR_IO;
    if ((e = ti_template(t, &p, nib, &nl)))
        return e == ZB_NV_ERR_NO_NETWORK ? ZB_NV_ERR_RADIO : e;
    // capacities first: fail before writing anything
    int need_am = 0, need_sm = 0, need_tc = 0;
    for (int i = 0; i < n->ndev; i++) {
        const bk_dev_t *d = &n->dev[i];
        if (!(d->flags & (DV_CHILD | DV_KEY)))
            continue; // herdsman skips these
        need_am++;
        if (d->flags & DV_KEY) {
            bool seeded = false;
            if (n->has_seed)
                for (int sh = 0; sh < 16 && !seeded; sh++) {
                    seeded = true;
                    for (int q = 0; q < 16 && seeded; q++)
                        seeded = d->key[q] == (uint8_t)(n->seed[(q + sh) % 16] ^ d->ieee[q % 8]);
                }
            seeded ? need_tc++ : need_sm++;
        }
    }
    if (need_am > p.am || need_tc > p.tc || need_sm > p.sm || need_sm > p.akd)
        return ZB_BK_ERR_TOO_BIG;
    prog(cb, pc, 20, "network");
    uint32_t fc = fc_add(n->fc, margin);
    mt_put16(nib + p.nib.pan, n->pan);
    mt_put32(nib + p.nib.chlist, n->mask);
    nib[p.nib.ch] = n->ch, nib[p.nib.sec] = n->sec, nib[p.nib.upd] = n->upd;
    memcpy(nib + p.nib.ext, ext_le, 8);
    if (zr_znp_nv_write(t, BK_NV_NIB, nib, nl))
        return ZB_NV_ERR_RADIO;
    b[0] = n->seq;
    memcpy(b + 1, n->key, 16);
    if (zr_znp_nv_write(t, BK_NV_ACTIVE_KEY, b, 17) || zr_znp_nv_write(t, BK_NV_ALTERN_KEY, b, 17))
        return ZB_NV_ERR_RADIO;
    if (n->has_seed && zr_znp_nv_write(t, BK_NV_TCLK_SEED, n->seed, 16))
        return ZB_NV_ERR_RADIO;
    // configuration items too (zigpy-znp write_network_info): without them ZDO_STARTUP_FROM_APP forms a new
    // network from the config (PAN / key of the throw-away network) instead of resuming the NIB (seen on CC2652P7)
    uint8_t cfg[4], on = 1;
    mt_put16(cfg, n->pan);
    if (zr_znp_nv_write(t, BK_NV_PANID, cfg, 2) || zr_znp_nv_write(t, BK_NV_EXT_PAN_ID, ext_le, 8) ||
        zr_znp_nv_write(t, BK_NV_APS_USE_EXT_PANID, ext_le, 8) || zr_znp_nv_write(t, BK_NV_PRECFGKEY, n->key, 16) ||
        zr_znp_nv_write(t, BK_NV_CHANLIST, (mt_put32(cfg, n->mask), cfg), 4) ||
        zr_znp_nv_write(t, BK_NV_BDB_ON_NETWORK, &on, 1))
        return ZB_NV_ERR_RADIO;
    for (int i = 0; i < p.smat; i++) { // first = our ext PAN, last = generic, rest empty
        memset(b, 0, p.tb.smat_len);
        if (i == 0 || i == p.smat - 1) {
            mt_put32(b, fc);
            if (i == 0)
                memcpy(b + 4, ext_le, 8);
            else
                memset(b + 4, 0xFF, 8);
        }
        if (ex_write(t, BK_EX_NWK_SEC_MATERIAL, (uint16_t)i, b, p.tb.smat_len))
            return ZB_NV_ERR_RADIO;
    }
    prog(cb, pc, 35, "devices");
    uint8_t sm[MT_MAX_DATA] = {0};
    for (int k = 0; k < p.sm; k++)
        mt_put16(sm + 2 + k * p.tb.sm_len, 0xFFFE); // empty security manager entry
    int am = 0, tc = 0, akd = 0, smu = 0;
    for (int i = 0; i < n->ndev; i++) {
        const bk_dev_t *d = &n->dev[i];
        if (!(d->flags & (DV_CHILD | DV_KEY)))
            continue;
        prog(cb, pc, 35 + 40 * i / (n->ndev ? n->ndev : 1), "devices");
        uint8_t user = d->flags & DV_CHILD ? BK_AM_ASSOC : 0;
        if (d->flags & DV_KEY) {
            user |= BK_AM_SECURITY;
            int shift = -1;
            if (n->has_seed)
                for (int sh = 0; sh < 16 && shift < 0; sh++) {
                    bool ok = true;
                    for (int q = 0; q < 16 && ok; q++)
                        ok = d->key[q] == (uint8_t)(n->seed[(q + sh) % 16] ^ d->ieee[q % 8]);
                    if (ok)
                        shift = sh;
                }
            memset(b, 0, sizeof(b));
            if (shift >= 0) {
                mt_put32(b, fc_add(d->tx, margin)), mt_put32(b + 4, d->rx);
                memcpy(b + 8, d->ieee, 8);
                b[16] = 2 /* ZG_VERIFIED_KEY */, b[17] = 0, b[18] = (uint8_t)shift;
                if (ex_write(t, BK_EX_TCLK_TABLE, (uint16_t)tc++, b, p.tb.tc_len))
                    return ZB_NV_ERR_RADIO;
            } else {
                memcpy(b, d->key, 16), mt_put32(b + 16, fc_add(d->tx, margin)), mt_put32(b + 20, d->rx);
                if (ex_write(t, BK_EX_APS_KEY_DATA, (uint16_t)akd, b, 24))
                    return ZB_NV_ERR_RADIO;
                uint8_t *s2 = sm + 2 + smu++ * p.tb.sm_len;
                mt_put16(s2, (uint16_t)am), mt_put16(s2 + 2, (uint16_t)akd++), s2[4] = 1; // AuthenticatedCBCK
            }
        }
        memset(b, 0xFF, p.tb.am_len);
        b[0] = user;
        mt_put16(b + p.tb.am_nwk, d->flags & DV_NWK ? d->nwk : 0xFFFF);
        memcpy(b + p.tb.am_ext, d->ieee, 8);
        if (ex_write(t, BK_EX_ADDRMGR, (uint16_t)am++, b, p.tb.am_len))
            return ZB_NV_ERR_RADIO;
    }
    prog(cb, pc, 75, "tables");
    memset(b, 0xFF, sizeof(b));
    for (int i = am; i < p.am; i++)
        if (ex_write(t, BK_EX_ADDRMGR, (uint16_t)i, b, p.tb.am_len))
            return ZB_NV_ERR_RADIO;
    memset(b, 0, sizeof(b));
    for (int i = tc; i < p.tc; i++)
        if (ex_write(t, BK_EX_TCLK_TABLE, (uint16_t)i, b, p.tb.tc_len))
            return ZB_NV_ERR_RADIO;
    for (int i = akd; i < p.akd; i++)
        if (ex_write(t, BK_EX_APS_KEY_DATA, (uint16_t)i, b, 24))
            return ZB_NV_ERR_RADIO;
    if (p.smlen >= 2) {
        mt_put16(sm, (uint16_t)smu);
        if (zr_znp_nv_write(t, BK_NV_APS_LINK_KEY_TABLE, sm, p.smlen))
            return ZB_NV_ERR_RADIO;
    }
    memset(sm, 0, sizeof(sm)), memset(b, 0, sizeof(b));
    prog(cb, pc, 85, "ieee");
    uint8_t act[8];
    if (zr_znp_dev_state(t, act) < 0)
        return ZB_NV_ERR_IO;
    static const uint8_t so = 0;
    if (zr_znp_nv_write(t, BK_NV_STARTUP_OPTION, &so, 1))
        return ZB_NV_ERR_RADIO;
    if (memcmp(act, n->coord, 8)) { // coordinator IEEE through the NV override (zb_ieee.h), resets the chip
        e = zb_ieee_write(ZB_RADIO_ZSTACK, t, ZB_IEEE_NV, n->coord, n->coord, ZB_IEEE_CONFIRM, 0, ZB_IEEE_ALLOW_NETWORK);
        if (e)
            return e;
    } else if (zr_znp_reset(t))
        return ZB_NV_ERR_IO;
    prog(cb, pc, 92, "verify");
    zb_nv_net_t s = {0};
    if ((e = zb_nv_net_state(ZB_RADIO_ZSTACK, t, &s)))
        return e;
    if (s.kind == ZB_NV_NET_NONE || s.pan != n->pan || s.channel != n->ch || memcmp(s.ext, ext_le, 8))
        return ZB_NV_ERR_VERIFY;
    n->fc = fc;
    return ZB_NV_OK;
}

// ================================================================ Silabs EZSP
// Frame differences by EZSP protocol version (frame format: legacy header < v8, extended v8+; zb_radio_ezsp.c):
//                          v8..v12 (EmberZNet 6.x)          v13 (7.4.x)                     v14+ (8.x, 9.x)
//  status width            EmberStatus u8                   u8 (sl_status u32 in sec-man)   sl_status u32 everywhere
//  network key / TC key    getKey 0x006A (EmberKeyStruct)   exportKey 0x0114: key, status   exportKey: status, key
//  key seq / NWK counter   from getKey                      getNetworkKeyInfo 0x0116        getNetworkKeyInfo
//  key table               getKeyTableEntry 0x0071          exportLinkKeyByIndex 0x010F:    exportLinkKeyByIndex: status,
//                                                           eui key meta status (40 bytes)  context[18] key meta (50)
//  link key import         addOrUpdateKeyTableEntry 0x0066  importLinkKey 0x010E            importLinkKey
//  getConfigurationValue   EzspStatus u8 + u16              EzspStatus u8 + u16             sl_status u32 + u16
//  stackStatus NETWORK_UP  0x90                             0x90                            0x15 (DOWN 0x16)
// Restore = setInitialSecurityState (preconfigured key = hashed TC key, NO_FRAME_COUNTER_RESET) + setValue
// NWK_FRAME_COUNTER (0x23) + formNetwork + key import. formNetwork ignores the update id and channel list; with the token
// interface (getTokenData / setTokenData, v13+ when the NCP has the library) NETWORK_MANAGEMENT, NONCE_COUNTER and,
// for another coordinator IEEE, RESTORED_EUI64 + TRUST_CENTER are patched. Bench (2026-12-30): v13 (7.4.5, with and
// without tokens), v18 (8.2.2), v19 (9.1.0) measured; v8..v12 only from the EZSP reference (host test canned frames).
static int ez_st(const zb_radio_cmd_t *t, const uint8_t *r, int n) { return zr_ezsp_status(t, r, n, NULL); }
static int ez_value(const zb_radio_cmd_t *t, uint8_t id, uint8_t *v, int max) // getValue -> length or -1
{
    uint8_t r[40];
    int w, n = t->request(t->ctx, BK_EZSP_GET_VALUE, &id, 1, r, sizeof(r), 1500);
    if (zr_ezsp_status(t, r, n, &w) != 0 || n < w + 1 || r[w] > max || n < w + 1 + r[w])
        return -1;
    memcpy(v, r + w + 1, r[w]);
    return r[w];
}
static int ez_set_value(const zb_radio_cmd_t *t, uint8_t id, const uint8_t *v, int len)
{
    uint8_t q[8] = {id, (uint8_t)len}, r[8];
    memcpy(q + 2, v, len);
    return ez_st(t, r, t->request(t->ctx, BK_EZSP_SET_VALUE, q, (size_t)(2 + len), r, sizeof(r), 1500));
}
// exportKey (v13+): context {type, index, derived u16, eui[8], nwk idx, flags, alg u32}; v13 key+status, v14 status+key
static int ez_export(const zb_radio_cmd_t *t, uint8_t type, uint8_t idx, uint8_t key[16])
{
    uint8_t q[18] = {type, idx}, r[40];
    int n = t->request(t->ctx, BK_EZSP_EXPORT_KEY, q, sizeof(q), r, sizeof(r), 2000);
    if (n < 20)
        return -1;
    const uint8_t *st = t->ezsp_ver == 13 ? r + 16 : r, *k = t->ezsp_ver == 13 ? r : r + 4;
    if (mt_le32(st))
        return -1;
    memcpy(key, k, 16);
    memset(r, 0, sizeof(r));
    return 0;
}
// < v13 getKey(type) -> status, EmberKeyStruct {bitmask u16, type, key[16], outFC u32, inFC u32, seq, eui[8]}
static int ez_getkey(const zb_radio_cmd_t *t, uint8_t type, uint8_t key[16], uint32_t *fc, uint8_t *seq)
{
    uint8_t r[48];
    int n = t->request(t->ctx, BK_EZSP_GET_KEY, &type, 1, r, sizeof(r), 2000);
    if (n < 29 || r[0])
        return -1;
    memcpy(key, r + 4, 16);
    if (fc)
        *fc = mt_le32(r + 20);
    if (seq)
        *seq = r[28];
    memset(r, 0, sizeof(r));
    return 0;
}
// get: d (max len) -> token size; set: d[len] -> 0. -1 on error.
static int ez_tok(const zb_radio_cmd_t *t, uint16_t id, uint32_t key, uint8_t *d, int len)
{
    uint8_t q[8 + 4 + 40], r[64];
    mt_put32(q, key), mt_put32(q + 4, 0);
    int w, n;
    if (id == BK_EZSP_GET_TOKEN_DATA) {
        n = t->request(t->ctx, id, q, 8, r, sizeof(r), 2000);
        int st = zr_ezsp_status(t, r, n, &w), sz = n >= w + 4 ? (int)mt_le32(r + w) : -1;
        if (st || sz < 0 || sz > len || n < w + 4 + sz)
            return -1;
        memcpy(d, r + w + 4, sz);
        memset(r, 0, sizeof(r));
        return sz;
    }
    mt_put32(q + 8, (uint32_t)len), memcpy(q + 12, d, len);
    n = t->request(t->ctx, id, q, (size_t)(12 + len), r, sizeof(r), 3000);
    return ez_st(t, r, n) ? -1 : 0;
}

// getConfigurationValue(KEY_TABLE_SIZE): status (EzspStatus u8 up to v13, sl_status u32 from v14) + u16 value
static int ez_key_table_size(const zb_radio_cmd_t *t)
{
    uint8_t cq = BK_EZSP_CONFIG_KEY_TABLE_SIZE, r[16];
    int w, m = t->request(t->ctx, BK_EZSP_GET_CONFIG, &cq, 1, r, sizeof(r), 1500);
    return zr_ezsp_status(t, r, m, &w) == 0 && m >= w + 2 ? mt_le16(r + w) : 0;
}

static int ez_backup(const zb_radio_cmd_t *t, bk_net_t *n, zb_nv_progress_t cb, void *pc)
{
    uint8_t r[64];
    int w, e;
    if (!t->ezsp_ver)
        return ZB_NV_ERR_UNSUPPORTED;
    prog(cb, pc, 5, "network");
    zb_nv_net_t s = {0};
    if ((e = zb_nv_net_state(ZB_RADIO_EZSP, t, &s))) // networkInit: brings a stored network up
        return e;
    if (s.kind == ZB_NV_NET_NONE)
        return ZB_NV_ERR_NO_NETWORK;
    int m = t->request(t->ctx, BK_EZSP_GET_NETWORK_PARAMS, NULL, 0, r, sizeof(r), 1500);
    // status, nodeType, ext[8], pan u16, txPower, channel, joinMethod, managerId u16, updateId, channels u32
    if (zr_ezsp_status(t, r, m, &w) || m < w + 21)
        return ZB_NV_ERR_NO_NETWORK;
    if (r[w] != 1) // EMBER_COORDINATOR
        return ZB_NV_ERR_NO_NETWORK;
    snprintf(n->chip, sizeof(n->chip), "silabs"), snprintf(n->fw, sizeof(n->fw), "ezsp%u", t->ezsp_ver);
    memcpy(n->ext, r + w + 1, 8);
    n->pan = mt_le16(r + w + 9), n->ch = r[w + 12], n->upd = r[w + 16], n->mask = chmask_ok(mt_le32(r + w + 17));
    n->sec = 5;
    zb_ieee_info_t ii;
    if ((e = zb_ieee_read(ZB_RADIO_EZSP, t, &ii)))
        return e;
    memcpy(n->coord, ii.active, 8);
    prog(cb, pc, 30, "keys");
    if (t->ezsp_ver >= 13) {
        if (ez_export(t, 1 /* NETWORK */, 0, n->key))
            return ZB_NV_ERR_RADIO;
        if (!ez_export(t, 2 /* TC_LINK */, 0, n->htclk) && !all_is(n->htclk, 16, 0))
            n->has_htclk = true;
        // getNetworkKeyInfo: status u32, {keySet, altSet, seq, altSeq, frameCounter u32}
        m = t->request(t->ctx, BK_EZSP_GET_NWK_KEY_INFO, NULL, 0, r, sizeof(r), 1500);
        if (m >= 12 && !mt_le32(r))
            n->seq = r[6], n->fc = mt_le32(r + 8);
        else { // no key info: the frame counter value, sequence 0
            uint8_t v[4];
            if (ez_value(t, BK_EZSP_VALUE_NWK_FRAME_COUNTER, v, 4) != 4)
                return ZB_NV_ERR_RADIO;
            n->fc = mt_le32(v);
        }
    } else {
        if (ez_getkey(t, 3 /* CURRENT_NETWORK_KEY */, n->key, &n->fc, &n->seq))
            return ZB_NV_ERR_RADIO;
        if (!ez_getkey(t, 1 /* TRUST_CENTER_LINK_KEY */, n->htclk, NULL, NULL))
            n->has_htclk = true;
    }
    if (all_is(n->key, 16, 0))
        return ZB_NV_ERR_UNSUPPORTED; // key not exportable (secure storage without export)
    prog(cb, pc, 50, "devices");
    int ks = ez_key_table_size(t);
    for (int i = 0; i < ks && i < 64; i++) {
        uint8_t ix = (uint8_t)i, eui[8], key[16];
        uint32_t tx, rx;
        m = t->request(t->ctx, t->ezsp_ver >= 13 ? BK_EZSP_EXPORT_LINK_KEY_IDX : BK_EZSP_GET_KEY_TABLE_ENTRY, &ix, 1, r,
                       sizeof(r), 1500);
        if (t->ezsp_ver >= 14) { // v14+ (seen on v18): status u32, sec-man context[18] {type, index, derived u16,
            // eui[8], network index, flags, alg u32}, key[16], metadata {bitmask u16, out u32, in u32, ttl u16} = 50
            if (m < 50 || mt_le32(r))
                continue;
            memcpy(eui, r + 8, 8), memcpy(key, r + 22, 16), tx = mt_le32(r + 40), rx = mt_le32(r + 44);
        } else if (t->ezsp_ver == 13) { // v13 (seen on 7.4.5): eui[8] key[16] metadata[12] status u32 = 40
            if (m < 40 || mt_le32(r + 36))
                continue;
            memcpy(eui, r, 8), memcpy(key, r + 8, 16), tx = mt_le32(r + 26), rx = mt_le32(r + 30);
        } else {
            if (m < 37 || r[0])
                continue;
            memcpy(key, r + 4, 16), tx = mt_le32(r + 20), rx = mt_le32(r + 24), memcpy(eui, r + 29, 8);
        }
        memset(r, 0, sizeof(r));
        if (all_is(eui, 8, 0) || all_is(eui, 8, 0xFF) || all_is(key, 16, 0) || dev_find(n, eui))
            continue;
        bk_dev_t *d = dev_add(n);
        if (!d)
            return n->ndev >= MAXDEV ? ZB_BK_ERR_TOO_BIG : ZB_BK_ERR_NOMEM;
        memcpy(d->ieee, eui, 8), memcpy(d->key, key, 16), d->tx = tx, d->rx = rx, d->flags = DV_KEY;
        memset(key, 0, sizeof(key));
    }
    return ZB_NV_OK;
}

static int ez_restore(const zb_radio_cmd_t *t, bk_net_t *n, uint32_t margin, zb_nv_progress_t cb, void *pc)
{
    uint8_t q[48], r[48];
    int e, m;
    if (t->ezsp_ver < 8)
        return ZB_NV_ERR_UNSUPPORTED;
    zb_ieee_info_t ii;
    if ((e = zb_ieee_read(ZB_RADIO_EZSP, t, &ii)))
        return e;
    bool ieee_change = memcmp(ii.active, n->coord, 8) != 0;
    if (ieee_change && !ii.can_nv)
        return ZB_NV_ERR_UNSUPPORTED; // other IEEE and no token interface: the address can not be restored
    int keys = 0;
    for (int i = 0; i < n->ndev; i++)
        keys += !!(n->dev[i].flags & DV_KEY);
    int ks = ez_key_table_size(t);
    if (keys > ks)
        return ZB_BK_ERR_TOO_BIG;
    prog(cb, pc, 10, "leave");
    if ((e = zb_nv_erase(ZB_RADIO_EZSP, t, ZB_NV_ERASE_QUICK, ZB_NV_CONFIRM_ERASE, NULL, NULL)))
        return e;
    prog(cb, pc, 25, "security");
    m = t->request(t->ctx, BK_EZSP_CLEAR_KEY_TABLE, NULL, 0, r, sizeof(r), 2000);
    t->request(t->ctx, BK_EZSP_CLEAR_TRANSIENT, NULL, 0, r, sizeof(r), 2000);
    uint32_t fc = fc_add(n->fc, margin);
    mt_put16(q, BK_SEC_BITS);
    if (n->has_htclk)
        memcpy(q + 2, n->htclk, 16);
    else
        for (int i = 0; i < 16; i += 4)
            mt_put32(q + 2 + i, bk_rand()); // as herdsman / zigpy when the backup has none (Z-Stack source)
    memcpy(q + 18, n->key, 16);
    q[34] = n->seq;
    memset(q + 35, 0, 8); // trust center = us
    m = t->request(t->ctx, BK_EZSP_SET_INITIAL_SECURITY, q, 43, r, sizeof(r), 3000);
    memset(q, 0, sizeof(q));
    if (ez_st(t, r, m))
        return ZB_NV_ERR_RADIO;
    uint8_t v[4];
    fc = zr_bk_fc_units(fc) << 12; // a multiple of 4096 >= fc: survives the stack's round-down (see zr_bk_fc_units)
    mt_put32(v, fc);
    if (ez_set_value(t, BK_EZSP_VALUE_NWK_FRAME_COUNTER, v, 4))
        return ZB_NV_ERR_RADIO;
    prog(cb, pc, 40, "form");
    // extendedPanId[8] panId txPower channel joinMethod nwkManagerId updateId channels
    memcpy(q, n->ext, 8);
    mt_put16(q + 8, n->pan);
    q[10] = 0, q[11] = n->ch, q[12] = 0;
    mt_put16(q + 13, 0);
    q[15] = n->upd;
    mt_put32(q + 16, n->mask);
    m = t->request(t->ctx, BK_EZSP_FORM_NETWORK, q, 20, r, sizeof(r), 10000);
    if (ez_st(t, r, m))
        return ZB_NV_ERR_RADIO;
    bool up = false;
    uint16_t id;
    for (int64_t dl = zr_now_ms() + 10000; zr_now_ms() < dl && !up;) {
        int k = t->next(t->ctx, &id, r, sizeof(r), 500);
        up = k > 0 && id == BK_EZSP_STACK_STATUS && r[0] == (t->ezsp_ver >= 14 ? 0x15 : 0x90); // NETWORK_UP
    }
    if (!up)
        return ZB_NV_ERR_TIMEOUT;
    v[0] = 1;
    ez_set_value(t, BK_EZSP_VALUE_STACK_TOKEN_WRITING, v, 1);
    prog(cb, pc, 60, "keys");
    int ix = 0;
    for (int i = 0; i < n->ndev; i++) {
        const bk_dev_t *d = &n->dev[i];
        if (!(d->flags & DV_KEY))
            continue;
        if (t->ezsp_ver >= 13) { // importLinkKey(index, eui, key) -> status u32
            q[0] = (uint8_t)ix++, memcpy(q + 1, d->ieee, 8), memcpy(q + 9, d->key, 16);
            m = t->request(t->ctx, BK_EZSP_IMPORT_LINK_KEY, q, 25, r, sizeof(r), 2000);
        } else { // addOrUpdateKeyTableEntry(eui, linkKey=true, key)
            memcpy(q, d->ieee, 8), q[8] = 1, memcpy(q + 9, d->key, 16);
            m = t->request(t->ctx, BK_EZSP_ADD_UPDATE_KEY, q, 25, r, sizeof(r), 2000);
        }
        memset(q, 0, sizeof(q));
        if (ez_st(t, r, m))
            return ZB_NV_ERR_RADIO;
    }
    if (ii.can_nv) { // formNetwork ignores updateId / channel list: NETWORK_MANAGEMENT {u32 channels, u16 mgr, u8 upd}
        uint8_t nm[16], nc[4];
        // some NCPs keep their NONCE_COUNTER token despite setValue: raise it too. The token holds the outgoing NWK
        // frame counter in units of 4096 (counter after boot = token << 12 | 1; seen on EmberZNet 7.4 / 8.x)
        uint32_t tok = zr_bk_fc_units(fc);
        if (ez_tok(t, BK_EZSP_GET_TOKEN_DATA, BK_TOK_NONCE_COUNTER, nc, 4) == 4 && mt_le32(nc) < tok) {
            mt_put32(nc, tok);
            if (ez_tok(t, BK_EZSP_SET_TOKEN_DATA, BK_TOK_NONCE_COUNTER, nc, 4))
                return ZB_NV_ERR_RADIO;
        }
        int l = ez_tok(t, BK_EZSP_GET_TOKEN_DATA, BK_TOK_NETWORK_MANAGEMENT, nm, sizeof(nm));
        if (l >= 7) {
            mt_put32(nm, n->mask), mt_put16(nm + 4, 0), nm[6] = n->upd;
            if (ez_tok(t, BK_EZSP_SET_TOKEN_DATA, BK_TOK_NETWORK_MANAGEMENT, nm, l))
                return ZB_NV_ERR_RADIO;
        }
    }
    if (ieee_change) { // RESTORED_EUI64 + the trust center EUI the form just stored (XZG-MT planEui64Repair)
        prog(cb, pc, 80, "ieee");
        uint8_t tc[26];
        if (ez_tok(t, BK_EZSP_GET_TOKEN_DATA, BK_TOK_TRUST_CENTER, tc, 26) != 26)
            return ZB_NV_ERR_RADIO;
        memcpy(tc + 2, n->coord, 8);
        int x = ez_tok(t, BK_EZSP_SET_TOKEN_DATA, BK_TOK_TRUST_CENTER, tc, 26);
        memset(tc, 0, sizeof(tc));
        if (x)
            return ZB_NV_ERR_RADIO;
        if ((e = zb_ieee_write(ZB_RADIO_EZSP, t, ZB_IEEE_NV, n->coord, n->coord, ZB_IEEE_CONFIRM, 0,
                               ZB_IEEE_ALLOW_NETWORK)))
            return e;
    }
    prog(cb, pc, 90, "verify");
    zb_nv_net_t s = {0};
    if ((e = zb_nv_net_state(ZB_RADIO_EZSP, t, &s)))
        return e;
    if (s.kind == ZB_NV_NET_NONE || s.pan != n->pan || s.channel != n->ch || memcmp(s.ext, n->ext, 8))
        return ZB_NV_ERR_VERIFY;
    n->fc = fc;
    return ZB_NV_OK;
}

// ================================================================ public
static void fill_info(const bk_net_t *n, zb_backup_info_t *i)
{
    if (!i)
        return;
    memset(i, 0, sizeof(*i));
    i->net.kind = ZB_NV_NET_SAVED, i->net.channel = n->ch, i->net.pan = n->pan;
    memcpy(i->net.ext, n->ext, 8); // chip order (TI NIB LE / EZSP network parameters), as zb_nv_net_state()
    i->devices = n->ndev, i->frame_counter = n->fc;
    for (int k = 0; k < n->ndev; k++)
        i->link_keys += !!(n->dev[k].flags & DV_KEY);
    snprintf(i->family, sizeof(i->family), "%s", n->chip);
    snprintf(i->fw, sizeof(i->fw), "%s", n->fw);
}

int zb_backup_read(zb_radio_proto_t p, const zb_radio_cmd_t *t, const zb_backup_opts_t *o, zb_backup_write_t w,
                   void *wctx, zb_nv_progress_t cb, void *pc, zb_backup_info_t *info)
{
    if (!t || !w)
        return ZB_NV_ERR_PARAM;
    if (p != ZB_RADIO_ZSTACK && p != ZB_RADIO_EZSP)
        return ZB_NV_ERR_UNSUPPORTED;
    bk_net_t n = {0};
    int e = p == ZB_RADIO_ZSTACK ? ti_backup(t, &n, cb, pc) : ez_backup(t, &n, cb, pc);
    if (!e) {
        prog(cb, pc, 90, "write");
        e = emit(&n, o, w, wctx);
    }
    if (!e) {
        fill_info(&n, info);
        prog(cb, pc, 100, "done");
    }
    net_free(&n);
    return e;
}

int zb_backup_restore(zb_radio_proto_t p, const zb_radio_cmd_t *t, const zb_restore_opts_t *o, zb_backup_read_t r,
                      void *rctx, uint32_t confirm, zb_nv_progress_t cb, void *pc, zb_backup_info_t *info)
{
    if (!t || !r)
        return ZB_NV_ERR_PARAM;
    if (confirm != ZB_BACKUP_CONFIRM_RESTORE)
        return ZB_NV_ERR_CONFIRM;
    if (p != ZB_RADIO_ZSTACK && p != ZB_RADIO_EZSP)
        return ZB_NV_ERR_UNSUPPORTED;
    if (p == ZB_RADIO_EZSP && t->ezsp_ver < 8)
        return ZB_NV_ERR_UNSUPPORTED;
    bk_net_t n = {0};
    prog(cb, pc, 1, "read file");
    int e = parse(r, rctx, &n);
    // family check before any chip access that writes: a file stamped by this component for the other chip family
    // is refused unless cross; files from other tools (Z2M / ZHA / XZG-MT) carry no stamp and are accepted
    const char *mine = p == ZB_RADIO_ZSTACK ? "ti" : "silabs";
    if (!e && n.chip[0] && strcmp(n.chip, mine) && !(o && o->cross))
        e = ZB_BK_ERR_MISMATCH;
    if (!e && n.fw[0] && !strcmp(n.chip, mine) && p == ZB_RADIO_ZSTACK && strcmp(n.fw, "zstack3x0") && !(o && o->cross))
        e = ZB_BK_ERR_MISMATCH;
    if (!e) {
        uint32_t margin = o && o->fc_margin ? o->fc_margin : BK_FC_MARGIN;
        snprintf(n.chip, sizeof(n.chip), "%s", mine);
        if (p == ZB_RADIO_EZSP) {
            snprintf(n.fw, sizeof(n.fw), "ezsp%u", t->ezsp_ver);
            e = ez_restore(t, &n, margin, cb, pc);
        } else {
            uint8_t be[8];
            memcpy(be, n.ext, 8);
            snprintf(n.fw, sizeof(n.fw), "zstack3x0");
            e = ti_restore(t, &n, margin, cb, pc);
            rev8(n.ext, be); // info: NIB order
        }
    }
    if (!e) {
        fill_info(&n, info);
        prog(cb, pc, 100, "done");
    }
    net_free(&n);
    return e;
}

typedef struct {
    bool restore;
    const void *o;
    void *fn, *ctx;
    uint32_t confirm;
    zb_nv_progress_t cb;
    void *pc;
    zb_backup_info_t *info;
} uart_arg_t;
static int uart_fn(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *a)
{
    uart_arg_t *u = a;
    return u->restore ? zb_backup_restore(p, t, u->o, (zb_backup_read_t)u->fn, u->ctx, u->confirm, u->cb, u->pc, u->info)
                      : zb_backup_read(p, t, u->o, (zb_backup_write_t)u->fn, u->ctx, u->cb, u->pc, u->info);
}
int zb_backup_read_uart(const zb_radio_io_t *io, zb_radio_proto_t p, const zb_backup_opts_t *o, zb_backup_write_t w,
                        void *wctx, zb_nv_progress_t cb, void *pc, zb_backup_info_t *info)
{
    uart_arg_t a = {false, o, (void *)w, wctx, 0, cb, pc, info};
    return io ? zb_radio_session(io, p, uart_fn, &a) : ZB_NV_ERR_PARAM;
}
int zb_backup_restore_uart(const zb_radio_io_t *io, zb_radio_proto_t p, const zb_restore_opts_t *o,
                           zb_backup_read_t r, void *rctx, uint32_t confirm, zb_nv_progress_t cb, void *pc,
                           zb_backup_info_t *info)
{
    if (confirm != ZB_BACKUP_CONFIRM_RESTORE)
        return ZB_NV_ERR_CONFIRM;
    uart_arg_t a = {true, o, (void *)r, rctx, confirm, cb, pc, info};
    return io ? zb_radio_session(io, p, uart_fn, &a) : ZB_NV_ERR_PARAM;
}
