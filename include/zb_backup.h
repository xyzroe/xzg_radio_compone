#pragma once
// Network backup and restore in the zigpy "open coordinator backup" format (OCB, metadata.format
// "zigpy/open-coordinator-backup", version 1: the coordinator_backup.json of Z2M / ZHA). Works without a coordinator:
// one chip function, two transports (zb_radio_cmd_t lent by a coordinator, or zb_backup_*_uart() on a raw UART).
// Conversion from / to other dump formats (XZG-MT NvramBundle, xzg-mt-silabs-nvm3) lives ONLY in XZG-MT.
//
// TI Z-Stack 3.x.0 (ZNP, extended NV items): NIB, active key, NWK frame counter, TCLK seed, address manager, APS key data /
//   TCLK tables. Restore: the chip makes a clean template itself (clear + start + reset), the items and the config
//   items are written over it, STARTUP_OPTION 0, reset, checked with zb_nv_net_state(). 3.0.x / 1.2: UNSUPPORTED.
// Silabs EZSP v8+: network parameters, exported network / TC key, key info, key table. Restore: leave, security state,
//   NWK frame counter, formNetwork, link key import; with the token interface also update id / channel list, NONCE
//   counter and another coordinator IEEE. What each firmware can restore: docs/BACKUP.md.
// ZBOSS: ZB_NV_ERR_UNSUPPORTED.
//
// Streaming, small RAM: the writer gets JSON pieces as they are produced (no full file in RAM); the reader is pulled
// in small chunks and parsed by a tiny parser for this schema (no cJSON). Restore parses and validates the WHOLE file
// first (network part + compact device list, <= CONFIG_XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES) and only then touches
// the chip: a bad / truncated / mismatching file writes nothing.
// Secrets: the file holds the network key and link keys; this component never logs key bytes.
// Run in a task with >= 4 KB of stack (TI restore uses about 1 KB); a failure after the checks leaves the chip with the
// clean template or a partial network (restore again or erase).
#include "zb_nv.h"

#ifdef __cplusplus
extern "C" {
#endif

// error codes: ZB_NV_OK / ZB_NV_ERR_* (zb_nv.h) plus
enum {
    ZB_BK_ERR_FORMAT = -20,   // not an OCB v1 file, JSON syntax error, truncated, a field out of range
    ZB_BK_ERR_MISMATCH = -21, // file made on another chip / firmware family and cross restore not allowed
    ZB_BK_ERR_TOO_BIG = -22,  // more devices than CONFIG_XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES, or a field too long
    ZB_BK_ERR_WRITE = -23,    // writer callback returned < 0 (client gone): backup aborted
    ZB_BK_ERR_NOMEM = -24,
};
const char *zb_backup_err_str(int err); // zb_nv_err_str() + "format" "mismatch" "too_big" "write" "no_memory"

#define ZB_BACKUP_CONFIRM_RESTORE 0x52455354u // 'REST': the confirm argument of zb_backup_restore*

// Output: called with consecutive pieces of the JSON text (not NUL-terminated). Return < 0 to abort.
typedef int (*zb_backup_write_t)(void *ctx, const char *d, size_t n);
// Input: copy up to max bytes into d; return the count, 0 at end of file, < 0 on error.
typedef int (*zb_backup_read_t)(void *ctx, char *d, size_t max);

typedef struct {
    const char *source;   // metadata.source, e.g. "XZG 2026.12.30" (NULL: "xzg_radio_component")
    uint32_t created;     // unix time for metadata.internal.date (0: field omitted)
} zb_backup_opts_t;

typedef struct {
    bool cross;           // allow a file from another chip family (TI <-> Silabs migration); default refuse
    uint32_t fc_margin;   // frame counter margin added on restore (0: 2500, as zigbee-herdsman)
} zb_restore_opts_t;

// Summary of what was written / restored (no key material).
typedef struct {
    zb_nv_net_t net;      // pan / ext / channel
    uint16_t devices;     // devices written to (backup) / accepted from (restore) the file
    uint16_t link_keys;   // of those with a link key
    uint32_t frame_counter;
    char family[8];       // "ti" | "silabs" (chip)  - also in the file: metadata.internal.xzg.chip
    char fw[12];          // "zstack3x0" "zstack30" "ezsp<N>"  - metadata.internal.xzg.fw
} zb_backup_info_t;

// Backup over a command transport. Never writes to the chip. progress 0..100 + step ("nib" "keys" "devices" ...).
// ZB_NV_ERR_NO_NETWORK when the chip holds no network. info may be NULL.
int zb_backup_read(zb_radio_proto_t p, const zb_radio_cmd_t *t, const zb_backup_opts_t *o, zb_backup_write_t w,
                   void *wctx, zb_nv_progress_t progress, void *pctx, zb_backup_info_t *info);

// Restore over a command transport. confirm must be ZB_BACKUP_CONFIRM_RESTORE. The whole file is read and checked
// before anything is written (chip family / firmware family check, ZB_BK_ERR_MISMATCH unless o->cross).
// The chip ends reset with the restored network stored, stack not started (a coordinator adopts it afterwards).
int zb_backup_restore(zb_radio_proto_t p, const zb_radio_cmd_t *t, const zb_restore_opts_t *o, zb_backup_read_t r,
                      void *rctx, uint32_t confirm, zb_nv_progress_t progress, void *pctx, zb_backup_info_t *info);

// Same on a raw UART the caller owns (bridge mode, nothing else running); open the session themselves.
int zb_backup_read_uart(const zb_radio_io_t *io, zb_radio_proto_t p, const zb_backup_opts_t *o, zb_backup_write_t w,
                        void *wctx, zb_nv_progress_t progress, void *pctx, zb_backup_info_t *info);
int zb_backup_restore_uart(const zb_radio_io_t *io, zb_radio_proto_t p, const zb_restore_opts_t *o,
                           zb_backup_read_t r, void *rctx, uint32_t confirm, zb_nv_progress_t progress, void *pctx,
                           zb_backup_info_t *info);

#ifdef __cplusplus
}
#endif
