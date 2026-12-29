#pragma once
// Radio channel energy scan (802.15.4 ED scan, ch 11-26). All chip knowledge lives here:
//  - EZSP: startScan(ENERGY) 0x001A [type, mask u32, dur] -> energyScanResultHandler 0x0048 [ch, maxRssi i8] ...
//          scanCompleteHandler 0x001C [ch, status]; stopScan 0x001D on abort. Works on a bare NCP and with a network.
//  - Z-Stack: ZDO_MGMT_NWK_UPDATE_REQ 0x2537 to the own NWK 0x0000 -> ZDO_MGMT_NWK_UPDATE_NOTIFY AREQ 0x45B8
//          (or ZDO_MSG_CB_INCOMING 0x45FF cluster 0x8038). Needs a started coordinator; energy 0..255 = relative.
//  - ZBOSS: no energy scan in the NCP protocol used -> ZB_SCAN_ERR_UNSUPPORTED.
// No channel change, no active scan, no NV writes, the stack is never started.
#include "zb_radio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ZB_SCAN_MASK_ALL 0x07FFF800u // channels 11..26
#define ZB_SCAN_CH_FIRST 11
#define ZB_SCAN_CH_LAST 26

enum {
    ZB_SCAN_OK = 0,
    ZB_SCAN_ERR_UNSUPPORTED = -1, // protocol has no energy scan (ZBOSS, ANY)
    ZB_SCAN_ERR_BUSY = -2,        // transport not available
    ZB_SCAN_ERR_TIMEOUT = -3,
    ZB_SCAN_ERR_ABORTED = -4,
    ZB_SCAN_ERR_IO = -5,          // no answer / bad frame
    ZB_SCAN_ERR_PARAM = -6,       // empty mask, channel outside 11..26, duration above the limit
    ZB_SCAN_ERR_NO_NETWORK = -7,  // Z-Stack: no started coordinator
    ZB_SCAN_ERR_RADIO = -8,       // radio refused (status != 0)
};

// one channel; dbm: EZSP maxRssi, Z-Stack zb_scan_relative_to_dbm(raw); raw: Z-Stack energy 0..255, EZSP 0
typedef void (*zb_scan_cb_t)(uint8_t ch, int8_t dbm, uint8_t raw, void *ctx);

typedef struct { uint8_t dur_max, dur_default; bool relative, supported; } zb_scan_limits_t; // dur_min is 0
zb_scan_limits_t zb_scan_limits(zb_radio_proto_t p); // EZSP 0..14, Z-Stack 0..5 (relative), else unsupported

// Scan over a command transport (local coordinator lend or zb_scan_uart). Blocks until done / timeout / *abort.
// timeout_ms <= 0: zb_scan_timeout_ms(). Returns ZB_SCAN_OK or ZB_SCAN_ERR_*.
int zb_scan_cmd(zb_radio_proto_t p, const zb_radio_cmd_t *t, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx,
                int timeout_ms, volatile bool *abort);

// Bridge mode on a UART the caller owns (no host connected):
//  EZSP: ASH reset + version, scan, ASH reset again (the next host starts clean).
//  Z-Stack: device state query (no reset). Running coordinator (ZDO state 9): scanned as it is. Stack not started
//  (HOLD) and flags & ZB_SCAN_RESUME: the saved network is resumed ONLY if NV proves it, read first, fail closed:
//  logical type coordinator, startup option 0 (a start can not clear NV), NIB present with a channel 11..26 and the
//  same PAN ID / extended PAN ID as the PANID / EXTPANID items, network key readable. Anything else, any read error:
//  ZB_SCAN_ERR_NO_NETWORK and nothing is sent. Resume = ZDO_STARTUP_FROM_APP (no NV writes by us, no formation);
//  the PAN ID is checked again after the start; afterwards a soft reset returns the chip to HOLD.
//  Blank chips (no saved network): not scanned (ZB_SCAN_ERR_NO_NETWORK).
#define ZB_SCAN_RESUME 1u
//  Z-Stack and flags & ZB_SCAN_BLANK: a chip PROVEN blank (zb_nv_net_state NONE, every read ok, stack in HOLD) gets
//  a temporary coordinator network only for the scan, then the clear (startup option 0x03 + reset) returns it to
//  blank; the NV items read before are compared with the ones after (ZB_SCAN_ERR_RADIO + log on a difference).
//  Any doubt (read error, saved network, running stack): ZB_SCAN_ERR_NO_NETWORK and nothing is written.
#define ZB_SCAN_BLANK 2u
int zb_scan_uart(const zb_radio_io_t *io, zb_radio_proto_t p, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx,
                 int timeout_ms, volatile bool *abort, unsigned flags);

int8_t zb_scan_relative_to_dbm(uint8_t raw);                             // -100 + raw*80/255 (estimate)
int zb_scan_timeout_ms(zb_radio_proto_t p, uint32_t mask, uint8_t dur);  // generous bound for one pass
int zb_scan_check(zb_radio_proto_t p, uint32_t mask, uint8_t dur);       // OK / ERR_PARAM / ERR_UNSUPPORTED
int zb_scan_channels(uint32_t mask);
const char *zb_scan_err_str(int err); // "ok" "unsupported" "busy" "timeout" "aborted" "io" "bad_param" "no_network" "radio"

#ifdef __cplusplus
}
#endif
