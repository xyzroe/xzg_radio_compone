#pragma once
// Radio chip network state and NV erase (network reset). One function per chip, two transports:
//  - command transport zb_radio_cmd_t (a coordinator lending its adapter, or zb_radio_session() on a raw UART),
//  - zb_nv_erase_uart(): raw UART in bridge mode, nothing else running (minimal build, no coordinator).
//
// TI Z-Stack (ZNP):
//   QUICK = ZCD_NV_STARTUP_OPTION 0x0003 := 0x03 (clear state + config) + SYS_RESET: the stack itself resets the
//           network items (NIB, keys, config) on its next boot.
//   FULL  = QUICK + delete the device tables the clear does not touch (address manager, binding, TCLK / APS key
//           tables, NWK security material: extended items sysid 1 and the legacy table items).
//   Never deleted: the NIB, configuration items, the IEEE override 0x0001 (identity, see zb_ieee.h). Deleting every
//   item one by one leaves Z-Stack unable to create items again (ITEM_INIT/NV_CREATE report success, create nothing)
//   and the chip can not be restored any more - this erase avoids that and proves afterwards that an item can still
//   be created, written, read back and deleted (scratch item 0x0F00), else ZB_NV_ERR_VERIFY.
// Silabs EZSP:
//   QUICK = networkInit + leaveNetwork (network tokens dropped, keys / counters kept).
//   FULL  = tokenFactoryReset (all NVM3 tokens, EZSP v13+, needs the token interface in the NCP), ASH reset after.
//           The rewritable IEEE token goes too. The write-once MFG IEEE (zb_ieee.h) is never touched.
// ZBOSS: ZB_NV_ERR_UNSUPPORTED.
#include "zb_radio.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    ZB_NV_OK = 0,
    ZB_NV_ERR_UNSUPPORTED = -1, // protocol / firmware has no such function
    ZB_NV_ERR_BUSY = -2,        // transport not available
    ZB_NV_ERR_TIMEOUT = -3,
    ZB_NV_ERR_ABORTED = -4,
    ZB_NV_ERR_IO = -5,          // no answer / bad frame / read error
    ZB_NV_ERR_PARAM = -6,
    ZB_NV_ERR_NO_NETWORK = -7,  // operation needs a network the chip does not have
    ZB_NV_ERR_RADIO = -8,       // chip refused (status != 0)
    ZB_NV_ERR_CONFIRM = -9,     // destructive call without the confirm word
    ZB_NV_ERR_HAS_NETWORK = -10,// chip holds (or may hold) a network: refused, nothing written
    ZB_NV_ERR_VERIFY = -11,     // done, but the check afterwards failed (chip state reported, not hidden)
};
const char *zb_nv_err_str(int err); // "ok" "unsupported" "busy" "timeout" "aborted" "io" "bad_param" "no_network"
                                    // "radio" "confirm_required" "has_network" "verify"

#define ZB_NV_CONFIRM_ERASE 0x45524153u // 'ERAS': the confirm argument of zb_nv_erase*

typedef enum { ZB_NV_ERASE_FULL = 0, ZB_NV_ERASE_QUICK = 1 } zb_nv_level_t; // FULL is the default

// progress 0..100 + a short step name ("reset", "tables", "verify", ...); may be NULL
typedef void (*zb_nv_progress_t)(int pct, const char *step, void *ctx);

typedef enum {
    ZB_NV_NET_UNKNOWN = 0, // a read failed or the items contradict each other: treat as "may hold a network"
    ZB_NV_NET_NONE,        // proven: no network stored
    ZB_NV_NET_SAVED,       // a network is stored (stack may be stopped)
    ZB_NV_NET_UP,          // the stack runs a network now
} zb_nv_net_kind_t;

typedef struct {
    zb_nv_net_kind_t kind;
    uint8_t channel;  // 11..26, 0 unknown
    uint16_t pan;     // 0xFFFF unknown
    uint8_t ext[8];   // extended PAN ID, LE
} zb_nv_net_t;

// Network state read from the chip, fail closed (any read error -> UNKNOWN). Never writes.
int zb_nv_net_state(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_nv_net_t *out);

// Erase over a command transport. confirm must be ZB_NV_CONFIRM_ERASE. Returns ZB_NV_OK or ZB_NV_ERR_*.
// The chip ends reset, without a network, stack not started. A local coordinator must re-adopt / form afterwards.
int zb_nv_erase(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_nv_level_t level, uint32_t confirm,
                zb_nv_progress_t progress, void *ctx);
// Same on a raw UART the caller owns (bridge mode, no host connected): opens the session itself.
int zb_nv_erase_uart(const zb_radio_io_t *io, zb_radio_proto_t p, zb_nv_level_t level, uint32_t confirm,
                     zb_nv_progress_t progress, void *ctx);

// Raw-UART command session: ZNP directly; EZSP = ASH reset + version negotiation, fn, ASH reset again (the next
// host starts clean). Returns fn's result, or ZB_NV_ERR_IO when the session could not be opened.
typedef int (*zb_radio_session_fn_t)(zb_radio_proto_t p, const zb_radio_cmd_t *t, void *arg);
int zb_radio_session(const zb_radio_io_t *io, zb_radio_proto_t p, zb_radio_session_fn_t fn, void *arg);

#ifdef __cplusplus
}
#endif
