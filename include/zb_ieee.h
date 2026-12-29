#pragma once
// Radio chip IEEE (EUI-64) address: read where it comes from, change it. All addresses are LE byte arrays (as on air).
//
// TI Z-Stack, application running (ZNP):
//   ZB_IEEE_NV    NV item ZCD_NV_EXTADDR 0x0001. Z-Stack uses it when set, else the CCFG secondary, else the
//                 factory (FCFG) address. Rewritable; clear = delete the item. Lost by a firmware update that wipes NV.
// TI ROM bootloader (zb_ieee_ccfg_*, separate and explicit, chip in the BSL, application stopped):
//   ZB_IEEE_CCFG  secondary address in the CCFG page (CC26x2: last 8 KB sector, CC2538: page at 0x0027F800).
//                 Read sector + CRC check, erase, rewrite, CRC check. An interrupted write can disable the ROM
//                 bootloader (chip then needs JTAG). Needs ZB_IEEE_CONFIRM_CCFG. CC13x4/CC26x4: unsupported.
// Silabs EZSP:
//   ZB_IEEE_NV    NVM3 token RESTORED_EUI64 (creator 0xE12A, NCP; 0x1E12A RCP) via setTokenData. Rewritable,
//                 only offered when the token interface answers and the stack honours it (zb_ieee_caps).
//   ZB_IEEE_MFG   manufacturing token MFG_CUSTOM_EUI_64 (0x0C): WRITE-ONCE per chip, permanent. Only when it is
//                 still empty, needs ZB_IEEE_CONFIRM_PERMANENT and the address passed twice.
// ZBOSS: read only.
// Never on a chip with a network unless the caller passes ZB_IEEE_ALLOW_NETWORK (devices know the old address).
#include "zb_nv.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ZB_IEEE_SRC_UNKNOWN = 0,
    ZB_IEEE_SRC_FACTORY, // TI FCFG primary / Silabs chip EUI
    ZB_IEEE_SRC_NV,      // TI NV 0x0001 / Silabs NVM3 RESTORED_EUI64
    ZB_IEEE_SRC_CCFG,    // TI CCFG secondary
    ZB_IEEE_SRC_MFG,     // Silabs MFG_CUSTOM_EUI_64
} zb_ieee_src_t;

typedef enum { ZB_IEEE_NV = 1, ZB_IEEE_MFG = 2, ZB_IEEE_CCFG = 3 } zb_ieee_method_t;

#define ZB_IEEE_CONFIRM 0x49454545u           // 'IEEE': every write / clear
#define ZB_IEEE_CONFIRM_PERMANENT 0x5045524Du // 'PERM': Silabs MFG write-once, in addition
#define ZB_IEEE_CONFIRM_CCFG 0x43434647u      // 'CCFG': TI CCFG rewrite, in addition
#define ZB_IEEE_ALLOW_NETWORK 1u              // flag: write even though the chip holds a network

typedef struct {
    uint8_t active[8];     // address the stack uses now
    zb_ieee_src_t source;  // where active comes from (best effort; UNKNOWN when not provable)
    uint8_t nv[8];         // override in NV / NVM3 (valid when has_nv)
    uint8_t mfg[8];        // Silabs MFG_CUSTOM_EUI_64 (valid when has_mfg)
    bool has_nv, has_mfg;
    // methods this chip really supports (probed, not assumed)
    bool can_nv;           // rewritable override works (TI: always with ZNP; Silabs: token interface present)
    bool can_mfg;          // Silabs: MFG_CUSTOM_EUI_64 readable and still empty (write-once available)
    bool mfg_used;         // Silabs: write-once already spent
} zb_ieee_info_t;

// Read-only over a command transport. TI factory/CCFG addresses need the BSL (zb_ieee_ccfg_read).
int zb_ieee_read(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_ieee_info_t *out);

// method ZB_IEEE_NV (TI, Silabs) or ZB_IEEE_MFG (Silabs). confirm = ZB_IEEE_CONFIRM; MFG also needs
// confirm2 = ZB_IEEE_CONFIRM_PERMANENT and again == ieee. The new address applies after a chip reset (done here
// for TI NV: SYS_RESET; EZSP: the caller re-inits). Reads back and returns ZB_NV_ERR_VERIFY on mismatch.
int zb_ieee_write(zb_radio_proto_t p, const zb_radio_cmd_t *t, zb_ieee_method_t method, const uint8_t ieee[8],
                  const uint8_t again[8], uint32_t confirm, uint32_t confirm2, unsigned flags);
// Remove the rewritable override (TI: delete NV 0x0001, Silabs: RESTORED_EUI64 := FF..FF). confirm = ZB_IEEE_CONFIRM.
int zb_ieee_clear(zb_radio_proto_t p, const zb_radio_cmd_t *t, uint32_t confirm, unsigned flags);

// TI CCFG secondary address through the ROM bootloader on a raw UART (built with CONFIG_XZG_ZIGBEE_RADIO_FLASH) (enters the BSL, always leaves it again).
// read: factory (FCFG) and CCFG secondary (all FF = not set). write: confirm ZB_IEEE_CONFIRM + ZB_IEEE_CONFIRM_CCFG;
// ieee all FF = clear. Returns ZB_NV_OK / ZB_NV_ERR_*.
int zb_ieee_ccfg_read(const zb_radio_io_t *io, uint8_t factory[8], uint8_t ccfg[8]);
int zb_ieee_ccfg_write(const zb_radio_io_t *io, const uint8_t ieee[8], uint32_t confirm, uint32_t confirm2,
                       zb_nv_progress_t progress, void *ctx);

const char *zb_ieee_src_str(zb_ieee_src_t s); // "unknown" "factory" "nv" "ccfg" "mfg"

#ifdef __cplusplus
}
#endif
