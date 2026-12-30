// Internal: NV items / tokens / struct layouts used by zb_backup.c. Mapping as in XZG-MT web-page/src/tools/ocb.ts
// (a port of zigbee-herdsman adapter-backup.ts / tokensManager.ts), see XZG-MT docs/open-coordinator-backup.md.
#pragma once
#include <stdint.h>
#include <stdbool.h>

// ---- TI Z-Stack legacy items (sysid OSAL)
#define BK_NV_EXTADDR 0x0001
#define BK_NV_STARTUP_OPTION 0x0003
#define BK_NV_NIB 0x0021
#define BK_NV_ACTIVE_KEY 0x003A // nwkActiveKeyItems: packed {u8 seq, key[16]} (17 bytes on every Z-Stack)
#define BK_NV_ALTERN_KEY 0x003B
#define BK_NV_APS_LINK_KEY_TABLE 0x004C // security manager: u16 count + entries {u16 ami, u16 keyNvId, u8 auth}
#define BK_NV_TCLK_SEED 0x0101
#define BK_NV_EXT_PAN_ID 0x002D // configuration items (written on restore, never read for the backup)
#define BK_NV_APS_USE_EXT_PANID 0x0047
#define BK_NV_BDB_ON_NETWORK 0x0055 // bdbNodeIsOnANetwork
#define BK_NV_PRECFGKEY 0x0062
#define BK_NV_PANID 0x0083
#define BK_NV_CHANLIST 0x0084
// ---- Z-Stack 3.x.0 extended items (sysid ZSTACK = 1, subid = table index)
#define BK_SYSID_ZSTACK 1
#define BK_EX_ADDRMGR 0x0001
#define BK_EX_TCLK_TABLE 0x0004
#define BK_EX_APS_KEY_DATA 0x0006
#define BK_EX_NWK_SEC_MATERIAL 0x0007
#define BK_MT_SYS_NV_LENGTH 0x2132 // sysid, item u16, sub u16 -> u32 length (0 = absent)
#define BK_TABLE_MAX 512           // never walk more entries than this

#define BK_AM_ASSOC 0x01 // address manager user flags
#define BK_AM_SECURITY 0x02
#define BK_FC_MARGIN 2500 // zigbee-herdsman FRAME_COUNTER_MARGIN
#define BK_FC_DEFAULT 1250
uint32_t zr_bk_fc_units(uint32_t fc); // zb_backup.c: EmberZNet frame counter units (ceil(fc / 4096), saturated)

// struct layouts; aligned = CC26xx/CC13xx (u16/u32 on even offsets, struct length even), unaligned = CC253x
typedef struct {
    uint8_t len;
    uint8_t sec, devaddr, ch, pan, chlist, ext, upd; // NIB offsets
} bk_nib_t;
typedef struct {
    uint8_t am_len, am_nwk, am_ext;                    // address manager {u8 user, u16 nwk, ext[8]}
    uint8_t sm_len;                                    // security manager entry {u16 ami, u16 keyNvId, u8 auth}
    uint8_t tc_len;                                    // TCLK {u32 tx, u32 rx, ext[8], attr, type, shift}
    uint8_t smat_len;                                  // NWK sec material {u32 fc, ext[8]}
} bk_tbl_t;

// ---- Silabs EZSP
#define BK_EZSP_GET_CONFIG 0x0052
#define BK_EZSP_SET_VALUE 0x00AB
#define BK_EZSP_GET_VALUE 0x00AA
#define BK_EZSP_FORM_NETWORK 0x001E
#define BK_EZSP_GET_NETWORK_PARAMS 0x0028
#define BK_EZSP_SET_INITIAL_SECURITY 0x0068
#define BK_EZSP_GET_KEY 0x006A          // < v13
#define BK_EZSP_CLEAR_TRANSIENT 0x006B
#define BK_EZSP_GET_KEY_TABLE_ENTRY 0x0071 // < v13
#define BK_EZSP_ADD_UPDATE_KEY 0x0066      // < v13: addOrUpdateKeyTableEntry
#define BK_EZSP_CLEAR_KEY_TABLE 0x00B1
#define BK_EZSP_IMPORT_LINK_KEY 0x010E  // v13+
#define BK_EZSP_EXPORT_LINK_KEY_IDX 0x010F
#define BK_EZSP_EXPORT_KEY 0x0114
#define BK_EZSP_GET_NWK_KEY_INFO 0x0116
#define BK_EZSP_GET_TOKEN_DATA 0x0102
#define BK_EZSP_SET_TOKEN_DATA 0x0103
#define BK_EZSP_STACK_STATUS 0x0019
#define BK_EZSP_CONFIG_KEY_TABLE_SIZE 0x1E
#define BK_EZSP_VALUE_STACK_TOKEN_WRITING 0x07
#define BK_EZSP_VALUE_NWK_FRAME_COUNTER 0x23
#define BK_TOK_TRUST_CENTER 0x1E124 // {u16 mode, eui64[8], key[16]}
#define BK_TOK_NETWORK_MANAGEMENT 0x1E125
#define BK_TOK_NONCE_COUNTER 0x1E563 // u32: NWK frame counter >> 12 (EmberZNet 7.4 / 8.x, bench-measured)
#define BK_SEC_BITS 0x1B84 // TC_USES_HASHED_LINK_KEY|HAVE_PRECONFIGURED_KEY|HAVE_NETWORK_KEY|REQUIRE_ENCRYPTED_KEY|NO_FRAME_COUNTER_RESET
