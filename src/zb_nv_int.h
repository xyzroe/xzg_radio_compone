// Internal: chip helpers shared by zb_nv.c, zb_ieee.c and zb_scan.c.
#pragma once
#include "zb_nv.h"

#define ZR_NV_ABSENT (-2) // item not there (status != 0)
#define ZR_NV_IOERR (-1)  // no / malformed answer
int zr_znp_nv_read(const zb_radio_cmd_t *t, uint16_t id, uint8_t *d, int max);
int zr_znp_nv_write(const zb_radio_cmd_t *t, uint16_t id, const uint8_t *d, int n);
int zr_znp_reset(const zb_radio_cmd_t *t);
int zr_znp_start(const zb_radio_cmd_t *t);
int zr_znp_dev_state(const zb_radio_cmd_t *t, uint8_t ieee[8]);
int zr_znp_clear_reset(const zb_radio_cmd_t *t); // STARTUP_OPTION := 3 + reset
int zr_znp_restorable(const zb_radio_cmd_t *t);
int zr_ezsp_status(const zb_radio_cmd_t *t, const uint8_t *r, int n, int *width);
int zr_ezsp_tokens(const zb_radio_cmd_t *t); // ZB_NV_OK when the NCP has the token interface
int zr_ezsp_session(const zb_radio_io_t *io, zb_radio_session_fn_t fn, void *arg); // zb_radio_ezsp.c
#include "zb_scan.h"
int zr_znp_blank_scan(const zb_radio_cmd_t *t, uint32_t mask, uint8_t dur, zb_scan_cb_t cb, void *ctx, int timeout_ms,
                      volatile bool *abort, bool *dirty); // zb_scan.c
