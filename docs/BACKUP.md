# Network backup and restore (`zb_backup.h`)

Format: zigpy **open coordinator backup** v1 (`metadata.format = "zigpy/open-coordinator-backup"`), the
`coordinator_backup.json` of Zigbee2MQTT / ZHA. Files from Z2M, ZHA and XZG-MT are accepted; files written here carry
`metadata.internal.xzg = {"chip": "ti|silabs", "fw": "zstack3x0|ezsp<N>"}`. Conversion from / to other dump formats
(XZG-MT NV dumps, NVM3 token dumps) is done only in XZG-MT. The file holds the network key and link keys: keep it private.

## Calls

- `zb_backup_read()` / `zb_backup_read_uart()`: never writes to the chip; JSON pieces go to a writer callback.
- `zb_backup_restore()` / `zb_backup_restore_uart()`: confirm `ZB_BACKUP_CONFIRM_RESTORE`. The reader callback is pulled in
  128-byte chunks; the whole file is parsed and checked first (fields, ranges, device count, target table sizes, family
  stamp). Errors before the first write: `ZB_BK_ERR_FORMAT`, `ZB_BK_ERR_MISMATCH` (stamped for another chip family or
  firmware family; `zb_restore_opts_t.cross` allows TI <-> Silabs), `ZB_BK_ERR_TOO_BIG`, `ZB_NV_ERR_UNSUPPORTED`
  (Z-Stack 3.0.x / 1.2, ZBOSS, EZSP < v8, other coordinator IEEE on an NCP without the token interface).
- RAM: about 36 bytes per device (heap, freed after the job), two small heap buffers, about 1 KB of stack (TI restore).
- After a restore the chip holds the network, the stack is not started (a local coordinator adopts it).

## What is restored

| Field | TI Z-Stack 3.x.0 | EZSP v13 no tokens (7.4.5 ZB-GW03) | EZSP v13 / v18 / v19 with tokens (Dongle-M 7.4.5, 8.2.2, 9.1.0) | EZSP v8..v12 |
|---|---|---|---|---|
| PAN, ext PAN, channel | yes | yes | yes | yes (unverified) |
| network key + sequence | yes | yes | yes | yes (unverified) |
| NWK frame counter (+2500, EZSP rounded up to 4096) | yes | yes (setValue 0x23) | yes (setValue + NONCE_COUNTER token) | yes (unverified) |
| channel mask, nwk_update_id | yes | no (formNetwork ignores them: mask = NCP default, update id 0) | yes (NETWORK_MANAGEMENT token) | no |
| coordinator IEEE | yes (NV 0x0001) | only the chip's own IEEE | yes (RESTORED_EUI64 + TRUST_CENTER token) | only the chip's own |
| TC link key | TCLK seed (`zstack.tclk_seed`) | hashed TC key (`ezsp.hashed_tclk`) | hashed TC key | hashed TC key |
| device link keys | yes, with counters (+2500 tx) | yes, counters not restorable | yes, counters not restorable | yes (unverified) |
| children / address table | yes (address manager) | no (end devices re-attach) | no | no |

A file without `ezsp.hashed_tclk` (for example from Z-Stack) gets a random TC key on Silabs, as zigbee-herdsman does.
Devices that are neither children nor have a link key are skipped on TI, as zigbee-herdsman does.

## Bench results (2026-12-30)

- CC2652P7 (Olizig, Z-Stack 3.x.0): backup -> quick erase -> restore -> start -> backup equal (PAN, ext PAN, channel, mask,
  update id, key, seq, seed), frame counter +3750; full erase -> restore with devices (child, unique APS key, seed-derived key)
  equal; restore with another coordinator IEEE and back.
- EmberZNet 7.4.5 / EZSP v13 on ZB-GW03 (no token interface) and on Dongle-M MG24 (tokens), 8.2.2 / EZSP v18 and 9.1.0 /
  EZSP v19 on Dongle-M: restore -> backup equal (with the limits above), link key import / export, frame counter.
- Every file passed XZG-MT `parseOcb()`.
- EmberZNet 6.x (EZSP v8..v12): no image for the bench chips; covered by host-test frames only.

## Findings

- Z-Stack forms a new network from its configuration items on `ZDO_STARTUP_FROM_APP` unless PANID / EXT_PAN_ID /
  PRECFGKEY / CHANLIST / BDB on-network match the restored NIB: restore writes them too.
- EmberZNet NONCE_COUNTER token = outgoing NWK frame counter >> 12 (counter after boot = token << 12 | 1); a plain u32 write
  makes the counter jump. A counter set with setValue NWK_FRAME_COUNTER is persisted the same way, rounded DOWN: on
  7.4.5 / v13 without tokens 500000 + 2500 came back as 499713 (lower than the file). Restore therefore writes
  ceil(fc / 4096) units on every EZSP path (setValue and token): the counter after any reset is >= file + 2500
  (saturates at 0xFFFFF001). Measured after the fix: .86 v13 file 500000 -> written 503808, after reset 507905;
  .82 v19 file 97000000 -> written 97005568, after reset 97009665 (token 0x5C85).
- EZSP v14+: stackStatusHandler NETWORK_UP = 0x15 (sl_status), getConfigurationValue status is u32, exportLinkKeyByIndex
  answers status + sec-man context[18] + key + metadata (50 bytes); v13 answers eui + key + metadata + status (40 bytes).
