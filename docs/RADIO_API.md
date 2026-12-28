# Radio API

Public headers of xzg_radio_component (`include/`). All calls are synchronous, run on the caller's task and use the UART
and lines the caller passes in `zb_radio_io_t`. Nothing here allocates except a flash job (`zb_flash_begin`, about 3 KB,
freed by `zb_flash_end`). No ESP-IDF types appear in the API; the same code runs in the host tests.

## Host callbacks: `zb_radio_io_t` (`zb_radio.h`)

| Member | Required | Contract |
|---|---|---|
| `write(ctx, d, n)` | yes | < 0 = error |
| `read(ctx, d, max, timeout_ms)` | yes | bytes read, 0 = timeout, < 0 = error |
| `line(ctx, line, state)` | no | `ZB_RADIO_LINE_RST` / `ZB_RADIO_LINE_BSL`; state `ZB_RADIO_IDLE` (0, driven inactive), `ZB_RADIO_ASSERT` (1, driven active), `ZB_RADIO_RELEASE` (-1, input). The host maps active to a pad level (polarity is its business). false = line not wired |
| `set_baud(ctx, baud)` | for detect / flash | re-open the UART at `baud` |
| `delay_ms(ctx, ms)` | no | NULL = `vTaskDelay` (host build: `usleep`) |
| `log(ctx, msg)` | no | trace of sequences and probe results |
| `ctx` | | passed back to every callback |

Without `line`, everything that needs a reset or a bootloader (TI BSL identify, `may_reset` detection, flashing) fails cleanly.

## Control-line sequences

`zb_radio_seq(p, s, &n)` returns the step table, `zb_radio_seq_lines(p, s)` the bit mask of lines it uses,
`zb_radio_seq_run(io, p, s)` drives it. Steps are `{line, asserted, wait ms}`. These tables are the only place that defines what
a reset / bootloader button, a probe or a flasher does on the lines:

| Radio | `RESET` | `BSL` (enter bootloader) | `RUN` (leave bootloader) | `REJOIN` |
|---|---|---|---|---|
| `ZB_RADIO_ZSTACK` (TI ROM BSL) | RST 50 ms, release, 500 ms | RST + BSL asserted, RST released, BSL released after 500 ms | BSL idle, RST pulse 50 ms | BSL pulse 250 ms (router rejoin) |
| `ZB_RADIO_EZSP` (Gecko bootloader) | RST 300 ms | BSL held while RST is released | BSL idle, RST pulse 300 ms | - |
| `ZB_RADIO_ZBOSS` (ESP GPIO9 / nRF DFU pin) | RST 100 ms, 1 s wait | BSL held while RST is released | BSL idle, RST pulse 100 ms, 1 s wait | - |

`zb_radio_seq_name()` gives "reset" "bsl" "run" "rejoin", `zb_radio_proto_name()` "any" "zstack" "ezsp" "zboss".

## Probes of a running NCP

| Call | Answer |
|---|---|
| `zb_radio_znp_ping`, `zb_radio_znp_version`, `zb_radio_znp_ieee`, `zb_radio_znp_request` | Z-Stack MT: SYS_PING capabilities, SYS_VERSION (`znp_version_t`), UTIL_GET_DEVICE_INFO (IEEE LE, device state), raw SREQ |
| `zb_radio_ezsp_ping(io, wait_ms)` | ASH RST -> RSTACK |
| `zb_radio_ezsp_probe(io, &zb_radio_ezsp_info_t)` | EZSP protocol, stack version / build, EUI64, MFG board / string tokens, Gecko bootloader version, chip ("EFR32MG24") |
| `zb_radio_zboss_probe(io, &zb_radio_zboss_info_t, timeout_ms)` | ZBOSS firmware / stack / protocol version, IEEE |
| `zb_radio_probe(io, proto, ti_bsl, &zb_radio_info_t)` | one call per radio type: `fw` text, `chip`, `bl`, `ieee` + the per-protocol structs. `ti_bsl` also reads the chip model through the ROM bootloader (disruptive, needs `line`): Z-Stack = TI BSL, ZBOSS = Espressif ROM |
| `zb_radio_ieee_str(ieee, out, size)` | "AA:BB:..." MSB first, "" when all zero, `size >= 24` |

## Bootloaders (disruptive: the radio reboots)

- `zb_radio_ti_identify(io, model, msize, ieee)`: runs the Z-Stack `BSL` sequence, reads chip id / user id / factory IEEE
  ("CC2652P2", "CC1352P7", "CC2538"...), always runs `RUN` afterwards.
- `zb_radio_esp_identify(io, model, msize, run_baud)`: ZBOSS `BSL`, UART to 115200, SLIP SYNC + GET_SECURITY_INFO,
  `zb_radio_esp_chip_name(chip_id)` ("ESP32-H2", "ESP32-C6"...), restores `run_baud` (`ZB_RADIO_ZBOSS_BAUD` = 460800) and runs `RUN`.
- `zb_radio_gecko_menu(io, ver, vsize)`: sends CR at 115200, parses "Gecko Bootloader vX.Y.Z".
- `zb_radio_ezsp_launch_bootloader(io)` (`zb_radio_fw.h`): EZSP `launchStandaloneBootloader`; the NCP reboots into the Gecko
  bootloader, the caller switches to 115200.

## Autodetect: `zb_radio_detect(io, &cfg, &out)`

Needs `set_baud`; `line` optional. `cfg.want` (ANY = every protocol), `cfg.pref_baud` (tried first), `cfg.may_reset` (lines
verified to belong to this radio).

1. Lines idle, scan protocol x baud (`pref_baud`, then 115200, 460800, 921600, 230400, 57600).
2. Nothing and `may_reset`: one reset pulse, scan again.
3. Gecko bootloader seen: reset with BSL asserted vs idle; an application answering then means the BSL polarity is
   inverted (`bsl_inverted`); nothing = bootloader only (`boot_only`).
4. Still nothing (not Z-Stack): bootloader entry, look for the Gecko menu at 115200.

The lines are released at the end. Result: `proto` (ANY = nothing answered), `baud`, `bsl_inverted`, `boot_only`, `boot_seen`, `bl_ver`.

## Other firmware (`zb_radio_fw.h`)

Read-only probes, no flash or NVM writes; the caller sets the baud:

- `zb_radio_spinel_probe`: OpenThread RCP, Spinel NCP_VERSION -> `ZB_FW_TYPE_THREAD`.
- `zb_radio_cpc_probe`: Silabs multipan RCP (CPC) -> `ZB_FW_TYPE_MULTIPAN`.
- `zb_radio_cli_probe`: Silabs Zigbee router CLI `version` -> `ZB_FW_TYPE_ROUTER`.
- `zb_radio_fw_probe(io, bauds, &out)`: all three over a 0-terminated baud list (NULL = 460800, 115200), leaves the UART at the baud that answered.
- `zb_radio_efr32_series(text)`: "EFR32MG21" / "EFR32MG24" / NULL from board names and tokens (same mapping as XZG-MT);
  `zb_radio_efr32_flash_base(series)`: MG21 0x00000000, MG24 0x08000000, `UINT32_MAX` unknown.

## Firmware flashing (`zb_flash.h`)

`zb_flash_begin(&cfg, &chk)` -> `zb_flash_feed(job, bytes, n)` (file bytes in order, any chunk size) -> `zb_flash_end(job, abort)`.
`zb_fw_kind_sniff()` tells HEX / GBL / ESP bin from the first 16 bytes; `zb_fw_type_name()`, `zb_fw_kind_name()`,
`zb_flash_phase_name()` give the UI strings. Configuration, file checks and safety rules: [FLASHING.md](FLASHING.md).

## Codecs

- `mt.h`: Z-Stack MT frame build / parse (SOF, FCS) used by the ZNP probes; the Z-Stack adapter of xzg_zigbee_coordinator uses it too.
- `zboss_frame.h`: ZBOSS NCP serial frames (DE AD header, CRC8 / CRC16, ACK) for the ZBOSS probe and the coordinator's ZBOSS driver.
- `zb_ash_codec.h`: header-only ASH framing (stuffing, randomisation, CRC) and EZSP frame split.
- `zb_radio_parse.h`: header-only parsers (ZNP version, TI chip id -> family / model, BSL checksum, EZSP version info).
