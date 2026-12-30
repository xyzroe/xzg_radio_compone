<div align="center">

# xzg_radio_component

**ESP-IDF component that tells what Zigbee / Thread radio chip and firmware sit on a UART and flashes new radio firmware (TI, Silicon Labs, Espressif).**

<a href="https://github.com/xyzroe/xzg_radio_component/releases"><img src="https://img.shields.io/github/v/release/xyzroe/xzg_radio_component" alt="GitHub version"></img></a>
<a href="https://github.com/xyzroe/xzg_radio_component/actions/workflows/ci.yml"><img src="https://img.shields.io/github/actions/workflow/status/xyzroe/xzg_radio_component/ci.yml?label=ci" alt="CI"></img></a>
<a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0-orange" alt="License"></img></a>
<a href="https://github.com/espressif/esp-idf"><img src="https://img.shields.io/badge/ESP--IDF-%E2%89%A5%206.1-red" alt="ESP-IDF"></img></a>
<a href="#-supported-hardware"><img src="https://img.shields.io/badge/targets-ESP32%20%7C%20ESP32--S3-blue" alt="Targets"></img></a>

</div>

## 📖 About

`xzg_radio_component` works with the radio chip of a Zigbee / Thread gateway without running a Zigbee network:

- **Detection**: protocol, baud and BSL-line polarity autodetect on a raw UART; firmware type and version (Z-Stack ZNP,
  EmberZNet EZSP, ZBOSS NCP, OpenThread RCP, Silabs multipan, Zigbee router images, bootloader only); chip model
  (TI ROM bootloader, EFR32 series, ESP32-H2 / C6 ROM); IEEE address.
- **Control lines**: one table of reset / bootloader-entry / run / rejoin sequences per radio type.
- **Firmware flashing**, streamed (the file is never held in RAM, about 3 KB of state): TI ROM BSL (`.hex`),
  Silabs Gecko bootloader (`.gbl` over XMODEM), Espressif ROM loader (`.bin`). Files are checked before anything is erased.
- **Pure frame codecs** the probes need and that a coordinator can reuse: Z-Stack MT (`mt.h`), ZBOSS NCP frames
  (`zboss_frame.h`), ASH / EZSP framing (`zb_ash_codec.h`, header-only).

No tasks, no heap outside a flash job, no ESP-IDF types in the API: the application owns the UART and the RST / BSL
lines and passes them as callbacks (`zb_radio_io_t`). About 24 KB of flash with flashing, fits a normal partition table.

It is used by:

- [xzg_zigbee_coordinator](https://github.com/xyzroe/xzg_zigbee_coordinator): the local Zigbee coordinator (Z-Stack, EZSP, ZBOSS
  stacks) depends on this component and reuses its codecs; its `CONFIG_XZG_ZIGBEE` selects `CONFIG_XZG_ZIGBEE_RADIO`.
- [XZG firmware](https://github.com/xyzroe/XZG): the radio card of the UART page (detect, firmware from the XZG-MT repository,
  a link or a file) and `/api/radiofw/*`. A build without the coordinator includes only this component and keeps all of it.

This component split from xzg_zigbee_coordinator in 0.8.0 (`xyzroe/xzg_zigbee_coordinator@7e6b278`); file names, Kconfig symbols and
the `zb_*` API are unchanged.

## 🧩 Supported hardware

| Radio firmware | Probe |
|---|---|
| TI Z-Stack ZNP (CC2538 / CC26x2 / CC13x2 / CC2674) | `zb_radio_probe(ZB_RADIO_ZSTACK)`: version, IEEE; chip model + factory IEEE through the ROM BSL |
| Silabs EmberZNet NCP, EZSP v8+ over ASH | `zb_radio_probe(ZB_RADIO_EZSP)`: version, build, EUI64, MFG tokens, Gecko bootloader version, chip |
| ZBOSS NCP (ESP32-H2 / C6, nRF52840) | `zb_radio_probe(ZB_RADIO_ZBOSS)`: versions, IEEE; ESP chip through the ROM loader |
| OpenThread RCP, Silabs multipan (CPC), Silabs router CLI | `zb_radio_fw_probe()` |
| Gecko bootloader only | `zb_radio_gecko_menu()`, reported by `zb_radio_detect()` as `boot_only` |

| Radio firmware flashing | File | Checked on hardware |
|---|---|---|
| TI CC2538 / CC26x2 / CC13x2 / CC2674, ROM BSL | Intel HEX | CC2652P2 (Z-Stack coordinator and router images, 115200 / 460800) |
| Silicon Labs EFR32 Series 2, Gecko bootloader | GBL | EFR32MG24 (EmberZNet NCP, router, OpenThread RCP, multipan) |
| Espressif ESP32-H2 / C6, ROM loader | merged or app `.bin` | ESP32-H2 (ZBOSS NCP, OpenThread RCP) |

Host chips: **ESP32** and **ESP32-S3**.

## 🚀 Quick start

Git dependency in the `idf_component.yml` of your main component (not published to the ESP Component Registry):

```yaml
dependencies:
  xyzroe/xzg_radio_component:
    git: https://github.com/xyzroe/xzg_radio_component.git
    version: v0.8.0   # tag, branch or commit
```

`CONFIG_XZG_ZIGBEE_RADIO` (default y) builds the probes; `CONFIG_XZG_ZIGBEE_RADIO_FLASH` (default y) adds flashing.

```c
#include "zb_radio.h"
const zb_radio_io_t io = {.write = u_write, .read = u_read, .line = u_line, .set_baud = u_baud, .log = u_log};
zb_radio_detect_t d;
zb_radio_detect(&io, &(zb_radio_detect_cfg_t){.want = ZB_RADIO_ANY, .may_reset = true}, &d);
zb_radio_info_t inf;
if (d.proto != ZB_RADIO_ANY && !d.boot_only && io.set_baud(io.ctx, d.baud) && zb_radio_probe(&io, d.proto, true, &inf))
    printf("%s: %s, chip %s\n", zb_radio_proto_name(d.proto), inf.fw, inf.chip);
```

Complete program with the UART driver and GPIO lines: [examples/radio_only](examples/radio_only).

## ⚙️ Configuration

| Symbol | Default | Meaning |
|---|---|---|
| `XZG_ZIGBEE_RADIO` | y (ESP32 / ESP32-S3) | probes, detection, sequences, codecs (`zb_radio.h`, `zb_radio_fw.h`, `mt.h`, `zboss_frame.h`) |
| `XZG_ZIGBEE_RADIO_FLASH` | y | firmware flashing (`zb_flash.h`), about 12 KB of code |
| `XZG_ZIGBEE_RADIO_BACKUP` | y | network backup / restore in the open coordinator backup format (`zb_backup.h`) |
| `XZG_ZIGBEE_RADIO_BACKUP_MAX_DEVICES` | 200 | most devices in one backup / restore (about 36 bytes of RAM each while a job runs) |

The symbol names are the ones the coordinator used before the split, so existing `sdkconfig` files keep working.

## 🔌 API

| Header | What |
|---|---|
| `zb_radio.h` | `zb_radio_io_t` callbacks, line sequences (`zb_radio_seq_run`), ZNP / EZSP / ZBOSS probes, TI BSL and ESP ROM identify, Gecko menu, `zb_radio_probe`, `zb_radio_detect` |
| `zb_radio_fw.h` | non-NCP firmware probes (Spinel, CPC, router CLI), EFR32 series / flash base, EZSP `launchStandaloneBootloader` |
| `zb_flash.h` | `zb_flash_begin` / `zb_flash_feed` / `zb_flash_end`, file sniffing and checks, progress phases |
| `zb_backup.h` | network backup / restore as zigpy open coordinator backup v1 JSON (Z2M / ZHA `coordinator_backup.json`), streaming writer / reader, TI Z-Stack 3.x.0 and Silabs EZSP ([docs/BACKUP.md](docs/BACKUP.md)) |
| `zb_radio_parse.h` | pure parsers (ZNP version, TI chip id / model, BSL checksum, EZSP version info) |
| `mt.h`, `zboss_frame.h`, `zb_ash_codec.h` | Z-Stack MT, ZBOSS NCP and ASH / EZSP frame codecs |

Details: [docs/RADIO_API.md](docs/RADIO_API.md). Flashing, file checks and safety rules: [docs/FLASHING.md](docs/FLASHING.md).

## 🧪 Tests

Host tests need only a C compiler (no IDF, no cJSON); they run with AddressSanitizer / UBSan:

```sh
sh host_test/run.sh   # test_radio, test_radio_fw, test_flash_ti / gecko / esp, test_zboss, test_scan, test_nv_ieee, test_backup
```

`host_test/fwcheck_ti.sh` and `fwcheck_sl.sh` dry-run the TI / Silabs engines over every file of the XZG-MT manifests (downloads
are only parsed).

## 🤝 Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md). Security reports: [SECURITY.md](SECURITY.md).

## 📄 License

GPL-3.0-only, see [LICENSE](LICENSE).

## 💖 Support

If you find this project useful and want to support further development, you can sponsor or donate to the author:

<p align="center">
  <a href="https://github.com/sponsors/xyzroe" title="GitHub Sponsors"><img alt="GitHub Sponsors" src="https://img.shields.io/github/sponsors/xyzroe" style="margin:6px;"/></a>
  <a href="https://www.buymeacoffee.com/xyzroe" title="Buy Me a Coffee"><img alt="Buy Me a Coffee" src="https://img.shields.io/badge/Buy%20me%20a%20coffee-%23FFDD00.svg?logo=buy-me-a-coffee&logoColor=black" style="margin:6px;"/></a>
  <a href="https://www.paypal.com/paypalme/xyzroe" title="PayPal Me"><img alt="PayPal" src="https://img.shields.io/badge/PayPal-Donate-blue.svg?logo=paypal" style="margin:6px;"/></a>
  <a href="https://nowpayments.io/donation/xyzroe" title="Crypto donation via NOWPayments"><img alt="NOWPayments" src="https://img.shields.io/badge/Crypto-NOWPayments-purple.svg?logo=bitcoin" style="margin:6px;"/></a>
</p>

## 🤖 Made with AI

This component was designed, written and tested with AI agents running on [OpenClaw](https://github.com/openclaw/openclaw).
Models: Claude Opus 5.5, Claude Sonnet 5.5 (main model and subagent workhorse) and Claude Haiku 5.5 (Anthropic); GLM 5.4 and GLM 5.3 Flash (Z.ai). Maintained by [xyzroe](https://github.com/xyzroe); provided as is, use at your own risk.
