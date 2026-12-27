# ESP32-C5 Companion (`v0.4.1`)

Hardware-agnostic, MIT-licensed, plugin-based multi-protocol dual-band (**2.4 GHz + 5 GHz**) Wi-Fi companion firmware for **ESP32-C5** (4 MB Flash, 384 KB SRAM, no PSRAM).

One firmware image lets any ESP32-C5 companion board speak **five orthogonal serial protocols with zero lexical collisions** while staying electrically silent (`QUIET_HIZ`) on shared expansion buses until addressed.

> **Status (`v0.4.1` · Stage 4 Quartermaster Unification + Native Direct-Node Hub + `obsclock1` / `#CHANMASK` + `SYNC-2W v4`)**: Combines Stage 1 (`v0.1.0` Evil-Cardputer V2.0.0 + Bruce `QUIET_HIZ` + Marauder-Lite), Stage 2 (`v0.2.0` M5PORKCHOP `JanusHog`), Stage 3 (`v0.3.0` Bruce `C5+` CC0 1.0 + 5 GHz WiGLE 1.6 Wardriving), and Stage 4 (`v0.4.1`: `board=scout-c5` alignment, `#LED,none` lock, unconditional `@I` factory-identity frame, 2048 Wi-Fi + 512 BLE dedup in the 32 KB pool, on-demand NimBLE passive `@B` observer with `16 KiB / 64 KiB` pre-start gate and synchronous host-task teardown, native direct-node ESP-NOW hub `#HUB/#PAIR/#ADMIT/#FORGET/#TO/#USB` with empty-poll sequence isolation, `obsclock1` source observation timing `#CLOCK/@T/@O`, in-session 45-country `#CHANMASK` policy discovery, reciprocal `valleytech-palpack` target, and wire-free top-port `SYNC-2W v4` hardware half-duplex PTY bridge with pure-IRAM RV32IMC ELF static audit of `Esp32C5Hal::onSync2wPcntIsr`, `GPSPI2` Mode 1 + Level-3 IRAM `PCNT` clock-boundary framing (`75 ns` 3-cycle APB glitch filter, zero GPIO edge ISR / zero software PWM), zero-contention `GPIO7/BCM22` `INPUT` pull-up handshake (`2 µs` high recheck + final-clock Pre-Tri-State), `505`-clock `63 B` CRC-16 uplink + `BUSY=0` lock, `16`-clock `2 B` CRC-7 control token, `17`-clock `2 B` `DL_GRANT` online `RX_FULL` backpressure, `504`-clock `63 B` zero-prefilled downlink (`57 B` chunks, `W15.Byte63=0x00` untouched), BCM2837 AXI-to-APB `REG_GPLEV0` write-flush barriers, `1.25 MHz` `--half-period-ns 400` default C clock, `250 ms` intra-frame stall self-healing, and `EXIT_TO_UART` token / `30 s` watchdog fallback). On a real CardputerZero (`Linux 6.18.39+rpt-rpi-v8`, zero external USB cable) seated with `Scout Cap v1.0` under concurrent dual-band Wi-Fi 6 + passive NimBLE (`ble=1`) + 4-core CPU load, `SYNC-2W v4` verified **`10,000 / 10,000` full-duplex frames with `0` CRC errors and `0` timeouts** (**`56.66 KB/s`** at `400 ns` `1.25 MHz` / **`45.49 KB/s`** at `500 ns` `1 MHz` raw wire rate), with both a single-file C accelerator and a zero-compile pure-Python `mmap("/dev/gpiomem")` fallback enforcing `G4 / BCM23 = INPUT` (`C-01`).

---

## Architecture Highlights

The Quartermaster adapter also includes a native direct-node ESP-NOW hub
candidate. See [the hub integration guide](docs/QM_HUB.md) for commands, peer
limits, ownership, transport requirements and the remaining hardware checks.
The hub listens on its home channel instead of scanning locally. Companion AIR
leaf mode and third-party or multihop relaying are not implemented.

- **Protocol-Agnostic Plugin Engine (`src/core/companion_engine.*`)**: Zero `switch(proto)` and zero protocol-specific `strcmp` in the engine. Every protocol lives in `src/protocols/` as an `IProtocolAdapter` owning its own case-sensitive `matchLine()` whitelist and registers into `ProtocolRegistry` via `ProtocolBundle`.
- **Compile-Time & Runtime Pruning**: Built-in adapters toggle independently via `C5C_ENABLE_PROTO_EVIL`, `C5C_ENABLE_PROTO_QM`, `C5C_ENABLE_PROTO_PORKCHOP`, `C5C_ENABLE_PROTO_C5P`, and `C5C_ENABLE_PROTO_MARAUDER` (`0`..`5` subsets, including zero-protocol builds), and can also be masked at runtime via `C5cSettings::disabled_proto_mask`.
- **Static 384 KB No-PSRAM Memory Model**:
  - **Purified `RadioCore`**: Single static 256-slot dual-band AP table (`sizeof(ApRecord) <= 64 B`) stripped of protocol-private fields, guarded by monotonic `generation` counters against LRU slot-reuse crosstalk. Non-blocking async scan state machine (`esp_wifi_scan_start(..., false)` + `WIFI_EVENT_SCAN_DONE`) keeps command RTT in milliseconds even during full 2.4/5 GHz sweeps.
  - **RF Startup & Self-Healing**: Enforces `QUIET_HIZ` before `150 ms` rail stabilization and automatically erases only the `"phy"` NVS calibration namespace (preserving `"c5c"` user settings) + restarts the Wi-Fi stack once if a cold dual-band sweep sees 0 APs.
  - **Radio-Off Idle Power Saving**: Automatically calls `esp_wifi_stop()` after `5 s` of scan idle or USB host disconnect while keeping native USB-CDC (`/dev/ttyACM0`) 100% online (avoiding `esp_light_sleep_start()` USB drops).
  - **Shared 32 KB `SessionScratchPool`**: Mutually exclusive foreground session protocols share one zero-cleared 32768-byte static pool. Quartermaster scanner deduplication and hub state use this same pool in their respective roles.
  - **`RadioArbiter`**: 3-tier lease arbitration (`ForegroundSession > OneShotScan > Background`) with RAII `ScopedRadioLease`.
  - **`SettingsStore` (`ISettingsHal`)**: Static POD (`<= 128 B`, `schema_ver=2`, `CRC32`) persisted to NVS `"c5c"/"cfg_v2"` with transactional rollback on save error.
- **Zero-Heap Lock-Free Sniffing & Extension Hooks**: Lock-free SPSC `PromiscuousRing` (`32 × 256 B`) feeds `CompanionEngine::onPromiscuousFrame()` for receive-only 802.11 Beacon/Probe sniffing; generalized `PortId` indexing (`0=USB-CDC`, `1=UART1`, `2..3` reserved) supports post-handshake `RawStream` binary bypass and baud negotiation (`ITransportHal::setPortBaudRate()`, auto-reverting to `115200` + `QUIET_HIZ` on exit/idle).
- **Declarative Board Single Source of Truth (`boards/*.json`)**: `boards/version.json` and board JSON descriptors deterministically generate `src/core/c5c_board_config_gen.h` via `scripts/gen_boards.py` and drive all build, verification, and host test scripts.

---

## Hardware Support & DIY Wiring

See **[docs/WIRING.md](docs/WIRING.md)** for full pinouts, Cardputer-ADV 14-pin shared-bus protection (`1 kΩ` series resistors, `QUIET_HIZ`), CardputerZero USB-C + GNSS topology, and anti-backfeed power guidance.

### Official Reference Hardware

- **PINGEQUA Scout Cap (v1.0)** (Cardputer-ADV / CardputerZero Dual-Band ESP32-C5 + LNA GNSS Expansion Cap) — plug-and-play reference hardware running the same open-source core (`cardputer-adv-ext-cap-scoutcap` board overlay with factory QC & Web Serial support). See the [Scout Cap v1.0 Wiki & Setup Guide](https://wiki.pingequa.com/scout-cap), [Scout Cap v1.0 Firmware Releases](https://github.com/pingequalab/scout-cap-firmware), and [Browser Web Flasher](https://flash.pingequa.com/devices/scout-cap).

---

## Host Ecosystem Status (Official vs. Community Preview) & Adaptation Plan

Scout Cap v1.0 and the `esp32-c5-companion` multi-protocol core are actively expanding across host firmwares under an **upstream-first** model. Existing boards receive all companion upgrades over USB-C Web Serial or `esptool` with zero hardware changes.

| Host Ecosystem | Current Status | Recommended Host Build | Notes (`v0.4.1` Companion) |
| :--- | :--- | :--- | :--- |
| **Quartermaster** (CardputerZero) | **Official Ready** | **Official Upstream** | [PR #47](https://github.com/valleytechsolutions/Quartermaster/pull/47) merged — supports wire-free `SYNC-2W v4` cold-boot auto-join, `921600` USB-C, 17-node Direct Hub, `obsclock1`, `#CHANMASK`, and on-demand BLE 5. |
| **M5PORKCHOP / OnePork** (Cardputer-ADV) | **Official Ready** | **Official Upstream** | [PR #65](https://github.com/0ct0sec/M5PORKCHOP/pull/65) merged — native `pork_caps (gps=0)` negotiation + EXT14 `G5/G6` pin protection. |
| **Evil-M5Project** (Cardputer-ADV) | **Preview Ready** (`PR #176` open) | **PINGEQUA Preview** (zero-config) or Official `v2.0.0` | [`evil-v2-preview-20261225`](https://github.com/pingequalab/Evil-M5Project/releases/tag/evil-v2-preview-20261225) ([PR #176](https://github.com/7h30th3r0n3/Evil-M5Project/pull/176)) adds zero-config `RX6/TX5` discovery, NMEA rejection, and `QUIET` teardown (one-click revert to Official on `flash.pingequa.com`). Official `v2.0.0` runs `Wardriving Master` (ESP-NOW) out of the box; wired `ESP32C5 Serial` needs manual `c5_rx=6` / `c5_tx=5`. On `v0.4.1`, 5 GHz logging uses ESP-NOW `Wardriving Master`. |
| **RaspyJack (`RJAK`)** (CardputerZero) | **Upstream PRs Open** | **Community Preview** (when released) | Five MIT PRs ([#157](https://github.com/7h30th3r0n3/Raspyjack/pull/157)–[#161](https://github.com/7h30th3r0n3/Raspyjack/pull/161)) add `SYNC-2W v4` bridging & `C5+` dual-band recon; preview `.deb` releases publish at [pingequalab/Raspyjack/releases](https://github.com/pingequalab/Raspyjack/releases). |
| **Bruce Firmware** (Cardputer-ADV) | **Upstream PR Open** | **Official `v1.17` (Safe Coexist)** | `QUIET_HIZ` ensures zero UART contention on `v1.17`; native `C5+` 5 GHz support ([PR #3229](https://github.com/BruceDevices/firmware/pull/3229)) is under upstream review. |
| **Standalone USB-C Marauder-Lite** | **Official Ready** | **Built into `v0.4.1`** | Strictly receive-only (`0 TX`) dual-band recon & diagnostics. |

### Concise Roadmap

- **Upstream PR Landing & Preview Retirement**: Track `Evil-M5Project#176`, `Raspyjack#157–#161`, and `Bruce#3229` to merge, then retire community preview channels back to unmodified official releases.
- **Optional Wired UART `WARD|` Mirroring**: Add wired `WARD|...|bssid=...` text output to `proto_evil` in a future companion release so Evil single-radio `Wardriving` and `WiFi Scan` (`c5_uart_ward`) can merge 5 GHz APs over UART alongside ESP-NOW.
- **`SYNC-2W v4` Host Guards & Ecosystem Extensions**: Finalize CardputerZero bus-occupancy/power guards (`host/rpi_sync2w`) and continue expanding multi-protocol companion coverage without breaking `G4 / BCM23 = INPUT` (`rst = -1`).

### Community & Off-the-Shelf ESP32-C5 Boards (First-Class Targets)

All targets build with `esp32:esp32:esp32c5` (`PartitionScheme=huge_app`, 3 MB `app0 @ 0x10000`, `CDCOnBoot=cdc`, `FlashMode=dio`, `FlashSize=4M`, `PSRAM=disabled`):

| Target (`boards/<name>.json`) | Output Image Prefix | UART1 RX / TX | `QUIET_HIZ` | BOOT / LED | QM Board / Capabilities |
| :--- | :--- | :--- | :---: | :--- | :--- |
| `seeed-xiao-esp32c5` | `c5c-seeed-xiao-esp32c5-v0.4.1` | GPIO12 (`D7`) / GPIO11 (`D6`) | OFF | GPIO28 / GPIO27 (active-low) | `c5` / `wifi24+wifi5+compat+ble+espnow+hub+obsclock1` |
| `valleytech-palpack` | `c5c-valleytech-palpack-v0.4.1` | GPIO12 / GPIO11 | **Forced ON** | GPIO28 / GPIO27 (active-low) | `c5` / `wifi24+wifi5+compat+ble+espnow+hub+obsclock1` |
| `esp32-c5-devkitc-1` | `c5c-esp32-c5-devkitc-1-v0.4.1` | GPIO4 / GPIO5 | OFF | GPIO28 / WS2812 GPIO27 | `c5` / `wifi24+wifi5+compat+ble+espnow+hub+obsclock1` |
| `waveshare-c5-wifi6-kit` | `c5c-waveshare-c5-wifi6-kit-v0.4.1` | GPIO4 / GPIO5 (avoids GPIO6) | OFF | GPIO28 / WS2812 GPIO27 | `c5` / `wifi24+wifi5+compat+ble+espnow+hub+obsclock1` |
| `cardputer-adv-ext-cap` | `c5c-cardputer-adv-ext-cap-v0.4.1` | GPIO6 / GPIO7 | **Forced ON** | GPIO28 / None (`#LED,none`) | `c5` / `wifi24+wifi5+compat+noled+ble+espnow+hub+obsclock1` |
| `cardputer-adv-ext-cap-scoutcap` *(Overlay)* | `scout-cap-v0.4.1` | GPIO6 / GPIO7 | **Forced ON** | GPIO28 / None (`#LED,none`) | `scout-c5` / `wifi24+wifi5+compat+noled+ble+espnow+hub+obsclock1` |

---

## Zero-Conflict 5-Protocol Wake Matrix

No global `toUpperCase()` is performed on serial input. Idle shared UART1 enforces a 4-layer gate (0 hardware framing errors + printable ASCII `0x20..0x7E` + `<= 240 B` + CR/LF line termination + case-sensitive adapter match) before attaching UART1 TX. See **[docs/SPEC.md](docs/SPEC.md)** (CC0 1.0) for the full wire specification.

| Priority | Protocol Adapter | Prefix / Token Rule | Case Rule | Collisions |
| :---: | :--- | :--- | :--- | :---: |
| 10 | **Quartermaster v1** (`src/protocols/proto_qm.*`, public protocol implementation) | Wired scanner (`#CLOCK` `obsclock1`, `#CHANMASK` 45-country masks) plus native direct hub: `#HUB`, `#USB`, `#PAIR`, `#ADMIT`, `#FORGET`, `#TO`; `#AIR` is unsupported. See [hub details](docs/QM_HUB.md), [observation clock](docs/QM_OBSERVATION_CLOCK.md), and [channel masks](docs/QM_CHANNEL_MASKS.md). | `#` + UPPERCASE | 0 |
| 20 | **C5+ Neutral Protocol** (`src/protocols/proto_c5p.*`, CC0 1.0) | `C5+HELLO`, `C5+SCAN [ALL\|2G\|5G]`, `C5+STOP`, `C5+QUIET`, `C5+JSON [0\|1]` | `C5+` prefix | 0 |
| 30 | **Evil V2 UART + BG ESP-NOW** (`src/protocols/proto_evil.*`) | `PING`, `IDENT`, `INFO`, `SCAN`, `SCAN ALL`, `BAND ALL\|2G\|5G`, `CHAN ...`, `START`, `STOP`, `QUIET`, `CMD\|<TYPE>\|<SEQ>` | STRICT UPPERCASE | 0 |
| 40 | **M5PORKCHOP / OnePork `JanusHog`** (`src/protocols/proto_porkchop.*`) | `ping`, `pork_caps` (`gps=0`, `fw=c5-companion`), `scan_networks`, `show_scan_results`, `stop`, `channel_view` | strict lowercase | 0 |
| 50 | **Marauder-Lite Recon** (`src/protocols/proto_marauder.*`) | `scanall`, `sniffbeacon`, `sniffprobe`, `stopscan`, `list -a`, `channel [-s N]`, `wardrive`, `clearlist` | strict lowercase | 0 |

---

## Flashing Prebuilt Binaries (`v0.4.1`)

Download the matching `<Output-Image-Prefix>.merged.bin` (`4 MB` full-flash image, e.g. `c5c-seeed-xiao-esp32c5-v0.4.1.merged.bin`, `c5c-valleytech-palpack-v0.4.1.merged.bin`, or `scout-cap-v0.4.1.merged.bin` from the table above) from the [Releases](https://github.com/pingequalab/esp32-c5-companion/releases) page, verify its checksum against `SHA256SUMS.txt`, and flash at `0x0`:

```bash
# esptool >= 5.0 (for esptool.py v4.x, replace write-flash with write_flash)
esptool --chip esp32c5 --port <PORT> --baud 921600 \
  write-flash --flash-mode dio --flash-freq 80m --flash-size 4MB \
  0x0 <Output-Image-Prefix>.merged.bin
```

> **Partition Note**: All targets use `PartitionScheme=huge_app` (`3 MB` `app0 @ 0x10000`). Flash the full `*.merged.bin` at `0x0` for initial installs or upgrades from default partition layouts.

---

## Build & Host Verification

```bash
# 1. Verify declarative board header sync against boards/*.json
python3 scripts/gen_boards.py --check

# 2. Run full host C++17 test matrix (zero hardware required)
bash scripts/run_host_tests.sh

# 3. Cross-compile all 6 ESP32-C5 targets and run verify_build.py binary & neutrality gate
bash scripts/build_all.sh
```

Compiled binaries (`*.bootloader.bin`, `*.partitions.bin`, `boot_app0.bin`, `*.app.bin`, `*.merged.bin`, `build-info.json`, `manifest.sha256`) are written to `build/dist/<target>/`.

---

## Licensing & RF Compliance Boundary

- **Source code**: **MIT License** (`LICENSE`).
- **Protocol specification (`docs/SPEC.md`)**: **CC0 1.0 Universal (Public Domain)** — freely embeddable in MIT, Apache-2.0, GPL-3.0, AGPL-3.0, or commercial projects without restriction.
- **Clean-room isolation**: Zero GPL/AGPL code is included.
- **RF Compliance Boundary**: Legacy text protocols (`Evil`, `Marauder-Lite`, `M5PORKCHOP`, `C5+ v1.0`) remain strictly receive-only on promiscuous sniffing (`sniffbeacon`/`sniffprobe`), and active scanning / Evil ESP-NOW wardrive broadcast operate under explicit `wifi_country_t` regulatory masks (forced passive on DFS 52–144, 12–14, and 169–177). In `C5+ v2.0`, optional controlled non-DFS raw 802.11 management/non-QoS frame transmission (`0xE0..0xE3`, intended strictly for authorized laboratory security research and testing; zero continuous RF jamming) is gated by `C5C_ENABLE_RESEARCH_TX` (default `1`; compile with `-DC5C_ENABLE_RESEARCH_TX=0` to physically strip all raw TX code) and enforces four non-bypassable guards: (1) immutable DFS `52–144` & passive-only `12–14 / 169–177` lockout (`ERR_DFS_LOCKOUT 0x43`), (2) Challenge-Response `3 s` short lease, (3) sliding-window `<= 20 fps` rate limit persisted across disarm/re-arm, and (4) `1.5 s` / `8` framing-error dead-man switch back to `115200 + QUIET_HIZ`. Firmware alone carries no standalone FCC ID, CE, or SRRC hardware certification — end-product RF compliance, FCC Part 15 / regional authorization, and lawful operation remain the responsibility of the hardware integrator and end user.
