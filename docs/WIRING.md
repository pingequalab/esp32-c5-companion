# DIY Hardware Wiring & Electrical Protection Guide

This guide documents how to wire generic **ESP32-C5** (4 MB Flash, 384 KB SRAM, no PSRAM) development boards to portable host devices running **Evil-Cardputer**, **M5PORKCHOP / OnePork**, **Bruce**, **Quartermaster**, or **Marauder-Lite** serial tools.

> **Scope**: All firmware builds in this repository are hardware-agnostic and run on off-the-shelf ESP32-C5 boards. Every board descriptor lives in `boards/*.json` and generates `src/core/c5c_board_config_gen.h`.

---

## 1. First-Class Supported Boards & Default Pin Map

All targets compile with `esp32:esp32:esp32c5`, `PartitionScheme=huge_app` (3 MB `app0 @ 0x10000`), `CDCOnBoot=cdc`, `FlashMode=dio`, `FlashSize=4M`, `PSRAM=disabled`:

| Board Target (`boards/<name>.json`) | UART1 RX (C5 In) | UART1 TX (C5 Out) | `QUIET_HIZ` | BOOT Button | Status LED | Notes |
| :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **`seeed-xiao-esp32c5`** | GPIO12 (`D7`) | GPIO11 (`D6`) | OFF | GPIO28 | GPIO27 (active-low) | Compact DIY companion; verify silkscreen `D6/D7` vs `TX/RX` |
| **`esp32-c5-devkitc-1`** | GPIO4 | GPIO5 | OFF | GPIO28 | WS2812 GPIO27 | Official Espressif devkit; native USB-C (`GPIO13/14`) |
| **`waveshare-c5-wifi6-kit`** | GPIO4 | GPIO5 | OFF | GPIO28 | WS2812 GPIO27 | Explicitly avoids `GPIO6` (board-specific capacitor) |
| **`cardputer-adv-ext-cap`** | GPIO6 | GPIO7 | **Forced ON** | GPIO28 | None (`-1`) | Shared 14-pin Cardputer-ADV expansion topology |

> **Reserved ESP32-C5 Pins (Do Not Reassign)**:
> - `GPIO13` / `GPIO14`: Native USB-Serial/JTAG (`CDCOnBoot=cdc`, VID:PID `303A:1001`).
> - `GPIO15` – `GPIO22`: Internal SPI Flash.
> - `GPIO28`: Runtime `BOOT` pin (hold LOW for 5 seconds after boot to factory-reset NVS + PHY calibration).

---

## 2. Host Wiring: M5Stack Cardputer-ADV (14-Pin EXT Header)

The Cardputer-ADV top 14-pin `EXT` header shares several GPIOs across Wi-Fi companion, NFC, LoRa, and Sub-GHz modules. To coexist safely with non-C5 firmware (such as stock launcher, NFC, or LoRa), wire the companion as below and flash the `cardputer-adv-ext-cap` target (which enforces `QUIET_HIZ`).

### 2.1 Pin-by-Pin Mapping (`115200 8N1`)

| Cardputer-ADV EXT Pin | Host Signal | Direction | Series Protection | ESP32-C5 (`cardputer-adv-ext-cap`) | Generic Devkit (`devkitc-1` / `waveshare` / `xiao`) |
| :---: | :--- | :---: | :---: | :--- | :--- |
| **`#6`** | `5VOUT` | Host → C5 | TVS / Buck to 3.3 V | `5V_IN` (never feed 5 V directly to 3V3 pin) | `5V` / `VBUS` rail (with Schottky anti-backfeed) |
| **`#4`** | `GND` | Common | Direct | `GND` | `GND` |
| **`#13`** | `G5` (Host TX) | Host → C5 | **1 kΩ** series | `GPIO6` (UART1 RX) | `GPIO4` (`devkitc-1`/`waveshare`) or `GPIO12` (`xiao`) |
| **`#5`** | `G6` (Host RX) | C5 → Host | **1 kΩ** series | `GPIO7` (UART1 TX, `QUIET_HIZ` + 10 kΩ pull-up) | `GPIO5` (`devkitc-1`/`waveshare`) or `GPIO11` (`xiao`) |
| **`#3`** | `G4` (NC on `Scout Cap v1.0`) | — | NC (`C-01` lock) | **NC on `Scout Cap v1.0`** (`C-01`: hosts MUST keep `G4 = INPUT` / `rst = -1` and use 2-wire soft recovery) | Leave unconnected (`G4 = INPUT`) |
| **`#12` / `#14`** | `G13` / `G15` | Dedicated GNSS | 1 kΩ per line | Reserved for independent NMEA GNSS (`115200 8N1`) | Leave free if pairing with an external GNSS module |
| **`#1` / `#2`** | `G3` / `5VIN` | — | **NC** | Do **not** connect to `EN`, `BOOT`, or `5V` | Do **not** connect |
| **`#7–#11`** | SD / I2C (`G40/14/39/8/9`) | — | **NC** | Leave unconnected (used internally by host) | Leave unconnected |

### 2.2 Coexistence & `QUIET_HIZ` Rules on Shared Buses

1. **Idle High-Impedance TX**: On `cardputer-adv-ext-cap`, ESP32-C5 boots with UART1 TX (`GPIO7`) configured as high-impedance `INPUT` so non-C5 firmware (NFC/LoRa/Sub-GHz using `G6` as CS/BUSY) experiences zero bus contention.
2. **4-Layer ASCII Wake Gate**: UART1 TX only attaches after receiving a framing-error-free, printable-ASCII (`0x20..0x7E`), `<= 240 B`, CR/LF-terminated line that matches a case-sensitive protocol command (`PING`, `C5+HELLO`, `#HELLO`, `ping`, `scanall`, etc.).
3. **Automatic Release**: Sending `QUIET` / `C5+QUIET`, or leaving UART1 idle for `30 s`, detaches UART1 TX back to `INPUT` and restores `115200` baud.
4. **Host Firmware Discipline**: Before activating a C5 session on hosts that initialize `G6` as an output (e.g. NRF24/NFC CS), switch `G6` to `INPUT` first; when exiting, send `QUIET` (or `C5+QUIET`) before reclaiming `G6`, and always keep `G4 = INPUT` (`rst = -1`, `C-01` zero-drive rule).
5. **`GPIO7` Strap Caution**: If using `GPIO7` as UART1 TX with a 10 kΩ pull-up, ensure the host keeps `G6` in `INPUT` (not driven LOW) while ESP32-C5 is resetting so the strap level is never pulled into an invalid region.

---

## 3. Host Wiring: CardputerZero (Pi Zero 2 W / CM0)

CardputerZero's top 14-pin header exposes only **one** hardware UART on `EXT #12/#14` (`Pi GPIO14/15`, `/dev/serial0`), which is typically dedicated to an NMEA GNSS receiver (`115200 8N1`). `EXT #13/#5` (`Pi GPIO7/22`) have no hardware UART mux, and firmware software UART (`rpi-fw-uart` `/dev/ttyRFU0`) is capped at `<= 420 B/s` while conflicting with onboard audio.

### Option A — Cable-Free Top-Header `SYNC-2W v4` (`host/rpi_sync2w`)

Use the MIT-licensed `SYNC-2W v4` hardware half-duplex host bridge in `host/rpi_sync2w/` directly over the top 14-pin header with **zero external USB cable** and **no audio/kernel lock**:

1. **Top 14-Pin Header**:
   - `EXT #6` (`5VOUT`) + `EXT #4` (`GND`): Powers `Scout Cap v1.0` (`ext_5v_out = 1`).
   - `EXT #12/#14` (`BCM14/15`, `/dev/serial0 @ 115200 8N1`): Independent hardware LNA GNSS UART (100% concurrent).
   - `EXT #13` (`BCM7` → C5 `GPIO6` `CLK`) + `EXT #5` (`BCM22` ⇄ C5 `GPIO7` `SDIO`): Upgrades on demand from `115200 8N1 QUIET_HIZ` via `#SYNC2W,1*7F` to `GPSPI2` Mode 1 + Level-3 IRAM `PCNT` 4-phase hardware half-duplex (`ver=4`, `505`-clock `63 B` CRC-16 uplink + `BUSY=0`, `16`-clock `2 B` CRC-7 token, `17`-clock `2 B` `DL_GRANT` backpressure, `504`-clock `63 B` zero-prefilled downlink in `57 B` chunks, zero-contention `INPUT` pull-up turnaround with `2 µs` recheck + final-clock Pre-Tri-State, BCM2837 `REG_GPLEV0` APB write-flush barriers, and `250 ms` intra-frame stall self-healing), exposed as `/run/ttySCOUT0`.
2. **Pre-Flight Safety Guards (Built In)**:
   - Keep `ext_usb_gpio_fun = 0` (`/sys/class/leds/ext_usb_gpio_fun/brightness`) and disable `dtoverlay=rpi-fw-uart` so VPU does not contend with ARM on `BCM7`.
   - `BCM23` (`EXT #3`) is enforced as **`INPUT`** at all times (`C-01`, never driven).
3. **Dual Backends (`Linux 6.18.39+rpt-rpi-v8` CardputerZero `SYNC-2W v4` Silicon Verification)**:
   - Single-file C accelerator (**recommended**): `host/rpi_sync2w/sync2w_fast.c` at **`1.25 MHz` (`--half-period-ns 400` default; optional `--half-period-ns 500`, `--rt` / `--cpu N`)** — hardware clock-counted framing is immune to OS scheduler jitter and ESP32-C5 NimBLE (`ble=1`) radio interrupts, achieving **`10,000 / 10,000` full-duplex frames with `0` CRC errors and `0` timeouts** (**`56.66 KB/s`** wire rate at `400 ns` / **`45.49 KB/s`** at `500 ns`) under concurrent dual-band Wi-Fi 6 + passive NimBLE (`ble=1`) + 4-core CPU load.
   - Zero-compile pure Python `mmap("/dev/gpiomem")` fallback: `host/rpi_sync2w/scout_sync2w.py --backend python` — speaks the identical 4-phase `SYNC-2W v4` protocol (`GPPUD=2` pull-up, `REG_GPLEV0` APB barriers, `57 B` downlink chunks, and `C-01` `BCM23 = INPUT` enforcement) with zero compilation required.

### Option B — Full-Speed USB-C Data + Top-Header Power/GNSS (~92 KB/s)

1. **Top 14-Pin Header**: Supplies `5VOUT` (`EXT #6`) + `GND` (`EXT #4`) and carries independent hardware GNSS UART on `EXT #12/#14` (`/dev/serial0 @ 115200 8N1`).
2. **USB-C Link**: Connect a short, flexible **USB 2.0 C-to-C data cable** (10–15 cm, must include `D+/D-/CC` lines — do **not** use 2-wire charge-only cables) from CardputerZero's left-side `USB-C1` port (set hardware switch to **`Host`**) to the ESP32-C5 native USB-C port (`303A:1001`, enumerates as `/dev/ttyACM0` @ `921600`).
3. **Power & Radio-Off Idle Behavior**:
   - Do **not** rely on ESP32-C5 `esp_light_sleep_start()` over native USB-Serial/JTAG (it gates the USB clock and drops `/dev/ttyACM0`).
   - Instead, `ESP32-C5 Companion` automatically enters **Radio-Off** (`esp_wifi_stop()`) `5 s` after the host closes `/dev/ttyACM0` (or after `5 s` of explicit scan idle), cutting Wi-Fi RF current while keeping `/dev/ttyACM0` 100% online and waking transparently on the next command.
4. **Host Reset Pin Safety (`C-01`)**: Keep `Pi GPIO23` (`EXT #3`) and `Pi GPIO22` (`EXT #5`) configured as `INPUT` at boot so no open-drain reset circuit or bus contention ever occurs.

### Dedicated USB ports and the switched header USB pair

Dedicated host USB adapters are separate from the Scout two-wire connection.
They must not be confused with CardputerZero's switched top-header USB pair.
The [CardputerZero hardware reference](https://docs.m5stack.com/en/CardputerZero)
identifies USB2/USB3 as dedicated host ports and USB4 as the switchable
`EXT #1/HAT_P0` D+ and `EXT #3/HAT_P1` D- connection.

The manufacturer references describe different EXT #3 arrangements. The
[older Scout hardware reference](https://www.pingequa.com/blogs/guides-tutorials/scout-cap-cardputer-adv-hardware-architecture-specs)
maps it through `R_RST_LINK` and `Q_RST` to C5 EN, while the
[current ecosystem FAQ](https://wiki.pingequa.com/m5stack) describes Scout v1.0
EXT #3 as unpopulated/high-impedance. The
[SYNC-2W host guide](../host/rpi_sync2w/README.md) labels it NC / Legacy Reset.
These descriptions do not identify the circuit fitted to each existing unit
or stacking adapter. The [current Scout guide](https://wiki.pingequa.com/scout-cap)
still requires BCM23 as INPUT and `rst=-1` across batches. That software rule
does not, by itself, establish electrical isolation from switched USB signals.

Simultaneous Scout use and USB data on that switched header pair remain
unvalidated and must stay blocked by the host guard. Enabling it requires
manufacturer confirmation of the actual board revision or verified isolation,
followed by electrical and runtime testing. This is not a claim that every
Scout revision or stacking adapter is electrically incompatible. A firmware
update or a channel-capability reply cannot provide that isolation. This change
does not enable that USB route or change GPS pins, power control or the mux setting.

---

## 4. Electrical Protection Best Practices (DIY Checklist)

1. **Single 1 kΩ Series Resistors on Shared UART Lines**:
   - Place **one** `1 kΩ` (0603/0805 or axial) resistor in series on `TX` and **one** on `RX` (do not place `1 kΩ` on both ends).
   - Caps worst-case 3.6 V push-pull contention current to `<= 3.64 mA` while keeping `115200` baud RC edge overhead small (`< 1%` on short PCB traces, `~5%` even at 200 pF harness capacitance).
   - *Note*: Series resistors provide fault current limiting only — they are **not** 5 V-to-3.3 V level shifters or power-off isolation. Both hosts and ESP32-C5 are 3.3 V logic.
2. **Dual-Power Anti-Backfeed (Host 5V + Maintenance USB-C)**:
   - Never connect a host `5VOUT` rail directly to your PC's USB `VBUS`.
   - On custom carrier PCBs, insert a Schottky diode (e.g., `B5819W` / `1N5819HW`) from the ESP32-C5 USB `VBUS` into the local `5V_IN` rail so host `5VOUT` cannot backfeed your computer, and ensure the host `5VOUT` rail itself has reverse-current protection (Cardputer-ADV includes an internal `SS34`; CardputerZero includes an active RCP switch).
   - **Off-the-shelf devkits caution**: Many generic devkits tie their `5V` header pin directly to USB `VBUS` with no onboard anti-backfeed diode. Unless you have verified onboard Schottky protection on your board's schematic, **disconnect Host `EXT #6 (5VOUT)` before plugging the ESP32-C5 USB-C port into a PC**.
3. **3.3 V Regulator Margin**:
   - ESP32-C5 Wi-Fi 6 TX bursts require a clean 3.3 V rail rated for `>= 600 mA` peak (a 1 A synchronous buck such as `SY8088` with `10 µF + 22 µF + 100 nF` decoupling is recommended; avoid tiny 150–300 mA LDOs that brown out on 5 GHz calibration).
4. **Antenna Keep-Out**:
   - Keep PCB copper, metal shields, battery cells, and USB cables away from the ESP32-C5 PCB antenna edge to preserve 5 GHz RSSI and avoid GNSS L1 interference.

---

## 5. Quick Bench Verification (USB-C)

After flashing any target from `build/dist/<target>/` at `115200` baud over native USB-C (`303A:1001`), open a serial terminal (disable DTR/RTS auto-reset or de-assert RTS before DTR on macOS/Linux) and verify all 5 coexisting protocols:

| Send (`\n`-terminated) | Expected Response Prefix | Protocol |
| :--- | :--- | :--- |
| `PING` | `PONG fw=0.4.1` (or `PONG scoutCapFw=0.4.1` on overlay) | Evil V2 UART |
| `C5+HELLO` | `@OK\tC5P\t1.0\tESP32-C5\t2G,5G` | C5+ (CC0) |
| `pork_caps` | `pork_caps\|proto=1\|file_get=0\|gps=0\|fw=c5-companion` | M5PORKCHOP `JanusHog` |
| `#HELLO` | `@A,0,HELLO,ok,*HH` followed by `@I,1,<factory12>,<legacy12>,efuse6*HH` and `@H,1,<12-hex-node_id>,0.4.1,...,+ble+espnow+hub+obsclock1,...*HH` (NimBLE stays unallocated until `#PLAN ... ble=1` + `#START` passes `>= 16 KiB` largest-block / `>= 64 KiB` free-heap guard; real ESP32-C5 4 MB no-PSRAM heap: `~78.9 KiB` baseline / `~40.5 KiB` active / `~78.7 KiB` after `#STOP`) | Quartermaster v1 |
| `scanall` / `stopscan` | Dual-band scan summary / stop ack | Marauder-Lite |
