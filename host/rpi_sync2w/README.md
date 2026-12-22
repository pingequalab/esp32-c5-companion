# SYNC-2W v3 Raspberry Pi / CardputerZero Host Bridge (`host/rpi_sync2w`)

MIT-licensed, zero-dependency host bridge that turns the two bare top-header GPIOs on **CardputerZero** (`BCM7` / `BCM22`) into a transparent, high-throughput POSIX virtual serial port (`/run/ttySCOUT0`) for **`Scout Cap v1.0`** running `esp32-c5-companion` — with **no external USB cable**, **no kernel-version lock**, and **no need to disable Raspberry Pi audio (`dtparam=audio=off`)**.

## Why SYNC-2W v3?

On CardputerZero's 14-pin top header:
- `EXT #12/#14` (`BCM14/15`, `/dev/serial0`) is the only hardware UART and is dedicated to the onboard LNA GNSS receiver (`115200 8N1`).
- `EXT #13/#5` (`BCM7/22`) connects to ESP32-C5 `GPIO6/GPIO7` and has no hardware UART mux.
- Using `rpi-fw-uart` (`/dev/ttyRFU0`) caps payload throughput at `<= 420 B/s` (32-slot VPU RX ring polled every 50 ms) and conflicts with onboard audio.

`SYNC-2W v3` keeps `Scout Cap v1.0` in standard `115200 8N1 UART1 + QUIET_HIZ` at boot (100% compatible with Cardputer-ADV), then upgrades the link on demand via `#SYNC2W,1*7F` to a synchronous half-duplex transport backed by ESP32-C5's hardware `GPSPI2` non-DMA 64-byte slave engine and a pure-IRAM edge state machine:
- **Variable-Length Early-Stop Framing (`ver=3`)**: 1-byte `0x00` empty fast-path, 5-byte header early-stop on bad `ver`/`plen`, and compact `7 + plen` (`7..64 B`) reads with trailing `CRC16(frame, 5 + plen)` (ACK-only frames clock 7 B instead of 64 B).
- **12 µs Pre-Control Low Guard (`PRE_CTRL_LOW_US = 12`)**: Guarantees `CLK` stays `LOW >= 12 µs` after the final SPI bit before raising any control pulse, preventing `< 3.5 µs` ISR `dirty_pulse_` coalescing at `1 MHz` (`--half-period-ns 500`).
- **Orthogonal Tight Pulse Windows & `28–32 B` Downlink Chunks**: `CLK < 55 µs` (`warn=48`), `ACK 95 µs` (`75..240 µs`, dual-pulse `ACK_DATA` `20 µs` gap inside `12..250 µs`), `COMMIT 180 µs` (`160..340 µs`), `ENTER_DL 460 µs` (`380..650 µs`), `NAK 1000 µs` (`800..1500 µs`), relaxed downlink PWM (`2..22 / 26..115 µs`), `32 B` C / `28 B` Python downlink chunking, 3-pulse `EXIT_TO_UART`, and single `>= 3 ms` lossless `RESYNC`.
- **Optional Linux Scheduling & Unidirectional Telemetry**: Keeps OS scheduler freedom under default `SCHED_OTHER` (avoiding wake-affine single-core ping-pong), automatically pins to the highest online core when `SCHED_FIFO` (`--rt` / `--rt-prio N`, non-fatal fallback on `EPERM`) succeeds or when `--cpu N` (`>= 0`) is passed (`--cpu -1` disables pinning), and reports pure unidirectional burst telemetry (`uni_kbps` across `>= 6` frames / `>= 300 B`).

| Backend | Build Step | CardputerZero `SYNC-2W v3` Measured Throughput (`Linux 6.18.39+rpt-rpi-v8` Non-RT) | 60 s Wi-Fi + BLE + GNSS Soak & CPU | Dependencies |
| :--- | :--- | :--- | :--- | :--- |
| **Single-File C** (`sync2w_fast.c` / `--backend c`) | 1 `cc` command | **`26.98 KB/s`** half-duplex (`64.2×` `rpi-fw-uart`, `2.02×` `v2`) / **`54.70 KB/s`** unidirectional (`1 MHz`, `--half-period-ns 500`) | **`1.54%` CPU**, `0` app errors/drops, `1,328` GNSS, `handshakes=1` | Pure POSIX `libc` only |
| **Pure Python `mmap`** (`scout_sync2w.py --backend python`) | Zero build | **`14.27 KB/s`** half-duplex (`34.0×` `rpi-fw-uart`, `1.73×` `v2`) / **`23.07 KB/s`** unidirectional (unrolled `nops=1`) | **`3.35%` CPU**, `0` app errors/drops, `1,344` GNSS, `handshakes=1` | Python 3.9+ stdlib only |

All 5 coexisting protocols (`Quartermaster v1`, `C5+`, `Evil`, `M5PORKCHOP`, `Marauder-Lite`) pass through `/run/ttySCOUT0` transparently.

---

## Hardware Pin Map & Safety Guards

| CardputerZero Top Header | Raspberry Pi BCM | `Scout Cap v1.0` ESP32-C5 | Direction / Policy |
| :---: | :---: | :---: | :--- |
| `EXT #13` | **`BCM7`** | `GPIO6` (`UART1 RX` / `FSPICLK_IN` / `PWM`) | Host → C5 (CLK + Downlink PWM; released to `INPUT` on exit) |
| `EXT #5` | **`BCM22`** | `GPIO7` (`UART1 TX` / `FSPIQ_OUT` MISO) | C5 → Host (always `INPUT` on Pi) |
| `EXT #3` | **`BCM23`** | NC / Legacy Reset | **Hard C-01 lock: ALWAYS `INPUT`, NEVER driven** |
| `EXT #12` / `#14` | `BCM14` / `BCM15` | GNSS UART (`/dev/serial0`) | Untouched (blocked from selection by default) |

### Built-in Pre-Flight Safety Guards

Both Python and C backends refuse to touch GPIO unless all guards pass:
1. **`rpi-fw-uart` / `/dev/ttyRFU0` VPU Conflict Guard**: Scans `/dev/ttyRFU*`, `/proc/device-tree`, `/proc/modules`, and `/sys/bus/platform/drivers/rpi-fw-uart`. Passing `--unload-rfu` attempts `unbind` + `rmmod` and re-scans (fail-closed).
2. **`ext_usb_gpio_fun == 0` Guard**: Reads `/sys/class/leds/ext_usb_gpio_fun/brightness` (fail-closed if non-zero or unreadable unless `--enforce-ext-usb-zero` writes and verifies `0`).
3. **`BCM23 = INPUT` (`C-01`) Enforcement**: Rejects `BCM23` as `--clk-pin` or `--miso-pin`, enforces `GPFSEL2[11:9] == 0b000` upon `mmap("/dev/gpiomem")`, and restricts `GPSET0`/`GPCLR0` writes to `1 << clk_pin`.

---

## Quick Start on CardputerZero

```bash
echo 0 | sudo tee /sys/class/leds/ext_usb_gpio_fun/brightness
echo 1 | sudo tee /sys/class/leds/ext_5v_out/brightness

# 1. Pre-flight check (read-only)
python3 /path/to/esp32-c5-companion/host/rpi_sync2w/scout_sync2w.py --check-only

# 2. Build & self-test single-file C accelerator (recommended: 1 MHz default)
cc -O2 -Wall -Wextra -Werror \
  /path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast.c \
  -o /path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast
/path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast --self-test

# 3. Launch C daemon (default 1 MHz --half-period-ns 500; optional --rt / --cpu 3)
sudo /path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast --pty /run/ttySCOUT0

# 4. Or launch pure-Python mmap fallback (zero build)
sudo python3 /path/to/esp32-c5-companion/host/rpi_sync2w/scout_sync2w.py \
  --backend python --pty /run/ttySCOUT0

# 5. Host unit & cross-language parity tests (macOS / Linux)
python3 -m unittest discover -s /path/to/esp32-c5-companion/host/rpi_sync2w -v
```

---

## Clean Exit & Recovery

Sending `SIGINT` or `SIGTERM` emits 3 consecutive `4500 µs` (`200 µs` LOW gaps) `EXIT_TO_UART` pulses on `BCM7`, restoring `115200 8N1 UART1 + QUIET_HIZ`, removing `/run/ttySCOUT0`, and releasing `BCM7` to `INPUT` (with ESP32-C5's `30 s` watchdog as crash fallback).
