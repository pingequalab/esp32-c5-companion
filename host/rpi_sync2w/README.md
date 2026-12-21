# SYNC-2W v1 Raspberry Pi / CardputerZero Host Bridge (`host/rpi_sync2w`)

MIT-licensed, zero-dependency host bridge that turns the two bare top-header GPIOs on **CardputerZero** (`BCM7` / `BCM22`) into a transparent, high-throughput POSIX virtual serial port (`/run/ttySCOUT0`) for **`Scout Cap v1.0`** running `esp32-c5-companion` — with **no external USB cable**, **no kernel-version lock**, and **no need to disable Raspberry Pi audio (`dtparam=audio=off`)**.

## Why SYNC-2W v1?

On CardputerZero's 14-pin top header:
- `EXT #12/#14` (`BCM14/15`, `/dev/serial0`) is the only hardware UART and is dedicated to the onboard LNA GNSS receiver (`115200 8N1`).
- `EXT #13/#5` (`BCM7/22`) connects to ESP32-C5 `GPIO6/GPIO7` and has no hardware UART mux.
- Using `rpi-fw-uart` (`/dev/ttyRFU0`) caps payload throughput at `<= 420 B/s` (32-slot VPU RX ring polled every 50 ms) and conflicts with onboard audio.

`SYNC-2W v1` keeps `Scout Cap v1.0` in standard `115200 8N1 UART1 + QUIET_HIZ` at boot (100% compatible with Cardputer-ADV), then upgrades the link on demand via `#SYNC2W,1*7F` to a synchronous half-duplex transport backed by ESP32-C5's hardware `GPSPI2` non-DMA 64-byte slave engine:

| Backend | Build Step | Target Payload Throughput | Host CPU (Idle/Scan) | Dependencies |
| :--- | :--- | :---: | :---: | :--- |
| **Pure Python `mmap`** (`scout_sync2w.py --backend python`) | Zero build | **8–12 KB/s** (`>= 4.2 KB/s` gate) | Low | Python 3.9+ stdlib only |
| **Single-File C** (`sync2w_fast.c` / `--backend c`) | 1 `cc` command | **20–30 KB/s** (`15–30 KB/s` gate) | **< 3%** (single core) | Pure POSIX `libc` only |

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
1. **`rpi-fw-uart` / `/dev/ttyRFU0` VPU Conflict Guard**: Scans `/dev/ttyRFU*`, `/proc/device-tree` (`rpi-fw-uart` / `fw-uart` nodes without `status="disabled"`), `/proc/modules`, and `/sys/bus/platform/drivers/rpi-fw-uart`. If active and `--unload-rfu` is not passed, startup aborts immediately to prevent ARM vs. VPU dual-core contention on `BCM7`. Passing `--unload-rfu` attempts `unbind` + `rmmod` and **re-scans**; if VPU still owns the pins, startup still aborts and instructs removing `dtoverlay=rpi-fw-uart` from `/boot/firmware/config.txt` and rebooting.
2. **`ext_usb_gpio_fun == 0` Guard**: Reads `/sys/class/leds/ext_usb_gpio_fun/brightness`. If non-zero (top-header `USB4` mux active), startup aborts unless `--enforce-ext-usb-zero` is passed to write and verify `0`.
3. **`BCM23 = INPUT` (`C-01`) Enforcement**: Rejects `BCM23` as `--clk-pin` or `--miso-pin`, verifies `GPFSEL2[11:9] == 0b000` upon `mmap("/dev/gpiomem")` (correcting it to `INPUT` if dirty), and restricts `GPSET0`/`GPCLR0` writes to `1 << clk_pin`.

---

## Quick Start on CardputerZero

Ensure your user is in the `gpio` group (or run with `sudo`) and enable top-header 5V if not already on:

```bash
echo 0 | sudo tee /sys/class/leds/ext_usb_gpio_fun/brightness
echo 1 | sudo tee /sys/class/leds/ext_5v_out/brightness
```

### 1. Pre-flight Check (Read-Only)

```bash
python3 /path/to/esp32-c5-companion/host/rpi_sync2w/scout_sync2w.py --check-only
```

### 2. Zero-Compile Pure Python `mmap` Backend

```bash
sudo python3 /path/to/esp32-c5-companion/host/rpi_sync2w/scout_sync2w.py \
  --backend python --pty /run/ttySCOUT0
```

### 3. Single-File C Accelerator Backend (Recommended for 20–30 KB/s)

```bash
cc -O2 -Wall -Wextra -Werror \
  /path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast.c \
  -o /path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast

# Verify offline codec & C-01 guards
/path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast --self-test

# Launch C daemon directly (or via scout_sync2w.py --backend c)
sudo /path/to/esp32-c5-companion/host/rpi_sync2w/sync2w_fast \
  --pty /run/ttySCOUT0 --half-period-ns 1500
```

### 4. Host Unit & Cross-Language Parity Tests (macOS / Linux)

```bash
python3 -m unittest discover -s /path/to/esp32-c5-companion/host/rpi_sync2w -v
```

---

## Clean Exit & Recovery

Sending `SIGINT` or `SIGTERM` to either backend:
1. Emits a `4500 µs` (`>= 3000 µs`) `EXIT_TO_UART` pulse on `BCM7`, causing ESP32-C5's IRAM ISR to release `GPIO7` to Hi-Z within `~2 µs` and restore `115200 8N1 UART1 + QUIET_HIZ`.
2. Removes `/run/ttySCOUT0` and switches `BCM7` back to `INPUT`.
3. Even on sudden host crash, ESP32-C5's `30 s` frame heartbeat watchdog automatically restores `115200 UART1 + QUIET_HIZ`.
