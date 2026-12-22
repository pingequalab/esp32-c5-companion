# C5+ Neutral Companion Serial Protocol Specification (v1.0)

> **License: CC0 1.0 Universal (Public Domain Dedication)**
> Anyone may freely implement, modify, extend, or embed this protocol in any firmware or host software (MIT, Apache-2.0, GPL-3.0, AGPL-3.0, or commercial) without restriction or attribution requirement.
>
> **Reference Implementation**: ESP32-C5 Companion v0.4.1 (`src/protocols/proto_c5p.{h,cpp}`). Wire format v1.0 & v2.0.
> Note: Quartermaster v1 (`src/protocols/proto_qm.*`) emits `@I` unconditionally before `@H`, exposes `+ble+espnow+hub+obsclock1` on supported builds (`+coord1` while acting as Hub), supports `#CLOCK` (`@T` / `@O`) source observation timing and 45-country `#CHANMASK` queries, and enables on-demand passive NimBLE `@B` scanning with `16 KiB` largest-block / `64 KiB` free-heap pre-start admission (runtime floor `12 KiB / 24 KiB`).

## 1. Transport & Line Discipline

- **Transport Ports**: `UART1` (`115200 8N1`), native `USB-CDC` (any baud), and optional generalized `PortId` auxiliary buses (`2..3`). Responses MUST route back exclusively to the originating port (source-port isolation).
- **Line termination**: `\n` (trailing `\r` ignored).
- **Maximum line length**: `240` bytes including `\n`.
- **Printable ASCII only (Idle Gate)**: Bytes outside `0x20..0x7E` (other than `\t`/`\r`/`\n`) or UART hardware framing errors invalidate and discard the current line.
- **Case sensitivity**: All commands are strictly case-sensitive. Implementations **MUST NOT** normalize lines with `toUpperCase()` before protocol dispatch.
- **Quiet Hi-Z (`QUIET_HIZ`)**: On shared-bus 14-pin expansion hardware, UART TX MUST boot in high-impedance input state (`INPUT`), MUST remain silent on non-matching traffic or framing errors, MUST stay silent if `C5+QUIET` arrives while UART TX is already detached, and MUST return to Hi-Z on `C5+QUIET` or after idle timeout (`30 s`).

## 2. Host-to-Companion Commands

| Command | Arguments | Semantics |
| :--- | :--- | :--- |
| `C5+HELLO` | *(none)* | Probe presence and capabilities without starting a scan (locked 5-column TSV v1.0 handshake). |
| `C5+IDENT` | *(none)* | Stateless single-shot hardware & GNSS profile query (3-column TSV `@OK\tIDENT\tbrand=...,device=...,rev=...,gnss=...`). |
| `C5+SCAN` | `[ALL\|2G\|5G]` (default `ALL`) | Acquire `OneShotScan` radio lease and perform a dual-band or single-band Wi-Fi scan (DFS 52–144, 12–14, 169–177 forced passive), then stream results. Returns `@ERR\tBUSY` if a higher-priority foreground lease cannot be preempted (note: the multi-protocol `CompanionEngine` automatically exits a competing foreground session on cross-protocol switch). |
| `C5+STOP` | *(none)* | Acknowledge stop and release scan lease to allow background operation if idle. |
| `C5+QUIET` | *(none)* | Acknowledge quiet transition (when TX is attached or on USB) and detach UART1 TX to Hi-Z input (silent if UART1 TX is already detached). |
| `C5+JSON` | `[0\|1]` | Query or toggle output encoding between compact TSV (`0`, default) and JSONL (`1`). |

## 3. Companion-to-Host Responses

### 3.1 Compact TSV Mode (Default)

- Handshake (locked 5 columns): `@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n`
- Identity query (3 columns): `@OK\tIDENT\tbrand=<BRAND>,device=<DEVICE>,rev=<REV>,gnss=<GNSS>\n`
- Access point record (one per AP):
  `@AP\t<BSSID>\t<CH>\t<RSSI>\t<ENC>\t<SSID>\n`
  - `BSSID`: uppercase colon-separated MAC (`AA:BB:CC:DD:EE:FF`).
  - `CH`: integer Wi-Fi channel (`1..14`, `36..177`).
  - `RSSI`: signed integer dBm.
  - `ENC`: `OPEN`, `WEP`, `WPA`, `WPA2`, `WPA_WPA2`, `WPA2_ENT`, `WPA3`, `WPA2_WPA3`, `WAPI`, `OWE`, `UNKNOWN`.
  - `SSID`: printable ASCII with `\t`, `\r`, `\n` sanitized to space (empty string if hidden).
- Scan completion: `@DONE\t<count>\n`
- Stop / quiet / mode ack: `@OK\tSTOP\n`, `@OK\tQUIET\n`, `@OK\tJSON\t0\n`
- Busy / error: `@ERR\tBUSY\n` (general form: `@ERR\t<code>[\t<detail>]\n`)

### 3.2 Optional JSONL Mode (`C5+JSON 1`)

- Handshake: `{"type":"ok","proto":"C5P","ver":"1.0","chip":"ESP32-C5","bands":["2G","5G"]}\n`
- Identity: `{"type":"ok","cmd":"IDENT","brand":"<BRAND>","device":"<DEVICE>","rev":"<REV>","gnss":"<GNSS>"}\n`
- Access point: `{"type":"ap","bssid":"AA:BB:CC:DD:EE:FF","ch":36,"rssi":-58,"enc":"WPA2","ssid":"Lab5G"}\n`
- Completion: `{"type":"done","count":12}\n`
- Stop / quiet / mode ack: `{"type":"ok","cmd":"STOP"}\n`, `{"type":"ok","cmd":"QUIET"}\n`, `{"type":"ok","cmd":"JSON","value":1}\n`
- Busy error: `{"type":"err","code":"BUSY"}\n`

## 4. Orthogonal 5-Protocol Coexistence Matrix & Extension Rules

All coexisting protocols evaluate lines strictly case-sensitively with **0 lexical collisions** in priority order:

| Priority | Protocol | Prefix / Token Rule | Case Rule | Collision Count |
| :---: | :--- | :--- | :--- | :---: |
| 10 | Quartermaster v1 | Wired scanner and native direct hub: `#HELLO`, `#PLAN`, `#START`, `#STOP`, `#CLOCK`, `#CHANMASK`, `#IDENT`, `#LED`, `#BOOTLOADER`, `#REBOOT`, `#HUB`, `#USB`, `#PAIR`, `#ADMIT`, `#FORGET`, `#TO`, `#COORD`. `#AIR` is unsupported. Explicit `@I` factory identity; scanner deduplication and hub state share the 32 KB pool. See [QM_HUB.md](QM_HUB.md), [QM_OBSERVATION_CLOCK.md](QM_OBSERVATION_CLOCK.md), and [QM_CHANNEL_MASKS.md](QM_CHANNEL_MASKS.md). | `#` prefix + UPPERCASE | 0 |
| 20 | **C5+ (This Spec)** | `C5+HELLO`, `C5+IDENT`, `C5+SCAN [ALL\|2G\|5G]`, `C5+STOP`, `C5+QUIET`, `C5+JSON [0\|1]`, `C5+HELLO\tv=2.0...`, `C5+BAUD\t...` | `C5+` prefix | 0 |
| 30 | Evil V2 UART | `PING`, `IDENT`, `INFO`, `SCAN`, `BAND`, `CHAN`, `BAUD`, `START`, `STOP`, `QUIET`, `@SC\|<SEQ>\|<TYPE>[\|<PAYLOAD>]`, `CMD\|<TYPE>\|<SEQ>[\|<PAYLOAD>]` | STRICT UPPERCASE | 0 |
| 40 | M5PORKCHOP | `ping`, `pork_caps`, `scan_networks`, `show_scan_results`, `stop`, `channel_view` | strict lowercase | 0 |
| 50 | Marauder-Lite | `scanall`, `sniffbeacon`, `sniffprobe`, `stopscan`, `list -a`, `channel`, `wardrive`, `clearlist` | strict lowercase | 0 |

### 4.1 Session-Level Raw Binary Bypass (`RawStream` & Baud Negotiation Extension)

Companion implementations supporting plugin protocols (e.g., future binary framing adapters) MAY allow a port to transition from the 4-layer ASCII line gate to session-level raw binary streaming and/or a higher UART baud rate (`ITransportHal::setPortBaudRate()`) **only after** an explicit case-sensitive ASCII handshake command matches and its ASCII acknowledgment is flushed at `115200`. While idle (before handshake), shared UART ports MUST enforce the 4-layer ASCII `QUIET_HIZ` gate at `115200 8N1`. Leaving the session, issuing `QUIET`, switching protocols, or hitting the `30 s` UART idle timeout MUST clear raw-stream ownership, restore `115200` baud, and re-enforce the ASCII `QUIET_HIZ` gate.

On shared `QUIET_HIZ` expansion headers without a dedicated host hardware UART (such as CardputerZero `BCM7` / `BCM22`), `UART1` also supports the protocol-agnostic **`SYNC-2W v4`** hardware half-duplex synchronous link upgrade (`#SYNC2W,1*7F` to enter after flushing `@A,0,SYNC2W,ok,enter*<HH>` and waiting up to `60 ms` for `CLK` idle `LOW`; `#SYNC2W,0*7E` before upgrade, `EXIT_TO_UART` CRC-7 token `op=4, seq_lo5=0x15`, or `30 s` inactivity watchdog to return to `115200 8N1 + QUIET_HIZ`; rejected on USB-CDC with `@A,0,SYNC2W,err,port*<HH>`). `SYNC-2W v4` (`ver=4`) eliminates software GPIO edge timing and PWM entirely in favor of ESP32-C5 `GPSPI2` non-DMA Mode 1 (`CPOL=0, CPHA=1`, virtual `FSPICS0_IN_IDX`) paired with `PCNT` Level-3 IRAM falling-edge threshold framing (`3`-cycle `75 ns` APB glitch filter, `IO_MUX` RC `pin_filter` disabled) and zero-contention static level handshaking on `SDIO` (`GPIO7` `DRIVE_CAP_0` + internal pull-up, `BCM22` `GPPUD=2` internal pull-up with `2 µs` high recheck, final-clock Pre-Tri-State before falling edge, and BCM2837 `REG_GPLEV0` APB write-flush barriers):
1. **Phase 1 `UPLINK_TX` (C5→Host · `505` clocks)**: Fixed `63 B` CRC-protected frame `[0xA5, (4<<4)|flags, tx_seq, rx_ack_seq, len(0..56), payload[56], CRC16_CCITT_BE]` plus `Byte63 = 0x00` (clock `505` shifts out `Byte63` MSB `0`, locking `GPIO7 = LOW` as `BUSY=0`; floating-low all-`0x00` reads are deterministically rejected).
2. **Phase 2 `TOKEN_RX` (Host→C5 · `16` clocks = `2 B`, Bit 15 `= 1` Pre-Tri-State)**: `B0 = (op<<5) | (seq_lo5 & 0x1F)` (`0=ACK_NEXT`, `1=NACK_RETRY`, `2=REQ_DL_ACK`, `3=REQ_DL_NACK`, `4=EXIT_TO_UART [seq_lo5=0x15]`), `B1 = (crc7_poly09(B0)<<1) | 0x01`.
3. **Phase 3 `DL_GRANT` (C5→Host · `17` clocks = `2 B` + `BUSY=0`)**: `B0 = 0x40 | (rx_ready<<5) | (tx_seq & 0x1F)`, `B1 = ~B0`, `B2 = 0x00`; when `rx_ready == 0` (`512 B` RX ring `< 57 B` free), both sides immediately return to Phase 1 without deadlock.
4. **Phase 4 `DOWNLINK_RX` (Host→C5 · `504` clocks = `63 B`, Bit 503 `= 1` Pre-Tri-State)**: `[0x5A, dl_seq, len(0..57), payload[57], CRC16_CCITT_BE, ((~dl_seq)<<1)|0x01]` into zero-prefilled `W0..W15` (`W15.Byte63` untouched `0x00`), with `250 ms` intra-frame `PCNT` stall self-healing back to Phase 1. See `host/rpi_sync2w/README.md` for the reference MIT POSIX PTY bridge.

---

## 5. C5+ v2.0 Binary Protocol Extension (COBS + CRC-16/CCITT @ 921600)

C5+ v2.0 is a 100% backward-compatible extension negotiated from `115200 8N1` ASCII without breaking bare `C5+HELLO` (v1.0) or any coexisting protocol.

### 5.1 Two-Phase Commit (2PC) Negotiation & Baud Upgrade

1. **S0 (`BOOT_QUIET_HIZ`)**: `115200 8N1`, `UART1 TX = INPUT (Hi-Z)`.
2. **S1 (`HELLO_NEGOTIATE`)**:
   - Host sends tab-delimited: `C5+HELLO\tv=2.0[\thost=...\tmax_baud=921600\t...]\n`
   - Companion replies: `C5+HELLO_ACK\tv=2.0\tfw=<VER>\tcaps=SCAN_2G,SCAN_5G,DFS_PAS,BIN_COBS,SNIFF_EAPOL,SPEC_HIST[,TX_NON_DFS]\treg=<CC>\tbrand=<BRAND>\tdevice=<DEVICE>\trev=<REV>\tgnss=<GNSS>\n`
   - Bare `C5+HELLO\n` continues to reply `@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n` without activating a session.
3. **S2 (`BAUD_2PC_SWITCH`)**:
   - Host sends: `C5+BAUD\t<rate>\t<hex16_token>\n` (`rate` in `{115200, 230400, 460800, 921600}`; `0` also allowed on USB-CDC).
   - Companion replies at `115200`: `C5+BAUD_ACK\t<rate>\t0x<XXXX>\n`, flushes hardware TX shift register (`uart_wait_tx_done`) + `2 ms` guard silence, switches baud divider, and enters `RawStream` (`BAUD_VERIFY`).
4. **S3 (`BAUD_VERIFY`)**:
   - Host switches baud and sends COBS `MSG_PING (0x01)` carrying `token_le(2B)`.
   - Companion replies COBS `MSG_PONG (0x02)` with matching `token_le(2B)` and transitions to `ACTIVE`.
   - If verification times out (`250 ms`), companion exits `RawStream`, restores `115200`, and returns to ASCII `Negotiated` state for step-down retry (`460800` → `115200`).
5. **S4 (`ACTIVE` & Circuit Breaker)**:
   - Bidirectional `500 ms` `MSG_HEARTBEAT (0x03)`.
   - **Dead-Man Switch**: `1500 ms` without a valid COBS+CRC16 frame or `>= 8` consecutive `UART_FRM_ERR` framing errors immediately disarms TX, stops scanning/sniffing, exits `RawStream`, restores `115200`, and detaches UART1 TX back to `QUIET_HIZ`.

### 5.2 COBS + CRC-16/CCITT Wire Format

Inner frame before COBS encoding (6..252 bytes):

```text
MsgType(1B) | Flags(1B) | Seq(1B) | PayloadLen(1B, 0..246) | Payload(0..246B) | CRC16_LE(2B)
```

- **CRC-16/CCITT-FALSE**: `poly=0x1021`, `init=0xFFFF`, `refin=false`, `refout=false`, `xorout=0x0000`, computed over `MsgType..Payload` and appended little-endian.
- **COBS + `0x00` delimiter**: Total wire length is strictly `<= 254 B` (aligns with the 32x256 B lock-free SPSC ring). Any framing error resynchronizes in O(1) at the next `0x00`.

### 5.3 Message Types & 4-Level QoS Backpressure

SPSC ring occupancy `used` (`0..32`) enforces 4-level QoS backpressure:
- **P0** (Control responses; `MSG_SNIFF_EAPOL 0x31` dropped only if `used >= 31`)
- **P1** (`MSG_AP_NEW 0x10`, `MSG_SPEC_HIST 0x22`: deferred when `used >= 26`)
- **P2** (`MSG_STA_PROBE 0x12`: dropped when `used >= 18`)
- **P3** (Repeated beacons: 256-slot 3s TTL dedupe + bypassed when `used >= 10`)

| MsgType | Name | Direction | QoS | Payload (Little-Endian) |
| :---: | :--- | :---: | :---: | :--- |
| `0x01` | `MSG_PING` | Both | P0 | `token_le(2B)` |
| `0x02` | `MSG_PONG` | Both | P0 | `token_le(2B)` |
| `0x03` | `MSG_HEARTBEAT` | Both | P0 | `uptime_ms(4B) \| state_flags(1B) \| cur_ch(1B) \| spsc_used(1B) \| tx_armed_ms(2B) \| drop_p0..p3(4x2B) \| free_heap_kb(2B)` (19B) |
| `0x04` | `MSG_ACK` | C5→Host | P0 | `ref_type(1B) \| ref_seq(1B) \| status(1B)` |
| `0x05` | `MSG_ERR` | C5→Host | P0 | `ref_type(1B) \| ref_seq(1B) \| err_code(1B)` (`0x41 BUSY`, `0x42 INVALID_ARG`, `0x43 DFS_LOCKOUT`, `0x44 NOT_ARMED`, `0x45 RATE_LIMIT`, `0x46 UNSUPPORTED`) |
| `0x06` | `MSG_CMD_SCAN_CFG` | Host→C5 | P0 | `mode(1B: 0=STOP, 1=FULL_K1, 2=FAST_K3, 3=PASSIVE, 4=SNIFF_CH) \| band_mask(1B) \| fixed_ch(1B) \| flags(1B)` |
| `0x07` | `MSG_CMD_STOP` | Host→C5 | P0 | *(empty)* |
| `0x08` | `MSG_CMD_QUIET` | Host→C5 | P0 | *(empty)* |
| `0x09` | `MSG_CMD_SET_COUNTRY` | Host→C5 | P0 | `cc(2B ASCII)` |
| `0x10` | `MSG_AP_NEW` | C5→Host | P1/P3 | `bssid(6B) \| ch(1B) \| rssi(1B) \| auth(1B) \| pair(1B) \| grp(1B) \| flags(2B) \| age_ms(2B) \| ssid_len(1B) \| ssid(0..32B)` |
| `0x12` | `MSG_STA_PROBE` | C5→Host | P2 | `sta_mac(6B) \| ch(1B) \| rssi(1B) \| age_ms(2B) \| ssid_len(1B) \| ssid(0..32B)` |
| `0x22` | `MSG_SPEC_HIST` | C5→Host | P1 | `Header(6B: sweep_seq, cur_ch, dwell_ms, spsc_used, noise_calib) \| Bins_2G[13x3B] \| Bins_5G[25x3B]` (120B fixed) |
| `0x31` | `MSG_SNIFF_EAPOL` | C5→Host | P0 | `ch(1B) \| rssi(1B) \| kind(1B) \| orig_len(2B) \| frag_off(2B) \| raw(0..239B)` (`Flags` bit0=`MORE_FRAGS`, bit1=`FRAG_CONT`) |
| `0xE0` | `MSG_TX_ARM_REQ` | Host→C5 | P0 | *(empty; requires `C5C_ENABLE_RESEARCH_TX=1`)* |
| `0xE1` | `MSG_TX_ARM_CHALLENGE` | C5→Host | P0 | `nonce(4B) \| max_lease_ms(2B=3000) \| max_fps(1B=20)` |
| `0xE2` | `MSG_TX_ARM_CONFIRM` | Host→C5 | P0 | `nonce(4B) \| tag(4B)` (`FNV1a-32("C5P-TX-ARM-V2" \|\| nonce_le)`) |
| `0xE3` | `MSG_TX_RAW_FRAME` | Host→C5 | P0 | `ch(1B) \| flags(1B) \| frame_len(2B) \| raw_80211(24..242B)` (immutable DFS 52..144 / passive lockout -> `0x43`) |

> **Controlled Non-DFS TX Safety & Regulatory Boundary (`0xE0..0xE3`)**: Intended solely for authorized laboratory / security testing on non-DFS active channels allowed by `wifi_country_t` (compile with `-DC5C_ENABLE_RESEARCH_TX=0` to physically strip all TX paths). Four non-bypassable guards apply: (1) immutable DFS `52..144` & passive `12..14, 169..177` lockout (`ERR_DFS_LOCKOUT 0x43`) plus rejection (`ERR_BUSY 0x41`) while sniffing a DFS/passive channel, (2) Challenge-Response `3 s` lease, (3) `<= 20 fps` sliding-window limiter preserved across `CmdStop` / disarm / re-arm, and (4) `1.5 s` / `8` framing-error dead-man switch returning to `115200 + QUIET_HIZ`. End-product FCC Part 15 / CE / SRRC certification and lawful RF operation remain the responsibility of the integrator and operator.

### 5.4 K=3 Hot/Cold Interleaved Channel Schedule

In `FAST_K3` mode, 12 hot channels (`2.4G: 1,6,11` + `5G non-DFS: 36..48, 149..165`) are scanned every sub-cycle (active `18/35 ms`), interleaved with 1 of 3 cold banks per sub-cycle (DFS passive dwell locked at `106 ms`):
- **Bank A**: `2.4G {2,3,4}` + `5G DFS {52,56,60,64,100}`
- **Bank B**: `2.4G {5,7,8}` + `5G DFS {104,108,112,116,132}`
- **Bank C**: `2.4G {9,10,12,13,14}` + `5G DFS {120,124,128,136,140,144}` (TDWR weather radar isolated in Bank C)
