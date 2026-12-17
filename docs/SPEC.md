# C5+ Neutral Companion Serial Protocol Specification (v1.0)

> **License: CC0 1.0 Universal (Public Domain Dedication)**
> Anyone may freely implement, modify, extend, or embed this protocol in any firmware or host software (MIT, Apache-2.0, GPL-3.0, AGPL-3.0, or commercial) without restriction or attribution requirement.
>
> **Reference Implementation**: ESP32-C5 Companion v0.2.0 (`src/protocols/proto_c5p.{h,cpp}`). Wire format v1.0.

## 1. Transport & Line Discipline

- **Transport Ports**: `UART1` (`115200 8N1`), native `USB-CDC` (any baud), and optional generalized `PortId` auxiliary buses (`2..3`). Responses MUST route back exclusively to the originating port (source-port isolation).
- **Line termination**: `\n` (trailing `\r` ignored).
- **Maximum line length**: `240` bytes including `\n`.
- **Printable ASCII only (Idle Gate)**: Bytes outside `0x20..0x7E` (other than `\r`/`\n`) or UART hardware framing errors invalidate and discard the current line.
- **Case sensitivity**: All commands are strictly case-sensitive. Implementations **MUST NOT** normalize lines with `toUpperCase()` before protocol dispatch.
- **Quiet Hi-Z (`QUIET_HIZ`)**: On shared-bus 14-pin expansion hardware, UART TX MUST boot in high-impedance input state (`INPUT`), MUST remain silent on non-matching traffic or framing errors, MUST stay silent if `C5+QUIET` arrives while UART TX is already detached, and MUST return to Hi-Z on `C5+QUIET` or after idle timeout (`30 s`).

## 2. Host-to-Companion Commands

| Command | Arguments | Semantics |
| :--- | :--- | :--- |
| `C5+HELLO` | *(none)* | Probe presence and capabilities without starting a scan. |
| `C5+SCAN` | `[ALL\|2G\|5G]` (default `ALL`) | Acquire `OneShotScan` radio lease and perform a dual-band or single-band Wi-Fi scan (DFS 52–144, 12–14, 169–177 forced passive), then stream results. Returns `@ERR\tBUSY` if a higher-priority foreground lease cannot be preempted (note: the multi-protocol `CompanionEngine` automatically exits a competing foreground session on cross-protocol switch). |
| `C5+STOP` | *(none)* | Acknowledge stop and release scan lease to allow background operation if idle. |
| `C5+QUIET` | *(none)* | Acknowledge quiet transition (when TX is attached or on USB) and detach UART1 TX to Hi-Z input (silent if UART1 TX is already detached). |
| `C5+JSON` | `[0\|1]` | Query or toggle output encoding between compact TSV (`0`, default) and JSONL (`1`). |

## 3. Companion-to-Host Responses

### 3.1 Compact TSV Mode (Default)

- Handshake: `@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n`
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
- Access point: `{"type":"ap","bssid":"AA:BB:CC:DD:EE:FF","ch":36,"rssi":-58,"enc":"WPA2","ssid":"Lab5G"}\n`
- Completion: `{"type":"done","count":12}\n`
- Stop / quiet / mode ack: `{"type":"ok","cmd":"STOP"}\n`, `{"type":"ok","cmd":"QUIET"}\n`, `{"type":"ok","cmd":"JSON","value":1}\n`
- Busy error: `{"type":"err","code":"BUSY"}\n`

## 4. Orthogonal 5-Protocol Coexistence Matrix & Extension Rules

All coexisting protocols evaluate lines strictly case-sensitively with **0 lexical collisions** in priority order:

| Priority | Protocol | Prefix / Token Rule | Case Rule | Collision Count |
| :---: | :--- | :--- | :--- | :---: |
| 10 | Quartermaster v1 | `#HELLO`, `#PLAN`, `#START`, `#STOP`, `#IDENT`, `#LED`, `#BOOTLOADER`, `#REBOOT`, `#HUB`/`#AIR` | `#` prefix + UPPERCASE | 0 |
| 20 | **C5+ (This Spec)** | `C5+HELLO`, `C5+SCAN [ALL\|2G\|5G]`, `C5+STOP`, `C5+QUIET`, `C5+JSON [0\|1]` | `C5+` prefix | 0 |
| 30 | Evil V2 UART | `PING`, `IDENT`, `INFO`, `SCAN`, `BAND`, `CHAN`, `START`, `STOP`, `QUIET`, `CMD\|<TYPE>\|<SEQ>` | STRICT UPPERCASE | 0 |
| 40 | M5PORKCHOP | `ping`, `pork_caps`, `scan_networks`, `show_scan_results`, `stop`, `channel_view` | strict lowercase | 0 |
| 50 | Marauder-Lite | `scanall`, `sniffbeacon`, `sniffprobe`, `stopscan`, `list -a`, `channel`, `wardrive`, `clearlist` | strict lowercase | 0 |

### 4.1 Session-Level Raw Binary Bypass (`RawStream` & Baud Negotiation Extension)

Companion implementations supporting plugin protocols (e.g., future binary framing adapters) MAY allow a port to transition from the 4-layer ASCII line gate to session-level raw binary streaming and/or a higher UART baud rate (`ITransportHal::setPortBaudRate()`) **only after** an explicit case-sensitive ASCII handshake command matches and its ASCII acknowledgment is flushed at `115200`. While idle (before handshake), shared UART ports MUST enforce the 4-layer ASCII `QUIET_HIZ` gate at `115200 8N1`. Leaving the session, issuing `QUIET`, switching protocols, or hitting the `30 s` UART idle timeout MUST clear raw-stream ownership, restore `115200` baud, and re-enforce the ASCII `QUIET_HIZ` gate.
