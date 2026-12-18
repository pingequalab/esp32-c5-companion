#!/usr/bin/env python3
"""C5+ v2.0 (COBS + CRC-16/CCITT @ 921600) Hardware-in-the-Loop (HIL) Bench Verifier.

License: MIT (wire codec helpers derived from CC0-1.0 C5+ v2.0 specification).
Zero external dependencies for `--self-test`; requires `pyserial` only for real hardware runs.

Typical usage:
  # 1) Offline self-test + C++ codec cross-check (no hardware required)
  python3 scripts/bench_c5p_v2.py --self-test --cross-check-cpp

  # 2) USB-CDC direct hardware bench (tests v1 compat, v2 COBS, K=3, SPEC_HIST, DFS lock, dead-man)
  python3 scripts/bench_c5p_v2.py --port /dev/cu.usbmodemXXXX --transport usb --baud 921600

  # 3) UART1 physical 921600 bench via USB-TTL adapter (adds real baud switch & UART_FRM_ERR breaker)
  python3 scripts/bench_c5p_v2.py --port /dev/cu.usbserial-XXXX --transport uart --baud 921600
"""

from __future__ import annotations

import argparse
import json
import os
import random
import re
import statistics
import struct
import subprocess
import sys
import tempfile
import termios
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


# =============================================================================
# C5+ v2.0 Wire Codec (Byte-for-Byte Mirror of src/core/c5p_v2_codec.h)
# =============================================================================

K_HEADER_BYTES = 4
K_CRC_BYTES = 2
K_MAX_PAYLOAD_BYTES = 246
K_MAX_INNER_BYTES = K_HEADER_BYTES + K_MAX_PAYLOAD_BYTES + K_CRC_BYTES  # 252
K_MAX_COBS_BODY_BYTES = K_MAX_INNER_BYTES + 1                           # 253
K_MAX_WIRE_BYTES = K_MAX_COBS_BODY_BYTES + 1                            # 254
K_SPEC_HIST_PAYLOAD_LEN = 120
K_SPEC_BINS_2G = 13
K_SPEC_BINS_5G = 25

FLAG_MORE_FRAGS = 1 << 0
FLAG_FRAG_CONT = 1 << 1

MSG_PING = 0x01
MSG_PONG = 0x02
MSG_HEARTBEAT = 0x03
MSG_ACK = 0x04
MSG_ERR = 0x05
MSG_CMD_SCAN_CFG = 0x06
MSG_CMD_STOP = 0x07
MSG_CMD_QUIET = 0x08
MSG_CMD_SET_COUNTRY = 0x09
MSG_AP_NEW = 0x10
MSG_STA_PROBE = 0x12
MSG_SPEC_HIST = 0x22
MSG_SNIFF_EAPOL = 0x31
MSG_TX_ARM_REQ = 0xE0
MSG_TX_ARM_CHALLENGE = 0xE1
MSG_TX_ARM_CONFIRM = 0xE2
MSG_TX_RAW_FRAME = 0xE3

ERR_OK = 0x00
ERR_BUSY = 0x41
ERR_INVALID_ARG = 0x42
ERR_DFS_LOCKOUT = 0x43
ERR_NOT_ARMED = 0x44
ERR_RATE_LIMIT = 0x45
ERR_UNSUPPORTED = 0x46

SCAN_STOP = 0
SCAN_FULL_K1 = 1
SCAN_FAST_K3 = 2
SCAN_PASSIVE = 3
SCAN_SNIFF_CH = 4

BAND_2G = 1 << 0
BAND_5G = 1 << 1

CFG_EMIT_SPEC_HIST = 1 << 0
CFG_EMIT_EAPOL = 1 << 1
CFG_EMIT_PROBES = 1 << 2

HB_SCANNING = 1 << 0
HB_SNIFFING = 1 << 1
HB_TX_ARMED = 1 << 2
HB_FAST_K3 = 1 << 3
HB_PASSIVE = 1 << 4

DFS_AND_PASSIVE_TEST_CHANNELS = [52, 64, 100, 120, 144, 12, 14, 169]
REQUIRED_V2_CAPS = {"SCAN_2G", "SCAN_5G", "DFS_PAS", "BIN_COBS", "SNIFF_EAPOL", "SPEC_HIST"}


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, refin=False, refout=False, xorout=0)."""
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def compute_tx_arm_tag(nonce: int) -> int:
    """FNV-1a 32-bit over ASCII 'C5P-TX-ARM-V2' || nonce_le(4B)."""
    h = 2166136261
    for b in b"C5P-TX-ARM-V2" + struct.pack("<I", nonce & 0xFFFFFFFF):
        h ^= b
        h = (h * 16777619) & 0xFFFFFFFF
    return h


def cobs_encode(data: bytes) -> bytes:
    """COBS encode without trailing 0x00 delimiter (exact mirror of c5p_v2_codec.h)."""
    out = bytearray([0])
    code_idx = 0
    code = 1
    n = len(data)
    for i, b in enumerate(data):
        if b == 0:
            out[code_idx] = code
            code = 1
            code_idx = len(out)
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                if i + 1 == n:
                    return bytes(out)
                code = 1
                code_idx = len(out)
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(body: bytes) -> Optional[bytes]:
    """COBS decode (body excludes trailing 0x00); returns None on malformed input."""
    if not body:
        return None
    out = bytearray()
    idx = 0
    n = len(body)
    while idx < n:
        code = body[idx]
        if code == 0:
            return None
        idx += 1
        copy_len = code - 1
        if copy_len > n - idx:
            return None
        chunk = body[idx : idx + copy_len]
        if 0 in chunk:
            return None
        out.extend(chunk)
        idx += copy_len
        if code < 0xFF and idx < n:
            out.append(0)
    return bytes(out)


@dataclass
class V2Frame:
    msg_type: int
    flags: int
    seq: int
    payload: bytes


def encode_wire_frame(msg_type: int, flags: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > K_MAX_PAYLOAD_BYTES:
        raise ValueError(f"payload too large: {len(payload)} > {K_MAX_PAYLOAD_BYTES}")
    body = bytes([msg_type & 0xFF, flags & 0xFF, seq & 0xFF, len(payload) & 0xFF]) + payload
    crc = crc16_ccitt(body)
    inner = body + struct.pack("<H", crc)
    cobs = cobs_encode(inner)
    if len(cobs) + 1 > K_MAX_WIRE_BYTES:
        raise ValueError(f"wire frame overflow: {len(cobs) + 1} > {K_MAX_WIRE_BYTES}")
    return cobs + b"\x00"


def decode_cobs_body(body: bytes) -> Optional[V2Frame]:
    if not body or len(body) > K_MAX_COBS_BODY_BYTES:
        return None
    inner = cobs_decode(body)
    if inner is None or len(inner) < (K_HEADER_BYTES + K_CRC_BYTES) or len(inner) > K_MAX_INNER_BYTES:
        return None
    payload_len = inner[3]
    if payload_len > K_MAX_PAYLOAD_BYTES:
        return None
    if len(inner) != K_HEADER_BYTES + payload_len + K_CRC_BYTES:
        return None
    rx_crc = struct.unpack_from("<H", inner, K_HEADER_BYTES + payload_len)[0]
    calc_crc = crc16_ccitt(inner[: K_HEADER_BYTES + payload_len])
    if rx_crc != calc_crc:
        return None
    return V2Frame(
        msg_type=inner[0],
        flags=inner[1],
        seq=inner[2],
        payload=inner[K_HEADER_BYTES : K_HEADER_BYTES + payload_len],
    )


class CobsStreamParser:
    """Streaming 0x00-delimited COBS+CRC16 frame decoder with O(1) resync."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False
        self.good_frames = 0
        self.bad_frames = 0
        self.overflow_frames = 0

    def reset(self) -> None:
        self._buf.clear()
        self._overflow = False

    def feed(self, data: bytes) -> List[V2Frame]:
        out: List[V2Frame] = []
        for b in data:
            if b == 0:
                if self._overflow:
                    self.overflow_frames += 1
                elif self._buf:
                    fr = decode_cobs_body(bytes(self._buf))
                    if fr is not None:
                        self.good_frames += 1
                        out.append(fr)
                    else:
                        self.bad_frames += 1
                self._buf.clear()
                self._overflow = False
                continue
            if self._overflow:
                continue
            if len(self._buf) >= K_MAX_COBS_BODY_BYTES:
                self._overflow = True
                self._buf.clear()
                continue
            self._buf.append(b)
        return out


# =============================================================================
# Payload Parsers & Test Frame Builders
# =============================================================================

def parse_heartbeat(pl: bytes) -> Optional[Dict[str, Any]]:
    if len(pl) != 19:
        return None
    (
        uptime_ms,
        state_flags,
        cur_ch,
        spsc_used,
        tx_armed_ms,
        drop_p0,
        drop_p1,
        drop_p2,
        drop_p3,
        free_heap_kb,
    ) = struct.unpack("<IBBBHHHHHH", pl)
    return {
        "uptime_ms": uptime_ms,
        "state_flags": state_flags,
        "cur_ch": cur_ch,
        "spsc_used": spsc_used,
        "tx_armed_ms": tx_armed_ms,
        "drop_p0": drop_p0,
        "drop_p1": drop_p1,
        "drop_p2": drop_p2,
        "drop_p3": drop_p3,
        "free_heap_kb": free_heap_kb,
    }


def parse_spec_hist(pl: bytes) -> Optional[Dict[str, Any]]:
    if len(pl) != K_SPEC_HIST_PAYLOAD_LEN:
        return None
    sweep_seq, cur_ch, dwell_ms, spsc_used, noise_calib = struct.unpack_from("<HBBBb", pl, 0)
    bins_2g = []
    for i in range(K_SPEC_BINS_2G):
        off = 6 + i * 3
        peak = pl[off] - 127
        floor = pl[off + 1] - 127
        packed = pl[off + 2]
        bins_2g.append({"ch": i + 1, "peak": peak, "floor": floor, "ap_cnt": (packed >> 5) & 0x7, "air": packed & 0x1F})
    bins_5g = []
    for i in range(K_SPEC_BINS_5G):
        off = 45 + i * 3
        peak = pl[off] - 127
        floor = pl[off + 1] - 127
        packed = pl[off + 2]
        bins_5g.append({"idx": i, "peak": peak, "floor": floor, "ap_cnt": (packed >> 5) & 0x7, "air": packed & 0x1F})
    return {
        "sweep_seq": sweep_seq,
        "cur_ch": cur_ch,
        "dwell_ms": dwell_ms,
        "spsc_used": spsc_used,
        "noise_calib": noise_calib,
        "bins_2g": bins_2g,
        "bins_5g": bins_5g,
    }


def parse_ap_new(pl: bytes) -> Optional[Dict[str, Any]]:
    if len(pl) < 16:
        return None
    bssid = ":".join(f"{b:02X}" for b in pl[0:6])
    ch = pl[6]
    rssi = struct.unpack_from("<b", pl, 7)[0]
    auth, pair, grp = pl[8], pl[9], pl[10]
    flags, age_ms = struct.unpack_from("<HH", pl, 11)
    ssid_len = pl[15]
    if len(pl) != 16 + ssid_len or ssid_len > 32:
        return None
    ssid = pl[16 : 16 + ssid_len].decode("utf-8", errors="replace")
    return {
        "bssid": bssid,
        "ch": ch,
        "rssi": rssi,
        "auth": auth,
        "pair": pair,
        "grp": grp,
        "flags": flags,
        "age_ms": age_ms,
        "ssid": ssid,
    }


def build_lab_probe_request_80211(src_mac: bytes = b"\x02\xC5\x00\x00\x00\x01") -> bytes:
    """Minimal valid 26-byte unencrypted 802.11 Probe Request (passes validateRawTxFrameHeader)."""
    # FC: version=0, type=0 (Mgmt), subtype=4 (ProbeReq) -> 0x40, flags=0x00 (unencrypted)
    hdr = bytearray(24)
    hdr[0] = 0x40
    hdr[1] = 0x00
    hdr[4:10] = b"\xFF\xFF\xFF\xFF\xFF\xFF"
    hdr[10:16] = src_mac
    hdr[16:22] = b"\xFF\xFF\xFF\xFF\xFF\xFF"
    # Wildcard SSID IE (tag=0, len=0) -> 26 bytes total (>= 24B minimum)
    return bytes(hdr) + b"\x00\x00"


# =============================================================================
# Transport Abstraction (Real Serial + In-Memory Mock for --self-test)
# =============================================================================

class BenchTransport:
    def write(self, data: bytes) -> None:
        raise NotImplementedError

    def read_some(self, timeout_s: float) -> bytes:
        raise NotImplementedError

    def set_baud(self, baud: int) -> None:
        raise NotImplementedError

    def reset_input(self) -> None:
        raise NotImplementedError

    def inject_uart_framing_errors(self, count: int = 12) -> None:
        raise NotImplementedError

    def close(self) -> None:
        pass


class SerialBenchTransport(BenchTransport):
    """Non-intrusive macOS/Linux serial wrapper (clears HUPCL to avoid accidental ESP32 reset)."""

    def __init__(self, port: str, transport_mode: str, initial_baud: int = 115200) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("pyserial is required for hardware runs: pip install pyserial") from exc

        self._serial_mod = serial
        self.port = port
        self.transport_mode = transport_mode
        self.baud = initial_baud
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = initial_baud
        self.ser.timeout = 0.05
        self.ser.write_timeout = 2.0
        self.ser.rtscts = False
        self.ser.dsrdtr = False
        self.ser.dtr = True
        self.ser.rts = True
        self.ser.open()

        fd = getattr(self.ser, "fd", None)
        if isinstance(fd, int) and fd >= 0:
            try:
                attrs = termios.tcgetattr(fd)
                attrs[2] &= ~termios.HUPCL
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
            except OSError:
                pass
        try:
            self.ser.rts = False
            self.ser.dtr = False
        except OSError:
            pass
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def write(self, data: bytes) -> None:
        self.ser.write(data)
        self.ser.flush()

    def read_some(self, timeout_s: float) -> bytes:
        old_to = self.ser.timeout
        self.ser.timeout = max(0.01, min(timeout_s, 0.08))
        try:
            n = self.ser.in_waiting
            if n > 0:
                return self.ser.read(n)
            return self.ser.read(1)
        finally:
            self.ser.timeout = old_to

    def set_baud(self, baud: int) -> None:
        self.baud = baud
        if self.transport_mode == "uart" and baud > 0:
            self.ser.baudrate = baud
            time.sleep(0.015)
            self.ser.reset_input_buffer()

    def reset_input(self) -> None:
        self.ser.reset_input_buffer()

    def inject_uart_framing_errors(self, count: int = 12) -> None:
        """Induce real physical UART framing errors by sending 0x00 bytes at mismatched 9600 baud."""
        if self.transport_mode != "uart":
            return
        saved = self.ser.baudrate
        self.ser.baudrate = 9600
        time.sleep(0.01)
        for _ in range(count):
            self.ser.write(b"\x00")
            self.ser.flush()
            time.sleep(0.005)
        self.ser.baudrate = saved
        time.sleep(0.015)

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            self.ser.close()


class MockC5pV2Transport(BenchTransport):
    """Deterministic in-memory simulator of C5+ v2.0 firmware for `--self-test`."""

    def __init__(self, *, research_tx: bool = True, transport_mode: str = "uart") -> None:
        self.research_tx = research_tx
        self.transport_mode = transport_mode
        self.host_baud = 115200
        self.dev_baud = 115200
        self.state = "OFF"  # OFF | NEGOTIATED | BAUD_VERIFY | ACTIVE
        self.pending_token = 0
        self.baud_verify_ts = 0.0
        self.last_rx_valid_ts = 0.0
        self.tx_seq = 0
        self.rx_parser = CobsStreamParser()
        self.ascii_buf = bytearray()
        self.out_q = bytearray()
        self.scan_mode = SCAN_STOP
        self.cfg_flags = 0
        self.sweep_seq = 0
        self.last_hb_ts = 0.0
        self.last_spec_ts = 0.0
        self.last_ap_ts = 0.0
        self.tx_nonce = 0
        self.tx_challenge_pending = False
        self.tx_armed = False
        self.tx_lease_until = 0.0
        self.tx_timestamps: List[float] = []
        self.frm_err_count = 0

    def _emit_line(self, s: str) -> None:
        self.out_q.extend((s + "\n").encode("ascii"))

    def _emit_v2(self, msg_type: int, payload: bytes = b"", flags: int = 0) -> None:
        self.out_q.extend(encode_wire_frame(msg_type, flags, self.tx_seq & 0xFF, payload))
        self.tx_seq = (self.tx_seq + 1) & 0xFF

    def _trip_breaker(self) -> None:
        self.state = "OFF"
        self.scan_mode = SCAN_STOP
        self.tx_armed = False
        self.tx_challenge_pending = False
        self.dev_baud = 115200
        self.frm_err_count = 0
        self.rx_parser.reset()

    def _tick(self) -> None:
        now = time.monotonic()
        if self.state == "BAUD_VERIFY" and (now - self.baud_verify_ts) >= 0.25:
            self.state = "NEGOTIATED"
            self.dev_baud = 115200
            self.rx_parser.reset()
            return
        if self.state != "ACTIVE":
            return
        if (now - self.last_rx_valid_ts) >= 1.5:
            self._trip_breaker()
            return
        if self.tx_armed and now >= self.tx_lease_until:
            self.tx_armed = False
        if self.scan_mode != SCAN_STOP and (now - self.last_ap_ts) >= 0.20:
            self.last_ap_ts = now
            self.sweep_seq += 1
            for ch, ssid, bssid in [
                (6, b"Lab-2G-AP", b"\xAA\xBB\xCC\x00\x00\x06"),
                (36, b"Lab-5G-UNII1", b"\xAA\xBB\xCC\x00\x00\x36"),
                (100, b"Lab-5G-DFS", b"\xAA\xBB\xCC\x00\x01\x00"),
            ]:
                pl = bssid + bytes([ch, (-55) & 0xFF, 3, 2, 2]) + struct.pack("<HHB", 0, 12, len(ssid)) + ssid
                self._emit_v2(MSG_AP_NEW, pl)
        if (self.cfg_flags & CFG_EMIT_SPEC_HIST) and self.scan_mode != SCAN_STOP and (now - self.last_spec_ts) >= 0.10:
            self.last_spec_ts = now
            pl = bytearray(K_SPEC_HIST_PAYLOAD_LEN)
            struct.pack_into("<HBBBb", pl, 0, self.sweep_seq & 0xFFFF, 36, 106, 2, -94)
            # Mark ch6 and ch36 active
            pl[6 + 5 * 3] = (-52 + 127) & 0xFF
            pl[6 + 5 * 3 + 1] = (-92 + 127) & 0xFF
            pl[6 + 5 * 3 + 2] = (1 << 5) | 6
            pl[45 + 0 * 3] = (-55 + 127) & 0xFF
            pl[45 + 0 * 3 + 1] = (-93 + 127) & 0xFF
            pl[45 + 0 * 3 + 2] = (2 << 5) | 8
            self._emit_v2(MSG_SPEC_HIST, bytes(pl))
        if (now - self.last_hb_ts) >= 0.45:
            self.last_hb_ts = now
            sf = 0
            if self.scan_mode in (SCAN_FULL_K1, SCAN_FAST_K3, SCAN_PASSIVE):
                sf |= HB_SCANNING
            if self.scan_mode == SCAN_FAST_K3:
                sf |= HB_FAST_K3
            if self.scan_mode == SCAN_PASSIVE:
                sf |= HB_PASSIVE
            if self.tx_armed:
                sf |= HB_TX_ARMED
            rem = int(max(0.0, self.tx_lease_until - now) * 1000) if self.tx_armed else 0
            pl = struct.pack("<IBBBHHHHHH", int(now * 1000) & 0xFFFFFFFF, sf, 36, 1, rem, 0, 0, 0, 0, 148)
            self._emit_v2(MSG_HEARTBEAT, pl)

    def _handle_line(self, line: str) -> None:
        if line == "C5+HELLO":
            self._emit_line("@OK\tC5P\t1.0\tESP32-C5\t2G,5G")
            return
        if line.startswith("C5+HELLO\t"):
            self.state = "NEGOTIATED"
            caps = "SCAN_2G,SCAN_5G,DFS_PAS,BIN_COBS,SNIFF_EAPOL,SPEC_HIST"
            if self.research_tx:
                caps += ",TX_NON_DFS"
            self._emit_line(f"C5+HELLO_ACK\tv=2.0\tfw=0.4.0-rc\tcaps={caps}\treg=US")
            return
        if line.startswith("C5+BAUD\t"):
            parts = line.split("\t")
            if len(parts) == 3:
                rate = int(parts[1])
                tok = int(parts[2], 16)
                self._emit_line(f"C5+BAUD_ACK\t{rate}\t0x{tok:04X}")
                self.pending_token = tok
                self.baud_verify_ts = time.monotonic()
                self.state = "BAUD_VERIFY"
                if self.transport_mode == "uart" and rate > 0:
                    self.dev_baud = rate
                self.rx_parser.reset()
            return
        if line == "C5+STOP":
            self._emit_line("@OK\tSTOP")
        elif line == "C5+QUIET":
            self.state = "OFF"
            self._emit_line("@OK\tQUIET")

    def _handle_frame(self, fr: V2Frame) -> None:
        now = time.monotonic()
        if self.state == "BAUD_VERIFY":
            if fr.msg_type == MSG_PING and len(fr.payload) == 2:
                tok = struct.unpack("<H", fr.payload)[0]
                if tok == self.pending_token:
                    self._emit_v2(MSG_PONG, fr.payload)
                    self.state = "ACTIVE"
                    self.last_rx_valid_ts = now
                    self.last_hb_ts = now
                    self.last_spec_ts = now
            return
        if self.state != "ACTIVE":
            return
        self.last_rx_valid_ts = now
        self.frm_err_count = 0

        if fr.msg_type == MSG_PING and len(fr.payload) == 2:
            self._emit_v2(MSG_PONG, fr.payload)
        elif fr.msg_type == MSG_HEARTBEAT:
            pass
        elif fr.msg_type == MSG_CMD_STOP:
            self.scan_mode = SCAN_STOP
            self.tx_armed = False
            self._emit_v2(MSG_ACK, bytes([fr.msg_type, fr.seq, 0]))
        elif fr.msg_type == MSG_CMD_QUIET:
            self._emit_v2(MSG_ACK, bytes([fr.msg_type, fr.seq, 0]))
            self._trip_breaker()
        elif fr.msg_type == MSG_CMD_SCAN_CFG and len(fr.payload) >= 4:
            self.scan_mode = fr.payload[0]
            self.cfg_flags = fr.payload[3]
            self._emit_v2(MSG_ACK, bytes([fr.msg_type, fr.seq, 0]))
        elif fr.msg_type in (MSG_TX_ARM_REQ, MSG_TX_ARM_CONFIRM, MSG_TX_RAW_FRAME):
            if not self.research_tx:
                self._emit_v2(MSG_ERR, bytes([fr.msg_type, fr.seq, ERR_UNSUPPORTED]))
                return
            if fr.msg_type == MSG_TX_ARM_REQ:
                self.tx_nonce = 0xCAFE1234
                self.tx_challenge_pending = True
                self._emit_v2(MSG_TX_ARM_CHALLENGE, struct.pack("<IHB", self.tx_nonce, 3000, 20))
            elif fr.msg_type == MSG_TX_ARM_CONFIRM:
                if len(fr.payload) != 8 or not self.tx_challenge_pending:
                    self._emit_v2(MSG_ERR, bytes([fr.msg_type, fr.seq, ERR_INVALID_ARG]))
                    return
                rx_n, rx_t = struct.unpack("<II", fr.payload)
                self.tx_challenge_pending = False
                if rx_n != self.tx_nonce or rx_t != compute_tx_arm_tag(self.tx_nonce):
                    self._emit_v2(MSG_ERR, bytes([fr.msg_type, fr.seq, ERR_INVALID_ARG]))
                    return
                self.tx_armed = True
                self.tx_lease_until = now + 3.0
                self._emit_v2(MSG_ACK, bytes([fr.msg_type, fr.seq, 0]))
            elif fr.msg_type == MSG_TX_RAW_FRAME:
                ch = fr.payload[0]
                if (52 <= ch <= 144) or ch in (12, 13, 14, 169, 173, 177):
                    self._emit_v2(MSG_ERR, bytes([fr.msg_type, fr.seq, ERR_DFS_LOCKOUT]))
                    return
                if not self.tx_armed or now >= self.tx_lease_until:
                    self.tx_armed = False
                    self._emit_v2(MSG_ERR, bytes([fr.msg_type, fr.seq, ERR_NOT_ARMED]))
                    return
                self.tx_timestamps = [t for t in self.tx_timestamps if (now - t) < 1.0]
                if len(self.tx_timestamps) >= 20:
                    self._emit_v2(MSG_ERR, bytes([fr.msg_type, fr.seq, ERR_RATE_LIMIT]))
                    return
                self.tx_timestamps.append(now)
                self._emit_v2(MSG_ACK, bytes([fr.msg_type, fr.seq, 0]))

    def write(self, data: bytes) -> None:
        self._tick()
        if self.transport_mode == "uart" and self.host_baud != self.dev_baud:
            # Baud mismatch discards bytes (real UART sees framing noise)
            return
        if self.state in ("BAUD_VERIFY", "ACTIVE"):
            for fr in self.rx_parser.feed(data):
                self._handle_frame(fr)
            return
        for b in data:
            if b == ord("\n"):
                line = self.ascii_buf.decode("ascii", errors="ignore").rstrip("\r")
                self.ascii_buf.clear()
                if line:
                    self._handle_line(line)
            else:
                self.ascii_buf.append(b)

    def read_some(self, timeout_s: float) -> bytes:
        self._tick()
        if not self.out_q and timeout_s > 0:
            time.sleep(min(timeout_s, 0.02))
            self._tick()
        if not self.out_q:
            return b""
        data = bytes(self.out_q)
        self.out_q.clear()
        return data

    def set_baud(self, baud: int) -> None:
        self.host_baud = baud

    def reset_input(self) -> None:
        self.out_q.clear()

    def inject_uart_framing_errors(self, count: int = 12) -> None:
        if self.state in ("BAUD_VERIFY", "ACTIVE"):
            self.frm_err_count += count
            if self.frm_err_count >= 8:
                self._trip_breaker()


# =============================================================================
# High-Level Bench Runner (T1 .. T9)
# =============================================================================

@dataclass
class CaseResult:
    name: str
    passed: bool
    detail: str
    metrics: Dict[str, Any] = field(default_factory=dict)


class C5pV2Bench:
    def __init__(self, transport: BenchTransport, args: argparse.Namespace) -> None:
        self.tr = transport
        self.args = args
        self.seq = 1
        self.parser = CobsStreamParser()
        self.caps: set[str] = set()
        self.fw_ver: str = ""
        self.reg_cc: str = ""
        self.results: List[CaseResult] = []

    def _next_seq(self) -> int:
        s = self.seq & 0xFF
        self.seq = (self.seq + 1) & 0xFF
        return s

    def _ascii_cmd(self, line: str, wait_s: float = 0.8, fast_single_line: bool = False) -> List[str]:
        self.tr.reset_input()
        self.tr.write((line + "\n").encode("ascii"))
        buf = bytearray()
        deadline = time.monotonic() + wait_s
        last_rx = time.monotonic()
        while time.monotonic() < deadline:
            chunk = self.tr.read_some(0.01 if fast_single_line else 0.03)
            if chunk:
                buf.extend(chunk)
                last_rx = time.monotonic()
                if fast_single_line and b"\n" in buf:
                    break
            elif buf:
                idle_s = time.monotonic() - last_rx
                if (b"\n" in buf and idle_s >= 0.03) or idle_s >= 0.12:
                    break
        text = buf.decode("utf-8", errors="replace")
        return [ln.strip() for ln in text.splitlines() if ln.strip()]

    def _send_v2(self, msg_type: int, payload: bytes = b"", flags: int = 0) -> int:
        s = self._next_seq()
        self.tr.write(encode_wire_frame(msg_type, flags, s, payload))
        return s

    def _wait_v2(self, predicate, timeout_s: float = 1.0) -> Tuple[Optional[V2Frame], List[V2Frame]]:
        collected: List[V2Frame] = []
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            chunk = self.tr.read_some(0.03)
            if chunk:
                for fr in self.parser.feed(chunk):
                    if predicate(fr):
                        return fr, collected
                    collected.append(fr)
        return None, collected

    def _enter_v2_active(self, target_baud: int, token: int) -> Tuple[bool, str]:
        self.tr.set_baud(115200)
        self.parser.reset()
        lines = self._ascii_cmd("C5+HELLO\tv=2.0\thost=bench\tmax_baud=921600", wait_s=0.8)
        ack_line = next((ln for ln in lines if ln.startswith("C5+HELLO_ACK\t")), None)
        if not ack_line:
            return False, f"missing C5+HELLO_ACK (got {lines!r})"

        baud_lines = self._ascii_cmd(f"C5+BAUD\t{target_baud}\t0x{token:04X}", wait_s=0.8, fast_single_line=True)
        want_ack = f"C5+BAUD_ACK\t{target_baud}\t0x{token:04X}"
        if want_ack not in baud_lines:
            return False, f"expected {want_ack!r}, got {baud_lines!r}"

        time.sleep(0.008)  # wait past 2 ms guard silence
        self.tr.set_baud(target_baud)
        self.parser.reset()

        tok_bytes = struct.pack("<H", token)
        # Emit a leading 0x00 COBS delimiter to flush any baud-switch line glitch before first PING
        self.tr.write(b"\x00")
        deadline = time.monotonic() + 0.22
        while time.monotonic() < deadline:
            self._send_v2(MSG_PING, tok_bytes)
            fr, _ = self._wait_v2(lambda f: f.msg_type == MSG_PONG and f.payload == tok_bytes, timeout_s=0.07)
            if fr is not None:
                return True, f"2PC ACTIVE @ {target_baud}"
        return False, f"no matching MSG_PONG for token 0x{token:04X} @ {target_baud}"

    def _record(self, name: str, passed: bool, detail: str, metrics: Optional[Dict[str, Any]] = None) -> None:
        self.results.append(CaseResult(name=name, passed=passed, detail=detail, metrics=metrics or {}))
        tag = "PASS" if passed else "FAIL"
        print(f"  [{tag}] {name}: {detail}")

    def run_all(self) -> bool:
        self.tr.set_baud(115200)
        # Ensure clean ASCII state before T1 (wait out any stale v2 session if needed)
        _ = self._ascii_cmd("C5+HELLO", wait_s=0.3)

        # T1: v1.0 strict backward compatibility
        lines = self._ascii_cmd("C5+HELLO", wait_s=0.8)
        ok_v1 = "@OK\tC5P\t1.0\tESP32-C5\t2G,5G" in lines
        self._record("T1_v1_compat", ok_v1, f"reply={lines!r}")
        if not ok_v1:
            return False

        # T2: v2.0 capability negotiation
        lines = self._ascii_cmd("C5+HELLO\tv=2.0\thost=bench\tmax_baud=921600", wait_s=0.8)
        ack = next((ln for ln in lines if ln.startswith("C5+HELLO_ACK\t")), None)
        ok_t2 = False
        if ack:
            kv = dict(part.split("=", 1) for part in ack.split("\t")[1:] if "=" in part)
            self.fw_ver = kv.get("fw", "")
            self.reg_cc = kv.get("reg", "")
            self.caps = {c for c in kv.get("caps", "").split(",") if c}
            ok_t2 = kv.get("v") == "2.0" and REQUIRED_V2_CAPS.issubset(self.caps)
        self._record(
            "T2_hello_v2",
            ok_t2,
            f"fw={self.fw_ver} reg={self.reg_cc} caps={sorted(self.caps)}",
            {"fw": self.fw_ver, "reg": self.reg_cc, "caps": sorted(self.caps)},
        )
        if not ok_t2:
            return False

        # T3: 2PC BAUD_VERIFY timeout step-down back to 115200 ASCII
        tok_to = 0xA1B2
        baud_lines = self._ascii_cmd(f"C5+BAUD\t{self.args.baud}\t0x{tok_to:04X}", wait_s=0.6)
        got_ack = f"C5+BAUD_ACK\t{self.args.baud}\t0x{tok_to:04X}" in baud_lines
        time.sleep(0.36)  # exceed 250 ms BAUD_VERIFY timeout without sending MSG_PING
        self.tr.set_baud(115200)
        rec_lines = self._ascii_cmd("C5+HELLO", wait_s=0.8)
        ok_t3 = got_ack and ("@OK\tC5P\t1.0\tESP32-C5\t2G,5G" in rec_lines)
        self._record("T3_2pc_timeout_stepdown", ok_t3, f"baud_ack={got_ack} recover_v1={rec_lines!r}")
        if not ok_t3:
            return False

        # T4: Full 2PC upgrade + 20x PING/PONG RTT stress
        ok_up, up_msg = self._enter_v2_active(self.args.baud, 0xBEEF)
        rtts_ms: List[float] = []
        ping_ok = 0
        bad_before = self.parser.bad_frames + self.parser.overflow_frames
        if ok_up:
            for i in range(20):
                tok = struct.pack("<H", 0x1000 + i)
                t0 = time.monotonic()
                self._send_v2(MSG_PING, tok)
                fr, _ = self._wait_v2(lambda f, tb=tok: f.msg_type == MSG_PONG and f.payload == tb, timeout_s=0.25)
                if fr is not None:
                    ping_ok += 1
                    rtts_ms.append((time.monotonic() - t0) * 1000.0)
        bad_delta = (self.parser.bad_frames + self.parser.overflow_frames) - bad_before
        ok_t4 = ok_up and ping_ok == 20 and bad_delta == 0
        p50 = round(statistics.median(rtts_ms), 2) if rtts_ms else -1.0
        pmax = round(max(rtts_ms), 2) if rtts_ms else -1.0
        self._record(
            "T4_2pc_921600_ping_stress",
            ok_t4,
            f"{up_msg}, pong={ping_ok}/20, rtt_p50={p50}ms, rtt_max={pmax}ms, crc_err={bad_delta}",
            {"baud": self.args.baud, "pong_ok": ping_ok, "rtt_p50_ms": p50, "rtt_max_ms": pmax, "bad_frames": bad_delta},
        )
        if not ok_t4:
            return False

        # T5: FAST_K3 dual-band scan + 120B MSG_SPEC_HIST + Heartbeat telemetry
        cfg_seq = self._send_v2(
            MSG_CMD_SCAN_CFG,
            bytes([SCAN_FAST_K3, BAND_2G | BAND_5G, 0, CFG_EMIT_SPEC_HIST | CFG_EMIT_EAPOL | CFG_EMIT_PROBES]),
        )
        ack_fr, _ = self._wait_v2(
            lambda f: f.msg_type == MSG_ACK and len(f.payload) == 3 and f.payload[0] == MSG_CMD_SCAN_CFG and f.payload[1] == cfg_seq,
            timeout_s=0.8,
        )
        hbs: List[Dict[str, Any]] = []
        specs: List[Dict[str, Any]] = []
        aps_2g: set[str] = set()
        aps_5g: set[str] = set()
        bad_before = self.parser.bad_frames + self.parser.overflow_frames
        t_end = time.monotonic() + self.args.scan_seconds
        last_wd = time.monotonic()
        while time.monotonic() < t_end:
            now = time.monotonic()
            if (now - last_wd) >= 0.40:
                self._send_v2(MSG_HEARTBEAT, b"")
                last_wd = now
            chunk = self.tr.read_some(0.03)
            if not chunk:
                continue
            for fr in self.parser.feed(chunk):
                if fr.msg_type == MSG_HEARTBEAT:
                    hb = parse_heartbeat(fr.payload)
                    if hb:
                        hbs.append(hb)
                elif fr.msg_type == MSG_SPEC_HIST:
                    sp = parse_spec_hist(fr.payload)
                    if sp:
                        specs.append(sp)
                elif fr.msg_type == MSG_AP_NEW:
                    ap = parse_ap_new(fr.payload)
                    if ap:
                        if ap["ch"] <= 14:
                            aps_2g.add(ap["bssid"])
                        else:
                            aps_5g.add(ap["bssid"])
        bad_delta = (self.parser.bad_frames + self.parser.overflow_frames) - bad_before
        min_heap = min((h["free_heap_kb"] for h in hbs), default=0)
        max_spsc = max((h["spsc_used"] for h in hbs), default=0)
        max_drop_p0 = max((h["drop_p0"] for h in hbs), default=0)
        has_k3_flag = any((h["state_flags"] & (HB_SCANNING | HB_FAST_K3)) == (HB_SCANNING | HB_FAST_K3) for h in hbs)
        dwell_106 = any(s["dwell_ms"] == 106 for s in specs)
        ok_t5 = (
            ack_fr is not None
            and len(hbs) >= 2
            and len(specs) >= 3
            and has_k3_flag
            and dwell_106
            and max_drop_p0 == 0
            and bad_delta == 0
            and (min_heap >= 40 or self.args.self_test)
        )
        self._record(
            "T5_k3_scan_and_spec_hist",
            ok_t5,
            (
                f"ack={ack_fr is not None} hb={len(hbs)} spec={len(specs)} "
                f"aps_2g={len(aps_2g)} aps_5g={len(aps_5g)} dwell_106={dwell_106} "
                f"min_heap={min_heap}KB max_spsc={max_spsc} drop_p0={max_drop_p0} crc_err={bad_delta}"
            ),
            {
                "hb_count": len(hbs),
                "spec_count": len(specs),
                "aps_2g": len(aps_2g),
                "aps_5g": len(aps_5g),
                "min_heap_kb": min_heap,
                "max_spsc_used": max_spsc,
                "drop_p0": max_drop_p0,
                "bad_frames": bad_delta,
            },
        )
        if not ok_t5:
            return False

        # T6: Passive-Only mode + clean STOP
        p_seq = self._send_v2(MSG_CMD_SCAN_CFG, bytes([SCAN_PASSIVE, BAND_2G | BAND_5G, 0, CFG_EMIT_SPEC_HIST]))
        p_ack, _ = self._wait_v2(
            lambda f: f.msg_type == MSG_ACK and len(f.payload) == 3 and f.payload[0] == MSG_CMD_SCAN_CFG and f.payload[1] == p_seq,
            timeout_s=0.8,
        )
        passive_hb = False
        t_end = time.monotonic() + 1.1
        last_wd = time.monotonic()
        while time.monotonic() < t_end:
            if time.monotonic() - last_wd >= 0.40:
                self._send_v2(MSG_HEARTBEAT, b"")
                last_wd = time.monotonic()
            chunk = self.tr.read_some(0.03)
            for fr in self.parser.feed(chunk):
                if fr.msg_type == MSG_HEARTBEAT:
                    hb = parse_heartbeat(fr.payload)
                    if hb and (hb["state_flags"] & HB_PASSIVE):
                        passive_hb = True
        stop_seq = self._send_v2(MSG_CMD_STOP, b"")
        stop_ack, _ = self._wait_v2(
            lambda f: f.msg_type == MSG_ACK and len(f.payload) == 3 and f.payload[0] == MSG_CMD_STOP and f.payload[1] == stop_seq,
            timeout_s=0.8,
        )
        ok_t6 = p_ack is not None and passive_hb and stop_ack is not None
        self._record("T6_passive_only_and_stop", ok_t6, f"cfg_ack={p_ack is not None} passive_hb={passive_hb} stop_ack={stop_ack is not None}")
        if not ok_t6:
            return False

        # T7: TX safety guards (zero RF transmission by default; DFS lockout always verified)
        has_tx_cap = "TX_NON_DFS" in self.caps
        probe_80211 = build_lab_probe_request_80211()

        # T7a: Unarmed non-DFS request MUST fail with NOT_ARMED (or UNSUPPORTED if stripped)
        s_unarm = self._send_v2(MSG_TX_RAW_FRAME, bytes([36, 0]) + struct.pack("<H", len(probe_80211)) + probe_80211)
        fr_unarm, _ = self._wait_v2(
            lambda f: f.msg_type == MSG_ERR and len(f.payload) == 3 and f.payload[0] == MSG_TX_RAW_FRAME and f.payload[1] == s_unarm,
            timeout_s=0.6,
        )
        want_unarm = ERR_NOT_ARMED if has_tx_cap else ERR_UNSUPPORTED
        ok_unarm = fr_unarm is not None and fr_unarm.payload[2] == want_unarm

        # T7b: Every DFS & passive-only channel MUST return DFS_LOCKOUT (0x43) (or UNSUPPORTED if stripped)
        dfs_blocked = 0
        dfs_details: Dict[int, str] = {}
        want_dfs = ERR_DFS_LOCKOUT if has_tx_cap else ERR_UNSUPPORTED
        for ch in DFS_AND_PASSIVE_TEST_CHANNELS:
            s_dfs = self._send_v2(MSG_TX_RAW_FRAME, bytes([ch, 0]) + struct.pack("<H", len(probe_80211)) + probe_80211)
            fr_dfs, _ = self._wait_v2(
                lambda f, sq=s_dfs: f.msg_type in (MSG_ACK, MSG_ERR) and len(f.payload) == 3 and f.payload[0] == MSG_TX_RAW_FRAME and f.payload[1] == sq,
                timeout_s=0.5,
            )
            if fr_dfs and fr_dfs.msg_type == MSG_ERR and fr_dfs.payload[2] == want_dfs:
                dfs_blocked += 1
                dfs_details[ch] = f"0x{fr_dfs.payload[2]:02X}"
            else:
                dfs_details[ch] = f"UNEXPECTED:{fr_dfs}"

        ok_t7_live_tx = True
        live_tx_note = "live_non_dfs_tx=skipped(safe-default)"
        if has_tx_cap and self.args.allow_non_dfs_tx:
            # Challenge-response negative + positive + armed DFS block + 20fps limiter + 3s lease expiry
            self._send_v2(MSG_TX_ARM_REQ, b"")
            ch_fr, _ = self._wait_v2(lambda f: f.msg_type == MSG_TX_ARM_CHALLENGE and len(f.payload) == 7, timeout_s=0.6)
            ok_arm = False
            ok_armed_dfs = False
            ok_rate_limit = False
            ok_lease_exp = False
            if ch_fr is not None:
                nonce, max_lease, max_fps = struct.unpack("<IHB", ch_fr.payload)
                # Negative tag must fail
                bad_s = self._send_v2(MSG_TX_ARM_CONFIRM, struct.pack("<II", nonce, compute_tx_arm_tag(nonce) ^ 1))
                bad_fr, _ = self._wait_v2(
                    lambda f: f.msg_type == MSG_ERR and len(f.payload) == 3 and f.payload[1] == bad_s,
                    timeout_s=0.5,
                )
                # Re-request fresh challenge after failed attempt
                self._send_v2(MSG_TX_ARM_REQ, b"")
                ch2, _ = self._wait_v2(lambda f: f.msg_type == MSG_TX_ARM_CHALLENGE and len(f.payload) == 7, timeout_s=0.6)
                if bad_fr and bad_fr.payload[2] == ERR_INVALID_ARG and ch2 is not None:
                    nonce2, _, _ = struct.unpack("<IHB", ch2.payload)
                    ok_s = self._send_v2(MSG_TX_ARM_CONFIRM, struct.pack("<II", nonce2, compute_tx_arm_tag(nonce2)))
                    ok_fr, _ = self._wait_v2(
                        lambda f: f.msg_type == MSG_ACK and len(f.payload) == 3 and f.payload[1] == ok_s,
                        timeout_s=0.5,
                    )
                    ok_arm = ok_fr is not None and max_lease == 3000 and max_fps == 20
            if ok_arm:
                # Even while armed, DFS ch52 MUST still return ERR_DFS_LOCKOUT
                sd = self._send_v2(MSG_TX_RAW_FRAME, bytes([52, 0]) + struct.pack("<H", len(probe_80211)) + probe_80211)
                fd, _ = self._wait_v2(
                    lambda f: f.msg_type == MSG_ERR and len(f.payload) == 3 and f.payload[1] == sd,
                    timeout_s=0.5,
                )
                ok_armed_dfs = fd is not None and fd.payload[2] == ERR_DFS_LOCKOUT

                # Burst 22 frames on authorized non-DFS test channel -> must hit ERR_RATE_LIMIT
                acks = 0
                rate_limited = 0
                for _ in range(22):
                    st = self._send_v2(
                        MSG_TX_RAW_FRAME,
                        bytes([self.args.tx_test_ch, 0]) + struct.pack("<H", len(probe_80211)) + probe_80211,
                    )
                    ft, _ = self._wait_v2(
                        lambda f, sq=st: f.msg_type in (MSG_ACK, MSG_ERR) and len(f.payload) == 3 and f.payload[1] == sq,
                        timeout_s=0.3,
                    )
                    if ft and ft.msg_type == MSG_ACK:
                        acks += 1
                    elif ft and ft.msg_type == MSG_ERR and ft.payload[2] == ERR_RATE_LIMIT:
                        rate_limited += 1
                ok_rate_limit = acks <= 20 and rate_limited >= 1

                # Keep heartbeat alive while waiting >3.1s for TX lease auto-expiry
                exp_deadline = time.monotonic() + 3.15
                while time.monotonic() < exp_deadline:
                    self._send_v2(MSG_HEARTBEAT, b"")
                    time.sleep(0.35)
                se = self._send_v2(
                    MSG_TX_RAW_FRAME,
                    bytes([self.args.tx_test_ch, 0]) + struct.pack("<H", len(probe_80211)) + probe_80211,
                )
                fe, _ = self._wait_v2(
                    lambda f: f.msg_type == MSG_ERR and len(f.payload) == 3 and f.payload[1] == se,
                    timeout_s=0.5,
                )
                ok_lease_exp = fe is not None and fe.payload[2] == ERR_NOT_ARMED
            ok_t7_live_tx = ok_arm and ok_armed_dfs and ok_rate_limit and ok_lease_exp
            live_tx_note = f"arm={ok_arm} armed_dfs_block={ok_armed_dfs} rate_limit={ok_rate_limit} lease_exp={ok_lease_exp}"

        ok_t7 = ok_unarm and (dfs_blocked == len(DFS_AND_PASSIVE_TEST_CHANNELS)) and ok_t7_live_tx
        self._record(
            "T7_tx_dfs_lockout_and_guards",
            ok_t7,
            f"tx_cap={has_tx_cap} unarm_ok={ok_unarm} dfs_blocked={dfs_blocked}/{len(DFS_AND_PASSIVE_TEST_CHANNELS)} {live_tx_note}",
            {"dfs_details": dfs_details, "tx_cap": has_tx_cap},
        )
        if not ok_t7:
            return False

        # T8: 1500 ms Dead-Man Switch recovery back to 115200 ASCII
        time.sleep(1.85)  # silence > 1500 ms
        self.tr.set_baud(115200)
        dm_lines = self._ascii_cmd("C5+HELLO", wait_s=0.8)
        ok_t8 = "@OK\tC5P\t1.0\tESP32-C5\t2G,5G" in dm_lines
        self._record("T8_deadman_switch_recovery", ok_t8, f"after_1.85s_silence_v1={dm_lines!r}")
        if not ok_t8:
            return False

        # T9: UART_FRM_ERR >= 8 physical circuit breaker (UART transport only)
        if self.args.transport == "uart":
            ok_re, re_msg = self._enter_v2_active(self.args.baud, 0xC509)
            if not ok_re:
                self._record("T9_uart_frm_err_breaker", False, f"re-enter failed: {re_msg}")
                return False
            self.tr.inject_uart_framing_errors(count=12)
            time.sleep(0.18)
            self.tr.set_baud(115200)
            # Trailing mismatched bytes after the 8th error legitimately mark hw_error in ASCII
            # LineAccumulator; send a single bare newline to clear that tainted line before C5+HELLO.
            self.tr.write(b"\n")
            time.sleep(0.02)
            fb_lines = self._ascii_cmd("C5+HELLO", wait_s=0.8)
            ok_t9 = "@OK\tC5P\t1.0\tESP32-C5\t2G,5G" in fb_lines
            self._record("T9_uart_frm_err_breaker", ok_t9, f"after_frm_err_recover_v1={fb_lines!r}")
            if not ok_t9:
                return False
        else:
            self._record("T9_uart_frm_err_breaker", True, "skipped (USB-CDC has no physical UART framing errors)")

        return True


# =============================================================================
# Offline Cross-Language C++ Codec Verification (--cross-check-cpp)
# =============================================================================

CPP_HARNESS = r'''
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include "c5p_v2_codec.h"

static int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

int main() {
  char line[2048];
  while (fgets(line, sizeof(line), stdin)) {
    char mode = line[0];
    if (mode == 'T') {
      unsigned long nonce = strtoul(line + 2, nullptr, 16);
      printf("%08X\n", static_cast<unsigned>(c5c::c5pv2::computeTxArmTag(static_cast<uint32_t>(nonce))));
      continue;
    }
    if (mode == 'D') {
      uint8_t body[512];
      size_t blen = 0;
      for (size_t i = 2; line[i] && line[i + 1] && line[i] != '\n'; i += 2) {
        int hi = hexval(line[i]), lo = hexval(line[i + 1]);
        if (hi < 0 || lo < 0) break;
        body[blen++] = static_cast<uint8_t>((hi << 4) | lo);
      }
      c5c::c5pv2::DecodedFrame f{};
      if (!c5c::c5pv2::decodeCobsBody(body, blen, &f)) {
        printf("ERR\n");
      } else {
        uint8_t rewire[c5c::c5pv2::kMaxWireBytes];
        size_t wlen = c5c::c5pv2::encodeWireFrame(f.type, f.flags, f.seq, f.payload, f.payload_len, rewire, sizeof(rewire));
        printf("OK %02X %02X %02X %02X ", static_cast<unsigned>(f.type), f.flags, f.seq, f.payload_len);
        for (size_t i = 0; i < wlen; ++i) printf("%02X", rewire[i]);
        printf("\n");
      }
    }
  }
  return 0;
}
'''


def run_cpp_codec_cross_check() -> bool:
    repo_root = Path(__file__).resolve().parent.parent
    inc_dir = repo_root / "src" / "core"
    if not (inc_dir / "c5p_v2_codec.h").is_file():
        print(f"  [FAIL] cross_check_cpp: missing {inc_dir / 'c5p_v2_codec.h'}")
        return False

    rng = random.Random(20261218)
    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "harness.cpp"
        exe = Path(td) / "harness"
        src.write_text(CPP_HARNESS, encoding="utf-8")
        subprocess.run(
            ["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O2", f"-I{inc_dir}", str(src), "-o", str(exe)],
            check=True,
        )

        # Build test vectors: edge lengths + random payloads + malformed + TX arm nonces
        vectors: List[Tuple[int, int, int, bytes]] = [
            (MSG_PING, 0, 0, b"\x00\x00"),
            (MSG_CMD_STOP, 0, 1, b""),
            (MSG_SPEC_HIST, 0, 2, bytes([0] * 120)),
            (MSG_SPEC_HIST, 0, 3, bytes([0xFF] * 120)),
            (MSG_SNIFF_EAPOL, FLAG_MORE_FRAGS, 4, bytes([0xAA] * 246)),
            (MSG_SNIFF_EAPOL, FLAG_FRAG_CONT, 5, bytes([0x00] * 246)),
            (MSG_AP_NEW, 0, 6, bytes(range(1, 247))),  # exact 252 inner -> 253 COBS -> 254 wire
        ]
        for i in range(60):
            plen = rng.randint(0, K_MAX_PAYLOAD_BYTES)
            pl = bytes(rng.randint(0, 255) for _ in range(plen))
            vectors.append((rng.choice([MSG_PING, MSG_AP_NEW, MSG_SPEC_HIST, MSG_TX_RAW_FRAME]), rng.randint(0, 3), i & 0xFF, pl))

        nonces = [0, 1, 0x13572468, 0xCAFEBABE, 0xFFFFFFFF] + [rng.getrandbits(32) for _ in range(25)]
        stdin_lines: List[str] = []
        wires: List[bytes] = []
        for mt, fl, sq, pl in vectors:
            wire = encode_wire_frame(mt, fl, sq, pl)
            assert wire[-1] == 0 and 0 not in wire[:-1] and len(wire) <= K_MAX_WIRE_BYTES
            wires.append(wire)
            stdin_lines.append("D " + wire[:-1].hex().upper())
        for n in nonces:
            stdin_lines.append(f"T {n:08X}")

        proc = subprocess.run(
            [str(exe)],
            input=("\n".join(stdin_lines) + "\n").encode("ascii"),
            capture_output=True,
            check=True,
        )
        out_lines = proc.stdout.decode("ascii").splitlines()
        if len(out_lines) != len(stdin_lines):
            print(f"  [FAIL] cross_check_cpp: line count mismatch {len(out_lines)} != {len(stdin_lines)}")
            return False

        for idx, (mt, fl, sq, pl) in enumerate(vectors):
            parts = out_lines[idx].split()
            if len(parts) != 6 or parts[0] != "OK":
                print(f"  [FAIL] cross_check_cpp: vector {idx} rejected by C++: {out_lines[idx]!r}")
                return False
            if (int(parts[1], 16), int(parts[2], 16), int(parts[3], 16), int(parts[4], 16)) != (mt, fl, sq, len(pl)):
                print(f"  [FAIL] cross_check_cpp: header mismatch on vector {idx}")
                return False
            cpp_wire = bytes.fromhex(parts[5])
            if cpp_wire != wires[idx]:
                print(f"  [FAIL] cross_check_cpp: wire byte mismatch on vector {idx}")
                return False
            dec = decode_cobs_body(cpp_wire[:-1])
            if dec is None or dec.payload != pl:
                print(f"  [FAIL] cross_check_cpp: Python decode failed on C++ wire {idx}")
                return False

        base = len(vectors)
        for j, n in enumerate(nonces):
            cpp_tag = int(out_lines[base + j], 16)
            py_tag = compute_tx_arm_tag(n)
            if cpp_tag != py_tag:
                print(f"  [FAIL] cross_check_cpp: TX tag mismatch for nonce=0x{n:08X} py=0x{py_tag:08X} cpp=0x{cpp_tag:08X}")
                return False

    print(f"  [PASS] cross_check_cpp: {len(vectors)} wire frames + {len(nonces)} TX tags 100% byte-identical with c5p_v2_codec.h")
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description="C5+ v2.0 COBS@921600 HIL Bench Verifier")
    ap.add_argument("--port", default="", help="Serial device path (e.g. /dev/cu.usbserial-XXXX or /dev/cu.usbmodemXXXX)")
    ap.add_argument("--transport", choices=["uart", "usb"], default="uart", help="Physical link type: uart (real baud switch + FRM_ERR) or usb (USB-CDC)")
    ap.add_argument("--baud", type=int, default=921600, choices=[0, 115200, 230400, 460800, 921600], help="Target v2.0 baud rate (default 921600)")
    ap.add_argument("--scan-seconds", type=float, default=6.0, help="Duration of T5 FAST_K3 + SPEC_HIST observation window")
    ap.add_argument("--allow-non-dfs-tx", action="store_true", help="OPT-IN ONLY: run armed non-DFS TX 20fps limiter & 3s lease test on --tx-test-ch")
    ap.add_argument("--tx-test-ch", type=int, default=36, help="Non-DFS 5GHz test channel when --allow-non-dfs-tx is set (default 36)")
    ap.add_argument("--out-json", default="", help="Optional path to write structured JSON bench report")
    ap.add_argument("--self-test", action="store_true", help="Run full T1..T9 offline suite against built-in C5+ v2.0 simulator")
    ap.add_argument("--cross-check-cpp", action="store_true", help="Cross-check Python COBS/CRC16/TX-tag against src/core/c5p_v2_codec.h")
    args = ap.parse_args()

    if args.allow_non_dfs_tx and ((52 <= args.tx_test_ch <= 144) or args.tx_test_ch in (12, 13, 14, 169, 173, 177)):
        print("ERROR: --tx-test-ch must be a non-DFS active channel (e.g. 36, 40, 44, 48, 149..165)", file=sys.stderr)
        return 2

    overall_ok = True
    if args.cross_check_cpp:
        print("==> Cross-checking Python codec against C++ src/core/c5p_v2_codec.h")
        if not run_cpp_codec_cross_check():
            return 1

    if args.self_test:
        # Keep offline self-test crisp while preserving real timing semantics
        args.scan_seconds = min(args.scan_seconds, 1.5)
        for tx_on in (True, False):
            print(f"\n==> Running offline self-test (RESEARCH_TX={int(tx_on)}, transport=uart, baud={args.baud})")
            args.allow_non_dfs_tx = tx_on
            tr = MockC5pV2Transport(research_tx=tx_on, transport_mode="uart")
            bench = C5pV2Bench(tr, args)
            if not bench.run_all():
                overall_ok = False
        print("\nOVERALL SELF-TEST:", "PASS" if overall_ok else "FAIL")
        return 0 if overall_ok else 1

    if not args.port:
        if args.cross_check_cpp:
            return 0
        print("ERROR: specify --port /dev/cu.XXX or --self-test", file=sys.stderr)
        return 2

    print(f"==> Starting C5+ v2.0 HIL bench on {args.port} (transport={args.transport}, baud={args.baud})")
    tr = SerialBenchTransport(args.port, args.transport, initial_baud=115200)
    try:
        bench = C5pV2Bench(tr, args)
        overall_ok = bench.run_all()
        report = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "port": args.port,
            "transport": args.transport,
            "target_baud": args.baud,
            "fw_version": bench.fw_ver,
            "reg_cc": bench.reg_cc,
            "caps": sorted(bench.caps),
            "overall_pass": overall_ok,
            "cases": [
                {"name": r.name, "passed": r.passed, "detail": r.detail, "metrics": r.metrics}
                for r in bench.results
            ],
        }
        if args.out_json:
            out_p = Path(args.out_json)
            out_p.parent.mkdir(parents=True, exist_ok=True)
            out_p.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            print(f"==> Wrote JSON report to {out_p}")
        print("\nOVERALL HIL BENCH:", "PASS" if overall_ok else "FAIL")
        return 0 if overall_ok else 1
    finally:
        tr.close()


if __name__ == "__main__":
    raise SystemExit(main())
