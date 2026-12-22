#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Host unit & interoperability tests for SYNC-2W v3 Python & C backends."""

from __future__ import annotations

import ctypes
import os
import random
import select
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from typing import List, Optional, Tuple

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import scout_sync2w as s2w  # noqa: E402


# ---------------------------------------------------------------------------
# Virtual ESP32-C5 SYNC-2W v3 slave + simulated GPIO transport
# ---------------------------------------------------------------------------
class VirtualEsp32C5Transport(s2w.GpioTransport):
    """Deterministic virtual wire + ESP32-C5 Sync2WireCodec v3 + GPSPI2 simulator.

    Models:
      - Cold-boot UART1 115200 8N1 RX decoder (requires exact #SYNC2W,1*7F\\n)
      - Full Sync2WireCodec v3 state machine: ver=3, variable-length 7..64 B
        frames with trailing CRC16 at [5+plen..6+plen], 1 B 0x00 fast empty,
        orthogonal tight pulse windows (CLK <55 us, ACK 75..240 us, ACK_DATA gap
        12..250 us, COMMIT 160..340 us, ENTER_DL 380..650 us, NAK 800..1500 us,
        DL PWM 2..22 / 26..115 us, 3x >=3000 us EXIT_TO_UART with 40..2000 us
        gaps, single >=3000 us lossless RESYNC)
      - ISR dirty-pulse physics: any control pulse (>=55 us) launched <4 us after
        a falling edge is swallowed as a dirty glitch (verifies PRE_CTRL_LOW_US=12).
    """

    def __init__(self, seed: int = 20261221) -> None:
        self.rng = random.Random(seed)
        self.sim_ns: int = 1_000_000_000
        self.pins_setup: bool = False
        self.pins_released: bool = False

        self.clk_high: bool = True
        self.rise_ns: int = 0
        self.last_fall_ns: Optional[int] = None
        self.cur_low_gap_ns: Optional[int] = None
        self.in_high: bool = False

        self.mode: str = "UART1_QUIET_HIZ"
        self.uart_rx_buf = bytearray()
        self.uart_transitions: List[Tuple[int, bool]] = []

        self.tx_ring = bytearray()
        self.rx_ring = bytearray()
        self.rx_ring_cap: int = 512
        self.active_frame = bytearray(s2w.SYNC2W_FRAME_BYTES)
        self.active_wire_len: int = 1
        self.active_has_data: bool = False
        self.active_is_ack_only: bool = False
        self.active_is_empty: bool = True
        self.active_clocked: bool = False
        self.data_ack_armed: bool = False
        self.exit_pulse_streak: int = 0
        self.bit_idx: int = 0
        self.last_frame_clocked_bytes: int = 0
        self.tx_seq: int = 0
        self.rx_ack_seq: int = 0xFF
        self.has_rx_ack_seq: bool = False
        self.ack_dirty: bool = False
        self.dl_err: bool = False
        self.dl_dup: bool = False

        self.dl_bits: List[int] = []
        self.dl_malformed: bool = False
        self.dl_restarts: int = 0
        self.resync_count: int = 0
        self.exit_count: int = 0
        self.swallowed_dirty_ctrl: int = 0

        self.uplink_frame_flip_prob: float = 0.0
        self.dl_frame_distort_prob: float = 0.0
        self._cur_uplink_flip_byte: int = -1
        self._cur_dl_distort_bit: int = -1
        self._cur_dl_bit_counter: int = 0
        self.force_rx_full_once: bool = False
        self.inject_preempt_resync_once: bool = False
        self.inject_clk_preempt_once: bool = False
        self.drop_ack_once: bool = False
        self.real_yield_on_sleep: bool = False
        self.on_rx_committed = None

    def enqueue_c5_tx(self, data: bytes) -> None:
        self.tx_ring.extend(data)

    def force_remote_uart_reset(self) -> None:
        self.mode = "UART1_QUIET_HIZ"
        self.uart_rx_buf.clear()
        self.in_high = False
        self.data_ack_armed = False
        self.exit_pulse_streak = 0

    def setup_pins(self) -> None:
        self.pins_setup = True
        self.pins_released = False
        self.clk_high = True
        self._clk_low = False

    def release_pins(self) -> None:
        self.pins_released = True

    def now_ns(self) -> int:
        return self.sim_ns

    def sleep_s(self, seconds: float) -> None:
        self.sim_ns += int(seconds * 1_000_000_000)
        if self.real_yield_on_sleep:
            time.sleep(min(seconds, 0.002))

    def busy_wait_until_ns(self, target_ns: int) -> int:
        if target_ns > self.sim_ns:
            self.sim_ns = target_ns
        return self.sim_ns

    def read_pin_fsel(self, pin: int) -> int:
        if pin == s2w.PROTECTED_RST_PIN:
            return 0
        return 1 if (pin == s2w.DEFAULT_CLK_PIN and self.pins_setup and not self.pins_released) else 0

    def _reset_sync2w(self) -> None:
        self.mode = "UPLINK_SPI"
        self.tx_seq = 0
        self.rx_ack_seq = 0xFF
        self.has_rx_ack_seq = False
        self.ack_dirty = False
        self.dl_err = False
        self.dl_dup = False
        self.in_high = False
        self.last_fall_ns = None
        self.cur_low_gap_ns = None
        self.data_ack_armed = False
        self.exit_pulse_streak = 0
        self.dl_bits.clear()
        self.dl_malformed = False
        self._load_empty_frame()
        if self.tx_ring:
            self._prepare_next_tx_frame()

    def _build_ver_flags(self) -> int:
        vf = (s2w.SYNC2W_PROTO_VER & 0x0F) << 4
        if len(self.tx_ring) > 0:
            vf |= s2w.FLAG_MORE_TX
        if (self.rx_ring_cap - len(self.rx_ring)) < s2w.SYNC2W_MAX_DL_PAYLOAD or self.force_rx_full_once:
            vf |= s2w.FLAG_RX_FULL
        if self.dl_err:
            vf |= s2w.FLAG_DL_ERR
        if self.dl_dup:
            vf |= s2w.FLAG_DL_DUP
        return vf

    def _write_crc(self, plen: int) -> None:
        crc = s2w.crc16_ccitt(memoryview(self.active_frame)[: 5 + plen])
        self.active_frame[5 + plen] = (crc >> 8) & 0xFF
        self.active_frame[6 + plen] = crc & 0xFF
        self.active_wire_len = 7 + plen

    def _load_empty_frame(self) -> None:
        self.active_frame[:] = b"\x00" * s2w.SYNC2W_FRAME_BYTES
        self.active_wire_len = 1
        self.active_has_data = False
        self.active_is_ack_only = False
        self.active_is_empty = True
        self.active_clocked = False
        self.bit_idx = 0

    def _prepare_next_tx_frame(self) -> None:
        if len(self.tx_ring) > 0:
            n = min(len(self.tx_ring), s2w.SYNC2W_MAX_TX_PAYLOAD)
            chunk = bytes(self.tx_ring[:n])
            del self.tx_ring[:n]
            self.active_frame[:] = b"\x00" * s2w.SYNC2W_FRAME_BYTES
            self.active_frame[0] = s2w.SYNC2W_UPLINK_MAGIC
            self.active_frame[2] = self.tx_seq & 0xFF
            self.active_frame[3] = self.rx_ack_seq & 0xFF
            self.active_frame[4] = n
            self.active_frame[5 : 5 + n] = chunk
            self.active_frame[1] = self._build_ver_flags()
            self._write_crc(n)
            self.active_has_data = True
            self.active_is_ack_only = False
            self.active_is_empty = False
            self.active_clocked = False
            self.bit_idx = 0
            return
        if self.ack_dirty or self.dl_err or self.dl_dup:
            self.active_frame[:] = b"\x00" * s2w.SYNC2W_FRAME_BYTES
            self.active_frame[0] = s2w.SYNC2W_UPLINK_MAGIC
            self.active_frame[1] = self._build_ver_flags()
            self.active_frame[2] = self.tx_seq & 0xFF
            self.active_frame[3] = self.rx_ack_seq & 0xFF
            self.active_frame[4] = 0
            self._write_crc(0)
            self.active_has_data = False
            self.active_is_ack_only = True
            self.active_is_empty = False
            self.active_clocked = False
            self.bit_idx = 0
            return
        self._load_empty_frame()

    def _refresh_header(self) -> None:
        if self.active_has_data:
            self.active_frame[1] = self._build_ver_flags()
            self.active_frame[3] = self.rx_ack_seq & 0xFF
            self._write_crc(self.active_frame[4])
            self.active_clocked = False
            self.bit_idx = 0
        else:
            self._prepare_next_tx_frame()

    def _commit_downlink(self) -> None:
        if self.dl_malformed or len(self.dl_bits) < 40 or (len(self.dl_bits) % 8) != 0:
            self.dl_err = True
            self.dl_dup = False
            self.ack_dirty = True
            return
        raw = bytearray()
        for i in range(0, len(self.dl_bits), 8):
            b = 0
            for k in range(8):
                b = (b << 1) | self.dl_bits[i + k]
            raw.append(b)
        magic, dl_seq, plen = raw[0], raw[1], raw[2]
        if magic != s2w.SYNC2W_DOWNLINK_MAGIC or plen > s2w.SYNC2W_MAX_DL_PAYLOAD or len(raw) != 5 + plen:
            self.dl_err = True
            self.dl_dup = False
            self.ack_dirty = True
            return
        exp_crc = s2w.crc16_ccitt(memoryview(raw)[: 3 + plen])
        got_crc = (raw[3 + plen] << 8) | raw[4 + plen]
        if exp_crc != got_crc:
            self.dl_err = True
            self.dl_dup = False
            self.ack_dirty = True
            return
        if self.has_rx_ack_seq and dl_seq == self.rx_ack_seq:
            self.dl_err = False
            self.dl_dup = True
            self.ack_dirty = True
            return
        if self.force_rx_full_once or len(raw) - 5 > (self.rx_ring_cap - len(self.rx_ring)):
            self.force_rx_full_once = False
            self.dl_err = False
            self.dl_dup = False
            self.ack_dirty = True
            return
        payload = bytes(raw[3 : 3 + plen])
        self.rx_ring.extend(payload)
        self.rx_ack_seq = dl_seq
        self.has_rx_ack_seq = True
        self.dl_err = False
        self.dl_dup = False
        self.ack_dirty = True
        if self.on_rx_committed is not None and payload:
            self.on_rx_committed(payload)

    def bitbang_uart_tx(self, data: bytes, baud: int = 115200) -> bool:
        self.uart_transitions.clear()
        ok = super().bitbang_uart_tx(data, baud=baud)
        if not ok or self.mode != "UART1_QUIET_HIZ":
            return ok
        decoded = self._decode_uart_waveform(baud=baud)
        self.uart_rx_buf.extend(decoded)
        while b"\n" in self.uart_rx_buf:
            idx = self.uart_rx_buf.index(b"\n")
            line = bytes(self.uart_rx_buf[:idx]).rstrip(b"\r")
            del self.uart_rx_buf[: idx + 1]
            if line == b"#SYNC2W,1*7F":
                self._reset_sync2w()
        return True

    def _decode_uart_waveform(self, baud: int = 115200) -> bytes:
        bit_ns = round(1_000_000_000 / baud)
        trans = self.uart_transitions
        if not trans:
            return b""
        out = bytearray()

        def level_at(ts: int) -> bool:
            lvl = True
            for tt, lv in trans:
                if tt <= ts:
                    lvl = lv
                else:
                    break
            return lvl

        i = 0
        while i < len(trans):
            ts, lv = trans[i]
            if not lv:
                if level_at(ts + bit_ns // 2) is False:
                    val = 0
                    for b in range(8):
                        if level_at(ts + (b + 1) * bit_ns + bit_ns // 2):
                            val |= 1 << b
                    if level_at(ts + 9 * bit_ns + bit_ns // 2):
                        out.append(val)
                    next_t = ts + 9 * bit_ns + bit_ns // 2
                    while i < len(trans) and trans[i][0] < next_t:
                        i += 1
                    continue
            i += 1
        return bytes(out)

    def set_clk(self, high: bool) -> None:
        self._note_clk_level(high, self.sim_ns)
        if self.mode == "UART1_QUIET_HIZ":
            if high != self.clk_high:
                self.uart_transitions.append((self.sim_ns, high))
            self.clk_high = high
            return

        if high == self.clk_high:
            return
        self.clk_high = high
        if high:
            if self.last_fall_ns is not None and self.sim_ns >= self.last_fall_ns:
                self.cur_low_gap_ns = self.sim_ns - self.last_fall_ns
            else:
                self.cur_low_gap_ns = None
            self.in_high = True
            self.rise_ns = self.sim_ns
            return

        if not self.in_high:
            self.data_ack_armed = False
            self.exit_pulse_streak = 0
            self.last_fall_ns = self.sim_ns
            return
        pulse_us = (self.sim_ns - self.rise_ns) // 1000
        low_gap_ns = self.cur_low_gap_ns
        low_gap_us = (low_gap_ns // 1000) if low_gap_ns is not None else None
        self.in_high = False
        self.cur_low_gap_ns = None
        self.last_fall_ns = self.sim_ns

        prev_ack_armed = self.data_ack_armed
        self.data_ack_armed = False

        # Model C5 ISR dirty_pulse_: control pulses (>=55 us) with <4 us pre-low gap get coalesced/swallowed
        if pulse_us >= 55 and low_gap_ns is not None and low_gap_ns < 4_000:
            self.swallowed_dirty_ctrl += 1
            self.exit_pulse_streak = 0
            if self.mode == "DOWNLINK_PWM":
                self.dl_malformed = True
            elif self.mode == "UPLINK_SPI":
                self.active_clocked = True
            return

        if pulse_us >= 3000:
            if self.exit_pulse_streak > 0 and low_gap_us is not None and 40 <= low_gap_us <= 2000:
                self.exit_pulse_streak += 1
            else:
                self.exit_pulse_streak = 1
            if self.exit_pulse_streak >= 3:
                self.exit_count += 1
                self.mode = "UART1_QUIET_HIZ"
                self.uart_rx_buf.clear()
                return
            self.resync_count += 1
            self.dl_bits.clear()
            self.dl_malformed = False
            self.mode = "UPLINK_SPI"
            self._refresh_header()
            return

        self.exit_pulse_streak = 0

        if self.mode == "UPLINK_SPI":
            if pulse_us < 55:
                self.active_clocked = True
                self.bit_idx += 1
            elif 75 <= pulse_us <= 240:
                if self.bit_idx > 0:
                    self.last_frame_clocked_bytes = self.bit_idx // 8
                if self.active_has_data:
                    ack_gap_ok = prev_ack_armed and low_gap_us is not None and 12 <= low_gap_us <= 250
                    if ack_gap_ok:
                        if self.drop_ack_once:
                            self.drop_ack_once = False
                            self._refresh_header()
                            return
                        self.tx_seq = (self.tx_seq + 1) & 0xFF
                        self.ack_dirty = False
                        self.dl_err = False
                        self.dl_dup = False
                        self._prepare_next_tx_frame()
                        return
                    if self.active_clocked:
                        self.data_ack_armed = True
                    self._refresh_header()
                    return
                if not self.active_is_empty:
                    if not self.active_clocked:
                        self._refresh_header()
                        return
                    self.ack_dirty = False
                    self.dl_err = False
                    self.dl_dup = False
                self._prepare_next_tx_frame()
            elif 380 <= pulse_us <= 650:
                self.mode = "DOWNLINK_PWM"
                self.dl_bits.clear()
                self.dl_malformed = False
                self._cur_dl_bit_counter = 0
                if self.dl_frame_distort_prob > 0.0 and self.rng.random() < self.dl_frame_distort_prob:
                    self._cur_dl_distort_bit = self.rng.randrange(8, 32)
                else:
                    self._cur_dl_distort_bit = -1
            elif 800 <= pulse_us <= 1500:
                self.last_frame_clocked_bytes = self.bit_idx // 8
                self._refresh_header()
        elif self.mode == "DOWNLINK_PWM":
            if 2 <= pulse_us <= 22:
                if not self.dl_malformed:
                    self.dl_bits.append(0)
            elif 26 <= pulse_us <= 115:
                if not self.dl_malformed:
                    self.dl_bits.append(1)
            elif 160 <= pulse_us <= 340:
                self._commit_downlink()
                self.dl_bits.clear()
                self.dl_malformed = False
                self.mode = "UPLINK_SPI"
                self._refresh_header()
            elif 380 <= pulse_us <= 650:
                self.dl_bits.clear()
                self.dl_malformed = False
                self.dl_restarts += 1
                self._cur_dl_bit_counter = 0
                self._cur_dl_distort_bit = -1
            elif 800 <= pulse_us <= 1500:
                self.dl_bits.clear()
                self.dl_malformed = False
                self.mode = "UPLINK_SPI"
                self._refresh_header()
            else:
                self.dl_malformed = True

    def read_miso(self) -> int:
        if self.mode != "UPLINK_SPI":
            return 1
        byte_i = self.bit_idx // 8
        bit_in_byte = 7 - (self.bit_idx % 8)
        if byte_i >= s2w.SYNC2W_FRAME_BYTES:
            return 0
        return (self.active_frame[byte_i] >> bit_in_byte) & 1

    def emit_pulse_us(self, high_us: int, low_gap_us: int = 15, pre_ctrl_guard: bool = False) -> int:
        eff_us = high_us
        if (
            self.mode == "DOWNLINK_PWM"
            and high_us in (s2w.DL_BIT0_TARGET_US, s2w.DL_BIT1_TARGET_US)
        ):
            if self._cur_dl_distort_bit >= 0 and self._cur_dl_bit_counter == self._cur_dl_distort_bit:
                eff_us = 135  # Inside 116..159 us dead band -> triggers RESTART_DOWNLINK
                self._cur_dl_distort_bit = -1
            self._cur_dl_bit_counter += 1
        return super().emit_pulse_us(eff_us, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)

    def clock_read_byte(self) -> Tuple[int, int]:
        if self.inject_preempt_resync_once and self.mode == "UPLINK_SPI":
            self.inject_preempt_resync_once = False
            self.set_clk(True)
            self.sim_ns += 3_500_000
            self.set_clk(False)
            return 0xFF, 3500
        if self.inject_clk_preempt_once and self.mode == "UPLINK_SPI":
            self.inject_clk_preempt_once = False
            self.set_clk(True)
            self.sim_ns += 120_000
            self.set_clk(False)
            return 0xFF, 120

        if self.bit_idx == 0:
            if (
                not self.active_is_empty
                and self.uplink_frame_flip_prob > 0.0
                and self.rng.random() < self.uplink_frame_flip_prob
            ):
                self._cur_uplink_flip_byte = self.rng.randrange(1, max(2, self.active_wire_len))
            else:
                self._cur_uplink_flip_byte = -1

        byte_pos = self.bit_idx // 8
        t0 = self.sim_ns
        val = 0
        # 500 ns half-period (1 MHz) exercises the 12 us PRE_CTRL_LOW_US guard after final bit!
        for _ in range(8):
            self.set_clk(True)
            self.sim_ns += 500
            bit = self.read_miso()
            self.set_clk(False)
            self.sim_ns += 500
            val = (val << 1) | bit
        if byte_pos == self._cur_uplink_flip_byte:
            val ^= 1 << self.rng.randrange(8)
        return val, (self.sim_ns - t0) // 1000


# ---------------------------------------------------------------------------
# Unit Test Suites
# ---------------------------------------------------------------------------
class TestSync2wCodec(unittest.TestCase):
    def test_crc16_known_vector_and_nmea_xor(self) -> None:
        self.assertEqual(s2w.crc16_ccitt(b"123456789"), 0x29B1)
        self.assertEqual(s2w.nmea_xor("SYNC2W,1"), 0x7F)
        self.assertEqual(s2w.nmea_xor("SYNC2W,0"), 0x7E)

    def test_uplink_and_downlink_frame_roundtrip(self) -> None:
        dl = s2w.encode_downlink_frame(0xAB, b"#HELLO\n")
        self.assertEqual(len(dl), 12)
        self.assertEqual(dl[0], 0x5A)
        self.assertEqual(dl[1], 0xAB)
        self.assertEqual(dl[2], 7)
        self.assertEqual(struct.unpack(">H", dl[-2:])[0], s2w.crc16_ccitt(dl[:-2]))

        with self.assertRaises(ValueError):
            s2w.encode_downlink_frame(0, b"x" * 65)

        for empty_buf in (b"\x00", bytes(64)):
            empty = s2w.decode_uplink_frame(empty_buf)
            self.assertTrue(empty.crc_ok and empty.is_empty_fast)

        raw = bytearray(64)
        raw[0] = 0xA5
        raw[1] = (s2w.SYNC2W_PROTO_VER << 4) | s2w.FLAG_MORE_TX | s2w.FLAG_DL_DUP
        raw[2] = 0x33
        raw[3] = 0xAB
        raw[4] = 4
        raw[5:9] = b"PING"
        crc = s2w.crc16_ccitt(memoryview(raw)[:9])
        raw[9] = (crc >> 8) & 0xFF
        raw[10] = crc & 0xFF

        for candidate in (memoryview(raw)[:11], raw):
            up = s2w.decode_uplink_frame(candidate)
            self.assertTrue(up.crc_ok)
            self.assertEqual(up.version, 3)
            self.assertFalse(up.is_empty_fast)
            self.assertEqual(up.tx_seq, 0x33)
            self.assertEqual(up.rx_ack_seq, 0xAB)
            self.assertEqual(up.payload, b"PING")
            self.assertEqual(up.flags, s2w.FLAG_MORE_TX | s2w.FLAG_DL_DUP)

        # Truncated buffer (< 7 + plen) must fail
        self.assertFalse(s2w.decode_uplink_frame(memoryview(raw)[:10]).crc_ok)

        # Mismatched protocol versions (v0, v1, v2, v4, v15) MUST fail even with valid trailing CRC
        for bad_ver in (0, 1, 2, 4, 15):
            bad_v = bytearray(raw)
            bad_v[1] = (bad_ver << 4) | s2w.FLAG_MORE_TX
            vcrc = s2w.crc16_ccitt(memoryview(bad_v)[:9])
            bad_v[9] = (vcrc >> 8) & 0xFF
            bad_v[10] = vcrc & 0xFF
            dec_bad = s2w.decode_uplink_frame(bad_v)
            self.assertFalse(dec_bad.crc_ok, f"version={bad_ver} was not rejected")
            self.assertEqual(dec_bad.version, bad_ver)

        raw[7] ^= 0x80
        self.assertFalse(s2w.decode_uplink_frame(raw).crc_ok)


class TestHardwareGuards(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = Path(tempfile.mkdtemp(prefix="sync2w_guard_test_"))
        self.paths = s2w.GuardPaths(
            dev_dir=self.tmp / "dev",
            dt_root=self.tmp / "dt",
            proc_modules=self.tmp / "modules",
            rfu_driver_dir=self.tmp / "driver",
            ext_usb_gpio_fun=self.tmp / "ext_usb_gpio_fun",
            ext_5v_out=self.tmp / "ext_5v_out",
        )
        self.paths.dev_dir.mkdir()
        self.paths.dt_root.mkdir()
        self.paths.ext_usb_gpio_fun.write_text("0\n", encoding="ascii")
        self.paths.ext_5v_out.write_text("1\n", encoding="ascii")

    def tearDown(self) -> None:
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_pin_c01_and_gnss_guards(self) -> None:
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(23, 22)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(7, 23)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(14, 22)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(7, 15)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(7, 7)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(28, 22)
        s2w.validate_pin_selection(7, 22)

    def test_ttyrfu0_device_blocks_without_unload_and_rechecks_after_unload(self) -> None:
        rfu_dev = self.paths.dev_dir / "ttyRFU0"
        rfu_dev.write_text("", encoding="ascii")
        self.paths.proc_modules.write_text("rpi_fw_uart 16384 0 - Live 0x0\n", encoding="ascii")

        with self.assertRaises(s2w.GuardError) as ctx:
            s2w.enforce_hardware_guards(7, 22, unload_rfu=False, paths=self.paths)
        self.assertIn("ttyRFU0", str(ctx.exception))

        with self.assertRaises(s2w.GuardError):
            s2w.enforce_hardware_guards(
                7, 22, unload_rfu=True, paths=self.paths, run_cmd=lambda _cmd: 1
            )

        def fake_rmmod(_cmd: object) -> int:
            rfu_dev.unlink(missing_ok=True)
            self.paths.proc_modules.write_text("", encoding="ascii")
            return 0

        rep = s2w.enforce_hardware_guards(
            7, 22, unload_rfu=True, paths=self.paths, run_cmd=fake_rmmod
        )
        self.assertFalse(rep.has_rfu_conflict)

    def test_device_tree_rpi_fw_uart_status_okay_vs_disabled(self) -> None:
        node = self.paths.dt_root / "soc" / "rpi-fw-uart@0"
        node.mkdir(parents=True)
        (node / "status").write_bytes(b"okay\x00")
        with self.assertRaises(s2w.GuardError):
            s2w.enforce_hardware_guards(7, 22, paths=self.paths)

        (node / "status").write_bytes(b"disabled\x00")
        rep = s2w.enforce_hardware_guards(7, 22, paths=self.paths)
        self.assertFalse(rep.has_rfu_conflict)

    def test_ext_usb_gpio_fun_guard_and_enforce(self) -> None:
        self.paths.ext_usb_gpio_fun.write_text("1\n", encoding="ascii")
        with self.assertRaises(s2w.GuardError) as ctx:
            s2w.enforce_hardware_guards(7, 22, paths=self.paths)
        self.assertIn("ext_usb_gpio_fun", str(ctx.exception))

        for bad_raw in (b"corrupt\n", b"0\x00", b"\x000\n", b"+0\n", b"-0\n", b" 0\n", b"0 \n", b"\n"):
            self.paths.ext_usb_gpio_fun.write_bytes(bad_raw)
            with self.assertRaises(s2w.GuardError) as ctx2:
                s2w.enforce_hardware_guards(7, 22, paths=self.paths)
            self.assertIn("unreadable/invalid", str(ctx2.exception), f"Python failed-open on {bad_raw!r}")

        self.paths.ext_usb_gpio_fun.write_text("1\n", encoding="ascii")
        rep = s2w.enforce_hardware_guards(
            7, 22, enforce_ext_usb_zero=True, paths=self.paths
        )
        self.assertEqual(rep.ext_usb_gpio_fun_val, 0)
        self.assertEqual(self.paths.ext_usb_gpio_fun.read_text(encoding="ascii").strip(), "0")

        for bad_cli in (
            ["--idle-sleep-ms", "nan"],
            ["--idle-sleep-ms", "inf"],
            ["--stats-interval", "nan"],
            ["--stats-interval", "inf"],
            ["--stats-interval", "-0.1"],
            ["--stats-interval", "3601"],
        ):
            self.assertEqual(s2w.main(bad_cli), 2, f"CLI {bad_cli} did not return exit code 2")

    def test_gpiomem_mmap_enforces_bcm23_input_never_driven(self) -> None:
        fake_mem = self.tmp / "fake_gpiomem"
        buf = bytearray(s2w.GPIOMEM_MAP_BYTES)
        struct.pack_into("<I", buf, 0x08, (1 << 9) | (1 << 6))
        fake_mem.write_bytes(buf)

        for bad_clk, bad_miso in ((-1, 22), (28, 22), (7, -1), (7, 32), (23, 22)):
            with self.assertRaises(s2w.GuardError):
                s2w.GpioMemTransport(clk_pin=bad_clk, miso_pin=bad_miso, gpiomem_path=str(fake_mem))

        t = s2w.GpioMemTransport(clk_pin=7, miso_pin=22, gpiomem_path=str(fake_mem))
        t.setup_pins()
        try:
            self.assertTrue(t.bcm23_was_corrected)
            self.assertEqual(t.read_pin_fsel(23), 0)
            self.assertEqual(t.read_pin_fsel(22), 0)
            self.assertEqual(t.read_pin_fsel(7), 1)
            t.set_clk(False)
            t.set_clk(True)
            # Also exercise nops==1 unrolled clock_read_byte on mapped buffer
            b_read, _ = t.clock_read_byte()
            self.assertEqual(b_read, 0)
            data = fake_mem.read_bytes()
            gpset0 = struct.unpack_from("<I", data, 0x1C)[0]
            gpclr0 = struct.unpack_from("<I", data, 0x28)[0]
            self.assertEqual(gpset0 & (1 << 23), 0)
            self.assertEqual(gpclr0 & (1 << 23), 0)
            self.assertEqual(gpset0, 1 << 7)
            self.assertEqual(gpclr0, 1 << 7)
        finally:
            t.release_pins()

        final_data = fake_mem.read_bytes()
        gpfsel0 = struct.unpack_from("<I", final_data, 0x00)[0]
        gpfsel2 = struct.unpack_from("<I", final_data, 0x08)[0]
        self.assertEqual((gpfsel0 >> 21) & 0b111, 0)
        self.assertEqual((gpfsel2 >> 9) & 0b111, 0)


class TestSync2wHostInterop(unittest.TestCase):
    def test_handshake_bidirectional_chaos_and_recovery(self) -> None:
        sim = VirtualEsp32C5Transport(seed=42)
        eng = s2w.Sync2wHostEngine(sim, handshake_settle_s=0.001)

        sim.setup_pins()
        self.assertEqual(sim.mode, "UART1_QUIET_HIZ")
        self.assertTrue(eng.handshake(reset_first=True))
        self.assertEqual(sim.mode, "UPLINK_SPI")

        sim.uplink_frame_flip_prob = 0.08
        sim.dl_frame_distort_prob = 0.20
        sim.force_rx_full_once = True
        captured_dl = bytearray()

        def consume_c5_rx(chunk: bytes) -> None:
            captured_dl.extend(chunk)
            sim.rx_ring.clear()

        sim.on_rx_committed = consume_c5_rx

        lines = [
            f"@W,{i},42,AA:BB:CC:DD:EE:{i & 0xFF:02X},-61,36,5180,WPA2,CCMP,CCMP,00,54455354*00\n"
            for i in range(200)
        ]
        expected_up = "".join(lines).encode("ascii")
        sim.enqueue_c5_tx(expected_up)

        expected_dl = b"#HELLO\n#PLAN,1,2400,5000,ble=1\n#START\n" * 40
        received_up = bytearray()
        self.assertTrue(eng.send_downlink_bytes(expected_dl, on_uplink=received_up.extend))

        sim.drop_ack_once = True
        sim.inject_clk_preempt_once = True

        guard = 0
        while len(received_up) < len(expected_up) and guard < 2000:
            chunk, _more, _meta = eng.poll_uplink()
            if chunk:
                received_up.extend(chunk)
            guard += 1

        self.assertEqual(bytes(received_up), expected_up)
        self.assertEqual(bytes(captured_dl), expected_dl)
        self.assertEqual(sim.swallowed_dirty_ctrl, 0)
        self.assertGreater(eng.stats.uplink_crc_retries, 0)
        self.assertGreater(eng.stats.downlink_restarts, 0)
        self.assertGreater(sim.dl_restarts, 0)
        self.assertGreater(eng.stats.uplink_dup_frames, 0)
        self.assertGreater(eng.stats.preempt_recoveries, 0)

        eng.send_exit_to_uart()
        self.assertEqual(sim.mode, "UART1_QUIET_HIZ")
        self.assertEqual(sim.exit_count, 1)

    def test_v3_early_stop_dual_pulse_ack_triple_exit_and_relaxed_dl_windows(self) -> None:
        sim = VirtualEsp32C5Transport(seed=2026)
        eng = s2w.Sync2wHostEngine(sim, handshake_settle_s=0.001)
        sim.setup_pins()
        self.assertTrue(eng.handshake(reset_first=True))
        self.assertEqual(sim.mode, "UPLINK_SPI")

        # 1. Queue 7 B payload; first poll shifts ONLY 1 B (0x00) and single-pulse ACK primes 14 B v3 frame
        sim.enqueue_c5_tx(b"@OK\tV3\n")
        c0, _, f0 = eng.poll_uplink()
        self.assertEqual(c0, b"")
        self.assertTrue(f0 is not None and f0.is_empty_fast)
        self.assertEqual(sim.last_frame_clocked_bytes, 1)
        self.assertTrue(sim.active_has_data)
        self.assertEqual(sim.active_wire_len, 14)
        self.assertEqual(sim.tx_seq, 0)

        # 2. Clock the 14 B compact frame manually and emit ONLY ONE ACK pulse followed by >250 us LOW gap:
        #    tx_seq MUST NOT advance and active_frame MUST reload at bit 0!
        raw14 = bytearray(sim.clock_read_byte()[0] for _ in range(sim.active_wire_len))
        self.assertEqual(s2w.decode_uplink_frame(raw14).payload, b"@OK\tV3\n")
        sim.emit_pulse_us(s2w.ACK_TARGET_US, low_gap_us=350, pre_ctrl_guard=True)
        self.assertEqual(sim.tx_seq, 0)
        self.assertEqual(sim.bit_idx, 0)
        self.assertEqual(sim.active_frame[0], s2w.SYNC2W_UPLINK_MAGIC)

        # Host poll_uplink clocks ONLY 14 bytes (early-stop, not 64!) and dual-pulse ACK_DATA advances tx_seq -> 1
        c1, _, f1 = eng.poll_uplink()
        self.assertEqual(c1, b"@OK\tV3\n")
        self.assertTrue(f1 is not None and f1.crc_ok)
        self.assertEqual(sim.last_frame_clocked_bytes, 14)
        self.assertEqual(sim.tx_seq, 1)
        self.assertEqual(sim.swallowed_dirty_ctrl, 0)

        # 3. Five >=3000 us stretches separated by >2000 us LOW gaps ONLY trigger lossless RESYNC
        for _ in range(5):
            sim.emit_pulse_us(4500, low_gap_us=2500, pre_ctrl_guard=True)
        self.assertEqual(sim.mode, "UPLINK_SPI")
        self.assertEqual(sim.exit_count, 0)
        self.assertEqual(sim.resync_count, 5)

        # 4. Relaxed downlink PWM windows (bit 0 = 19 us, bit 1 = 95 us) succeed with 0 restarts;
        #    also verify 28 B (4x #HELLO\n) transmits in a SINGLE 32 B chunk (dl_frames_ok increments by 1)!
        class _StretchedDlTransport(VirtualEsp32C5Transport):
            def emit_pulse_us(self, high_us: int, low_gap_us: int = 15, pre_ctrl_guard: bool = False) -> int:
                if self.mode == "DOWNLINK_PWM":
                    if high_us == s2w.DL_BIT0_TARGET_US:
                        return super().emit_pulse_us(19, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)
                    if high_us == s2w.DL_BIT1_TARGET_US:
                        return super().emit_pulse_us(95, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)
                return super().emit_pulse_us(high_us, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)

        sim_dl = _StretchedDlTransport(seed=88)
        eng_dl = s2w.Sync2wHostEngine(sim_dl, handshake_settle_s=0.001)
        sim_dl.setup_pins()
        self.assertTrue(eng_dl.handshake(reset_first=True))
        dl_before = eng_dl.stats.downlink_frames_ok
        burst28 = b"#HELLO\n" * 4
        self.assertTrue(eng_dl.send_downlink_bytes(burst28))
        self.assertEqual(eng_dl.stats.downlink_frames_ok - dl_before, 1)
        self.assertEqual(eng_dl.stats.downlink_restarts, 0)
        self.assertEqual(bytes(sim_dl.rx_ring), burst28)

        # 5. Exact 3-pulse EXIT_TO_UART returns C5 to UART1_QUIET_HIZ
        eng.send_exit_to_uart()
        self.assertEqual(sim.mode, "UART1_QUIET_HIZ")
        self.assertEqual(sim.exit_count, 1)

    def test_preemption_resync_zero_disconnect_and_remote_reset_reconnect_e2e(self) -> None:
        sim = VirtualEsp32C5Transport(seed=99)
        sim.real_yield_on_sleep = True
        rx_acc = bytearray()

        def responder(payload: bytes) -> None:
            rx_acc.extend(payload)
            while b"\n" in rx_acc:
                idx = rx_acc.index(b"\n")
                cmd = bytes(rx_acc[:idx]).strip()
                del rx_acc[: idx + 1]
                if cmd == b"#HELLO":
                    sim.enqueue_c5_tx(b"@H,1,AABBCCDDEEFF,0.4.0,scout-c5,+ble*00\n")
                elif cmd == b"C5+HELLO":
                    sim.enqueue_c5_tx(b"@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n")
                elif cmd == b"PING":
                    sim.enqueue_c5_tx(b"PONG scoutCapFw=0.4.0\n")

        sim.on_rx_committed = responder
        eng = s2w.Sync2wHostEngine(sim, handshake_settle_s=0.001)

        tmp_dir = Path(tempfile.mkdtemp(prefix="sync2w_pty_test_"))
        pty_link = tmp_dir / "ttySCOUT0"
        bridge = s2w.ScoutSync2wBridge(eng, pty_symlink=pty_link, idle_sleep_s=0.001)
        ready = threading.Event()
        err_holder: List[BaseException] = []

        def _runner() -> None:
            try:
                rc = bridge.run(ready_event=ready)
                if rc != 0 and not ready.is_set():
                    err_holder.append(RuntimeError(f"bridge.run exited rc={rc}"))
            except BaseException as exc:  # pragma: no cover
                err_holder.append(exc)
            finally:
                ready.set()

        th = threading.Thread(target=_runner, daemon=True)
        th.start()
        try:
            self.assertTrue(ready.wait(timeout=3.0), "PTY bridge failed to become ready")
            if err_holder:
                raise err_holder[0]
            self.assertTrue(pty_link.is_symlink())
            self.assertEqual(eng.stats.handshakes, 1)

            def exchange(cmd: bytes, expect_prefix: bytes) -> bytes:
                fd = os.open(str(pty_link), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                try:
                    os.write(fd, cmd)
                    buf = bytearray()
                    deadline = time.monotonic() + 3.0
                    while time.monotonic() < deadline:
                        r, _, _ = select.select([fd], [], [], 0.05)
                        if r:
                            try:
                                buf.extend(os.read(fd, 1024))
                            except BlockingIOError:
                                pass
                        if expect_prefix in buf and b"\n" in buf:
                            break
                    return bytes(buf)
                finally:
                    os.close(fd)

            r1 = exchange(b"#HELLO\n", b"@H,1,AABBCCDDEEFF")
            self.assertIn(b"scout-c5", r1)

            sim.inject_preempt_resync_once = True
            r2 = exchange(b"C5+HELLO\n", b"@OK\tC5P\t1.0")
            self.assertIn(b"@OK\tC5P\t1.0\tESP32-C5\t2G,5G", r2)
            self.assertEqual(eng.stats.handshakes, 1)
            self.assertGreaterEqual(sim.resync_count, 1)

            sim.force_remote_uart_reset()
            r3 = exchange(b"PING\n", b"PONG scoutCapFw=0.4.0")
            self.assertIn(b"PONG scoutCapFw=0.4.0", r3)
            self.assertGreaterEqual(eng.stats.handshakes, 2)
        finally:
            bridge.stop()
            th.join(timeout=3.0)
            shutil.rmtree(tmp_dir, ignore_errors=True)

        self.assertFalse(err_holder, f"Bridge thread raised: {err_holder}")
        self.assertFalse(pty_link.exists())
        self.assertEqual(sim.mode, "UART1_QUIET_HIZ")
        self.assertTrue(sim.pins_released)

    def test_downlink_long_preemption_recovers_in_session_and_open_pty_no_fd_leak(self) -> None:
        class _PreemptDownlinkOnceTransport(VirtualEsp32C5Transport):
            def __init__(self) -> None:
                super().__init__(seed=7)
                self.inject_once: bool = True
                self.dl_bits_after_preempt_in_same_burst: int = 0
                self.just_preempted: bool = False

            def emit_pulse_us(self, high_us: int, low_gap_us: int = 15, pre_ctrl_guard: bool = False) -> int:
                if self.just_preempted and high_us in (s2w.DL_BIT0_TARGET_US, s2w.DL_BIT1_TARGET_US):
                    self.dl_bits_after_preempt_in_same_burst += 1
                if (
                    self.inject_once
                    and self.mode == "DOWNLINK_PWM"
                    and high_us in (s2w.DL_BIT0_TARGET_US, s2w.DL_BIT1_TARGET_US)
                ):
                    self.inject_once = False
                    self.just_preempted = True
                    return super().emit_pulse_us(3500, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)
                if high_us == s2w.ENTER_DL_TARGET_US:
                    self.just_preempted = False
                return super().emit_pulse_us(high_us, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)

        sim = _PreemptDownlinkOnceTransport()
        eng = s2w.Sync2wHostEngine(sim, handshake_settle_s=0.001)
        sim.setup_pins()
        eng._connected = True
        sim._reset_sync2w()

        ok = eng.send_downlink_chunk(b"#HELLO\n", max_retries=4)
        self.assertTrue(ok)
        self.assertTrue(eng._connected)
        self.assertEqual(sim.exit_count, 0)
        self.assertEqual(sim.resync_count, 1)
        self.assertEqual(sim.dl_bits_after_preempt_in_same_burst, 0)
        self.assertEqual(bytes(sim.rx_ring), b"#HELLO\n")

        fd_dir = Path("/dev/fd") if Path("/dev/fd").is_dir() else Path("/proc/self/fd")
        before_fds = len(list(fd_dir.iterdir())) if fd_dir.is_dir() else -1
        bad_parent = Path("/nonexistent_sync2w_root_dir/sub/ttySCOUT0")
        bridge = s2w.ScoutSync2wBridge(eng, pty_symlink=bad_parent)
        with self.assertRaises(OSError):
            bridge.open_pty()
        self.assertIsNone(bridge._master_fd)
        self.assertIsNone(bridge._slave_keepalive_fd)
        if before_fds >= 0:
            after_fds = len(list(fd_dir.iterdir()))
            self.assertEqual(after_fds, before_fds, "open_pty leaked file descriptors on failure")

        class _BadCommitOnceTransport(VirtualEsp32C5Transport):
            def __init__(self) -> None:
                super().__init__(seed=11)
                self.corrupt_commit_once: bool = True
                self.nak_count: int = 0

            def emit_pulse_us(self, high_us: int, low_gap_us: int = 15, pre_ctrl_guard: bool = False) -> int:
                if high_us == s2w.NAK_TARGET_US:
                    self.nak_count += 1
                if self.mode == "DOWNLINK_PWM" and high_us == s2w.COMMIT_TARGET_US and self.corrupt_commit_once:
                    self.corrupt_commit_once = False
                    return super().emit_pulse_us(520, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)
                return super().emit_pulse_us(high_us, low_gap_us=low_gap_us, pre_ctrl_guard=pre_ctrl_guard)

        sim2 = _BadCommitOnceTransport()
        eng2 = s2w.Sync2wHostEngine(sim2, handshake_settle_s=0.001)
        sim2.setup_pins()
        sim2._reset_sync2w()
        eng2._connected = True
        self.assertTrue(eng2.send_downlink_chunk(b"PING\n", max_retries=4))
        self.assertGreaterEqual(sim2.nak_count, 1)
        self.assertGreaterEqual(eng2.stats.preempt_recoveries, 1)
        self.assertEqual(bytes(sim2.rx_ring), b"PING\n")

    def test_online_rx_full_backpressure_and_partial_chunk_progress_never_replays_prefix(self) -> None:
        sim = VirtualEsp32C5Transport(seed=303)
        eng = s2w.Sync2wHostEngine(sim, handshake_settle_s=0.001)
        sim.setup_pins()
        self.assertTrue(eng.handshake(reset_first=True))
        self.assertEqual(eng.stats.handshakes, 1)

        delivered = bytearray()
        stall_polls_left = [16]
        orig_poll = eng.poll_uplink

        def draining_poll():
            res = orig_poll()
            if len(sim.rx_ring) >= 480:
                if stall_polls_left[0] > 0:
                    stall_polls_left[0] -= 1
                else:
                    delivered.extend(sim.rx_ring)
                    sim.rx_ring.clear()
            return res

        eng.poll_uplink = draining_poll  # type: ignore[method-assign]
        big_payload = b"".join(f"#ADMIT,{i:04d},AABBCCDDEEFF\n".encode("ascii") for i in range(28))
        self.assertGreater(len(big_payload), 650)
        self.assertTrue(eng.send_downlink_bytes(big_payload))
        delivered.extend(sim.rx_ring)
        sim.rx_ring.clear()
        self.assertEqual(bytes(delivered), big_payload)
        self.assertEqual(eng.stats.handshakes, 1)
        self.assertEqual(sim.exit_count, 0)

        # 2. Mid-batch remote reset after chunk 2 (64 B of 128 B with 32 B DL_TX_CHUNK_BYTES):
        #    bridge MUST NOT replay confirmed 64 B prefix!
        sim_rst = VirtualEsp32C5Transport(seed=404)
        committed_chunks: List[bytes] = []
        reset_after_next_ack = [False]

        def on_commit(chunk: bytes) -> None:
            committed_chunks.append(chunk)
            if len(committed_chunks) == 2:
                reset_after_next_ack[0] = True

        sim_rst.on_rx_committed = on_commit
        eng_rst = s2w.Sync2wHostEngine(sim_rst, handshake_settle_s=0.001)
        orig_rst_poll = eng_rst.poll_uplink

        def poll_with_post_ack_reset():
            res = orig_rst_poll()
            if reset_after_next_ack[0] and res[2] is not None and res[2].crc_ok and not res[2].is_empty_fast:
                reset_after_next_ack[0] = False
                sim_rst.force_remote_uart_reset()
            return res

        eng_rst.poll_uplink = poll_with_post_ack_reset  # type: ignore[method-assign]
        tmp_dir = Path(tempfile.mkdtemp(prefix="sync2w_prefix_test_"))
        pty_link = tmp_dir / "ttySCOUT0"
        bridge = s2w.ScoutSync2wBridge(eng_rst, pty_symlink=pty_link, idle_sleep_s=0.001)
        sim_rst.setup_pins()
        try:
            self.assertTrue(eng_rst.handshake(reset_first=True))
            bridge.open_pty()
            msg128 = b"".join(f"CHUNK{i}_32BYTES_PAYLOAD_PADDING!\n".encode("ascii") for i in range(4))
            self.assertEqual(len(msg128), 128)
            fd = os.open(str(pty_link), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            try:
                os.write(fd, msg128)
            finally:
                os.close(fd)
            bridge.step_once()
            self.assertEqual(b"".join(committed_chunks), msg128)
            self.assertEqual(eng_rst.stats.handshakes, 2)
        finally:
            bridge.close_pty()
            sim_rst.release_pins()
            shutil.rmtree(tmp_dir, ignore_errors=True)


class _UplinkMetaCStruct(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint8),
        ("version", ctypes.c_uint8),
        ("flags", ctypes.c_uint8),
        ("tx_seq", ctypes.c_uint8),
        ("rx_ack_seq", ctypes.c_uint8),
        ("payload_len", ctypes.c_uint8),
        ("is_empty_fast", ctypes.c_uint8),
        ("crc_ok", ctypes.c_uint8),
    ]


class _GuardPathsCStruct(ctypes.Structure):
    _fields_ = [
        ("dev_dir", ctypes.c_char_p),
        ("dt_root", ctypes.c_char_p),
        ("proc_modules", ctypes.c_char_p),
        ("rfu_driver_dir", ctypes.c_char_p),
        ("ext_usb_gpio_fun", ctypes.c_char_p),
        ("ext_5v_out", ctypes.c_char_p),
    ]


class TestCAcceleratorParity(unittest.TestCase):
    """Compiles sync2w_fast.c and verifies 100% Python <-> C SYNC-2W v3 & guard parity."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
        if cls.cc is None:
            raise unittest.SkipTest("No C compiler available on host")
        cls.tmp = Path(tempfile.mkdtemp(prefix="sync2w_c_parity_"))
        cls.c_src = THIS_DIR / "sync2w_fast.c"
        cls.bin_path = cls.tmp / "sync2w_fast"
        ext = ".dylib" if sys.platform == "darwin" else ".so"
        cls.lib_path = cls.tmp / f"libsync2w_fast{ext}"

        res_bin = subprocess.run(
            [cls.cc, "-O2", "-Wall", "-Wextra", "-Werror", str(cls.c_src), "-o", str(cls.bin_path)],
            capture_output=True, text=True, check=False,
        )
        if res_bin.returncode != 0:
            raise RuntimeError(f"C binary build failed:\n{res_bin.stderr}")

        res_lib = subprocess.run(
            [
                cls.cc, "-O2", "-Wall", "-Wextra", "-Werror",
                "-DSYNC2W_SHARED_LIB", "-shared", "-fPIC", str(cls.c_src), "-o", str(cls.lib_path),
            ],
            capture_output=True, text=True, check=False,
        )
        if res_lib.returncode != 0:
            raise RuntimeError(f"C shared library build failed:\n{res_lib.stderr}")

        cls.lib = ctypes.CDLL(str(cls.lib_path))
        cls.lib.sync2w_crc16_ccitt.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        cls.lib.sync2w_crc16_ccitt.restype = ctypes.c_uint16

        cls.lib.sync2w_encode_downlink.argtypes = [
            ctypes.c_uint8, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t,
        ]
        cls.lib.sync2w_encode_downlink.restype = ctypes.c_size_t

        cls.lib.sync2w_decode_uplink_len.argtypes = [
            ctypes.c_char_p, ctypes.c_size_t, ctypes.POINTER(_UplinkMetaCStruct),
        ]
        cls.lib.sync2w_decode_uplink_len.restype = ctypes.c_int

        cls.lib.sync2w_decode_uplink.argtypes = [ctypes.c_char_p, ctypes.POINTER(_UplinkMetaCStruct)]
        cls.lib.sync2w_decode_uplink.restype = ctypes.c_int

        cls.lib.sync2w_check_guards.argtypes = [
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            ctypes.POINTER(_GuardPathsCStruct), ctypes.c_char_p, ctypes.c_size_t,
        ]
        cls.lib.sync2w_check_guards.restype = ctypes.c_int

        cls.lib.sync2w_gpiomem_setup_buffer.argtypes = [
            ctypes.POINTER(ctypes.c_uint32), ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_int),
        ]
        cls.lib.sync2w_gpiomem_setup_buffer.restype = ctypes.c_int

    @classmethod
    def tearDownClass(cls) -> None:
        if hasattr(cls, "tmp"):
            shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_c_standalone_self_test_and_strict_cli_parsing(self) -> None:
        res = subprocess.run(
            [str(self.bin_path), "--self-test"], capture_output=True, text=True, check=False
        )
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("SELF-TEST PASS", res.stdout)

        for bad_args in (
            ["--clk-pin", "abc"],
            ["--miso-pin", "99"],
            ["--half-period-ns", "999999"],
            ["--half-period-ns", "149"],
            ["--idle-sleep-ms", "-1"],
            ["--idle-sleep-us", "200000"],
            ["--cpu", "-2"],
            ["--rt-prio", "100"],
        ):
            r = subprocess.run(
                [str(self.bin_path), *bad_args], capture_output=True, text=True, check=False
            )
            self.assertEqual(r.returncode, 2, f"{bad_args} unexpectedly returned {r.returncode}")

    def test_python_vs_c_codec_500_random_vectors(self) -> None:
        rng = random.Random(1337)
        out_buf = ctypes.create_string_buffer(s2w.SYNC2W_MAX_DL_FRAME_BYTES)
        for i in range(500):
            plen = rng.randrange(0, s2w.SYNC2W_MAX_DL_PAYLOAD + 1)
            payload = bytes(rng.randrange(256) for _ in range(plen))
            seq = i & 0xFF

            py_crc = s2w.crc16_ccitt(payload)
            c_crc = self.lib.sync2w_crc16_ccitt(payload, len(payload))
            self.assertEqual(py_crc, c_crc)

            py_dl = s2w.encode_downlink_frame(seq, payload)
            c_len = self.lib.sync2w_encode_downlink(seq, payload, len(payload), out_buf, len(out_buf))
            self.assertEqual(c_len, len(py_dl))
            self.assertEqual(out_buf.raw[:c_len], py_dl)

            up_len = min(plen, s2w.SYNC2W_MAX_TX_PAYLOAD)
            wire_len = 7 + up_len
            up = bytearray(64)
            up[0] = 0xA5
            up[1] = (s2w.SYNC2W_PROTO_VER << 4) | (rng.randrange(16))
            up[2] = seq
            up[3] = (seq ^ 0x5A) & 0xFF
            up[4] = up_len
            up[5 : 5 + up_len] = payload[:up_len]
            crc_off = 5 + up_len
            ucrc = s2w.crc16_ccitt(memoryview(up)[:crc_off])
            up[crc_off] = (ucrc >> 8) & 0xFF
            up[crc_off + 1] = ucrc & 0xFF
            for tail_idx in range(wire_len, 64):
                up[tail_idx] = rng.randrange(1, 256)

            py_meta = s2w.decode_uplink_frame(memoryview(up)[:wire_len])
            py_meta_dirty64 = s2w.decode_uplink_frame(up)
            self.assertTrue(py_meta.crc_ok and py_meta_dirty64.crc_ok)
            self.assertEqual(py_meta.payload, py_meta_dirty64.payload)

            c_meta_slice = _UplinkMetaCStruct()
            c_slice_ok = self.lib.sync2w_decode_uplink_len(bytes(up[:wire_len]), wire_len, ctypes.byref(c_meta_slice))
            self.assertEqual(c_slice_ok, 1)
            self.assertEqual(c_meta_slice.crc_ok, 1)
            self.assertEqual(c_meta_slice.version, 3)
            self.assertEqual(c_meta_slice.tx_seq, py_meta.tx_seq)
            self.assertEqual(c_meta_slice.rx_ack_seq, py_meta.rx_ack_seq)
            self.assertEqual(c_meta_slice.payload_len, len(py_meta.payload))
            self.assertEqual(c_meta_slice.flags, py_meta.flags)

            c_meta_trunc = _UplinkMetaCStruct()
            self.assertEqual(
                self.lib.sync2w_decode_uplink_len(bytes(up[:wire_len]), wire_len - 1, ctypes.byref(c_meta_trunc)),
                0,
            )

            c_meta = _UplinkMetaCStruct()
            c_ok = self.lib.sync2w_decode_uplink(bytes(up), ctypes.byref(c_meta))
            self.assertEqual(bool(c_ok), py_meta.crc_ok)
            self.assertEqual(c_meta.version, 3)
            self.assertEqual(c_meta.tx_seq, py_meta.tx_seq)
            self.assertEqual(c_meta.rx_ack_seq, py_meta.rx_ack_seq)
            self.assertEqual(c_meta.payload_len, len(py_meta.payload))
            self.assertEqual(c_meta.flags, py_meta.flags)

            for old_ver in (1, 2):
                up_old = bytearray(up)
                up_old[1] = (old_ver << 4) | (up[1] & 0x0F)
                ocrc = s2w.crc16_ccitt(memoryview(up_old)[:crc_off])
                up_old[crc_off] = (ocrc >> 8) & 0xFF
                up_old[crc_off + 1] = ocrc & 0xFF
                self.assertFalse(s2w.decode_uplink_frame(up_old).crc_ok)
                self.assertEqual(self.lib.sync2w_decode_uplink(bytes(up_old), ctypes.byref(c_meta)), 0)
                self.assertEqual(
                    self.lib.sync2w_decode_uplink_len(bytes(up_old[:wire_len]), wire_len, ctypes.byref(c_meta)), 0
                )

            up[rng.randrange(wire_len)] ^= 0x01
            c_bad = self.lib.sync2w_decode_uplink(bytes(up), ctypes.byref(c_meta))
            c_bad_len = self.lib.sync2w_decode_uplink_len(bytes(up[:wire_len]), wire_len, ctypes.byref(c_meta_slice))
            self.assertEqual(bool(c_bad), s2w.decode_uplink_frame(up).crc_ok)
            self.assertEqual(bool(c_bad_len), s2w.decode_uplink_frame(memoryview(up)[:wire_len]).crc_ok)

    def test_c_guards_and_bcm23_enforcement_parity(self) -> None:
        groot = Path(tempfile.mkdtemp(prefix="sync2w_c_guard_"))
        try:
            dev, dt, mods, drv = groot / "dev", groot / "dt", groot / "modules", groot / "drv"
            ext_usb, ext_5v = groot / "ext_usb", groot / "ext_5v"
            dev.mkdir()
            dt.mkdir()
            drv.mkdir()
            mods.write_text("", encoding="ascii")
            ext_usb.write_text("0\n", encoding="ascii")
            ext_5v.write_text("1\n", encoding="ascii")

            c_paths = _GuardPathsCStruct(
                str(dev).encode(), str(dt).encode(), str(mods).encode(),
                str(drv).encode(), str(ext_usb).encode(), str(ext_5v).encode(),
            )
            err_buf = ctypes.create_string_buffer(512)

            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), 0)
            self.assertNotEqual(self.lib.sync2w_check_guards(23, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), 0)

            (dev / "ttyRFU0").write_text("", encoding="ascii")
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), -10)
            (dev / "ttyRFU0").unlink()

            dt_node = dt / "soc" / "rpi-fw-uart@0"
            dt_node.mkdir(parents=True)
            (dt_node / "status").write_bytes(b"okay\x00")
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), -10)
            (dt_node / "status").write_bytes(b"disabled\x00")
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), 0)

            (drv / "uevent").write_text("", encoding="ascii")
            (drv / "custom_attr").write_text("info\n", encoding="ascii")
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), 0)

            (drv / "soc:rpi-fw-uart").mkdir()
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), -10)
            (drv / "soc:rpi-fw-uart").rmdir()

            py_paths = s2w.GuardPaths(
                dev_dir=dev, dt_root=dt, proc_modules=mods,
                rfu_driver_dir=drv, ext_usb_gpio_fun=ext_usb, ext_5v_out=ext_5v,
            )
            for mod_txt in ("rpi-fw-uart\n", "rpi_fw_uart\n", "rpi-fw-uart\t16384 0\n", "rpi_fw_uart"):
                mods.write_text(mod_txt, encoding="ascii")
                self.assertEqual(
                    self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                    -10,
                    f"C guard missed proc_modules={mod_txt!r}",
                )
                with self.assertRaises(s2w.GuardError):
                    s2w.enforce_hardware_guards(7, 22, paths=py_paths)
            mods.write_text("rpi_fw_uart_helper 16384 0\n", encoding="ascii")
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), 0)
            s2w.enforce_hardware_guards(7, 22, paths=py_paths)
            mods.write_text("", encoding="ascii")

            for bad_raw in (
                b"0\x00", b"\x000\n", b"+0\n", b"-0\n", b" 0\n", b"0 \n",
                b"bad\n", b"\n", b"   \n", b"\x00\n", b"0" * 33,
            ):
                ext_usb.write_bytes(bad_raw)
                self.assertEqual(
                    self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                    -12,
                    f"C guard failed-open on ext_usb_gpio_fun={bad_raw!r}",
                )
                with self.assertRaises(s2w.GuardError, msg=f"Python guard failed-open on {bad_raw!r}"):
                    s2w.enforce_hardware_guards(7, 22, paths=py_paths)

            ext_usb.write_text("1\n", encoding="ascii")
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512), -12)
            self.assertEqual(self.lib.sync2w_check_guards(7, 22, 0, 1, 0, ctypes.byref(c_paths), err_buf, 512), 0)
            self.assertEqual(ext_usb.read_text(encoding="ascii").strip(), "0")

            regs = (ctypes.c_uint32 * (s2w.GPIOMEM_MAP_BYTES // 4))()
            regs[2] = (1 << 9) | (1 << 6)
            corrected = ctypes.c_int(0)
            rc = self.lib.sync2w_gpiomem_setup_buffer(regs, 7, 22, ctypes.byref(corrected))
            self.assertEqual(rc, 0)
            self.assertEqual(corrected.value, 1)
            self.assertEqual((regs[2] >> 9) & 7, 0)
            self.assertEqual((regs[2] >> 6) & 7, 0)
            self.assertEqual((regs[0] >> 21) & 7, 1)
            self.assertEqual(regs[7], 1 << 7)
        finally:
            shutil.rmtree(groot, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
