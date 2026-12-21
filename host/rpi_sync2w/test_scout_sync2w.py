#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Host unit & interoperability tests for SYNC-2W v1 Python & C backends."""

from __future__ import annotations

import ctypes
import mmap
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
# Virtual ESP32-C5 SYNC-2W v1 slave + simulated GPIO transport
# ---------------------------------------------------------------------------
class VirtualEsp32C5Transport(s2w.GpioTransport):
    """Deterministic virtual wire + ESP32-C5 Sync2WireCodec + GPSPI2 simulator.

    Models:
      - Cold-boot UART1 115200 8N1 RX decoder (requires exact #SYNC2W,1*7F\\n)
      - Full Sync2WireCodec uplink/downlink state machine (64B W0..W15, CRC16,
        fast empty 0x00, FLAG_MORE_TX/RX_FULL/DL_ERR/DL_DUP, RESTART_DOWNLINK,
        EXIT_TO_UART)
      - Injectable bit-flip chaos, downlink pulse distortion, RX_FULL backpressure,
        and OS preemption spikes.
    """

    def __init__(self, seed: int = 20261221) -> None:
        self.rng = random.Random(seed)
        self.sim_ns: int = 1_000_000_000
        self.pins_setup: bool = False
        self.pins_released: bool = False

        # Line state
        self.clk_high: bool = True
        self.rise_ns: int = 0
        self.in_high: bool = False

        # C5 mode: "UART1_QUIET_HIZ" | "UPLINK_SPI" | "DOWNLINK_PWM"
        self.mode: str = "UART1_QUIET_HIZ"
        self.uart_rx_buf = bytearray()
        self.uart_transitions: List[Tuple[int, bool]] = []

        # C5 SYNC-2W codec state
        self.tx_ring = bytearray()
        self.rx_ring = bytearray()
        self.rx_ring_cap: int = 512
        self.active_frame = bytearray(s2w.SYNC2W_FRAME_BYTES)
        self.active_has_data: bool = False
        self.active_is_empty: bool = True
        self.active_clocked: bool = False
        self.bit_idx: int = 0
        self.tx_seq: int = 0
        self.rx_ack_seq: int = 0xFF
        self.has_rx_ack_seq: bool = False
        self.ack_dirty: bool = False
        self.dl_err: bool = False
        self.dl_dup: bool = False

        # Downlink bit accumulator
        self.dl_bits: List[int] = []
        self.dl_malformed: bool = False
        self.dl_restarts: int = 0
        self.exit_count: int = 0

        # Fault injection knobs (per-frame probabilities, matching QM-04A chaos model)
        self.uplink_frame_flip_prob: float = 0.0
        self.dl_frame_distort_prob: float = 0.0
        self._cur_uplink_flip_byte: int = -1
        self._cur_dl_distort_bit: int = -1
        self._cur_dl_bit_counter: int = 0
        self.force_rx_full_once: bool = False
        self.inject_preempt_exit_once: bool = False
        self.inject_clk_preempt_once: bool = False
        self.drop_ack_once: bool = False
        self.real_yield_on_sleep: bool = False

        # Optional responder callback (simulates CompanionEngine processing RX lines)
        self.on_rx_committed = None

    def enqueue_c5_tx(self, data: bytes) -> None:
        self.tx_ring.extend(data)
        if self.mode == "UPLINK_SPI" and self.active_is_empty and not self.in_high:
            self._prepare_next_tx_frame()

    def setup_pins(self) -> None:
        self.pins_setup = True
        self.pins_released = False
        self.clk_high = True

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

    def _write_crc(self) -> None:
        crc = s2w.crc16_ccitt(memoryview(self.active_frame)[: s2w.SYNC2W_FRAME_BYTES - 2])
        self.active_frame[62] = (crc >> 8) & 0xFF
        self.active_frame[63] = crc & 0xFF

    def _load_empty_frame(self) -> None:
        self.active_frame[:] = b"\x00" * s2w.SYNC2W_FRAME_BYTES
        self.active_has_data = False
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
            self._write_crc()
            self.active_has_data = True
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
            self._write_crc()
            self.active_has_data = False
            self.active_is_empty = False
            self.active_clocked = False
            self.bit_idx = 0
            return
        self._load_empty_frame()

    def _refresh_header(self) -> None:
        if self.active_has_data:
            self.active_frame[1] = self._build_ver_flags()
            self.active_frame[3] = self.rx_ack_seq & 0xFF
            self._write_crc()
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
        if self.force_rx_full_once:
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
        # Run actual timing path AND decode emitted 8N1 bitstream to verify framing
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
        idx = 0
        # Find each falling edge (start bit) and sample 8 data bits + stop bit at mid-bit
        t_end = trans[-1][0] + bit_ns
        t = trans[0][0]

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
            if not lv:  # falling edge = start bit
                if level_at(ts + bit_ns // 2) is False:
                    val = 0
                    for b in range(8):
                        if level_at(ts + (b + 1) * bit_ns + bit_ns // 2):
                            val |= 1 << b
                    if level_at(ts + 9 * bit_ns + bit_ns // 2):  # valid stop bit
                        out.append(val)
                    next_t = ts + 9 * bit_ns + bit_ns // 2
                    while i < len(trans) and trans[i][0] < next_t:
                        i += 1
                    continue
            i += 1
        return bytes(out)

    def set_clk(self, high: bool) -> None:
        if self.mode == "UART1_QUIET_HIZ":
            if high != self.clk_high:
                self.uart_transitions.append((self.sim_ns, high))
            self.clk_high = high
            return

        if high == self.clk_high:
            return
        self.clk_high = high
        if high:
            self.in_high = True
            self.rise_ns = self.sim_ns
            return

        # Falling edge in SYNC-2W mode
        if not self.in_high:
            return
        pulse_us = (self.sim_ns - self.rise_ns) // 1000
        self.in_high = False

        if pulse_us >= 3000:
            self.exit_count += 1
            self.mode = "UART1_QUIET_HIZ"
            self.uart_rx_buf.clear()
            return

        if self.mode == "UPLINK_SPI":
            if pulse_us < 110:
                self.active_clocked = True
                # SPI Mode 0: falling edge shifts next bit onto MISO
                self.bit_idx += 1
            elif 160 <= pulse_us <= 340:
                # ACK_NEXT
                if self.drop_ack_once:
                    self.drop_ack_once = False
                    # Simulate host-side missed advance by resetting bit_idx without advancing seq
                    self.bit_idx = 0
                    return
                if not self.active_is_empty and not self.active_clocked:
                    self.bit_idx = 0
                    return
                if self.active_has_data:
                    self.tx_seq = (self.tx_seq + 1) & 0xFF
                if not self.active_is_empty:
                    self.ack_dirty = False
                    self.dl_err = False
                    self.dl_dup = False
                self._prepare_next_tx_frame()
            elif 450 <= pulse_us <= 720:
                self.mode = "DOWNLINK_PWM"
                self.dl_bits.clear()
                self.dl_malformed = False
                self._cur_dl_bit_counter = 0
                if self.dl_frame_distort_prob > 0.0 and self.rng.random() < self.dl_frame_distort_prob:
                    self._cur_dl_distort_bit = self.rng.randrange(8, 32)
                else:
                    self._cur_dl_distort_bit = -1
            elif 900 <= pulse_us <= 1600:
                # NAK_RETRY
                if self.active_is_empty:
                    self._prepare_next_tx_frame()
                else:
                    self._refresh_header()
        elif self.mode == "DOWNLINK_PWM":
            if 3 <= pulse_us <= 18:
                if not self.dl_malformed:
                    self.dl_bits.append(0)
            elif 26 <= pulse_us <= 65:
                if not self.dl_malformed:
                    self.dl_bits.append(1)
            elif 160 <= pulse_us <= 340:
                self._commit_downlink()
                self.dl_bits.clear()
                self.dl_malformed = False
                self.mode = "UPLINK_SPI"
                self._refresh_header()
            elif 450 <= pulse_us <= 720:
                self.dl_bits.clear()
                self.dl_malformed = False
                self.dl_restarts += 1
                self._cur_dl_bit_counter = 0
                self._cur_dl_distort_bit = -1
            elif 900 <= pulse_us <= 1600:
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
        bit = (self.active_frame[byte_i] >> bit_in_byte) & 1
        return bit

    def emit_pulse_us(self, high_us: int, low_gap_us: int = 15) -> int:
        eff_us = high_us
        if (
            self.mode == "DOWNLINK_PWM"
            and high_us in (s2w.DL_BIT0_TARGET_US, s2w.DL_BIT1_TARGET_US)
        ):
            if self._cur_dl_distort_bit >= 0 and self._cur_dl_bit_counter == self._cur_dl_distort_bit:
                eff_us = 95  # Distorted pulse inside dead band -> host must trigger RESTART_DOWNLINK
                self._cur_dl_distort_bit = -1
            self._cur_dl_bit_counter += 1
        return super().emit_pulse_us(eff_us, low_gap_us=low_gap_us)

    def clock_read_byte(self) -> Tuple[int, int]:
        if self.inject_preempt_exit_once and self.mode == "UPLINK_SPI":
            self.inject_preempt_exit_once = False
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
                self._cur_uplink_flip_byte = self.rng.randrange(1, s2w.SYNC2W_FRAME_BYTES)
            else:
                self._cur_uplink_flip_byte = -1

        byte_pos = self.bit_idx // 8
        t0 = self.sim_ns
        val = 0
        for _ in range(8):
            self.set_clk(True)
            self.sim_ns += 1_500
            bit = self.read_miso()
            self.set_clk(False)
            self.sim_ns += 1_500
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

        empty = s2w.decode_uplink_frame(bytes(64))
        self.assertTrue(empty.crc_ok and empty.is_empty_fast)

        raw = bytearray(64)
        raw[0] = 0xA5
        raw[1] = (1 << 4) | s2w.FLAG_MORE_TX | s2w.FLAG_DL_DUP
        raw[2] = 0x33
        raw[3] = 0xAB
        raw[4] = 4
        raw[5:9] = b"PING"
        crc = s2w.crc16_ccitt(memoryview(raw)[:62])
        raw[62] = (crc >> 8) & 0xFF
        raw[63] = crc & 0xFF

        up = s2w.decode_uplink_frame(raw)
        self.assertTrue(up.crc_ok)
        self.assertFalse(up.is_empty_fast)
        self.assertEqual(up.tx_seq, 0x33)
        self.assertEqual(up.rx_ack_seq, 0xAB)
        self.assertEqual(up.payload, b"PING")
        self.assertEqual(up.flags, s2w.FLAG_MORE_TX | s2w.FLAG_DL_DUP)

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
        self.paths.driver_dir = self.paths.rfu_driver_dir
        self.paths.ext_usb_gpio_fun.write_text("0\n", encoding="ascii")
        self.paths.ext_5v_out.write_text("1\n", encoding="ascii")

    def tearDown(self) -> None:
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_pin_c01_and_gnss_guards(self) -> None:
        # C-01: BCM23 forbidden for both clk and miso
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(23, 22)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(7, 23)
        # GNSS UART pins protected by default
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(14, 22)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(7, 15)
        # Same pin or out of range
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(7, 7)
        with self.assertRaises(s2w.GuardError):
            s2w.validate_pin_selection(28, 22)
        # Valid CardputerZero defaults pass
        s2w.validate_pin_selection(7, 22)

    def test_ttyrfu0_device_blocks_without_unload_and_rechecks_after_unload(self) -> None:
        rfu_dev = self.paths.dev_dir / "ttyRFU0"
        rfu_dev.write_text("", encoding="ascii")
        self.paths.proc_modules.write_text("rpi_fw_uart 16384 0 - Live 0x0\n", encoding="ascii")

        # Hard block without --unload-rfu
        with self.assertRaises(s2w.GuardError) as ctx:
            s2w.enforce_hardware_guards(7, 22, unload_rfu=False, paths=self.paths)
        self.assertIn("ttyRFU0", str(ctx.exception))

        # Still blocks if unload_rfu fails to remove VPU device
        with self.assertRaises(s2w.GuardError):
            s2w.enforce_hardware_guards(
                7, 22, unload_rfu=True, paths=self.paths, run_cmd=lambda _cmd: 1
            )

        # Passes if unload_rfu successfully removes driver & device node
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

        # Corrupt / non-integer ext_usb_gpio_fun must FAIL-CLOSED (never fail-open)
        self.paths.ext_usb_gpio_fun.write_text("corrupt\n", encoding="ascii")
        with self.assertRaises(s2w.GuardError) as ctx2:
            s2w.enforce_hardware_guards(7, 22, paths=self.paths)
        self.assertIn("unreadable/invalid", str(ctx2.exception))

        self.paths.ext_usb_gpio_fun.write_text("1\n", encoding="ascii")
        rep = s2w.enforce_hardware_guards(
            7, 22, enforce_ext_usb_zero=True, paths=self.paths
        )
        self.assertEqual(rep.ext_usb_gpio_fun_val, 0)
        self.assertEqual(self.paths.ext_usb_gpio_fun.read_text(encoding="ascii").strip(), "0")

    def test_gpiomem_mmap_enforces_bcm23_input_never_driven(self) -> None:
        fake_mem = self.tmp / "fake_gpiomem"
        buf = bytearray(s2w.GPIOMEM_MAP_BYTES)
        # Corrupt BCM23 (GPFSEL2 bits [11:9]) to OUTPUT (0b001) and BCM22 to OUTPUT
        struct.pack_into("<I", buf, 0x08, (1 << 9) | (1 << 6))
        fake_mem.write_bytes(buf)

        t = s2w.GpioMemTransport(clk_pin=7, miso_pin=22, gpiomem_path=str(fake_mem))
        t.setup_pins()
        try:
            self.assertTrue(t.bcm23_was_corrected)
            self.assertEqual(t.read_pin_fsel(23), 0)  # BCM23 forced INPUT
            self.assertEqual(t.read_pin_fsel(22), 0)  # BCM22 INPUT
            self.assertEqual(t.read_pin_fsel(7), 1)   # BCM7 OUTPUT
            t.set_clk(False)
            t.set_clk(True)
            data = fake_mem.read_bytes()
            gpset0 = struct.unpack_from("<I", data, 0x1C)[0]
            gpclr0 = struct.unpack_from("<I", data, 0x28)[0]
            self.assertEqual(gpset0 & (1 << 23), 0)
            self.assertEqual(gpclr0 & (1 << 23), 0)
            self.assertEqual(gpset0, 1 << 7)
            self.assertEqual(gpclr0, 1 << 7)
        finally:
            t.release_pins()

        # After release, BCM7 returns to INPUT and BCM23 remains INPUT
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

        # Enable 8% uplink frame CRC-flip chaos + 20% downlink frame distortion + RX_FULL backpressure
        sim.uplink_frame_flip_prob = 0.08
        sim.dl_frame_distort_prob = 0.20
        sim.force_rx_full_once = True
        captured_dl = bytearray()

        def consume_c5_rx(chunk: bytes) -> None:
            captured_dl.extend(chunk)
            sim.rx_ring.clear()

        sim.on_rx_committed = consume_c5_rx

        # 1. Queue 16 KB of mixed Quartermaster / C5+ / Evil / Porkchop traffic on C5 TX
        lines = []
        for i in range(200):
            lines.append(
                f"@W,{i},42,AA:BB:CC:DD:EE:{i & 0xFF:02X},-61,36,5180,WPA2,CCMP,CCMP,00,54455354*00\n"
            )
        expected_up = "".join(lines).encode("ascii")
        sim.enqueue_c5_tx(expected_up)

        # 2. Send 2 KB downlink in chunks while draining uplink concurrently
        expected_dl = b"#HELLO\n#PLAN,1,2400,5000,ble=1\n#START\n" * 40
        received_up = bytearray()
        self.assertTrue(eng.send_downlink_bytes(expected_dl, on_uplink=received_up.extend))

        # 3. Inject one ACK drop to verify tx_seq duplicate suppression
        sim.drop_ack_once = True
        # 4. Inject one mid-byte clock preemption spike to verify NAK_RETRY recovery
        sim.inject_clk_preempt_once = True

        guard = 0
        while len(received_up) < len(expected_up) and guard < 2000:
            chunk, _more, _meta = eng.poll_uplink()
            if chunk:
                received_up.extend(chunk)
            guard += 1

        self.assertEqual(bytes(received_up), expected_up)
        self.assertEqual(bytes(captured_dl), expected_dl)
        self.assertGreater(eng.stats.uplink_crc_retries, 0)
        self.assertGreater(eng.stats.downlink_restarts, 0)
        self.assertGreater(sim.dl_restarts, 0)
        self.assertGreater(eng.stats.uplink_dup_frames, 0)
        self.assertGreater(eng.stats.preempt_recoveries, 0)

        # 5. Clean exit pulse returns C5 to UART1_QUIET_HIZ
        eng.send_exit_to_uart()
        self.assertEqual(sim.mode, "UART1_QUIET_HIZ")
        self.assertEqual(sim.exit_count, 1)

    def test_preemption_exit_auto_reconnect_and_pty_bridge_e2e(self) -> None:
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
                    sim.enqueue_c5_tx(b"@H,1,AABBCCDDEEFF,0.4.0-rc,scout-c5,+ble*00\n")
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

            # First client session (Quartermaster #HELLO)
            r1 = exchange(b"#HELLO\n", b"@H,1,AABBCCDDEEFF")
            self.assertIn(b"board=scout-c5" if b"board=" in r1 else b"scout-c5", r1)

            # Force severe >=2800us preemption spike -> bridge must auto-reconnect transparently
            sim.inject_preempt_exit_once = True
            time.sleep(0.05)

            # Second client session after client close + reconnect (C5+ & Evil)
            r2 = exchange(b"C5+HELLO\n", b"@OK\tC5P\t1.0")
            self.assertIn(b"@OK\tC5P\t1.0\tESP32-C5\t2G,5G", r2)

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

    def test_downlink_exit_preemption_aborts_immediately_and_open_pty_no_fd_leak(self) -> None:
        class _PreemptDownlinkTransport(VirtualEsp32C5Transport):
            def __init__(self) -> None:
                super().__init__(seed=7)
                self.pulses_after_exit: int = 0
                self.triggered: bool = False

            def emit_pulse_us(self, high_us: int, low_gap_us: int = 15) -> int:
                if self.triggered:
                    self.pulses_after_exit += 1
                if self.mode == "DOWNLINK_PWM" and high_us in (
                    s2w.DL_BIT0_TARGET_US,
                    s2w.DL_BIT1_TARGET_US,
                ):
                    self.triggered = True
                    return super().emit_pulse_us(3500, low_gap_us=low_gap_us)
                return super().emit_pulse_us(high_us, low_gap_us=low_gap_us)

        sim = _PreemptDownlinkTransport()
        eng = s2w.Sync2wHostEngine(sim, handshake_settle_s=0.001)
        sim.setup_pins()
        # Establish session without triggering preemption (handshake uses 0-byte probe,
        # so arm trigger only after handshake)
        sim.triggered = False
        eng._connected = True
        sim._reset_sync2w()

        ok = eng.send_downlink_chunk(b"#HELLO\n", max_retries=4)
        self.assertFalse(ok)
        self.assertFalse(eng._connected)
        self.assertEqual(sim.pulses_after_exit, 0)

        # Verify open_pty closes allocated fds when symlink creation fails (check actual open fds)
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

        # Verify COMMIT pulse landing outside 160..340us triggers NAK_RETRY recovery and succeeds
        class _BadCommitOnceTransport(VirtualEsp32C5Transport):
            def __init__(self) -> None:
                super().__init__(seed=11)
                self.corrupt_commit_once: bool = True
                self.nak_count: int = 0

            def emit_pulse_us(self, high_us: int, low_gap_us: int = 15) -> int:
                if high_us == s2w.NAK_TARGET_US:
                    self.nak_count += 1
                if self.mode == "DOWNLINK_PWM" and high_us == s2w.COMMIT_TARGET_US and self.corrupt_commit_once:
                    self.corrupt_commit_once = False
                    return super().emit_pulse_us(560, low_gap_us=low_gap_us)  # hits RESTART window
                return super().emit_pulse_us(high_us, low_gap_us=low_gap_us)

        sim2 = _BadCommitOnceTransport()
        eng2 = s2w.Sync2wHostEngine(sim2, handshake_settle_s=0.001)
        sim2.setup_pins()
        sim2._reset_sync2w()
        eng2._connected = True
        self.assertTrue(eng2.send_downlink_chunk(b"PING\n", max_retries=4))
        self.assertGreaterEqual(sim2.nak_count, 1)
        self.assertGreaterEqual(eng2.stats.preempt_recoveries, 1)
        self.assertEqual(bytes(sim2.rx_ring), b"PING\n")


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
    """Compiles sync2w_fast.c and verifies 100% Python <-> C protocol & guard parity."""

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

        # Build standalone executable with strict warnings
        res_bin = subprocess.run(
            [cls.cc, "-O2", "-Wall", "-Wextra", "-Werror", str(cls.c_src), "-o", str(cls.bin_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        if res_bin.returncode != 0:
            raise RuntimeError(f"C binary build failed:\n{res_bin.stderr}")

        # Build shared library for ctypes parity tests
        res_lib = subprocess.run(
            [
                cls.cc,
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-DSYNC2W_SHARED_LIB",
                "-shared",
                "-fPIC",
                str(cls.c_src),
                "-o",
                str(cls.lib_path),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res_lib.returncode != 0:
            raise RuntimeError(f"C shared library build failed:\n{res_lib.stderr}")

        cls.lib = ctypes.CDLL(str(cls.lib_path))
        cls.lib.sync2w_crc16_ccitt.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        cls.lib.sync2w_crc16_ccitt.restype = ctypes.c_uint16

        cls.lib.sync2w_encode_downlink.argtypes = [
            ctypes.c_uint8,
            ctypes.c_char_p,
            ctypes.c_size_t,
            ctypes.c_char_p,
            ctypes.c_size_t,
        ]
        cls.lib.sync2w_encode_downlink.restype = ctypes.c_size_t

        cls.lib.sync2w_decode_uplink.argtypes = [
            ctypes.c_char_p,
            ctypes.POINTER(_UplinkMetaCStruct),
        ]
        cls.lib.sync2w_decode_uplink.restype = ctypes.c_int

        cls.lib.sync2w_check_guards.argtypes = [
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(_GuardPathsCStruct),
            ctypes.c_char_p,
            ctypes.c_size_t,
        ]
        cls.lib.sync2w_check_guards.restype = ctypes.c_int

        cls.lib.sync2w_gpiomem_setup_buffer.argtypes = [
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_int),
        ]
        cls.lib.sync2w_gpiomem_setup_buffer.restype = ctypes.c_int

    @classmethod
    def tearDownClass(cls) -> None:
        if hasattr(cls, "tmp"):
            shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_c_standalone_self_test_and_strict_cli_parsing(self) -> None:
        res = subprocess.run(
            [str(self.bin_path), "--self-test"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("SELF-TEST PASS", res.stdout)

        # Non-numeric / out-of-range CLI arguments MUST be rejected with rc=2 (never atoi()->0)
        for bad_args in (
            ["--clk-pin", "abc"],
            ["--miso-pin", "99"],
            ["--half-period-ns", "999999"],
            ["--idle-sleep-ms", "-1"],
            ["--idle-sleep-us", "200000"],
        ):
            r = subprocess.run(
                [str(self.bin_path), *bad_args],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(r.returncode, 2, f"{bad_args} unexpectedly returned {r.returncode}")

    def test_python_vs_c_codec_500_random_vectors(self) -> None:
        rng = random.Random(1337)
        out_buf = ctypes.create_string_buffer(s2w.SYNC2W_MAX_DL_FRAME_BYTES)
        for i in range(500):
            plen = rng.randrange(0, s2w.SYNC2W_MAX_DL_PAYLOAD + 1)
            payload = bytes(rng.randrange(256) for _ in range(plen))
            seq = i & 0xFF

            # CRC16 parity
            py_crc = s2w.crc16_ccitt(payload)
            c_crc = self.lib.sync2w_crc16_ccitt(payload, len(payload))
            self.assertEqual(py_crc, c_crc)

            # Downlink encode parity
            py_dl = s2w.encode_downlink_frame(seq, payload)
            c_len = self.lib.sync2w_encode_downlink(
                seq, payload, len(payload), out_buf, len(out_buf)
            )
            self.assertEqual(c_len, len(py_dl))
            self.assertEqual(out_buf.raw[:c_len], py_dl)

            # Uplink decode parity (valid + bit-flipped)
            up_len = min(plen, s2w.SYNC2W_MAX_TX_PAYLOAD)
            up = bytearray(64)
            up[0] = 0xA5
            up[1] = (1 << 4) | (rng.randrange(16))
            up[2] = seq
            up[3] = (seq ^ 0x5A) & 0xFF
            up[4] = up_len
            up[5 : 5 + up_len] = payload[:up_len]
            ucrc = s2w.crc16_ccitt(memoryview(up)[:62])
            up[62] = (ucrc >> 8) & 0xFF
            up[63] = ucrc & 0xFF

            py_meta = s2w.decode_uplink_frame(up)
            c_meta = _UplinkMetaCStruct()
            c_ok = self.lib.sync2w_decode_uplink(bytes(up), ctypes.byref(c_meta))
            self.assertEqual(bool(c_ok), py_meta.crc_ok)
            self.assertEqual(c_meta.tx_seq, py_meta.tx_seq)
            self.assertEqual(c_meta.rx_ack_seq, py_meta.rx_ack_seq)
            self.assertEqual(c_meta.payload_len, len(py_meta.payload))
            self.assertEqual(c_meta.flags, py_meta.flags)

            up[rng.randrange(64)] ^= 0x01
            c_bad = self.lib.sync2w_decode_uplink(bytes(up), ctypes.byref(c_meta))
            self.assertEqual(bool(c_bad), s2w.decode_uplink_frame(up).crc_ok)

    def test_c_guards_and_bcm23_enforcement_parity(self) -> None:
        groot = Path(tempfile.mkdtemp(prefix="sync2w_c_guard_"))
        try:
            dev = groot / "dev"
            dt = groot / "dt"
            mods = groot / "modules"
            drv = groot / "drv"
            ext_usb = groot / "ext_usb"
            ext_5v = groot / "ext_5v"
            dev.mkdir()
            dt.mkdir()
            drv.mkdir()
            mods.write_text("", encoding="ascii")
            ext_usb.write_text("0\n", encoding="ascii")
            ext_5v.write_text("1\n", encoding="ascii")

            c_paths = _GuardPathsCStruct(
                str(dev).encode(),
                str(dt).encode(),
                str(mods).encode(),
                str(drv).encode(),
                str(ext_usb).encode(),
                str(ext_5v).encode(),
            )
            err_buf = ctypes.create_string_buffer(512)

            # Clean environment passes
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                0,
            )
            # BCM23 rejected
            self.assertNotEqual(
                self.lib.sync2w_check_guards(23, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                0,
            )
            # /dev/ttyRFU0 blocks
            (dev / "ttyRFU0").write_text("", encoding="ascii")
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                -10,
            )
            (dev / "ttyRFU0").unlink()

            # Device tree rpi-fw-uart okay blocks, disabled passes
            dt_node = dt / "soc" / "rpi-fw-uart@0"
            dt_node.mkdir(parents=True)
            (dt_node / "status").write_bytes(b"okay\x00")
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                -10,
            )
            (dt_node / "status").write_bytes(b"disabled\x00")
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                0,
            )

            # Ordinary regular attribute file inside rfu_driver_dir must NOT false-trigger conflict
            (drv / "uevent").write_text("", encoding="ascii")
            (drv / "custom_attr").write_text("info\n", encoding="ascii")
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                0,
            )
            # Symlink/dir device binding inside rfu_driver_dir MUST trigger conflict
            (drv / "soc:rpi-fw-uart").mkdir()
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                -10,
            )
            (drv / "soc:rpi-fw-uart").rmdir()

            # ext_usb_gpio_fun=corrupt OR whitespace-only ("\n", "  \n") MUST fail-closed (-12)
            for bad_txt in ("bad\n", "\n", "   \n", "\x00\n"):
                ext_usb.write_text(bad_txt, encoding="ascii")
                self.assertEqual(
                    self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                    -12,
                    f"C guard failed-open on ext_usb_gpio_fun={bad_txt!r}",
                )

            # ext_usb_gpio_fun=1 blocks unless enforce_ext_usb_zero=1
            ext_usb.write_text("1\n", encoding="ascii")
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(c_paths), err_buf, 512),
                -12,
            )
            self.assertEqual(
                self.lib.sync2w_check_guards(7, 22, 0, 1, 0, ctypes.byref(c_paths), err_buf, 512),
                0,
            )
            self.assertEqual(ext_usb.read_text(encoding="ascii").strip(), "0")

            # Synthetic gpiomem buffer BCM23=INPUT correction
            regs = (ctypes.c_uint32 * (s2w.GPIOMEM_MAP_BYTES // 4))()
            regs[2] = (1 << 9) | (1 << 6)  # BCM23 & BCM22 OUTPUT
            corrected = ctypes.c_int(0)
            rc = self.lib.sync2w_gpiomem_setup_buffer(regs, 7, 22, ctypes.byref(corrected))
            self.assertEqual(rc, 0)
            self.assertEqual(corrected.value, 1)
            self.assertEqual((regs[2] >> 9) & 7, 0)
            self.assertEqual((regs[2] >> 6) & 7, 0)
            self.assertEqual((regs[0] >> 21) & 7, 1)
            self.assertEqual(regs[7], 1 << 7)  # GPSET0 only touches BCM7
        finally:
            shutil.rmtree(groot, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
