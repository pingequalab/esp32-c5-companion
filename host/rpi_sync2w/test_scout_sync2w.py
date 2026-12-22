#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Host unit tests for SYNC-2W v4 Raspberry Pi dual-backend bridge (Python mmap + C accelerator)."""
from __future__ import annotations

import ctypes
import shutil
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path
from typing import List, Optional, Tuple
from unittest import mock

import scout_sync2w as sw


class VirtualEsp32C5V4Transport(sw.GpioTransport):
    """Bit-accurate virtual ESP32-C5 GPSPI2 Mode 1 + PCNT SYNC-2W v4 hardware simulator."""

    def __init__(self) -> None:
        self._now_ns = 1_000_000_000
        self._clk_high = True
        self._sdio_out_en = False
        self._sdio_out_val = 0
        self._c5_sdio_val = 1  # Hi-Z pullup in UART mode
        self._in_sync2w = False
        self._uart_bits: List[int] = []
        self._uart_rx_buf = bytearray()
        self._tx_queue = bytearray()
        self._rx_queue = bytearray()
        self._rx_cap = 512

        self._phase = 0  # 0=UL_TX(505), 1=TOK_RX(16), 2=GRANT_TX(17), 3=DL_RX(504)
        self._bit_idx = 0
        self._tx_buf = bytearray(64)
        self._grant_buf = bytearray(4)
        self._rx_buf = bytearray(64)
        self._tx_seq = 0
        self._rx_ack_seq = 0xFF
        self._has_rx_ack = False
        self._dl_err = False
        self._dl_dup = False
        self._grant_rx_ready = True
        self._active_has_data = False
        self.bcm23_fsel = 0
        self.exit_count = 0
        self.inject_bad_ul_once = False
        self.inject_bad_grant_once = False
        self.force_all_bad_ul = False
        self.inject_rx_full_countdown = 0

    def enqueue_c5_tx(self, data: bytes) -> None:
        self._tx_queue.extend(data)

    def drain_c5_rx(self) -> bytes:
        out = bytes(self._rx_queue)
        self._rx_queue.clear()
        return out

    def setup_pins(self) -> None:
        self.bcm23_fsel = 0

    def release_pins(self) -> None:
        pass

    def now_ns(self) -> int:
        self._now_ns += 500
        return self._now_ns

    def sleep_s(self, seconds: float) -> None:
        self._now_ns += int(seconds * 1e9)

    def busy_wait_until_ns(self, target_ns: int) -> int:
        if target_ns > self._now_ns:
            self._now_ns = target_ns
        return self._now_ns

    def read_pin_fsel(self, pin: int) -> int:
        return self.bcm23_fsel if pin == sw.PROTECTED_RST_PIN else 0

    def read_miso(self) -> int:
        if self._sdio_out_en:
            return self._sdio_out_val
        return self._c5_sdio_val

    def set_sdio_mode(self, output: bool, val: int = 0) -> None:
        self._sdio_out_en = output
        if output:
            self._sdio_out_val = 1 if val else 0

    def _build_ver_flags(self) -> int:
        vf = (sw.SYNC2W_PROTO_VER & 0x0F) << 4
        if len(self._tx_queue) > 0:
            vf |= sw.FLAG_MORE_TX
        if (self._rx_cap - len(self._rx_queue)) < sw.SYNC2W_MAX_DL_PAYLOAD:
            vf |= sw.FLAG_RX_FULL
        if self._dl_err:
            vf |= sw.FLAG_DL_ERR
        if self._dl_dup:
            vf |= sw.FLAG_DL_DUP
        return vf

    def _write_crc(self) -> None:
        crc = sw.crc16_ccitt(memoryview(self._tx_buf)[:61])
        self._tx_buf[61] = (crc >> 8) & 0xFF
        self._tx_buf[62] = crc & 0xFF
        self._tx_buf[63] = 0x00

    def _prepare_next_ul(self) -> None:
        n = min(len(self._tx_queue), sw.SYNC2W_MAX_TX_PAYLOAD)
        payload = bytes(self._tx_queue[:n])
        del self._tx_queue[:n]
        self._tx_buf[:] = b"\x00" * 64
        self._tx_buf[0] = sw.SYNC2W_UPLINK_MAGIC
        self._tx_buf[1] = self._build_ver_flags()
        self._tx_buf[2] = self._tx_seq & 0xFF
        self._tx_buf[3] = self._rx_ack_seq & 0xFF
        self._tx_buf[4] = n
        self._tx_buf[5 : 5 + n] = payload
        self._write_crc()
        self._active_has_data = n > 0

    def _refresh_ul(self) -> None:
        if not self._active_has_data:
            self._prepare_next_ul()
            return
        self._tx_buf[1] = self._build_ver_flags()
        self._tx_buf[3] = self._rx_ack_seq & 0xFF
        self._write_crc()

    def _enter_sync2w(self) -> None:
        self._in_sync2w = True
        self._waiting_clk_low = True
        self._tx_seq = 0
        self._rx_ack_seq = 0xFF
        self._has_rx_ack = self._dl_err = self._dl_dup = False
        self._phase = 0
        self._bit_idx = 0
        self._prepare_next_ul()
        self._c5_sdio_val = 1  # Stays HIGH until Host drops CLK LOW (matches C5 enterSync2w)

    def bitbang_uart_tx(self, data: bytes, baud: int = 115200) -> bool:
        self._now_ns += int(len(data) * 10 * 1e9 / baud)
        self._clk_high = True
        if not self._in_sync2w and sw.ENTER_SYNC2W_CMD in data:
            self._enter_sync2w()
        return True

    def set_clk(self, high: bool) -> None:
        if not self._in_sync2w or high == self._clk_high:
            self._clk_high = high
            return
        self._clk_high = high
        if getattr(self, "_waiting_clk_low", False):
            if not high:
                self._waiting_clk_low = False
                self._c5_sdio_val = 0  # Arm PCNT & pull TX_READY=0
            return
        if high:
            if self._phase == 0:
                if self._bit_idx < 504:
                    b = (self._tx_buf[self._bit_idx >> 3] >> (7 - (self._bit_idx & 7))) & 1
                    if self.force_all_bad_ul:
                        b = 1
                    elif self.inject_bad_ul_once and self._bit_idx == 80:
                        b ^= 1
                        self.inject_bad_ul_once = False
                    self._c5_sdio_val = b
                else:
                    self._c5_sdio_val = 0
            elif self._phase == 2:
                if self._bit_idx < 16:
                    self._c5_sdio_val = (self._grant_buf[self._bit_idx >> 3] >> (7 - (self._bit_idx & 7))) & 1
                else:
                    self._c5_sdio_val = 0
            return

        # Falling edge
        if self._phase in (1, 3):
            sampled = self._sdio_out_val if self._sdio_out_en else 1
            if sampled:
                self._rx_buf[self._bit_idx >> 3] |= 0x80 >> (self._bit_idx & 7)
        self._bit_idx += 1

        if self._phase == 0 and self._bit_idx == sw.SYNC2W_UPLINK_CLOCKS:
            self._phase = 1
            self._bit_idx = 0
            self._rx_buf[:] = b"\x00" * 64
            self._c5_sdio_val = 1  # RX_READY
        elif self._phase == 1 and self._bit_idx == sw.SYNC2W_TOKEN_CLOCKS:
            b0, b1 = self._rx_buf[0], self._rx_buf[1]
            exp_b1 = ((sw.crc7_byte(b0) << 1) | 1) & 0xFF
            op, seq5 = (b0 >> 5) & 7, b0 & 0x1F
            if b1 == exp_b1 and op == sw.TOK_EXIT_TO_UART and seq5 == sw.SYNC2W_EXIT_MAGIC_SEQ:
                self._in_sync2w = False
                self._c5_sdio_val = 1
                self.exit_count += 1
            elif b1 == exp_b1 and op in (sw.TOK_REQ_DL_ACK, sw.TOK_REQ_DL_NACK):
                if op == sw.TOK_REQ_DL_ACK:
                    if self._active_has_data and seq5 == (self._tx_seq & 0x1F):
                        self._tx_seq = (self._tx_seq + 1) & 0xFF
                    self._dl_err = self._dl_dup = False
                    self._prepare_next_ul()
                rdy = (self._rx_cap - len(self._rx_queue)) >= sw.SYNC2W_MAX_DL_PAYLOAD
                if self.inject_rx_full_countdown > 0:
                    self.inject_rx_full_countdown -= 1
                    rdy = False
                self._grant_rx_ready = rdy
                g0 = 0x40 | (0x20 if rdy else 0) | (self._tx_seq & 0x1F)
                self._grant_buf[0] = g0
                self._grant_buf[1] = 0x00 if self.inject_bad_grant_once else ((~g0) & 0xFF)
                self.inject_bad_grant_once = False
                self._phase = 2
                self._bit_idx = 0
                self._c5_sdio_val = 0
            elif b1 == exp_b1 and op == sw.TOK_ACK_NEXT:
                if self._active_has_data and seq5 == (self._tx_seq & 0x1F):
                    self._tx_seq = (self._tx_seq + 1) & 0xFF
                self._dl_err = self._dl_dup = False
                self._prepare_next_ul()
                self._phase = 0
                self._bit_idx = 0
                self._c5_sdio_val = 0
            else:
                self._refresh_ul()
                self._phase = 0
                self._bit_idx = 0
                self._c5_sdio_val = 0
        elif self._phase == 2 and self._bit_idx == sw.SYNC2W_GRANT_CLOCKS:
            if self._grant_rx_ready:
                self._phase = 3
                self._bit_idx = 0
                self._rx_buf[:] = b"\x00" * 64
                self._c5_sdio_val = 1
            else:
                self._refresh_ul()
                self._phase = 0
                self._bit_idx = 0
                self._c5_sdio_val = 0
        elif self._phase == 3 and self._bit_idx == sw.SYNC2W_DOWNLINK_CLOCKS:
            magic, dl_seq, plen = self._rx_buf[0], self._rx_buf[1], self._rx_buf[2]
            exp_tail = (((~dl_seq) & 0xFF) << 1 | 1) & 0xFF
            got_crc = (self._rx_buf[60] << 8) | self._rx_buf[61]
            if (
                magic == sw.SYNC2W_DOWNLINK_MAGIC
                and plen <= sw.SYNC2W_MAX_DL_PAYLOAD
                and self._rx_buf[62] == exp_tail
                and got_crc == sw.crc16_ccitt(memoryview(self._rx_buf)[:60])
            ):
                if self._has_rx_ack and dl_seq == self._rx_ack_seq:
                    self._dl_dup = True
                    self._dl_err = False
                elif plen <= (self._rx_cap - len(self._rx_queue)):
                    self._rx_queue.extend(self._rx_buf[3 : 3 + plen])
                    self._rx_ack_seq = dl_seq
                    self._has_rx_ack = True
                    self._dl_err = self._dl_dup = False
            else:
                self._dl_err = True
                self._dl_dup = False
            self._refresh_ul()
            self._phase = 0
            self._bit_idx = 0
            self._c5_sdio_val = 0


class TestSync2wV4CodecAndGuards(unittest.TestCase):
    def test_crc16_crc7_token_and_frames(self) -> None:
        self.assertEqual(sw.crc16_ccitt(b"123456789"), 0x29B1)
        tok = sw.encode_token(sw.TOK_REQ_DL_ACK, 0x1A)
        self.assertEqual(len(tok), 2)
        self.assertEqual(tok[0], (2 << 5) | 0x1A)
        self.assertEqual(tok[1] & 1, 1)

        dl = sw.encode_downlink_frame(0x42, b"#HELLO\n")
        self.assertEqual(len(dl), 63)
        self.assertEqual(dl[0], 0x5A)
        self.assertEqual(dl[62] & 1, 1)

        # All-zero uplink must be rejected in v4
        self.assertFalse(sw.decode_uplink_frame(bytes(63)).crc_ok)
        # Legacy ver=1..3 rejected
        for old_v in (1, 2, 3):
            buf = bytearray(63)
            buf[0] = 0xA5
            buf[1] = old_v << 4
            buf[61:63] = struct.pack(">H", sw.crc16_ccitt(buf[:61]))
            self.assertFalse(sw.decode_uplink_frame(buf).crc_ok)

    def test_hardware_guards_block_bcm23_and_rfu(self) -> None:
        with self.assertRaises(sw.GuardError):
            sw.validate_pin_selection(23, 22)
        with self.assertRaises(sw.GuardError):
            sw.validate_pin_selection(7, 23)
        with self.assertRaises(sw.GuardError):
            sw.validate_pin_selection(14, 22)
        sw.validate_pin_selection(7, 22)

        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "dev").mkdir()
            (root / "dev" / "ttyRFU0").write_text("")
            paths = sw.GuardPaths(
                dev_dir=root / "dev",
                dt_root=root / "dt",
                proc_modules=root / "modules",
                rfu_driver_dir=root / "drv",
                ext_usb_gpio_fun=root / "ext_usb",
                ext_5v_out=root / "ext_5v",
            )
            with self.assertRaises(sw.GuardError):
                sw.enforce_hardware_guards(7, 22, paths=paths)

            (root / "dev" / "ttyRFU0").unlink()
            for bad_val in ("invalid\n", "1\n", "-1\n", ""):
                (root / "ext_usb").write_text(bad_val, encoding="ascii")
                with self.assertRaises(sw.GuardError):
                    sw.enforce_hardware_guards(7, 22, paths=paths)
            (root / "ext_usb").write_text("0\n", encoding="ascii")
            rep = sw.enforce_hardware_guards(7, 22, paths=paths)
            self.assertEqual(rep.ext_usb_gpio_fun_val, 0)

            gmem = root / "fake_gpiomem"
            init_regs = bytearray(sw.GPIOMEM_MAP_BYTES)
            # Pre-corrupt BCM23 (GPFSEL2 bits 11:9 = 0b001 OUTPUT) to verify C-01 auto-correction
            struct.pack_into("<I", init_regs, 2 * 4, (1 << 9) | (1 << 6))
            gmem.write_bytes(init_regs)
            gmt = sw.GpioMemTransport(7, 22, gpiomem_path=str(gmem))
            gmt.setup_pins()
            try:
                self.assertTrue(gmt.bcm23_was_corrected)
                self.assertEqual(gmt.read_pin_fsel(23), 0)
                self.assertEqual(gmt.read_pin_fsel(22), 0)
                self.assertEqual(gmt.read_pin_fsel(7), 1)
                tok = sw.encode_token(sw.TOK_ACK_NEXT, 0x05)
                gmt.clock_tx_bits_pretristate(tok, sw.SYNC2W_TOKEN_CLOCKS)
                self.assertEqual(gmt.read_pin_fsel(22), 0)
                # Re-corrupt BCM23 mid-session to verify release_pins() also restores BCM23=INPUT (C-01)
                gmt._set_fsel(23, 1)
            finally:
                gmt.release_pins()
            after_gpfsel2 = struct.unpack_from("<I", gmem.read_bytes(), 2 * 4)[0]
            self.assertEqual((after_gpfsel2 >> 9) & 0b111, 0)

    def test_bitbang_uart_tx_enforces_3stop_interbyte_idle(self) -> None:
        class _BitbangProbeTransport(sw.GpioTransport):
            def __init__(self) -> None:
                self.t_ns = 1_000_000_000
                self.edges: List[Tuple[int, bool]] = []

            def setup_pins(self) -> None:
                pass

            def release_pins(self) -> None:
                pass

            def set_clk(self, high: bool) -> None:
                self.edges.append((self.t_ns, high))

            def read_miso(self) -> int:
                return 1

            def set_sdio_mode(self, output: bool, val: int = 0) -> None:
                pass

            def read_pin_fsel(self, pin: int) -> int:
                return 0

            def now_ns(self) -> int:
                self.t_ns += 100
                return self.t_ns

            def sleep_s(self, seconds: float) -> None:
                self.t_ns += int(seconds * 1e9)

            def busy_wait_until_ns(self, target_ns: int) -> int:
                if target_ns > self.t_ns:
                    self.t_ns = target_ns
                return self.t_ns

        msg = b"\n" + sw.ENTER_SYNC2W_CMD
        bit_ns = round(1_000_000_000 / 115200)
        probe = _BitbangProbeTransport()
        self.assertTrue(probe.bitbang_uart_tx(msg, baud=115200))
        # Initial idle HIGH + 10 transitions per byte (start + 8 data + stop)
        self.assertEqual(len(probe.edges), 1 + 10 * len(msg))
        for idx in range(len(msg)):
            stop_t, stop_lvl = probe.edges[1 + idx * 10 + 9]
            self.assertTrue(stop_lvl)
            end_t = probe.edges[1 + (idx + 1) * 10][0] if (idx + 1) < len(msg) else probe.t_ns
            self.assertGreaterEqual(end_t - stop_t, 3 * bit_ns)

        with tempfile.TemporaryDirectory() as td:
            gmem = Path(td) / "fake_gpiomem_bb"
            gmem.write_bytes(bytes(sw.GPIOMEM_MAP_BYTES))
            gmt = sw.GpioMemTransport(7, 22, gpiomem_path=str(gmem))
            gmt.setup_pins()
            try:
                fake_t = [5_000_000_000]

                def _fake_monotonic_ns() -> int:
                    fake_t[0] += 1_000
                    return fake_t[0]

                t0 = fake_t[0]
                with mock.patch.object(sw.time, "monotonic_ns", side_effect=_fake_monotonic_ns):
                    self.assertTrue(gmt.bitbang_uart_tx(msg, baud=115200))
                # 2ms lead-in + 12 bit-times per byte (1 start + 8 data + 3 stop bits)
                self.assertGreaterEqual(fake_t[0] - t0, 2_000_000 + len(msg) * 12 * bit_ns)
                self.assertEqual(gmt.read_pin_fsel(22), 0)
                raw_regs = gmem.read_bytes()
                self.assertEqual(struct.unpack_from("<I", raw_regs, sw.REG_GPSET0 * 4)[0], 1 << 7)
            finally:
                gmt.release_pins()


class TestSync2wV4HostInterop(unittest.TestCase):
    def test_handshake_bidirectional_recovery_and_exit(self) -> None:
        io = VirtualEsp32C5V4Transport()
        eng = sw.Sync2wHostEngine(io, handshake_settle_s=0.005)
        self.assertTrue(eng.handshake(reset_first=True))
        self.assertEqual(eng.stats.handshakes, 1)

        # Uplink + CRC retry recovery
        payload = b"@H,1,44bd8ddb4668,scout-c5,0.4.1,1,compat+ble+espnow+hub+obsclock1*00\n" * 4
        io.enqueue_c5_tx(payload)
        io.inject_bad_ul_once = True
        got = bytearray()
        for _ in range(20):
            chunk, more, _ = eng.poll_uplink()
            got.extend(chunk)
            if not more and len(got) >= len(payload):
                break
        self.assertEqual(bytes(got), payload)
        self.assertGreaterEqual(eng.stats.uplink_crc_retries, 1)

        # Downlink with RX_FULL grant backpressure + corrupted grant byte complement recovery
        io.inject_rx_full_countdown = 5
        io.inject_bad_grant_once = True
        cmd = b"#PLAN,2g,1,6,11,ble=1\n#CLOCK,aabbccdd,11223344\n"
        self.assertTrue(eng.send_downlink_bytes(cmd))
        self.assertEqual(io.drain_c5_rx(), cmd)
        self.assertGreaterEqual(eng.stats.downlink_retries, 1)

        # 24 consecutive bad uplink frames must drop _connected
        io.force_all_bad_ul = True
        for _ in range(sw.MAX_CONSECUTIVE_BAD_FRAMES):
            eng.poll_uplink()
        self.assertFalse(eng._connected)
        io.force_all_bad_ul = False
        eng._connected = True

        eng.send_exit_to_uart()
        self.assertEqual(io.exit_count, 1)
        self.assertEqual(io.bcm23_fsel, 0)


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


class TestCAcceleratorV4Parity(unittest.TestCase):
    def test_c_selftest_and_shlib_parity(self) -> None:
        cc = shutil.which("cc") or shutil.which("clang") or shutil.which("gcc")
        if not cc:
            self.skipTest("no C compiler available")
        src = Path(__file__).resolve().parent / "sync2w_fast.c"
        with tempfile.TemporaryDirectory() as td:
            bin_path = Path(td) / "sync2w_fast"
            so_path = Path(td) / "libsync2w_fast.so"
            subprocess.run([cc, "-O2", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(bin_path)], check=True)
            res = subprocess.run([str(bin_path), "--self-test"], capture_output=True, text=True, check=True)
            self.assertIn("SELF-TEST PASS", res.stdout)

            subprocess.run(
                [cc, "-O2", "-Wall", "-Wextra", "-Werror", "-DSYNC2W_SHARED_LIB", "-shared", "-fPIC", str(src), "-o", str(so_path)],
                check=True,
            )
            lib = ctypes.CDLL(str(so_path))
            lib.sync2w_crc16_ccitt.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
            lib.sync2w_crc16_ccitt.restype = ctypes.c_uint16
            lib.sync2w_crc7_byte.argtypes = [ctypes.c_uint8]
            lib.sync2w_crc7_byte.restype = ctypes.c_uint8
            lib.sync2w_encode_downlink.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t]
            lib.sync2w_encode_downlink.restype = ctypes.c_size_t
            lib.sync2w_decode_uplink_len.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.POINTER(_UplinkMetaCStruct)]
            lib.sync2w_decode_uplink_len.restype = ctypes.c_int

            self.assertEqual(lib.sync2w_crc16_ccitt(b"123456789", 9), sw.crc16_ccitt(b"123456789"))
            for v in range(256):
                self.assertEqual(lib.sync2w_crc7_byte(v), sw.crc7_byte(v))

            out_buf = ctypes.create_string_buffer(63)
            n = lib.sync2w_encode_downlink(0x5B, b"#START\n", 7, out_buf, 63)
            self.assertEqual(n, 63)
            self.assertEqual(out_buf.raw, sw.encode_downlink_frame(0x5B, b"#START\n"))

            up = bytearray(63)
            up[0] = 0xA5
            up[1] = (4 << 4) | 0x01
            up[2] = 0x22
            up[3] = 0x5B
            up[4] = 4
            up[5:9] = b"TEST"
            up[61:63] = struct.pack(">H", sw.crc16_ccitt(up[:61]))
            meta = _UplinkMetaCStruct()
            self.assertEqual(lib.sync2w_decode_uplink_len(bytes(up), 63, ctypes.byref(meta)), 1)
            self.assertEqual((meta.version, meta.tx_seq, meta.rx_ack_seq, meta.payload_len), (4, 0x22, 0x5B, 4))

            class _GuardPathsCStruct(ctypes.Structure):
                _fields_ = [
                    ("dev_dir", ctypes.c_char_p),
                    ("dt_root", ctypes.c_char_p),
                    ("proc_modules", ctypes.c_char_p),
                    ("rfu_driver_dir", ctypes.c_char_p),
                    ("ext_usb_gpio_fun", ctypes.c_char_p),
                    ("ext_5v_out", ctypes.c_char_p),
                ]

            lib.sync2w_check_guards.argtypes = [
                ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                ctypes.POINTER(_GuardPathsCStruct), ctypes.c_char_p, ctypes.c_size_t,
            ]
            lib.sync2w_check_guards.restype = ctypes.c_int
            gdir = Path(td) / "guards"
            (gdir / "dev").mkdir(parents=True)
            bad_ext = gdir / "ext_usb"
            bad_ext.write_text("corrupt\n", encoding="ascii")
            cpaths = _GuardPathsCStruct(
                str(gdir / "dev").encode(),
                str(gdir / "dt").encode(),
                str(gdir / "mods").encode(),
                str(gdir / "drv").encode(),
                str(bad_ext).encode(),
                str(gdir / "ext5v").encode(),
            )
            ebuf = ctypes.create_string_buffer(256)
            for bad_c in ("corrupt\n", "1\n", "-1\n", ""):
                bad_ext.write_text(bad_c, encoding="ascii")
                self.assertEqual(lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(cpaths), ebuf, 256), -12)
            bad_ext.write_text("0\n", encoding="ascii")
            self.assertEqual(lib.sync2w_check_guards(7, 22, 0, 0, 0, ctypes.byref(cpaths), ebuf, 256), 0)


if __name__ == "__main__":
    unittest.main()
