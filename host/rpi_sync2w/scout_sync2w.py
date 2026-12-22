#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""SYNC-2W v3 POSIX PTY bridge (/run/ttySCOUT0) for Raspberry Pi / CardputerZero."""
from __future__ import annotations

import argparse, dataclasses, errno, fcntl, logging, math, mmap, os, pty
import select, signal, struct, subprocess, sys, termios, threading, time
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

SYNC2W_PROTO_VER = 3
SYNC2W_UPLINK_MAGIC = 0xA5
SYNC2W_EMPTY_MAGIC = 0x00
SYNC2W_DOWNLINK_MAGIC = 0x5A
SYNC2W_MIN_UPLINK_BYTES = 7
SYNC2W_FRAME_BYTES = 64
SYNC2W_MAX_TX_PAYLOAD = 57
SYNC2W_MAX_DL_PAYLOAD = 64
SYNC2W_MAX_DL_FRAME_BYTES = 69

FLAG_MORE_TX, FLAG_RX_FULL, FLAG_DL_ERR, FLAG_DL_DUP = 0x01, 0x02, 0x04, 0x08

PRE_CTRL_LOW_US = 12
CLK_MAX_US = 55
PREEMPT_CLK_WARN_US = 48
ACK_TARGET_US, ACK_SAFE_MIN_US, ACK_SAFE_MAX_US, ACK_POST_LOW_US = 95, 80, 230, 30
ACK_DATA_GAP_TARGET_US, ACK_DATA_GAP_SAFE_MIN_US, ACK_DATA_GAP_SAFE_MAX_US = 20, 14, 235
COMMIT_TARGET_US, COMMIT_SAFE_MIN_US, COMMIT_SAFE_MAX_US, COMMIT_POST_LOW_US = 180, 165, 330, 50
ENTER_DL_TARGET_US, ENTER_DL_SAFE_MIN_US, ENTER_DL_SAFE_MAX_US, ENTER_DL_POST_LOW_US = 460, 390, 640, 16
NAK_TARGET_US, NAK_POST_LOW_US = 1000, 28
DL_BIT0_TARGET_US, DL_BIT0_SAFE_MIN_US, DL_BIT0_SAFE_MAX_US = 10, 3, 20
DL_BIT1_TARGET_US, DL_BIT1_SAFE_MIN_US, DL_BIT1_SAFE_MAX_US = 34, 28, 110
DL_BIT_LOW_GAP_US, DL_EXITED_SUSPECT_US, DL_TX_CHUNK_BYTES = 10, 145, 28
EXIT_PULSE_COUNT, EXIT_TARGET_US, EXIT_GAP_TARGET_US = 3, 4500, 200
PREEMPT_RESYNC_US = 2800
PREEMPT_EXIT_SUSPECT_US = PREEMPT_RESYNC_US
RESYNC_GUARD_LOW_US = 2500
MAX_CONSECUTIVE_BAD_FRAMES = 24
MAX_RX_FULL_WAITS = 250
BURST_MAX_FRAMES = 64

ENTER_SYNC2W_CMD, EXIT_SYNC2W_CMD = b"#SYNC2W,1*7F\n", b"#SYNC2W,0*7E\n"
GPIOMEM_MAP_BYTES = 4096
REG_GPFSEL0, REG_GPSET0, REG_GPCLR0, REG_GPLEV0 = 0, 0x1C // 4, 0x28 // 4, 0x34 // 4
DEFAULT_CLK_PIN, DEFAULT_MISO_PIN, PROTECTED_RST_PIN = 7, 22, 23  # C-01: BCM23 ALWAYS INPUT
GNSS_UART_PINS = (14, 15)


def _build_crc16_table() -> Tuple[int, ...]:
    out: List[int] = []
    for byte in range(256):
        crc = byte << 8
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)) & 0xFFFF
        out.append(crc)
    return tuple(out)


_CRC16_TABLE = _build_crc16_table()


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    crc, tbl = 0xFFFF, _CRC16_TABLE
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ tbl[((crc >> 8) ^ b) & 0xFF]
    return crc


def nmea_xor(body: bytes | str) -> int:
    x = 0
    for b in (body.encode("ascii") if isinstance(body, str) else body):
        x ^= b
    return x


def encode_downlink_frame(dl_seq: int, payload: bytes) -> bytes:
    if len(payload) > SYNC2W_MAX_DL_PAYLOAD:
        raise ValueError(f"downlink payload too large: {len(payload)} > {SYNC2W_MAX_DL_PAYLOAD}")
    head = bytes((SYNC2W_DOWNLINK_MAGIC, dl_seq & 0xFF, len(payload))) + payload
    return head + struct.pack(">H", crc16_ccitt(head))


@dataclasses.dataclass
class UplinkFrame:
    magic: int
    version: int = 0
    flags: int = 0
    tx_seq: int = 0
    rx_ack_seq: int = 0
    payload: bytes = b""
    is_empty_fast: bool = False
    crc_ok: bool = False


def decode_uplink_frame(frame: bytes | bytearray | memoryview) -> UplinkFrame:
    if not frame:
        return UplinkFrame(magic=0, crc_ok=False)
    magic = frame[0]
    if magic == SYNC2W_EMPTY_MAGIC:
        return UplinkFrame(magic=0, is_empty_fast=True, crc_ok=True)
    if magic != SYNC2W_UPLINK_MAGIC or len(frame) < SYNC2W_MIN_UPLINK_BYTES:
        return UplinkFrame(magic=magic, crc_ok=False)
    ver, flags = (frame[1] >> 4) & 0x0F, frame[1] & 0x0F
    tx_seq, rx_ack_seq, plen = frame[2], frame[3], frame[4]
    if ver != SYNC2W_PROTO_VER or plen > SYNC2W_MAX_TX_PAYLOAD:
        return UplinkFrame(magic, ver, flags, tx_seq, rx_ack_seq, crc_ok=False)
    if len(frame) < SYNC2W_MIN_UPLINK_BYTES + plen:
        return UplinkFrame(magic, ver, flags, tx_seq, rx_ack_seq, crc_ok=False)
    crc_off = 5 + plen
    ok = ((frame[crc_off] << 8) | frame[crc_off + 1]) == crc16_ccitt(memoryview(frame)[:crc_off])
    return UplinkFrame(magic, ver, flags, tx_seq, rx_ack_seq, bytes(frame[5:crc_off]) if ok else b"", False, ok)


class GuardError(RuntimeError):
    pass


@dataclasses.dataclass
class GuardPaths:
    dev_dir: Path = Path("/dev")
    dt_root: Path = Path("/proc/device-tree")
    proc_modules: Path = Path("/proc/modules")
    rfu_driver_dir: Path = Path("/sys/bus/platform/drivers/rpi-fw-uart")
    ext_usb_gpio_fun: Path = Path("/sys/class/leds/ext_usb_gpio_fun/brightness")
    ext_5v_out: Path = Path("/sys/class/leds/ext_5v_out/brightness")


@dataclasses.dataclass
class GuardReport:
    rfu_devices: List[str] = dataclasses.field(default_factory=list)
    rfu_dt_nodes: List[str] = dataclasses.field(default_factory=list)
    rfu_modules: List[str] = dataclasses.field(default_factory=list)
    rfu_bound_drivers: List[str] = dataclasses.field(default_factory=list)
    ext_usb_gpio_fun_present: bool = False
    ext_usb_gpio_fun_val: Optional[int] = None
    ext_5v_out_val: Optional[int] = None
    warnings: List[str] = dataclasses.field(default_factory=list)

    @property
    def has_rfu_conflict(self) -> bool:
        return bool(self.rfu_devices or self.rfu_dt_nodes or self.rfu_modules or self.rfu_bound_drivers)


def validate_pin_selection(clk_pin: int, miso_pin: int, allow_gnss_pins: bool = False) -> None:
    for name, pin in (("clk_pin", clk_pin), ("miso_pin", miso_pin)):
        if not (0 <= pin <= 27):
            raise GuardError(f"{name}={pin} out of range 0..27")
        if pin == PROTECTED_RST_PIN:
            raise GuardError(f"C-01 violation: {name}=BCM23 (EXT #3) is permanently INPUT-only")
        if not allow_gnss_pins and pin in GNSS_UART_PINS:
            raise GuardError(f"{name}=BCM{pin} collides with GNSS UART (/dev/serial0)")
    if clk_pin == miso_pin:
        raise GuardError(f"clk_pin and miso_pin must differ (BCM{clk_pin})")


def _read_dt_string(path: Path) -> str:
    try:
        return path.read_bytes().replace(b"\x00", b" ").decode("ascii", errors="ignore").strip().lower()
    except OSError:
        return ""


def _parse_strict_sysfs_uint(path: Path) -> Optional[int]:
    try:
        with open(path, "rb") as fp:
            raw = fp.read(32)
    except OSError:
        return None
    if not raw or len(raw) >= 32 or b"\x00" in raw:
        return None
    stripped = raw.rstrip(b"\r\n")
    if not stripped or not all(48 <= b <= 57 for b in stripped):
        return None
    val = int(stripped)
    return val if val <= 0x7FFFFFFF else None


def scan_rfu_and_sysfs(paths: GuardPaths = GuardPaths()) -> GuardReport:
    rep = GuardReport()
    if paths.dev_dir.is_dir():
        rep.rfu_devices.extend(str(e) for e in sorted(paths.dev_dir.glob("ttyRFU*")))
    if paths.dt_root.is_dir():
        for root, _, files in os.walk(paths.dt_root):
            rp, rn = Path(root), Path(root).name.lower()
            matched = any(k in rn for k in ("rpi-fw-uart", "fw-uart", "fw_uart"))
            if not matched and "compatible" in files:
                c = _read_dt_string(rp / "compatible")
                matched = ("rpi-fw-uart" in c) or ("firmware-uart" in c)
            if matched:
                st = _read_dt_string(rp / "status") if (rp / "status").exists() else "okay"
                if "disabled" not in st:
                    rep.rfu_dt_nodes.append(f"{rp} (status={st or 'okay'})")
    if paths.proc_modules.is_file():
        try:
            for ln in paths.proc_modules.read_text(encoding="ascii", errors="ignore").splitlines():
                mod = ln.split(None, 1)[0] if (ln and not ln[0].isspace()) else ""
                if mod in ("rpi_fw_uart", "rpi-fw-uart"):
                    rep.rfu_modules.append(mod)
        except OSError:
            pass
    if paths.rfu_driver_dir.is_dir():
        for it in sorted(paths.rfu_driver_dir.iterdir()):
            if it.name not in ("bind", "unbind", "uevent", "module") and (it.is_symlink() or it.is_dir()):
                rep.rfu_bound_drivers.append(it.name)
    if os.path.lexists(paths.ext_usb_gpio_fun):
        rep.ext_usb_gpio_fun_present = True
        rep.ext_usb_gpio_fun_val = _parse_strict_sysfs_uint(paths.ext_usb_gpio_fun)
        if rep.ext_usb_gpio_fun_val is None:
            rep.warnings.append(f"unreadable or invalid {paths.ext_usb_gpio_fun}")
    if paths.ext_5v_out.is_file():
        rep.ext_5v_out_val = _parse_strict_sysfs_uint(paths.ext_5v_out)
        if rep.ext_5v_out_val == 0:
            rep.warnings.append("ext_5v_out=0: top header 5V rail is OFF")
    return rep


def attempt_unload_rfu(
    report: GuardReport,
    paths: GuardPaths = GuardPaths(),
    run_cmd: Callable[[Sequence[str]], int] | None = None,
) -> List[str]:
    if run_cmd is None:
        def _run(cmd: Sequence[str]) -> int:
            try:
                return subprocess.run(cmd, check=False, capture_output=True, text=True, timeout=5).returncode
            except OSError:
                return 127
        run_cmd = _run
    actions: List[str] = []
    ub = paths.rfu_driver_dir / "unbind"
    if report.rfu_bound_drivers and ub.exists():
        for dev in report.rfu_bound_drivers:
            try:
                ub.write_text(dev + "\n", encoding="ascii")
                actions.append(f"unbound {dev}")
            except OSError as exc:
                actions.append(f"unbind {dev} failed: {exc}")
    for mod in report.rfu_modules:
        actions.append(f"rmmod {mod} rc={run_cmd(['rmmod', mod])}")
    return actions


def enforce_hardware_guards(
    clk_pin: int,
    miso_pin: int,
    unload_rfu: bool = False,
    enforce_ext_usb_zero: bool = False,
    allow_gnss_pins: bool = False,
    paths: GuardPaths = GuardPaths(),
    run_cmd: Callable[[Sequence[str]], int] | None = None,
) -> GuardReport:
    validate_pin_selection(clk_pin, miso_pin, allow_gnss_pins=allow_gnss_pins)
    rep = scan_rfu_and_sysfs(paths)
    if rep.has_rfu_conflict:
        if not unload_rfu:
            raise GuardError(
                f"BLOCKED: rpi-fw-uart (/dev/ttyRFU0) conflict (devices={rep.rfu_devices}, "
                f"dt={rep.rfu_dt_nodes}, modules={rep.rfu_modules}, drivers={rep.rfu_bound_drivers})."
            )
        acts = attempt_unload_rfu(rep, paths=paths, run_cmd=run_cmd)
        rep = scan_rfu_and_sysfs(paths)
        if rep.has_rfu_conflict:
            raise GuardError(f"BLOCKED: --unload-rfu ({'; '.join(acts or ['none'])}) did not clear rpi-fw-uart.")
    if rep.ext_usb_gpio_fun_present and rep.ext_usb_gpio_fun_val != 0:
        if enforce_ext_usb_zero:
            try:
                paths.ext_usb_gpio_fun.write_text("0\n", encoding="ascii")
            except OSError as exc:
                raise GuardError(f"BLOCKED: failed to force {paths.ext_usb_gpio_fun}=0: {exc}") from exc
            rep.ext_usb_gpio_fun_val = _parse_strict_sysfs_uint(paths.ext_usb_gpio_fun)
        if rep.ext_usb_gpio_fun_val != 0:
            vdesc = "unreadable/invalid" if rep.ext_usb_gpio_fun_val is None else str(rep.ext_usb_gpio_fun_val)
            raise GuardError(f"BLOCKED (C-01): {paths.ext_usb_gpio_fun}={vdesc} (must be verified 0)")
    return rep


class GpioTransport:
    _clk_low: bool = False
    _last_fall_ns: int = 0

    def setup_pins(self) -> None: raise NotImplementedError
    def release_pins(self) -> None: raise NotImplementedError
    def set_clk(self, high: bool) -> None: raise NotImplementedError
    def read_miso(self) -> int: raise NotImplementedError
    def read_pin_fsel(self, pin: int) -> int: raise NotImplementedError
    def now_ns(self) -> int: return time.monotonic_ns()
    def sleep_s(self, seconds: float) -> None: time.sleep(seconds)

    def busy_wait_until_ns(self, target_ns: int) -> int:
        now = self.now_ns()
        while now < target_ns:
            now = self.now_ns()
        return now

    def _note_clk_level(self, high: bool, ts_ns: Optional[int] = None) -> None:
        if not high:
            self._last_fall_ns = self.now_ns() if ts_ns is None else ts_ns
            self._clk_low = True
        else:
            self._clk_low = False

    def ensure_pre_ctrl_low(self) -> None:
        if not self._clk_low:
            self.set_clk(False)
            self._note_clk_level(False)
        if self._last_fall_ns > 0:
            self.busy_wait_until_ns(self._last_fall_ns + PRE_CTRL_LOW_US * 1000)

    def emit_pulse_us(self, high_us: int, low_gap_us: int = 15, pre_ctrl_guard: bool = False) -> int:
        if pre_ctrl_guard:
            self.ensure_pre_ctrl_low()
        t0 = self.now_ns()
        self.set_clk(True)
        self._note_clk_level(True, t0)
        self.busy_wait_until_ns(self.now_ns() + high_us * 1000)
        self.set_clk(False)
        t_fall = self.now_ns()
        self._note_clk_level(False, t_fall)
        if low_gap_us > 0:
            self.busy_wait_until_ns(t_fall + low_gap_us * 1000)
        return (t_fall - t0) // 1000

    def clock_read_byte(self) -> Tuple[int, int]:
        t0, val = self.now_ns(), 0
        for _ in range(8):
            self.set_clk(True)
            bit = self.read_miso()
            self.set_clk(False)
            val = (val << 1) | (1 if bit else 0)
        t_end = self.now_ns()
        self._note_clk_level(False, t_end)
        return val, (t_end - t0) // 1000

    def bitbang_uart_tx(self, data: bytes, baud: int = 115200) -> bool:
        bit_ns = round(1_000_000_000 / baud)
        max_jit = bit_ns // 2
        self.set_clk(True)
        self._note_clk_level(True)
        self.busy_wait_until_ns(self.now_ns() + 2_000_000)
        for byte in data:
            t_next = self.now_ns() + bit_ns
            self.set_clk(False)
            if (self.busy_wait_until_ns(t_next) - t_next) > max_jit:
                self.set_clk(True); self._note_clk_level(True); return False
            for b in range(8):
                self.set_clk(bool((byte >> b) & 1))
                t_next += bit_ns
                if (self.busy_wait_until_ns(t_next) - t_next) > max_jit:
                    self.set_clk(True); self._note_clk_level(True); return False
            self.set_clk(True)
            t_next += bit_ns
            self.busy_wait_until_ns(t_next)
        self._note_clk_level(True)
        return True


class GpioMemTransport(GpioTransport):
    def __init__(
        self,
        clk_pin: int = DEFAULT_CLK_PIN,
        miso_pin: int = DEFAULT_MISO_PIN,
        gpiomem_path: str = "/dev/gpiomem",
        clk_half_nops: int = 1,
    ) -> None:
        if not (0 <= clk_pin <= 27 and 0 <= miso_pin <= 27):
            raise GuardError(f"GpioMemTransport pin out of range 0..27 (clk={clk_pin}, miso={miso_pin})")
        validate_pin_selection(clk_pin, miso_pin, allow_gnss_pins=True)
        self.clk_pin, self.miso_pin, self.gpiomem_path = clk_pin, miso_pin, gpiomem_path
        self.clk_half_nops = max(0, int(clk_half_nops))
        self.clk_mask, self.miso_mask = 1 << clk_pin, 1 << miso_pin
        self._fd: Optional[int] = None
        self._mm: Optional[mmap.mmap] = None
        self._regs: Optional[memoryview] = None
        self.bcm23_was_corrected: bool = False

    def open(self) -> None:
        if self._regs is not None:
            return
        fd = os.open(self.gpiomem_path, os.O_RDWR | getattr(os, "O_SYNC", 0))
        try:
            mm = mmap.mmap(fd, GPIOMEM_MAP_BYTES, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, 0)
            regs = memoryview(mm).cast("I")
        except Exception:
            os.close(fd); raise
        self._fd, self._mm, self._regs = fd, mm, regs

    def close(self) -> None:
        if self._regs is not None: self._regs.release(); self._regs = None
        if self._mm is not None: self._mm.close(); self._mm = None
        if self._fd is not None: os.close(self._fd); self._fd = None

    def _set_fsel(self, pin: int, mode: int) -> None:
        assert self._regs is not None
        r, s = REG_GPFSEL0 + (pin // 10), (pin % 10) * 3
        self._regs[r] = (self._regs[r] & ~(0b111 << s)) | ((mode & 0b111) << s)

    def read_pin_fsel(self, pin: int) -> int:
        assert self._regs is not None
        return (self._regs[REG_GPFSEL0 + (pin // 10)] >> ((pin % 10) * 3)) & 0b111

    def setup_pins(self) -> None:
        self.open()
        assert self._regs is not None
        # C-01 hard guard: BCM23 (EXT #3) MUST stay INPUT (0b000) and is NEVER driven
        if self.read_pin_fsel(PROTECTED_RST_PIN) != 0:
            self._set_fsel(PROTECTED_RST_PIN, 0)
            self.bcm23_was_corrected = True
        self._set_fsel(self.miso_pin, 0)
        self._regs[REG_GPSET0] = self.clk_mask
        self._set_fsel(self.clk_pin, 1)
        self._clk_low = False

    def release_pins(self) -> None:
        if self._regs is not None:
            self._set_fsel(self.clk_pin, 0)
            self._set_fsel(self.miso_pin, 0)
            if self.read_pin_fsel(PROTECTED_RST_PIN) != 0:
                self._set_fsel(PROTECTED_RST_PIN, 0)
        self.close()

    def set_clk(self, high: bool) -> None:
        assert self._regs is not None
        self._regs[REG_GPSET0 if high else REG_GPCLR0] = self.clk_mask
        self._note_clk_level(high)

    def emit_pulse_us(self, high_us: int, low_gap_us: int = 15, pre_ctrl_guard: bool = False) -> int:
        regs, clk, ns = self._regs, self.clk_mask, time.monotonic_ns
        assert regs is not None
        if pre_ctrl_guard:
            if not self._clk_low:
                regs[REG_GPCLR0] = clk; self._last_fall_ns, self._clk_low = ns(), True
            t_pre = self._last_fall_ns + PRE_CTRL_LOW_US * 1000
            while ns() < t_pre: pass
        t0 = ns(); regs[REG_GPSET0] = clk; t_hi = t0 + high_us * 1000
        while ns() < t_hi: pass
        regs[REG_GPCLR0] = clk; t_fall = ns(); self._last_fall_ns, self._clk_low = t_fall, True
        if low_gap_us > 0:
            t_lo = t_fall + low_gap_us * 1000
            while ns() < t_lo: pass
        return (t_fall - t0) // 1000

    def read_miso(self) -> int:
        assert self._regs is not None
        return 1 if (self._regs[REG_GPLEV0] & self.miso_mask) else 0

    def bitbang_uart_tx(self, data: bytes, baud: int = 115200) -> bool:
        regs = self._regs
        assert regs is not None
        clk, now_ns, bit_ns = self.clk_mask, time.monotonic_ns, round(1_000_000_000 / baud)
        regs[REG_GPSET0] = clk
        t_idle = now_ns() + 2_000_000
        while now_ns() < t_idle:
            pass
        for byte in data:
            t_next = now_ns() + bit_ns
            regs[REG_GPCLR0] = clk
            now = now_ns()
            while now < t_next:
                now = now_ns()
            if (now - t_next) > bit_ns:
                regs[REG_GPSET0] = clk; self._clk_low = False; return False
            for b in (0, 1, 2, 3, 4, 5, 6, 7):
                regs[REG_GPSET0 if ((byte >> b) & 1) else REG_GPCLR0] = clk
                t_next += bit_ns
                now = now_ns()
                while now < t_next:
                    now = now_ns()
                if (now - t_next) > bit_ns:
                    regs[REG_GPSET0] = clk; self._clk_low = False; return False
            regs[REG_GPSET0] = clk
            t_next += bit_ns
            while now_ns() < t_next:
                pass
        self._clk_low = False
        return True

    def clock_read_byte(self) -> Tuple[int, int]:
        regs = self._regs
        assert regs is not None
        clk, miso, nops = self.clk_mask, self.miso_mask, self.clk_half_nops
        s_idx, c_idx, l_idx = REG_GPSET0, REG_GPCLR0, REG_GPLEV0
        t0 = time.monotonic_ns()
        if nops == 1:
            regs[s_idx] = clk; _ = regs[l_idx]; v = 128 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 64 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 32 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 16 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 8 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 4 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 2 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk; _ = regs[l_idx]
            regs[s_idx] = clk; _ = regs[l_idx]; v |= 1 if (regs[l_idx] & miso) else 0; regs[c_idx] = clk
        else:
            v = 0
            for weight in (128, 64, 32, 16, 8, 4, 2, 1):
                regs[s_idx] = clk
                for _ in range(nops):
                    _ = regs[l_idx]
                if regs[l_idx] & miso:
                    v |= weight
                regs[c_idx] = clk
                if weight != 1:
                    for _ in range(nops):
                        _ = regs[l_idx]
        t_end = time.monotonic_ns()
        self._last_fall_ns, self._clk_low = t_end, True
        dt_us = (t_end - t0) // 1000
        return v, (0 if dt_us < 80 else dt_us)


@dataclasses.dataclass
class LinkStats:
    rx_bytes: int = 0
    tx_bytes: int = 0
    uplink_data_frames: int = 0
    uplink_ack_frames: int = 0
    uplink_empty_fast: int = 0
    uplink_crc_retries: int = 0
    uplink_dup_frames: int = 0
    downlink_frames_ok: int = 0
    downlink_restarts: int = 0
    downlink_retries: int = 0
    preempt_recoveries: int = 0
    handshakes: int = 0
    uni_rx_bytes: int = 0
    uni_rx_ns: int = 0

    @property
    def uni_kbps(self) -> float:
        return ((self.uni_rx_bytes / (self.uni_rx_ns / 1e9)) / 1024.0) if self.uni_rx_ns > 0 else 0.0


class Sync2wHostEngine:
    def __init__(
        self,
        transport: GpioTransport,
        max_handshake_attempts: int = 8,
        handshake_settle_s: float = 0.030,
    ) -> None:
        self.io = transport
        self.max_handshake_attempts = max_handshake_attempts
        self.handshake_settle_s = handshake_settle_s
        self.stats = LinkStats()
        self._next_dl_seq = self._last_tx_seq = self._last_flags = self._consecutive_bad_frames = 0
        self._has_last_tx_seq = self._last_frame_ok = self.last_chunk_saw_peer = self._connected = False
        self._last_rx_ack_seq: Optional[int] = None

    def _reset_session_seq(self) -> None:
        self._next_dl_seq = self._last_tx_seq = self._last_flags = self._consecutive_bad_frames = 0
        self._has_last_tx_seq = False
        self._last_rx_ack_seq = None

    def _note_bad_uplink_frame(self) -> None:
        self._consecutive_bad_frames += 1
        if self._connected and self._consecutive_bad_frames >= MAX_CONSECUTIVE_BAD_FRAMES:
            self._connected = False
            self._consecutive_bad_frames = 0

    def _ctrl_pulse(self, high_us: int, low_gap_us: int) -> int:
        self.io.ensure_pre_ctrl_low()
        return self.io.emit_pulse_us(high_us, low_gap_us=low_gap_us)

    def _emit_nak(self, low_gap_us: int = NAK_POST_LOW_US) -> None:
        if self._ctrl_pulse(NAK_TARGET_US, low_gap_us) >= PREEMPT_RESYNC_US:
            self._recover_after_long_preempt()

    def _emit_checked_ctrl(self, target_us: int, post_low_us: int, safe_min: int, safe_max: int) -> bool:
        dt = self._ctrl_pulse(target_us, post_low_us)
        if dt >= PREEMPT_RESYNC_US:
            self._recover_after_long_preempt()
            return False
        if not (safe_min <= dt <= safe_max):
            self.stats.preempt_recoveries += 1
            self._emit_nak(NAK_POST_LOW_US)
            return False
        return True

    def _recover_after_long_preempt(self) -> None:
        self.stats.preempt_recoveries += 1
        self.io.set_clk(False)
        self.io._note_clk_level(False)
        self.io.busy_wait_until_ns(self.io.now_ns() + RESYNC_GUARD_LOW_US * 1000)
        if self._ctrl_pulse(NAK_TARGET_US, NAK_POST_LOW_US) >= PREEMPT_RESYNC_US:
            self.stats.preempt_recoveries += 1
            self.io.set_clk(False)
            self.io._note_clk_level(False)
            self.io.busy_wait_until_ns(self.io.now_ns() + RESYNC_GUARD_LOW_US * 1000)

    def _emit_uplink_ack(self, has_data: bool) -> None:
        """Advance C5 uplink frame pointer (single pulse for empty/ACK-only, dual pulse for data)."""
        if not has_data:
            self._emit_checked_ctrl(ACK_TARGET_US, ACK_POST_LOW_US, ACK_SAFE_MIN_US, ACK_SAFE_MAX_US)
            return
        self.io.ensure_pre_ctrl_low()
        t0 = self.io.now_ns()
        dt1 = self.io.emit_pulse_us(ACK_TARGET_US, low_gap_us=ACK_DATA_GAP_TARGET_US)
        if dt1 >= PREEMPT_RESYNC_US:
            self._recover_after_long_preempt(); return
        if not (ACK_SAFE_MIN_US <= dt1 <= ACK_SAFE_MAX_US):
            self.stats.preempt_recoveries += 1; self._emit_nak(NAK_POST_LOW_US); return
        t_now, t_fall1 = self.io.now_ns(), self.io._last_fall_ns
        gap_us = (max(0, t_now - t_fall1) // 1000) if t_fall1 > 0 else max(0, (t_now - t0) // 1000 - dt1)
        if not (ACK_DATA_GAP_SAFE_MIN_US <= gap_us <= ACK_DATA_GAP_SAFE_MAX_US):
            self.stats.preempt_recoveries += 1; return
        self._emit_checked_ctrl(ACK_TARGET_US, ACK_POST_LOW_US, ACK_SAFE_MIN_US, ACK_SAFE_MAX_US)

    def send_exit_to_uart(self) -> None:
        self.io.set_clk(False)
        self.io._note_clk_level(False)
        self.io.busy_wait_until_ns(self.io.now_ns() + RESYNC_GUARD_LOW_US * 1000)
        streak = 0
        prev_pre_fall: Optional[int] = None
        prev_post_fall: Optional[int] = None
        for _ in range(EXIT_PULSE_COUNT + 6):
            t_pre_rise = self.io.now_ns()
            self.io.set_clk(True)
            t_post_rise = self.io.now_ns()
            self.io._note_clk_level(True, t_post_rise)
            if streak > 0 and prev_pre_fall is not None and prev_post_fall is not None:
                if ((t_pre_rise - prev_post_fall) // 1000) < 45 or ((t_post_rise - prev_pre_fall) // 1000) > 1900:
                    streak = 0
            self.io.busy_wait_until_ns(t_post_rise + EXIT_TARGET_US * 1000)
            t_pre_fall = self.io.now_ns()
            self.io.set_clk(False)
            t_post_fall = self.io.now_ns()
            self.io._note_clk_level(False, t_post_fall)
            prev_pre_fall, prev_post_fall = t_pre_fall, t_post_fall
            streak = (streak + 1) if (((t_pre_fall - t_post_rise) // 1000) >= 3100) else 0
            self.io.busy_wait_until_ns(t_post_fall + EXIT_GAP_TARGET_US * 1000)
            if streak >= EXIT_PULSE_COUNT:
                break
        self.io.set_clk(True)
        self.io._note_clk_level(True)
        self._connected = False

    def handshake(self, reset_first: bool = True) -> bool:
        if reset_first:
            self.send_exit_to_uart()
            self.io.sleep_s(self.handshake_settle_s)
        for _ in range(self.max_handshake_attempts):
            self._reset_session_seq()
            tx_ok = any(
                self.io.bitbang_uart_tx(b"\n" + ENTER_SYNC2W_CMD, baud=115200) or (self.io.sleep_s(0.005) and False)
                for _ in range(5)
            )
            if not tx_ok:
                self.io.sleep_s(0.01); continue
            self.io.sleep_s(self.handshake_settle_s)
            self.io.set_clk(False)
            self.io._note_clk_level(False)
            self.io.busy_wait_until_ns(self.io.now_ns() + 150_000)
            if self.send_downlink_chunk(b"", max_retries=2):
                self._connected = True
                self._consecutive_bad_frames = 0
                self.stats.handshakes += 1
                return True
            self.send_exit_to_uart()
            self.io.sleep_s(self.handshake_settle_s)
        return False

    def _emit_downlink_bits(self, wire: bytes) -> Tuple[bool, bool]:
        for byte in wire:
            for shift in (7, 6, 5, 4, 3, 2, 1, 0):
                bit = (byte >> shift) & 1
                actual = self.io.emit_pulse_us(
                    DL_BIT1_TARGET_US if bit else DL_BIT0_TARGET_US, low_gap_us=DL_BIT_LOW_GAP_US
                )
                if actual >= PREEMPT_RESYNC_US:
                    self._recover_after_long_preempt(); return False, True
                lo, hi = (DL_BIT1_SAFE_MIN_US, DL_BIT1_SAFE_MAX_US) if bit else (DL_BIT0_SAFE_MIN_US, DL_BIT0_SAFE_MAX_US)
                if not (lo <= actual <= hi):
                    return False, actual >= DL_EXITED_SUSPECT_US
        return True, False

    def _clock_byte_checked(self) -> Optional[int]:
        b, dt = self.io.clock_read_byte()
        if dt >= PREEMPT_RESYNC_US:
            self._recover_after_long_preempt(); return None
        if dt >= PREEMPT_CLK_WARN_US:
            self.stats.preempt_recoveries += 1; self._emit_nak(NAK_POST_LOW_US); return None
        return b

    def _reject_uplink(self, frame_obj: Optional[UplinkFrame] = None) -> Tuple[bytes, bool, Optional[UplinkFrame]]:
        if self._connected: self.stats.uplink_crc_retries += 1
        self._note_bad_uplink_frame(); self._emit_nak(NAK_POST_LOW_US)
        return b"", False, frame_obj

    def poll_uplink(self) -> Tuple[bytes, bool, Optional[UplinkFrame]]:
        b0 = self._clock_byte_checked()
        if b0 is None:
            return b"", False, None
        if b0 == SYNC2W_EMPTY_MAGIC:
            self._consecutive_bad_frames = 0
            self.stats.uplink_empty_fast += 1
            self._emit_uplink_ack(has_data=False)
            return b"", False, UplinkFrame(magic=0, is_empty_fast=True, crc_ok=True)
        if b0 != SYNC2W_UPLINK_MAGIC:
            return self._reject_uplink()

        buf = bytearray(SYNC2W_FRAME_BYTES)
        buf[0] = b0
        for idx in range(1, 5):
            bi = self._clock_byte_checked()
            if bi is None:
                return b"", False, None
            buf[idx] = bi
        ver, plen = (buf[1] >> 4) & 0x0F, buf[4]
        if ver != SYNC2W_PROTO_VER or plen > SYNC2W_MAX_TX_PAYLOAD:
            return self._reject_uplink(UplinkFrame(b0, ver, buf[1] & 0x0F, buf[2], buf[3], crc_ok=False))

        wire_len = SYNC2W_MIN_UPLINK_BYTES + plen
        for idx in range(5, wire_len):
            bi = self._clock_byte_checked()
            if bi is None:
                return b"", False, None
            buf[idx] = bi

        frame = decode_uplink_frame(memoryview(buf)[:wire_len])
        if not frame.crc_ok:
            return self._reject_uplink(frame)

        self._consecutive_bad_frames = 0
        self._last_rx_ack_seq, self._last_flags, self._last_frame_ok = frame.rx_ack_seq, frame.flags, True
        out_bytes, has_data = b"", len(frame.payload) > 0
        if has_data:
            if self._has_last_tx_seq and frame.tx_seq == self._last_tx_seq:
                self.stats.uplink_dup_frames += 1
            else:
                self._has_last_tx_seq, self._last_tx_seq = True, frame.tx_seq
                out_bytes = frame.payload
                self.stats.uplink_data_frames += 1
                self.stats.rx_bytes += len(out_bytes)
        else:
            self.stats.uplink_ack_frames += 1
        self._emit_uplink_ack(has_data=has_data)
        return out_bytes, bool(frame.flags & FLAG_MORE_TX), frame

    def send_downlink_chunk(
        self,
        payload: bytes,
        on_uplink: Optional[Callable[[bytes], None]] = None,
        max_retries: int = 8,
    ) -> bool:
        if len(payload) > SYNC2W_MAX_DL_PAYLOAD:
            raise ValueError("chunk exceeds 64 bytes")
        dl_seq, wire = self._next_dl_seq, encode_downlink_frame(self._next_dl_seq, payload)
        self.last_chunk_saw_peer = False
        err_attempt, rx_full_waits = 0, 0

        while err_attempt < max_retries:
            enter_dt = self._ctrl_pulse(ENTER_DL_TARGET_US, ENTER_DL_POST_LOW_US)
            if enter_dt >= PREEMPT_RESYNC_US:
                self._recover_after_long_preempt(); self.stats.downlink_retries += 1; err_attempt += 1; continue
            if not (ENTER_DL_SAFE_MIN_US <= enter_dt <= ENTER_DL_SAFE_MAX_US):
                self._emit_nak(NAK_POST_LOW_US); self.stats.downlink_retries += 1; err_attempt += 1; continue

            bits_sent, left_dl, resynced_long = False, False, False
            for _ in range(12):
                pre_rec = self.stats.preempt_recoveries
                ok, exited_dl = self._emit_downlink_bits(wire)
                if ok:
                    bits_sent = True; break
                if exited_dl:
                    left_dl, resynced_long = True, (self.stats.preempt_recoveries > pre_rec); break
                self.stats.downlink_restarts += 1
                rst_dt = self._ctrl_pulse(ENTER_DL_TARGET_US, ENTER_DL_POST_LOW_US)
                if rst_dt >= PREEMPT_RESYNC_US:
                    self._recover_after_long_preempt(); left_dl = resynced_long = True; break
                if not (ENTER_DL_SAFE_MIN_US <= rst_dt <= ENTER_DL_SAFE_MAX_US):
                    left_dl = True; break

            if bits_sent:
                self._emit_checked_ctrl(COMMIT_TARGET_US, COMMIT_POST_LOW_US, COMMIT_SAFE_MIN_US, COMMIT_SAFE_MAX_US)
            elif not left_dl:
                self._emit_nak(NAK_POST_LOW_US); self.stats.downlink_retries += 1; err_attempt += 1; continue
            elif not resynced_long:
                self._emit_nak(NAK_POST_LOW_US)

            backed_off_rx_full = False
            for _ in range(3):
                rx_chunk, _, frame = self.poll_uplink()
                if rx_chunk and on_uplink is not None:
                    on_uplink(rx_chunk)
                if frame is not None and frame.crc_ok:
                    self.last_chunk_saw_peer = True
                    if not frame.is_empty_fast:
                        if frame.rx_ack_seq == dl_seq and not (frame.flags & FLAG_DL_ERR):
                            self._next_dl_seq = (dl_seq + 1) & 0xFF
                            self.stats.downlink_frames_ok += 1
                            self.stats.tx_bytes += len(payload)
                            return True
                        if (
                            (frame.flags & FLAG_RX_FULL)
                            and not (frame.flags & FLAG_DL_ERR)
                            and rx_full_waits < MAX_RX_FULL_WAITS
                        ):
                            rx_full_waits += 1
                            backed_off_rx_full = True
                            self.io.sleep_s(0.004)
                            rx_c2, _, f2 = self.poll_uplink()
                            if rx_c2 and on_uplink is not None:
                                on_uplink(rx_c2)
                            if f2 is not None and f2.crc_ok:
                                self.last_chunk_saw_peer = True
                        break
            if backed_off_rx_full:
                continue
            err_attempt += 1
            self.stats.downlink_retries += 1
            if err_attempt >= 3:
                self.io.sleep_s(0.001)
        return False

    def send_downlink_progress(
        self, data: bytes, on_uplink: Optional[Callable[[bytes], None]] = None
    ) -> Tuple[int, bool]:
        off, total = 0, len(data)
        while off < total:
            chunk = data[off : off + DL_TX_CHUNK_BYTES]
            if not self.send_downlink_chunk(chunk, on_uplink=on_uplink):
                return off, self.last_chunk_saw_peer
            off += len(chunk)
        return off, True

    def send_downlink_bytes(self, data: bytes, on_uplink: Optional[Callable[[bytes], None]] = None) -> bool:
        sent, _ = self.send_downlink_progress(data, on_uplink=on_uplink)
        return sent == len(data)


def _configure_raw_pty(fd: int) -> None:
    attrs = termios.tcgetattr(fd)
    attrs[0] = attrs[1] = attrs[3] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def _atomic_symlink(target: str, link_path: Path) -> None:
    link_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_link = link_path.parent / f".{link_path.name}.tmp.{os.getpid()}"
    try:
        tmp_link.unlink()
    except FileNotFoundError:
        pass
    os.symlink(target, tmp_link)
    os.replace(tmp_link, link_path)


class ScoutSync2wBridge:
    def __init__(
        self,
        engine: Sync2wHostEngine,
        pty_symlink: Path = Path("/run/ttySCOUT0"),
        idle_sleep_s: float = 0.002,
        stats_interval_s: float = 0.0,
        logger: Optional[logging.Logger] = None,
    ) -> None:
        self.engine, self.pty_symlink = engine, pty_symlink
        self.idle_sleep_s, self.stats_interval_s = idle_sleep_s, stats_interval_s
        self.log = logger or logging.getLogger("scout_sync2w")
        self._master_fd: Optional[int] = None
        self._slave_keepalive_fd: Optional[int] = None
        self._slave_path: Optional[str] = None
        self._stop_event = threading.Event()
        self._rx_queue, self._rx_queue_cap = bytearray(), 65536
        self._tx_pending, self._tx_pending_cap = bytearray(), 16384
        self.pty_rx_dropped: int = 0

    @property
    def slave_path(self) -> Optional[str]:
        return self._slave_path

    def open_pty(self) -> str:
        master_fd, slave_fd = pty.openpty()
        try:
            slave_name = self._resolve_slave_name(master_fd, slave_fd)
            _configure_raw_pty(slave_fd)
            _configure_raw_pty(master_fd)
            fcntl.fcntl(master_fd, fcntl.F_SETFL, fcntl.fcntl(master_fd, fcntl.F_GETFL) | os.O_NONBLOCK)
            try:
                os.chmod(slave_name, 0o660)
            except OSError:
                pass
            _atomic_symlink(slave_name, self.pty_symlink)
        except Exception:
            try:
                os.close(slave_fd)
            finally:
                os.close(master_fd)
            raise
        self._master_fd, self._slave_keepalive_fd, self._slave_path = master_fd, slave_fd, slave_name
        return slave_name

    @staticmethod
    def _resolve_slave_name(master_fd: int, slave_fd: int) -> str:
        try:
            return os.ttyname(slave_fd)
        except OSError:
            pass
        proc_fd = Path(f"/proc/self/fd/{slave_fd}")
        if proc_fd.is_symlink():
            return os.readlink(proc_fd)
        if sys.platform == "darwin":
            buf = bytearray(128)
            fcntl.ioctl(master_fd, 0x40807453, buf)
            return buf.split(b"\x00", 1)[0].decode("utf-8")
        raise OSError(errno.ENOTTY, "unable to resolve PTY slave device path")

    def close_pty(self) -> None:
        if self.pty_symlink.is_symlink():
            try:
                if os.readlink(self.pty_symlink) == self._slave_path:
                    self.pty_symlink.unlink()
            except OSError:
                pass
        for attr in ("_slave_keepalive_fd", "_master_fd"):
            fd = getattr(self, attr)
            if fd is not None:
                try:
                    os.close(fd)
                finally:
                    setattr(self, attr, None)

    def stop(self) -> None:
        self._stop_event.set()

    def _enqueue_pty_rx(self, data: bytes) -> None:
        if not data:
            return
        space = self._rx_queue_cap - len(self._rx_queue)
        if len(data) > space:
            drop = len(data) - space
            del self._rx_queue[:drop]
            self.pty_rx_dropped += drop
        self._rx_queue.extend(data)

    def _flush_pty_rx(self) -> None:
        if self._master_fd is None or not self._rx_queue:
            return
        try:
            n = os.write(self._master_fd, bytes(self._rx_queue[:4096]))
            if n > 0:
                del self._rx_queue[:n]
        except OSError as exc:
            if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                raise

    def _read_pty_tx(self, max_bytes: int = 256) -> bytes:
        if self._master_fd is None or max_bytes <= 0:
            return b""
        try:
            r, _, _ = select.select([self._master_fd], [], [], 0.0)
            return os.read(self._master_fd, max_bytes) if r else b""
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                return b""
            raise

    def step_once(self) -> bool:
        active = False
        self._flush_pty_rx()
        if not self.engine._connected:
            if not self.engine.handshake(reset_first=True):
                self.engine.io.sleep_s(0.05)
                return False

        tx_room = min(256, self._tx_pending_cap - len(self._tx_pending))
        if tx_room > 0:
            inc = self._read_pty_tx(max_bytes=tx_room)
            if inc:
                self._tx_pending.extend(inc)

        if self._tx_pending:
            active = True
            batch = bytes(self._tx_pending[:256])
            sent, saw_peer = self.engine.send_downlink_progress(batch, on_uplink=self._enqueue_pty_rx)
            if sent > 0:
                del self._tx_pending[:sent]
            self._flush_pty_rx()
            if sent < len(batch) and not saw_peer:
                self.engine._connected = False
                if not self.engine.handshake(reset_first=True):
                    return False
                rem = bytes(self._tx_pending[:256])
                sent2, saw_peer2 = self.engine.send_downlink_progress(rem, on_uplink=self._enqueue_pty_rx)
                if sent2 > 0:
                    del self._tx_pending[:sent2]
                self._flush_pty_rx()
                if sent2 < len(rem) and not saw_peer2:
                    self.engine._connected = False
                    return False

        burst_t0_ns = burst_t1_ns = burst_frames = burst_bytes = 0
        for _ in range(BURST_MAX_FRAMES):
            t_pre = self.engine.io.now_ns()
            rx_chunk, more, _ = self.engine.poll_uplink()
            if rx_chunk:
                active = True
                if burst_frames == 0:
                    burst_t0_ns = t_pre
                burst_frames += 1
                burst_bytes += len(rx_chunk)
                burst_t1_ns = self.engine.io.now_ns()
                self._enqueue_pty_rx(rx_chunk)
                self._flush_pty_rx()
            if not more or not self.engine._connected or self._stop_event.is_set():
                break
        if burst_frames >= 6 and burst_bytes >= 300 and burst_t1_ns > burst_t0_ns:
            self.engine.stats.uni_rx_bytes += burst_bytes
            self.engine.stats.uni_rx_ns += burst_t1_ns - burst_t0_ns
        return active

    def _log_stats(self, last_rx_bytes: int, dt: float) -> None:
        st = self.engine.stats
        rate = max(0.0, (st.rx_bytes - last_rx_bytes) / max(0.001, dt))
        self.log.info(
            "stats rx=%dB (%.1f B/s) tx=%dB frames=%d empty=%d "
            "crc_retry=%d dl_ok=%d dl_rst=%d preempt=%d handshakes=%d pty_drop=%d uni_kbps=%.2f",
            st.rx_bytes, rate, st.tx_bytes, st.uplink_data_frames, st.uplink_empty_fast,
            st.uplink_crc_retries, st.downlink_frames_ok, st.downlink_restarts,
            st.preempt_recoveries, st.handshakes, self.pty_rx_dropped, st.uni_kbps,
        )

    def run(self, ready_event: Optional[threading.Event] = None) -> int:
        self.engine.io.setup_pins()
        try:
            if not self.engine.handshake(reset_first=True):
                self.log.error("SYNC-2W handshake with ESP32-C5 failed")
                return 2
            slave_name = self.open_pty()
            self.log.info("SYNC-2W bridge ready: %s -> %s (backend=python-mmap v3)", self.pty_symlink, slave_name)
            if ready_event is not None:
                ready_event.set()
            last_stats_t, last_rx_bytes, idle_streak = time.monotonic(), 0, 0
            while not self._stop_event.is_set():
                if self.step_once():
                    idle_streak = 0
                else:
                    idle_streak += 1
                    wait_s = max(self.idle_sleep_s, 0.020 if idle_streak >= 6 else (0.006 if idle_streak >= 2 else 0.0))
                    if self._master_fd is not None and wait_s > 0.0:
                        try:
                            select.select([self._master_fd], [], [], wait_s)
                        except OSError:
                            self.engine.io.sleep_s(wait_s)
                    else:
                        self.engine.io.sleep_s(wait_s)
                if self.stats_interval_s > 0.0 and (time.monotonic() - last_stats_t) >= self.stats_interval_s:
                    now = time.monotonic()
                    self._log_stats(last_rx_bytes, now - last_stats_t)
                    last_rx_bytes, last_stats_t = self.engine.stats.rx_bytes, now
            self._log_stats(last_rx_bytes, time.monotonic() - last_stats_t)
            return 0
        finally:
            try:
                self.engine.send_exit_to_uart()
            except Exception:
                pass
            self.close_pty()
            self.engine.io.release_pins()


def _find_c_binary() -> Optional[Path]:
    cand = Path(__file__).resolve().parent / "sync2w_fast"
    return cand if (cand.is_file() and os.access(cand, os.X_OK)) else None


def _apply_linux_tuning_py(cpu: Optional[int], rt_prio: int, log: logging.Logger) -> None:
    got_rt = False
    if rt_prio > 0 and hasattr(os, "sched_setscheduler") and hasattr(os, "SCHED_FIFO"):
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(rt_prio)); got_rt = True
        except OSError as exc:
            log.warning("SCHED_FIFO prio=%d unavailable (%s), keeping SCHED_OTHER", rt_prio, exc)
    if hasattr(os, "sched_setaffinity") and ((cpu is not None and cpu >= 0) or (cpu is None and got_rt)):
        try:
            os.sched_setaffinity(0, {cpu if (cpu is not None and cpu >= 0) else max(0, (os.cpu_count() or 1) - 1)})
        except OSError:
            pass


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="SYNC-2W v3 /run/ttySCOUT0 POSIX PTY bridge for CardputerZero")
    p.add_argument("--backend", choices=("auto", "python", "c"), default="auto")
    p.add_argument("--pty", default="/run/ttySCOUT0")
    p.add_argument("--clk-pin", type=int, default=DEFAULT_CLK_PIN)
    p.add_argument("--miso-pin", type=int, default=DEFAULT_MISO_PIN)
    p.add_argument("--gpiomem", default="/dev/gpiomem")
    p.add_argument("--half-period-ns", type=int, default=500)
    p.add_argument("--clk-half-nops", type=int, default=1)
    p.add_argument("--idle-sleep-ms", type=float, default=2.0)
    p.add_argument("--cpu", type=int, default=None)
    p.add_argument("--rt", action="store_true")
    p.add_argument("--rt-prio", type=int, default=0)
    p.add_argument("--unload-rfu", action="store_true")
    p.add_argument("--enforce-ext-usb-zero", action="store_true")
    p.add_argument("--allow-gnss-pins", action="store_true")
    p.add_argument("--stats-interval", type=float, default=10.0)
    p.add_argument("--check-only", action="store_true")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    log = logging.getLogger("scout_sync2w")
    eff_rt = args.rt_prio if args.rt_prio != 0 else (50 if args.rt else 0)
    if (
        not (math.isfinite(args.idle_sleep_ms) and 0.0 <= args.idle_sleep_ms <= 100.0)
        or not (math.isfinite(args.stats_interval) and 0.0 <= args.stats_interval <= 3600.0)
        or not (150 <= args.half_period_ns <= 20000)
        or not (0 <= eff_rt <= 99)
        or (args.cpu is not None and not (-1 <= args.cpu <= 255))
    ):
        log.error("Invalid timing/CPU/RT CLI range"); return 2
    try:
        rep = enforce_hardware_guards(
            args.clk_pin, args.miso_pin, args.unload_rfu, args.enforce_ext_usb_zero, args.allow_gnss_pins
        )
    except GuardError as exc:
        log.error("%s", exc); return 1
    for w in rep.warnings:
        log.warning("%s", w)
    if args.check_only:
        log.info("Pre-flight guards PASS (clk=BCM%d miso=BCM%d BCM23=INPUT-protected)", args.clk_pin, args.miso_pin)
        return 0

    c_bin = _find_c_binary()
    if args.backend == "c" or (args.backend == "auto" and c_bin is not None):
        if c_bin is None:
            log.error("sync2w_fast binary not built in %s", Path(__file__).resolve().parent); return 1
        idle_us = 0 if args.idle_sleep_ms <= 0 else max(100, int(round(args.idle_sleep_ms * 1000.0)))
        cmd = [
            str(c_bin), "--pty", args.pty, "--clk-pin", str(args.clk_pin), "--miso-pin", str(args.miso_pin),
            "--gpiomem", args.gpiomem, "--half-period-ns", str(args.half_period_ns),
            "--idle-sleep-us", str(idle_us), "--stats-interval", str(max(0, int(round(args.stats_interval)))),
        ]
        if args.cpu is not None:
            cmd.extend(["--cpu", str(args.cpu)])
        if eff_rt > 0:
            cmd.extend(["--rt-prio", str(eff_rt)])
        for flg, en in (("--unload-rfu", args.unload_rfu), ("--enforce-ext-usb-zero", args.enforce_ext_usb_zero), ("--allow-gnss-pins", args.allow_gnss_pins)):
            if en:
                cmd.append(flg)
        os.execv(str(c_bin), cmd)

    _apply_linux_tuning_py(args.cpu, eff_rt, log)
    bridge = ScoutSync2wBridge(
        Sync2wHostEngine(GpioMemTransport(args.clk_pin, args.miso_pin, args.gpiomem, args.clk_half_nops)),
        Path(args.pty), max(0.0002, args.idle_sleep_ms / 1000.0), max(0.0, args.stats_interval), log,
    )
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda _s, _f: bridge.stop())
    return bridge.run()


if __name__ == "__main__":
    sys.exit(main())
