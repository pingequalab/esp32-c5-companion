#!/usr/bin/env python3
"""Binary & partition-table verification gate for ESP32-C5 Companion (huge_app).

Driven directly from declarative single source of truth: boards/version.json & boards/*.json.
"""

from __future__ import annotations

import collections
import hashlib
import json
import pathlib
import struct
import sys
import zlib
from typing import Any

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import gen_boards  # noqa: E402

HUGE_APP0_OFFSET = 0x10000
HUGE_APP0_SIZE = 0x300000  # 3,145,728 bytes (arduino-esp32 huge_app.csv)
HUGE_SPIFFS_OFFSET = 0x310000
EXPECTED_ROLE_OFFSETS: dict[str, int] = {
    "bootloader": 0x2000,
    "partitions": 0x8000,
    "otadata": 0xE000,
    "app": HUGE_APP0_OFFSET,
    "merged_factory": 0x0,
}

REPO_ROOT = SCRIPT_DIR.parent
DIST_ROOT = REPO_ROOT / "build" / "dist"
BUILD_OBJ_ROOT = REPO_ROOT / "build" / "obj"

CALLER_SAVED_REGS = (1, 5, 6, 7, 10, 11, 12, 13, 14, 15, 16, 17, 28, 29, 30, 31)


def _sign_ext(val: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    return (val & (sign - 1)) - (val & sign)


def audit_rv32imc_elf_iram_callgraph(elf_path: pathlib.Path) -> tuple[bool, str]:
    """Pure-Python RV32IMC static call-graph & Flash dereference auditor for SYNC-2W GPIO ISR.

    Recursively decodes 32-bit RV32IM and 16-bit RVC instructions starting from:
      - gpio_intr_service
      - Esp32C5Hal::onSync2wClkEdgeIsr
      - systimer_ticks_to_us
    Enforces zero tolerance on:
      1. Any reachable instruction target outside .iram0.text / mask ROM (0x40000000..0x40060000)
      2. Any .flash.text / .flash.rodata memory load/store dereference or Flash pointer setup
      3. Any unknown indirect jump/call (c.jr / c.jalr / jalr) outside the two audited ESP-IDF
         kernel dispatchers whose concrete targets are already anchored in the root set.
    """
    if not elf_path.is_file():
        return False, f"missing ELF file {elf_path}"
    data = elf_path.read_bytes()
    if len(data) < 52 or data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        return False, "invalid ELF32 little-endian header"

    (
        _e_type,
        e_machine,
        _e_version,
        _e_entry,
        _e_phoff,
        e_shoff,
        _e_flags,
        _e_ehsize,
        _e_phentsize,
        _e_phnum,
        e_shentsize,
        e_shnum,
        e_shstrndx,
    ) = struct.unpack_from("<HHIIIIIHHHHHH", data, 16)
    if e_machine != 243:
        return False, f"unexpected ELF e_machine={e_machine} (want 243 EM_RISCV)"
    if e_shnum == 0 or e_shstrndx >= e_shnum:
        return False, "missing ELF section header table"

    raw_secs = [
        struct.unpack_from("<10I", data, e_shoff + i * e_shentsize)
        for i in range(e_shnum)
    ]
    shstr_off, shstr_sz = raw_secs[e_shstrndx][4], raw_secs[e_shstrndx][5]
    shstr = data[shstr_off : shstr_off + shstr_sz]

    def get_cstr(blob: bytes, off: int) -> str:
        end = blob.find(b"\x00", off)
        if end < 0:
            return ""
        return blob[off:end].decode("utf-8", errors="replace")

    sec_info: list[tuple[str, int, int, int, int, int]] = []
    for sh in raw_secs:
        sec_info.append((get_cstr(shstr, sh[0]), sh[1], sh[2], sh[3], sh[4], sh[5]))

    def classify_addr(vaddr: int) -> tuple[str, bool, bool]:
        # Returns (section_name, is_exec_iram_or_rom, is_flash_xip)
        if 0x40000000 <= vaddr < 0x40060000:
            return "ROM", True, False
        matched_sec = ""
        for sname, _stype, sflags, saddr, _soff, ssize in sec_info:
            if (sflags & 0x2) and sname != ".flash_rodata_dummy" and saddr <= vaddr < saddr + ssize:
                matched_sec = sname
                is_iram_exec = sname.startswith(".iram0.") and bool(sflags & 0x4)
                is_flash = (
                    sname.startswith(".flash.")
                    or sname == ".eh_frame"
                    or (0x42000000 <= vaddr < 0x44000000)
                )
                return sname, is_iram_exec, is_flash
        if 0x42000000 <= vaddr < 0x44000000:
            return matched_sec or "FLASH_XIP", False, True
        return matched_sec or "OTHER", False, False

    def read_code(vaddr: int, length: int) -> bytes | None:
        for _sname, stype, sflags, saddr, soff, ssize in sec_info:
            if (sflags & 0x2) and stype == 1 and saddr <= vaddr and vaddr + length <= saddr + ssize:
                off = soff + (vaddr - saddr)
                return data[off : off + length]
        return None

    func_syms: list[tuple[int, int, str, str]] = []
    syms_by_addr: dict[int, str] = {}
    gp_addr: int | None = None
    root_gpio_service: int | None = None
    root_sync2w_isr: int | None = None
    root_systimer_us: int | None = None

    for sh in raw_secs:
        if sh[1] != 2:  # SHT_SYMTAB
            continue
        sym_off, sym_sz, str_idx, entsz = sh[4], sh[5], sh[6], sh[9] or 16
        strtab = data[raw_secs[str_idx][4] : raw_secs[str_idx][4] + raw_secs[str_idx][5]]
        for off in range(sym_off, sym_off + sym_sz, entsz):
            st_name, st_value, st_size, st_info, _st_other, st_shndx = struct.unpack_from(
                "<IIIBBH", data, off
            )
            sname = get_cstr(strtab, st_name)
            if not sname:
                continue
            if sname == "__global_pointer$":
                gp_addr = st_value
            stype = st_info & 0xF
            if st_value != 0:
                if st_value not in syms_by_addr or stype == 2:
                    syms_by_addr[st_value] = sname
                if stype == 2 and st_shndx < len(sec_info):
                    sec_name = sec_info[st_shndx][0]
                    func_syms.append((st_value & ~1, st_size, sname, sec_name))
                    if sname == "gpio_intr_service":
                        root_gpio_service = st_value & ~1
                    elif "Esp32C5Hal" in sname and "onSync2wClkEdgeIsr" in sname:
                        root_sync2w_isr = st_value & ~1
                    elif sname == "systimer_ticks_to_us":
                        root_systimer_us = st_value & ~1

    missing_roots = [
        rname
        for rname, rval in (
            ("gpio_intr_service", root_gpio_service),
            ("Esp32C5Hal::onSync2wClkEdgeIsr", root_sync2w_isr),
            ("systimer_ticks_to_us", root_systimer_us),
        )
        if rval is None
    ]
    if missing_roots:
        return False, f"missing required ISR audit root symbol(s): {', '.join(missing_roots)}"

    func_syms.sort(key=lambda x: (x[0], -x[1]))

    def resolve_func(vaddr: int) -> tuple[int, int, str, str] | None:
        cand_idx = -1
        for idx, (faddr, _fsz, _fname, _fsec) in enumerate(func_syms):
            if faddr <= vaddr:
                cand_idx = idx
            else:
                break
        if cand_idx < 0:
            return None
        faddr, fsz, fname, fsec = func_syms[cand_idx]
        if fsz > 0:
            if vaddr < faddr + fsz:
                return (faddr, fsz, fname, fsec)
            return None
        if vaddr == faddr:
            for naddr, _nsz, _nname, nsec in func_syms[cand_idx + 1 :]:
                if naddr > faddr and nsec == fsec:
                    return (faddr, naddr - faddr, fname, fsec)
        return None

    assert root_gpio_service is not None
    assert root_sync2w_isr is not None
    assert root_systimer_us is not None
    queue: collections.deque[tuple[int, str]] = collections.deque(
        [
            (root_gpio_service, "root:gpio_intr_service"),
            (root_sync2w_isr, "root:onSync2wClkEdgeIsr"),
            (root_systimer_us, "root:systimer_ticks_to_us"),
        ]
    )
    visited_funcs: set[int] = set()
    visited_rom: set[int] = set()
    violations: list[str] = []
    audited_insns = 0

    def invalidate_caller_saved(regs: dict[int, int]) -> None:
        for r in CALLER_SAVED_REGS:
            regs.pop(r, None)

    def reset_regs() -> dict[int, int]:
        base = {0: 0}
        if gp_addr is not None:
            base[3] = gp_addr
        return base

    def check_target_edge(tgt: int, caller_desc: str, finfo: tuple[int, int, str, str]) -> None:
        faddr, fsz, _fname, _fsec = finfo
        tsec, is_ok_exec, is_flash = classify_addr(tgt)
        if is_flash or not is_ok_exec:
            tsym = syms_by_addr.get(tgt, hex(tgt))
            violations.append(f"{caller_desc} -> {tsym}@{hex(tgt)} [{tsec}] (non-IRAM code target)")
            return
        if not (faddr <= tgt < faddr + fsz):
            queue.append((tgt, caller_desc))

    def check_mem_deref(maddr: int, op_desc: str, caller_desc: str) -> None:
        msec, _is_exec, is_flash = classify_addr(maddr)
        if is_flash:
            msym = syms_by_addr.get(maddr, hex(maddr))
            violations.append(f"{caller_desc}: {op_desc} dereferences Flash {msym}@{hex(maddr)} [{msec}]")

    def check_ptr_materialize(maddr: int, fname: str, caller_desc: str) -> None:
        msec, _is_exec, is_flash = classify_addr(maddr)
        # Also catch %hi20 LUI/AUIPC targeting the page immediately below 0x42000000
        # (used when %lo12 sign-extends negative for an address near 0x42000000..0x420007ff)
        if not is_flash and not (0x41FFF000 <= maddr < 0x44000000):
            return
        # ESP-IDF FreeRTOS vPortExitCritical materializes __FILE__/__func__/expr literals ONLY on
        # its fatal uxCriticalNesting==0 panic path into __assert_func (which checks
        # spi_flash_cache_enabled() before dereferencing). All user & non-assert ISR functions
        # have strict 0 tolerance even on materializing a Flash pointer via LUI/AUIPC (+ ADDI).
        if fname == "vPortExitCritical":
            return
        msym = syms_by_addr.get(maddr, hex(maddr))
        violations.append(
            f"{caller_desc}: materializes Flash address {msym}@{hex(maddr)} [{msec or 'FLASH_HI20'}]"
        )

    while queue:
        target_addr, via = queue.popleft()
        tsec, is_ok_exec, is_flash = classify_addr(target_addr)
        if is_flash or not is_ok_exec:
            tsym = syms_by_addr.get(target_addr, hex(target_addr))
            violations.append(f"{via} -> {tsym}@{hex(target_addr)} [{tsec}]")
            continue
        if tsec == "ROM":
            visited_rom.add(target_addr)
            continue

        finfo = resolve_func(target_addr)
        if finfo is None:
            violations.append(f"{via} -> unresolved IRAM symbol @{hex(target_addr)} [{tsec}]")
            continue
        faddr, fsz, fname, fsec = finfo
        if faddr in visited_funcs:
            continue
        visited_funcs.add(faddr)

        if not fsec.startswith(".iram0."):
            violations.append(f"{fname}@{hex(faddr)} placed in [{fsec}] instead of .iram0.text")
            continue
        code = read_code(faddr, fsz)
        if code is None:
            violations.append(f"{fname}@{hex(faddr)} unreadable section bytes")
            continue

        regs = reset_regs()
        after_uncond = False
        branch_snapshots: dict[int, dict[int, int]] = {}
        known_kernel_indirect = 0
        off = 0

        def propagate_local_branch(tgt_pc: int, cur_regs: dict[int, int]) -> None:
            if faddr <= tgt_pc < faddr + fsz:
                snap = branch_snapshots.get(tgt_pc)
                if snap is None:
                    branch_snapshots[tgt_pc] = dict(cur_regs)
                else:
                    for rk, rv in cur_regs.items():
                        if rk not in snap:
                            snap[rk] = rv

        while off < fsz:
            pc = faddr + off
            if pc in branch_snapshots:
                snap = branch_snapshots[pc]
                if after_uncond:
                    regs = dict(snap)
                else:
                    for rk, rv in snap.items():
                        if rk not in regs:
                            regs[rk] = rv
            after_uncond = False
            loc = f"{fname}+{hex(pc - faddr)}({hex(pc)})"
            h0 = struct.unpack_from("<H", code, off)[0]
            audited_insns += 1

            if (h0 & 0x3) != 0x3:
                # 16-bit RVC instruction
                op = h0 & 0x3
                funct3 = (h0 >> 13) & 0x7
                if op == 0:
                    if funct3 == 0:  # C.ADDI4SPN
                        rd_p = 8 + ((h0 >> 2) & 0x7)
                        regs.pop(rd_p, None)
                    elif funct3 == 2:  # C.LW
                        rd_p = 8 + ((h0 >> 2) & 0x7)
                        rs1_p = 8 + ((h0 >> 7) & 0x7)
                        uimm = (
                            (((h0 >> 6) & 1) << 2)
                            | (((h0 >> 10) & 7) << 3)
                            | (((h0 >> 5) & 1) << 6)
                        )
                        if rs1_p in regs:
                            check_mem_deref((regs[rs1_p] + uimm) & 0xFFFFFFFF, "c.lw", loc)
                        regs.pop(rd_p, None)
                    elif funct3 == 6:  # C.SW
                        rs1_p = 8 + ((h0 >> 7) & 0x7)
                        uimm = (
                            (((h0 >> 6) & 1) << 2)
                            | (((h0 >> 10) & 7) << 3)
                            | (((h0 >> 5) & 1) << 6)
                        )
                        if rs1_p in regs:
                            check_mem_deref((regs[rs1_p] + uimm) & 0xFFFFFFFF, "c.sw", loc)
                elif op == 1:
                    if funct3 == 0:  # C.ADDI / C.NOP
                        rd = (h0 >> 7) & 0x1F
                        imm = _sign_ext((((h0 >> 12) & 1) << 5) | ((h0 >> 2) & 0x1F), 6)
                        if rd not in (0, 3):
                            if rd in regs:
                                val = (regs[rd] + imm) & 0xFFFFFFFF
                                check_ptr_materialize(val, fname, loc)
                                regs[rd] = val
                            else:
                                regs.pop(rd, None)
                    elif funct3 in (1, 5):  # C.JAL (1), C.J (5)
                        imm = _sign_ext(
                            (((h0 >> 12) & 1) << 11)
                            | (((h0 >> 11) & 1) << 4)
                            | (((h0 >> 9) & 3) << 8)
                            | (((h0 >> 8) & 1) << 10)
                            | (((h0 >> 7) & 1) << 6)
                            | (((h0 >> 6) & 1) << 7)
                            | (((h0 >> 3) & 7) << 1)
                            | (((h0 >> 2) & 1) << 5),
                            12,
                        )
                        tgt = (pc + imm) & 0xFFFFFFFF
                        check_target_edge(tgt, loc, finfo)
                        if funct3 == 1:
                            invalidate_caller_saved(regs)
                        else:
                            propagate_local_branch(tgt, regs)
                            regs = reset_regs()
                            after_uncond = True
                    elif funct3 == 2:  # C.LI
                        rd = (h0 >> 7) & 0x1F
                        imm = _sign_ext((((h0 >> 12) & 1) << 5) | ((h0 >> 2) & 0x1F), 6)
                        if rd not in (0, 3):
                            regs[rd] = imm & 0xFFFFFFFF
                    elif funct3 == 3:  # C.LUI / C.ADDI16SP
                        rd = (h0 >> 7) & 0x1F
                        if rd not in (0, 2, 3):
                            imm = _sign_ext(
                                (((h0 >> 12) & 1) << 17) | (((h0 >> 2) & 0x1F) << 12), 18
                            )
                            val = imm & 0xFFFFFFFF
                            check_ptr_materialize(val, fname, loc)
                            regs[rd] = val
                    elif funct3 == 4:  # C.SRLI / C.SRAI / C.ANDI / C.SUB / C.XOR / C.OR / C.AND
                        rd_p = 8 + ((h0 >> 7) & 0x7)
                        regs.pop(rd_p, None)
                    elif funct3 in (6, 7):  # C.BEQZ / C.BNEZ
                        imm = _sign_ext(
                            (((h0 >> 12) & 1) << 8)
                            | (((h0 >> 10) & 3) << 3)
                            | (((h0 >> 5) & 3) << 6)
                            | (((h0 >> 3) & 3) << 1)
                            | (((h0 >> 2) & 1) << 5),
                            9,
                        )
                        tgt = (pc + imm) & 0xFFFFFFFF
                        check_target_edge(tgt, loc, finfo)
                        propagate_local_branch(tgt, regs)
                elif op == 2:
                    if funct3 in (0, 2):  # C.SLLI / C.LWSP
                        rd = (h0 >> 7) & 0x1F
                        if rd not in (0, 3):
                            regs.pop(rd, None)
                    elif funct3 == 4:
                        bit12 = (h0 >> 12) & 1
                        rs1 = (h0 >> 7) & 0x1F
                        rs2 = (h0 >> 2) & 0x1F
                        if rs2 == 0 and rs1 != 0:
                            if bit12 == 0 and rs1 == 1:
                                regs = reset_regs()  # c.jr ra (ret)
                                after_uncond = True
                            elif rs1 in regs:
                                tgt = regs[rs1] & ~1 & 0xFFFFFFFF
                                check_target_edge(tgt, loc, finfo)
                                if bit12 == 1:
                                    invalidate_caller_saved(regs)
                                else:
                                    propagate_local_branch(tgt, regs)
                                    regs = reset_regs()
                                    after_uncond = True
                            else:
                                mnem = "c.jalr" if bit12 else "c.jr"
                                if (
                                    fname in ("gpio_intr_service", "esp_timer_impl_get_time", "esp_timer_get_time")
                                    and known_kernel_indirect == 0
                                ):
                                    known_kernel_indirect += 1
                                else:
                                    violations.append(f"{loc}: unknown indirect {mnem} x{rs1}")
                                if bit12 == 1:
                                    invalidate_caller_saved(regs)
                                else:
                                    regs = reset_regs()
                                    after_uncond = True
                        elif rs2 != 0 and rs1 != 0:
                            if bit12 == 0:  # C.MV rd, rs2
                                if rs1 != 3:
                                    if rs2 in regs:
                                        regs[rs1] = regs[rs2]
                                    else:
                                        regs.pop(rs1, None)
                            else:  # C.ADD rd, rs2
                                if rs1 in regs:
                                    check_ptr_materialize(regs[rs1], fname, loc)
                                if rs2 in regs:
                                    check_ptr_materialize(regs[rs2], fname, loc)
                                if rs1 != 3:
                                    regs.pop(rs1, None)
                off += 2
            else:
                # 32-bit RV32IM instruction
                if off + 4 > fsz:
                    violations.append(f"{loc}: truncated 32-bit instruction at function boundary")
                    break
                w = struct.unpack_from("<I", code, off)[0]
                opcode = w & 0x7F
                rd = (w >> 7) & 0x1F
                funct3 = (w >> 12) & 0x7
                rs1 = (w >> 15) & 0x1F
                rs2 = (w >> 20) & 0x1F

                if opcode == 0x37:  # LUI
                    val = w & 0xFFFFF000
                    check_ptr_materialize(val, fname, loc)
                    if rd not in (0, 3):
                        regs[rd] = val
                elif opcode == 0x17:  # AUIPC
                    val = (pc + _sign_ext(w & 0xFFFFF000, 32)) & 0xFFFFFFFF
                    check_ptr_materialize(val, fname, loc)
                    if rd not in (0, 3):
                        regs[rd] = val
                elif opcode == 0x6F:  # JAL
                    imm = _sign_ext(
                        (((w >> 31) & 1) << 20)
                        | (((w >> 21) & 0x3FF) << 1)
                        | (((w >> 20) & 1) << 11)
                        | (((w >> 12) & 0xFF) << 12),
                        21,
                    )
                    tgt = (pc + imm) & 0xFFFFFFFF
                    check_target_edge(tgt, loc, finfo)
                    if rd == 1:
                        invalidate_caller_saved(regs)
                    elif rd == 0:
                        propagate_local_branch(tgt, regs)
                        regs = reset_regs()
                        after_uncond = True
                    elif rd != 3:
                        regs.pop(rd, None)
                elif opcode == 0x67:  # JALR
                    imm = _sign_ext((w >> 20) & 0xFFF, 12)
                    if rd == 0 and rs1 == 1 and imm == 0:
                        regs = reset_regs()  # ret
                        after_uncond = True
                    elif rs1 in regs:
                        tgt = (regs[rs1] + imm) & ~1 & 0xFFFFFFFF
                        check_target_edge(tgt, loc, finfo)
                        if rd == 1:
                            invalidate_caller_saved(regs)
                        elif rd == 0:
                            propagate_local_branch(tgt, regs)
                            regs = reset_regs()
                            after_uncond = True
                        elif rd != 3:
                            regs.pop(rd, None)
                    else:
                        if (
                            fname in ("gpio_intr_service", "esp_timer_impl_get_time", "esp_timer_get_time")
                            and known_kernel_indirect == 0
                        ):
                            known_kernel_indirect += 1
                        else:
                            violations.append(f"{loc}: unknown indirect jalr x{rd}, {imm}(x{rs1})")
                        if rd == 1:
                            invalidate_caller_saved(regs)
                        elif rd == 0:
                            regs = reset_regs()
                            after_uncond = True
                        elif rd != 3:
                            regs.pop(rd, None)
                elif opcode == 0x63:  # BRANCH
                    imm = _sign_ext(
                        (((w >> 31) & 1) << 12)
                        | (((w >> 25) & 0x3F) << 5)
                        | (((w >> 8) & 0xF) << 1)
                        | (((w >> 7) & 1) << 11),
                        13,
                    )
                    tgt = (pc + imm) & 0xFFFFFFFF
                    check_target_edge(tgt, loc, finfo)
                    propagate_local_branch(tgt, regs)
                elif opcode == 0x03:  # LOAD
                    imm = _sign_ext((w >> 20) & 0xFFF, 12)
                    if rs1 in regs:
                        check_mem_deref((regs[rs1] + imm) & 0xFFFFFFFF, "load", loc)
                    if rd not in (0, 3):
                        regs.pop(rd, None)
                elif opcode == 0x23:  # STORE
                    imm = _sign_ext((((w >> 25) & 0x7F) << 5) | ((w >> 7) & 0x1F), 12)
                    if rs1 in regs:
                        check_mem_deref((regs[rs1] + imm) & 0xFFFFFFFF, "store", loc)
                elif opcode == 0x13:  # OP-IMM
                    imm = _sign_ext((w >> 20) & 0xFFF, 12)
                    if funct3 == 0:  # ADDI
                        if rs1 == 0:
                            if rd not in (0, 3):
                                regs[rd] = imm & 0xFFFFFFFF
                        elif rs1 in regs:
                            val = (regs[rs1] + imm) & 0xFFFFFFFF
                            check_ptr_materialize(val, fname, loc)
                            if rd not in (0, 3):
                                regs[rd] = val
                        elif rd not in (0, 3):
                            regs.pop(rd, None)
                    elif rd not in (0, 3):
                        regs.pop(rd, None)
                elif opcode == 0x33:  # OP (detect indexed Flash table base in ADD)
                    if rs1 in regs:
                        check_ptr_materialize(regs[rs1], fname, loc)
                    if rs2 in regs:
                        check_ptr_materialize(regs[rs2], fname, loc)
                    if rd not in (0, 3):
                        regs.pop(rd, None)
                else:
                    if rd not in (0, 3):
                        regs.pop(rd, None)
                off += 4

    if violations:
        return False, "; ".join(violations[:6])
    return (
        True,
        f"iram_funcs={len(visited_funcs)} rom_funcs={len(visited_rom)} insns={audited_insns}",
    )


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def parse_partition_table(pt_bytes: bytes) -> dict[str, dict[str, int]]:
    out: dict[str, dict[str, int]] = {}
    for off in range(0, len(pt_bytes) - 31, 32):
        magic, ptype, subtype, offset, size, raw_name, flags = struct.unpack_from(
            "<HBBII16sI", pt_bytes, off
        )
        if magic == 0xFFFF:
            break
        if magic == 0x50AA:
            name = raw_name.split(b"\x00", 1)[0].decode("ascii", errors="replace")
            out[name] = {
                "type": ptype,
                "subtype": subtype,
                "offset": offset,
                "size": size,
                "flags": flags,
            }
    return out


def verify_esp_image_checksum_and_sha256(
    img: bytes, *, min_len: int = 0x120, require_sha256: bool = True
) -> tuple[bool, str]:
    if len(img) < min_len or img[0] != 0xE9:
        return False, "invalid ESP32 image header"
    seg_count = img[1]
    hash_appended = img[23]
    if require_sha256 and hash_appended != 1:
        return False, f"required appended SHA-256 disabled (hash_appended={hash_appended})"
    pos = 24
    xor_sum = 0xEF
    for _ in range(seg_count):
        if pos + 8 > len(img):
            return False, "truncated segment header"
        _addr, seg_len = struct.unpack_from("<II", img, pos)
        pos += 8
        if pos + seg_len > len(img):
            return False, "truncated segment body"
        for b in img[pos : pos + seg_len]:
            xor_sum ^= b
        pos += seg_len
    checksum_off = ((pos + 16) // 16) * 16 - 1
    expected_len = checksum_off + 1 + (32 if hash_appended == 1 else 0)
    if expected_len != len(img):
        return False, f"image len {len(img)} != expected {expected_len}"
    if img[checksum_off] != xor_sum:
        return False, f"xor mismatch got 0x{img[checksum_off]:02x} want 0x{xor_sum:02x}"
    if hash_appended == 1:
        want = hashlib.sha256(img[: checksum_off + 1]).digest()
        got = img[checksum_off + 1 : checksum_off + 33]
        if got != want:
            return False, "appended SHA-256 digest mismatch"
    return True, f"xor=0x{xor_sum:02x} sha256_ok={hash_appended == 1}"


def verify_otadata_bin(otadata: bytes) -> tuple[bool, str]:
    if len(otadata) != 0x2000:
        return False, f"otadata len {len(otadata)} != 8192"
    seq0 = struct.unpack_from("<I", otadata, 0)[0]
    crc0 = struct.unpack_from("<I", otadata, 28)[0]
    # ESP-IDF esp_rom_crc32_le(UINT32_MAX, &ota_seq, 4) equals zlib.crc32(seq, 0xFFFFFFFF)
    expected_crc0 = zlib.crc32(otadata[0:4], 0xFFFFFFFF) & 0xFFFFFFFF
    if seq0 != 1:
        return False, f"unexpected slot0 ota_seq={seq0}"
    if otadata[4:28] != b"\xFF" * 24:
        return False, "unexpected slot0 ota_label/ota_state bytes"
    if crc0 != expected_crc0:
        return False, f"slot0 crc mismatch got 0x{crc0:08x} want 0x{expected_crc0:08x}"
    if otadata[32:0x1000] != b"\xFF" * (0x1000 - 32):
        return False, "non-0xFF padding in slot0"
    if otadata[0x1000:0x1004] != b"\x00\x00\x00\x00" or otadata[0x1004:0x2000] != b"\xFF" * (0x1000 - 4):
        return False, "unexpected slot1 bytes in boot_app0.bin"
    return True, f"seq0={seq0} crc0=0x{crc0:08x}"


def parse_esp_app_desc(app: bytes) -> tuple[bool, str, str]:
    app_desc_off = 0x20
    if len(app) < app_desc_off + 80:
        return False, "", ""
    magic = struct.unpack_from("<I", app, app_desc_off)[0]
    if magic != 0xABCD5432:
        return False, "", ""
    ver = app[app_desc_off + 16 : app_desc_off + 48].split(b"\x00", 1)[0].decode("ascii", errors="replace")
    proj = app[app_desc_off + 48 : app_desc_off + 80].split(b"\x00", 1)[0].decode("ascii", errors="replace")
    return True, ver, proj


class Gate:
    def __init__(self) -> None:
        self.passed = 0
        self.failures: list[str] = []

    def check(self, cond: bool, name: str, detail: str = "") -> None:
        if cond:
            self.passed += 1
        else:
            self.failures.append(f"[FAIL] {name}" + (f" ({detail})" if detail else ""))


def verify_target(gate: Gate, board: dict[str, Any]) -> None:
    target = board["target"]
    fw_version = board["fw_version"]
    ident = board["identity"]
    hw = board["hardware"]
    pins = board["pins"]
    max_flash_bytes = int(hw["flash_mb"]) * 1024 * 1024

    d = DIST_ROOT / target
    gate.check(d.is_dir(), f"{target}: dist dir exists", str(d))
    if not d.is_dir():
        return

    meta = json.loads((d / "build-info.json").read_text(encoding="utf-8"))
    gate.check(meta.get("version") == fw_version, f"{target}: version == {fw_version}")
    gate.check(meta.get("target") == target, f"{target}: build-info target match")
    gate.check(meta.get("brand") == ident["brand_name"], f"{target}: build-info brand match")
    gate.check(meta.get("product") == ident["product_name"], f"{target}: build-info product match")
    gate.check(meta.get("device_id") == ident["device_id"], f"{target}: build-info device_id match")
    gate.check(meta.get("hardware") == hw["hardware_name"], f"{target}: build-info hardware match")
    gate.check(meta.get("hw_revision") == hw["hw_rev"], f"{target}: build-info hw_revision match")
    gate.check(meta.get("partition_scheme") == "huge_app", f"{target}: partition_scheme == huge_app")
    gate.check(meta.get("fqbn") == board["fqbn"], f"{target}: fqbn matches board JSON")
    gate.check("PartitionScheme=huge_app" in str(meta.get("fqbn", "")), f"{target}: fqbn huge_app")
    gate.check("CDCOnBoot=cdc" in str(meta.get("fqbn", "")), f"{target}: fqbn CDCOnBoot=cdc")

    manifest_map: dict[str, str] = {}
    for line in (d / "manifest.sha256").read_text(encoding="utf-8").splitlines():
        parts = line.strip().split()
        if len(parts) == 2:
            manifest_map[parts[1].lstrip("*")] = parts[0]

    expected_names = {
        "bootloader": f"{board['bin_prefix']}.bootloader.bin",
        "partitions": f"{board['bin_prefix']}.partitions.bin",
        "otadata": "boot_app0.bin",
        "app": f"{board['bin_prefix']}.app.bin",
        "merged_factory": f"{board['bin_prefix']}.merged.bin",
    }

    by_role: dict[str, tuple[int, bytes]] = {}
    for art in meta.get("artifacts", []):
        name = art["name"]
        role = art["role"]
        off = int(art["offset"], 16)
        gate.check(
            role in EXPECTED_ROLE_OFFSETS and off == EXPECTED_ROLE_OFFSETS[role],
            f"{target}: role {role} anchored at {hex(EXPECTED_ROLE_OFFSETS.get(role, -1))}",
            f"got {hex(off)}",
        )
        gate.check(
            role in expected_names and name == expected_names[role],
            f"{target}: role {role} filename matches bin_prefix template",
            f"got {name!r} want {expected_names.get(role)!r}",
        )
        fp = d / name
        gate.check(fp.is_file(), f"{target}: artifact {name} exists")
        if not fp.is_file():
            continue
        blob = fp.read_bytes()
        digest = sha256_bytes(blob)
        gate.check(len(blob) == art["size"], f"{target}: {name} size match")
        gate.check(digest == art["sha256"], f"{target}: {name} build-info sha256 match")
        gate.check(digest == manifest_map.get(name), f"{target}: {name} manifest sha256 match")
        by_role[role] = (off, blob)

    if not {"bootloader", "partitions", "otadata", "app", "merged_factory"}.issubset(by_role):
        gate.check(False, f"{target}: missing required roles")
        return

    bl = by_role["bootloader"][1]
    pt = by_role["partitions"][1]
    otadata = by_role["otadata"][1]
    app = by_role["app"][1]
    merged = by_role["merged_factory"][1]

    gate.check(len(merged) == max_flash_bytes, f"{target}: merged.bin == {hw['flash_mb']}MB", f"{len(merged)} B")
    gate.check(len(app) <= HUGE_APP0_SIZE, f"{target}: app.bin fits huge_app 3MB", f"{len(app)} B")
    gate.check(bl[0] == 0xE9 and bl[2] == 0x02, f"{target}: bootloader magic 0xE9 + DIO")
    bl_ok, bl_detail = verify_esp_image_checksum_and_sha256(bl, min_len=0x40, require_sha256=True)
    gate.check(bl_ok, f"{target}: bootloader ESP32 XOR+SHA256 image signature", bl_detail)
    ota_ok, ota_detail = verify_otadata_bin(otadata)
    gate.check(ota_ok, f"{target}: boot_app0.bin otadata integrity", ota_detail)
    gate.check(app[0] == 0xE9, f"{target}: app magic 0xE9")
    img_ok, img_detail = verify_esp_image_checksum_and_sha256(app, require_sha256=True)
    gate.check(img_ok, f"{target}: app ESP32 XOR+SHA256 image signature", img_detail)

    desc_ok, desc_ver, desc_proj = parse_esp_app_desc(app)
    gate.check(
        desc_ok and desc_ver == fw_version and desc_proj == ident["app_desc_name"],
        f"{target}: esp_app_desc_t version={fw_version} project={ident['app_desc_name']}",
        f"got ver={desc_ver!r} proj={desc_proj!r}",
    )

    # Verify huge_app partition table exact layout
    parts = parse_partition_table(pt)
    gate.check("nvs" in parts and parts["nvs"]["offset"] == 0x9000, f"{target}: nvs @0x9000")
    gate.check("otadata" in parts and parts["otadata"]["offset"] == 0xE000, f"{target}: otadata @0xe000")
    gate.check(
        "app0" in parts
        and parts["app0"]["offset"] == HUGE_APP0_OFFSET
        and parts["app0"]["size"] == HUGE_APP0_SIZE,
        f"{target}: app0 @0x10000 size=0x300000",
        str(parts.get("app0")),
    )
    gate.check(
        "spiffs" in parts and parts["spiffs"]["offset"] == HUGE_SPIFFS_OFFSET,
        f"{target}: spiffs @0x310000",
        str(parts.get("spiffs")),
    )

    # Byte-for-byte alignment inside merged.bin at anchored ESP32-C5 offsets
    for role in ("bootloader", "partitions", "otadata", "app"):
        expected_off = EXPECTED_ROLE_OFFSETS[role]
        off, blob = by_role[role]
        gate.check(
            off == expected_off and merged[expected_off : expected_off + len(blob)] == blob,
            f"{target}: merged.bin @{hex(expected_off)} matches {role}",
        )

    # Declarative build marker, protocol & Quartermaster capability checks inside compiled app.bin
    expected_marker = f"board={board['board_slug']}|fw={fw_version}".encode("ascii")
    gate.check(b"PartitionScheme=huge_app" in app, f"{target}: huge_app marker present")
    gate.check(expected_marker in app, f"{target}: build marker {expected_marker!r} present")
    gate.check(b"pork_caps|proto=1|file_get=0|gps=0|fw=c5-companion" in app, f"{target}: neutral pork_caps marker")
    gate.check(b"@OK\tC5P\t1.0\tESP32-C5\t2G,5G" in app, f"{target}: neutral C5+ marker")
    gate.check(
        b"ERR UNSUPPORTED passive_companion_only" in app,
        f"{target}: passive RF attack-refusal guard present",
    )
    gate.check(b"stamp-c5" not in app, f"{target}: forbids legacy stamp-c5 QM board token")
    gate.check(b"scoutc5.org" not in app, f"{target}: forbids unowned scoutc5.org URL")
    gate.check(
        b"V1.7" not in app and b"v1.7" not in app,
        f"{target}: forbids internal V1.7 schematic draft token in app.bin",
    )
    hw_rev_tok = b"\x00" + hw["hw_rev"].encode("ascii") + b"\x00"
    gate.check(
        hw_rev_tok in app,
        f"{target}: compiled app.bin embeds NUL-delimited hw_rev {hw['hw_rev']!r}",
    )

    expected_qm_caps = board["qm_capabilities"].encode("ascii")
    if pins["led_kind"] == "none":
        gate.check(expected_qm_caps in app, f"{target}: no-LED board advertises {board['qm_capabilities']}")
    else:
        gate.check(
            expected_qm_caps in app and b"wifi24+wifi5+compat+noled" not in app,
            f"{target}: LED board advertises {board['qm_capabilities']} without noled",
        )

    if board["brand_scout_cap"]:
        gate.check(
            hw["hw_rev"] == "v1.0",
            f"{target}: factory hardware revision locked to v1.0",
            f"got {hw['hw_rev']!r}",
        )
        gate.check(ident["app_desc_name"].encode("ascii") in app, f"{target}: factory app_desc stamped")
        gate.check(ident["brand_name"].encode("ascii") in app, f"{target}: factory brand present")
        gate.check(ident["pong_key"].encode("ascii") in app, f"{target}: factory workbench/jig key present")
        qm_tok = b"\x00" + ident["qm_board_name"].encode("ascii") + b"\x00"
        gate.check(qm_tok in app, f"{target}: factory QM board NUL-delimited {ident['qm_board_name']} present")
    else:
        for forbidden in (
            b"PINGEQUA-scout-cap",
            b"PINGEQUA",
            b"pingequa.com",
            b"flash.pingequa.com",
            b"www.pingequa.com",
            b"scoutCapFw",
            b"scout-cap",
            b"scout-c5",
            b"Scout Cap",
            b"scoutc5",
            b"SCOUTC5",
            b"ScoutC5",
            b"SC5_",
        ):
            gate.check(
                forbidden not in app,
                f"{target}: OSS build forbids commercial token {forbidden!r}",
            )
        gate.check(ident["ident_prefix"].encode("ascii") in app, f"{target}: OSS neutral IDENT present")
        gate.check(ident["brand_name"].encode("ascii") in app, f"{target}: OSS brand_name {ident['brand_name']} present")
        gate.check(ident["device_id"].encode("ascii") in app, f"{target}: OSS device_id {ident['device_id']} present")
        # Allow linker .rodata string tail merging (e.g., "seeed-xiao-esp32c5\0" shares trailing "c5\0")
        oss_qm_tok = ident["qm_board_name"].encode("ascii") + b"\x00"
        gate.check(oss_qm_tok in app, f"{target}: OSS QM board string {ident['qm_board_name']} present")
        gate.check(ident["flash_url"].encode("ascii") in app, f"{target}: OSS flash_url present")

    elf_path = BUILD_OBJ_ROOT / target / "esp32_c5_companion.ino.elf"
    iram_ok, iram_detail = audit_rv32imc_elf_iram_callgraph(elf_path)
    gate.check(
        iram_ok,
        f"{target}: RV32IMC ELF IRAM ISR call-graph static audit (0 Flash text/rodata/indirect)",
        iram_detail,
    )

    pct = len(app) * 100.0 / HUGE_APP0_SIZE
    print(
        f"[OK] {target}: app={len(app):,} B ({pct:.1f}% of 3MB huge_app), "
        f"merged={len(merged):,} B, iram_audit=({iram_detail})"
    )


def main() -> int:
    ver = gen_boards.load_version()
    boards_list = gen_boards.load_all_boards(ver)
    boards_by_target = {b["target"]: b for b in boards_list}
    targets = sys.argv[1:] if len(sys.argv) > 1 else [b["target"] for b in boards_list]

    gate = Gate()
    gen_header_path = REPO_ROOT / "src" / "core" / "c5c_board_config_gen.h"
    expected_header = gen_boards.render_header(ver, boards_list)
    actual_header = gen_header_path.read_text(encoding="utf-8") if gen_header_path.is_file() else ""
    gate.check(
        actual_header == expected_header,
        "c5c_board_config_gen.h matches boards/*.json",
    )
    lib_props = REPO_ROOT / "library.properties"
    lib_ver = ""
    if lib_props.is_file():
        for line in lib_props.read_text(encoding="utf-8").splitlines():
            if line.startswith("version="):
                lib_ver = line.split("=", 1)[1].strip()
                break
    gate.check(
        lib_ver == ver["fw_version"],
        f"library.properties version == {ver['fw_version']}",
        f"got {lib_ver!r}",
    )

    for t in targets:
        if t not in boards_by_target:
            gate.check(False, f"{t}: declared in boards/*.json")
            continue
        verify_target(gate, boards_by_target[t])
    if gate.failures:
        for f in gate.failures:
            print(f)
        print(f"\nVERIFY FAILED: {len(gate.failures)} failure(s), {gate.passed} passed")
        return 1
    print(f"\nALL {gate.passed} BINARY & PARTITION GATE CHECKS PASSED ({len(targets)} target(s), v{ver['fw_version']}).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
