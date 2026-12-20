#!/usr/bin/env python3
"""Binary & partition-table verification gate for ESP32-C5 Companion (huge_app).

Driven directly from declarative single source of truth: boards/version.json & boards/*.json.
"""

from __future__ import annotations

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

    pct = len(app) * 100.0 / HUGE_APP0_SIZE
    print(f"[OK] {target}: app={len(app):,} B ({pct:.1f}% of 3MB huge_app), merged={len(merged):,} B")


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
