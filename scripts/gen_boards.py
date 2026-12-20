#!/usr/bin/env python3
"""Declarative board/brand single-source-of-truth generator & query CLI.

Reads boards/version.json and boards/*.json to:
  1. Validate GPIO/pin/identity invariants.
  2. Deterministically generate src/core/c5c_board_config_gen.h (or --check sync).
  3. Serve --list / --query <target> metadata for build_all.sh, verify_build.py,
     and run_host_tests.sh so zero board metadata is duplicated across scripts.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
from typing import Any

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
BOARDS_DIR = REPO_ROOT / "boards"
VERSION_FILE = BOARDS_DIR / "version.json"
GEN_HEADER = REPO_ROOT / "src" / "core" / "c5c_board_config_gen.h"

LED_KIND_MAP = {
    "none": "C5C_LED_KIND_NONE",
    "gpio": "C5C_LED_KIND_GPIO",
    "ws2812": "C5C_LED_KIND_WS2812",
}


def c_str(val: str) -> str:
    escaped = val.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def load_version() -> dict[str, Any]:
    data = json.loads(VERSION_FILE.read_text(encoding="utf-8"))
    for key in ("fw_version", "nvs_schema_ver", "default_target", "targets_order"):
        if key not in data:
            raise SystemExit(f"ERROR: boards/version.json missing '{key}'")
    return data


def validate_board(path: pathlib.Path, data: dict[str, Any]) -> None:
    target = data.get("target")
    if target != path.stem:
        raise SystemExit(f"ERROR: {path.name} target '{target}' != stem '{path.stem}'")

    pins = data["pins"]
    rx, tx, boot = int(pins["uart1_rx"]), int(pins["uart1_tx"]), int(pins["boot_btn"])
    led_kind = pins["led_kind"]
    led_pin = int(pins["led_pin"])
    if led_kind not in LED_KIND_MAP:
        raise SystemExit(f"ERROR: {target} invalid led_kind '{led_kind}'")
    for pname, pval in (("uart1_rx", rx), ("uart1_tx", tx), ("boot_btn", boot)):
        if pval < 0 or pval > 28:
            raise SystemExit(f"ERROR: {target} {pname} ({pval}) out of ESP32-C5 GPIO range 0..28")
        if pval in (13, 14) or (15 <= pval <= 22):
            raise SystemExit(
                f"ERROR: {target} {pname} ({pval}) collides with ESP32-C5 USB-CDC (13..14) or SPI Flash (15..22)"
            )
    if rx == tx:
        raise SystemExit(f"ERROR: {target} uart1_rx == uart1_tx ({rx})")
    if boot in (rx, tx):
        raise SystemExit(f"ERROR: {target} boot_btn ({boot}) collides with UART1 pins")
    if led_kind == "none":
        if led_pin != -1:
            raise SystemExit(f"ERROR: {target} led_kind=none requires led_pin=-1")
    else:
        in_c5_led_range = (0 <= led_pin <= 10) or (23 <= led_pin <= 28)
        if not in_c5_led_range or led_pin in (rx, tx, boot):
            raise SystemExit(
                f"ERROR: {target} invalid/colliding led_pin ({led_pin}); allowed C5 LED pins are 0..10, 23..28"
            )

    if target == "waveshare-c5-wifi6-kit" and 6 in (rx, tx, boot, led_pin):
        raise SystemExit("ERROR: waveshare-c5-wifi6-kit must avoid GPIO6")

    hw = data["hardware"]
    for sec_name, sec_obj in (("root", data), ("pins", pins), ("hardware", hw)):
        for forbidden_rst in ("rst", "c5_rst", "rst_pin", "g4", "q_rst"):
            if forbidden_rst in sec_obj:
                raise SystemExit(
                    f"ERROR: {target} {sec_name}.{forbidden_rst} is forbidden (G4/rst zero-drive rule)"
                )
    gnss_profile = hw.get("gnss_profile")
    if not isinstance(gnss_profile, str) or not (1 <= len(gnss_profile) <= 32):
        raise SystemExit(f"ERROR: {target} hardware.gnss_profile must be a 1..32 char string")
    if not all(ch.isascii() and (ch.isalnum() or ch in ("_", "-", ".")) for ch in gnss_profile):
        raise SystemExit(
            f"ERROR: {target} invalid hardware.gnss_profile '{gnss_profile}' (only ASCII [A-Za-z0-9_.-] allowed)"
        )

    ident = data["identity"]
    if ident["qm_board_name"] == "stamp-c5":
        raise SystemExit(
            f"ERROR: {target} qm_board_name must not be 'stamp-c5' (prevents GPIO28 LED hazard)"
        )
    qm_lock_led_none = ident.get("qm_lock_led_none")
    if not isinstance(qm_lock_led_none, bool):
        raise SystemExit(f"ERROR: {target} identity.qm_lock_led_none must be a boolean")
    if qm_lock_led_none and led_kind != "none":
        raise SystemExit(f"ERROR: {target} qm_lock_led_none=true requires pins.led_kind='none'")
    if len(ident["app_desc_name"].encode("ascii")) >= 32:
        raise SystemExit(f"ERROR: {target} app_desc_name exceeds 31 ASCII bytes")


def load_all_boards(ver: dict[str, Any]) -> list[dict[str, Any]]:
    board_files = {
        p.stem: p
        for p in sorted(BOARDS_DIR.glob("*.json"))
        if p.name != "version.json"
    }
    ordered_names = list(ver["targets_order"])
    for extra in sorted(board_files.keys()):
        if extra not in ordered_names:
            ordered_names.append(extra)

    boards: list[dict[str, Any]] = []
    seen_macros: set[str] = set()
    seen_legacy_keys: set[tuple[str, bool]] = set()
    for name in ordered_names:
        if name not in board_files:
            raise SystemExit(f"ERROR: target '{name}' in version.json has no boards/{name}.json")
        p = board_files[name]
        data = json.loads(p.read_text(encoding="utf-8"))
        validate_board(p, data)
        macro = data["macro"]
        if macro in seen_macros:
            raise SystemExit(f"ERROR: duplicate macro '{macro}'")
        seen_macros.add(macro)
        legacy_key = (data["legacy_board_macro"], bool(data["brand_scout_cap"]))
        if legacy_key in seen_legacy_keys:
            raise SystemExit(f"ERROR: duplicate legacy selector {legacy_key}")
        seen_legacy_keys.add(legacy_key)

        # Compute derived metadata
        fw_ver = ver["fw_version"]
        led_kind = data["pins"]["led_kind"]
        enriched = dict(data)
        enriched["fw_version"] = fw_ver
        enriched["nvs_schema_ver"] = int(ver["nvs_schema_ver"])
        enriched["bin_prefix"] = data["identity"]["bin_prefix_template"].format(version=fw_ver)
        enriched["qm_capabilities"] = (
            "wifi24+wifi5+compat+noled" if led_kind == "none" else "wifi24+wifi5+compat"
        )
        boards.append(enriched)
    return boards


def render_header(ver: dict[str, Any], boards: list[dict[str, Any]]) -> str:
    default_target = ver["default_target"]
    default_board = next((b for b in boards if b["target"] == default_target), None)
    if default_board is None:
        raise SystemExit(f"ERROR: default_target '{default_target}' not found")

    lines: list[str] = [
        "// AUTO-GENERATED FILE — DO NOT EDIT DIRECTLY.",
        "// Source of truth: boards/version.json & boards/*.json",
        "// Regenerate with: python3 scripts/gen_boards.py",
        "#pragma once",
        "",
        "#ifndef C5C_FW_VERSION",
        f"#define C5C_FW_VERSION {c_str(ver['fw_version'])}",
        "#endif",
        "",
        "#ifndef C5C_NVS_SCHEMA_VER",
        f"#define C5C_NVS_SCHEMA_VER {int(ver['nvs_schema_ver'])}",
        "#endif",
        "",
        "// LED driver kind constants",
        "#define C5C_LED_KIND_NONE   0",
        "#define C5C_LED_KIND_GPIO   1",
        "#define C5C_LED_KIND_WS2812 2",
        "",
        "#ifndef C5C_BRAND_SCOUT_CAP",
        "#define C5C_BRAND_SCOUT_CAP 0",
        "#endif",
        "",
        "// Legacy board-macro + brand-flag compatibility bridge -> canonical C5C_TARGET_*",
    ]

    all_target_macros = [b["macro"] for b in boards]
    default_branded = next(
        (
            b
            for b in boards
            if b["legacy_board_macro"] == default_board["legacy_board_macro"]
            and b["brand_scout_cap"]
        ),
        None,
    )
    any_target_guard = " && \\\n    ".join(f"!defined({m})" for m in all_target_macros)
    lines.append(f"#if {any_target_guard}")
    unique_legacy = sorted({b["legacy_board_macro"] for b in boards})
    legacy_sum = " + \\\n      ".join(f"(defined({m}) ? 1 : 0)" for m in unique_legacy)
    lines.append(f"  #if ({legacy_sum}) > 1")
    lines.append('    #error "At most one legacy C5C_BOARD_* macro may be defined"')
    lines.append("  #endif")

    first_legacy = True
    # Prioritize brand_scout_cap=true matches first when legacy board macro is shared
    sorted_legacy = sorted(
        boards, key=lambda b: (b["legacy_board_macro"], 0 if b["brand_scout_cap"] else 1)
    )
    for b in sorted_legacy:
        kw = "#if" if first_legacy else "#elif"
        first_legacy = False
        if b["brand_scout_cap"]:
            cond = f"defined({b['legacy_board_macro']}) && C5C_BRAND_SCOUT_CAP"
        else:
            cond = f"defined({b['legacy_board_macro']})"
        lines.append(f"  {kw} {cond}")
        lines.append(f"    #define {b['macro']} 1")
    if default_branded is not None:
        lines.append("  #elif C5C_BRAND_SCOUT_CAP")
        lines.append(f"    #define {default_branded['macro']} 1")
    lines.append("  #else")
    lines.append(f"    #define {default_board['macro']} 1")
    lines.append("  #endif")
    lines.append("#endif")
    lines.append("")
    lines.append("// Enforce single-target selection (reject multiple simultaneous C5C_TARGET_* macros)")
    sum_expr = " + \\\n    ".join(f"(defined({m}) ? 1 : 0)" for m in all_target_macros)
    lines.append(f"#if ({sum_expr}) != 1")
    lines.append('  #error "Exactly one C5C_TARGET_* board configuration must be defined"')
    lines.append("#endif")
    lines.append("")

    # Emit exact target blocks
    for idx, b in enumerate(boards):
        kw = "#if" if idx == 0 else "#elif"
        pins = b["pins"]
        hw = b["hardware"]
        ident = b["identity"]
        lines.append(f"{kw} defined({b['macro']})")
        lines.append(f"  #define C5C_TARGET_NAME       {c_str(b['target'])}")
        lines.append(f"  #define C5C_BOARD_SLUG        {c_str(b['board_slug'])}")
        lines.append(f"  #define C5C_UART1_RX_PIN      {int(pins['uart1_rx'])}")
        lines.append(f"  #define C5C_UART1_TX_PIN      {int(pins['uart1_tx'])}")
        lines.append(f"  #define C5C_UART1_QUIET_HIZ   {1 if pins['uart1_quiet_hiz'] else 0}")
        lines.append(f"  #define C5C_BOOT_BTN_PIN      {int(pins['boot_btn'])}")
        lines.append(f"  #define C5C_LED_KIND          {LED_KIND_MAP[pins['led_kind']]}")
        lines.append(f"  #define C5C_LED_PIN           ({int(pins['led_pin'])})")
        lines.append(f"  #define C5C_LED_ACTIVE_LOW    {1 if pins['led_active_low'] else 0}")
        lines.append(f"  #define C5C_FLASH_MB          {int(hw['flash_mb'])}")
        lines.append(f"  #define C5C_PSRAM_MB          {int(hw['psram_mb'])}")
        lines.append(f"  #define C5C_IDENT_PREFIX      {c_str(ident['ident_prefix'])}")
        lines.append(f"  #define C5C_BRAND_NAME        {c_str(ident['brand_name'])}")
        lines.append(f"  #define C5C_PRODUCT_NAME      {c_str(ident['product_name'])}")
        lines.append(f"  #define C5C_DEVICE_ID         {c_str(ident['device_id'])}")
        lines.append(f"  #define C5C_HARDWARE_NAME     {c_str(hw['hardware_name'])}")
        lines.append(f"  #define C5C_HW_REV            {c_str(hw['hw_rev'])}")
        lines.append(f"  #define C5C_GNSS_PROFILE      {c_str(hw['gnss_profile'])}")
        lines.append(f"  #define C5C_FLASH_URL         {c_str(ident['flash_url'])}")
        lines.append(f"  #define C5C_SUPPORT_URL       {c_str(ident['support_url'])}")
        lines.append(f"  #define C5C_APP_DESC_NAME     {c_str(ident['app_desc_name'])}")
        lines.append(f"  #define C5C_QM_BOARD_NAME     {c_str(ident['qm_board_name'])}")
        lines.append(f"  #define C5C_QM_CAPABILITIES   {c_str(b['qm_capabilities'])}")
        lines.append(f"  #define C5C_QM_LOCK_LED_NONE  {1 if ident['qm_lock_led_none'] else 0}")
        lines.append(f"  #define C5C_PONG_KEY          {c_str(ident['pong_key'])}")
        lines.append(f"  #define C5C_INFO_FW_KEY       {c_str(ident['info_fw_key'])}")
        lines.append(f"  #define C5C_MARAUDER_HINT     {c_str(ident['marauder_hint'])}")
        lines.append(f"  #undef C5C_BRAND_SCOUT_CAP")
        lines.append(f"  #define C5C_BRAND_SCOUT_CAP   {1 if b['brand_scout_cap'] else 0}")

    lines.append("#else")
    lines.append('  #error "No valid C5C_TARGET_* board configuration selected"')
    lines.append("#endif")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="ESP32-C5 Companion declarative board generator & query tool")
    ap.add_argument("--check", action="store_true", help="Verify generated header matches boards/*.json")
    ap.add_argument("--list", action="store_true", help="Print all target slugs (one per line)")
    ap.add_argument("--query", metavar="TARGET", help="Print resolved JSON metadata for a target")
    ap.add_argument("--version", action="store_true", help="Print fw_version from boards/version.json")
    args = ap.parse_args()

    ver = load_version()
    boards = load_all_boards(ver)

    if args.version:
        print(ver["fw_version"])
        return 0
    if args.list:
        for b in boards:
            print(b["target"])
        return 0
    if args.query:
        match = next((b for b in boards if b["target"] == args.query), None)
        if match is None:
            print(f"ERROR: unknown target '{args.query}'", file=sys.stderr)
            return 1
        print(json.dumps(match, indent=2))
        return 0

    rendered = render_header(ver, boards)
    if args.check:
        if not GEN_HEADER.exists():
            print(f"ERROR: generated header missing: {GEN_HEADER}", file=sys.stderr)
            return 1
        existing = GEN_HEADER.read_text(encoding="utf-8")
        if existing != rendered:
            print(
                f"ERROR: {GEN_HEADER.relative_to(REPO_ROOT)} is out of sync with boards/*.json; "
                "run 'python3 scripts/gen_boards.py'",
                file=sys.stderr,
            )
            return 1
        print(f"OK: {len(boards)} board targets verified in sync ({ver['fw_version']})")
        return 0

    GEN_HEADER.write_text(rendered, encoding="utf-8")
    print(f"Generated {GEN_HEADER.relative_to(REPO_ROOT)} ({len(boards)} targets, v{ver['fw_version']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
