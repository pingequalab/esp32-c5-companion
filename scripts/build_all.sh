#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
SKETCH_DIR="${REPO_ROOT}/firmware/esp32_c5_companion"
BUILD_ROOT="${REPO_ROOT}/build"
DIST_ROOT="${BUILD_ROOT}/dist"
GEN_BOARDS="${SCRIPT_DIR}/gen_boards.py"

if ! command -v arduino-cli >/dev/null 2>&1; then
  echo "ERROR: arduino-cli not found in PATH" >&2
  exit 1
fi

echo "==> Checking declarative board header sync (boards/*.json)"
python3 "${GEN_BOARDS}" --check

FW_VERSION="$(python3 "${GEN_BOARDS}" --version)"

CORE_VER="$(arduino-cli core list | awk '$1 == "esp32:esp32" { print $2 }')"
if [[ -z "${CORE_VER}" ]]; then
  echo "ERROR: esp32:esp32 core is not installed" >&2
  exit 1
fi

BOOT_APP0_CORE="$(find "${HOME}/Library/Arduino15/packages/esp32/hardware/esp32/${CORE_VER}" -name boot_app0.bin -print -quit 2>/dev/null || true)"
if [[ -z "${BOOT_APP0_CORE}" || ! -f "${BOOT_APP0_CORE}" ]]; then
  echo "ERROR: boot_app0.bin not found in arduino-esp32 ${CORE_VER}" >&2
  exit 1
fi

ALL_TARGETS=()
while IFS= read -r line; do
  [[ -n "${line}" ]] && ALL_TARGETS+=("${line}")
done < <(python3 "${GEN_BOARDS}" --list)

if [[ $# -gt 0 ]]; then
  TARGETS=("$@")
else
  TARGETS=("${ALL_TARGETS[@]}")
fi

build_one() {
  local target="$1"
  local meta_json
  meta_json="$(python3 "${GEN_BOARDS}" --query "${target}")"

  local target_macro fqbn app_desc_name bin_prefix brand_name product_name
  local device_id hw_name hw_rev flash_url support_url chip flash_mb
  {
    IFS= read -r target_macro
    IFS= read -r fqbn
    IFS= read -r app_desc_name
    IFS= read -r bin_prefix
    IFS= read -r brand_name
    IFS= read -r product_name
    IFS= read -r device_id
    IFS= read -r hw_name
    IFS= read -r hw_rev
    IFS= read -r flash_url
    IFS= read -r support_url
    IFS= read -r chip
    IFS= read -r flash_mb
  } < <(python3 -c '
import json, sys
d = json.loads(sys.stdin.read())
ident = d["identity"]
hw = d["hardware"]
for v in (
    d["macro"],
    d["fqbn"],
    ident["app_desc_name"],
    d["bin_prefix"],
    ident["brand_name"],
    ident["product_name"],
    ident["device_id"],
    hw["hardware_name"],
    hw["hw_rev"],
    ident["flash_url"],
    ident["support_url"],
    hw["chip"],
    str(hw["flash_mb"]),
):
    print(v)
' <<< "${meta_json}")

  local out_build="${BUILD_ROOT}/obj/${target}"
  local out_dist="${DIST_ROOT}/${target}"
  rm -rf "${out_build}" "${out_dist}"
  mkdir -p "${out_build}" "${out_dist}"

  echo "==> Building [${target}] (v${FW_VERSION}, core=${CORE_VER}, macro=${target_macro}, huge_app 3MB)"
  arduino-cli compile \
    --fqbn "${fqbn}" \
    --library "${REPO_ROOT}" \
    --warnings default \
    --build-property "compiler.cpp.extra_flags=-D${target_macro}=1" \
    --output-dir "${out_build}" \
    "${SKETCH_DIR}"

  local bl_src="${out_build}/esp32_c5_companion.ino.bootloader.bin"
  local pt_src="${out_build}/esp32_c5_companion.ino.partitions.bin"
  local app_src="${out_build}/esp32_c5_companion.ino.bin"
  local merged_src="${out_build}/esp32_c5_companion.ino.merged.bin"

  for f in "${bl_src}" "${pt_src}" "${app_src}" "${merged_src}"; do
    if [[ ! -f "${f}" ]]; then
      echo "ERROR: missing build artifact ${f}" >&2
      exit 1
    fi
  done

  cp -f "${bl_src}"         "${out_dist}/${bin_prefix}.bootloader.bin"
  cp -f "${pt_src}"         "${out_dist}/${bin_prefix}.partitions.bin"
  cp -f "${BOOT_APP0_CORE}" "${out_dist}/boot_app0.bin"
  cp -f "${app_src}"        "${out_dist}/${bin_prefix}.app.bin"
  cp -f "${merged_src}"     "${out_dist}/${bin_prefix}.merged.bin"

  # Stamp esp_app_desc_t + recalculate ESP32-C5 XOR checksum & SHA-256 digest; pad merged.bin to exact flash size
  python3 - "${FW_VERSION}" "${app_desc_name}" "${flash_mb}" \
    "${out_dist}/${bin_prefix}.app.bin" \
    "${out_dist}/${bin_prefix}.merged.bin" <<'PY'
import hashlib, pathlib, struct, sys

fw_ver, proj_name, flash_mb_s, app_p, merged_p = (
    sys.argv[1], sys.argv[2], sys.argv[3], pathlib.Path(sys.argv[4]), pathlib.Path(sys.argv[5])
)
orig_app = app_p.read_bytes()
buf = bytearray(orig_app)

if len(buf) < 0x120 or buf[0] != 0xE9:
    raise SystemExit("ERROR: invalid ESP32 image header")
seg_count = buf[1]
hash_appended = buf[23]
app_desc_off = 0x20
if struct.unpack_from("<I", buf, app_desc_off)[0] != 0xABCD5432:
    raise SystemExit("ERROR: unexpected esp_app_desc_t magic")

def pack_fixed(val: str, width: int) -> bytes:
    raw = val.encode("ascii")
    if len(raw) >= width:
        raise SystemExit(f"ERROR: value too long: {val}")
    return raw + b"\x00" * (width - len(raw))

buf[app_desc_off + 16 : app_desc_off + 48] = pack_fixed(fw_ver, 32)
buf[app_desc_off + 48 : app_desc_off + 80] = pack_fixed(proj_name, 32)

pos = 24
xor_sum = 0xEF
for _ in range(seg_count):
    _addr, seg_len = struct.unpack_from("<II", buf, pos)
    pos += 8
    seg_end = pos + seg_len
    for b in buf[pos:seg_end]:
        xor_sum ^= b
    pos = seg_end

checksum_off = ((pos + 16) // 16) * 16 - 1
expected_len = checksum_off + 1 + (32 if hash_appended == 1 else 0)
if expected_len != len(buf):
    raise SystemExit(f"ERROR: length mismatch {expected_len} != {len(buf)}")
buf[checksum_off] = xor_sum
if hash_appended == 1:
    buf[checksum_off + 1 : checksum_off + 33] = hashlib.sha256(bytes(buf[: checksum_off + 1])).digest()

patched_app = bytes(buf)
app_p.write_bytes(patched_app)

merged = bytearray(merged_p.read_bytes())
app_off = 0x10000
if merged[app_off : app_off + len(orig_app)] != orig_app:
    raise SystemExit("ERROR: merged.bin@0x10000 mismatch before patch")
merged[app_off : app_off + len(patched_app)] = patched_app
target_bytes = int(flash_mb_s) * 1024 * 1024
if len(merged) > target_bytes:
    raise SystemExit(f"ERROR: merged.bin exceeds {flash_mb_s}MB ({len(merged)})")
if len(merged) < target_bytes:
    merged.extend(b"\xFF" * (target_bytes - len(merged)))
merged_p.write_bytes(bytes(merged))
print(f"    Stamped app_desc={proj_name} ver={fw_ver} app={len(patched_app)}B merged={len(merged)}B")
PY

  (
    cd "${out_dist}"
    shasum -a 256 \
      "${bin_prefix}.bootloader.bin" \
      "${bin_prefix}.partitions.bin" \
      "boot_app0.bin" \
      "${bin_prefix}.app.bin" \
      "${bin_prefix}.merged.bin" \
      > manifest.sha256
  )

  python3 - "${target}" "${bin_prefix}" "${FW_VERSION}" "${CORE_VER}" "${fqbn}" \
    "${brand_name}" "${product_name}" "${device_id}" "${hw_name}" "${hw_rev}" \
    "${flash_url}" "${support_url}" "${chip}" "${flash_mb}" "${out_dist}" <<'PY'
import hashlib, json, pathlib, sys

(target, bin_prefix, fw_ver, core_ver, fqbn,
 brand, product, device_id, hw_name, hw_rev,
 flash_url, support_url, chip, flash_mb, dist_dir) = sys.argv[1:16]
dp = pathlib.Path(dist_dir)

def sha256_file(p: pathlib.Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()

artifacts = [
    {"name": f"{bin_prefix}.bootloader.bin", "offset": "0x2000",  "role": "bootloader"},
    {"name": f"{bin_prefix}.partitions.bin", "offset": "0x8000",  "role": "partitions"},
    {"name": "boot_app0.bin",                "offset": "0xe000",  "role": "otadata"},
    {"name": f"{bin_prefix}.app.bin",        "offset": "0x10000", "role": "app"},
    {"name": f"{bin_prefix}.merged.bin",     "offset": "0x0",     "role": "merged_factory"},
]
for item in artifacts:
    fp = dp / item["name"]
    item["size"] = fp.stat().st_size
    item["sha256"] = sha256_file(fp)

fqbn_opts = {}
if ":" in fqbn:
    parts = fqbn.split(":", 3)
    if len(parts) == 4:
        for kv in parts[3].split(","):
            if "=" in kv:
                k, v = kv.split("=", 1)
                fqbn_opts[k.strip()] = v.strip()

flash_mode = fqbn_opts.get("FlashMode", "dio")
flash_freq_raw = fqbn_opts.get("FlashFreq", "80")
flash_freq = flash_freq_raw if flash_freq_raw.endswith("m") else f"{flash_freq_raw}m"
partition_scheme = fqbn_opts.get("PartitionScheme", "huge_app")

meta = {
    "target": target,
    "brand": brand,
    "product": product,
    "device_id": device_id,
    "hardware": hw_name,
    "hw_revision": hw_rev,
    "flash_url": flash_url,
    "support_url": support_url,
    "version": fw_ver,
    "chip": chip,
    "flash_size": f"{flash_mb}MB",
    "flash_mode": flash_mode,
    "flash_freq": flash_freq,
    "partition_scheme": partition_scheme,
    "arduino_esp32_core": core_ver,
    "fqbn": fqbn,
    "license": "MIT",
    "artifacts": artifacts,
}
(dp / "build-info.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
PY
}

for t in "${TARGETS[@]}"; do
  build_one "${t}"
done

echo "==> Running binary verification gate"
python3 "${SCRIPT_DIR}/verify_build.py" "${TARGETS[@]}"
