#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
OUT_DIR="${REPO_ROOT}/build/host_tests"
GEN_BOARDS="${SCRIPT_DIR}/gen_boards.py"
mkdir -p "${OUT_DIR}"

# Enable AddressSanitizer + UndefinedBehaviorSanitizer by default on host builds
CXXFLAGS=(-std=c++17 -Wall -Wextra -Werror -O2 -fsanitize=address,undefined -fno-omit-frame-pointer)

echo "==> [0/9] Declarative board config sync check"
python3 "${GEN_BOARDS}" --check

SRCS=(
  "${REPO_ROOT}/src/core/radio_core.cpp"
  "${REPO_ROOT}/src/core/serial_gate.cpp"
  "${REPO_ROOT}/src/core/sync2w_codec.cpp"
  "${REPO_ROOT}/src/core/protocol_registry.cpp"
  "${REPO_ROOT}/src/core/radio_arbiter.cpp"
  "${REPO_ROOT}/src/core/settings_store.cpp"
  "${REPO_ROOT}/src/protocols/proto_evil.cpp"
  "${REPO_ROOT}/src/core/qm_hub.cpp"
  "${REPO_ROOT}/src/protocols/proto_qm.cpp"
  "${REPO_ROOT}/src/protocols/proto_porkchop.cpp"
  "${REPO_ROOT}/src/protocols/proto_c5p.cpp"
  "${REPO_ROOT}/src/protocols/proto_marauder.cpp"
  "${REPO_ROOT}/src/protocols/protocol_bundle.cpp"
  "${REPO_ROOT}/src/core/companion_engine.cpp"
  "${REPO_ROOT}/tests/host/test_companion.cpp"
)

ARCH_SRCS=(
  "${REPO_ROOT}/src/core/radio_core.cpp"
  "${REPO_ROOT}/src/core/protocol_registry.cpp"
  "${REPO_ROOT}/src/core/radio_arbiter.cpp"
  "${REPO_ROOT}/src/core/settings_store.cpp"
  "${REPO_ROOT}/tests/host/test_arch_primitives.cpp"
)

PROTO_ENGINE_SRCS=(
  "${REPO_ROOT}/src/core/radio_core.cpp"
  "${REPO_ROOT}/src/core/serial_gate.cpp"
  "${REPO_ROOT}/src/core/sync2w_codec.cpp"
  "${REPO_ROOT}/src/core/protocol_registry.cpp"
  "${REPO_ROOT}/src/core/radio_arbiter.cpp"
  "${REPO_ROOT}/src/core/settings_store.cpp"
  "${REPO_ROOT}/src/protocols/proto_evil.cpp"
  "${REPO_ROOT}/src/core/qm_hub.cpp"
  "${REPO_ROOT}/src/protocols/proto_qm.cpp"
  "${REPO_ROOT}/src/protocols/proto_porkchop.cpp"
  "${REPO_ROOT}/src/protocols/proto_c5p.cpp"
  "${REPO_ROOT}/src/protocols/proto_marauder.cpp"
  "${REPO_ROOT}/src/protocols/protocol_bundle.cpp"
  "${REPO_ROOT}/src/core/companion_engine.cpp"
  "${REPO_ROOT}/tests/host/test_protocols.cpp"
)

MATRIX_SRCS=(
  "${REPO_ROOT}/src/core/radio_core.cpp"
  "${REPO_ROOT}/src/core/serial_gate.cpp"
  "${REPO_ROOT}/src/core/sync2w_codec.cpp"
  "${REPO_ROOT}/src/core/protocol_registry.cpp"
  "${REPO_ROOT}/src/core/radio_arbiter.cpp"
  "${REPO_ROOT}/src/core/settings_store.cpp"
  "${REPO_ROOT}/src/protocols/proto_evil.cpp"
  "${REPO_ROOT}/src/core/qm_hub.cpp"
  "${REPO_ROOT}/src/protocols/proto_qm.cpp"
  "${REPO_ROOT}/src/protocols/proto_porkchop.cpp"
  "${REPO_ROOT}/src/protocols/proto_c5p.cpp"
  "${REPO_ROOT}/src/protocols/proto_marauder.cpp"
  "${REPO_ROOT}/src/protocols/protocol_bundle.cpp"
  "${REPO_ROOT}/src/core/companion_engine.cpp"
  "${REPO_ROOT}/tests/host/test_arch_matrix.cpp"
)

C5PV2_SRCS=(
  "${REPO_ROOT}/src/core/radio_core.cpp"
  "${REPO_ROOT}/src/core/serial_gate.cpp"
  "${REPO_ROOT}/src/core/sync2w_codec.cpp"
  "${REPO_ROOT}/src/core/protocol_registry.cpp"
  "${REPO_ROOT}/src/core/radio_arbiter.cpp"
  "${REPO_ROOT}/src/core/settings_store.cpp"
  "${REPO_ROOT}/src/protocols/proto_evil.cpp"
  "${REPO_ROOT}/src/core/qm_hub.cpp"
  "${REPO_ROOT}/src/protocols/proto_qm.cpp"
  "${REPO_ROOT}/src/protocols/proto_porkchop.cpp"
  "${REPO_ROOT}/src/protocols/proto_c5p.cpp"
  "${REPO_ROOT}/src/protocols/proto_marauder.cpp"
  "${REPO_ROOT}/src/protocols/protocol_bundle.cpp"
  "${REPO_ROOT}/src/core/companion_engine.cpp"
  "${REPO_ROOT}/tests/host/test_c5p_v2.cpp"
)

SYNC2W_SRCS=(
  "${REPO_ROOT}/src/core/radio_core.cpp"
  "${REPO_ROOT}/src/core/serial_gate.cpp"
  "${REPO_ROOT}/src/core/sync2w_codec.cpp"
  "${REPO_ROOT}/src/core/protocol_registry.cpp"
  "${REPO_ROOT}/src/core/radio_arbiter.cpp"
  "${REPO_ROOT}/src/core/settings_store.cpp"
  "${REPO_ROOT}/src/protocols/proto_evil.cpp"
  "${REPO_ROOT}/src/core/qm_hub.cpp"
  "${REPO_ROOT}/src/protocols/proto_qm.cpp"
  "${REPO_ROOT}/src/protocols/proto_porkchop.cpp"
  "${REPO_ROOT}/src/protocols/proto_c5p.cpp"
  "${REPO_ROOT}/src/protocols/proto_marauder.cpp"
  "${REPO_ROOT}/src/protocols/protocol_bundle.cpp"
  "${REPO_ROOT}/src/core/companion_engine.cpp"
  "${REPO_ROOT}/tests/host/test_sync2w.cpp"
)

# Resolve all target macros dynamically from boards/*.json
TARGET_NAMES=()
TARGET_MACROS=()
while IFS= read -r t; do
  [[ -z "${t}" ]] && continue
  TARGET_NAMES+=("${t}")
  m="$(python3 "${GEN_BOARDS}" --query "${t}" | python3 -c 'import json,sys; print(json.load(sys.stdin)["macro"])')"
  TARGET_MACROS+=("${m}")
done < <(python3 "${GEN_BOARDS}" --list)

echo ""
echo "==> [1/8] Host C++17 CompanionEngine tests (OSS neutral no-LED: cardputer-adv-ext-cap)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP=1 \
  "${SRCS[@]}" \
  -o "${OUT_DIR}/test_companion_oss"
"${OUT_DIR}/test_companion_oss"

echo ""
echo "==> [2/8] Host C++17 CompanionEngine tests (Factory brand: cardputer-adv-ext-cap-scoutcap)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP=1 \
  "${SRCS[@]}" \
  -o "${OUT_DIR}/test_companion_factory"
"${OUT_DIR}/test_companion_factory"

echo ""
echo "==> [3/8] Host C++17 CompanionEngine tests (OSS LED boards: esp32-c5-devkitc-1 & valleytech-palpack)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -DC5C_TARGET_ESP32_C5_DEVKITC_1=1 \
  "${SRCS[@]}" \
  -o "${OUT_DIR}/test_companion_devkitc"
"${OUT_DIR}/test_companion_devkitc"

clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -DC5C_TARGET_VALLEYTECH_PALPACK=1 \
  "${SRCS[@]}" \
  -o "${OUT_DIR}/test_companion_palpack"
"${OUT_DIR}/test_companion_palpack"

echo ""
echo "==> [4/8] Host C++17 architecture primitive tests (all ${#TARGET_NAMES[@]} board JSON targets + legacy brand bridge)"
for i in "${!TARGET_NAMES[@]}"; do
  echo "  - target=${TARGET_NAMES[$i]} (-D${TARGET_MACROS[$i]}=1)"
  clang++ "${CXXFLAGS[@]}" \
    -I"${REPO_ROOT}/src/core" \
    "-D${TARGET_MACROS[$i]}=1" \
    "${ARCH_SRCS[@]}" \
    -o "${OUT_DIR}/test_arch_primitives"
  "${OUT_DIR}/test_arch_primitives"
done

echo "  - legacy bridge (-DC5C_BRAND_SCOUT_CAP=1)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -DC5C_BRAND_SCOUT_CAP=1 \
  "${ARCH_SRCS[@]}" \
  -o "${OUT_DIR}/test_arch_primitives"
"${OUT_DIR}/test_arch_primitives"

echo ""
echo "==> [5/8] Host C++17 full-engine protocol adapter, SettingsStore NVS, @I & 2048-dedup tests"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP=1 \
  "${PROTO_ENGINE_SRCS[@]}" \
  -o "${OUT_DIR}/test_protocols_full"
"${OUT_DIR}/test_protocols_full"

clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" \
  -DC5C_TARGET_VALLEYTECH_PALPACK=1 \
  "${PROTO_ENGINE_SRCS[@]}" \
  -o "${OUT_DIR}/test_protocols_palpack"
"${OUT_DIR}/test_protocols_palpack"

echo ""
echo "==> [6/8] Host C++17 full CompanionEngine compile-time pruning matrix (8 subsets)"
run_prune_case() {
  local label="$1"
  local e_evil="$2"
  local e_qm="$3"
  local e_pork="$4"
  local e_c5p="$5"
  local e_mar="$6"
  echo "  - subset=${label} (EVIL=${e_evil} QM=${e_qm} PORK=${e_pork} C5P=${e_c5p} MAR=${e_mar})"
  clang++ "${CXXFLAGS[@]}" \
    -I"${REPO_ROOT}/src/core" \
    -I"${REPO_ROOT}/src/protocols" \
    -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP=1 \
    "-DC5C_ENABLE_PROTO_EVIL=${e_evil}" \
    "-DC5C_ENABLE_PROTO_QM=${e_qm}" \
    "-DC5C_ENABLE_PROTO_PORKCHOP=${e_pork}" \
    "-DC5C_ENABLE_PROTO_C5P=${e_c5p}" \
    "-DC5C_ENABLE_PROTO_MARAUDER=${e_mar}" \
    "${PROTO_ENGINE_SRCS[@]}" \
    -o "${OUT_DIR}/test_protocols_${label}"
  "${OUT_DIR}/test_protocols_${label}"
}

run_prune_case "evil_only"         1 0 0 0 0
run_prune_case "qm_only"           0 1 0 0 0
run_prune_case "porkchop_only"     0 0 1 0 0
run_prune_case "c5p_only"          0 0 0 1 0
run_prune_case "marauder_only"     0 0 0 0 1
run_prune_case "qm_c5p"            0 1 0 1 0
run_prune_case "porkchop_marauder" 0 0 1 0 1
run_prune_case "none"              0 0 0 0 0

echo ""
echo "==> [7/8] Host C++17 OC5-ARCH-04 architecture matrix (lexical zero-collision, 32KB Pool, Settings, 6th plugin, RawStream, PortId)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP=1 \
  "${MATRIX_SRCS[@]}" \
  -o "${OUT_DIR}/test_arch_matrix"
"${OUT_DIR}/test_arch_matrix"

echo ""
echo "==> [8/8] Host C++17 C5C-V2-CORE test suite (RESEARCH_TX=1 default & RESEARCH_TX=0 stripped)"
echo "  - build=research_tx_on (-DC5C_ENABLE_RESEARCH_TX=1)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP=1 \
  -DC5C_ENABLE_RESEARCH_TX=1 \
  "${C5PV2_SRCS[@]}" \
  -o "${OUT_DIR}/test_c5p_v2_tx1"
"${OUT_DIR}/test_c5p_v2_tx1"

echo "  - build=research_tx_off (-DC5C_ENABLE_RESEARCH_TX=0)"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP=1 \
  -DC5C_ENABLE_RESEARCH_TX=0 \
  "${C5PV2_SRCS[@]}" \
  -o "${OUT_DIR}/test_c5p_v2_tx0"
"${OUT_DIR}/test_c5p_v2_tx0"

echo ""
echo "==> [9/9] Host C++17 SYNC-2W v1 chaos, 4-layer gate, triple exit & 5-protocol passthrough suite"
clang++ "${CXXFLAGS[@]}" \
  -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP=1 \
  "${SYNC2W_SRCS[@]}" \
  -o "${OUT_DIR}/test_sync2w"
"${OUT_DIR}/test_sync2w"


echo "==> Quartermaster native direct hub and engine integration"
clang++ "${CXXFLAGS[@]}" -I"${REPO_ROOT}/src/core" \
  "${REPO_ROOT}/src/core/qm_hub.cpp" \
  "${REPO_ROOT}/tests/host/test_qm_hub.cpp" \
  -o "${OUT_DIR}/test_qm_hub"
"${OUT_DIR}/test_qm_hub"
QM_HUB_ENGINE_SRCS=("${PROTO_ENGINE_SRCS[@]:0:${#PROTO_ENGINE_SRCS[@]}-1}")
clang++ "${CXXFLAGS[@]}" -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" -I"${REPO_ROOT}/tests/host" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP=1 \
  "${QM_HUB_ENGINE_SRCS[@]}" "${REPO_ROOT}/tests/host/test_qm_hub_integration.cpp" \
  -o "${OUT_DIR}/test_qm_hub_integration"
"${OUT_DIR}/test_qm_hub_integration"

echo "==> Quartermaster optional observation timing"
clang++ "${CXXFLAGS[@]}" -I"${REPO_ROOT}/src/core" \
  -I"${REPO_ROOT}/src/protocols" -I"${REPO_ROOT}/tests/host" \
  -DC5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP=1 \
  "${QM_HUB_ENGINE_SRCS[@]}" "${REPO_ROOT}/tests/host/test_qm_timing.cpp" \
  -o "${OUT_DIR}/test_qm_timing"
"${OUT_DIR}/test_qm_timing"
