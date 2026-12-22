#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_QM
#include "proto_qm.h"

#include <stdio.h>
#include <string.h>
#include <new>

#include "../core/c5c_format.h"

namespace c5c {

static_assert(sizeof(QmHub) <= kC5cSessionPoolBytes,
              "Quartermaster hub must fit in the shared session pool");

namespace {

static const ProtocolDescriptor kQmDescriptor = {
    ProtocolId::Quartermaster,
    "qm",
    10U,
    kProtoCapSession,
    1U,
};

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  return -1;
}

bool timingToken(const char* text) {
  bool nonzero = false;
  for (size_t i = 0; i < 16U; ++i) {
    const char c = text[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    nonzero = nonzero || c != '0';
  }
  return nonzero;
}

// 5 GHz passive slice bitmasks (wifi_5g_channel_bit_t BIT(5)..BIT(20), BIT(26)..BIT(28)):
// - Low slice : UNII-2A (52..64, BIT(5)..BIT(8)) + UNII-2C-Low (100..112, BIT(9)..BIT(12)) = 8 ch
// - High slice: UNII-2C-High (116..144, BIT(13)..BIT(20)) + UNII-4 (169..177, BIT(26)..BIT(28))
static constexpr uint32_t kMask5gPasLow  = 0x00001FE0UL;
static constexpr uint32_t kMask5gPasHigh = 0x1C1FE000UL;
static_assert((kMask5gPasLow & kMask5gPasHigh) == 0UL,
              "5G passive slices must be disjoint");
static_assert((kMask5gPasLow | kMask5gPasHigh) == 0x1C1FFFE0UL,
              "5G passive slices must cover all DFS and UNII-4 passive channels");

}  // namespace

ProtoQuartermaster::ProtoQuartermaster(RadioCore& radio,
                                       ITransportHal& transport,
                                       ISystemHal& sys,
                                       RadioArbiter* arbiter,
                                       SettingsStore* settings)
    : radio_(radio),
      transport_(transport),
      sys_(sys),
      arbiter_(arbiter),
      settings_(settings),
      pool_(nullptr),
      scratch_(nullptr),
      hub_(nullptr),
      timing_boot_(0U) {
  reset();
}

const ProtocolDescriptor& ProtoQuartermaster::descriptor() const {
  return kQmDescriptor;
}

bool ProtoQuartermaster::isRecognizedCommand(const char* cmd, size_t clen) {
  if (!cmd || clen == 0) return false;
  return fmt::strEq(cmd, clen, "HELLO") ||
         fmt::strEq(cmd, clen, "PLAN") ||
         fmt::strEq(cmd, clen, "START") ||
         fmt::strEq(cmd, clen, "STOP") ||
         fmt::strEq(cmd, clen, "IDENT") ||
         fmt::strEq(cmd, clen, "LED") ||
         fmt::strEq(cmd, clen, "BOOTLOADER") ||
         fmt::strEq(cmd, clen, "REBOOT") ||
         fmt::strEq(cmd, clen, "HUB") ||
         fmt::strEq(cmd, clen, "USB") ||
         fmt::strEq(cmd, clen, "AIR") ||
         fmt::strEq(cmd, clen, "UNPAIR") ||
         fmt::strEq(cmd, clen, "PAIR") ||
         fmt::strEq(cmd, clen, "ADMIT") ||
         fmt::strEq(cmd, clen, "FORGET") ||
         fmt::strEq(cmd, clen, "COORD") ||
         fmt::strEq(cmd, clen, "CLOCK") ||
         fmt::strEq(cmd, clen, "TO");
}

MatchResult ProtoQuartermaster::matchLine(const char* line,
                                          size_t len,
                                          bool is_active_session,
                                          PortId port) const {
  if (!line || len < 2 || line[0] != '#') {
    return MatchResult::NoMatch;
  }
  size_t cmd_end = 1;
  while (cmd_end < len && line[cmd_end] != ',' && line[cmd_end] != '*') {
    cmd_end++;
  }
  const char* cmd = line + 1;
  const size_t clen = cmd_end - 1;
  // Capability discovery must not switch protocols or take a session from
  // another port. Establish QM with HELLO first; keep UART QUIET_HIZ otherwise.
  if (fmt::strEq(cmd, clen, "CHANMASK")) {
    return (is_active_session && session_active_ && port == active_port_)
               ? MatchResult::Match : MatchResult::NoMatch;
  }
  if (isRecognizedCommand(cmd, clen)) {
    return MatchResult::Match;
  }
  // Allow unknown '#' commands to return QM err,unknown on USB or inside an active QM session
  // bound to the SAME port (prevents an active USB QM session from letting UART1 SPI glitches
  // wake QUIET_HIZ TX).
  if (port == kPortUsb || (is_active_session && session_active_ && port == active_port_)) {
    return MatchResult::Match;
  }
  return MatchResult::NoMatch;
}

void ProtoQuartermaster::clearPool() {
  if (pool_) {
    memset(pool_, 0, sizeof(QmScratchPoolLayout));
  }
}

uint32_t ProtoQuartermaster::hashMac6(const uint8_t mac[6]) {
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < 6U; ++i) {
    h ^= static_cast<uint32_t>(mac[i]);
    h *= 16777619UL;
  }
  h ^= h >> 16;
  h *= 0x85EBCA6BUL;
  h ^= h >> 13;
  h *= 0xC2B2AE35UL;
  h ^= h >> 16;
  return h;
}

bool ProtoQuartermaster::isWifiSlotUsed(size_t idx) const {
  if (!pool_ || idx >= kC5cQmWifiDedupSlots) return false;
  return (pool_->wifi_used[idx >> 5U] & (1UL << (idx & 31U))) != 0UL;
}

void ProtoQuartermaster::markWifiSlotUsed(size_t idx) {
  if (!pool_ || idx >= kC5cQmWifiDedupSlots) return;
  pool_->wifi_used[idx >> 5U] |= (1UL << (idx & 31U));
}

size_t ProtoQuartermaster::wifiDedupCount() const {
  if (!pool_) return 0U;
  size_t total = 0U;
  for (size_t i = 0U; i < kC5cQmWifiDedupSlots; ++i) {
    if (isWifiSlotUsed(i)) {
      total++;
    }
  }
  return total;
}

void ProtoQuartermaster::lookupWifiDedupSlot(const uint8_t bssid[6],
                                             uint32_t now_ms,
                                             size_t* out_idx,
                                             bool* out_found) const {
  const size_t mask = kC5cQmWifiDedupSlots - 1U;
  const size_t start = static_cast<size_t>(hashMac6(bssid)) & mask;
  size_t oldest_idx = start;
  uint32_t oldest_age = 0U;
  bool oldest_set = false;

  for (size_t step = 0U; step < kC5cQmWifiDedupSlots; ++step) {
    const size_t idx = (start + step) & mask;
    if (!isWifiSlotUsed(idx)) {
      *out_idx = idx;
      *out_found = false;
      return;
    }
    const QmWifiDedupEntry& e = pool_->wifi_entries[idx];
    if (memcmp(e.bssid, bssid, 6U) == 0) {
      *out_idx = idx;
      *out_found = true;
      return;
    }
    const uint32_t age = now_ms - e.last_reported_ms;
    if (!oldest_set || age > oldest_age || (age == oldest_age && idx < oldest_idx)) {
      oldest_age = age;
      oldest_idx = idx;
      oldest_set = true;
    }
  }

  // Table is 100% full (all 2048 slots occupied) -> evict oldest last_reported_ms entry
  *out_idx = oldest_idx;
  *out_found = false;
}

uint32_t ProtoQuartermaster::hashBleAddr(const uint8_t addr[6], uint8_t addr_type) {
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < 6U; ++i) {
    h ^= static_cast<uint32_t>(addr[i]);
    h *= 16777619UL;
  }
  h ^= static_cast<uint32_t>(addr_type != 0U ? 1U : 0U);
  h *= 16777619UL;
  h ^= h >> 16;
  h *= 0x85EBCA6BUL;
  h ^= h >> 13;
  h *= 0xC2B2AE35UL;
  h ^= h >> 16;
  return h;
}

bool ProtoQuartermaster::isBleSlotUsed(size_t idx) const {
  if (!pool_ || idx >= kC5cQmBleDedupSlots) return false;
  return (pool_->ble_used[idx >> 5U] & (1UL << (idx & 31U))) != 0UL;
}

void ProtoQuartermaster::markBleSlotUsed(size_t idx) {
  if (!pool_ || idx >= kC5cQmBleDedupSlots) return;
  pool_->ble_used[idx >> 5U] |= (1UL << (idx & 31U));
}

size_t ProtoQuartermaster::bleDedupCount() const {
  if (!pool_) return 0U;
  size_t total = 0U;
  for (size_t i = 0U; i < kC5cQmBleDedupSlots; ++i) {
    if (isBleSlotUsed(i)) {
      total++;
    }
  }
  return total;
}

void ProtoQuartermaster::lookupBleDedupSlot(const uint8_t addr[6],
                                            uint8_t addr_type,
                                            uint32_t now_ms,
                                            size_t* out_idx,
                                            bool* out_found) const {
  const bool is_random = (addr_type != 0U);
  const size_t mask = kC5cQmBleDedupSlots - 1U;
  const size_t start = static_cast<size_t>(hashBleAddr(addr, addr_type)) & mask;
  size_t oldest_idx = start;
  uint32_t oldest_age = 0U;
  bool oldest_set = false;

  for (size_t step = 0U; step < kC5cQmBleDedupSlots; ++step) {
    const size_t idx = (start + step) & mask;
    if (!isBleSlotUsed(idx)) {
      *out_idx = idx;
      *out_found = false;
      return;
    }
    const QmBleDedupEntry& e = pool_->ble_entries[idx];
    const bool entry_random = (pool_->ble_meta[idx] & kBleMetaAddrRandom) != 0U;
    if (entry_random == is_random && memcmp(e.addr, addr, 6U) == 0) {
      *out_idx = idx;
      *out_found = true;
      return;
    }
    const uint32_t age = now_ms - e.last_reported_ms;
    if (!oldest_set || age > oldest_age || (age == oldest_age && idx < oldest_idx)) {
      oldest_age = age;
      oldest_idx = idx;
      oldest_set = true;
    }
  }

  // Table is 100% full (all 512 slots occupied) -> evict oldest last_reported_ms entry
  *out_idx = oldest_idx;
  *out_found = false;
}

bool ProtoQuartermaster::checkBleAdmissionHeap() const {
  return sys_.largestFreeBlockBytes() >= kBleMinLargestBlockBytes &&
         sys_.freeHeapBytes() >= kBleMinFreeHeapBytes;
}

bool ProtoQuartermaster::checkBleRuntimeHeap() const {
  return sys_.largestFreeBlockBytes() >= kBleRuntimeMinLargestBlockBytes &&
         sys_.freeHeapBytes() >= kBleRuntimeMinFreeHeapBytes;
}

void ProtoQuartermaster::teardownBleObserver() {
  ble_window_pending_ = false;
  ble_active_ = false;
  radio_.cancelBleScanWindow();
  radio_.stopBleObserver();
}

void ProtoQuartermaster::degradeBleLowMemory(PortId target) {
  teardownBleObserver();
  ble_disabled_low_mem_ = true;
  emitLog(target, "ble disabled: low memory");
}

void ProtoQuartermaster::tryActivateBleObserver(PortId target) {
  if (!radio_.supportsBleObserver()) {
    emitLog(target, "ble disabled: no psram");
    return;
  }
  if (ble_disabled_low_mem_ || !checkBleAdmissionHeap()) {
    if (!ble_disabled_low_mem_) {
      degradeBleLowMemory(target);
    }
    return;
  }
  if (!radio_.startBleObserver()) {
    if (!checkBleAdmissionHeap()) {
      degradeBleLowMemory(target);
    } else {
      teardownBleObserver();
      emitLog(target, "ble disabled: init failed");
    }
    return;
  }
  ble_active_ = true;
  if (!checkBleRuntimeHeap()) {
    degradeBleLowMemory(target);
  }
}

void ProtoQuartermaster::rebuildScanSlices() {
  memset(slices_, 0, sizeof(slices_));
  slice_count_ = 0U;
  slice_idx_ = 0U;

  const CountryRule* rule = findCountryRule(plan_.country);
  const CountryRule& eff_rule = rule ? *rule : radio_.currentCountry();

  ChannelBitmap act_bm{};
  ChannelBitmap pas_bm{};
  RadioCore::splitActivePassive(plan_.bitmap, eff_rule, act_bm, pas_bm);

  const uint16_t act_2g = RadioCore::bitmapHas2g(act_bm)
                              ? static_cast<uint16_t>(act_bm.ghz_2_channels & 0x7FFEU)
                              : 0U;
  const uint16_t pas_2g = RadioCore::bitmapHas2g(pas_bm)
                              ? static_cast<uint16_t>(pas_bm.ghz_2_channels & 0x7FFEU)
                              : 0U;
  const uint32_t act_5g = RadioCore::bitmapHas5g(act_bm)
                              ? (act_bm.ghz_5_channels & 0x1FFFFFFEUL)
                              : 0UL;
  const uint32_t pas_5g = RadioCore::bitmapHas5g(pas_bm)
                              ? (pas_bm.ghz_5_channels & 0x1FFFFFFEUL)
                              : 0UL;

  // Up to 5 bounded non-empty sub-scan slices:
  // 1. [2.4G Active], 2. [2.4G Passive], 3. [5G UNII-1/3 Active],
  // 4. [5G DFS UNII-2A/2C-Low Passive], 5. [5G DFS UNII-2C-High/UNII-4 Passive]
  if (act_2g != 0U) {
    slices_[slice_count_++] = QmScanSlice{ChannelBitmap{act_2g, 0x00000001UL}, false};
  }
  if (pas_2g != 0U) {
    slices_[slice_count_++] = QmScanSlice{ChannelBitmap{pas_2g, 0x00000001UL}, true};
  }
  if (act_5g != 0U) {
    slices_[slice_count_++] = QmScanSlice{ChannelBitmap{0x0001U, act_5g}, false};
  }
  const uint32_t pas_5g_low = pas_5g & kMask5gPasLow;
  if (pas_5g_low != 0UL) {
    slices_[slice_count_++] = QmScanSlice{ChannelBitmap{0x0001U, pas_5g_low}, true};
  }
  const uint32_t pas_5g_high = pas_5g & kMask5gPasHigh;
  if (pas_5g_high != 0UL) {
    slices_[slice_count_++] = QmScanSlice{ChannelBitmap{0x0001U, pas_5g_high}, true};
  }
  slices_cover_dual_band_ = ((act_2g | pas_2g) != 0U) && ((act_5g | pas_5g) != 0UL);
}

void ProtoQuartermaster::reset() {
  invalidateTiming();
  destroyHub();
  teardownBleObserver();
  radio_.abortSweepByOwner(ProtocolId::Quartermaster);
  if (arbiter_ && !hubCleanupPending()) {
    arbiter_->release(ProtocolId::Quartermaster);
  }
  pool_                   = nullptr;
  scratch_                = nullptr;
  active_port_            = kPortUsb;
  session_active_         = false;
  running_                = false;
  has_plan_               = false;
  memset(&plan_, 0, sizeof(plan_));
  memcpy(plan_.country, "01", 3);
  plan_.active_min_ms     = 30;
  plan_.active_max_ms     = 80;
  plan_.passive_ms        = 110;
  memset(slices_, 0, sizeof(slices_));
  slice_count_            = 0U;
  slice_idx_              = 0U;
  seq_                    = 0;
  lines_dropped_          = 0;
  sweeps_completed_       = 0;
  last_full_sweep_ms_     = 0;
  networks_reported_      = 0;
  devices_reported_       = 0;
  ble_window_start_ms_    = 0;
  last_host_line_ms_      = 0;
  last_status_ms_         = 0;
  last_hello_ms_          = 0;
  cycle_start_ms_         = 0;
  last_cycle_end_ms_      = 0;
  cycle_observed_count_   = 0;
  cycle_had_error_        = false;
  slices_cover_dual_band_ = false;
  has_completed_cycle_    = false;
  sweep_pending_          = false;
  ble_active_             = false;
  ble_window_pending_     = false;
  ble_disabled_low_mem_   = false;
  reset_note_emitted_     = false;
}

void ProtoQuartermaster::onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) {
  invalidateTiming();
  destroyHub();
  active_port_ = port;
  session_active_ = true;
  ble_disabled_low_mem_ = false;
  const uintptr_t addr = reinterpret_cast<uintptr_t>(scratch_pool);
  const bool aligned = (addr % alignof(QmScratchPoolLayout)) == 0U &&
                       (addr % alignof(QmHub)) == 0U;
  if (scratch_pool && aligned &&
      pool_bytes >= sizeof(QmScratchPoolLayout) &&
      pool_bytes >= sizeof(QmHub)) {
    scratch_ = scratch_pool;
    pool_ = static_cast<QmScratchPoolLayout*>(scratch_pool);
    clearPool();
  } else {
    scratch_ = nullptr;
    pool_ = nullptr;
  }
}

void ProtoQuartermaster::onSessionExit() {
  stopSession();
  ble_disabled_low_mem_ = false;
  pool_ = nullptr;
  scratch_ = nullptr;
}

void ProtoQuartermaster::stopSession() {
  invalidateTiming();
  destroyHub();
  teardownBleObserver();
  if (ble_disabled_low_mem_ && checkBleAdmissionHeap()) {
    ble_disabled_low_mem_ = false;
  }
  radio_.abortSweepByOwner(ProtocolId::Quartermaster);
  sweep_pending_ = false;
  slice_idx_ = 0U;
  running_ = false;
  session_active_ = false;
  if (arbiter_ && !hubCleanupPending()) {
    arbiter_->release(ProtocolId::Quartermaster);
  }
}

uint8_t ProtoQuartermaster::computeXor(const char* data, size_t len) {
  uint8_t x = 0;
  for (size_t i = 0; i < len; ++i) {
    x ^= static_cast<uint8_t>(data[i]);
  }
  return x;
}

bool ProtoQuartermaster::verifyOptionalChecksum(const char* line,
                                                size_t len,
                                                size_t* out_body_len) {
  if (!line || len == 0) return false;
  const char* star = nullptr;
  for (size_t i = 0; i < len; ++i) {
    if (line[i] == '*') {
      star = line + i;
      break;
    }
  }
  if (!star) {
    if (out_body_len) *out_body_len = len;
    return true;
  }
  const size_t body_len = static_cast<size_t>(star - line);
  if (body_len < 1U || len != body_len + 3U) {
    return false;
  }
  const int hi = hexNibble(star[1]);
  const int lo = hexNibble(star[2]);
  if (hi < 0 || lo < 0) {
    return false;
  }
  // NMEA XOR over bytes strictly after '#' and before '*'
  const uint8_t expected = computeXor(line + 1, body_len - 1U);
  const uint8_t got = static_cast<uint8_t>((hi << 4) | lo);
  if (expected != got) {
    return false;
  }
  if (out_body_len) *out_body_len = body_len;
  return true;
}

void ProtoQuartermaster::sanitizeFreeText(const char* in, char* out, size_t out_cap) {
  if (!out || out_cap == 0) return;
  size_t w = 0;
  if (in) {
    for (size_t i = 0; in[i] != '\0' && w + 1 < out_cap; ++i) {
      const uint8_t c = static_cast<uint8_t>(in[i]);
      if (c < 0x20U || c > 0x7EU || c == ',' || c == '*') {
        out[w++] = '_';
      } else {
        out[w++] = static_cast<char>(c);
      }
    }
  }
  out[w] = '\0';
}

void ProtoQuartermaster::encodeHexLower(const uint8_t* in, size_t in_len, char* out, size_t out_cap) {
  static const char kHex[] = "0123456789abcdef";
  size_t w = 0;
  for (size_t i = 0; i < in_len && (w + 2) < out_cap; ++i) {
    out[w++] = kHex[(in[i] >> 4) & 0x0FU];
    out[w++] = kHex[in[i] & 0x0FU];
  }
  if (out_cap > 0) {
    out[w] = '\0';
  }
}

bool ProtoQuartermaster::parseHexU32(const char* s, uint32_t* out) {
  if (!s || *s == '\0' || !out) return false;
  uint32_t v = 0;
  size_t digits = 0;
  while (*s != '\0') {
    const int n = hexNibble(*s++);
    if (n < 0 || digits >= 8) return false;
    v = (v << 4) | static_cast<uint32_t>(n);
    digits++;
  }
  *out = v;
  return digits > 0;
}

bool ProtoQuartermaster::parseDecU32(const char* s, uint32_t* out) {
  return fmt::parseStrictUint(s, out);
}

bool ProtoQuartermaster::isAllowedC5LedGpio(int gpio) {
  LedConfig cfg;
  cfg.kind = LedKind::Gpio;
  cfg.gpio = (gpio >= -128 && gpio <= 127) ? static_cast<int8_t>(gpio) : static_cast<int8_t>(-1);
  cfg.active_low = false;
  return SettingsStore::isValidLedConfig(cfg);
}

bool ProtoQuartermaster::sendFramed(PortId target, const char* body_without_at_and_star) {
  // Final wire line: "@" + body + "*HH\n" <= 240 bytes
  const size_t body_len = strlen(body_without_at_and_star);
  // Reserve 1('@') + 3('*HH') + 1('\n') = 5 bytes -> max body_len = 235
  if (body_len > (kC5cMaxLineBytes - 5U)) {
    lines_dropped_++;
    return false;
  }
  const size_t safe_len = body_len;

  char wire[kC5cMaxLineBytes + 1];
  wire[0] = '@';
  memcpy(wire + 1, body_without_at_and_star, safe_len);
  const uint8_t x = computeXor(wire + 1, safe_len);
  snprintf(wire + 1 + safe_len, 5, "*%02X\n", static_cast<unsigned>(x));
  const size_t total_len = 1U + safe_len + 4U;

  if (!transport_.writeLinePort(target, wire, total_len)) {
    lines_dropped_++;
    return false;
  }
  return true;
}

void ProtoQuartermaster::emitIdentity(PortId target,
                                                const uint8_t factory_mac[6],
                                                const char factory_hex12[13]) {
  uint8_t legacy_mac[6] = {0};
  sys_.getLegacyEui64Mac(legacy_mac);
  bool non_zero = false;
  for (size_t i = 0U; i < 6U; ++i) {
    if (legacy_mac[i] != 0U) {
      non_zero = true;
      break;
    }
  }
  if (!non_zero) memcpy(legacy_mac, factory_mac, 6U);
  char legacy_hex12[13];
  formatNodeIdLower(legacy_mac, legacy_hex12);

  // @I,1,<factory12>,<legacy12>,efuse6*HH (emitted immediately before @H, never increments seq_)
  char ibody[kC5cMaxLineBytes];
  snprintf(ibody, sizeof(ibody), "I,1,%s,%s,efuse6", factory_hex12, legacy_hex12);
  sendFramed(target, ibody);
}

void ProtoQuartermaster::emitHello(PortId target) {
  syncHubWithHal();
  uint8_t mac[6];
  char node_id[13];
  sys_.getFactoryMac(mac);
  formatNodeIdLower(mac, node_id);

  emitIdentity(target, mac, node_id);

  char caps_buf[80];
  if (radio_.supportsBleObserver() && !ble_disabled_low_mem_) {
    snprintf(caps_buf, sizeof(caps_buf), "%s+ble", C5C_QM_CAPABILITIES);
  } else {
    snprintf(caps_buf, sizeof(caps_buf), "%s", C5C_QM_CAPABILITIES);
  }
  if (radio_.qmHubHal()) {
    strncat(caps_buf, "+espnow+hub", sizeof(caps_buf) - strlen(caps_buf) - 1U);
    if (hub_ && hub_->isHub()) {
      strncat(caps_buf, "+coord1", sizeof(caps_buf) - strlen(caps_buf) - 1U);
    }
  }
  strncat(caps_buf, "+obsclock1", sizeof(caps_buf) - strlen(caps_buf) - 1U);

  // @H has 11 fields after type letter:
  // 1,node_id,fw,chip_rev,flash_mb,psram_mb,board,capabilities,country,plan_ver,state
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "H,1,%s,%s,%s,%u,%u,%s,%s,%s,%lu,%s",
           node_id,
           C5C_FW_VERSION,
           sys_.chipRevisionStr(),
           static_cast<unsigned>(C5C_FLASH_MB),
           static_cast<unsigned>(C5C_PSRAM_MB),
           C5C_QM_BOARD_NAME,
           caps_buf,
           plan_.country,
           static_cast<unsigned long>(has_plan_ ? plan_.version : 0UL),
           (hub_ ? hub_->running() : running_) ? "run" : "idle");
  sendFramed(target, body);
  last_hello_ms_ = sys_.millisNow();
}

bool ProtoQuartermaster::emitHubRecord(char kind, const char* fields, bool sequenced) {
  char body[kC5cMaxLineBytes];
  const int n = sequenced
      ? snprintf(body, sizeof(body), "%c,%lu,%s", kind,
                 static_cast<unsigned long>(seq_), fields)
      : snprintf(body, sizeof(body), "%c,%s", kind, fields);
  if (n < 0 || static_cast<size_t>(n) > kC5cMaxLineBytes - 5U) return false;
  if (!sendFramed(active_port_, body)) return false;
  if (sequenced) ++seq_;
  return true;
}

void ProtoQuartermaster::destroyHub() {
  if (!hub_) return;
  invalidateTiming();
  hub_->~QmHub();
  hub_ = nullptr;
  pool_ = static_cast<QmScratchPoolLayout*>(scratch_);
  clearPool();
}

void ProtoQuartermaster::syncHubWithHal() {
  if (!hub_ || !hub_->isHub()) return;
  IQmHubHal* hal = radio_.qmHubHal();
  if (!hal || !hal->isActive()) {
    destroyHub();
    if (arbiter_ && !hubCleanupPending()) arbiter_->release(ProtocolId::Quartermaster);
  }
}

bool ProtoQuartermaster::handleHubCommand(PortId target, const char* cmd,
                                          const char* args, uint32_t now_ms) {
  syncHubWithHal();
  const bool entering = fmt::strEqZ(cmd, "HUB") && !hub_;
  if (entering) {
    IQmHubHal* hal = radio_.qmHubHal();
    if (!hal || !scratch_) {
      emitAck(target, cmd, false, hal ? "memory" : "unsupported");
      return true;
    }
    QmHubResult validation{};
    if (!QmHub::validateHubArguments(args, validation)) {
      emitAck(target, cmd, false, validation.detail);
      return true;
    }
    if (arbiter_ && !arbiter_->acquire(ProtocolId::Quartermaster, RadioPriority::ForegroundSession)) {
      emitAck(target, cmd, false, "busy");
      return true;
    }
    teardownBleObserver();
    invalidateTiming();
    radio_.abortSweep();
    sweep_pending_ = false;
    running_ = false;
    slice_idx_ = 0U;
    if (!radio_.ensureRadioAwake()) {
      if (arbiter_) arbiter_->release(ProtocolId::Quartermaster);
      emitAck(target, cmd, false, "radio");
      return true;
    }
    pool_ = nullptr;
    hub_ = new (scratch_) QmHub(*hal, *this);
    hub_->setCountry(plan_.country);
  }
  if (!hub_) {
    if (fmt::strEqZ(cmd, "USB")) {
      if (args && *args) emitAck(target, cmd, false, "args");
      else {
        const bool was_pending = hubCleanupPending();
        if (was_pending) radio_.qmHubHal()->end();
        const bool clean = !hubCleanupPending();
        if (was_pending && clean && !running_ && arbiter_) {
          arbiter_->release(ProtocolId::Quartermaster);
        }
        emitAck(target, cmd, clean, clean ? "" : "busy");
      }
      return true;
    }
    return false;
  }
  hub_->noteHost(now_ms);
  QmHubResult result{};
  const bool handled = hub_->command(cmd, args, now_ms, result);
  if (handled) {
    if (result.ok && (fmt::strEqZ(cmd, "START") || fmt::strEqZ(cmd, "STOP") ||
                      fmt::strEqZ(cmd, "USB") || fmt::strEqZ(cmd, "HUB"))) invalidateTiming();
    if (!fmt::strEqZ(cmd, "COORD") || !result.ok)
      emitAck(target, cmd, result.ok, result.detail);
    if (!hub_->isHub()) {
      destroyHub();
      if (arbiter_ && !hubCleanupPending()) arbiter_->release(ProtocolId::Quartermaster);
    } else {
      hub_->tick(now_ms);
    }
  }
  return handled;
}

void ProtoQuartermaster::emitAck(PortId target, const char* cmd, bool ok, const char* detail) {
  char safe_cmd[24];
  char safe_detail[80];
  sanitizeFreeText(cmd, safe_cmd, sizeof(safe_cmd));
  sanitizeFreeText(detail ? detail : "", safe_detail, sizeof(safe_detail));

  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body), "A,%lu,%s,%s,%s",
           static_cast<unsigned long>(seq_++),
           safe_cmd,
           ok ? "ok" : "err",
           safe_detail);
  sendFramed(target, body);
}

void ProtoQuartermaster::emitLog(PortId target, const char* note) {
  char safe_note[160];
  sanitizeFreeText(note, safe_note, sizeof(safe_note));
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body), "L,%lu,%s",
           static_cast<unsigned long>(seq_++),
           safe_note);
  sendFramed(target, body);
}

void ProtoQuartermaster::emitStatus(PortId target, uint32_t now_ms) {
  // @S: seq,uptime_ms,sweeps,last_sweep_ms,networks_reported,devices_reported,lines_dropped,plan_ver,free_heap,state
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "S,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%s",
           static_cast<unsigned long>(seq_++),
           static_cast<unsigned long>(now_ms),
           static_cast<unsigned long>(sweeps_completed_),
           static_cast<unsigned long>(last_full_sweep_ms_),
           static_cast<unsigned long>(networks_reported_),
           static_cast<unsigned long>(devices_reported_),
           static_cast<unsigned long>(lines_dropped_),
           static_cast<unsigned long>(has_plan_ ? plan_.version : 0UL),
           static_cast<unsigned long>(sys_.freeHeapBytes()),
           running_ ? "run" : "idle");
  sendFramed(target, body);
  last_status_ms_ = now_ms;
}

void ProtoQuartermaster::emitBleSightingIfDue(PortId target,
                                              const RawBleObservation& obs,
                                              uint32_t emit_ms) {
  bool should_report = false;
  bool found = false;
  size_t dedup_idx = 0U;

  if (pool_) {
    lookupBleDedupSlot(obs.addr, obs.addr_type, emit_ms, &dedup_idx, &found);
    if (!found) {
      should_report = true;
    } else {
      const QmBleDedupEntry& st = pool_->ble_entries[dedup_idx];
      const uint8_t meta = pool_->ble_meta[dedup_idx];
      if (obs.rssi > st.strongest_rssi) {
        should_report = true;
      } else if (obs.rssi < st.weakest_rssi && obs.rssi >= kC5cQmWeakFloorDbm) {
        should_report = true;
      } else if ((emit_ms - st.last_reported_ms) >= kC5cQmReReportMs) {
        should_report = true;
      } else if (obs.name_len > 0U && (meta & kBleMetaReportedName) == 0U) {
        should_report = true;
      } else if (obs.has_mfg_id && (meta & kBleMetaReportedMfg) == 0U) {
        should_report = true;
      }
    }
  } else {
    should_report = true;
  }

  if (!should_report) return;

  char addr_str[18];
  formatMacUpper(obs.addr, addr_str);
  char mfg_str[5];
  if (obs.has_mfg_id) {
    snprintf(mfg_str, sizeof(mfg_str), "%04x", static_cast<unsigned>(obs.mfg_id));
  } else {
    mfg_str[0] = '\0';
  }
  const size_t safe_name_len = (obs.name_len <= kBleMaxNameBytes) ? obs.name_len : kBleMaxNameBytes;
  char name_hex[kBleMaxNameBytes * 2U + 1U];
  encodeHexLower(obs.name, safe_name_len, name_hex, sizeof(name_hex));

  const uint32_t age_delta = emit_ms - obs.seen_ms;
  const uint32_t age_ms = (age_delta < 0x80000000UL) ? age_delta : 0UL;

  // @B: seq,age_ms,addr,addr_type,rssi,flags_hex,mfg_id_4hex_or_empty,name_hex
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "B,%lu,%lu,%s,%u,%d,%x,%s,%s",
           static_cast<unsigned long>(seq_++),
           static_cast<unsigned long>(age_ms),
           addr_str,
           static_cast<unsigned>(obs.addr_type != 0U ? 1U : 0U),
           static_cast<int>(obs.rssi),
           static_cast<unsigned>(obs.flags),
           mfg_str,
           name_hex);
  if (sendFramed(target, body)) {
    if (!found || !pool_) {
      devices_reported_++;
    }
    if (pool_) {
      QmBleDedupEntry& st = pool_->ble_entries[dedup_idx];
      if (!found) {
        markBleSlotUsed(dedup_idx);
        memcpy(st.addr, obs.addr, 6U);
        st.strongest_rssi = obs.rssi;
        st.weakest_rssi = obs.rssi;
        // Clear any stale metadata bits from an evicted slot before writing new flags
        pool_->ble_meta[dedup_idx] = (obs.addr_type != 0U) ? kBleMetaAddrRandom : 0U;
      } else {
        if (obs.rssi > st.strongest_rssi) st.strongest_rssi = obs.rssi;
        if (obs.rssi < st.weakest_rssi) st.weakest_rssi = obs.rssi;
      }
      if (obs.name_len > 0U) {
        pool_->ble_meta[dedup_idx] |= kBleMetaReportedName;
      }
      if (obs.has_mfg_id) {
        pool_->ble_meta[dedup_idx] |= kBleMetaReportedMfg;
      }
      st.last_reported_ms = emit_ms;
    }
  }
}

void ProtoQuartermaster::drainAndEmitBleObservations(uint32_t emit_ms) {
  if (!ble_active_) return;
  RawBleObservation buf[8];
  for (uint8_t round = 0U; round < 4U; ++round) {
    const size_t n = radio_.drainBleObservations(buf, 8U);
    if (n == 0U) break;
    for (size_t i = 0U; i < n; ++i) {
      emitBleSightingIfDue(active_port_, buf[i], emit_ms);
    }
    if (n < 8U) break;
  }
  if (active_port_ == kPortUart1 && transport_.isUartTxAttached()) {
    transport_.uartTxFlush();
  }
}

void ProtoQuartermaster::emitSightingIfDue(PortId target,
                                           const ApRecord& ap,
                                           const ApObservationInterval& interval,
                                           uint32_t emit_ms) {
  bool should_report = false;
  bool found = false;
  size_t dedup_idx = 0U;

  if (pool_) {
    lookupWifiDedupSlot(ap.bssid, emit_ms, &dedup_idx, &found);
    if (!found) {
      should_report = true;
    } else {
      const QmWifiDedupEntry& st = pool_->wifi_entries[dedup_idx];
      if (ap.rssi > st.strongest_rssi) {
        should_report = true;
      } else if (ap.rssi < st.weakest_rssi && ap.rssi >= kC5cQmWeakFloorDbm) {
        should_report = true;
      } else if ((emit_ms - st.last_reported_ms) >= kC5cQmReReportMs) {
        should_report = true;
      }
    }
  } else {
    // Safe fallback if invoked without an attached SessionScratchPool
    should_report = true;
  }

  if (!should_report) return;

  char bssid[18];
  formatMacUpper(ap.bssid, bssid);
  char ssid_hex[65];
  encodeHexLower(ap.ssid, ap.ssid_len, ssid_hex, sizeof(ssid_hex));

  const uint32_t age_delta = emit_ms - ap.last_seen_ms;
  const uint32_t age_ms = (age_delta < 0x80000000UL) ? age_delta : 0UL;
  const uint16_t freq = channelToFrequencyMhz(ap.channel);

  // @W: seq,age_ms,BSSID,RSSI,channel,freq_mhz,auth,pairwise,group,flags_hex,ssid_hex
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "W,%lu,%lu,%s,%d,%u,%u,%u,%u,%u,%x,%s",
           static_cast<unsigned long>(seq_++),
           static_cast<unsigned long>(age_ms),
           bssid,
           static_cast<int>(ap.rssi),
           static_cast<unsigned>(ap.channel),
           static_cast<unsigned>(freq),
           static_cast<unsigned>(ap.auth),
           static_cast<unsigned>(ap.pairwise_cipher),
           static_cast<unsigned>(ap.group_cipher),
           static_cast<unsigned>(ap.flags),
           ssid_hex);
  char timed[kC5cMaxLineBytes];
  const char* record = body;
  if (timing_session_[0] && interval.known() && age_delta < 0x80000000UL &&
      interval.earliest_ms - timing_started_ms_ < 0x80000000UL &&
      emit_ms - (interval.earliest_ms + interval.span_ms - 1U) < 0x80000000UL) {
    const int size = snprintf(timed, sizeof(timed), "O,1,%s,%08lx,%08lx,%08lx,%s",
        timing_session_, static_cast<unsigned long>(timing_boot_),
        static_cast<unsigned long>(interval.earliest_ms),
        static_cast<unsigned long>(interval.earliest_ms + interval.span_ms), body);
    if (size < 0 || static_cast<size_t>(size) > kC5cMaxLineBytes - 5U) {
      ++lines_dropped_;
      return;
    }
    record = timed;
  }
  if (sendFramed(target, record)) {
    networks_reported_++;
    if (pool_) {
      QmWifiDedupEntry& st = pool_->wifi_entries[dedup_idx];
      if (!found) {
        markWifiSlotUsed(dedup_idx);
        memcpy(st.bssid, ap.bssid, 6U);
        st.strongest_rssi = ap.rssi;
        st.weakest_rssi = ap.rssi;
      } else {
        if (ap.rssi > st.strongest_rssi) st.strongest_rssi = ap.rssi;
        if (ap.rssi < st.weakest_rssi) st.weakest_rssi = ap.rssi;
      }
      st.last_reported_ms = emit_ms;
    }
  }
}

void ProtoQuartermaster::invalidateTiming() {
  timing_session_[0] = '\0';
  timing_started_ms_ = 0U;
}

void ProtoQuartermaster::handleClock(PortId target, const char* args) {
  if (!args || strlen(args) != 33U || args[16] != ',' ||
      !timingToken(args) || !timingToken(args + 17U)) {
    emitAck(target, "CLOCK", false, "args");
    return;
  }
  if (timing_boot_ == 0U) timing_boot_ = radio_.randomU32();
  if (timing_boot_ == 0U) {
    emitAck(target, "CLOCK", false, "clock");
    return;
  }
  char session[17];
  memcpy(session, args, 16U); session[16] = '\0';
  const bool changed = strcmp(timing_session_, session) != 0;
  if (changed) invalidateTiming();
  // This sample is made while processing the correlated request. Queues retain
  // the frozen value; they cannot make a delayed reply look freshly sampled.
  const uint32_t sampled_ms = sys_.millisNow();
  char response[96];
  snprintf(response, sizeof(response), "T,1,%s,%s,%08lx,%08lx", session, args + 17U,
           static_cast<unsigned long>(timing_boot_), static_cast<unsigned long>(sampled_ms));
  if (sendFramed(target, response) && changed) {
    memcpy(timing_session_, session, sizeof(timing_session_));
    timing_started_ms_ = sampled_ms;
  }
}

void ProtoQuartermaster::handlePlan(PortId target, const char* args) {
  // #PLAN,version,country,bm2_hex,bm5_hex,active_min,active_max,passive,ble
  const char* fields[8] = {nullptr};
  char copy[kC5cMaxLineBytes];
  const size_t alen = args ? strlen(args) : 0;
  if (alen == 0 || alen >= sizeof(copy)) {
    emitAck(target, "PLAN", false, "args");
    return;
  }
  memcpy(copy, args, alen + 1);

  int count = 0;
  char* p = copy;
  while (count < 8) {
    fields[count++] = p;
    char* comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
    if (count == 8) {
      emitAck(target, "PLAN", false, "args");
      return;
    }
  }
  if (count != 8) {
    emitAck(target, "PLAN", false, "args");
    return;
  }

  uint32_t ver = 0;
  if (!parseDecU32(fields[0], &ver) || ver < 1U) {
    emitAck(target, "PLAN", false, "version");
    return;
  }

  const CountryRule* rule = findCountryRule(fields[1]);
  if (!rule) {
    emitAck(target, "PLAN", false, "country");
    return;
  }

  uint32_t bm2_raw = 0;
  uint32_t bm5_raw = 0;
  if (!parseHexU32(fields[2], &bm2_raw) || !parseHexU32(fields[3], &bm5_raw) ||
      bm2_raw > 0xFFFFU || (bm2_raw & 0x8000U) != 0U || (bm5_raw & 0xE0000000UL) != 0UL) {
    emitAck(target, "PLAN", false, "bitmap");
    return;
  }
  ChannelBitmap bm;
  bm.ghz_2_channels = static_cast<uint16_t>(bm2_raw);
  bm.ghz_5_channels = bm5_raw;

  ChannelBitmap act_bm, pas_bm;
  RadioCore::splitActivePassive(bm, *rule, act_bm, pas_bm);
  const uint32_t effective_2g = (act_bm.ghz_2_channels | pas_bm.ghz_2_channels) & 0x7FFEU;
  const uint32_t effective_5g = (act_bm.ghz_5_channels | pas_bm.ghz_5_channels) & 0x1FFFFFFEUL;
  // A specific assignment must be applied exactly. The zero wildcard remains
  // country-limited, and bit zero deliberately disables that whole band.
  if (((bm2_raw & 1U) == 0U && bm2_raw != 0U && effective_2g != bm2_raw) ||
      ((bm5_raw & 1U) == 0U && bm5_raw != 0U && effective_5g != bm5_raw)) {
    emitAck(target, "PLAN", false, "country");
    return;
  }

  uint32_t act_min = 0, act_max = 0, pas_ms = 0, ble = 0;
  if (!parseDecU32(fields[4], &act_min) ||
      !parseDecU32(fields[5], &act_max) ||
      !parseDecU32(fields[6], &pas_ms) ||
      act_min > 1500U || act_max < 1U || act_max > 1500U || act_max < act_min ||
      pas_ms < 1U || pas_ms > 1500U) {
    emitAck(target, "PLAN", false, "time");
    return;
  }

  if (!parseDecU32(fields[7], &ble) || (ble != 0U && ble != 1U)) {
    emitAck(target, "PLAN", false, "ble");
    return;
  }

  // Stop any in-flight scan (including a preempted background Evil slice) and teardown BLE only after validation
  invalidateTiming();
  teardownBleObserver();
  if (radio_.isSweepInProgress()) {
    radio_.abortSweep();
  }
  sweep_pending_ = false;
  has_completed_cycle_ = false;

  plan_.version       = ver;
  memcpy(plan_.country, rule->cc, 3);
  plan_.bitmap        = bm;
  plan_.active_min_ms = static_cast<uint16_t>(act_min);
  plan_.active_max_ms = static_cast<uint16_t>(act_max);
  plan_.passive_ms    = static_cast<uint16_t>(pas_ms);
  plan_.ble_requested = (ble == 1U);
  has_plan_           = true;

  radio_.setCountry(plan_.country);
  radio_.clearApTable();
  clearPool();
  rebuildScanSlices();

  char ver_buf[16];
  snprintf(ver_buf, sizeof(ver_buf), "%lu", static_cast<unsigned long>(ver));
  emitAck(target, "PLAN", true, ver_buf);
  if (plan_.ble_requested) {
    if (!radio_.supportsBleObserver()) {
      emitLog(target, "ble disabled: no psram");
    } else if (!checkBleAdmissionHeap()) {
      if (!ble_disabled_low_mem_) {
        degradeBleLowMemory(target);
      }
    } else {
      ble_disabled_low_mem_ = false;
      if (running_) {
        // Only initialize NimBLE while actively scanning (idle stays strictly 0 host/heap allocation)
        tryActivateBleObserver(target);
      }
    }
  }
}

void ProtoQuartermaster::handleIdent(PortId target, const char* args) {
  uint32_t sec = 5;
  if (args && *args != '\0') {
    if (!parseDecU32(args, &sec) || sec < 1U || sec > 60U) {
      emitAck(target, "IDENT", false, "seconds");
      return;
    }
  }
  sys_.setLedIdent(static_cast<uint16_t>(sec));
  char buf[16];
  snprintf(buf, sizeof(buf), "%lu", static_cast<unsigned long>(sec));
  emitAck(target, "IDENT", true, buf);
}

void ProtoQuartermaster::handleLed(PortId target, const char* args) {
#if C5C_QM_LOCK_LED_NONE
  if (!args || !fmt::strEqZ(args, "none")) {
    emitAck(target, "LED", false, "gpio");
    return;
  }
#endif
  if (!args || *args == '\0') {
    emitAck(target, "LED", false, "args");
    return;
  }
  char copy[64];
  const size_t alen = strlen(args);
  if (alen >= sizeof(copy)) {
    emitAck(target, "LED", false, "args");
    return;
  }
  memcpy(copy, args, alen + 1);

  char* parts[4] = {nullptr};
  int count = 0;
  char* p = copy;
  while (count < 4) {
    parts[count++] = p;
    char* comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }

  LedConfig cfg;
  cfg.kind = LedKind::None;
  cfg.gpio = -1;
  cfg.active_low = false;

  if (fmt::strEqZ(parts[0], "none")) {
    if (count != 1) {
      emitAck(target, "LED", false, "args");
      return;
    }
  } else if (fmt::strEqZ(parts[0], "gpio") || fmt::strEqZ(parts[0], "ws2812")) {
    if (count < 2 || count > 3) {
      emitAck(target, "LED", false, "args");
      return;
    }
    uint32_t pin = 0;
    if (!parseDecU32(parts[1], &pin) || !isAllowedC5LedGpio(static_cast<int>(pin))) {
      emitAck(target, "LED", false, "gpio");
      return;
    }
    bool act_low = false;
    if (count == 3) {
      if (fmt::strEqZ(parts[2], "1")) act_low = true;
      else if (fmt::strEqZ(parts[2], "0")) act_low = false;
      else {
        emitAck(target, "LED", false, "active_low");
        return;
      }
    }
    cfg.kind = fmt::strEqZ(parts[0], "gpio") ? LedKind::Gpio : LedKind::Ws2812;
    cfg.gpio = static_cast<int8_t>(pin);
    cfg.active_low = (cfg.kind == LedKind::Gpio) ? act_low : false;
  } else {
    emitAck(target, "LED", false, "kind");
    return;
  }

  if (!SettingsStore::isValidLedConfig(cfg)) {
    emitAck(target, "LED", false, "gpio");
    return;
  }

  if (settings_) {
    const C5cSettings prev_settings = settings_->data();
    const bool prev_dirty = settings_->isDirty();
    C5cSettings next = prev_settings;
    SettingsStore::setLedConfig(next, cfg);

    if (settings_->hasHal()) {
      // Persist cfg_v2 first so hardware GPIO & legacy NVS are never mutated if v2 storage fails.
      if (!settings_->apply(next, true)) {
        settings_->rollbackInMemory(prev_settings, prev_dirty);
        emitAck(target, "LED", false, "storage");
        return;
      }
      if (!sys_.saveLedConfig(cfg)) {
        if (!settings_->apply(prev_settings, true)) {
          settings_->rollbackInMemory(prev_settings, prev_dirty);
        }
        emitAck(target, "LED", false, "storage");
        return;
      }
    } else {
      if (!sys_.saveLedConfig(cfg)) {
        emitAck(target, "LED", false, "storage");
        return;
      }
      if (!settings_->apply(next, false)) {
        settings_->rollbackInMemory(prev_settings, prev_dirty);
        emitAck(target, "LED", false, "storage");
        return;
      }
    }
  } else if (!sys_.saveLedConfig(cfg)) {
    emitAck(target, "LED", false, "storage");
    return;
  }
  emitAck(target, "LED", true, "");
}

void ProtoQuartermaster::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  (void)effect;
  if (!ctx.line || ctx.len < 2 || ctx.line[0] != '#') {
    return;
  }

  active_port_ = ctx.port;
  session_active_ = true;
  const uint32_t now = (ctx.now_ms != 0U) ? ctx.now_ms : sys_.millisNow();
  last_host_line_ms_ = now;

  if (!reset_note_emitted_) {
    reset_note_emitted_ = true;
    const char* rnote = sys_.resetReasonNote();
    if (rnote && *rnote != '\0') {
      emitLog(ctx.port, rnote);
    }
  }

  // Extract command token early so checksum error can still quote <command>
  size_t cmd_end = 1;
  while (cmd_end < ctx.len && ctx.line[cmd_end] != ',' && ctx.line[cmd_end] != '*') {
    cmd_end++;
  }
  char cmd[24];
  const size_t clen = ((cmd_end - 1U) < (sizeof(cmd) - 1U)) ? (cmd_end - 1U) : (sizeof(cmd) - 1U);
  memcpy(cmd, ctx.line + 1, clen);
  cmd[clen] = '\0';

  size_t body_len = 0;
  if (!verifyOptionalChecksum(ctx.line, ctx.len, &body_len)) {
    emitAck(ctx.port, cmd, false, "checksum");
    return;
  }

  char body[kC5cMaxLineBytes];
  if (body_len >= sizeof(body)) {
    emitAck(ctx.port, cmd, false, "args");
    return;
  }
  memcpy(body, ctx.line, body_len);
  body[body_len] = '\0';

  const char* args = nullptr;
  if (cmd_end < body_len && body[cmd_end] == ',') {
    args = body + cmd_end + 1;
  }

  if (fmt::strEqZ(cmd, "CHANMASK")) {
    // Read the policy table only. Do not set the country, modify PLAN, acquire
    // the radio, or pass this local-radio query through the hub command path.
    if (body_len != 12U || !args || args[0] == '\0' || args[1] == '\0' || args[2] != '\0') {
      emitAck(ctx.port, "CHANMASK", false, "args");
      return;
    }
    const CountryRule* rule = findCountryRule(args);
    if (!rule) {
      emitAck(ctx.port, "CHANMASK", false, "country");
      return;
    }
    const ChannelBitmap allowed = RadioCore::bitmapForBand(BandMode::All, *rule);
    char detail[24];
    snprintf(detail, sizeof(detail), "1:%s:%04x:%08lx", rule->cc,
             static_cast<unsigned>(allowed.ghz_2_channels & 0x7FFEU),
             static_cast<unsigned long>(allowed.ghz_5_channels & 0x1FFFFFFEUL));
    emitAck(ctx.port, "CHANMASK", true, detail);
    return;
  }

  if (fmt::strEqZ(cmd, "CLOCK")) {
    syncHubWithHal();
    if (hub_) hub_->noteHost(sys_.millisNow());
    handleClock(ctx.port, args);
    return;
  }
  if (handleHubCommand(ctx.port, cmd, args, now)) return;

  if (fmt::strEqZ(cmd, "HELLO")) {
    emitAck(ctx.port, "HELLO", true, "");
    emitHello(ctx.port);
    if (hub_) { hub_->requestReport(); hub_->tick(now); }
  } else if (fmt::strEqZ(cmd, "PLAN")) {
    handlePlan(ctx.port, args);
  } else if (fmt::strEqZ(cmd, "START")) {
    if (hubCleanupPending()) {
      emitAck(ctx.port, "START", false, "busy");
      return;
    }
    if (arbiter_ && !arbiter_->acquire(ProtocolId::Quartermaster, RadioPriority::ForegroundSession)) {
      running_ = false;
      emitAck(ctx.port, "START", false, "busy");
      return;
    }
    teardownBleObserver();
    invalidateTiming();
    radio_.abortSweep();
    sweep_pending_ = false;
    // Always re-apply QM's active country rule even if has_plan_==true (guards against another
    // protocol mutating RadioCore::country_ while QM was idle between sessions).
    radio_.setCountry(plan_.country);
    if (!has_plan_) {
      plan_.bitmap = RadioCore::bitmapForBand(BandMode::All, radio_.currentCountry());
      plan_.active_min_ms = 30;
      plan_.active_max_ms = 80;
      plan_.passive_ms    = 110;
      plan_.ble_requested = false;
    }
    radio_.clearApTable();
    clearPool();
    rebuildScanSlices();
    running_ = true;
    last_status_ms_ = now;
    last_cycle_end_ms_ = 0;
    has_completed_cycle_ = false;
    emitAck(ctx.port, "START", true, "");
    if (has_plan_ && plan_.ble_requested && radio_.supportsBleObserver()) {
      if (ble_disabled_low_mem_ && checkBleAdmissionHeap()) {
        ble_disabled_low_mem_ = false;
      }
      tryActivateBleObserver(ctx.port);
    }
  } else if (fmt::strEqZ(cmd, "STOP")) {
    invalidateTiming();
    teardownBleObserver();
    if (ble_disabled_low_mem_ && checkBleAdmissionHeap()) {
      ble_disabled_low_mem_ = false;
    }
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    slice_idx_ = 0U;
    running_ = false;
    if (arbiter_ && !hubCleanupPending()) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitAck(ctx.port, "STOP", true, "");
  } else if (fmt::strEqZ(cmd, "IDENT")) {
    handleIdent(ctx.port, args);
  } else if (fmt::strEqZ(cmd, "LED")) {
    handleLed(ctx.port, args);
  } else if (fmt::strEqZ(cmd, "BOOTLOADER")) {
    destroyHub();
    teardownBleObserver();
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    slice_idx_ = 0U;
    running_ = false;
    if (arbiter_ && !hubCleanupPending()) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitAck(ctx.port, "BOOTLOADER", true, "");
    if (ctx.port == kPortUart1) transport_.uartTxFlush();
    sys_.requestBootloader();
  } else if (fmt::strEqZ(cmd, "REBOOT")) {
    destroyHub();
    teardownBleObserver();
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    slice_idx_ = 0U;
    running_ = false;
    if (arbiter_ && !hubCleanupPending()) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitAck(ctx.port, "REBOOT", true, "");
    if (ctx.port == kPortUart1) transport_.uartTxFlush();
    sys_.requestReboot();
  } else if (fmt::strEqZ(cmd, "HUB") || fmt::strEqZ(cmd, "USB") || fmt::strEqZ(cmd, "AIR") ||
             fmt::strEqZ(cmd, "UNPAIR") || fmt::strEqZ(cmd, "PAIR") || fmt::strEqZ(cmd, "ADMIT") ||
             fmt::strEqZ(cmd, "FORGET") || fmt::strEqZ(cmd, "TO")) {
    emitAck(ctx.port, cmd, false, "unsupported");
  } else {
    emitAck(ctx.port, cmd, false, "unknown");
  }
}

void ProtoQuartermaster::processSliceCompletion(const SweepStats& st) {
  if (st.had_error) {
    cycle_had_error_ = true;
    emitLog(active_port_, "scan failed");
  }
  cycle_observed_count_ += st.observed_count;
  for (uint16_t k = 0; k < st.updated_count; ++k) {
    const uint16_t slot_idx = st.updated_indices[k];
    if (slot_idx >= kC5cApTableCapacity) continue;
    const ApRecord& ap = radio_.slot(slot_idx);
    if (ap.used) {
      emitSightingIfDue(active_port_, ap, radio_.slotInterval(slot_idx), sys_.millisNow());
    }
  }
  if (active_port_ == kPortUart1 && transport_.isUartTxAttached()) {
    transport_.uartTxFlush();
  }
}

void ProtoQuartermaster::launchAsyncSlice(uint32_t now_ms) {
  (void)now_ms;
  if (slice_idx_ >= slice_count_) {
    slice_idx_ = 0U;
  }
  const uint32_t t_start = sys_.millisNow();
  if (slice_idx_ == 0U) {
    cycle_start_ms_ = t_start;
    cycle_observed_count_ = 0U;
    cycle_had_error_ = false;
  }
  const QmScanSlice& sl = slices_[slice_idx_];
  sweep_pending_ = true;
  radio_.startSweepAsync(ProtocolId::Quartermaster,
                         sl.bitmap,
                         plan_.active_min_ms,
                         plan_.active_max_ms,
                         plan_.passive_ms,
                         true,
                         active_port_,
                         sl.passive);
}

bool ProtoQuartermaster::advanceSliceAfterWifiOrBle(uint32_t end_ms) {
  slice_idx_++;
  if (slice_idx_ >= slice_count_) {
    slice_idx_ = 0U;
    sweeps_completed_++;
    last_full_sweep_ms_ = end_ms - cycle_start_ms_;
    last_cycle_end_ms_ = end_ms;
    has_completed_cycle_ = true;
    if (slices_cover_dual_band_ && !cycle_had_error_ && cycle_observed_count_ == 0U) {
      (void)radio_.tryOneShotPhyRecalOnEmptyDualBand();
    }
    return true;
  }
  return false;
}

void ProtoQuartermaster::onTick(uint32_t now_ms) {
  if (hubCleanupPending()) {
    radio_.qmHubHal()->end();
    if (hubCleanupPending()) return;
    if (arbiter_) arbiter_->release(ProtocolId::Quartermaster);
  }
  syncHubWithHal();
  if (!session_active_) return;

  if (hub_) {
    if ((active_port_ == kPortUart1 && !transport_.isUartTxAttached()) ||
        (arbiter_ && arbiter_->currentOwner() != ProtocolId::Quartermaster)) {
      destroyHub();
      if (arbiter_ && !hubCleanupPending()) arbiter_->release(ProtocolId::Quartermaster);
      return;
    }
    hub_->tick(now_ms);
    if (!hub_->isHub()) {
      destroyHub();
      if (arbiter_ && !hubCleanupPending()) arbiter_->release(ProtocolId::Quartermaster);
      return;
    }
    if ((now_ms - last_hello_ms_) >= kC5cQmHelloRunMs) emitHello(active_port_);
    return;
  }

  // 30s host silence timeout while running (PROTOCOL.md line 54)
  if (running_ && (now_ms - last_host_line_ms_) >= kC5cQmHostTimeoutMs) {
    invalidateTiming();
    teardownBleObserver();
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    slice_idx_ = 0U;
    running_ = false;
    if (arbiter_) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitLog(active_port_, "host timeout: stopped");
    return;
  }

  // Do not emit periodic idle @H onto a detached QUIET_HIZ UART1 port
  if (active_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
    invalidateTiming();
    teardownBleObserver();
    if (sweep_pending_) {
      radio_.abortSweepByOwner(ProtocolId::Quartermaster);
      sweep_pending_ = false;
      slice_idx_ = 0U;
    }
    if (running_) {
      running_ = false;
      if (arbiter_) {
        arbiter_->release(ProtocolId::Quartermaster);
      }
    }
    return;
  }

  // Periodic @H heartbeat (every 10s while idle, every 30s while running)
  const uint32_t hello_interval = running_ ? kC5cQmHelloRunMs : kC5cQmHelloIdleMs;
  if ((now_ms - last_hello_ms_) >= hello_interval) {
    emitHello(active_port_);
  }

  if (!running_) return;

  if (arbiter_ && arbiter_->currentOwner() != ProtocolId::Quartermaster) {
    invalidateTiming();
    teardownBleObserver();
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    slice_idx_ = 0U;
    running_ = false;
    return;
  }

  // An intentionally empty Wi-Fi plan parks this radio without disabling BLE.
  if (slice_count_ == 0U) {
    if (ble_active_) {
      drainAndEmitBleObservations(now_ms);
      if (!checkBleRuntimeHeap()) {
        degradeBleLowMemory(active_port_);
      } else {
        if (ble_window_pending_ && (!radio_.isBleScanWindowPending() ||
            now_ms - ble_window_start_ms_ >= kBleSliceDurationMs)) {
          radio_.cancelBleScanWindow();
          ble_window_pending_ = false;
        }
        if (!ble_window_pending_ && radio_.startBleScanWindow(kBleSliceDurationMs)) {
          ble_window_pending_ = true;
          ble_window_start_ms_ = now_ms;
        }
      }
    }
    if ((now_ms - last_status_ms_) >= kC5cQmStatusIntervalMs) emitStatus(active_port_, now_ms);
    return;
  }

  // Runtime 48 KiB contiguous-heap watchdog: unload BLE immediately while keeping dual-band Wi-Fi alive
  if (ble_active_ && !checkBleRuntimeHeap()) {
    const bool was_ble_window = ble_window_pending_;
    if (was_ble_window) {
      drainAndEmitBleObservations(now_ms);
    }
    degradeBleLowMemory(active_port_);
    if (was_ble_window) {
      const bool cycle_done = advanceSliceAfterWifiOrBle(now_ms);
      if (cycle_done) {
        if ((now_ms - last_status_ms_) >= kC5cQmStatusIntervalMs) {
          emitStatus(active_port_, now_ms);
        }
        return;
      }
    }
  }

  uint32_t status_now = now_ms;
  if (ble_window_pending_) {
    drainAndEmitBleObservations(now_ms);
    if ((now_ms - ble_window_start_ms_) < kBleSliceDurationMs &&
        radio_.isBleScanWindowPending()) {
      if ((now_ms - last_status_ms_) >= kC5cQmStatusIntervalMs) {
        emitStatus(active_port_, now_ms);
      }
      return;
    }
    radio_.cancelBleScanWindow();
    const uint32_t ble_end_ms = sys_.millisNow();
    drainAndEmitBleObservations(ble_end_ms);
    ble_window_pending_ = false;
    status_now = ble_end_ms;
    const bool cycle_done = advanceSliceAfterWifiOrBle(ble_end_ms);
    if (cycle_done) {
      if ((status_now - last_status_ms_) >= kC5cQmStatusIntervalMs) {
        emitStatus(active_port_, status_now);
      }
      return;
    }
  }

  // Bounded <=550ms sliced scan driver + immediate per-slice @W streaming + 200ms staggered BLE window.
  // Unified loop handles both Async HALs (breaks when next slice stays Pending) and Sync host mocks.
  if (!sweep_pending_ &&
      (slice_idx_ > 0U || !has_completed_cycle_ || (status_now - last_cycle_end_ms_) >= 50U)) {
    launchAsyncSlice(status_now);
  }

  for (uint8_t guard = 0U; guard < slice_count_ && sweep_pending_; ++guard) {
    SweepStats st;
    if (radio_.consumeSweepResult(ProtocolId::Quartermaster, &st)) {
      sweep_pending_ = false;
      const uint32_t slice_end_ms = sys_.millisNow();
      status_now = slice_end_ms;
      processSliceCompletion(st);

      // Interleave a 200 ms passive BLE Observer slice between Wi-Fi slices when active
      if (ble_active_) {
        if (!checkBleRuntimeHeap()) {
          degradeBleLowMemory(active_port_);
        } else if (radio_.startBleScanWindow(kBleSliceDurationMs)) {
          ble_window_pending_ = true;
          ble_window_start_ms_ = slice_end_ms;
          break;
        }
      }

      if (advanceSliceAfterWifiOrBle(slice_end_ms)) {
        break;
      }
      launchAsyncSlice(slice_end_ms);
    } else {
      if (!radio_.isSweepOwnedBy(ProtocolId::Quartermaster)) {
        sweep_pending_ = false;
        slice_idx_ = 0U;
      }
      break;
    }
  }

  // @S every 2s while running (even while async slice is in progress)
  if ((status_now - last_status_ms_) >= kC5cQmStatusIntervalMs) {
    emitStatus(active_port_, status_now);
  }
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_QM
