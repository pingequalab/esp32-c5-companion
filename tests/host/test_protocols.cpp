#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "companion_engine.h"
#include "protocol_registry.h"
#include "radio_arbiter.h"
#include "radio_core.h"
#include "c5c_board_config.h"
#include "c5c_protocol.h"
#include "settings_store.h"
#include "protocol_bundle.h"
#include "mock_hal.h"

using namespace c5c;

namespace {

#if C5C_ENABLE_PROTO_QM && C5C_ENABLE_PROTO_EVIL && C5C_ENABLE_PROTO_PORKCHOP && \
    C5C_ENABLE_PROTO_C5P && C5C_ENABLE_PROTO_MARAUDER

class MemorySettingsHal final : public ISettingsHal {
 public:
  std::vector<uint8_t> blob;
  bool fail_save = false;
  bool has_legacy_led = false;
  LedConfig legacy_led{LedKind::None, -1, false};
  int save_calls = 0;
  int clear_calls = 0;

  size_t loadBlob(void* out_buf, size_t max_len) override {
    if (blob.empty() || blob.size() > max_len) return 0;
    memcpy(out_buf, blob.data(), blob.size());
    return blob.size();
  }

  bool saveBlob(const void* data, size_t len) override {
    save_calls++;
    if (fail_save) return false;
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    blob.assign(bytes, bytes + len);
    return true;
  }

  void clearBlob() override {
    clear_calls++;
    blob.clear();
    has_legacy_led = false;
  }

  bool loadLegacyLedConfig(LedConfig* out_cfg) override {
    if (!has_legacy_led || !out_cfg) return false;
    *out_cfg = legacy_led;
    return true;
  }
};

LineContext makeCtx(const char* line,
                    PortId port = kPortUsb,
                    uint32_t now_ms = 1000,
                    bool tx_attached = true,
                    bool active_session = false) {
  LineContext ctx;
  ctx.port = port;
  ctx.line = line;
  ctx.len = strlen(line);
  ctx.now_ms = now_ms;
  ctx.port_tx_attached = tx_attached;
  ctx.is_active_session = active_session;
  return ctx;
}

#endif

[[maybe_unused]] bool hasPrefix(const std::vector<std::string>& lines, const char* prefix) {
  const size_t n = strlen(prefix);
  for (const auto& s : lines) {
    if (s.size() >= n && memcmp(s.data(), prefix, n) == 0) return true;
  }
  return false;
}

void test_purified_radiocore_generation_and_lru() {
  static_assert(sizeof(ApRecord) <= 64, "ApRecord must stay compact and pure");
  static_assert(sizeof(SessionScratchPool) == 4096, "Pool must be exact 4KB");
  static_assert(sizeof(C5cSettings) <= 128, "Settings must stay <= 128B");

  MockHal hal;
  RadioCore rc(hal, hal);
  rc.reset();

  const uint8_t b1[6] = {0x02, 0xAA, 0x00, 0x00, 0x00, 0x01};
  auto obs1 = MockHal::makeAp(b1, "Alpha", 6, -65);
  obs1.seen_ms = 1000;
  bool is_new = false;
  int s0 = rc.upsertObservation(obs1, &is_new);
  assert(s0 == 0 && is_new);
  const uint32_t gen1 = rc.slot(0).generation;
  assert(gen1 != 0U);

  // Updating same BSSID MUST preserve generation
  obs1.rssi = -55;
  obs1.seen_ms = 2000;
  int s0_again = rc.upsertObservation(obs1, &is_new);
  assert(s0_again == 0 && !is_new);
  assert(rc.slot(0).generation == gen1);

  // clearApTable() and reset() MUST NOT reset generation counter (prevents stale sidecar collision)
  rc.clearApTable();
  int s0_after_clear = rc.upsertObservation(obs1, &is_new);
  assert(s0_after_clear == 0 && is_new);
  const uint32_t gen_after_clear = rc.slot(0).generation;
  assert(gen_after_clear > gen1);

  rc.reset();
  int s0_after_reset = rc.upsertObservation(obs1, &is_new);
  assert(s0_after_reset == 0 && is_new);
  assert(rc.slot(0).generation > gen_after_clear);

  // Fill all 256 slots and evict slot 0 via LRU -> new occupant gets strictly newer generation
  rc.clearApTable();
  uint32_t slot0_old_gen = 0;
  for (int i = 0; i < 256; ++i) {
    uint8_t b[6] = {0x02, 0x10, 0x00, 0x00, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i & 0xFF)};
    auto o = MockHal::makeAp(b, "AP", 1, -70);
    o.seen_ms = static_cast<uint32_t>(5000 + i * 10);
    int idx = rc.upsertObservation(o);
    assert(idx == i);
    if (i == 0) slot0_old_gen = rc.slot(0).generation;
  }
  const uint8_t b_evict[6] = {0x02, 0xFE, 0x00, 0x00, 0x00, 0x01};
  auto o_evict = MockHal::makeAp(b_evict, "NewOwner", 36, -70);
  o_evict.seen_ms = 90000;
  int evicted = rc.upsertObservation(o_evict);
  assert(evicted == 0);
  assert(rc.slot(0).generation > slot0_old_gen);

  printf("  [PASS] test_purified_radiocore_generation_and_lru\n");
}

#if C5C_ENABLE_PROTO_QM && C5C_ENABLE_PROTO_EVIL && C5C_ENABLE_PROTO_PORKCHOP && \
    C5C_ENABLE_PROTO_C5P && C5C_ENABLE_PROTO_MARAUDER

void test_qm_scratch_pool_and_generation_anti_crosstalk() {
  MockHal hal;
  MemorySettingsHal settings_hal;
  SettingsStore settings(&settings_hal);
  RadioArbiter arbiter;
  RadioCore radio(hal, hal);
  ProtoQuartermaster qm(radio, hal, hal, &arbiter, &settings);

  // 1. Undersized or unaligned scratch pool must safely decline binding without crashing
  uint8_t tiny[64];
  qm.onSessionEnter(kPortUsb, tiny, sizeof(tiny));
  assert(!qm.hasScratchPool());
  qm.onSessionExit();

  alignas(8) uint8_t unaligned_backing[kC5cSessionPoolBytes + 8];
  qm.onSessionEnter(kPortUsb, unaligned_backing + 1, kC5cSessionPoolBytes);
  assert(!qm.hasScratchPool());
  qm.onSessionExit();

  // 2. Valid 4KB pool with dirty bytes must be zeroed on enter
  SessionScratchPool pool;
  memset(pool.bytes, 0xAA, sizeof(pool.bytes));
  qm.onSessionEnter(kPortUsb, pool.bytes, sizeof(pool.bytes));
  assert(qm.hasScratchPool());
  assert(pool.bytes[0] == 0x00 && pool.bytes[sizeof(QmScratchPoolLayout) - 1U] == 0x00);

  // 3. Start QM and observe AP_A in slot 0
  const uint8_t b_a[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x01};
  hal.canned_aps_.push_back(MockHal::makeAp(b_a, "ApA", 36, -65));
  DispatchEffect eff;
  qm.handleLine(makeCtx("#START", kPortUsb, hal.now_ms_, true, true), eff);
  assert(qm.isRunning());
  assert(arbiter.currentOwner() == ProtocolId::Quartermaster);
  assert(arbiter.currentPriority() == RadioPriority::ForegroundSession);

  hal.clearOutputs();
  hal.now_ms_ += 100;
  qm.onTick(hal.now_ms_);
  assert(hasPrefix(hal.usb_lines_, "@W,"));
  assert(radio.slot(0).used && memcmp(radio.slot(0).bssid, b_a, 6) == 0);
  const uint32_t gen_a = radio.slot(0).generation;

  // Same AP_A within 30s at same RSSI MUST be deduplicated (not re-emitted)
  hal.clearOutputs();
  hal.now_ms_ += 200;
  qm.onTick(hal.now_ms_);
  assert(!hasPrefix(hal.usb_lines_, "@W,"));

  // Force slot 0 LRU eviction by inserting 255 filler APs then replacing slot 0 with AP_B at same RSSI
  for (int i = 1; i < 256; ++i) {
    uint8_t bf[6] = {0x02, 0x33, 0x00, 0x00, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i & 0xFF)};
    auto of = MockHal::makeAp(bf, "Fill", 6, -70);
    of.seen_ms = hal.now_ms_ + static_cast<uint32_t>(i);
    radio.upsertObservation(of);
  }
  const uint8_t b_b[6] = {0xBB, 0x00, 0x00, 0x00, 0x00, 0x02};
  hal.canned_aps_.clear();
  hal.canned_aps_.push_back(MockHal::makeAp(b_b, "ApB", 36, -65));  // Same RSSI as AP_A!

  hal.clearOutputs();
  hal.now_ms_ += 500;  // Well under 30s re-report window
  qm.onTick(hal.now_ms_);
  // Slot 0 now belongs to AP_B with generation > gen_a -> QM MUST emit @W for AP_B immediately!
  assert(memcmp(radio.slot(0).bssid, b_b, 6) == 0);
  assert(radio.slot(0).generation > gen_a);
  assert(hasPrefix(hal.usb_lines_, "@W,"));
  bool saw_b = false;
  for (const auto& s : hal.usb_lines_) {
    if (s.find("BB:00:00:00:00:02") != std::string::npos) saw_b = true;
  }
  assert(saw_b);

  // 4. QM #LED integrates with SettingsStore AND rolls back cleanly on persistence failure
  hal.clearOutputs();
  qm.handleLine(makeCtx("#LED,gpio,9,1", kPortUsb, hal.now_ms_, true, true), eff);
  assert(hasPrefix(hal.usb_lines_, "@A,"));
  assert(settings.data().led_kind == static_cast<uint8_t>(LedKind::Gpio));
  assert(settings.data().led_gpio == 9);
  assert(settings.data().led_active_low == 1U);
  assert(settings_hal.save_calls >= 1);

  // Simulate NVS saveBlob failure: hardware LED & SettingsStore memory MUST remain at gpio=9
  const int led_save_calls_before = hal.led_save_calls_;
  settings_hal.fail_save = true;
  hal.clearOutputs();
  qm.handleLine(makeCtx("#LED,gpio,8,0", kPortUsb, hal.now_ms_, true, true), eff);
  assert(hasPrefix(hal.usb_lines_, "@A,"));
  bool saw_storage_err = false;
  for (const auto& s : hal.usb_lines_) {
    if (s.find(",LED,err,storage") != std::string::npos) saw_storage_err = true;
  }
  assert(saw_storage_err);
  assert(settings.data().led_gpio == 9);
  assert(settings.data().led_active_low == 1U);
  assert(!settings.isDirty());
  assert(hal.led_save_calls_ == led_save_calls_before);
  settings_hal.fail_save = false;

  // Simulate hardware saveLedConfig failure: SettingsStore MUST roll back to gpio=9
  hal.led_save_ok_ = false;
  hal.clearOutputs();
  qm.handleLine(makeCtx("#LED,gpio,8,0", kPortUsb, hal.now_ms_, true, true), eff);
  assert(settings.data().led_gpio == 9);
  assert(settings.data().led_active_low == 1U);
  assert(!settings.isDirty());
  hal.led_save_ok_ = true;

  // 5. External arbiter preemption converges QM running_ state on next onTick
  arbiter.forceRelease();
  hal.clearOutputs();
  hal.now_ms_ += 100;
  qm.onTick(hal.now_ms_);
  assert(!qm.isRunning());
  assert(hal.recorded_scans_.empty());

  // 6. Session exit unbinds pool and releases arbiter
  qm.onSessionExit();
  assert(!qm.hasScratchPool());
  assert(!qm.isSessionActive());
  assert(!arbiter.isBusy());

  printf("  [PASS] test_qm_scratch_pool_and_generation_anti_crosstalk\n");
}

void test_evil_sidecar_generation_and_settings_persistence() {
  MockHal hal;
  MemorySettingsHal settings_hal;
  SettingsStore settings(&settings_hal);
  RadioArbiter arbiter;
  RadioCore radio(hal, hal);

  {
    ProtoEvil evil(radio, hal, hal, &arbiter, &settings);
    DispatchEffect eff;

    // Modify persistent Evil knobs via protocol commands
    evil.handleLine(makeCtx("BAND 5G"), eff);
    evil.handleLine(makeCtx("DWELL 20 60 105"), eff);
    evil.handleLine(makeCtx("TXPACE 42"), eff);
    evil.handleLine(makeCtx("RSSIDELTA 12"), eff);
    evil.handleLine(makeCtx("WARD HISTORY 20000"), eff);
    evil.handleLine(makeCtx("INTERVAL 2500"), eff);
    evil.handleLine(makeCtx("SCANMODE FULL"), eff);
    evil.handleLine(makeCtx("ESPNOW PEER 11:22:33:44:55:66"), eff);
    evil.handleLine(makeCtx("LED ON"), eff);
    evil.handleLine(makeCtx("WARD OFF"), eff);
    assert(settings_hal.save_calls >= 10);
  }

  // Simulated reboot: reload from NVS blob into fresh SettingsStore + ProtoEvil
  SettingsStore reloaded(&settings_hal);
  assert(reloaded.load());
  assert(reloaded.data().band_mode == static_cast<uint8_t>(BandMode::Band5G));
  assert(reloaded.data().active_min_ms == 20U);
  assert(reloaded.data().active_max_ms == 60U);
  assert(reloaded.data().passive_ms == 105U);
  assert(reloaded.data().tx_pace_ms == 42U);
  assert(reloaded.data().rssi_delta_db == 12U);
  assert(reloaded.data().ward_history_reset_ms == 20000UL);
  assert(reloaded.data().scan_interval_ms == 2500UL);
  assert(reloaded.data().scan_mode == static_cast<uint8_t>(WardScanMode::Full));
  assert((reloaded.data().evil_flags & kEvilFlagWardEnabled) == 0U);
  assert((reloaded.data().evil_flags & kEvilFlagLedEnabled) != 0U);

  ProtoEvil evil2(radio, hal, hal, &arbiter, &reloaded);
  assert(!evil2.wardEnabled());
  assert(evil2.bandMode() == BandMode::Band5G);

  // FACTORY resets both NVS and runtime defaults
  DispatchEffect eff;
  evil2.handleLine(makeCtx("FACTORY"), eff);
  assert(evil2.wardEnabled());
  assert(evil2.scanRunning());
  assert(evil2.bandMode() == BandMode::All);
  assert(settings_hal.clear_calls >= 1);

  // Channel CSV parser MUST reject uint8 wrap-around (257->1, 292->36) & overlong tokens
  hal.clearOutputs();
  evil2.handleLine(makeCtx("CHAN SET 257"), eff);
  assert(hasPrefix(hal.usb_lines_, "ERR BAD_CHAN"));
  hal.clearOutputs();
  evil2.handleLine(makeCtx("CHAN SET 292"), eff);
  assert(hasPrefix(hal.usb_lines_, "ERR BAD_CHAN"));
  hal.clearOutputs();
  evil2.handleLine(makeCtx("CHAN SET 0000000000000016"), eff);
  assert(hasPrefix(hal.usb_lines_, "ERR BAD_CHAN"));

  // Evil sidecar generation anti-crosstalk test:
  evil2.handleLine(makeCtx("CHAN SET 36"), eff);
  const uint8_t b1[6] = {0xCC, 0x00, 0x00, 0x00, 0x00, 0x01};
  hal.canned_aps_.clear();
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "OldAp", 36, -60));
  hal.clearOutputs();
  hal.now_ms_ += 2000;
  evil2.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.size() == 1);
  assert(strcmp(hal.recorded_espnow_[0].msg.bssid, "CC:00:00:00:00:01") == 0);

  // Within TTL (15s) and same RSSI -> deduplicated
  hal.clearOutputs();
  hal.now_ms_ += 1500;
  evil2.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.empty());

  // Evict slot 0 with a new AP at the SAME RSSI within TTL -> generation mismatch MUST trigger send!
  for (int i = 1; i < 256; ++i) {
    uint8_t bf[6] = {0x02, 0x44, 0x00, 0x00, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i & 0xFF)};
    auto of = MockHal::makeAp(bf, "F", 6, -70);
    of.seen_ms = hal.now_ms_ + static_cast<uint32_t>(i);
    radio.upsertObservation(of);
  }
  const uint8_t b2[6] = {0xDD, 0x00, 0x00, 0x00, 0x00, 0x02};
  hal.canned_aps_.clear();
  hal.canned_aps_.push_back(MockHal::makeAp(b2, "NewAp", 36, -60));
  hal.clearOutputs();
  hal.now_ms_ += 1500;
  evil2.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.size() == 1);
  assert(strcmp(hal.recorded_espnow_[0].msg.bssid, "DD:00:00:00:00:02") == 0);

  printf("  [PASS] test_evil_sidecar_generation_and_settings_persistence\n");
}

void test_evil_bg_paced_queue_and_slice_cadence() {
  MockHal hal;
  MemorySettingsHal settings_hal;
  SettingsStore settings(&settings_hal);
  RadioArbiter arbiter;
  RadioCore radio(hal, hal);
  ProtoEvil evil(radio, hal, hal, &arbiter, &settings);

  DispatchEffect eff{};
  // Configure 6 channels (3 x 2.4G + 3 x 5G) -> 2 slices of 3 channels each
  evil.handleLine(makeCtx("CHAN SET 1,6,11,36,48,149"), eff);

  hal.canned_aps_.clear();
  for (uint8_t i = 0; i < 4; ++i) {
    const uint8_t b2[6] = {0xAA, 0x24, 0x00, 0x00, 0x00, static_cast<uint8_t>(i + 1)};
    hal.canned_aps_.push_back(MockHal::makeAp(b2, "Ap2G", 6, static_cast<int8_t>(-55 - i)));
  }
  for (uint8_t i = 0; i < 3; ++i) {
    const uint8_t b5[6] = {0xAA, 0x50, 0x00, 0x00, 0x00, static_cast<uint8_t>(i + 1)};
    hal.canned_aps_.push_back(MockHal::makeAp(b5, "Ap5G", 48, static_cast<int8_t>(-52 - i)));
  }

  // Slice 1 (2.4G: ch 1,6,11) discovers 4 APs -> sends 1 immediately, queues remaining 3
  hal.clearOutputs();
  hal.now_ms_ = 2000;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.size() == 1);

  // Within tx_pace_ms_ (18ms) -> no premature burst
  hal.now_ms_ += 10;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.size() == 1);

  // Advance by 20ms per tick -> drains remaining 3 APs from slice 1 with zero drops
  for (int i = 0; i < 3; ++i) {
    hal.now_ms_ += 20;
    evil.onTick(hal.now_ms_);
  }
  assert(hal.recorded_espnow_.size() == 4);

  // After tx_pace_ms_ guard window (still well below scan_interval_ms_=1000ms),
  // Slice 2 (5G: ch 36,48,149) MUST start immediately without waiting 1000ms!
  hal.now_ms_ += 20;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.size() == 5);  // 1st 5G AP sent immediately
  for (int i = 0; i < 2; ++i) {
    hal.now_ms_ += 20;
    evil.onTick(hal.now_ms_);
  }
  assert(hal.recorded_espnow_.size() == 7);  // All 4x 2.4G + 3x 5G APs delivered!
  assert(evil.apSentTotal() == 7);

  // After full 6-channel cycle wraps to cursor 0, scan_interval_ms_ (1000ms) pause applies
  const size_t scans_after_cycle = hal.recorded_scans_.size();
  hal.now_ms_ += 200;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_scans_.size() == scans_after_cycle);

  // Past 1000ms cycle pause -> next cycle begins
  hal.now_ms_ += 1000;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_scans_.size() == scans_after_cycle + 1);

  // STOP MUST clear queued pending_tx so START does not replay stale pre-stop APs
  evil.handleLine(makeCtx("CHAN SET 6"), eff);
  hal.canned_aps_.clear();
  for (uint8_t i = 0; i < 3; ++i) {
    const uint8_t bn[6] = {0xBB, 0x24, 0x00, 0x00, 0x00, static_cast<uint8_t>(i + 1)};
    hal.canned_aps_.push_back(MockHal::makeAp(bn, "StopAp", 6, static_cast<int8_t>(-50 - i)));
  }
  hal.clearOutputs();
  hal.now_ms_ += 100;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.size() == 1);  // 2 remaining queued
  evil.handleLine(makeCtx("STOP"), eff);
  hal.canned_aps_.clear();
  evil.handleLine(makeCtx("START"), eff);
  hal.clearOutputs();
  hal.now_ms_ += 100;
  evil.onTick(hal.now_ms_);
  assert(hal.recorded_espnow_.empty());  // Queued pre-STOP APs were cleared

  printf("  [PASS] test_evil_bg_paced_queue_and_slice_cadence\n");
}

void test_bundle_registry_zero_collision_and_arbiter_coordination() {
  MockHal hal;
  MemorySettingsHal settings_hal;
  SettingsStore settings(&settings_hal);
  RadioArbiter arbiter;
  RadioCore radio(hal, hal);
  ProtocolRegistry reg;
  ProtocolBundle bundle(radio, hal, hal, &arbiter, &settings);

  assert(ProtocolBundle::kCompiledProtoCount == 5U);
  assert(ProtocolBundle::kCompiledProtoMask == 0x1FUL);
  bundle.registerAll(reg);
  assert(reg.count() == 5U);

  // Verify strict priority ordering: QM(10) < C5P(20) < Evil(30) < Porkchop(40) < Marauder(50)
  assert(reg.at(0)->descriptor().id == ProtocolId::Quartermaster);
  assert(reg.at(1)->descriptor().id == ProtocolId::C5Plus);
  assert(reg.at(2)->descriptor().id == ProtocolId::EvilUart);
  assert(reg.at(3)->descriptor().id == ProtocolId::Porkchop);
  assert(reg.at(4)->descriptor().id == ProtocolId::MarauderLite);

  // Lexical zero-collision matrix across all 5 protocols
  struct Probe {
    const char* line;
    ProtocolId expected;
    MatchResult expected_match;
  };
  const Probe probes[] = {
      {"#HELLO", ProtocolId::Quartermaster, MatchResult::Match},
      {"#START", ProtocolId::Quartermaster, MatchResult::Match},
      {"C5+HELLO", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+SCAN 5G", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+QUIET", ProtocolId::C5Plus, MatchResult::MatchQuiet},
      {"PING", ProtocolId::EvilUart, MatchResult::Match},
      {"QUIET", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"CMD|QUIET|7", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"CMD|PING|1", ProtocolId::EvilUart, MatchResult::Match},
      {"SCAN ALL", ProtocolId::EvilUart, MatchResult::Match},
      {"ping", ProtocolId::Porkchop, MatchResult::Match},
      {"scan_networks", ProtocolId::Porkchop, MatchResult::Match},
      {"stop", ProtocolId::Porkchop, MatchResult::Match},
      {"scanall", ProtocolId::MarauderLite, MatchResult::Match},
      {"sniffbeacon", ProtocolId::MarauderLite, MatchResult::Match},
      {"stopscan", ProtocolId::MarauderLite, MatchResult::Match},
      {"attack -t deauth", ProtocolId::MarauderLite, MatchResult::Match},
  };
  for (const auto& p : probes) {
    const size_t n = strlen(p.line);
    assert(reg.countMatches(p.line, n, ProtocolId::None, kPortUart1, 0UL) == 1U);
    MatchResult mr = MatchResult::NoMatch;
    IProtocolAdapter* matched = reg.findMatch(p.line, n, ProtocolId::None, kPortUart1, 0UL, &mr);
    assert(matched != nullptr);
    assert(matched->descriptor().id == p.expected);
    assert(mr == p.expected_match);
  }

  // Unknown '#' noise on idle UART1 MUST NOT match (protects QUIET_HIZ),
  // AND an active USB QM session MUST NOT let UART1 SPI glitches wake QUIET_HIZ either!
  assert(reg.findMatch("#GARBAGE", 8, ProtocolId::None, kPortUart1, 0UL) == nullptr);
  assert(reg.findMatch("#GARBAGE", 8, ProtocolId::None, kPortUsb, 0UL) == &bundle.qm());

  SessionScratchPool pool;
  bundle.qm().onSessionEnter(kPortUsb, pool.bytes, sizeof(pool.bytes));
  assert(reg.findMatch("#GARBAGE", 8, ProtocolId::Quartermaster, kPortUart1, 0UL) == nullptr);
  assert(reg.findMatch("#GARBAGE", 8, ProtocolId::Quartermaster, kPortUsb, 0UL) == &bundle.qm());

  bundle.qm().onSessionExit();
  bundle.qm().onSessionEnter(kPortUart1, pool.bytes, sizeof(pool.bytes));
  assert(reg.findMatch("#GARBAGE", 8, ProtocolId::Quartermaster, kPortUart1, 0UL) == &bundle.qm());
  bundle.qm().onSessionExit();

  // Cross-protocol RadioArbiter coordination: QM foreground blocks Evil background & C5+ OneShot
  bundle.qm().onSessionEnter(kPortUsb, pool.bytes, sizeof(pool.bytes));
  DispatchEffect eff;
  bundle.qm().handleLine(makeCtx("#START", kPortUsb, hal.now_ms_, true, true), eff);
  assert(arbiter.currentOwner() == ProtocolId::Quartermaster);

  hal.clearOutputs();
  hal.now_ms_ += 2000;
  bundle.evil().onTick(hal.now_ms_);
  assert(hal.recorded_scans_.empty());  // Background blocked by QM foreground lease

  bundle.c5p().handleLine(makeCtx("C5+SCAN", kPortUsb, hal.now_ms_), eff);
  assert(hasPrefix(hal.usb_lines_, "@ERR\tBUSY"));

  // After QM stops, arbiter is free and C5+ scan succeeds
  bundle.qm().handleLine(makeCtx("#STOP", kPortUsb, hal.now_ms_, true, true), eff);
  assert(!arbiter.isBusy());
  hal.clearOutputs();
  bundle.c5p().handleLine(makeCtx("C5+SCAN", kPortUsb, hal.now_ms_), eff);
  assert(hasPrefix(hal.usb_lines_, "@DONE\t"));

  // Marauder active on UART1 MUST auto-stop & release arbiter when UART1 enters QUIET_HIZ
  hal.uartTxAttach();
  bundle.marauder().handleLine(makeCtx("wardrive", kPortUart1, hal.now_ms_), eff);
  assert(bundle.marauder().isActive());
  assert(arbiter.currentOwner() == ProtocolId::MarauderLite);
  hal.uartTxDetach();
  hal.clearOutputs();
  hal.now_ms_ += 2000;
  bundle.marauder().onTick(hal.now_ms_);
  assert(!bundle.marauder().isActive());
  assert(!arbiter.isBusy());
  assert(hal.uart_lines_.empty());

  printf("  [PASS] test_bundle_registry_zero_collision_and_arbiter_coordination\n");
}

void test_companion_engine_settings_nvs_persistence() {
  MemorySettingsHal nvs;

  // Boot 1: mutate Evil settings + QM LED config, verify persisted to cfg_v2 blob
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();
    hal.clearOutputs();

    const char* cmds = "BAND 5G\nDWELL 40 95 140\n#LED,gpio,4,1\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(cmds), strlen(cmds));
    assert(nvs.save_calls >= 3);
    assert(nvs.blob.size() == sizeof(C5cSettings));
    assert(hal.saved_led_.kind == LedKind::Gpio);
    assert(hal.saved_led_.gpio == 4);
    assert(hal.saved_led_.active_low == true);
  }

  // Boot 2: fresh CompanionEngine loads cfg_v2 blob and restores Evil + LED config
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();
    assert(eng.evil().bandMode() == BandMode::Band5G);
    assert(eng.settings().data().active_min_ms == 40U);
    assert(eng.settings().data().active_max_ms == 95U);
    assert(eng.settings().data().passive_ms == 140U);
    assert(hal.saved_led_.kind == LedKind::Gpio);
    assert(hal.saved_led_.gpio == 4);
    assert(hal.saved_led_.active_low == true);

    // FACTORY clears persistent blob
    const char* factory = "FACTORY\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(factory), strlen(factory));
    assert(nvs.clear_calls == 1);
    assert(nvs.blob.empty());
    assert(eng.evil().bandMode() == BandMode::All);
  }

  // Boot 3: legacy individual LED key one-way migration into cfg_v2 on CompanionEngine::begin()
  {
    MemorySettingsHal legacy_nvs;
    legacy_nvs.has_legacy_led = true;
    legacy_nvs.legacy_led = LedConfig{LedKind::Ws2812, 8, false};
    MockHal hal;
    CompanionEngine eng(hal, hal, hal, &legacy_nvs);
    eng.begin();
    assert(eng.settings().wasMigratedFromLegacy());
    assert(legacy_nvs.blob.size() == sizeof(C5cSettings));
    assert(hal.saved_led_.kind == LedKind::Ws2812);
    assert(hal.saved_led_.gpio == 8);
    assert(hal.saved_led_.active_low == false);
  }

  // Boot 4: 30s UART1 QUIET_HIZ auto-detach must NOT kill an active USB session,
  // while an idle UART1 session MUST exit on 30s UART1 detach.
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    // Wake UART1 via Evil PING, then start QM session on USB
    eng.feedBytes(kPortUart1, reinterpret_cast<const uint8_t*>("PING\n"), 5);
    assert(hal.isUartTxAttached());
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);

    // Advance 31s -> UART1 detaches, USB QM session remains alive!
    hal.now_ms_ += kC5cUartIdleQuietMs + 1000U;
    eng.tick();
    assert(!hal.isUartTxAttached());
    assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
    assert(eng.qm().isSessionActive());

    // Now start an idle QM session on UART1 -> 31s later UART1 detaches AND exits UART1 session
    eng.feedBytes(kPortUart1, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.isUartTxAttached());
    assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
    hal.now_ms_ += kC5cUartIdleQuietMs + 1000U;
    eng.tick();
    assert(!hal.isUartTxAttached());
    assert(eng.activeSessionProtocol() == ProtocolId::None);
    assert(!eng.qm().isSessionActive());
  }

  printf("  [PASS] test_companion_engine_settings_nvs_persistence\n");
}

void test_base01_c5p_evil_extensions_and_baud_fallback() {
  MemorySettingsHal nvs;
  MockHal hal;
  CompanionEngine eng(hal, hal, hal, &nvs);
  eng.begin();
  hal.clearOutputs();

  auto feed = [&](PortId p, const char* s) {
    eng.feedBytes(p, reinterpret_cast<const uint8_t*>(s), strlen(s));
  };

  // 1. C5P: bare C5+HELLO stays exact 5 columns; C5+IDENT is stateless 3 columns (+ JSON mode)
  feed(kPortUart1, "C5+HELLO\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] == "@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n");
  assert(eng.activeSessionProtocol() == ProtocolId::None);

  hal.clearOutputs();
  feed(kPortUart1, "C5+IDENT\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] ==
         std::string("@OK\tIDENT\tbrand=") + C5C_BRAND_NAME +
             ",device=" + C5C_DEVICE_ID +
             ",rev=" + C5C_HW_REV +
             ",gnss=" + C5C_GNSS_PROFILE + "\n");
  assert(eng.activeSessionProtocol() == ProtocolId::None);

  hal.clearOutputs();
  feed(kPortUsb, "C5+JSON 1\nC5+IDENT\nC5+JSON 0\n");
  assert(hal.usb_lines_.size() == 3U);
  assert(hal.usb_lines_[1] ==
         std::string("{\"type\":\"ok\",\"cmd\":\"IDENT\",\"brand\":\"") + C5C_BRAND_NAME +
             "\",\"device\":\"" + C5C_DEVICE_ID +
             "\",\"rev\":\"" + C5C_HW_REV +
             "\",\"gnss\":\"" + C5C_GNSS_PROFILE + "\"}\n");

  // 2. C5+ v2.0 HELLO_ACK appends brand/device/rev/gnss and interleaved USB C5+IDENT keeps UART1 session intact
  hal.clearOutputs();
  feed(kPortUart1, "C5+HELLO\tv=2.0\thost=adv\n");
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);
  assert(hal.uart_lines_.size() == 1U);
  const std::string v2_tail =
      std::string("\tbrand=") + C5C_BRAND_NAME +
      "\tdevice=" + C5C_DEVICE_ID +
      "\trev=" + C5C_HW_REV +
      "\tgnss=" + C5C_GNSS_PROFILE + "\n";
  assert(hal.uart_lines_[0].size() > v2_tail.size());
  assert(hal.uart_lines_[0].compare(hal.uart_lines_[0].size() - v2_tail.size(),
                                    v2_tail.size(), v2_tail) == 0);
  hal.clearOutputs();
  feed(kPortUsb, "C5+IDENT\n");
  assert(hal.usb_lines_.size() == 1U);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);
  feed(kPortUart1, "C5+QUIET\n");
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Off);

  // 3. Evil IDENT & PING (bare, @SC|<seq>|..., and CMD|...|<seq>) + non-NUL slice safety
  hal.clearOutputs();
  feed(kPortUsb, "IDENT\n@SC|11|IDENT\nCMD|IDENT|12\nPING\n@SC|13|PING\nCMD|PING|14\n");
  assert(hal.usb_lines_.size() == 6U);
  const std::string ident_body =
      std::string("|brand=") + C5C_BRAND_NAME +
      "|device=" + C5C_DEVICE_ID +
      "|product=" + C5C_PRODUCT_NAME +
      "|hw=" + C5C_HARDWARE_NAME +
      "|hwRev=" + C5C_HW_REV +
      "|fw=" + C5C_FW_VERSION +
      "|mac=44:BD:8D:DB:49:14" +
      "|url=" + C5C_FLASH_URL +
      "|support=" + C5C_SUPPORT_URL +
      "|gnss=" + C5C_GNSS_PROFILE + "\n";
  assert(hal.usb_lines_[0] == std::string(C5C_IDENT_PREFIX) + ident_body);
  assert(hal.usb_lines_[1] == std::string("ACK|IDENT|11") + ident_body);
  assert(hal.usb_lines_[2] == std::string("ACK|IDENT|12") + ident_body);
  assert(hal.usb_lines_[3] == std::string("PONG ") + C5C_PONG_KEY + "=" + C5C_FW_VERSION + "\n");
  assert(hal.usb_lines_[4] ==
         std::string("ACK|PING|13|pong=1|fw=") + C5C_FW_VERSION +
             "|device=" + C5C_DEVICE_ID + "|gnss=" + C5C_GNSS_PROFILE + "\n");
  assert(hal.usb_lines_[5] ==
         std::string("ACK|PING|14|pong=1|fw=") + C5C_FW_VERSION +
             "|device=" + C5C_DEVICE_ID + "|gnss=" + C5C_GNSS_PROFILE + "\n");

  // Direct handleLine with non-NUL-terminated buffer slice must not read past ctx.len
  {
    hal.clearOutputs();
    const char raw_not_nul[] = {'@', 'S', 'C', '|', '1', '|', 'C', 'H', 'A', 'N', '_', 'S', 'E', 'T', '|', '3', '6', '9', '9'};
    LineContext slice_ctx;
    slice_ctx.port = kPortUsb;
    slice_ctx.line = raw_not_nul;
    slice_ctx.len = 17U;  // "@SC|1|CHAN_SET|36" (excludes trailing '9','9')
    slice_ctx.now_ms = 2000U;
    slice_ctx.port_tx_attached = true;
    slice_ctx.is_active_session = false;
    DispatchEffect eff;
    IProtocolAdapter* evil_adapter =
        eng.registry().findMatch("@SC|1|PING", 10U, ProtocolId::None, kPortUsb, 0UL);
    assert(evil_adapter != nullptr);
    evil_adapter->handleLine(slice_ctx, eff);
    assert(hal.usb_lines_.size() == 1U);
    assert(hal.usb_lines_[0] == "ACK|CHAN_SET|1|band=5G|count=1\n");
  }

  // 4. Framed @SC|1|CHAN_SET|36,40,44,48 + NVS persistence + negative rejection + @SC|...|CHAN_RESET
  hal.clearOutputs();
  feed(kPortUart1, "@SC|1|CHAN_SET|36,40,44,48\n@SC|2|CHAN_LIST\n");
  assert(hal.uart_lines_.size() == 2U);
  assert(hal.uart_lines_[0] == "ACK|CHAN_SET|1|band=5G|count=4\n");
  assert(hal.uart_lines_[1] == "ACK|CHAN_LIST|2|band=5G|count=4|channels=36,40,44,48\n");
  assert(eng.evil().bandMode() == BandMode::Band5G);

  // Invalid framed CHAN_SET / CHAN_RESET must return ERR and preserve active channels
  hal.clearOutputs();
  feed(kPortUart1, "@SC|3|CHAN_SET\n@SC|4|CHAN_SET|\n@SC|5|CHAN_SET|999\n@SC|6|CHAN_RESET|bad\n@SC|7|CHAN_LIST\n");
  assert(hal.uart_lines_.size() == 5U);
  assert(hal.uart_lines_[0] == "ERR|CHAN_SET|3|BAD_CHAN|invalid\n");
  assert(hal.uart_lines_[1] == "ERR|CHAN_SET|4|BAD_CHAN|invalid\n");
  assert(hal.uart_lines_[2] == "ERR|CHAN_SET|5|BAD_CHAN|invalid\n");
  assert(hal.uart_lines_[3] == "ERR|CHAN_RESET|6|BAD_ARG|unexpected_payload\n");
  assert(hal.uart_lines_[4] == "ACK|CHAN_LIST|7|band=5G|count=4|channels=36,40,44,48\n");

  // Reboot another CompanionEngine sharing the same NVS blob -> inferred Band5G persists across reboot
  {
    MockHal hal_reboot;
    CompanionEngine eng_reboot(hal_reboot, hal_reboot, hal_reboot, &nvs);
    eng_reboot.begin();
    assert(eng_reboot.evil().bandMode() == BandMode::Band5G);
  }

  hal.clearOutputs();
  feed(kPortUart1, "@SC|9|CHAN_RESET\nCMD|CHAN_SET|10|1,6,11\nCMD|CHAN_RESET|11\n");
  assert(hal.uart_lines_.size() == 3U);
  assert(hal.uart_lines_[0] == "ACK|CHAN_RESET|9|band=ALL|count=38\n");
  assert(hal.uart_lines_[1] == "ACK|CHAN_SET|10|band=2G|count=3\n");
  assert(hal.uart_lines_[2] == "ACK|CHAN_RESET|11|band=ALL|count=38\n");

  // 5. Wired BAUD 230400 (unframed & @SC framed) -> invalid rejection -> QUIET & 30s idle fallback to 115200
  hal.clearOutputs();
  feed(kPortUart1, "BAUD 921600\nBAUD 9600\n@SC|20|BAUD\n@SC|21|BAUD|460800\n");
  assert(hal.uart_lines_.size() == 4U);
  assert(hal.uart_lines_[0] == "ERR BAD_BAUD 115200|230400\n");
  assert(hal.uart_lines_[1] == "ERR BAD_BAUD 115200|230400\n");
  assert(hal.uart_lines_[2] == "ERR|BAUD|20|BAD_BAUD|115200_or_230400\n");
  assert(hal.uart_lines_[3] == "ERR|BAUD|21|BAD_BAUD|115200_or_230400\n");
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);

  // Unframed BAUD 230400 -> QUIET -> 115200
  hal.clearOutputs();
  const int flush0 = hal.uart_flush_calls_;
  feed(kPortUart1, "BAUD 230400\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] == "OK BAUD 230400\n");
  assert(hal.portBaudRate(kPortUart1) == 230400U);
  assert(hal.uart_lines_at_last_baud_change_ == 1U);
  assert(hal.uart_flush_at_last_baud_change_ > flush0);

  feed(kPortUart1, "QUIET\n");
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());

  // Framed @SC|22|BAUD|230400 -> @SC|23|QUIET -> 115200
  hal.clearOutputs();
  feed(kPortUart1, "@SC|22|BAUD|230400\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] == "ACK|BAUD|22|baud=230400\n");
  assert(hal.portBaudRate(kPortUart1) == 230400U);
  feed(kPortUart1, "@SC|23|QUIET\n");
  assert(hal.uart_lines_.size() == 2U);
  assert(hal.uart_lines_[1] == "ACK|QUIET|23|quiet=1\n");
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());

  // 30s UART1 idle timeout fallback from 230400 -> 115200
  feed(kPortUart1, "BAUD 230400\n");
  assert(hal.portBaudRate(kPortUart1) == 230400U);
  hal.now_ms_ += kC5cUartIdleQuietMs + 100U;
  eng.tick();
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());

  // FACTORY reset on UART1 at 230400 flushes response and restores 115200
  feed(kPortUart1, "BAUD 230400\n");
  assert(hal.portBaudRate(kPortUart1) == 230400U);
  hal.clearOutputs();
  feed(kPortUart1, "@SC|24|FACTORY\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] == "ACK|FACTORY|24|ok\n");
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);

  printf("  [PASS] test_base01_c5p_evil_extensions_and_baud_fallback\n");
}

#else

void test_compiled_protocol_subset_pruning() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  const ProtocolRegistry& reg = eng.registry();
  assert(reg.count() == ProtocolBundle::kCompiledProtoCount);
  assert(!hal.isUartTxAttached());
  assert(hal.uart_lines_.empty());

#if C5C_ENABLE_PROTO_EVIL
  assert(eng.bundle().adapterById(ProtocolId::EvilUart) != nullptr);
  assert(reg.findMatch("PING", 4, ProtocolId::None, kPortUsb, 0UL) != nullptr);
#else
  assert(eng.bundle().adapterById(ProtocolId::EvilUart) == nullptr);
  assert(reg.findMatch("PING", 4, ProtocolId::None, kPortUsb, 0UL) == nullptr);
  // Confirm Evil's 3KB sidecar was actually compiled out of ProtocolBundle
  assert(sizeof(ProtocolBundle) < 1024U);
  // No boot banner emitted when Evil is compiled out
  assert(hal.usb_lines_.empty());
  // Sending PING on UART1 must NOT wake QUIET_HIZ when Evil is compiled out
  eng.feedBytes(kPortUart1, reinterpret_cast<const uint8_t*>("PING\n"), 5);
  assert(!hal.isUartTxAttached());
  assert(hal.uart_lines_.empty());
  // Sending PING on USB falls back cleanly to unknown command
  eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("PING\n"), 5);
  assert(hal.usb_lines_.size() == 1);
  assert(hal.usb_lines_[0] == "Unknown command. Type HELP.\n");
#endif

#if C5C_ENABLE_PROTO_QM
  assert(eng.bundle().adapterById(ProtocolId::Quartermaster) != nullptr);
  assert(reg.findMatch("#HELLO", 6, ProtocolId::None, kPortUsb, 0UL) != nullptr);
  hal.clearOutputs();
  eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
  assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
  assert(hasPrefix(hal.usb_lines_, "@A,0,HELLO,ok"));
  assert(hasPrefix(hal.usb_lines_, "@H,"));
#else
  assert(eng.bundle().adapterById(ProtocolId::Quartermaster) == nullptr);
  assert(reg.findMatch("#HELLO", 6, ProtocolId::None, kPortUsb, 0UL) == nullptr);
#endif

#if C5C_ENABLE_PROTO_C5P
  assert(eng.bundle().adapterById(ProtocolId::C5Plus) != nullptr);
  assert(reg.findMatch("C5+HELLO", 8, ProtocolId::None, kPortUsb, 0UL) != nullptr);
  hal.clearOutputs();
  eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("C5+HELLO\n"), 9);
  assert(eng.lastProtocol() == ProtocolId::C5Plus);
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(hasPrefix(hal.usb_lines_, "@OK\tC5P\t1.0\tESP32-C5\t2G,5G"));
#else
  assert(eng.bundle().adapterById(ProtocolId::C5Plus) == nullptr);
  assert(reg.findMatch("C5+HELLO", 8, ProtocolId::None, kPortUsb, 0UL) == nullptr);
#endif

#if C5C_ENABLE_PROTO_PORKCHOP
  assert(eng.bundle().adapterById(ProtocolId::Porkchop) != nullptr);
  assert(reg.findMatch("ping", 4, ProtocolId::None, kPortUsb, 0UL) != nullptr);
#else
  assert(eng.bundle().adapterById(ProtocolId::Porkchop) == nullptr);
  assert(reg.findMatch("ping", 4, ProtocolId::None, kPortUsb, 0UL) == nullptr);
#endif

#if C5C_ENABLE_PROTO_MARAUDER
  assert(eng.bundle().adapterById(ProtocolId::MarauderLite) != nullptr);
  assert(reg.findMatch("scanall", 7, ProtocolId::None, kPortUsb, 0UL) != nullptr);
#else
  assert(eng.bundle().adapterById(ProtocolId::MarauderLite) == nullptr);
  assert(reg.findMatch("scanall", 7, ProtocolId::None, kPortUsb, 0UL) == nullptr);
#endif

  eng.tick();
  printf("  [PASS] test_compiled_protocol_subset_pruning (compiled=%u, bundle_bytes=%u, engine_bytes=%u)\n",
         static_cast<unsigned>(ProtocolBundle::kCompiledProtoCount),
         static_cast<unsigned>(sizeof(ProtocolBundle)),
         static_cast<unsigned>(sizeof(CompanionEngine)));
}

#endif

}  // namespace

int main() {
  test_purified_radiocore_generation_and_lru();
#if C5C_ENABLE_PROTO_QM && C5C_ENABLE_PROTO_EVIL && C5C_ENABLE_PROTO_PORKCHOP && \
    C5C_ENABLE_PROTO_C5P && C5C_ENABLE_PROTO_MARAUDER
  test_qm_scratch_pool_and_generation_anti_crosstalk();
  test_evil_sidecar_generation_and_settings_persistence();
  test_evil_bg_paced_queue_and_slice_cadence();
  test_bundle_registry_zero_collision_and_arbiter_coordination();
  test_companion_engine_settings_nvs_persistence();
  test_base01_c5p_evil_extensions_and_baud_fallback();
#else
  test_compiled_protocol_subset_pruning();
#endif
  printf("ALL PROTOCOL ARCHITECTURE TESTS PASSED.\n");
  return 0;
}
