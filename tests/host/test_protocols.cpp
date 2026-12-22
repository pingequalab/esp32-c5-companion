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
  static_assert(sizeof(SessionScratchPool) == 32768U, "Pool must be exact 32KB");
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

  // 4. QM #LED lock / SettingsStore NVS transactional rollback
#if C5C_QM_LOCK_LED_NONE
  // On top-port no-LED cap targets, non-"none" #LED must be hard-rejected with err,gpio (zero NVS writes)
  const int saves_before_lock = settings_hal.save_calls;
  hal.clearOutputs();
  qm.handleLine(makeCtx("#LED,gpio,9,1", kPortUsb, hal.now_ms_, true, true), eff);
  assert(hasPrefix(hal.usb_lines_, "@A,"));
  bool saw_gpio_lock = false;
  for (const auto& s : hal.usb_lines_) {
    if (s.find(",LED,err,gpio") != std::string::npos) saw_gpio_lock = true;
  }
  assert(saw_gpio_lock);
  assert(settings_hal.save_calls == saves_before_lock);

  // SettingsStore itself MUST reject any non-None LED config on locked no-LED boards
  C5cSettings illegal_gpio24 = settings.data();
  SettingsStore::setLedConfig(illegal_gpio24, LedConfig{LedKind::Gpio, 24, true});
  assert(!settings.apply(illegal_gpio24, true));
  assert(settings.data().led_kind == static_cast<uint8_t>(LedKind::None));
  assert(settings.data().led_gpio == -1);

  // #LED,none is permitted and invokes hardware saveLedConfig(None)
  const int hw_led_saves_before = hal.led_save_calls_;
  hal.clearOutputs();
  qm.handleLine(makeCtx("#LED,none", kPortUsb, hal.now_ms_, true, true), eff);
  assert(settings.data().led_kind == static_cast<uint8_t>(LedKind::None));
  assert(settings.data().led_gpio == -1);
  assert(hal.led_save_calls_ == hw_led_saves_before + 1);

  // Hardware saveLedConfig failure surfaces honestly as LED,err,storage
  hal.led_save_ok_ = false;
  hal.clearOutputs();
  qm.handleLine(makeCtx("#LED,none", kPortUsb, hal.now_ms_, true, true), eff);
  bool saw_storage_err = false;
  for (const auto& s : hal.usb_lines_) {
    if (s.find(",LED,err,storage") != std::string::npos) saw_storage_err = true;
  }
  assert(saw_storage_err);
  assert(!settings.isDirty());
  hal.led_save_ok_ = true;
#else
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
#endif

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
#if C5C_QM_LOCK_LED_NONE
    assert(nvs.save_calls == 2);
    assert(nvs.blob.size() == sizeof(C5cSettings));
    assert(hal.led_save_calls_ == 0);
    assert(eng.settings().data().led_kind == static_cast<uint8_t>(LedKind::None));
    assert(eng.settings().data().led_gpio == -1);
#else
    assert(nvs.save_calls >= 3);
    assert(nvs.blob.size() == sizeof(C5cSettings));
    assert(hal.saved_led_.kind == LedKind::Gpio);
    assert(hal.saved_led_.gpio == 4);
    assert(hal.saved_led_.active_low == true);
#endif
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
#if C5C_QM_LOCK_LED_NONE
    assert(eng.settings().data().led_kind == static_cast<uint8_t>(LedKind::None));
    assert(eng.settings().data().led_gpio == -1);
    assert(hal.saved_led_.kind == LedKind::None);
    assert(hal.saved_led_.gpio == -1);
#else
    assert(hal.saved_led_.kind == LedKind::Gpio);
    assert(hal.saved_led_.gpio == 4);
    assert(hal.saved_led_.active_low == true);
#endif

    // FACTORY clears persistent blob
    const char* factory = "FACTORY\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(factory), strlen(factory));
    assert(nvs.clear_calls == 1);
    assert(nvs.blob.empty());
    assert(eng.evil().bandMode() == BandMode::All);
  }

  // Boot 3: legacy individual LED key migration & pre-upgrade NVS gpio=24 sanitization
  {
    MemorySettingsHal legacy_nvs;
    legacy_nvs.has_legacy_led = true;
    legacy_nvs.legacy_led = LedConfig{LedKind::Ws2812, 8, false};
    MockHal hal;
    CompanionEngine eng(hal, hal, hal, &legacy_nvs);
    eng.begin();
#if C5C_QM_LOCK_LED_NONE
    assert(!eng.settings().wasMigratedFromLegacy());
    assert(hal.led_save_calls_ == 0);
    assert(eng.settings().data().led_kind == static_cast<uint8_t>(LedKind::None));
    assert(eng.settings().data().led_gpio == -1);

    // Pre-upgrade cfg_v2 blob carrying gpio=24 (BL1532MSOP SEL) + active_low=1 MUST be sanitized on boot
    MemorySettingsHal ota_nvs;
    C5cSettings stale_led;
    SettingsStore::fillDefaults(stale_led);
    stale_led.band_mode = static_cast<uint8_t>(BandMode::Band5G);
    stale_led.led_kind = static_cast<uint8_t>(LedKind::Gpio);
    stale_led.led_gpio = 24;
    stale_led.led_active_low = 1U;
    stale_led.crc32 = SettingsStore::computeCrc32(stale_led);
    ota_nvs.blob.assign(reinterpret_cast<const uint8_t*>(&stale_led),
                        reinterpret_cast<const uint8_t*>(&stale_led) + sizeof(stale_led));
    MockHal hal_ota;
    CompanionEngine eng_ota(hal_ota, hal_ota, hal_ota, &ota_nvs);
    eng_ota.begin();
    assert(eng_ota.evil().bandMode() == BandMode::Band5G);
    assert(eng_ota.settings().data().led_kind == static_cast<uint8_t>(LedKind::None));
    assert(eng_ota.settings().data().led_gpio == -1);
    assert(hal_ota.saved_led_.kind == LedKind::None);
    assert(hal_ota.saved_led_.gpio == -1);
#else
    assert(eng.settings().wasMigratedFromLegacy());
    assert(legacy_nvs.blob.size() == sizeof(C5cSettings));
    assert(hal.saved_led_.kind == LedKind::Ws2812);
    assert(hal.saved_led_.gpio == 8);
    assert(hal.saved_led_.active_low == false);
#endif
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

bool verifyQmFrameXor(const std::string& line) {
  if (line.size() < 6 || line[0] != '@' || line.back() != '\n') return false;
  const size_t star = line.rfind('*');
  if (star == std::string::npos || star + 4 != line.size()) return false;
  const uint8_t x = ProtoQuartermaster::computeXor(line.data() + 1, star - 1);
  char hex[4];
  snprintf(hex, sizeof(hex), "%02X", static_cast<unsigned>(x));
  return line[star + 1] == hex[0] && line[star + 2] == hex[1];
}

void test_qm01_identity_2048_dedup_and_5_slice_streaming() {
  static_assert(sizeof(QmWifiDedupEntry) == 12, "QmWifiDedupEntry must be 12B");
  static_assert(sizeof(QmBleDedupEntry) == 12, "QmBleDedupEntry must be 12B");
  static_assert(sizeof(QmScratchPoolLayout) <= 32768U, "QmScratchPoolLayout must fit 32KB");

  // -------------------------------------------------------------------------
  // Part A: @I 6-byte factory MAC vs legacy 8-byte EUI-64 prefix migration frame
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    // 1) Explicit factory identity is emitted even when the legacy MAC matches.
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.usb_lines_.size() == 3U);
    assert(hal.usb_lines_[0].rfind("@A,0,HELLO,ok,*", 0) == 0);
    assert(hal.usb_lines_[1].rfind("@I,1,44bd8ddb4914,44bd8ddb4914,efuse6*", 0) == 0);
    assert(hal.usb_lines_[2].rfind("@H,1,44bd8ddb4914,", 0) == 0);
    for (const auto& line : hal.usb_lines_) assert(verifyQmFrameXor(line));
    assert(eng.qm().nextSeq() == 1U);

    // 2) Diverged ESP32-C5 EUI-64 6B prefix -> @I emitted immediately before @H without consuming seq_
    const uint8_t legacy_eui64_prefix[6] = {0x44, 0xBD, 0x8D, 0xFF, 0xFE, 0xDB};
    hal.setLegacyEui64Mac(legacy_eui64_prefix);
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.usb_lines_.size() == 3U);
    assert(verifyQmFrameXor(hal.usb_lines_[0]));
    assert(verifyQmFrameXor(hal.usb_lines_[1]));
    assert(verifyQmFrameXor(hal.usb_lines_[2]));
    assert(hal.usb_lines_[0].rfind("@A,1,HELLO,ok,*", 0) == 0);
    assert(hal.usb_lines_[1].rfind("@I,1,44bd8ddb4914,44bd8dfffedb,efuse6*", 0) == 0);
    assert(hal.usb_lines_[2].rfind("@H,1,44bd8ddb4914,", 0) == 0);
    // seq_ MUST remain 2 (only incremented once by @A, never by @I or @H)
    assert(eng.qm().nextSeq() == 2U);

    // Next command ACK proves seq_ == 2
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#IDENT,2\n"), 9);
    assert(hal.usb_lines_.size() == 1U);
    assert(hal.usb_lines_[0].rfind("@A,2,IDENT,ok,2*", 0) == 0);
    assert(eng.qm().nextSeq() == 3U);

    // Periodic 10s idle @H heartbeat MUST also emit @I immediately before @H without touching seq_
    hal.clearOutputs();
    hal.now_ms_ += kC5cQmHelloIdleMs + 50U;
    eng.tick();
    assert(hal.usb_lines_.size() == 2U);
    assert(hal.usb_lines_[0].rfind("@I,1,44bd8ddb4914,44bd8dfffedb,efuse6*", 0) == 0);
    assert(hal.usb_lines_[1].rfind("@H,1,44bd8ddb4914,", 0) == 0);
    assert(eng.qm().nextSeq() == 3U);
  }

  // -------------------------------------------------------------------------
  // Part B: 32KB pool 2048-slot Wi-Fi hash dedup, RSSI rules, backpressure & oldest eviction
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    // Single-slice plan (2.4G ch6 only) so each tick runs exactly 1 active scan
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#PLAN,1,US,0040,0001,30,80,110,0\n#START\n"), 40);
    assert(eng.qm().isRunning());
    assert(eng.qm().sliceCount() == 1U);
    hal.clearOutputs();

    auto makeIdxMac = [](uint32_t idx, uint8_t out[6]) {
      out[0] = 0x02U;
      out[1] = 0x51U;
      out[2] = 0x4DU;
      out[3] = static_cast<uint8_t>((idx >> 16) & 0xFFU);
      out[4] = static_cast<uint8_t>((idx >> 8) & 0xFFU);
      out[5] = static_cast<uint8_t>(idx & 0xFFU);
    };

    // Insert all 2,048 distinct BSSIDs across 64 batches of 32 APs (8x RadioCore's 256-slot table!)
    size_t total_w_emitted = 0U;
    for (uint32_t batch = 0U; batch < 64U; ++batch) {
      hal.canned_aps_.clear();
      for (uint32_t j = 0U; j < 32U; ++j) {
        uint8_t mac[6];
        makeIdxMac(batch * 32U + j, mac);
        hal.canned_aps_.push_back(MockHal::makeAp(mac, "D", 6, -70));
      }
      hal.clearOutputs();
      hal.now_ms_ += 60U;
      // Keep host alive well within 30s timeout
      if ((batch % 16U) == 15U) {
        eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
        hal.clearOutputs();
      }
      eng.tick();
      for (const auto& l : hal.usb_lines_) {
        if (l.rfind("@W,", 0) == 0) total_w_emitted++;
      }
    }
    assert(total_w_emitted == 2048U);
    assert(eng.qm().wifiDedupCount() == 2048U);
    assert(eng.qm().networksReported() == 2048U);

    // Re-observing ALL 2,048 BSSIDs at identical RSSI (-70) within 30s MUST emit ZERO @W frames!
    for (uint32_t batch = 0U; batch < 64U; ++batch) {
      hal.canned_aps_.clear();
      for (uint32_t j = 0U; j < 32U; ++j) {
        uint8_t mac[6];
        makeIdxMac(batch * 32U + j, mac);
        hal.canned_aps_.push_back(MockHal::makeAp(mac, "D", 6, -70));
      }
      hal.clearOutputs();
      hal.now_ms_ += 60U;
      if ((batch % 16U) == 15U) {
        eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
        hal.clearOutputs();
      }
      eng.tick();
      assert(!hasPrefix(hal.usb_lines_, "@W,"));
    }

    // RSSI rules on entry #500 (still in 2048-slot table, originally reported at -70):
    // 1) Weaker below -92 floor (-93) -> suppressed
    uint8_t mac500[6];
    makeIdxMac(500U, mac500);
    hal.canned_aps_.clear();
    hal.canned_aps_.push_back(MockHal::makeAp(mac500, "D", 6, -93));
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(!hasPrefix(hal.usb_lines_, "@W,"));

    // 2) Weaker >= -92 (-88 < -70) -> immediately reported
    hal.canned_aps_[0].rssi = -88;
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(hasPrefix(hal.usb_lines_, "@W,"));

    // 3) Stronger (-58 > -70) -> immediately reported
    hal.canned_aps_[0].rssi = -58;
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(hasPrefix(hal.usb_lines_, "@W,"));

    // 4) Backpressure full when 2049th new BSSID arrives: MUST increment lines_dropped_
    //    and MUST NOT insert into dedup table or evict any existing slot!
    uint8_t mac2048[6];
    makeIdxMac(2048U, mac2048);
    hal.canned_aps_.clear();
    hal.canned_aps_.push_back(MockHal::makeAp(mac2048, "New2048", 6, -64));
    const uint32_t drops_before = eng.qm().linesDropped();
    const uint32_t rep_before = eng.qm().networksReported();
    hal.usb_backpressure_full_ = true;
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    hal.usb_backpressure_full_ = false;
    assert(eng.qm().linesDropped() > drops_before);
    assert(eng.qm().networksReported() == rep_before);

    // Clear backpressure -> mac2048 is now emitted AND evicts the oldest batch-0 slot (idx 0..31)!
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(hasPrefix(hal.usb_lines_, "@W,"));
    assert(eng.qm().wifiDedupCount() == 2048U);
    assert(eng.qm().networksReported() == rep_before + 1U);

    // Re-scanning mac2048 right away -> deduplicated (0 @W)
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(!hasPrefix(hal.usb_lines_, "@W,"));

    // Re-scanning batch 63 (newest, idx 2016..2047) -> all 32 still in table (0 @W)
    hal.canned_aps_.clear();
    for (uint32_t j = 0U; j < 32U; ++j) {
      uint8_t mac[6];
      makeIdxMac(63U * 32U + j, mac);
      hal.canned_aps_.push_back(MockHal::makeAp(mac, "D", 6, -70));
    }
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(!hasPrefix(hal.usb_lines_, "@W,"));

    // Re-scanning batch 0 (oldest, idx 0..31, shared oldest timestamp) -> exactly 1 evicted entry re-emits @W!
    hal.canned_aps_.clear();
    for (uint32_t j = 0U; j < 32U; ++j) {
      uint8_t mac[6];
      makeIdxMac(j, mac);
      hal.canned_aps_.push_back(MockHal::makeAp(mac, "D", 6, -70));
    }
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    size_t re_emitted_from_batch0 = 0U;
    for (const auto& l : hal.usb_lines_) {
      if (l.rfind("@W,", 0) == 0) re_emitted_from_batch0++;
    }
    assert(re_emitted_from_batch0 == 1U);

    // 5) 30,000 ms periodic re-report rule (keep host session alive with #HELLO at +15s)
    hal.canned_aps_.clear();
    hal.canned_aps_.push_back(MockHal::makeAp(mac2048, "New2048", 6, -64));
    hal.now_ms_ += 15000U;
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    hal.now_ms_ += 16000U;  // Total 31s >= 30s since mac2048 was last reported
    hal.clearOutputs();
    eng.tick();
    assert(hasPrefix(hal.usb_lines_, "@W,"));
  }

  // -------------------------------------------------------------------------
  // Part C: <=550ms 5-slice async scheduler + exact per-slice midpoint age_ms streaming
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();

    // JP full dual-band plan activates all 5 non-empty slices:
    //   [0] 2.4G Active (1..11)
    //   [1] 2.4G Passive (12..14)
    //   [2] 5G UNII-1/3 Active (36..48)
    //   [3] 5G DFS UNII-2A/2C-Low Passive (52..64, 100..112)
    //   [4] 5G DFS UNII-2C-High/UNII-4 Passive (116..144)
    const uint8_t m0[6] = {0x12, 0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t m1[6] = {0x12, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t m2[6] = {0x12, 0x00, 0x00, 0x00, 0x00, 0x02};
    const uint8_t m3[6] = {0x12, 0x00, 0x00, 0x00, 0x00, 0x03};
    const uint8_t m4[6] = {0x12, 0x00, 0x00, 0x00, 0x00, 0x04};
    hal.canned_aps_.push_back(MockHal::makeAp(m0, "S0", 6,   -50));
    hal.canned_aps_.push_back(MockHal::makeAp(m1, "S1", 13,  -55));
    hal.canned_aps_.push_back(MockHal::makeAp(m2, "S2", 36,  -60));
    hal.canned_aps_.push_back(MockHal::makeAp(m3, "S3", 52,  -65));
    hal.canned_aps_.push_back(MockHal::makeAp(m4, "S4", 140, -70));

    const char* plan_cmd = "#PLAN,5,JP,7ffe,001ffffe,30,80,110,0\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(plan_cmd), strlen(plan_cmd));
    assert(eng.qm().isRunning());
    assert(eng.qm().sliceCount() == 5U);
    assert(!eng.qm().sliceAt(0).passive);
    assert(eng.qm().sliceAt(1).passive);
    assert(!eng.qm().sliceAt(2).passive);
    assert(eng.qm().sliceAt(3).passive);
    assert(eng.qm().sliceAt(4).passive);

    // Kick off slice 0
    hal.clearOutputs();
    eng.tick();
    assert(hal.async_state_ == AsyncScanPoll::Pending);
    assert(!hasPrefix(hal.usb_lines_, "@W,"));
    assert(eng.qm().sweepsCompleted() == 0U);

    const uint32_t slice_durs[5] = {200U, 330U, 240U, 440U, 500U};  // all <= 550ms
    const char* expected_needle[5] = {
        ",100,12:00:00:00:00:00,-50,6,2437,",
        ",165,12:00:00:00:00:01,-55,13,2472,",
        ",120,12:00:00:00:00:02,-60,36,5180,",
        ",220,12:00:00:00:00:03,-65,52,5260,",
        ",250,12:00:00:00:00:04,-70,140,5700,",
    };

    for (uint8_t s = 0U; s < 5U; ++s) {
      hal.clearOutputs();
      hal.now_ms_ += slice_durs[s];
      hal.completeAsyncScanNow(true);
      eng.tick();

      // @W for slice s MUST stream immediately upon slice completion with exact midpoint age_ms
      size_t w_cnt = 0U;
      bool matched = false;
      for (const auto& l : hal.usb_lines_) {
        assert(verifyQmFrameXor(l));
        if (l.rfind("@W,", 0) == 0) {
          w_cnt++;
          if (l.find(expected_needle[s]) != std::string::npos) {
            matched = true;
          }
        }
      }
      assert(w_cnt == 1U);
      assert(matched);

      if (s < 4U) {
        // Sweep counter MUST NOT increment until all 5 slices finish; next slice already in-flight
        assert(eng.qm().sweepsCompleted() == 0U);
        assert(hal.async_state_ == AsyncScanPoll::Pending);
      } else {
        assert(eng.qm().sweepsCompleted() == 1U);
        assert(eng.qm().lastFullSweepMs() == (200U + 330U + 240U + 440U + 500U));
      }
    }

    // Advance past 2000ms status interval and verify wire @S frame embeds sweeps=1,last_sweep_ms=1710,networks_reported=5
    hal.clearOutputs();
    hal.now_ms_ += 400U;
    eng.tick();
    bool saw_wire_s = false;
    for (const auto& l : hal.usb_lines_) {
      if (l.rfind("@S,", 0) == 0) {
        assert(verifyQmFrameXor(l));
        if (l.find(",1,1710,5,0,") != std::string::npos) {
          saw_wire_s = true;
        }
      }
    }
    assert(saw_wire_s);
  }

  // -------------------------------------------------------------------------
  // Part D: Cross-protocol country restore on #START & 5-slice 0-AP PHY recal self-heal
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    const uint8_t m_jp13[6] = {0x34, 0x00, 0x00, 0x00, 0x00, 0x13};
    hal.canned_aps_.push_back(MockHal::makeAp(m_jp13, "JpCh13", 13, -55));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();

    // Configure QM with JP (ch13 allowed), mutate RadioCore country to US externally (ch13 disallowed),
    // then re-enter QM with bare #START -> QM MUST re-apply JP so ch13 is scanned and reported!
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#PLAN,2,JP,2000,0001,30,80,110,0\n"), 33);
    assert(const_cast<RadioCore&>(eng.radio()).setCountry("US"));
    assert(strcmp(eng.radio().currentCountry().cc, "US") == 0);
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#START\n"), 7);
    assert(strcmp(eng.radio().currentCountry().cc, "JP") == 0);
    hal.now_ms_ += 100U;
    eng.tick();
    assert(hasPrefix(hal.usb_lines_, "@W,"));

    // Boot 0-AP dual-band 5-slice QM cycle triggers one-shot PHY calibration self-heal
    MockHal empty_hal;
    CompanionEngine empty_eng(empty_hal, empty_hal, empty_hal);
    empty_eng.begin();
    empty_eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#START\n"), 7);
    empty_hal.now_ms_ += 100U;
    empty_eng.tick();
    assert(empty_eng.qm().sweepsCompleted() == 1U);
    assert(empty_hal.erase_phy_cal_calls_ == 1);

    // Negative check (QM-01 NOTE): single-band 2.4G-only 0-AP QM cycle MUST NOT trigger PHY recal
    MockHal single_hal;
    CompanionEngine single_eng(single_hal, single_hal, single_hal);
    single_eng.begin();
    const char* single_plan = "#PLAN,1,US,0040,0001,30,80,110,0\n#START\n";
    single_eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(single_plan), strlen(single_plan));
    single_hal.now_ms_ += 100U;
    single_eng.tick();
    assert(single_eng.qm().sweepsCompleted() == 1U);
    assert(single_hal.erase_phy_cal_calls_ == 0);
  }

  printf("  [PASS] test_qm01_identity_2048_dedup_and_5_slice_streaming\n");
}

void test_qm02_ondemand_nimble_200ms_stagger_and_512_ble_dedup() {
  // -------------------------------------------------------------------------
  // Part A: Single-source BLE AD parser & malformed TLV bounds safety (ASan)
  // -------------------------------------------------------------------------
  {
    assert(mapBleAdvEventTypeToFlags(kBleAdvEvtInd) == 0x03U);
    assert(mapBleAdvEventTypeToFlags(kBleAdvEvtDirInd) == 0x01U);
    assert(mapBleAdvEventTypeToFlags(kBleAdvEvtScanInd) == 0x02U);
    assert(mapBleAdvEventTypeToFlags(kBleAdvEvtNonconnInd) == 0x00U);
    assert(mapBleAdvEventTypeToFlags(kBleAdvEvtScanRsp) == 0x06U);
    assert((mapBleAdvEventTypeToFlags(kBleAdvEvtScanRsp) & kBleFlagConnectable) == 0U);
    assert(mapBleAdvEventTypeToFlags(0xFFU) == 0x00U);

    // Short name (0x08) followed by Complete name (0x09) + Apple LE mfg_id (0x4C, 0x00 -> 0x004C)
    const uint8_t ad_full[] = {
        3, 0x08, 'H', 'i',
        6, 0x09, 'S', 'c', 'o', 'u', 't',
        5, 0xFF, 0x4C, 0x00, 0x02, 0x15,
        0,  // zero padding terminator
        4, 0xFF, 0xAA, 0xBB, 0xCC,
    };
    RawBleObservation obs{};
    parseBleAdvertisingData(ad_full, sizeof(ad_full), &obs);
    assert(obs.has_mfg_id && obs.mfg_id == 0x004CU);
    assert(obs.name_len == 5U && memcmp(obs.name, "Scout", 5U) == 0);

    // Truncated / malformed AD payloads must stop safely without OOB read
    const uint8_t ad_trunc1[] = {10, 0x09, 'A', 'B'};
    parseBleAdvertisingData(ad_trunc1, sizeof(ad_trunc1), &obs);
    assert(!obs.has_mfg_id && obs.name_len == 0U);

    const uint8_t ad_trunc_mfg[] = {2, 0xFF, 0x4C};  // payload_len == 1 < 2
    parseBleAdvertisingData(ad_trunc_mfg, sizeof(ad_trunc_mfg), &obs);
    assert(!obs.has_mfg_id);

    const uint8_t ad_len_one[] = {1, 0x09};
    parseBleAdvertisingData(ad_len_one, sizeof(ad_len_one), &obs);
    assert(obs.name_len == 0U);

    // Overlong Complete Local Name (> 64 bytes): exact 64B kept, 65B truncated to 64B
    uint8_t ad_64[66];
    ad_64[0] = 65;
    ad_64[1] = 0x09;
    memset(ad_64 + 2, 'Y', 64);
    parseBleAdvertisingData(ad_64, sizeof(ad_64), &obs);
    assert(obs.name_len == 64U && obs.name[63] == 'Y');

    uint8_t ad_long[72];
    ad_long[0] = 71;
    ad_long[1] = 0x09;
    memset(ad_long + 2, 'Z', 70);
    parseBleAdvertisingData(ad_long, sizeof(ad_long), &obs);
    assert(obs.name_len == kBleMaxNameBytes && obs.name[63] == 'Z');

    // Short name (0x08) placed AFTER Complete name (0x09) MUST NOT overwrite Complete name
    const uint8_t ad_complete_first[] = {5, 0x09, 'F', 'u', 'l', 'l', 3, 0x08, 'S', 'h'};
    parseBleAdvertisingData(ad_complete_first, sizeof(ad_complete_first), &obs);
    assert(obs.name_len == 4U && memcmp(obs.name, "Full", 4U) == 0);

    // field_len == 255 overflow guard, empty buffer, and nullptr out_obs
    const uint8_t ad_255[] = {255, 0x09, 'A', 'B'};
    parseBleAdvertisingData(ad_255, sizeof(ad_255), &obs);
    assert(obs.name_len == 0U && !obs.has_mfg_id);
    parseBleAdvertisingData(ad_255, 0U, &obs);
    assert(obs.name_len == 0U && !obs.has_mfg_id);
    parseBleAdvertisingData(nullptr, 10, &obs);
    assert(obs.name_len == 0U && !obs.has_mfg_id);
    parseBleAdvertisingData(ad_full, sizeof(ad_full), nullptr);
  }

  // -------------------------------------------------------------------------
  // Part B: 0 RAM tax when inactive + dual 48KiB/64KiB admission watchdog
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.ble_heap_cost_bytes_ = 32768U;
    hal.free_heap_ = 160000U;
    hal.largest_free_block_override_ = 90000;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    assert(hal.ble_start_calls_ == 0);
    assert(!hal.ble_observer_active_);

    // Non-BLE session (#HELLO + #PLAN ble=0 + #PLAN ble=1 while idle) -> still 0 BLE init!
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.usb_lines_.size() == 3U);
    assert(hal.usb_lines_[1].rfind("@I,1,44bd8ddb4914,44bd8ddb4914,efuse6*", 0) == 0);
    assert(hal.usb_lines_[2].find("+ble+obsclock1,") != std::string::npos);
    assert(hal.ble_start_calls_ == 0);

    const char* p_off = "#PLAN,1,US,0040,0001,30,80,110,0\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_off), strlen(p_off));
    hal.now_ms_ += 100U;
    eng.tick();
    assert(hal.ble_start_calls_ == 0);
    assert(!eng.qm().isBleActive());

    const char* stop_cmd = "#STOP\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(stop_cmd), strlen(stop_cmd));
    const char* p_idle_on = "#PLAN,2,US,0040,0001,30,80,110,1\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_idle_on), strlen(p_idle_on));
    assert(hal.ble_start_calls_ == 0);  // Idle MUST keep 0 RAM tax even after #PLAN ble=1

    // Guard 1: freeHeap < 64 KiB (65535) with ample largest block (60000) -> REFUSED
    hal.free_heap_ = 65535U;
    hal.largest_free_block_override_ = 60000;
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#START\n"), 7);
    assert(hal.ble_start_calls_ == 0);
    assert(eng.qm().isBleDisabledLowMem());
    bool saw_low_mem = false;
    for (const auto& l : hal.usb_lines_) {
      if (l.find(",ble disabled: low memory*") != std::string::npos) saw_low_mem = true;
    }
    assert(saw_low_mem);

    // @H MUST strip "+ble" immediately after low-memory degradation
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.usb_lines_[1].find("+ble") == std::string::npos);
  }

  {
    // Guard 2: freeHeap ample (90000), largestBlock < 16 KiB (16383) -> REFUSED
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.ble_heap_cost_bytes_ = 32768U;
    hal.free_heap_ = 90000U;
    hal.largest_free_block_override_ = 16383;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const char* p_try2 = "#PLAN,3,US,0040,0001,30,80,110,1\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_try2), strlen(p_try2));
    assert(hal.ble_start_calls_ == 0);
    assert(eng.qm().isBleDisabledLowMem());
  }

  {
    // Exact threshold PASS: freeHeap == 65536, largestBlock == 16384 -> ALLOWED
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.ble_heap_cost_bytes_ = 0U;
    hal.free_heap_ = 65536U;
    hal.largest_free_block_override_ = 16384;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const char* p_pass = "#PLAN,4,US,0040,0001,30,80,110,1\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_pass), strlen(p_pass));
    assert(hal.ble_start_calls_ == 1);
    assert(eng.qm().isBleActive());
    assert(!eng.qm().isBleDisabledLowMem());
  }

  {
    // Same-power-cycle #START -> #STOP -> fragmented heap (36 KiB lfb / 78.7 KiB free) -> 2nd & 3rd #START MUST re-enable BLE
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.ble_heap_cost_bytes_ = 38500U;
    hal.free_heap_ = 78944U;
    hal.largest_free_block_override_ = 61428;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const char* p_on = "#PLAN,5,US,0040,0001,30,80,110,1\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_on), strlen(p_on));
    assert(hal.ble_start_calls_ == 1 && eng.qm().isBleActive());
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#STOP\n"), 6);
    assert(hal.ble_stop_calls_ == 1 && !eng.qm().isBleActive());

    // Simulate real ESP-IDF 5.5 TLSF post-#STOP fragmentation on ESP32-C5 4MB no-PSRAM
    // (HIL-measured: 78,752 B free with TLSF bucket ceiling at 24,564 B = 24 KiB - 12 B header)
    hal.free_heap_ = 78752U;
    hal.largest_free_block_override_ = 24564;
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#START\n"), 7);
    assert(hal.ble_start_calls_ == 2 && eng.qm().isBleActive() && !eng.qm().isBleDisabledLowMem());
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#STOP\n"), 6);
    assert(hal.ble_stop_calls_ == 2 && !eng.qm().isBleActive());
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#START\n"), 7);
    assert(hal.ble_start_calls_ == 3 && eng.qm().isBleActive() && !eng.qm().isBleDisabledLowMem());

    // Transient low-mem degrade must unlock once heap recovers on #STOP -> #START
    hal.largest_free_block_override_ = 12287;
    hal.now_ms_ += 60U;
    eng.tick();
    assert(eng.qm().isBleDisabledLowMem() && !eng.qm().isBleActive());
    hal.largest_free_block_override_ = 36000;
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#STOP\n"), 6);
    assert(!eng.qm().isBleDisabledLowMem());
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.usb_lines_[2].find("+ble") != std::string::npos);
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#START\n"), 7);
    assert(hal.ble_start_calls_ == 4 && eng.qm().isBleActive());
  }

  // -------------------------------------------------------------------------
  // Part C: 200ms stagger window + ADV_IND/SCAN_RSP separate @B lines + no Wi-Fi preemption
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.async_scan_mode_ = true;
    hal.ble_heap_cost_bytes_ = 32768U;
    hal.free_heap_ = 160000U;
    hal.largest_free_block_override_ = -1;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();

    const uint8_t ap_mac[6] = {0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x01};
    const uint8_t b_mac[6]  = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01};
    hal.canned_aps_.push_back(MockHal::makeAp(ap_mac, "StagAp", 6, -55));

    // Dual-slice US plan: slice 0 (2.4G ch6 Active), slice 1 (5G ch36 Active)
    const char* p_stag = "#PLAN,1,US,0040,0002,30,80,110,1\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_stag), strlen(p_stag));
    assert(eng.qm().sliceCount() == 2U);
    assert(eng.qm().isBleActive());

    // Launch Wi-Fi slice 0
    eng.tick();
    assert(hal.async_start_calls_ == 1);
    assert(hal.ble_window_start_calls_ == 0);

    // Complete Wi-Fi slice 0 -> emits @W and enters 200ms BLE stagger window (NO Wi-Fi slice 1 yet!)
    hal.clearOutputs();
    hal.now_ms_ += 120U;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(hasPrefix(hal.usb_lines_, "@W,"));
    assert(hal.ble_window_start_calls_ == 1);
    assert(hal.ble_window_duration_ms_ == 200U);
    assert(hal.async_start_calls_ == 1);  // MUST NOT start slice 1 during BLE window

    // Mid-window (+100ms): push ADV_IND (no name/mfg) and SCAN_RSP (with name + mfg 0x004C)
    hal.now_ms_ += 100U;
    const uint8_t ad_empty[] = {2, 0x01, 0x06};
    const uint8_t ad_rsp[]   = {6, 0x09, 'P', 'i', 'n', 'g', '1', 5, 0xFF, 0x4C, 0x00, 0x10, 0x05};
    hal.pushMockBleFrame(b_mac, 1U, -65, kBleAdvEvtInd, ad_empty, sizeof(ad_empty), hal.now_ms_ - 40U);
    hal.pushMockBleFrame(b_mac, 1U, -65, kBleAdvEvtScanRsp, ad_rsp, sizeof(ad_rsp), hal.now_ms_ - 20U);

    hal.clearOutputs();
    eng.tick();
    assert(hal.async_start_calls_ == 1);  // Still inside 200ms BLE window!
    size_t b_cnt = 0U;
    bool saw_ind = false;
    bool saw_rsp = false;
    for (const auto& l : hal.usb_lines_) {
      assert(verifyQmFrameXor(l));
      if (l.rfind("@B,", 0) == 0) {
        b_cnt++;
        if (l.find(",40,DE:AD:BE:EF:00:01,1,-65,3,,*") != std::string::npos) saw_ind = true;
        if (l.find(",20,DE:AD:BE:EF:00:01,1,-65,6,004c,50696e6731*") != std::string::npos) saw_rsp = true;
      }
    }
    assert(b_cnt == 2U && saw_ind && saw_rsp);
    assert(eng.qm().devicesReported() == 1U);

    // Finish 200ms BLE window (+105ms -> total 205ms) -> MUST now launch Wi-Fi slice 1
    hal.now_ms_ += 105U;
    hal.clearOutputs();
    eng.tick();
    assert(hal.async_start_calls_ == 2);
    assert(!eng.qm().isBleWindowPending());
  }

  // -------------------------------------------------------------------------
  // Part D: 512-slot BLE dedup, Public/Random isolation, name/mfg补报, -92dBm, 30s, backpressure, eviction & @S
  // -------------------------------------------------------------------------
  {
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.free_heap_ = 200000U;
    hal.largest_free_block_override_ = 160000;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();

    const char* p_d = "#PLAN,1,US,0040,0001,30,80,110,1\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_d), strlen(p_d));
    hal.clearOutputs();

    auto makeBleMac = [](uint32_t idx, uint8_t out[6]) {
      out[0] = 0xC0U;
      out[1] = 0x42U;
      out[2] = 0x4CU;
      out[3] = static_cast<uint8_t>((idx >> 16) & 0xFFU);
      out[4] = static_cast<uint8_t>((idx >> 8) & 0xFFU);
      out[5] = static_cast<uint8_t>(idx & 0xFFU);
    };

    // Helper: push frames and run a 200ms stagger tick window
    auto flushBleFrames = [&](uint32_t dt_ms) {
      hal.now_ms_ += dt_ms;
      hal.clearOutputs();
      eng.tick();  // runs Wi-Fi slice + starts 200ms BLE window
      hal.now_ms_ += 10U;
      eng.tick();  // drains BLE queue
      std::vector<std::string> out = hal.usb_lines_;
      hal.now_ms_ += 210U;
      eng.tick();  // ends BLE window
      return out;
    };

    // Fill all 512 slots across 32 batches of 16 devices (addr=0..511, public=0, no name/mfg)
    size_t total_b = 0U;
    for (uint32_t batch = 0U; batch < 32U; ++batch) {
      for (uint32_t j = 0U; j < 16U; ++j) {
        uint8_t mac[6];
        makeBleMac(batch * 16U + j, mac);
        hal.pushMockBleFrame(mac, 0U, -70, kBleAdvEvtInd, nullptr, 0U);
      }
      if ((batch % 8U) == 7U) {
        eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
      }
      auto lines = flushBleFrames(60U);
      for (const auto& l : lines) {
        if (l.rfind("@B,", 0) == 0) total_b++;
      }
    }
    assert(total_b == 512U);
    assert(eng.qm().bleDedupCount() == 512U);
    assert(eng.qm().devicesReported() == 512U);

    // Re-observing device #100 with same addr_type/RSSI & no new name/mfg -> suppressed
    uint8_t mac100[6];
    makeBleMac(100U, mac100);
    hal.pushMockBleFrame(mac100, 0U, -70, kBleAdvEvtInd, nullptr, 0U);
    assert(!hasPrefix(flushBleFrames(60U), "@B,"));

    // First name discovery on device #100 -> immediately re-reported with exact payload (devicesReported stays 512!)
    const uint8_t ad_name[] = {4, 0x09, 'B', 'o', 'x'};
    hal.pushMockBleFrame(mac100, 0U, -70, kBleAdvEvtScanRsp, ad_name, sizeof(ad_name));
    auto name_lines = flushBleFrames(60U);
    bool saw_name_b = false;
    for (const auto& l : name_lines) {
      if (l.find(",C0:42:4C:00:00:64,0,-70,6,,426f78*") != std::string::npos) saw_name_b = true;
    }
    assert(saw_name_b);
    assert(eng.qm().devicesReported() == 512U);
    // Repeat name -> suppressed
    hal.pushMockBleFrame(mac100, 0U, -70, kBleAdvEvtScanRsp, ad_name, sizeof(ad_name));
    assert(!hasPrefix(flushBleFrames(60U), "@B,"));

    // First mfg_id discovery on device #100 -> immediately re-reported with exact LE mfg_id 004c
    const uint8_t ad_mfg[] = {4, 0xFF, 0x4C, 0x00, 0x01};
    hal.pushMockBleFrame(mac100, 0U, -70, kBleAdvEvtInd, ad_mfg, sizeof(ad_mfg));
    auto mfg_lines = flushBleFrames(60U);
    bool saw_mfg_b = false;
    for (const auto& l : mfg_lines) {
      if (l.find(",C0:42:4C:00:00:64,0,-70,3,004c,*") != std::string::npos) saw_mfg_b = true;
    }
    assert(saw_mfg_b);
    assert(eng.qm().devicesReported() == 512U);
    // Repeat mfg_id -> suppressed
    hal.pushMockBleFrame(mac100, 0U, -70, kBleAdvEvtInd, ad_mfg, sizeof(ad_mfg));
    assert(!hasPrefix(flushBleFrames(60U), "@B,"));

    // Weaker below -92 floor (-93) -> suppressed; weaker >= -92 (-90) -> reported; stronger (-55) -> reported
    hal.pushMockBleFrame(mac100, 0U, -93, kBleAdvEvtInd, nullptr, 0U);
    assert(!hasPrefix(flushBleFrames(60U), "@B,"));
    hal.pushMockBleFrame(mac100, 0U, -90, kBleAdvEvtInd, nullptr, 0U);
    auto weak_lines = flushBleFrames(60U);
    bool saw_weak_b = false;
    for (const auto& l : weak_lines) {
      if (l.find(",C0:42:4C:00:00:64,0,-90,3,,*") != std::string::npos) saw_weak_b = true;
    }
    assert(saw_weak_b);
    hal.pushMockBleFrame(mac100, 0U, -55, kBleAdvEvtInd, nullptr, 0U);
    auto strong_lines = flushBleFrames(60U);
    bool saw_strong_b = false;
    for (const auto& l : strong_lines) {
      if (l.find(",C0:42:4C:00:00:64,0,-55,3,,*") != std::string::npos) saw_strong_b = true;
    }
    assert(saw_strong_b);

    // Backpressure full on new device #512 -> drops without inserting or incrementing devicesReported
    uint8_t mac512[6];
    makeBleMac(512U, mac512);
    const uint32_t drops_before = eng.qm().linesDropped();
    hal.pushMockBleFrame(mac512, 0U, -60, kBleAdvEvtInd, nullptr, 0U);
    hal.usb_backpressure_full_ = true;
    auto bp_lines = flushBleFrames(60U);
    hal.usb_backpressure_full_ = false;
    assert(!hasPrefix(bp_lines, "@B,"));
    assert(eng.qm().linesDropped() > drops_before);
    assert(eng.qm().devicesReported() == 512U);

    // Clear backpressure -> device #512 emits, evicts oldest slot (from batch 0), devicesReported == 513
    hal.pushMockBleFrame(mac512, 0U, -60, kBleAdvEvtInd, nullptr, 0U);
    assert(hasPrefix(flushBleFrames(60U), "@B,"));
    assert(eng.qm().bleDedupCount() == 512U);
    assert(eng.qm().devicesReported() == 513U);

    // Same 6 bytes as mac512 with addr_type=1 (Random) is a distinct entry (isolates Public vs Random!)
    hal.pushMockBleFrame(mac512, 1U, -60, kBleAdvEvtInd, nullptr, 0U);
    assert(hasPrefix(flushBleFrames(60U), "@B,"));
    assert(eng.qm().devicesReported() == 514U);

    // 30s re-report rule on mac512 (public)
    hal.now_ms_ += 15000U;
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    hal.now_ms_ += 16000U;  // >= 30s elapsed
    hal.pushMockBleFrame(mac512, 0U, -60, kBleAdvEvtInd, nullptr, 0U);
    auto re30_lines = flushBleFrames(60U);
    assert(hasPrefix(re30_lines, "@B,"));

    // Wire @S exact 6th data field (index 6 after "@S") equals devices_reported == 514
    hal.clearOutputs();
    hal.now_ms_ += 2100U;
    eng.tick();
    bool saw_s_514 = false;
    for (const auto& l : hal.usb_lines_) {
      if (l.rfind("@S,", 0) == 0) {
        assert(verifyQmFrameXor(l));
        size_t pos = 0U;
        std::vector<std::string> fields;
        while (true) {
          const size_t comma = l.find(',', pos);
          if (comma == std::string::npos) {
            fields.push_back(l.substr(pos));
            break;
          }
          fields.push_back(l.substr(pos, comma - pos));
          pos = comma + 1U;
        }
        if (fields.size() == 11U && fields[6] == "514") saw_s_514 = true;
      }
    }
    assert(saw_s_514);
  }

  // -------------------------------------------------------------------------
  // Part E: Runtime <48KiB watchdog degradation + full teardown on all exits
  // -------------------------------------------------------------------------
  {
    // Realistic ESP32-C5 4MB no-PSRAM heap profile: ~79 KiB free / ~61 KiB largest pre-BLE,
    // ~38.5 KiB NimBLE cost -> ~40.5 KiB free / ~23.5 KiB largest post-BLE MUST stay active!
    MockHal hal;
    hal.ble_observer_supported_ = true;
    hal.ble_heap_cost_bytes_ = 38500U;
    hal.free_heap_ = 79000U;
    hal.largest_free_block_override_ = 61000;
    const uint8_t ap_mac[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x02};
    hal.canned_aps_.push_back(MockHal::makeAp(ap_mac, "AliveWifi", 6, -50));

    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const char* p_on = "#PLAN,1,US,0040,0001,30,80,110,1\n#START\n";
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_on), strlen(p_on));
    assert(hal.ble_observer_active_ && eng.qm().isBleActive());

    // First verify realistic post-BLE fragmentation (~23.5 KiB largest block, >= 12 KiB runtime floor) stays active
    {
      MockHal rh;
      rh.ble_observer_supported_ = true;
      rh.ble_heap_cost_bytes_ = 38500U;
      rh.free_heap_ = 79000U;
      rh.largest_free_block_override_ = 61000;
      CompanionEngine reng(rh, rh, rh);
      reng.begin();
      reng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_on), strlen(p_on));
      assert(rh.ble_observer_active_ && reng.qm().isBleActive());
      rh.largest_free_block_override_ = 23500;
      rh.now_ms_ += 60U;
      reng.tick();
      assert(rh.ble_observer_active_ && reng.qm().isBleActive());
      assert(!reng.qm().isBleDisabledLowMem());
    }

    // Drop largest contiguous block below 12 KiB runtime floor -> BLE unloads, @L emitted, @H drops +ble, Wi-Fi survives!
    hal.largest_free_block_override_ = 12287;
    hal.clearOutputs();
    hal.now_ms_ += 60U;
    eng.tick();
    assert(!hal.ble_observer_active_ && !eng.qm().isBleActive());
    assert(eng.qm().isBleDisabledLowMem());
    assert(hal.ble_stop_calls_ == 1);
    assert(hal.free_heap_ == 79000U);  // Heap 100% reclaimed
    assert(hasPrefix(hal.usb_lines_, "@W,"));
    bool saw_rt_log = false;
    for (const auto& l : hal.usb_lines_) {
      if (l.find(",ble disabled: low memory*") != std::string::npos) saw_rt_log = true;
    }
    assert(saw_rt_log);
    hal.clearOutputs();
    eng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("#HELLO\n"), 7);
    assert(hal.usb_lines_[1].find("+ble") == std::string::npos);

    // Also verify runtime free-heap floor (< 24 KiB) independently triggers unload
    {
      MockHal fh;
      fh.ble_observer_supported_ = true;
      fh.ble_heap_cost_bytes_ = 38500U;
      fh.free_heap_ = 79000U;
      fh.largest_free_block_override_ = 61000;
      CompanionEngine feng(fh, fh, fh);
      feng.begin();
      feng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_on), strlen(p_on));
      assert(fh.ble_observer_active_ && feng.qm().isBleActive());
      fh.largest_free_block_override_ = 20000;
      fh.free_heap_ = 24575U;
      fh.now_ms_ += 60U;
      feng.tick();
      assert(!fh.ble_observer_active_ && !feng.qm().isBleActive());
      assert(feng.qm().isBleDisabledLowMem());
    }

    // Exit checks: #STOP, #PLAN ble=0, 30s timeout, arbiter preemption (PING), #REBOOT
    auto checkTeardown = [&](const char* trigger_cmd, uint32_t advance_ms, bool preempt) {
      MockHal th;
      th.ble_observer_supported_ = true;
      th.ble_heap_cost_bytes_ = 20000U;
      th.free_heap_ = 160000U;
      th.largest_free_block_override_ = 100000;
      CompanionEngine teng(th, th, th);
      teng.begin();
      teng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_on), strlen(p_on));
      assert(th.ble_observer_active_);
      if (trigger_cmd) {
        teng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(trigger_cmd), strlen(trigger_cmd));
      } else if (preempt) {
        teng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>("PING\n"), 5);
      } else {
        th.now_ms_ += advance_ms;
        teng.tick();
      }
      assert(!th.ble_observer_active_);
      assert(th.ble_stop_calls_ == 1);
      assert(th.free_heap_ == 160000U);
    };
    checkTeardown("#STOP\n", 0U, false);
    checkTeardown("#PLAN,2,US,0040,0001,30,80,110,0\n", 0U, false);
    checkTeardown(nullptr, kC5cQmHostTimeoutMs + 100U, false);
    checkTeardown(nullptr, 0U, true);
    checkTeardown("#REBOOT\n", 0U, false);

    // Mid-BLE-window runtime <12KiB drop drains tail frames, unloads BLE, and advances slice cleanly
    MockHal wh;
    wh.ble_observer_supported_ = true;
    wh.ble_heap_cost_bytes_ = 38500U;
    wh.free_heap_ = 79000U;
    wh.largest_free_block_override_ = 61000;
    const uint8_t w_bmac[6] = {0xAA, 0xBB, 0x00, 0x00, 0x00, 0x09};
    CompanionEngine weng(wh, wh, wh);
    weng.begin();
    const char* p_2s = "#PLAN,1,US,0040,0002,30,80,110,1\n#START\n";
    weng.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(p_2s), strlen(p_2s));
    wh.now_ms_ += 60U;
    weng.tick();  // slice 0 completes -> enters 200ms BLE window
    assert(weng.qm().isBleWindowPending());
    wh.pushMockBleFrame(w_bmac, 0U, -62, kBleAdvEvtInd, nullptr, 0U);
    wh.largest_free_block_override_ = 12287;
    wh.clearOutputs();
    wh.now_ms_ += 20U;
    weng.tick();
    assert(!wh.ble_observer_active_ && !weng.qm().isBleWindowPending());
    assert(weng.qm().isBleDisabledLowMem());
    assert(hasPrefix(wh.usb_lines_, "@B,"));  // tail frame drained before teardown
  }

  printf("  [PASS] test_qm02_ondemand_nimble_200ms_stagger_and_512_ble_dedup\n");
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
  test_qm01_identity_2048_dedup_and_5_slice_streaming();
  test_qm02_ondemand_nimble_200ms_stagger_and_512_ble_dedup();
#else
  test_compiled_protocol_subset_pruning();
#endif
  printf("ALL PROTOCOL ARCHITECTURE TESTS PASSED.\n");
  return 0;
}
