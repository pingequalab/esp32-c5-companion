#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "promiscuous_ring.h"
#include "protocol_registry.h"
#include "radio_arbiter.h"
#include "c5c_board_config.h"
#include "c5c_format.h"
#include "c5c_protocol.h"
#include "settings_store.h"
#include "wifi_mgmt_parser.h"

namespace {

using namespace c5c;

class FakeSettingsHal : public ISettingsHal {
 public:
  std::vector<uint8_t> blob;
  int save_calls = 0;
  int clear_calls = 0;
  bool fail_save = false;
  bool has_legacy_led = false;
  LedConfig legacy_led{LedKind::None, -1, false};

  size_t loadBlob(void* out_buf, size_t max_len) override {
    if (blob.empty() || blob.size() > max_len) return 0;
    memcpy(out_buf, blob.data(), blob.size());
    return blob.size();
  }

  bool saveBlob(const void* data, size_t len) override {
    save_calls++;
    if (fail_save) return false;
    blob.assign(static_cast<const uint8_t*>(data),
                static_cast<const uint8_t*>(data) + len);
    return true;
  }

  void clearBlob() override {
    clear_calls++;
    blob.clear();
  }

  bool loadLegacyLedConfig(LedConfig* out_cfg) override {
    if (!has_legacy_led || !out_cfg) return false;
    *out_cfg = legacy_led;
    return true;
  }
};

class CaptureTransportHal : public ITransportHal {
 public:
  std::vector<std::string> captured;
  std::vector<bool>        nul_terminated;

  bool writeLine(Origin target, const char* data, size_t len) override {
    (void)target;
    captured.emplace_back(data, len);
    nul_terminated.push_back(data[len] == '\0');
    return true;
  }
  void uartTxAttach() override {}
  void uartTxDetach() override {}
  bool isUartTxAttached() const override { return true; }
  void uartTxFlush() override {}
};

class DummyAdapter : public IProtocolAdapter {
 public:
  DummyAdapter(ProtocolId id,
               const char* slug,
               uint8_t prio,
               uint8_t enable_bit,
               const char* token,
               const char* quiet_token = nullptr)
      : desc_{id, slug, prio, kProtoCapSession, enable_bit},
        token_(token),
        quiet_token_(quiet_token) {}

  const ProtocolDescriptor& descriptor() const override { return desc_; }

  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override {
    (void)port;
    if (quiet_token_ && fmt::strEq(line, len, quiet_token_)) {
      return MatchResult::MatchQuiet;
    }
    if (fmt::strEq(line, len, token_)) {
      return MatchResult::Match;
    }
    if (is_active_session && fmt::strStartsWith(line, len, "ACT:")) {
      return MatchResult::Match;
    }
    return MatchResult::NoMatch;
  }

  void reset() override { reset_count++; }
  void handleLine(const LineContext& ctx, DispatchEffect& effect) override {
    (void)ctx;
    (void)effect;
    handled_count++;
  }

  ProtocolDescriptor desc_;
  const char* token_;
  const char* quiet_token_;
  int reset_count = 0;
  int handled_count = 0;
};

void test_protocol_registry_ordering_uniqueness_and_filtering() {
  ProtocolRegistry reg;
  DummyAdapter p_low(ProtocolId::MarauderLite, "marauder", 50, 4, "scanall");
  DummyAdapter p_high(ProtocolId::Quartermaster, "qm", 10, 1, "#HELLO");
  DummyAdapter p_mid(ProtocolId::C5Plus, "c5p", 20, 3, "C5+HELLO", "C5+QUIET");
  DummyAdapter p_dup_id(ProtocolId::Quartermaster, "qm_dup", 5, 6, "#DUP");
  DummyAdapter p_dup_slug(static_cast<ProtocolId>(129), "c5p", 25, 7, "DUP_SLUG");
  DummyAdapter p_dup_bit(static_cast<ProtocolId>(130), "dupbit", 25, 3, "DUP_BIT");
  DummyAdapter p_bad_bit(static_cast<ProtocolId>(131), "badbit", 25, 32, "BAD_BIT");
  DummyAdapter p_custom(static_cast<ProtocolId>(static_cast<uint8_t>(ProtocolId::CustomBase) + 1),
                        "custom6", 35, 5, "MYCMD");

  assert(!reg.registerAdapter(nullptr));
  assert(reg.registerAdapter(&p_low));
  assert(reg.registerAdapter(&p_high));
  assert(reg.registerAdapter(&p_mid));
  assert(!reg.registerAdapter(&p_dup_id));    // Duplicate ProtocolId rejected
  assert(!reg.registerAdapter(&p_dup_slug));  // Duplicate slug rejected
  assert(!reg.registerAdapter(&p_dup_bit));   // Duplicate enable_bit rejected
  assert(!reg.registerAdapter(&p_bad_bit));   // enable_bit >= 32 rejected
  assert(reg.registerAdapter(&p_custom));

  assert(reg.count() == 4);
  assert(reg.at(0) == &p_high);
  assert(reg.at(1) == &p_mid);
  assert(reg.at(2) == &p_custom);
  assert(reg.at(3) == &p_low);

  // Strict case sensitivity & quiet matching
  MatchResult mr = MatchResult::NoMatch;
  assert(reg.findMatch("C5+QUIET", 8, ProtocolId::None, kPortUart1, 0, &mr) == &p_mid);
  assert(mr == MatchResult::MatchQuiet);
  assert(reg.findMatch("c5+hello", 8, ProtocolId::None, kPortUart1, 0, &mr) == nullptr);
  assert(mr == MatchResult::NoMatch);

  // Oversize line (>= kC5cMaxLineBytes) rejected
  std::string long_line(kC5cMaxLineBytes, 'A');
  assert(reg.findMatch(long_line.c_str(), long_line.size(), ProtocolId::None, kPortUsb, 0, &mr) == nullptr);
  assert(reg.countMatches(long_line.c_str(), long_line.size(), ProtocolId::None, kPortUsb, 0) == 0);

  // Active session scoped match
  assert(reg.findMatch("ACT:123", 7, ProtocolId::None, kPortUart1, 0, &mr) == nullptr);
  assert(reg.findMatch("ACT:123", 7, ProtocolId::Quartermaster, kPortUart1, 0, &mr) == &p_high);

  // Disabled mask skips disabled adapter
  const uint32_t disable_c5p = (1UL << 3);
  assert(reg.findMatch("C5+HELLO", 8, ProtocolId::None, kPortUsb, disable_c5p, &mr) == nullptr);
  assert(mr == MatchResult::NoMatch);

  // Table full boundary (> kC5cMaxProtocols rejected)
  ProtocolRegistry full_reg;
  std::vector<DummyAdapter> fillers;
  std::vector<std::string> slugs;
  fillers.reserve(kC5cMaxProtocols + 1);
  slugs.reserve(kC5cMaxProtocols + 1);
  for (uint8_t i = 0; i < kC5cMaxProtocols + 1; ++i) {
    slugs.push_back("p" + std::to_string(i));
    fillers.emplace_back(static_cast<ProtocolId>(140 + i), slugs.back().c_str(), i, i, "T");
  }
  for (uint8_t i = 0; i < kC5cMaxProtocols; ++i) {
    assert(full_reg.registerAdapter(&fillers[i]));
  }
  assert(!full_reg.registerAdapter(&fillers[kC5cMaxProtocols]));
  assert(full_reg.count() == kC5cMaxProtocols);

  printf("  [PASS] test_protocol_registry_ordering_uniqueness_and_filtering\n");
}

void test_radio_arbiter_and_scoped_lease() {
  RadioArbiter arb;
  assert(arb.canRunBackground());
  assert(!arb.isBusy());

  // Background lease allowed when idle
  assert(arb.acquire(ProtocolId::EvilUart, RadioPriority::Background));
  assert(arb.canRunBackground());

  // OneShot preempts Background
  {
    ScopedRadioLease lease(arb, ProtocolId::C5Plus, RadioPriority::OneShotScan);
    assert(lease.granted());
    assert(lease.ownsRelease());
    assert(!arb.canRunBackground());
    assert(arb.currentOwner() == ProtocolId::C5Plus);

    // Background cannot preempt OneShot
    assert(!arb.acquire(ProtocolId::EvilUart, RadioPriority::Background));

    // Different owner at EQUAL priority MUST be rejected (no silent RAII theft)
    assert(!arb.acquire(ProtocolId::MarauderLite, RadioPriority::OneShotScan));
    {
      ScopedRadioLease contender(arb, ProtocolId::MarauderLite, RadioPriority::OneShotScan);
      assert(!contender.granted());
      assert(!contender.ownsRelease());
    }
    // Original C5Plus lease must still be intact
    assert(arb.currentOwner() == ProtocolId::C5Plus);
    assert(arb.currentPriority() == RadioPriority::OneShotScan);
  }
  // Automatically released
  assert(!arb.isBusy());
  assert(arb.canRunBackground());

  // Foreground session + nested same-owner OneShot: granted()==true, ownsRelease()==false
  assert(arb.acquire(ProtocolId::Quartermaster, RadioPriority::ForegroundSession));
  assert(!arb.canRunBackground());
  // Equal-priority cross-owner ForegroundSession cannot silently steal without teardown
  assert(!arb.acquire(ProtocolId::MarauderLite, RadioPriority::ForegroundSession));
  {
    ScopedRadioLease nested(arb, ProtocolId::Quartermaster, RadioPriority::OneShotScan);
    assert(nested.granted());
    assert(!nested.ownsRelease());
    assert(arb.currentPriority() == RadioPriority::ForegroundSession);
  }
  assert(arb.currentOwner() == ProtocolId::Quartermaster);
  assert(arb.currentPriority() == RadioPriority::ForegroundSession);

  // Higher-priority preemption while outer OneShot lease exists: outer exit must NOT release new owner
  arb.forceRelease();
  {
    ScopedRadioLease outer(arb, ProtocolId::C5Plus, RadioPriority::OneShotScan);
    assert(outer.granted() && outer.ownsRelease());
    assert(arb.acquire(ProtocolId::Quartermaster, RadioPriority::ForegroundSession));
    assert(arb.currentOwner() == ProtocolId::Quartermaster);
  }
  assert(arb.currentOwner() == ProtocolId::Quartermaster);
  assert(arb.currentPriority() == RadioPriority::ForegroundSession);

  // Same-owner low->high upgrade restores previous priority on exit (not None)
  arb.forceRelease();
  assert(arb.acquire(ProtocolId::EvilUart, RadioPriority::Background));
  {
    ScopedRadioLease upgrade(arb, ProtocolId::EvilUart, RadioPriority::OneShotScan);
    assert(upgrade.granted() && upgrade.ownsRelease());
    assert(arb.currentPriority() == RadioPriority::OneShotScan);
  }
  assert(arb.currentOwner() == ProtocolId::EvilUart);
  assert(arb.currentPriority() == RadioPriority::Background);

  // Monotonic downgrade guard: restorePriority MUST NEVER escalate priority
  arb.forceRelease();
  assert(arb.acquire(ProtocolId::EvilUart, RadioPriority::Background));
  arb.restorePriority(ProtocolId::EvilUart, RadioPriority::ForegroundSession);
  assert(arb.currentPriority() == RadioPriority::Background);
  arb.restorePriority(ProtocolId::EvilUart, RadioPriority::OneShotScan);
  assert(arb.currentPriority() == RadioPriority::Background);
  arb.restorePriority(ProtocolId::EvilUart, RadioPriority::None);
  assert(!arb.isBusy());

  // Wrong owner cannot release
  arb.forceRelease();
  assert(arb.acquire(ProtocolId::Quartermaster, RadioPriority::ForegroundSession));
  arb.release(ProtocolId::EvilUart);
  assert(arb.currentOwner() == ProtocolId::Quartermaster);
  arb.release(ProtocolId::Quartermaster);
  assert(arb.canRunBackground());

  printf("  [PASS] test_radio_arbiter_and_scoped_lease\n");
}

void test_settings_store_crc_migration_and_transactional_apply() {
  // Known IEEE 802.3 CRC-32 test vector: CRC32("123456789") == 0xCBF43926
  const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  assert(SettingsStore::computeCrc32Bytes(vec, sizeof(vec)) == 0xCBF43926UL);

  // Save without attached HAL returns false and preserves dirty_=true until HAL attaches
  SettingsStore detached(nullptr);
  {
    C5cSettings d = detached.data();
    d.band_mode = static_cast<uint8_t>(BandMode::Band2G);
    assert(!detached.apply(d, true));
    assert(detached.isDirty());
  }

  FakeSettingsHal hal;
  detached.attachHal(&hal);
  assert(detached.save());
  assert(!detached.isDirty());
  assert(hal.save_calls == 1);

  // 1. Empty NVS -> compile-time defaults
  hal.blob.clear();
  hal.save_calls = 0;
  SettingsStore store(&hal);
  assert(!store.load());
  assert(strcmp(store.data().country, "US") == 0);
  assert(store.data().schema_ver == C5C_NVS_SCHEMA_VER);
  // Defaults aligned with ProtoEvil runtime defaults (OC5-ARCH-01 R3 NOTE)
  assert(store.data().tx_pace_ms == 18U);
  assert(store.data().rssi_delta_db == 8U);
  assert(store.data().ward_history_reset_ms == 15000UL);
  assert(store.data().scan_interval_ms == 1000UL);
  assert(hal.save_calls == 0);

  // 2. Transactional apply + reload (including worldwide "01" country)
  {
    C5cSettings next = store.data();
    next.country[0] = '0';
    next.country[1] = '1';
    next.country[2] = '\0';
    next.band_mode = static_cast<uint8_t>(BandMode::Band5G);
    next.disabled_proto_mask = (1UL << 4);
    assert(store.apply(next, true));
  }
  assert(hal.save_calls == 1);
  // Idempotent save is a no-op (Flash wear guard)
  assert(store.save());
  assert(hal.save_calls == 1);

  SettingsStore reloaded(&hal);
  assert(reloaded.load());
  assert(strcmp(reloaded.data().country, "01") == 0);
  assert(reloaded.data().band_mode == static_cast<uint8_t>(BandMode::Band5G));
  assert(reloaded.data().disabled_proto_mask == (1UL << 4));

  // 3. Invalid apply MUST NOT pollute in-memory data_ or block subsequent valid updates
  {
    C5cSettings bad = reloaded.data();
    bad.country[0] = 'Z';
    bad.country[1] = 'Z';
    bad.country[2] = '\0';
    assert(!reloaded.apply(bad, true));
    assert(strcmp(reloaded.data().country, "01") == 0);
    assert(!reloaded.isDirty());

    // Invalid LED GPIOs rejected: UART1 RX, USB-CDC 13, internal SPI Flash 15..22, 11..12, Waveshare GPIO6
    C5cSettings bad_led = reloaded.data();
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Gpio, C5C_UART1_RX_PIN, false});
    assert(!reloaded.apply(bad_led, true));
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Ws2812, 13, false});
    assert(!reloaded.apply(bad_led, true));
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Gpio, 15, false});
    assert(!reloaded.apply(bad_led, true));
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Gpio, 22, false});
    assert(!reloaded.apply(bad_led, true));
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Gpio, 12, false});
    assert(!reloaded.apply(bad_led, true));
#if defined(C5C_TARGET_WAVESHARE_C5_WIFI6_KIT)
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Gpio, 6, false});
    assert(!reloaded.apply(bad_led, true));
#endif

    // Non-NUL country[2], invalid led_active_low=2, and Evil dwell/pace bounds strictly rejected
    C5cSettings bad_fields = reloaded.data();
    bad_fields.country[0] = 'U';
    bad_fields.country[1] = 'S';
    bad_fields.country[2] = 'A';
    assert(!reloaded.apply(bad_fields, true));
    bad_fields = reloaded.data();
    bad_fields.led_active_low = 2;
    assert(!reloaded.apply(bad_fields, true));
    bad_fields = reloaded.data();
    bad_fields.active_max_ms = 0;
    assert(!reloaded.apply(bad_fields, true));
    bad_fields = reloaded.data();
    bad_fields.passive_ms = 0;
    assert(!reloaded.apply(bad_fields, true));
    bad_fields = reloaded.data();
    bad_fields.tx_pace_ms = 1001;
    assert(!reloaded.apply(bad_fields, true));
    bad_fields = reloaded.data();
    bad_fields.rssi_delta_db = 51;
    assert(!reloaded.apply(bad_fields, true));
    bad_fields = reloaded.data();
    bad_fields.ward_history_reset_ms = 3600001UL;
    assert(!reloaded.apply(bad_fields, true));

    // Subsequent valid edit still succeeds cleanly
    C5cSettings ok_next = reloaded.data();
    ok_next.band_mode = static_cast<uint8_t>(BandMode::Band2G);
    assert(reloaded.apply(ok_next, true));
    assert(reloaded.data().band_mode == static_cast<uint8_t>(BandMode::Band2G));
  }

  // 4. Bit-flip corruption -> CRC rejects & falls back cleanly to defaults
  hal.blob[12] ^= 0x55U;
  SettingsStore corrupted(&hal);
  assert(!corrupted.load());
  assert(strcmp(corrupted.data().country, "US") == 0);

  // 5. Legacy individual LED migration: invalid pin rejected; save failure handled honestly; valid succeeds
  hal.blob.clear();
  hal.save_calls = 0;
  hal.has_legacy_led = true;
  hal.legacy_led = LedConfig{LedKind::Gpio, C5C_BOOT_BTN_PIN, false};  // Collides with BOOT pin
  SettingsStore bad_mig(&hal);
  assert(!bad_mig.load());
  assert(!bad_mig.wasMigratedFromLegacy());

  hal.legacy_led = LedConfig{LedKind::Ws2812, 27, false};
#if C5C_QM_LOCK_LED_NONE
  // On locked no-LED cap hardware, non-None LED configs and legacy LED keys MUST be rejected;
  // pre-upgrade cfg_v2 blobs carrying gpio=24 (BL1532MSOP SEL) MUST auto-sanitize to LedKind::None!
  assert(!SettingsStore::isValidLedConfig(LedConfig{LedKind::Gpio, 24, true}));
  assert(!SettingsStore::isValidLedConfig(LedConfig{LedKind::Ws2812, 27, false}));
  SettingsStore locked_mig(&hal);
  assert(!locked_mig.load());
  assert(!locked_mig.wasMigratedFromLegacy());
  assert(locked_mig.data().led_kind == static_cast<uint8_t>(LedKind::None));
  assert(locked_mig.data().led_gpio == -1);

  C5cSettings pre_ota;
  SettingsStore::fillDefaults(pre_ota);
  pre_ota.country[0] = 'J';
  pre_ota.country[1] = 'P';
  pre_ota.band_mode = static_cast<uint8_t>(BandMode::Band5G);
  pre_ota.led_kind = static_cast<uint8_t>(LedKind::Gpio);
  pre_ota.led_gpio = 24;
  pre_ota.led_active_low = 1U;
  pre_ota.crc32 = SettingsStore::computeCrc32(pre_ota);
  hal.blob.assign(reinterpret_cast<const uint8_t*>(&pre_ota),
                  reinterpret_cast<const uint8_t*>(&pre_ota) + sizeof(pre_ota));
  hal.has_legacy_led = false;
  hal.save_calls = 0;
  SettingsStore sanitized(&hal);
  assert(sanitized.load());
  assert(strcmp(sanitized.data().country, "JP") == 0);
  assert(sanitized.data().band_mode == static_cast<uint8_t>(BandMode::Band5G));
  assert(sanitized.data().led_kind == static_cast<uint8_t>(LedKind::None));
  assert(sanitized.data().led_gpio == -1);
  assert(sanitized.data().led_active_low == 0U);
  assert(hal.save_calls == 1);

  sanitized.factoryReset();
  assert(hal.clear_calls == 1);
  assert(hal.blob.empty());
  assert(strcmp(sanitized.data().country, "US") == 0);
#else
  hal.fail_save = true;
  SettingsStore fail_mig(&hal);
  assert(!fail_mig.load());
  assert(!fail_mig.wasMigratedFromLegacy());

  hal.fail_save = false;
  hal.save_calls = 0;
  SettingsStore migrated(&hal);
  assert(migrated.load());
  assert(migrated.wasMigratedFromLegacy());
  assert(migrated.data().led_kind == static_cast<uint8_t>(LedKind::Ws2812));
  assert(migrated.data().led_gpio == 27);
  assert(hal.save_calls == 1);

  // 6. Factory reset clears blob and restores defaults
  migrated.factoryReset();
  assert(hal.clear_calls == 1);
  assert(hal.blob.empty());
  assert(strcmp(migrated.data().country, "US") == 0);
#endif

  printf("  [PASS] test_settings_store_crc_migration_and_transactional_apply\n");
}

void test_format_helpers_and_generated_board_macros() {
  uint32_t v = 0;
  assert(fmt::parseStrictUint("0", &v) && v == 0);
  assert(fmt::parseStrictUint("4294967295", &v) && v == 0xFFFFFFFFUL);
  assert(!fmt::parseStrictUint("4294967296", &v));  // Overflow rejected
  assert(!fmt::parseStrictUint("-1", &v));
  assert(!fmt::parseStrictUint("12a", &v));
  assert(!fmt::parseStrictUint("", &v));

  // sanitizeAscii null-source safety and forbidden-char masking
  char out[16] = "dirty";
  fmt::sanitizeAscii(nullptr, 5, out, sizeof(out));
  assert(out[0] == '\0');
  const uint8_t raw[] = {'A', '\t', 'B', 0x01, ',', 'C'};
  fmt::sanitizeAscii(raw, sizeof(raw), out, sizeof(out), ",");
  assert(strcmp(out, "A B  C") == 0);

  // writeLineStr & writeLineFmt cap at <= kC5cMaxLineBytes (240B incl '\n') and NUL-terminate
  CaptureTransportHal cap;
  std::string huge(300, 'X');
  assert(fmt::writeLineStr(cap, kPortUsb, huge.c_str()));
  assert(fmt::writeLineFmt(cap, kPortUsb, "%s", huge.c_str()));
  assert(cap.captured.size() == 2);
  assert(cap.captured[0].size() == kC5cMaxLineBytes);
  assert(cap.captured[0].back() == '\n');
  assert(cap.nul_terminated[0]);
  assert(cap.captured[1].size() == kC5cMaxLineBytes);
  assert(cap.captured[1].back() == '\n');
  assert(cap.nul_terminated[1]);

  // DispatchEffect default-initializes all flags to false and baud rate to 0
  DispatchEffect eff;
  assert(!eff.request_quiet && !eff.request_bg_resume &&
         !eff.enter_raw_stream && !eff.exit_raw_stream &&
         eff.request_baud_rate == 0U);

  // Target-specific macro invariants
  static_assert(kC5cSessionPoolBytes == 32768U, "Session pool must be 32KB");
  assert(strcmp(C5C_FW_VERSION, "0.4.0-rc") == 0);
  assert(C5C_NVS_SCHEMA_VER == 2);
#if defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP)
  assert(strcmp(C5C_TARGET_NAME, "cardputer-adv-ext-cap-scoutcap") == 0);
  assert(C5C_UART1_RX_PIN == 6 && C5C_UART1_TX_PIN == 7 && C5C_UART1_QUIET_HIZ == 1);
  assert(strcmp(C5C_QM_BOARD_NAME, "scout-c5") == 0);
  assert(strcmp(C5C_QM_CAPABILITIES, "wifi24+wifi5+compat+noled") == 0);
  assert(C5C_QM_LOCK_LED_NONE == 1);
  assert(strcmp(C5C_HW_REV, "v1.0") == 0);
  assert(strcmp(C5C_GNSS_PROFILE, "AT6668_115200") == 0);
  assert(C5C_BRAND_SCOUT_CAP == 1);
#elif defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP)
  assert(strcmp(C5C_TARGET_NAME, "cardputer-adv-ext-cap") == 0);
  assert(C5C_UART1_RX_PIN == 6 && C5C_UART1_TX_PIN == 7 && C5C_UART1_QUIET_HIZ == 1);
  assert(strcmp(C5C_QM_BOARD_NAME, "c5") == 0);
  assert(strcmp(C5C_QM_CAPABILITIES, "wifi24+wifi5+compat+noled") == 0);
  assert(C5C_QM_LOCK_LED_NONE == 1);
  assert(strcmp(C5C_HW_REV, "generic") == 0);
  assert(strcmp(C5C_GNSS_PROFILE, "none") == 0);
  assert(C5C_BRAND_SCOUT_CAP == 0);
#elif defined(C5C_TARGET_ESP32_C5_DEVKITC_1)
  assert(strcmp(C5C_TARGET_NAME, "esp32-c5-devkitc-1") == 0);
  assert(C5C_UART1_RX_PIN == 4 && C5C_UART1_TX_PIN == 5 && C5C_UART1_QUIET_HIZ == 0);
  assert(C5C_LED_KIND == C5C_LED_KIND_WS2812 && C5C_LED_PIN == 27);
  assert(C5C_QM_LOCK_LED_NONE == 0);
  assert(strcmp(C5C_HW_REV, "generic") == 0);
  assert(strcmp(C5C_GNSS_PROFILE, "none") == 0);
#elif defined(C5C_TARGET_SEEED_XIAO_ESP32C5)
  assert(strcmp(C5C_TARGET_NAME, "seeed-xiao-esp32c5") == 0);
  assert(C5C_UART1_RX_PIN == 12 && C5C_UART1_TX_PIN == 11 && C5C_LED_ACTIVE_LOW == 1);
  assert(C5C_QM_LOCK_LED_NONE == 0);
  assert(strcmp(C5C_HW_REV, "generic") == 0);
  assert(strcmp(C5C_GNSS_PROFILE, "none") == 0);
#elif defined(C5C_TARGET_WAVESHARE_C5_WIFI6_KIT)
  assert(strcmp(C5C_TARGET_NAME, "waveshare-c5-wifi6-kit") == 0);
  assert(C5C_UART1_RX_PIN == 4 && C5C_UART1_TX_PIN == 5 && C5C_UART1_RX_PIN != 6);
  assert(C5C_QM_LOCK_LED_NONE == 0);
  assert(strcmp(C5C_HW_REV, "generic") == 0);
  assert(strcmp(C5C_GNSS_PROFILE, "none") == 0);
#elif defined(C5C_TARGET_VALLEYTECH_PALPACK)
  assert(strcmp(C5C_TARGET_NAME, "valleytech-palpack") == 0);
  assert(C5C_UART1_RX_PIN == 12 && C5C_UART1_TX_PIN == 11 && C5C_UART1_QUIET_HIZ == 1);
  assert(C5C_BOOT_BTN_PIN == 28 && C5C_LED_KIND == C5C_LED_KIND_GPIO &&
         C5C_LED_PIN == 27 && C5C_LED_ACTIVE_LOW == 1);
  assert(strcmp(C5C_IDENT_PREFIX, "C5COMPANION") == 0);
  assert(strcmp(C5C_BRAND_NAME, "ValleyTech") == 0);
  assert(strcmp(C5C_PRODUCT_NAME, "PALPack") == 0);
  assert(strcmp(C5C_DEVICE_ID, "palpack") == 0);
  assert(strcmp(C5C_QM_BOARD_NAME, "c5") == 0);
  assert(strcmp(C5C_QM_CAPABILITIES, "wifi24+wifi5+compat") == 0);
  assert(C5C_QM_LOCK_LED_NONE == 0);
  assert(strcmp(C5C_HW_REV, "generic") == 0);
  assert(strcmp(C5C_GNSS_PROFILE, "none") == 0);
  assert(C5C_BRAND_SCOUT_CAP == 0);
#else
  #error "Unexpected target in test_arch_primitives"
#endif

  printf("  [PASS] test_format_helpers_and_generated_board_macros\n");
}

void test_promiscuous_spsc_ring_and_concurrency() {
  DefaultPromiscuousRing ring;
  assert(ring.size() == 0U);
  assert(ring.peek() == nullptr);
  ring.consume();  // Safe no-op on empty ring
  assert(ring.size() == 0U);

  // Fill all 32 slots and verify 33rd frame is dropped cleanly with counter incremented
  uint8_t payload[48];
  for (uint32_t i = 0; i < DefaultPromiscuousRing::kCapacity; ++i) {
    memset(payload, static_cast<int>(i & 0xFFU), sizeof(payload));
    assert(ring.tryPush(0x80U, static_cast<uint8_t>((i % 11U) + 1U), -55,
                        payload, sizeof(payload), 1000U + i));
  }
  assert(ring.size() == DefaultPromiscuousRing::kCapacity);
  assert(!ring.tryPush(0x80U, 1U, -55, payload, sizeof(payload), 2000U));
  assert(ring.droppedCount() == 1U);
  assert(ring.rxCount() == DefaultPromiscuousRing::kCapacity);

  // Drain first 10 slots and verify FIFO order
  for (uint32_t i = 0; i < 10U; ++i) {
    const DefaultPromiscuousRing::Slot* s = ring.peek();
    assert(s != nullptr);
    assert(s->seen_ms == 1000U + i);
    assert(s->payload_len == sizeof(payload));
    assert(s->truncated == 0U);
    assert(s->payload[0] == static_cast<uint8_t>(i & 0xFFU));
    ring.consume();
  }
  assert(ring.size() == DefaultPromiscuousRing::kCapacity - 10U);

  // Oversized 400-byte frame must retain first 256 bytes and set truncated=1
  uint8_t oversized[400];
  for (size_t i = 0; i < sizeof(oversized); ++i) {
    oversized[i] = static_cast<uint8_t>((i * 7U + 3U) & 0xFFU);
  }
  assert(ring.drainDiscard() == DefaultPromiscuousRing::kCapacity - 10U);
  assert(ring.size() == 0U);
  assert(ring.tryPush(0x80U, 149U, -48, oversized, sizeof(oversized), 9999U));
  const DefaultPromiscuousRing::Slot* ov = ring.peek();
  assert(ov != nullptr);
  assert(ov->channel == 149U);
  assert(ov->rssi == -48);
  assert(ov->truncated == 1U);
  assert(ov->payload_len == DefaultPromiscuousRing::kMaxPayloadBytes);
  assert(memcmp(ov->payload, oversized, DefaultPromiscuousRing::kMaxPayloadBytes) == 0);
  ring.consume();
  assert(ring.size() == 0U);

  // Real 2-thread SPSC concurrency stress test (20,000 frames, strict ordering & zero tearing)
  ring.resetUnsafe();
  constexpr uint32_t kTotalFrames = 20000U;
  std::atomic<bool> producer_done{false};
  uint32_t consumed = 0U;
  uint32_t last_seq = 0U;
  bool has_last = false;

  std::thread producer([&]() {
    uint8_t buf[64];
    for (uint32_t seq = 1U; seq <= kTotalFrames; ++seq) {
      buf[0] = 0x80U;
      buf[1] = static_cast<uint8_t>(seq & 0xFFU);
      buf[2] = static_cast<uint8_t>((seq >> 8U) & 0xFFU);
      buf[3] = static_cast<uint8_t>((seq >> 16U) & 0xFFU);
      buf[63] = static_cast<uint8_t>((seq ^ 0xA5U) & 0xFFU);
      (void)ring.tryPush(0x80U, 36U, -60, buf, sizeof(buf), seq);
    }
    producer_done.store(true, std::memory_order_release);
  });

  while (true) {
    const DefaultPromiscuousRing::Slot* s = ring.peek();
    if (s) {
      assert(s->payload_len == 64U);
      assert(s->payload[0] == 0x80U);
      const uint32_t seq = static_cast<uint32_t>(s->payload[1]) |
                           (static_cast<uint32_t>(s->payload[2]) << 8U) |
                           (static_cast<uint32_t>(s->payload[3]) << 16U);
      assert(seq == s->seen_ms);
      assert(s->payload[63] == static_cast<uint8_t>((seq ^ 0xA5U) & 0xFFU));
      if (has_last) {
        assert(seq > last_seq);
      }
      last_seq = seq;
      has_last = true;
      consumed++;
      ring.consume();
    } else if (producer_done.load(std::memory_order_acquire) && ring.peek() == nullptr) {
      break;
    }
  }
  producer.join();

  assert(consumed == ring.rxCount());
  assert(ring.rxCount() + ring.droppedCount() == kTotalFrames);
  assert(consumed > 0U);
  printf("  [PASS] test_promiscuous_spsc_ring_and_concurrency (rx=%u drop=%u)\n",
         ring.rxCount(), ring.droppedCount());
}

void test_wifi_mgmt_parser_bounds_and_frames() {
  ParsedMgmtFrame parsed;

  // 1. Valid 2.4G Beacon with SSID IE + DS Param IE
  {
    uint8_t f[64];
    memset(f, 0, sizeof(f));
    f[0] = 0x80U;  // Beacon
    const uint8_t bssid[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33};
    memcpy(f + 10, bssid, 6);
    memcpy(f + 16, bssid, 6);
    size_t pos = 36U;
    f[pos++] = 0x00U; f[pos++] = 0x06U;
    memcpy(f + pos, "Lab5G!", 6); pos += 6U;
    f[pos++] = 0x03U; f[pos++] = 0x01U; f[pos++] = 11U;  // DS channel 11

    assert(parseMgmtBeaconOrProbe(f, pos, &parsed));
    assert(parsed.subtype == MgmtSubtype::Beacon);
    assert(memcmp(parsed.bssid, bssid, 6) == 0);
    assert(parsed.has_ssid_ie && !parsed.ssid_hidden);
    assert(parsed.ssid_len == 6U && memcmp(parsed.ssid, "Lab5G!", 6) == 0);
    assert(parsed.ds_channel == 11U);
  }

  // 2. Hidden Beacon (all-zero 8-byte SSID IE)
  {
    uint8_t f[48];
    memset(f, 0, sizeof(f));
    f[0] = 0x80U;
    f[36] = 0x00U;
    f[37] = 0x08U;  // 8 zero bytes
    assert(parseMgmtBeaconOrProbe(f, 46U, &parsed));
    assert(parsed.has_ssid_ie && parsed.ssid_hidden);
  }

  // 3. Valid Probe Request with targeted SSID and broadcast empty SSID
  {
    uint8_t f[40];
    memset(f, 0, sizeof(f));
    f[0] = 0x40U;  // Probe Request
    const uint8_t sta[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02};
    memcpy(f + 10, sta, 6);
    f[24] = 0x00U; f[25] = 0x04U;
    memcpy(f + 26, "Cafe", 4);
    assert(parseMgmtBeaconOrProbe(f, 30U, &parsed));
    assert(parsed.subtype == MgmtSubtype::ProbeReq);
    assert(memcmp(parsed.src_mac, sta, 6) == 0);
    assert(!parsed.ssid_hidden && parsed.ssid_len == 4U && memcmp(parsed.ssid, "Cafe", 4) == 0);

    // Broadcast probe (IE 0 len=0)
    f[25] = 0x00U;
    assert(parseMgmtBeaconOrProbe(f, 26U, &parsed));
    assert(parsed.has_ssid_ie && parsed.ssid_hidden && parsed.ssid_len == 0U);
  }

  // 4. Malformed / out-of-bounds / non-mgmt frames MUST NOT crash or accept invalid types
  {
    uint8_t f[64];
    memset(f, 0, sizeof(f));
    assert(!parseMgmtBeaconOrProbe(nullptr, 40U, &parsed));
    assert(!parseMgmtBeaconOrProbe(f, 23U, &parsed));
    f[0] = 0x80U;
    assert(!parseMgmtBeaconOrProbe(f, 35U, &parsed));  // Truncated Beacon fixed params
    f[0] = 0x08U;  // Data frame
    assert(!parseMgmtBeaconOrProbe(f, 40U, &parsed));
    f[0] = 0x81U;  // Protocol version != 0
    assert(!parseMgmtBeaconOrProbe(f, 40U, &parsed));
    f[0] = 0xC0U;  // Deauth (unsupported by Beacon/Probe parser)
    assert(!parseMgmtBeaconOrProbe(f, 40U, &parsed));

    // Truncated IE with ie_len=255 past buffer end must stop safely without over-read
    memset(f, 0, sizeof(f));
    f[0] = 0x80U;
    f[36] = 0x00U;
    f[37] = 0xFFU;  // Claims 255 bytes when only 10 remain
    assert(parseMgmtBeaconOrProbe(f, 48U, &parsed));
    assert(!parsed.has_ssid_ie && parsed.ssid_hidden);

    // Invalid DS channel 255 ignored, oversized SSID >32B capped cleanly at 32B
    memset(f, 0, sizeof(f));
    f[0] = 0x40U;
    f[24] = 0x03U; f[25] = 0x01U; f[26] = 255U;  // Invalid channel
    f[27] = 0x00U; f[28] = 35U;                  // Oversized 35-byte SSID IE
    memset(f + 29, 'Z', 35U);
    assert(parseMgmtBeaconOrProbe(f, 64U, &parsed));
    assert(parsed.ds_channel == 0U);
    assert(parsed.has_ssid_ie && !parsed.ssid_hidden && parsed.ssid_len == 32U);
  }

  printf("  [PASS] test_wifi_mgmt_parser_bounds_and_frames\n");
}

}  // namespace

int main() {
  printf("Running ESP32-C5 Companion v0.1 architecture primitive tests (target=%s, fw=%s)...\n",
         C5C_TARGET_NAME, C5C_FW_VERSION);
  test_protocol_registry_ordering_uniqueness_and_filtering();
  test_radio_arbiter_and_scoped_lease();
  test_settings_store_crc_migration_and_transactional_apply();
  test_format_helpers_and_generated_board_macros();
  test_promiscuous_spsc_ring_and_concurrency();
  test_wifi_mgmt_parser_bounds_and_frames();
  printf("ALL 6 ARCHITECTURE PRIMITIVE TESTS PASSED!\n");
  return 0;
}
