// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "companion_engine.h"
#include "mock_hal.h"
#include "qm_hub.h"

namespace {
using namespace c5c;

// Deliberately exercises the normal command dispatcher and radio owner, rather
// than calling the portable hub directly. Packet interoperability has its own
// tests; this fixture supplies only an available, isolated hub radio/storage.
class HubHal final : public IQmHubHal {
 public:
  bool available = true;
  bool active = false;
  bool save_ok = true;
  bool hold_cleanup = false;
  unsigned begins = 0;
  unsigned ends = 0;
  uint8_t channel = 0;
  std::vector<uint8_t> storage;

  bool begin(uint8_t ch, const uint8_t[16]) override {
    ++begins;
    if (active) return false;
    active = available;
    if (active) channel = ch;
    return active;
  }
  void end() override { ++ends; if (!hold_cleanup) active = false; }
  bool cleanupComplete() const override { return !active; }
  bool isActive() const override { return active; }
  bool addPeer(const uint8_t[6], const uint8_t[16]) override { return active; }
  void removePeer(const uint8_t[6]) override {}
  bool send(const uint8_t[6], const uint8_t*, size_t, bool) override { return active; }
  bool receive(QmHubRx&) override { return false; }
  size_t load(void* out, size_t capacity) override {
    if (storage.size() > capacity) return 0;
    if (!storage.empty()) memcpy(out, storage.data(), storage.size());
    return storage.size();
  }
  bool save(const void* data, size_t size) override {
    if (!save_ok) return false;
    const auto* bytes = static_cast<const uint8_t*>(data);
    storage.assign(bytes, bytes + size);
    return true;
  }
  bool randomBytes(uint8_t* out, size_t size) override {
    for (size_t i = 0; i < size; ++i) out[i] = static_cast<uint8_t>(i + 1U);
    return true;
  }
  bool makeAdmission(const uint8_t[6], const uint8_t[65], const uint8_t[16],
                     uint8_t[65], uint8_t[16], uint8_t[8]) override {
    // No pairing or cryptographic implementation is substituted by this test.
    return false;
  }
};

class RadioWithHub final : public MockHal {
 public:
  HubHal hub;
  IQmHubHal* qmHubHal() override { return &hub; }
};

void feed(CompanionEngine& engine, const char* line, PortId port = kPortUsb) {
  engine.feedBytes(port, reinterpret_cast<const uint8_t*>(line), strlen(line));
}

bool contains(const std::vector<std::string>& lines, const char* text) {
  for (const auto& line : lines) if (line.find(text) != std::string::npos) return true;
  return false;
}

void assertFrames(const std::vector<std::string>& lines) {
  assert(!lines.empty());
  for (const auto& line : lines) {
    if (line.empty() || line[0] != '@') continue;
    const size_t star = line.rfind('*');
    assert(star != std::string::npos && star + 4U == line.size());
    uint8_t sum = 0;
    for (size_t i = 1; i < star; ++i) sum ^= static_cast<uint8_t>(line[i]);
    char hex[3];
    snprintf(hex, sizeof(hex), "%02X", static_cast<unsigned>(sum));
    assert(line[star + 1] == hex[0] && line[star + 2] == hex[1]);
  }
}

constexpr const char* kHub = "#HUB,6,0102030405060708090a0b0c0d0e0f10\n";

void test_hub_owns_radio_without_local_scanning() {
  RadioWithHub hal;
  hal.ble_observer_supported_ = true;
  hal.async_scan_mode_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, "#PLAN,1,US,0040,0001,30,80,110,1\n#START\n");
  engine.tick();
  assert(hal.async_start_calls_ > 0);
  assert(hal.ble_observer_active_);
  const size_t before_hub = hal.recorded_scans_.size();

  hal.usb_lines_.clear();
  feed(engine, kHub);
  assert(contains(hal.usb_lines_, ",HUB,ok,"));
  assert(hal.hub.active && hal.hub.channel == 6);
  assert(!hal.ble_observer_active_);
  assert(hal.async_abort_calls_ > 0);
  assert(engine.arbiter().currentOwner() == ProtocolId::Quartermaster);

  feed(engine, "#START\n");
  assert(contains(hal.usb_lines_, ",START,ok,"));
  for (unsigned i = 0; i < 8; ++i) {
    hal.now_ms_ += 1000;
    engine.tick();
  }
  assert(hal.recorded_scans_.size() == before_hub);
  assert(hal.hub.active && hal.radio_enabled_);
  assert(!hal.ble_observer_active_);

  feed(engine, "#STOP\n");
  hal.now_ms_ += 6000;
  engine.tick();
  assert(contains(hal.usb_lines_, ",STOP,ok,"));
  assert(hal.hub.active && hal.radio_enabled_);
  assert(hal.recorded_scans_.size() == before_hub);
  assert(engine.arbiter().currentOwner() == ProtocolId::Quartermaster);
  assertFrames(hal.usb_lines_);
}

void test_usb_returns_to_local_scanner_and_session_exit_releases_hub() {
  RadioWithHub hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, kHub);
  assert(hal.hub.active);
  hal.clearOutputs();
  feed(engine, "#USB\n");
  assert(contains(hal.usb_lines_, ",USB,ok,"));
  assert(!hal.hub.active);
  feed(engine, "#PLAN,2,US,0040,0001,30,80,110,0\n#START\n");
  engine.tick();
  assert(!hal.recorded_scans_.empty());
  feed(engine, "#STOP\n");

  feed(engine, kHub);
  assert(hal.hub.active);
  feed(engine, "QUIET\n");
  assert(!hal.hub.active);
  assert(engine.activeSessionProtocol() != ProtocolId::Quartermaster);

  feed(engine, kHub);
  assert(hal.hub.active);
  feed(engine, "#START\n");
  hal.usb_lines_.clear();
  hal.now_ms_ += 31001U;
  engine.tick();
  // Host silence stops the remote run but retains the hub's control radio.
  assert(hal.hub.active && hal.radio_enabled_);
  assert(engine.arbiter().currentOwner() == ProtocolId::Quartermaster);
  assert(contains(hal.usb_lines_, ",6,0,0,idle,0,0*"));
  assertFrames(hal.usb_lines_);
}

void test_capability_requires_hal_and_failure_does_not_start_scans() {
  MockHal plain;
  CompanionEngine plain_engine(plain, plain, plain);
  plain_engine.begin();
  plain.clearOutputs();
  feed(plain_engine, "#HELLO\n");
  assert(!contains(plain.usb_lines_, "+espnow"));
  feed(plain_engine, kHub);
  assert(contains(plain.usb_lines_, ",HUB,err,"));
  feed(plain_engine, "#PLAN,2,US,0040,0001,30,80,110,0\n#START\n");
  plain_engine.tick();
  assert(!plain.recorded_scans_.empty());

  RadioWithHub hal;
  hal.hub.available = false;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  hal.clearOutputs();
  feed(engine, "#HELLO\n");
  assert(contains(hal.usb_lines_, "+espnow"));
  feed(engine, kHub);
  assert(contains(hal.usb_lines_, ",HUB,err,"));
  assert(!hal.hub.active);
  assert(hal.recorded_scans_.empty());
  feed(engine, "#PLAN,2,US,0040,0001,30,80,110,0\n#START\n");
  engine.tick();
  assert(!hal.recorded_scans_.empty());
}

void test_hub_rejects_local_plan_and_unimplemented_leaf_roles() {
  RadioWithHub hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, kHub);
  hal.clearOutputs();
  feed(engine, "#PLAN,9,US,0040,0001,30,80,110,0\n");
  assert(contains(hal.usb_lines_, ",PLAN,err,"));
  feed(engine, "#AIR\n#UNPAIR\n");
  assert(contains(hal.usb_lines_, ",AIR,err,"));
  assert(contains(hal.usb_lines_, ",UNPAIR,err,"));
  assert(hal.hub.active);
  assert(hal.recorded_scans_.empty());
  assertFrames(hal.usb_lines_);
}

void test_unfinished_hub_cleanup_blocks_local_start_until_confirmed() {
  RadioWithHub hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, kHub);
  assert(hal.hub.active);
  hal.hub.hold_cleanup = true;
  hal.clearOutputs();
  feed(engine, "#USB\n#START\n");
  assert(contains(hal.usb_lines_, ",START,err,busy*"));
  assert(hal.hub.active);
  assert(hal.recorded_scans_.empty());
  assert(engine.qm().isRadioBusy());
  hal.now_ms_ += 1000U;
  engine.tick();
  assert(hal.hub.active);
  assert(hal.recorded_scans_.empty());
  hal.hub.hold_cleanup = false;
  hal.now_ms_ += 1000U;
  engine.tick();
  assert(!hal.hub.active);
  feed(engine, "#PLAN,2,US,0040,0001,30,80,110,0\n#START\n");
  engine.tick();
  assert(!hal.recorded_scans_.empty());
}

void test_explicit_unsupported_plan_bits_are_rejected_without_widening() {
  MockHal hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, "#PLAN,1,US,0040,0001,30,80,110,0\n");
  const uint8_t slices = engine.qm().sliceCount();
  hal.clearOutputs();
  feed(engine, "#PLAN,2,US,8000,0001,30,80,110,0\n");
  assert(contains(hal.usb_lines_, ",PLAN,err,"));
  assert(engine.qm().sliceCount() == slices);
  hal.clearOutputs();
  feed(engine, "#PLAN,3,US,0001,80000000,30,80,110,0\n");
  assert(contains(hal.usb_lines_, ",PLAN,err,"));
  assert(engine.qm().sliceCount() == slices);
  // These are syntactically valid channel bits, excluded by the US country
  // profile. They must not silently become a different accepted assignment.
  hal.clearOutputs();
  feed(engine, "#PLAN,4,US,4000,0001,30,80,110,0\n");
  assert(contains(hal.usb_lines_, ",PLAN,err,country*"));
  assert(engine.qm().sliceCount() == slices);
  hal.clearOutputs();
  feed(engine, "#PLAN,5,US,0001,10000000,30,80,110,0\n");
  assert(contains(hal.usb_lines_, ",PLAN,err,country*"));
  assert(engine.qm().sliceCount() == slices);
}

void test_failed_hub_entry_does_not_claim_usb_cleanup_complete() {
  RadioWithHub hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  hal.hub.hold_cleanup = true;
  hal.hub.save_ok = false;
  feed(engine, kHub);
  assert(contains(hal.usb_lines_, ",HUB,err,storage*"));
  assert(hal.hub.active);
  hal.clearOutputs();
  feed(engine, "#USB\n#START\n");
  assert(contains(hal.usb_lines_, ",USB,err,busy*"));
  assert(contains(hal.usb_lines_, ",START,err,busy*"));
  assert(hal.recorded_scans_.empty());
  assert(engine.arbiter().currentOwner() == ProtocolId::Quartermaster);
  // Resolving deferred cleanup directly via #USB (before any engine.tick()) MUST release RadioArbiter immediately
  hal.hub.hold_cleanup = false;
  hal.clearOutputs();
  feed(engine, "#USB\n");
  assert(contains(hal.usb_lines_, ",USB,ok,"));
  assert(!hal.hub.active);
  assert(engine.arbiter().currentOwner() != ProtocolId::Quartermaster);
  hal.clearOutputs();
  feed(engine, "#START\n");
  assert(contains(hal.usb_lines_, ",START,ok,"));
  feed(engine, "#STOP\n");

  // Exiting session (QUIET -> stopSession) while ESP-NOW callbacks are still draining MUST keep
  // RadioArbiter lease pinned to Quartermaster until tick() confirms cleanupComplete()
  hal.hub.save_ok = true;
  feed(engine, kHub);
  assert(hal.hub.active);
  hal.hub.hold_cleanup = true;
  feed(engine, "QUIET\n");
  assert(engine.activeSessionProtocol() != ProtocolId::Quartermaster);
  assert(hal.hub.active);
  assert(engine.arbiter().currentOwner() == ProtocolId::Quartermaster);
  hal.hub.hold_cleanup = false;
  engine.tick();
  assert(!hal.hub.active);
  assert(engine.arbiter().currentOwner() != ProtocolId::Quartermaster);
}

void test_empty_wifi_plan_preserves_ble_without_full_band_fallback() {
  MockHal hal;
  hal.ble_observer_supported_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  hal.clearOutputs();
  feed(engine, "#PLAN,1,US,0001,0001,30,80,110,1\n#START\n");
  assert(contains(hal.usb_lines_, ",PLAN,ok,"));
  assert(contains(hal.usb_lines_, ",START,ok,"));
  assert(hal.ble_observer_active_);
  for (unsigned i = 0; i < 20; ++i) {
    hal.now_ms_ += 250;
    engine.tick();
  }
  assert(hal.recorded_scans_.empty());
  assert(hal.ble_window_start_calls_ > 0);
  assert(hal.ble_observer_active_);
  feed(engine, "#STOP\n");
  assert(!hal.ble_observer_active_);
}

void test_identity_is_explicit_even_without_legacy_mac_difference() {
  MockHal hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  hal.clearOutputs();
  feed(engine, "#HELLO\n");
  assert(contains(hal.usb_lines_, "@I,1,44bd8ddb4914,44bd8ddb4914,efuse6*"));
  assert(contains(hal.usb_lines_, "@H,1,44bd8ddb4914,"));
  assertFrames(hal.usb_lines_);
}

void test_external_radio_off_syncs_upper_hub_state() {
  RadioWithHub hal;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, kHub);
  assert(hal.hub.active && engine.qm().isRadioBusy());
  const unsigned begins_before = hal.hub.begins;

  // Case 1: onTick detects external hal.hub.end() (e.g., USB standby setRadioEnabled(false))
  hal.hub.end();
  assert(!hal.hub.isActive());
  engine.tick();
  assert(!engine.qm().isRadioBusy());
  assert(engine.arbiter().currentOwner() != ProtocolId::Quartermaster);

  // Re-sending the same #HUB command cleanly re-initializes the hub radio
  hal.clearOutputs();
  feed(engine, kHub);
  assert(contains(hal.usb_lines_, ",HUB,ok,"));
  assert(hal.hub.active && hal.hub.begins == begins_before + 1U);

  // Case 2: #HELLO detects external hal.hub.end() and drops +coord1
  hal.hub.end();
  hal.clearOutputs();
  feed(engine, "#HELLO\n");
  assert(!contains(hal.usb_lines_, "+coord1"));
  assert(!engine.qm().isRadioBusy());
  assert(engine.arbiter().currentOwner() != ProtocolId::Quartermaster);

  // Case 3: direct re-send of same #HUB immediately after external hal.hub.end()
  hal.clearOutputs();
  feed(engine, kHub);
  assert(contains(hal.usb_lines_, ",HUB,ok,"));
  assert(hal.hub.active && hal.hub.begins == begins_before + 2U);
  hal.hub.end();
  hal.clearOutputs();
  feed(engine, kHub);
  assert(contains(hal.usb_lines_, ",HUB,ok,"));
  assert(hal.hub.active && hal.hub.begins == begins_before + 3U);
}

void test_channel_masks_match_all_country_plans_on_both_ports() {
  const char* countries[] = {
      "01", "AT", "AU", "BE", "BG", "BR", "CA", "CH", "CN", "CY", "CZ",
      "DE", "DK", "EE", "ES", "FI", "FR", "GB", "GR", "HK", "HR", "HU",
      "IE", "IN", "IS", "IT", "JP", "KR", "LI", "LT", "LU", "LV", "MT",
      "MX", "NL", "NO", "NZ", "PL", "PT", "RO", "SE", "SI", "SK", "TW", "US"};
  assert(sizeof(countries) / sizeof(countries[0]) == countryRuleCount());
  for (PortId port : {kPortUsb, kPortUart1}) {
    MockHal hal;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();
    feed(engine, "#HELLO\n", port);
    unsigned version = 1;
    for (const char* cc : countries) {
      const CountryRule* rule = findCountryRule(cc);
      assert(rule);
      uint16_t expected2 = 0;
      for (unsigned ch = rule->schan_2g; ch < rule->schan_2g + rule->nchan_2g; ++ch)
        expected2 |= static_cast<uint16_t>(1U << ch);
      char query[32], expected[64], plan[100];
      snprintf(query, sizeof(query), "#CHANMASK,%s\n", cc);
      snprintf(expected, sizeof(expected), ",CHANMASK,ok,1:%s:%04x:%08lx*", cc,
               static_cast<unsigned>(expected2), static_cast<unsigned long>(rule->mask_5g));
      const int old_country_calls = hal.apply_country_calls_;
      const uint8_t old_slices = engine.qm().sliceCount();
      const uint32_t old_seq = engine.qm().nextSeq();
      hal.clearOutputs();
      feed(engine, query, port);
      const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
      assert(lines.size() == 1U && contains(lines, expected));
      assert(lines[0].size() < 80U);
      assertFrames(lines);
      assert(engine.qm().nextSeq() == old_seq + 1U);
      assert(hal.apply_country_calls_ == old_country_calls);
      assert(engine.qm().sliceCount() == old_slices);
      assert(hal.recorded_scans_.empty());
      assert(engine.arbiter().currentOwner() == ProtocolId::None);
      const size_t detail = lines[0].find(",CHANMASK,ok,");
      unsigned returned_version = 0, returned2 = 0, returned5 = 0;
      char returned_cc[3] = {};
      assert(sscanf(lines[0].c_str() + detail + strlen(",CHANMASK,ok,"),
                    "%u:%2[^:]:%x:%x", &returned_version, returned_cc,
                    &returned2, &returned5) == 4);
      assert(returned_version == 1U && strcmp(returned_cc, cc) == 0);
      snprintf(plan, sizeof(plan), "#PLAN,%u,%s,%04x,%08lx,30,80,110,0\n", version++, cc,
               returned2, static_cast<unsigned long>(returned5));
      hal.clearOutputs();
      feed(engine, plan, port);
      assert(contains(lines, ",PLAN,ok,"));
      hal.clearOutputs();
      feed(engine, query, port);
      assert(contains(lines, expected));
    }
    // A reported capability does not widen a later explicit PLAN.
    hal.clearOutputs();
    feed(engine, "#CHANMASK,US\n#PLAN,999,US,0001,10000000,30,80,110,0\n", port);
    const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
    assert(contains(lines, ",CHANMASK,ok,1:US:0ffe:03fffffe*"));
    assert(contains(lines, ",PLAN,err,country*"));
    assertFrames(lines);
  }
}

void test_channel_query_bounds_and_checksums() {
  for (PortId port : {kPortUsb, kPortUart1}) {
    MockHal hal;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();
    feed(engine, "#HELLO\n#PLAN,9,US,0040,0001,30,80,110,0\n", port);
    const int country_calls = hal.apply_country_calls_;
    const uint8_t slices = engine.qm().sliceCount();
    for (const char* bad : {"#CHANMASK\n", "#CHANMASK,\n", "#CHANMASK,U\n",
                            "#CHANMASK,USA\n", "#CHANMASK,US,JP\n", "#CHANMASK, US\n"}) {
      hal.clearOutputs();
      feed(engine, bad, port);
      const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
      assert(lines.size() == 1U && contains(lines, ",CHANMASK,err,args*"));
      assertFrames(lines);
    }
    for (const char* bad : {"#CHANMASK,ZZ\n", "#CHANMASK,us\n", "#CHANMASK,00\n"}) {
      hal.clearOutputs();
      feed(engine, bad, port);
      const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
      assert(lines.size() == 1U && contains(lines, ",CHANMASK,err,country*"));
      assertFrames(lines);
    }
    const char* body = "CHANMASK,JP";
    uint8_t sum = 0;
    for (const char* p = body; *p; ++p) sum ^= static_cast<uint8_t>(*p);
    char command[40];
    snprintf(command, sizeof(command), "#%s*%02X\n", body, static_cast<unsigned>(sum));
    hal.clearOutputs();
    feed(engine, command, port);
    const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
    assert(contains(lines, ",CHANMASK,ok,1:JP:7ffe:001ffffe*"));
    snprintf(command, sizeof(command), "#%s*%02X\n", body, static_cast<unsigned>(sum ^ 1U));
    feed(engine, command, port);
    assert(contains(lines, ",CHANMASK,err,checksum*"));
    assertFrames(lines);
    hal.clearOutputs();
    const std::string oversized = "#CHANMASK," + std::string(kC5cMaxLineBytes, 'U') + "\n";
    feed(engine, oversized.c_str(), port);
    assert(lines.empty());
    feed(engine, "#CHANMASK,US\n", port);
    assert(lines.size() == 1U && contains(lines, ",CHANMASK,ok,1:US:0ffe:03fffffe*"));
    assert(hal.apply_country_calls_ == country_calls);
    assert(engine.qm().sliceCount() == slices);
    assert(!engine.qm().isRunning() && hal.recorded_scans_.empty());
  }
}

void test_channel_query_preserves_running_scanner_and_hub() {
  for (PortId port : {kPortUsb, kPortUart1}) {
    RadioWithHub hal;
    hal.async_scan_mode_ = true;
    hal.ble_observer_supported_ = true;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();
    feed(engine, "#PLAN,71,US,0040,0001,30,80,110,1\n#START\n", port);
    engine.tick();
    assert(engine.qm().isRunning() && engine.radio().isSweepInProgress());
    const int starts = hal.async_start_calls_, aborts = hal.async_abort_calls_;
    const int country_calls = hal.apply_country_calls_;
    const auto owner = engine.arbiter().currentOwner();
    const auto priority = engine.arbiter().currentPriority();
    const auto slices = engine.qm().sliceCount();
    hal.clearOutputs();
    feed(engine, "#CHANMASK,JP\n", port);
    const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
    assert(lines.size() == 1U && contains(lines, ",CHANMASK,ok,1:JP:7ffe:001ffffe*"));
    assert(engine.qm().isRunning() && engine.radio().isSweepInProgress());
    assert(engine.arbiter().currentOwner() == owner && engine.arbiter().currentPriority() == priority);
    assert(hal.async_start_calls_ == starts && hal.async_abort_calls_ == aborts);
    assert(hal.apply_country_calls_ == country_calls && engine.qm().sliceCount() == slices);
    assert(hal.ble_observer_active_ && strcmp(engine.radio().currentCountry().cc, "US") == 0);

    feed(engine, kHub, port);
    assert(hal.hub.active);
    const auto storage = hal.hub.storage;
    const unsigned begins = hal.hub.begins, ends = hal.hub.ends;
    hal.clearOutputs();
    feed(engine, "#CHANMASK,US\n", port);
    assert(lines.size() == 1U && contains(lines, ",CHANMASK,ok,1:US:0ffe:03fffffe*"));
    assert(hal.hub.active && hal.hub.channel == 6);
    assert(hal.hub.begins == begins && hal.hub.ends == ends && hal.hub.storage == storage);
    assert(engine.arbiter().currentOwner() == ProtocolId::Quartermaster);
    assertFrames(lines);
    feed(engine, "#START\n", port);
    assert(contains(lines, ",6,0,0,run,"));
    hal.clearOutputs();
    feed(engine, "#CHANMASK,JP\n", port);
    assert(lines.size() == 1U && contains(lines, ",CHANMASK,ok,1:JP:7ffe:001ffffe*"));
    feed(engine, "#HELLO\n", port);
    assert(contains(lines, ",US,71,run*"));
    assert(hal.hub.active && hal.hub.begins == begins && hal.hub.ends == ends);
    assert(hal.hub.storage == storage && engine.arbiter().currentOwner() == ProtocolId::Quartermaster);
  }
}

void test_channel_query_requires_existing_same_port_session() {
  for (PortId port : {kPortUsb, kPortUart1}) {
    MockHal hal;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();
    hal.clearOutputs();
    feed(engine, "#CHANMASK,US\n", port);
    assert(engine.activeSessionProtocol() == ProtocolId::None);
    assert(!hal.uart_tx_attached_ && hal.uart_lines_.empty());
    assert(!contains(hal.usb_lines_, ",CHANMASK,"));
    feed(engine, "#HELLO\n", port);
    const uint32_t seq = engine.qm().nextSeq();
    hal.clearOutputs();
    const PortId other = (port == kPortUsb) ? kPortUart1 : kPortUsb;
    feed(engine, "#CHANMASK,US\n", other);
    assert(engine.qm().nextSeq() == seq);
    assert(hal.uart_lines_.empty() && !contains(hal.usb_lines_, ",CHANMASK,"));
    feed(engine, "#CHANMASK,US\n", port);
    const auto& lines = (port == kPortUsb) ? hal.usb_lines_ : hal.uart_lines_;
    assert(contains(lines, ",CHANMASK,ok,1:US:0ffe:03fffffe*"));
  }
#if C5C_ENABLE_PROTO_PORKCHOP
  MockHal hal;
  hal.async_scan_mode_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feed(engine, "scan_networks\n");
  assert(engine.arbiter().currentOwner() == ProtocolId::Porkchop);
  const auto owner = engine.radio().sweepOwner();
  const int aborts = hal.async_abort_calls_;
  for (PortId port : {kPortUsb, kPortUart1}) feed(engine, "#CHANMASK,US\n", port);
  assert(engine.arbiter().currentOwner() == ProtocolId::Porkchop);
  assert(engine.radio().sweepOwner() == owner && hal.async_abort_calls_ == aborts);
  assert(!engine.qm().isSessionActive());
#endif
}
}  // namespace

int main() {
  test_channel_masks_match_all_country_plans_on_both_ports();
  test_channel_query_bounds_and_checksums();
  test_channel_query_preserves_running_scanner_and_hub();
  test_channel_query_requires_existing_same_port_session();
  test_failed_hub_entry_does_not_claim_usb_cleanup_complete();
  test_hub_owns_radio_without_local_scanning();
  test_usb_returns_to_local_scanner_and_session_exit_releases_hub();
  test_capability_requires_hal_and_failure_does_not_start_scans();
  test_hub_rejects_local_plan_and_unimplemented_leaf_roles();
  test_unfinished_hub_cleanup_blocks_local_start_until_confirmed();
  test_explicit_unsupported_plan_bits_are_rejected_without_widening();
  test_empty_wifi_plan_preserves_ble_without_full_band_fallback();
  test_identity_is_explicit_even_without_legacy_mac_difference();
  test_external_radio_off_syncs_upper_hub_state();
  puts("Quartermaster hub integration tests passed");
}
