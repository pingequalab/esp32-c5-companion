// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

#include "companion_engine.h"
#include "mock_hal.h"

namespace {
using namespace c5c;
constexpr const char* kClock = "#CLOCK,0123456789abcdef,1111111111111111\n";
constexpr const char* kNewClock = "#CLOCK,fedcba9876543210,2222222222222222\n";
constexpr const char* kPlan = "#PLAN,1,US,0040,0001,30,80,110,0\n#START\n";
const uint8_t kMac[6] = {2, 3, 4, 5, 6, 7};
void feed(CompanionEngine& engine, const char* line) {
  engine.feedBytes(kPortUsb, reinterpret_cast<const uint8_t*>(line), strlen(line));
}
std::vector<std::string> records(const MockHal& hal, const char* prefix) {
  std::vector<std::string> result;
  for (const auto& line : hal.usb_lines_)
    if (line.rfind(prefix, 0U) == 0U) result.push_back(line);
  return result;
}
std::string framed(const std::string& body) {
  uint8_t sum = 0;
  for (char value : body) sum ^= static_cast<uint8_t>(value);
  char tail[5]; snprintf(tail, sizeof(tail), "*%02X\n", sum);
  return "@" + body + tail;
}
void finishScan(CompanionEngine& engine, MockHal& hal) {
  hal.now_ms_ += 10U; engine.tick();
}

void test_disabled_native_bytes_and_fresh_clock() {
  MockHal hal; hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan);
  hal.usb_lines_.clear(); finishScan(engine, hal);
  auto native = records(hal, "@W,"); assert(native.size() == 1U);
  assert(records(hal, "@O,").empty());
  // The native W body is identical after negotiation; only the envelope is new.
  MockHal timed; timed.canned_aps_ = hal.canned_aps_;
  CompanionEngine candidate(timed, timed, timed); candidate.begin(); feed(candidate, kPlan);
  feed(candidate, kClock);
  const auto samples = records(timed, "@T,"); assert(samples.size() == 1U);
  assert(samples[0] == framed("T,1,0123456789abcdef,1111111111111111,55aa1234,000003e8"));
  timed.usb_lines_.clear(); finishScan(candidate, timed);
  const auto envelopes = records(timed, "@O,"); assert(envelopes.size() == 1U);
  const auto begin = envelopes[0].find(",W,"); assert(begin != std::string::npos);
  const auto star = envelopes[0].find('*');
  assert(framed(envelopes[0].substr(begin + 1U, star - begin - 1U)) == native[0]);
  assert(envelopes[0].find(",000003f1,0000042f,W,") != std::string::npos);
  assert(envelopes[0].size() <= 210U);
}

void test_invalid_commands_and_frozen_reply() {
  MockHal hal; CompanionEngine engine(hal, hal, hal); engine.begin();
  for (const char* bad : {"#CLOCK\n", "#CLOCK,0000000000000000,1111111111111111\n",
                         "#CLOCK,0123456789ABCDEF,1111111111111111\n",
                         "#CLOCK,0123456789abcdef,0\n", "#CLOCK,0123456789abcdef,1111111111111111,x\n"}) {
    feed(engine, bad);
  }
  assert(records(hal, "@T,").empty());
  feed(engine, kClock);
  const auto reply = records(hal, "@T,").back();
  hal.now_ms_ += 7000U;
  assert(records(hal, "@T,").back() == reply);
  feed(engine, "#CLOCK,0123456789abcdef,3333333333333333\n");
  assert(records(hal, "@T,").back().find(",00001f40*") != std::string::npos);
}

void test_intervals_follow_source_and_reused_slots() {
  MockHal hal; hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  RadioCore radio(hal, hal);
  radio.runSweep(ChannelBitmap{0x0040U, 1U}, 30U, 80U, 110U);
  assert(radio.slotInterval(0).known());
  assert(radio.slotInterval(0).earliest_ms == 999U && radio.slotInterval(0).span_ms == 62U);
  auto changed = hal.canned_aps_[0]; changed.rssi = -40;
  assert(radio.upsertObservation(changed) == 0);
  assert(!radio.slotInterval(0).known()); // Manual upsert cannot reuse an old proof.
  hal.override_seen_ms_ = 1U;
  radio.runSweep(ChannelBitmap{0x0040U, 1U}, 30U, 80U, 110U);
  assert(!radio.slotInterval(0).known());
  radio.clearApTable(); hal.override_seen_ms_ = 0U;
  hal.now_ms_ = UINT32_MAX - 30U;
  radio.runSweep(ChannelBitmap{0x0040U, 1U}, 30U, 80U, 110U);
  assert(radio.slotInterval(0).known());
  assert(radio.slotInterval(0).earliest_ms == UINT32_MAX - 31U);
  assert(radio.slotInterval(0).span_ms == 62U);
  radio.clearApTable(); assert(!radio.slotInterval(0).known());
}

void test_session_change_does_not_relabel_inflight_scan() {
  MockHal hal; hal.async_scan_mode_ = true;
  hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan); feed(engine, kClock);
  hal.now_ms_ += 10U; engine.tick();
  hal.now_ms_ += 20U; feed(engine, kNewClock);
  hal.now_ms_ += 40U; hal.completeAsyncScanNow(); engine.tick();
  assert(records(hal, "@O,").empty()); assert(records(hal, "@W,").size() == 1U);
  feed(engine, "#STOP\n"); feed(engine, kPlan);
  hal.usb_lines_.clear(); hal.now_ms_ += 10U; engine.tick();
  hal.now_ms_ += 60U; hal.completeAsyncScanNow(); engine.tick();
  assert(records(hal, "@O,").empty()); assert(records(hal, "@W,").size() == 1U);
}

void test_backpressure_does_not_credit_or_lend_metadata() {
  MockHal hal; hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan); feed(engine, kClock);
  hal.usb_backpressure_full_ = true; finishScan(engine, hal);
  assert(engine.qm().networksReported() == 0U); assert(records(hal, "@O,").empty());
  hal.usb_backpressure_full_ = false; hal.now_ms_ += 100U; engine.tick();
  assert(engine.qm().networksReported() == 1U); assert(records(hal, "@O,").size() == 1U);
  assert(records(hal, "@W,").empty());
}

void test_wire_size_budget() {
  const std::string native = "W,4294967295,4294967295,FF:FF:FF:FF:FF:FF,-128,255,65535,255,255,255,ffff," + std::string(64U, 'f');
  const std::string timed = "O,1,ffffffffffffffff,ffffffff,ffffffff,ffffffff," + native;
  const auto wire = framed(timed);
  assert(wire.size() <= 210U);
  const auto relay = framed("R,020304050607,@" + timed);
  assert(relay.size() <= 240U);
  printf("obsclock1 maximum fixtures: direct %zu bytes, relay %zu bytes\n", wire.size(), relay.size());
}

void test_ble_retains_unknown_rf_timing() {
  MockHal hal; hal.ble_observer_supported_ = true;
  CompanionEngine engine(hal, hal, hal); engine.begin();
  feed(engine, "#PLAN,1,US,0040,0001,30,80,110,1\n#START\n"); feed(engine, kClock);
  finishScan(engine, hal);
  assert(engine.qm().isBleWindowPending());
  hal.pushMockBleFrame(kMac, 0U, -60, kBleAdvEvtInd, nullptr, 0U);
  hal.now_ms_ += 10U; engine.tick();
  assert(records(hal, "@B,").size() == 1U);
  assert(records(hal, "@O,").empty());
}

void test_clock_refresh_keeps_current_source_epoch() {
  MockHal hal; hal.async_scan_mode_ = true;
  hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan); feed(engine, kClock);
  hal.now_ms_ += 10U; engine.tick();
  hal.now_ms_ += 20U; feed(engine, "#CLOCK,0123456789abcdef,3333333333333333\n");
  hal.now_ms_ += 40U; hal.completeAsyncScanNow(); engine.tick();
  assert(records(hal, "@O,").size() == 1U); assert(records(hal, "@W,").empty());
}

void test_failed_clock_reply_does_not_enable_timing() {
  MockHal hal; hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan);
  hal.usb_backpressure_full_ = true; feed(engine, kClock);
  hal.usb_backpressure_full_ = false; finishScan(engine, hal);
  assert(records(hal, "@T,").empty()); assert(records(hal, "@O,").empty());
  assert(records(hal, "@W,").size() == 1U);
}

void test_plan_replacement_resets_timing_only_after_validation() {
  MockHal hal; hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan); feed(engine, kClock);
  feed(engine, "#PLAN,2,US,0040,0001,30,80,0,0\n");
  finishScan(engine, hal);
  assert(records(hal, "@O,").size() == 1U); // Rejected plan preserves the session.
  feed(engine, "#PLAN,2,US,0040,0001,30,80,110,0\n");
  hal.usb_lines_.clear(); finishScan(engine, hal);
  assert(records(hal, "@O,").empty()); assert(records(hal, "@W,").size() == 1U);
  feed(engine, kNewClock); hal.canned_aps_[0].rssi = -40;
  hal.now_ms_ += 100U; engine.tick();
  assert(records(hal, "@O,").size() == 1U);
}

void test_channel_query_preserves_negotiated_observation_clock() {
  MockHal hal; hal.canned_aps_.push_back(MockHal::makeAp(kMac, "ap", 6, -55));
  CompanionEngine engine(hal, hal, hal); engine.begin(); feed(engine, kPlan); feed(engine, kClock);
  feed(engine, "#CHANMASK,US\n");
  const auto acknowledgements = records(hal, "@A,");
  assert(!acknowledgements.empty());
  assert(acknowledgements.back().find(",CHANMASK,ok,1:US:") != std::string::npos);
  hal.usb_lines_.clear(); finishScan(engine, hal);
  const auto timed = records(hal, "@O,");
  assert(timed.size() == 1U);
  assert(timed[0].find("@O,1,0123456789abcdef,") == 0U);
  assert(records(hal, "@W,").empty());
}
}  // namespace

int main() {
  test_disabled_native_bytes_and_fresh_clock();
  test_invalid_commands_and_frozen_reply();
  test_intervals_follow_source_and_reused_slots();
  test_session_change_does_not_relabel_inflight_scan();
  test_backpressure_does_not_credit_or_lend_metadata();
  test_wire_size_budget();
  test_ble_retains_unknown_rf_timing();
  test_clock_refresh_keeps_current_source_epoch();
  test_failed_clock_reply_does_not_enable_timing();
  test_plan_replacement_resets_timing_only_after_validation();
  test_channel_query_preserves_negotiated_observation_clock();
  puts("Quartermaster observation timing tests passed");
}
