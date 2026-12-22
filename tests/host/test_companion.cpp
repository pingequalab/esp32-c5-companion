#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "companion_engine.h"
#include "mock_hal.h"
#include "c5c_format.h"

using namespace c5c;

namespace {

int g_tests_run = 0;

#define RUN_TEST(fn)                                    \
  do {                                                  \
    fn();                                               \
    g_tests_run++;                                      \
    printf("[PASS] %s\n", #fn);                         \
  } while (0)

void sendStr(CompanionEngine& eng, Origin origin, const std::string& s) {
  eng.feedBytes(origin, reinterpret_cast<const uint8_t*>(s.data()), s.size());
}

bool containsPrefix(const std::vector<std::string>& lines, const std::string& prefix) {
  for (const auto& l : lines) {
    if (l.rfind(prefix, 0) == 0) return true;
  }
  return false;
}

bool containsExact(const std::vector<std::string>& lines, const std::string& exact) {
  for (const auto& l : lines) {
    if (l == exact) return true;
  }
  return false;
}

bool containsSubstr(const std::vector<std::string>& lines, const std::string& sub) {
  for (const auto& l : lines) {
    if (l.find(sub) != std::string::npos) return true;
  }
  return false;
}

bool verifyQmChecksum(const std::string& line) {
  if (line.size() < 6 || line[0] != '@' || line.back() != '\n') return false;
  const size_t star = line.rfind('*');
  if (star == std::string::npos || star + 4 != line.size()) return false;
  // Independent XOR oracle (never calls ProtoQuartermaster::computeXor)
  uint8_t calc = 0;
  for (size_t i = 1; i < star; ++i) {
    calc ^= static_cast<uint8_t>(line[i]);
  }
  char hex[3];
  snprintf(hex, sizeof(hex), "%02X", static_cast<unsigned>(calc));
  return line[star + 1] == hex[0] && line[star + 2] == hex[1];
}

std::string appendIndependentQmXor(const std::string& cmd_with_hash) {
  uint8_t x = 0;
  for (size_t i = 1; i < cmd_with_hash.size(); ++i) {
    x ^= static_cast<uint8_t>(cmd_with_hash[i]);
  }
  char suffix[5];
  snprintf(suffix, sizeof(suffix), "*%02X\n", static_cast<unsigned>(x));
  return cmd_with_hash + suffix;
}

size_t countCommas(const std::string& line) {
  size_t c = 0;
  for (char ch : line) {
    if (ch == ',') c++;
  }
  return c;
}

// 1. Strict case-sensitive 5-protocol zero-collision matrix (driven by ProtocolRegistry)
void test_five_protocol_zero_collision_and_case_sensitivity() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  const ProtocolRegistry& reg = eng.registry();

  auto classify = [&](const char* s) -> ProtocolId {
    const size_t len = strlen(s);
    const size_t hits = reg.countMatches(s, len, ProtocolId::None, kPortUart1, 0UL);
    assert(hits <= 1U);
    IProtocolAdapter* a = reg.findMatch(s, len, ProtocolId::None, kPortUart1, 0UL);
    return a ? a->descriptor().id : ProtocolId::None;
  };

  assert(classify("PING") == ProtocolId::EvilUart);
  assert(classify("ping") == ProtocolId::Porkchop);
  assert(classify("Ping") == ProtocolId::None);

  assert(classify("STOP") == ProtocolId::EvilUart);
  assert(classify("stop") == ProtocolId::Porkchop);
  assert(classify("stopscan") == ProtocolId::MarauderLite);
  assert(classify("C5+STOP") == ProtocolId::C5Plus);
  assert(classify("#STOP") == ProtocolId::Quartermaster);

  assert(classify("SCAN") == ProtocolId::EvilUart);
  assert(classify("SCAN ALL") == ProtocolId::EvilUart);
  assert(classify("scan_networks") == ProtocolId::Porkchop);
  assert(classify("scanall") == ProtocolId::MarauderLite);
  assert(classify("C5+SCAN 5G") == ProtocolId::C5Plus);
  assert(classify("#START") == ProtocolId::Quartermaster);

  // Mixed/invalid case must NOT match (proves no toUpperCase())
  assert(classify("scan") == ProtocolId::None);
  assert(classify("PING_FAKE") == ProtocolId::None);
  assert(classify("c5+hello") == ProtocolId::None);
  assert(classify("SCANALL") == ProtocolId::None);
  assert(classify("#hello") == ProtocolId::None);
  assert(classify("#RANDOM_NOISE") == ProtocolId::None);
}

// 2. 4-layer UART1 gate: SPI glitches, non-ASCII, framing errors, >240B lines -> 0 TX bytes
void test_uart1_four_layer_quiet_hiz_gate() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  // Boot banner goes to USB only, UART1 stays QUIET_HIZ with 0 bytes
  assert(hal.usb_lines_.size() == 1);
  assert(hal.uart_lines_.empty());
  assert(!hal.isUartTxAttached());
  assert(hal.uart_attach_calls_ == 0);

  // Feed SPI noise, high bytes, control bytes, random '#' noise
  const uint8_t noise[] = {0x00, 0xFF, 0xAA, 'P', 'I', 0x01, 'N', 'G', '\n',
                           '#', 'X', 'Y', 'Z', '\n',
                           'a', 't', '+', 'c', 'm', 'd', '\n'};
  eng.feedBytes(Origin::Uart, noise, sizeof(noise));
  assert(hal.uart_lines_.empty());
  assert(!hal.isUartTxAttached());
  assert(hal.uart_attach_calls_ == 0);

  // Hardware framing error mid-command must discard "PING"
  sendStr(eng, Origin::Uart, "PI");
  eng.notifyUartHardwareError();
  sendStr(eng, Origin::Uart, "NG\n");
  assert(hal.uart_lines_.empty());
  assert(!hal.isUartTxAttached());

  // Oversized line (>240B) must be discarded cleanly
  std::string over(260, 'A');
  over += '\n';
  sendStr(eng, Origin::Uart, over);
  assert(hal.uart_lines_.empty());
  assert(!hal.isUartTxAttached());

  // Malformed CMD| prefix and 2nd CMD|QUIET|1 while already QUIET_HIZ must NOT wake TX
  sendStr(eng, Origin::Uart, "CMD|bad\nCMD|QUIET|1\n");
  assert(hal.uart_lines_.empty());
  assert(!hal.isUartTxAttached());
  assert(hal.uart_attach_calls_ == 0);

  // Valid PING wakes UART1 TX and responds on UART1 only
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "PING\n");
  assert(hal.isUartTxAttached());
  assert(hal.uart_lines_.size() == 1);
  assert(hal.uart_lines_[0] == std::string("PONG ") + C5C_PONG_KEY + "=" + C5C_FW_VERSION + "\n");
  assert(hal.usb_lines_.empty());  // FW-OPT-01 isolation
}

// 3. FW-OPT-01: USB-CDC backpressure full must NEVER break or stall UART1 commands
void test_fw_opt_01_usb_backpressure_isolation() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  // Simulate hung/detached USB-CDC FIFO (0 bytes available for write)
  hal.usb_backpressure_full_ = true;

  // UART1 jig pipeline: PING -> INFO -> QUIET -> QUIET
  sendStr(eng, Origin::Uart, "PING\n");
  assert(containsExact(hal.uart_lines_, std::string("PONG ") + C5C_PONG_KEY + "=" + C5C_FW_VERSION + "\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "INFO\nQUIET\nQUIET\n");
  assert(containsExact(hal.uart_lines_, std::string(C5C_INFO_FW_KEY) + ": " + C5C_FW_VERSION + "\n"));
  assert(containsExact(hal.uart_lines_, "wardEnabled: ON\n"));
  assert(containsExact(hal.uart_lines_, "deauthEnabled: OFF\n"));
  assert(containsExact(hal.uart_lines_, "sniffEnabled: OFF\n"));
  assert(containsExact(hal.uart_lines_, "bandMode: ALL\n"));
  assert(containsExact(hal.uart_lines_, "OK QUIET\n"));

  // Exactly one OK QUIET (2nd pipelined QUIET produced 0 bytes and detached TX!)
  int quiet_count = 0;
  for (const auto& l : hal.uart_lines_) {
    if (l == "OK QUIET\n") quiet_count++;
  }
  assert(quiet_count == 1);
  assert(!hal.isUartTxAttached());
  assert(hal.usb_lines_.empty());

  // USB write drop while backpressure is full is tracked by QM without crash
  sendStr(eng, Origin::Usb, "#HELLO\n");
  assert(eng.qm().linesDropped() >= 2);
}

// 4. Evil V2 + workbench v3.1+ flow (IDENT, STOP, CHAN SET, SCAN, BAND ALL, START)
void test_evil_workbench_full_compat() {
  MockHal hal;
  const uint8_t b1[6] = {0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x01};
  const uint8_t b2[6] = {0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x02};
  const uint8_t b3[6] = {0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x03};
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "Lab2G", 6, -48, AuthMode::Wpa2Psk));
  hal.canned_aps_.push_back(MockHal::makeAp(b2, "Lab5G", 149, -54, AuthMode::Wpa3Psk));
  hal.canned_aps_.push_back(MockHal::makeAp(b3, "DfsAp", 100, -68, AuthMode::Wpa2Psk));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  sendStr(eng, Origin::Usb, "IDENT\n");
  assert(hal.usb_lines_.size() == 1);
  assert(hal.usb_lines_[0].find(C5C_IDENT_PREFIX "|brand=") == 0);
  assert(hal.usb_lines_[0].find("|mac=44:BD:8D:DB:49:14|") != std::string::npos);
#if C5C_BRAND_SCOUT_CAP
  assert(hal.usb_lines_[0].find("|hwRev=v1.0|") != std::string::npos);
  assert(hal.usb_lines_[0].find("V1.7") == std::string::npos);
#else
  assert(hal.usb_lines_[0].find("|hwRev=generic|") != std::string::npos);
#endif
  // Ensure IDENT preserves all 9 existing keys in order and appends trailing |gnss=<profile> without truncation
  const std::string expected_tail =
      std::string("|support=") + C5C_SUPPORT_URL + "|gnss=" + C5C_GNSS_PROFILE + "\n";
  assert(hal.usb_lines_[0].size() >= expected_tail.size());
  assert(hal.usb_lines_[0].compare(hal.usb_lines_[0].size() - expected_tail.size(),
                                   expected_tail.size(), expected_tail) == 0);
#if C5C_BRAND_SCOUT_CAP
  assert(hal.usb_lines_[0].find("|gnss=AT6668_115200\n") != std::string::npos);
#else
  assert(hal.usb_lines_[0].find("|gnss=none\n") != std::string::npos);
  assert(hal.usb_lines_[0].find("AT6668") == std::string::npos);
#endif
#if !C5C_BRAND_SCOUT_CAP
  assert(hal.usb_lines_[0].find("PINGEQUA") == std::string::npos);
  assert(hal.usb_lines_[0].find("pingequa.com") == std::string::npos);
  assert(hal.usb_lines_[0].find("SCOUTC5") == std::string::npos);
  assert(hal.usb_lines_[0].find("scoutc5") == std::string::npos);
  assert(hal.usb_lines_[0].find("Scout Cap") == std::string::npos);
  assert(hal.usb_lines_[0].find("V1.7") == std::string::npos);
#endif

  // Passive RF compliance runtime guard: DEAUTH ON and SNIFF ON must be refused
  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "DEAUTH ON\n");
  assert(hal.usb_lines_.size() == 1);
  assert(hal.usb_lines_[0] == "ERR UNSUPPORTED passive_companion_only\n");
  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "SNIFF ON\n");
  assert(hal.usb_lines_.size() == 1);
  assert(hal.usb_lines_[0] == "ERR UNSUPPORTED passive_companion_only\n");

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "STOP\n");
  assert(containsExact(hal.usb_lines_, "Scan STOP\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "CHAN SET 6,11,36,100,149\n");
  assert(containsExact(hal.usb_lines_, "Channels set.\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "SCAN\n");
  assert(containsPrefix(hal.usb_lines_, "Last scan: 3 AP(s)"));
  // End-to-end Evil SCAN must never put DFS ch100 into an active scan pass
  assert(hal.recorded_scans_.size() == 2);
  assert(!hal.recorded_scans_[0].req.passive);
  assert((hal.recorded_scans_[0].req.bitmap.ghz_5_channels & channel5gMaskForChannel(100)) == 0UL);
  assert(hal.recorded_scans_[1].req.passive);
  assert((hal.recorded_scans_[1].req.bitmap.ghz_5_channels & channel5gMaskForChannel(100)) != 0UL);
  assert(containsExact(hal.usb_lines_, "idx | ch | rssi | auth | bssid | ssid\n"));
  assert(containsPrefix(hal.usb_lines_, "0 | 6 | -48 | WPA2 | AA:BB:CC:00:00:01 | Lab2G"));
  assert(containsPrefix(hal.usb_lines_, "1 | 149 | -54 | WPA3 | AA:BB:CC:00:00:02 | Lab5G"));
  assert(containsPrefix(hal.usb_lines_, "2 | 100 | -68 | WPA2 | AA:BB:CC:00:00:03 | DfsAp"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "BAND ALL\n");
  assert(containsExact(hal.usb_lines_, "Band: ALL\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "START\n");
  assert(containsExact(hal.usb_lines_, "Scan START\n"));
}

// 5. Quartermaster PROTOCOL.md v1 clean-room validation (NMEA XOR, 45 countries, DFS passive, @H/@W/@S/@A/@L, 30s timeout)
void test_quartermaster_protocol_v1_full() {
  MockHal hal;
  const uint8_t b_act[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x01};
  const uint8_t b_dfs[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x02};
  hal.canned_aps_.push_back(MockHal::makeAp(b_act, "Home,WiFi*", 6, -61, AuthMode::Wpa2Psk, CipherType::Ccmp, CipherType::Ccmp, kApFlag11n | kApFlag11g));
  hal.canned_aps_.push_back(MockHal::makeAp(b_dfs, "Radar5G", 100, -70, AuthMode::Wpa3Psk, CipherType::Ccmp, CipherType::Ccmp, kApFlag11ax));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  // #HELLO with valid independent *hh checksum -> @A, explicit @I, then @H.
  sendStr(eng, Origin::Uart, appendIndependentQmXor("#HELLO"));
  assert(hal.isUartTxAttached());
  assert(hal.uart_lines_.size() == 3);
  assert(verifyQmChecksum(hal.uart_lines_[0]));
  assert(verifyQmChecksum(hal.uart_lines_[1]));
  assert(verifyQmChecksum(hal.uart_lines_[2]));
  assert(hal.uart_lines_[0].rfind("@A,0,HELLO,ok,*", 0) == 0);
  assert(hal.uart_lines_[1].rfind("@I,1,44bd8ddb4914,44bd8ddb4914,efuse6*", 0) == 0);
  assert(hal.uart_lines_[2].rfind("@H,1,44bd8ddb4914,", 0) == 0);
  assert(std::string(C5C_QM_BOARD_NAME) != "stamp-c5");
#if C5C_BRAND_SCOUT_CAP
  assert(std::string(C5C_QM_BOARD_NAME) == "scout-c5");
#else
  assert(std::string(C5C_QM_BOARD_NAME) == "c5");
#endif
#if C5C_LED_KIND == C5C_LED_KIND_NONE
  assert(std::string(C5C_QM_CAPABILITIES) == "wifi24+wifi5+compat+noled");
#else
  assert(std::string(C5C_QM_CAPABILITIES) == "wifi24+wifi5+compat");
#endif
  assert(hal.uart_lines_[2].find(",4,0," C5C_QM_BOARD_NAME "," C5C_QM_CAPABILITIES "+obsclock1,01,0,idle*") != std::string::npos);
  assert(countCommas(hal.uart_lines_[2]) == 11);

  // Known golden vector from PROTOCOL.md:63 (#PLAN,3,US,0842,1e,30,80,110,0*77)
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,3,US,0842,1e,30,80,110,0*77\n");
  assert(hal.uart_lines_.size() == 1);
  assert(verifyQmChecksum(hal.uart_lines_[0]));
  assert(hal.uart_lines_[0].find(",PLAN,ok,3*") != std::string::npos);

  // Reserved bitmap bits (2G bit15 / 5G bit29) and trailing empty comma must be rejected
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,4,US,8000,0001,30,80,110,0\n");
  assert(hal.uart_lines_[0].find(",PLAN,err,bitmap*") != std::string::npos);
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,4,US,0040,0200,30,80,110,0,\n");
  assert(hal.uart_lines_[0].find(",PLAN,err,args*") != std::string::npos);

  // Bad checksum rejected without executing command
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#STOP*00\n");
  assert(hal.uart_lines_.size() == 1);
  assert(verifyQmChecksum(hal.uart_lines_[0]));
  assert(hal.uart_lines_[0].find(",STOP,err,checksum*") != std::string::npos);

  // All 45 documented ESP-IDF countries accepted, unknown rejected
  assert(countryRuleCount() == 45);
  assert(findCountryRule("01") != nullptr);
  assert(findCountryRule("US") != nullptr);
  assert(findCountryRule("JP") != nullptr);
  assert(findCountryRule("ZZ") == nullptr);
  assert(findCountryRule("us") == nullptr);

  // #PLAN validation errors
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,1,ZZ,0040,0200,30,80,110,0\n");
  assert(hal.uart_lines_[0].find(",PLAN,err,country*") != std::string::npos);

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,0,US,0040,0200,30,80,110,0\n");
  assert(hal.uart_lines_[0].find(",PLAN,err,version*") != std::string::npos);

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,1,US,0040,0200,90,80,110,0\n");
  assert(hal.uart_lines_[0].find(",PLAN,err,time*") != std::string::npos);

  // Valid #PLAN with ch6 (0x0040) + DFS ch100 (BIT(9)=0x0200) and ble=1 -> accepted + @L no psram
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#PLAN,3,US,0040,0200,30,80,110,1\n");
  assert(hal.uart_lines_.size() == 2);
  assert(verifyQmChecksum(hal.uart_lines_[0]));
  assert(verifyQmChecksum(hal.uart_lines_[1]));
  assert(hal.uart_lines_[0].find(",PLAN,ok,3*") != std::string::npos);
  assert(hal.uart_lines_[1].find("ble disabled: no psram*") != std::string::npos);

  // #START -> pauses ESP-NOW, runs split active(ch6) + passive(DFS ch100)
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#START\n");
  assert(eng.qm().isRunning());
  assert(eng.radio().isEspNowPaused());
  assert(hal.uart_lines_[0].find(",START,ok,*") != std::string::npos);

  hal.clearOutputs();
  hal.now_ms_ += 200;
  eng.tick();
  assert(hal.recorded_scans_.size() == 2);
  // First scan is active (ch6 only, 5G bypassed); second is FORCED PASSIVE (DFS ch100 only, 2G bypassed)
  assert(!hal.recorded_scans_[0].req.passive);
  assert(hal.recorded_scans_[0].req.bitmap.ghz_2_channels == (1U << 6));
  assert(hal.recorded_scans_[0].req.bitmap.ghz_5_channels == 0x00000001UL);
  assert(hal.recorded_scans_[1].req.passive);
  assert(hal.recorded_scans_[1].req.bitmap.ghz_2_channels == 0x0001U);
  assert(hal.recorded_scans_[1].req.bitmap.ghz_5_channels == channel5gMaskForChannel(100));

  // Verify @W lines (11 commas, valid XOR, SSID hex-encoded so ',' and '*' never break framing)
  int w_count = 0;
  for (const auto& l : hal.uart_lines_) {
    assert(l.size() <= kC5cMaxLineBytes);
    assert(verifyQmChecksum(l));
    if (l.rfind("@W,", 0) == 0) {
      assert(countCommas(l) == 11);
      w_count++;
    }
  }
  assert(w_count == 2);
  // Active slice took 60ms (mid=+30ms, streamed immediately at +60ms -> age_ms == 30);
  // passive DFS slice took 120ms (mid=+60ms, streamed immediately at +120ms -> age_ms == 60).
  bool found_act_mid = false;
  bool found_dfs_mid = false;
  for (const auto& l : hal.uart_lines_) {
    if (l.find(",30,10:20:30:40:50:01,-61,6,2437,") != std::string::npos) found_act_mid = true;
    if (l.find(",60,10:20:30:40:50:02,-70,100,5500,") != std::string::npos) found_dfs_mid = true;
  }
  assert(found_act_mid);
  assert(found_dfs_mid);

  // @S emitted every 2s while running (10 fields after S -> 10 commas)
  hal.clearOutputs();
  hal.now_ms_ += 2100;
  eng.tick();
  bool found_s = false;
  for (const auto& l : hal.uart_lines_) {
    if (l.rfind("@S,", 0) == 0) {
      assert(verifyQmChecksum(l));
      assert(countCommas(l) == 10);
      assert(l.find(",3,210000,run*") != std::string::npos);
      found_s = true;
    }
  }
  assert(found_s);

  // Stronger RSSI triggers immediate re-report
  hal.canned_aps_[0].rssi = -45;
  hal.clearOutputs();
  hal.now_ms_ += 100;
  eng.tick();
  bool stronger_reported = false;
  for (const auto& l : hal.uart_lines_) {
    if (l.rfind("@W,", 0) == 0 && l.find(",-45,6,2437,") != std::string::npos) {
      stronger_reported = true;
    }
  }
  assert(stronger_reported);

  // 32-bit millis() wraparound: active slice (60ms -> age_ms=30), passive slice crosses 0 (120ms -> age_ms=60)
  hal.now_ms_ = 0xFFFFFF86U;
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#START\n");
  hal.clearOutputs();
  hal.now_ms_ += 10U;  // 0xFFFFFF90U -> active(60ms) end=0xFFFFFFCCU, passive(120ms) end=0x00000044U
  eng.tick();
  bool wrap_act_ok = false;
  bool wrap_dfs_ok = false;
  for (const auto& l : hal.uart_lines_) {
    if (l.find(",30,10:20:30:40:50:01,-45,6,2437,") != std::string::npos) wrap_act_ok = true;
    if (l.find(",60,10:20:30:40:50:02,-70,100,5500,") != std::string::npos) wrap_dfs_ok = true;
  }
  assert(wrap_act_ok);
  assert(wrap_dfs_ok);

  // Negative/future timestamp delta (>= 0x80000000UL) clamps cleanly to age_ms=0
  hal.canned_aps_[0].rssi = -40;
  hal.override_seen_ms_ = hal.now_ms_ + 5000U;
  hal.clearOutputs();
  hal.now_ms_ += 100U;
  eng.tick();
  hal.override_seen_ms_ = 0U;
  bool clamp_zero_ok = false;
  for (const auto& l : hal.uart_lines_) {
    if (l.find(",0,10:20:30:40:50:01,-40,6,2437,") != std::string::npos) clamp_zero_ok = true;
  }
  assert(clamp_zero_ok);

  // Wireless Hub/Air commands return err,unsupported
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#HUB,6,0123456789abcdef0123456789abcdef\n");
  assert(hal.uart_lines_[0].find(",HUB,err,unsupported*") != std::string::npos);

  // #LED forbids board UART1 TX pin AND GPIO28 (BOOT button);
  // on C5C_QM_LOCK_LED_NONE boards (Scout Cap / top-port caps), only #LED,none returns ok.
  hal.clearOutputs();
  char led_uart_cmd[32];
  snprintf(led_uart_cmd, sizeof(led_uart_cmd), "#LED,gpio,%d,0\n", C5C_UART1_TX_PIN);
  sendStr(eng, Origin::Uart, led_uart_cmd);
  assert(hal.uart_lines_[0].find(",LED,err,gpio*") != std::string::npos);
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#LED,gpio,28,0\n");
  assert(hal.uart_lines_[0].find(",LED,err,gpio*") != std::string::npos);
  hal.clearOutputs();
#if C5C_QM_LOCK_LED_NONE
  const int saves_before_lock = hal.led_save_calls_;
  sendStr(eng, Origin::Uart, "#LED,gpio,2,1\n");
  assert(hal.uart_lines_[0].find(",LED,err,gpio*") != std::string::npos);
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#LED,gpio,24,0\n");  // Protects future BL1532MSOP SEL GPIO24
  assert(hal.uart_lines_[0].find(",LED,err,gpio*") != std::string::npos);
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#LED,ws2812,27\n");
  assert(hal.uart_lines_[0].find(",LED,err,gpio*") != std::string::npos);
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#LED,none,1\n");
  assert(hal.uart_lines_[0].find(",LED,err,gpio*") != std::string::npos);
  assert(hal.led_save_calls_ == saves_before_lock);
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#LED,none\n");
  assert(hal.uart_lines_[0].find(",LED,ok,*") != std::string::npos);
  assert(hal.saved_led_.kind == LedKind::None && hal.saved_led_.gpio == -1);
#else
  sendStr(eng, Origin::Uart, "#LED,gpio,2,1\n");
  assert(hal.uart_lines_[0].find(",LED,ok,*") != std::string::npos);
  assert(hal.saved_led_.gpio == 2 && hal.saved_led_.active_low);
#endif

  // Verify valid *hh #STOP executes cleanly
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, appendIndependentQmXor("#STOP"));
  assert(!eng.qm().isRunning());
  assert(hal.uart_lines_[0].find(",STOP,ok,*") != std::string::npos);

  // Restart and verify 30s host silence stops scan with @L
  sendStr(eng, Origin::Uart, "#START\n");
  assert(eng.qm().isRunning());

  // 30s host silence stops scan with @L
  hal.clearOutputs();
  hal.now_ms_ += 31000;
  eng.tick();
  assert(!eng.qm().isRunning());
  bool found_timeout_log = false;
  for (const auto& l : hal.uart_lines_) {
    if (l.rfind("@L,", 0) == 0 && l.find("host timeout: stopped*") != std::string::npos) {
      found_timeout_log = true;
    }
  }
  assert(found_timeout_log);

  // #BOOTLOADER & #REBOOT
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "#BOOTLOADER\n");
  assert(hal.bootloader_requested_);
  assert(hal.uart_lines_[0].find(",BOOTLOADER,ok,*") != std::string::npos);
}

// 6. M5PORKCHOP / OnePork JanusHog protocol
void test_porkchop_janus_hog() {
  MockHal hal;
  const uint8_t b1[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01};
  const uint8_t b2[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x02};
  const uint8_t b3[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x03};
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "Cafe\"24", 1, -55, AuthMode::Wpa2Psk));
  hal.canned_aps_.push_back(MockHal::makeAp(b2, "Office5G", 36, -63, AuthMode::Wpa2Wpa3Psk));
  hal.canned_aps_.push_back(MockHal::makeAp(b3, "DfsPork", 100, -72, AuthMode::Wpa2Psk));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  sendStr(eng, Origin::Uart, "ping\n");
  assert(containsExact(hal.uart_lines_, "pong\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "pork_caps\n");
  assert(containsExact(hal.uart_lines_, "pork_caps|proto=1|file_get=0|gps=0|fw=c5-companion\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "scan_networks\n");
  assert(containsExact(hal.uart_lines_, "WiFi scan completed\n"));
  // End-to-end DFS ch100 must only be scanned in passive pass
  assert(hal.recorded_scans_.size() == 2);
  assert(!hal.recorded_scans_[0].req.passive);
  assert((hal.recorded_scans_[0].req.bitmap.ghz_5_channels & channel5gMaskForChannel(100)) == 0UL);
  assert(hal.recorded_scans_[1].req.passive);
  assert((hal.recorded_scans_[1].req.bitmap.ghz_5_channels & channel5gMaskForChannel(100)) != 0UL);

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "show_scan_results\n");
  assert(hal.uart_lines_.size() == 4);
  assert(hal.uart_lines_[0] == "\"1\",\"Cafe 24\",\"Unknown\",\"DE:AD:BE:EF:00:01\",\"1\",\"WPA2_PSK\",\"-55\",\"2.4GHz\"\n");
  assert(hal.uart_lines_[1] == "\"2\",\"Office5G\",\"Unknown\",\"DE:AD:BE:EF:00:02\",\"36\",\"WPA2_WPA3_PSK\",\"-63\",\"5GHz\"\n");
  assert(hal.uart_lines_[2] == "\"3\",\"DfsPork\",\"Unknown\",\"DE:AD:BE:EF:00:03\",\"100\",\"WPA2_PSK\",\"-72\",\"5GHz\"\n");
  assert(hal.uart_lines_[3] == "Scan results printed\n");

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "channel_view\n");
  assert(hal.uart_lines_.front() == "channel_view_start\n");
  assert(containsExact(hal.uart_lines_, "band:24\n"));
  assert(containsExact(hal.uart_lines_, "ch1:1\n"));
  assert(containsExact(hal.uart_lines_, "band:5\n"));
  assert(containsExact(hal.uart_lines_, "ch36:1\n"));
  assert(hal.uart_lines_.back() == "channel_view_end\n");

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "stop\n");
  assert(containsExact(hal.uart_lines_, "Stop command received\n"));
}

// 7. C5+ CC0 neutral protocol (TSV + JSONL + QUIET)
void test_c5_plus_protocol() {
  MockHal hal;
  const uint8_t b1[6] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55};
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "Bruce5G", 149, -58, AuthMode::Wpa2Psk));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  sendStr(eng, Origin::Uart, "C5+HELLO\n");
  assert(containsExact(hal.uart_lines_, "@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "C5+SCAN 5G\n");
  assert(containsExact(hal.uart_lines_, "@AP\t00:11:22:33:44:55\t149\t-58\tWPA2\tBruce5G\n"));
  assert(containsExact(hal.uart_lines_, "@DONE\t1\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "C5+JSON 1\n");
  assert(containsPrefix(hal.uart_lines_, "{\"type\":\"ok\",\"cmd\":\"JSON\",\"value\":1}"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "C5+SCAN 5G\n");
  assert(containsExact(hal.uart_lines_,
      "{\"type\":\"ap\",\"bssid\":\"00:11:22:33:44:55\",\"ch\":149,\"rssi\":-58,\"enc\":\"WPA2\",\"ssid\":\"Bruce5G\"}\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "C5+QUIET\nC5+QUIET\n");
  assert(hal.uart_lines_.size() == 1);
  assert(!hal.isUartTxAttached());
}

// 8. Marauder-Lite recon subset & offensive refusal
void test_marauder_lite() {
  MockHal hal;
  const uint8_t b1[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "TestNet", 11, -60, AuthMode::Open));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  sendStr(eng, Origin::Usb, "scanall\n");
  assert(containsExact(hal.usb_lines_, "Scan complete: 1 APs found\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "list -a\n");
  assert(containsExact(hal.usb_lines_, "[0] Ch:11 RSSI:-60 12:34:56:78:9A:BC OPEN TestNet\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "channel -s 36\n");
  assert(containsExact(hal.usb_lines_, "Channel set: 36\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "sniffbeacon\n");
  assert(hal.promiscuous_enabled_ && hal.promiscuous_ch_ == 36);
  assert(eng.radio().isEspNowPaused());

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "stopscan\n");
  assert(!hal.promiscuous_enabled_);
  assert(!eng.radio().isEspNowPaused());

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "attack -t deauth\n");
  assert(containsExact(hal.usb_lines_, std::string(C5C_MARAUDER_HINT) + "\n"));
#if !C5C_BRAND_SCOUT_CAP
  assert(hal.usb_lines_[0].find("pingequa") == std::string::npos);
#endif

  // Cross-protocol switch from Marauder sniffbeacon to Evil PING must disable promiscuous mode
  sendStr(eng, Origin::Usb, "sniffbeacon\n");
  assert(hal.promiscuous_enabled_);
  sendStr(eng, Origin::Usb, "PING\n");
  assert(!hal.promiscuous_enabled_);
  assert(!eng.marauder().isActive());

  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "clearlist\n");
  assert(eng.radio().apCount() == 0);
}

// 9. RadioCore static 256-slot LRU eviction & passive-only regulatory fence
void test_radio_core_256_lru_and_dfs_fence() {
  MockHal hal;
  RadioCore rc(hal, hal);
  rc.reset();

  // Verify regulatory fence: ch 12-14, 52-144, 169-177 MUST NEVER enter active bitmap
  const CountryRule* jp = findCountryRule("JP");
  assert(jp != nullptr);
  ChannelBitmap req_all;
  req_all.ghz_2_channels = 0x7FFEU;       // ch 1..14
  req_all.ghz_5_channels = 0x1FFFFFFEU;   // ch 36..177
  ChannelBitmap act, pas;
  RadioCore::splitActivePassive(req_all, *jp, act, pas);

  // Active 2G must exclude ch12,13,14
  assert((act.ghz_2_channels & ((1U << 12) | (1U << 13) | (1U << 14))) == 0U);
  assert((pas.ghz_2_channels & ((1U << 12) | (1U << 13) | (1U << 14))) ==
         ((1U << 12) | (1U << 13) | (1U << 14)));
  // Active 5G must exclude DFS 52..144 (bits 5..20) and 169..177 (bits 26..28)
  assert((act.ghz_5_channels & 0x1C1FFFE0UL) == 0UL);
  // Passive 5G must contain DFS 52..144
  assert((pas.ghz_5_channels & channel5gMaskForChannel(52)) != 0UL);
  assert((pas.ghz_5_channels & channel5gMaskForChannel(144)) != 0UL);

  // Fill 256 unique APs + insert 257th -> LRU evicts oldest
  for (int i = 0; i < 256; ++i) {
    uint8_t b[6] = {0x02, 0x00, 0x00, 0x00, static_cast<uint8_t>(i >> 8), static_cast<uint8_t>(i & 0xFF)};
    auto obs = MockHal::makeAp(b, "AP", 6, -70);
    obs.seen_ms = static_cast<uint32_t>(1000 + i * 10);
    bool is_new = false;
    int idx = rc.upsertObservation(obs, &is_new);
    assert(idx == i && is_new);
  }
  assert(rc.apCount() == 256);

  uint8_t b_extra[6] = {0x02, 0xFF, 0x00, 0x00, 0x00, 0x01};
  auto obs_extra = MockHal::makeAp(b_extra, "AP_NEW", 36, -50);
  obs_extra.seen_ms = 50000;
  int evicted_slot = rc.upsertObservation(obs_extra);
  assert(evicted_slot == 0);  // Slot 0 had oldest seen_ms=1000
  assert(rc.apCount() == 256);
  assert(memcmp(rc.slot(0).bssid, b_extra, 6) == 0);
}

// 10. Background ESP-NOW 124B broadcast runs when idle and pauses while QM/Marauder active
void test_espnow_background_arbitration() {
  MockHal hal;
  const uint8_t b1[6] = {0xAA, 0x11, 0x22, 0x33, 0x44, 0x55};
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "BgAp", 36, -52, AuthMode::Wpa2Psk));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  // Idle -> sliced tick scans <=3 channels per pass (never blocking full 38 channels)
  sendStr(eng, Origin::Usb, "CHAN SET 36\n");
  hal.clearOutputs();
  hal.now_ms_ += 1500;
  eng.tick();
  assert(hal.recorded_scans_.size() == 1);
  assert(hal.recorded_espnow_.size() == 1);
  assert(hal.recorded_espnow_[0].ch == 1);
  assert(strcmp(hal.recorded_espnow_[0].msg.bssid, "AA:11:22:33:44:55") == 0);
  assert(hal.recorded_espnow_[0].msg.channel == 36);
  assert(hal.recorded_espnow_[0].msg.rssi == -52);

  // Verify default 38-channel background tick only scans <=3 channels in one call
  sendStr(eng, Origin::Usb, "BAND ALL\n");
  hal.clearOutputs();
  hal.now_ms_ += 1500;
  eng.tick();
  assert(hal.recorded_scans_.size() == 1);
  uint16_t m2 = hal.recorded_scans_[0].req.bitmap.ghz_2_channels & 0x7FFEU;
  int bits_scanned = 0;
  for (int b = 1; b <= 14; ++b) {
    if (m2 & (1U << b)) bits_scanned++;
  }
  assert(bits_scanned >= 1 && bits_scanned <= 3);

  // Start QM -> ESP-NOW paused immediately
  hal.clearOutputs();
  sendStr(eng, Origin::Usb, "#START\n");
  assert(eng.qm().isRunning());
  assert(eng.radio().isEspNowPaused());
  hal.now_ms_ += 2000;
  eng.tick();
  assert(hal.recorded_espnow_.empty());

  // Cross-protocol Evil QUIET stops QM session and allows ESP-NOW to resume
  sendStr(eng, Origin::Usb, "QUIET\n");
  assert(!eng.qm().isRunning());
  assert(!eng.qm().isSessionActive());
  assert(!eng.radio().isEspNowPaused());
  sendStr(eng, Origin::Usb, "CHAN SET 36\n");
  hal.clearOutputs();
  hal.now_ms_ += 16000;
  eng.tick();
  assert(hal.recorded_espnow_.size() == 1);
}

void test_boot_rf_recal_self_heal_and_guards() {
  const uint8_t b2g[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x06};
  const uint8_t b5g[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x36};

  // Case 1: Initial dual-band 0 AP -> stop radio -> erasePhyCalData() -> restart + applyCountry -> rescan recovers APs
  {
    MockHal hal;
    hal.post_recal_aps_.push_back(MockHal::makeAp(b2g, "Heal2G", 6, -55));
    hal.post_recal_aps_.push_back(MockHal::makeAp(b5g, "Heal5G", 36, -61));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();
    const int off_before = hal.radio_power_off_calls_;
    const int on_before = hal.radio_power_on_calls_;
    const int cc_before = hal.apply_country_calls_;

    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());
    SweepStats st = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(!st.had_error);
    assert(st.observed_count == 2U);
    assert(hal.erase_phy_cal_calls_ == 1);
    assert(hal.erase_phy_called_while_radio_off_);
    assert(hal.radio_power_off_calls_ == off_before + 1);
    assert(hal.radio_power_on_calls_ == on_before + 1);
    assert(hal.apply_country_calls_ == cc_before + 1);
    assert(hal.radio_enabled_);
    assert(!hal.reboot_requested_);
    assert(eng.radio().rfRecalAttempted());
    assert(eng.radio().everObservedAp());
    assert(eng.radio().rfRecalState() == RfRecalState::Recovered);

    // INFO must expose rfRecal: recovered
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "INFO\n");
    assert(containsExact(hal.usb_lines_, "rfRecal: recovered\n"));

    // Later empty dual-band sweep after clearing AP table MUST NOT erase PHY again
    eng.radioMut().clearApTable();
    hal.canned_aps_.clear();
    SweepStats st2 = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(!st2.had_error && st2.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 1);
  }

  // Case 2: Shielded room / dead RF (rescan still 0 AP) -> max 1 erase, PendingReboot, NEVER auto-reboots USB-CDC
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());

    SweepStats st1 = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(!st1.had_error && st1.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 1);
    assert(!hal.reboot_requested_);
    assert(eng.radio().rfRecalState() == RfRecalState::PendingReboot);

    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "INFO\n");
    assert(containsExact(hal.usb_lines_, "rfRecal: pending_reboot\n"));

    // Repeated dual-band 0-AP sweeps must never wear flash NVS again
    for (int i = 0; i < 3; ++i) {
      SweepStats stn = eng.radioMut().runSweep(dual, 30, 60, 100, true);
      assert(!stn.had_error && stn.observed_count == 0U);
    }
    assert(hal.erase_phy_cal_calls_ == 1);
  }

  // Case 3: Single-band (2G-only or 5G-only) 0 AP must NEVER trigger recalibration; subsequent dual-band 0 AP triggers once
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const ChannelBitmap bm2 = RadioCore::bitmapForBand(BandMode::Band2G, eng.radio().currentCountry());
    const ChannelBitmap bm5 = RadioCore::bitmapForBand(BandMode::Band5G, eng.radio().currentCountry());
    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());

    SweepStats s2 = eng.radioMut().runSweep(bm2, 30, 60, 100, true);
    SweepStats s5 = eng.radioMut().runSweep(bm5, 30, 60, 100, true);
    assert(!s2.had_error && s2.observed_count == 0U);
    assert(!s5.had_error && s5.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 0);
    assert(eng.radio().rfRecalState() == RfRecalState::None);

    SweepStats sd = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(!sd.had_error && sd.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 1);
    assert(eng.radio().rfRecalState() == RfRecalState::PendingReboot);
  }

  // Case 4: Once ANY AP has been observed since boot (even via single-band), later dual-band 0 AP must NEVER erase PHY
  {
    MockHal hal;
    hal.canned_aps_.push_back(MockHal::makeAp(b2g, "SeenOnce", 6, -50));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const ChannelBitmap bm2 = RadioCore::bitmapForBand(BandMode::Band2G, eng.radio().currentCountry());
    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());

    SweepStats s1 = eng.radioMut().runSweep(bm2, 30, 60, 100, true);
    assert(s1.observed_count == 1U);
    assert(eng.radio().everObservedAp());

    eng.radioMut().clearApTable();
    hal.canned_aps_.clear();
    SweepStats s2 = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(!s2.had_error && s2.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 0);
    assert(eng.radio().rfRecalState() == RfRecalState::None);
  }

  // Case 5: Scan hardware error must NOT trigger PHY NVS erase
  {
    MockHal hal;
    hal.scan_error_ = true;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());

    SweepStats st = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(st.had_error);
    assert(hal.erase_phy_cal_calls_ == 0);
    assert(eng.radio().rfRecalState() == RfRecalState::None);
  }

  // Case 6: NVS erase failure reports EraseError, restores radio power, and never retries
  {
    MockHal hal;
    hal.erase_phy_cal_ok_ = false;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());

    SweepStats st = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(!st.had_error && st.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 1);
    assert(hal.radio_enabled_);
    assert(eng.radio().rfRecalState() == RfRecalState::EraseError);

    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "INFO\n");
    assert(containsExact(hal.usb_lines_, "rfRecal: erase_err\n"));

    SweepStats st2 = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(st2.observed_count == 0U);
    assert(hal.erase_phy_cal_calls_ == 1);
  }

  // Case 7: Radio stop failure aborts recalibration without touching PHY NVS and surfaces had_error
  {
    MockHal hal;
    hal.radio_power_off_ok_ = false;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    const ChannelBitmap dual = RadioCore::bitmapForBand(BandMode::All, eng.radio().currentCountry());

    SweepStats st = eng.radioMut().runSweep(dual, 30, 60, 100, true);
    assert(st.had_error);
    assert(hal.erase_phy_cal_calls_ == 0);
    assert(eng.radio().rfRecalState() == RfRecalState::EraseError);
  }
}

void test_async_nonblocking_scan_and_millisecond_interrupt() {
  const uint8_t b1[6] = {0xAA, 0x10, 0x20, 0x30, 0x40, 0x01};
  const uint8_t b2[6] = {0xAA, 0x10, 0x20, 0x30, 0x40, 0x02};

  // Case 1: C5+SCAN dual-phase async sweep stays non-blocking while PING/C5+HELLO respond immediately
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "Async2G", 6, -55, AuthMode::Wpa2Psk));
    hal.canned_aps_.push_back(MockHal::makeAp(b2, "AsyncDFS", 100, -63, AuthMode::Wpa3Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "STOP\n");  // Isolate foreground C5+SCAN from background Evil
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "C5+SCAN\n");
    assert(eng.radio().isSweepInProgress());
    assert(hal.async_start_calls_ == 1);
    assert(hal.usb_lines_.empty());  // Must NOT block or emit premature results
    assert(eng.arbiter().currentOwner() == ProtocolId::C5Plus);

    // Mid-sweep: PING and C5+HELLO respond immediately without interrupting the active scan
    hal.now_ms_ += 4;
    sendStr(eng, Origin::Usb, "PING\n");
    sendStr(eng, Origin::Usb, "C5+HELLO\n");
    assert(containsPrefix(hal.usb_lines_, "PONG "));
    assert(containsPrefix(hal.usb_lines_, "@OK\tC5P\t1.0\tESP32-C5\t2G,5G"));
    assert(eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ == 0);

    // Phase 1 (active) finishes -> automatically launches Phase 2 (DFS passive)
    hal.now_ms_ += 120;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(hal.async_start_calls_ == 2);
    assert(!containsPrefix(hal.usb_lines_, "@DONE\t"));

    // Phase 2 (passive) finishes -> emits both APs + @DONE and releases OneShotScan lease
    hal.now_ms_ += 240;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(!eng.radio().isSweepInProgress());
    assert(containsSubstr(hal.usb_lines_, "Async2G"));
    assert(containsSubstr(hal.usb_lines_, "AsyncDFS"));
    assert(containsExact(hal.usb_lines_, "@DONE\t2\n"));
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
  }

  // Case 2: Millisecond STOP interrupts across Evil SCAN, C5+SCAN, Porkchop, and Marauder scanall
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "AbortMe", 1, -50, AuthMode::Wpa2Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();

    // 2a. Evil SCAN interrupted by STOP (with mid-scan PING)
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "SCAN\n");
    assert(containsExact(hal.usb_lines_, "Manual scan requested.\n"));
    assert(!containsSubstr(hal.usb_lines_, "Scan list"));
    assert(eng.radio().isSweepInProgress());

    sendStr(eng, Origin::Usb, "PING\n");
    assert(containsPrefix(hal.usb_lines_, "PONG "));
    sendStr(eng, Origin::Usb, "STOP\n");
    assert(containsExact(hal.usb_lines_, "Scan STOP\n"));
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ == 1);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
    hal.now_ms_ += 500;
    eng.tick();
    assert(!containsSubstr(hal.usb_lines_, "AbortMe"));

    // 2b. C5+SCAN interrupted by C5+STOP
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "C5+SCAN\n");
    assert(eng.radio().isSweepInProgress());
    sendStr(eng, Origin::Usb, "C5+STOP\n");
    assert(containsExact(hal.usb_lines_, "@OK\tSTOP\n"));
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ == 2);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
    eng.tick();
    assert(!containsPrefix(hal.usb_lines_, "@DONE\t"));

    // 2c. Porkchop scan_networks: mid-scan ping & show_scan_results ("Scan still in progress..."), then stop aborts
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "scan_networks\n");
    assert(eng.radio().isSweepInProgress());
    sendStr(eng, Origin::Usb, "ping\n");
    assert(containsExact(hal.usb_lines_, "pong\n"));
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "show_scan_results\n");
    assert(containsExact(hal.usb_lines_, "Scan still in progress...\n"));
    assert(!containsExact(hal.usb_lines_, "Scan results printed\n"));
    assert(eng.radio().isSweepInProgress());
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "stop\n");
    assert(containsExact(hal.usb_lines_, "Stop command received\n"));
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ == 3);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
    eng.tick();
    assert(!containsExact(hal.usb_lines_, "WiFi scan completed\n"));
    // After abort, scan_pending_ must be cleared so show_scan_results returns cleanly
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "show_scan_results\n");
    assert(!containsExact(hal.usb_lines_, "Scan still in progress...\n"));
    assert(containsExact(hal.usb_lines_, "Scan results printed\n"));

    // 2c-uart. Porkchop UART1 async full lifecycle: mid-scan busy (Phase 1 & 2) -> onTick() complete -> CSV printed
    hal.clearOutputs();
    sendStr(eng, Origin::Uart, "scan_networks\n");
    assert(eng.radio().isSweepInProgress());
    sendStr(eng, Origin::Uart, "show_scan_results\n");
    assert(containsExact(hal.uart_lines_, "Scan still in progress...\n"));
    assert(!containsExact(hal.uart_lines_, "Scan results printed\n"));
    // Phase 1 (active) finishes -> transitions to Phase 2 (passive), still in progress
    hal.clearOutputs();
    hal.now_ms_ += 200;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    sendStr(eng, Origin::Uart, "show_scan_results\n");
    assert(containsExact(hal.uart_lines_, "Scan still in progress...\n"));
    assert(!containsExact(hal.uart_lines_, "Scan results printed\n"));
    // Phase 2 (passive) finishes -> onTick() emits "WiFi scan completed" and clears scan_pending_
    hal.clearOutputs();
    hal.now_ms_ += 240;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(!eng.radio().isSweepInProgress());
    assert(containsExact(hal.uart_lines_, "WiFi scan completed\n"));
    hal.clearOutputs();
    sendStr(eng, Origin::Uart, "show_scan_results\n");
    assert(!containsExact(hal.uart_lines_, "Scan still in progress...\n"));
    assert(containsPrefix(hal.uart_lines_, "\"1\",\"AbortMe\""));
    assert(containsExact(hal.uart_lines_, "Scan results printed\n"));

    // 2c-bg. If another protocol (e.g. Evil background sweep or C5+ scan) starts sweeping after
    // Porkchop released its lease, Porkchop's show_scan_results must still print cached CSV results.
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "C5+SCAN\n");
    assert(eng.radio().isSweepInProgress());
    assert(!eng.radio().isSweepOwnedBy(ProtocolId::Porkchop));
    sendStr(eng, Origin::Uart, "show_scan_results\n");
    assert(!containsExact(hal.uart_lines_, "Scan still in progress...\n"));
    assert(containsExact(hal.uart_lines_, "Scan results printed\n"));
    // Complete C5+ scan cleanly so downstream abort counters remain untouched.
    hal.now_ms_ += 200;
    hal.completeAsyncScanNow(true);
    eng.tick();
    hal.now_ms_ += 240;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(!eng.radio().isSweepInProgress());

    // 2d. Marauder scanall interrupted by stopscan
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "scanall\n");
    assert(eng.radio().isSweepInProgress());
    assert(eng.activeSessionProtocol() == ProtocolId::MarauderLite);
    sendStr(eng, Origin::Usb, "stopscan\n");
    assert(containsExact(hal.usb_lines_, "Stopping WiFi\n"));
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ == 4);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
    assert(eng.activeSessionProtocol() == ProtocolId::None);
    eng.tick();
    assert(!containsPrefix(hal.usb_lines_, "Scan complete:"));
  }

  // Case 3: QM #START async sweep emits 2s @S status mid-sweep and aborts immediately on cross-protocol switch
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "QmAsyncAP", 36, -61, AuthMode::Wpa2Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "#HELLO\n");
    sendStr(eng, Origin::Usb, "#START\n");
    hal.now_ms_ += 60;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);

    // 2.1s later while scan is still running: @S heartbeat must still emit on schedule
    hal.clearOutputs();
    hal.now_ms_ += 2100;
    eng.tick();
    assert(containsPrefix(hal.usb_lines_, "@S,"));
    assert(eng.radio().isSweepInProgress());

    // Cross-protocol command (Evil PING) immediately aborts QM async scan and exits session
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "PING\n");
    assert(containsPrefix(hal.usb_lines_, "PONG "));
    assert(eng.activeSessionProtocol() == ProtocolId::None);
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ >= 1);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
  }

  // Case 4: Background Evil async slice is preempted by C5+SCAN and resumes after release
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "BgAp", 1, -52, AuthMode::Wpa2Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "CHAN SET 1,6\n");
    hal.clearOutputs();

    // Start background Evil async slice
    hal.now_ms_ += 1200;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.radio().sweepOwner() == ProtocolId::EvilUart);
    assert(eng.arbiter().currentOwner() == ProtocolId::EvilUart);
    assert(eng.arbiter().currentPriority() == RadioPriority::Background);

    // Higher-priority C5+SCAN preempts background Evil slice immediately
    const int aborts_before = hal.async_abort_calls_;
    sendStr(eng, Origin::Usb, "C5+SCAN 2G\n");
    assert(hal.async_abort_calls_ == aborts_before + 1);
    assert(eng.radio().sweepOwner() == ProtocolId::C5Plus);
    assert(eng.arbiter().currentOwner() == ProtocolId::C5Plus);
    assert(eng.arbiter().currentPriority() == RadioPriority::OneShotScan);

    // Complete C5+SCAN 2G (active + passive ch12-14 if applicable -> drain until idle)
    for (int step = 0; step < 4 && eng.radio().isSweepInProgress(); ++step) {
      hal.now_ms_ += 100;
      hal.completeAsyncScanNow(true);
      eng.tick();
    }
    assert(containsExact(hal.usb_lines_, "@DONE\t1\n"));
    assert(eng.arbiter().currentOwner() == ProtocolId::None);

    // Background Evil resumes on subsequent tick and broadcasts ESP-NOW once its async slice completes
    hal.now_ms_ += 1200;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.radio().sweepOwner() == ProtocolId::EvilUart);
    hal.now_ms_ += 100;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(!hal.recorded_espnow_.empty());
  }

  // Case 5: Async dual-band 0-AP triggers OC5-CORE-01 PHY recalibration + async rescan -> Recovered
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.post_recal_aps_.push_back(MockHal::makeAp(b1, "Recal2G", 6, -54, AuthMode::Wpa2Psk));
    hal.post_recal_aps_.push_back(MockHal::makeAp(b2, "Recal5G", 100, -62, AuthMode::Wpa3Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "STOP\n");
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "C5+SCAN\n");
    assert(eng.radio().isSweepInProgress());

    // Pass 1 Active (0 APs) -> Pass 1 Passive (0 APs) -> erasePhyCalData() -> RecalActive -> RecalPassive
    hal.now_ms_ += 100;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(hal.erase_phy_cal_calls_ == 0);

    hal.now_ms_ += 200;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(hal.erase_phy_cal_calls_ == 1);
    assert(hal.erase_phy_called_while_radio_off_);
    assert(eng.radio().isSweepInProgress());  // RecalActive in flight

    hal.now_ms_ += 100;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(eng.radio().isSweepInProgress());  // RecalPassive in flight

    hal.now_ms_ += 200;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(!eng.radio().isSweepInProgress());
    assert(eng.radio().rfRecalState() == RfRecalState::Recovered);
    assert(containsSubstr(hal.usb_lines_, "Recal2G"));
    assert(containsSubstr(hal.usb_lines_, "Recal5G"));
    assert(containsExact(hal.usb_lines_, "@DONE\t2\n"));
  }

  // Case 6: Watchdog timeout (15s) aborts stuck async phase cleanly and releases lease
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "STOP\n");
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "C5+SCAN 2G\n");
    assert(eng.radio().isSweepInProgress());

    // Advance past 15s watchdog for every phase without ever completing hardware scan
    for (int step = 0; step < 3 && eng.radio().isSweepInProgress(); ++step) {
      hal.now_ms_ += RadioCore::kAsyncScanPhaseTimeoutMs + 100U;
      eng.tick();
    }
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ >= 1);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
    assert(containsExact(hal.usb_lines_, "@DONE\t0\n"));
  }

  // Case 7: Radio-Off 5s idle standby MUST NOT power off Wi-Fi while an async sweep is in progress
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "STOP\n");  // Disable background Evil
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "C5+SCAN\n");
    assert(eng.radio().isSweepInProgress());
    hal.now_ms_ += kC5cRadioIdleOffMs + 1500U;
    eng.tick();
    assert(hal.radio_enabled_);
    assert(eng.radio().isRadioPowered());
    assert(eng.radio().isSweepInProgress());
  }

  // Case 8: Marauder wardrive async sweep emits WD| lines and aborts cleanly on stopscan
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "WdTarget", 6, -48, AuthMode::Wpa2Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "wardrive\n");
    assert(containsExact(hal.usb_lines_, "Starting Dual-Band Wardrive\n"));
    eng.tick();
    assert(eng.radio().isSweepInProgress());

    for (int step = 0; step < 3 && eng.radio().isSweepInProgress(); ++step) {
      hal.now_ms_ += 100;
      hal.completeAsyncScanNow(true);
      eng.tick();
    }
    assert(containsPrefix(hal.usb_lines_, "WD|AA:10:20:30:40:01|6|-48|WPA2"));

    // Next wardrive cycle starts after 1500ms, then stopscan interrupts immediately
    hal.now_ms_ += 1600;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    sendStr(eng, Origin::Usb, "stopscan\n");
    assert(!eng.radio().isSweepInProgress());
    assert(hal.async_abort_calls_ >= 1);
    assert(eng.arbiter().currentOwner() == ProtocolId::None);
  }

  // Case 9: Regression for BLOCK-2 — START/QUIET (request_bg_resume) must NOT drop active Background lease
  // and same-protocol Evil SCAN must cleanly upgrade Background -> OneShotScan
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "BgStable", 1, -50, AuthMode::Wpa2Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "CHAN SET 1,6\n");
    hal.clearOutputs();

    hal.now_ms_ += 1200;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.arbiter().currentOwner() == ProtocolId::EvilUart);
    assert(eng.arbiter().currentPriority() == RadioPriority::Background);

    // Issuing START and QUIET (both set request_bg_resume=true) must preserve the in-flight Background lease
    sendStr(eng, Origin::Usb, "START\n");
    sendStr(eng, Origin::Usb, "QUIET\n");
    assert(eng.arbiter().currentOwner() == ProtocolId::EvilUart);
    assert(eng.arbiter().currentPriority() == RadioPriority::Background);
    assert(eng.radio().isSweepInProgress());

    // Background slice finishes cleanly and broadcasts ESP-NOW
    hal.now_ms_ += 100;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(!hal.recorded_espnow_.empty());

    // Next background slice in flight -> same-protocol Evil SCAN upgrades lease to OneShotScan
    hal.now_ms_ += 1200;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.arbiter().currentPriority() == RadioPriority::Background);
    const int aborts_before = hal.async_abort_calls_;
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "SCAN\n");
    assert(hal.async_abort_calls_ == aborts_before + 1);
    assert(eng.arbiter().currentOwner() == ProtocolId::EvilUart);
    assert(eng.arbiter().currentPriority() == RadioPriority::OneShotScan);
    assert(containsExact(hal.usb_lines_, "Manual scan requested.\n"));

    hal.now_ms_ += 100;
    hal.completeAsyncScanNow(true);
    eng.tick();
    assert(containsSubstr(hal.usb_lines_, "BgStable"));
  }

  // Case 10: Regression for WARN-1 — USB 5s disconnect standby must NOT kill in-flight UART1 async scan,
  // and UART1 C5+SCAN blocks 30s idle QUIET_HIZ until done (while C5+QUIET aborts cleanly)
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    hal.canned_aps_.push_back(MockHal::makeAp(b1, "UartSurvive", 6, -57, AuthMode::Wpa2Psk));
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "STOP\n");  // Also sets usb_host_seen_ = true
    hal.clearOutputs();

    // Start async C5+SCAN from UART1, then unplug USB for >5s
    sendStr(eng, Origin::Uart, "C5+SCAN 2G\n");
    assert(eng.radio().isSweepInProgress());
    assert(eng.radio().sweepPort() == kPortUart1);
    assert(hal.uart_tx_attached_);

    hal.usb_host_connected_ = false;
    eng.tick();  // Starts disconnect timer
    hal.now_ms_ += kC5cRadioIdleOffMs + 500U;
    eng.tick();  // Triggers usb_closed_standby_, MUST NOT abort UART1 scan or power off radio
    assert(eng.isUsbClosedStandby());
    assert(eng.radio().isSweepInProgress());
    assert(eng.radio().sweepPort() == kPortUart1);
    assert(hal.radio_enabled_);

    // Complete UART1 scan -> emits @DONE to UART1 intact
    for (int step = 0; step < 3 && eng.radio().isSweepInProgress(); ++step) {
      hal.now_ms_ += 100;
      hal.completeAsyncScanNow(true);
      eng.tick();
    }
    assert(containsSubstr(hal.uart_lines_, "UartSurvive"));
    assert(containsExact(hal.uart_lines_, "@DONE\t1\n"));

    // UART1 C5+SCAN asserts blocksIdleQuiet() across phases, and C5+QUIET aborts cleanly with zero trailing @DONE
    hal.clearOutputs();
    sendStr(eng, Origin::Uart, "C5+SCAN\n");
    assert(eng.radio().isSweepInProgress());
    assert(eng.c5p().blocksIdleQuiet());
    hal.now_ms_ += 12000U;
    hal.completeAsyncScanNow(true);  // Active phase completes at +12s -> launches Passive phase
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.c5p().blocksIdleQuiet());
    assert(hal.uart_tx_attached_);
    hal.now_ms_ += 12000U;           // Total +24s (<15s in Passive phase)
    eng.tick();
    assert(hal.uart_tx_attached_);
    sendStr(eng, Origin::Uart, "C5+QUIET\n");
    assert(containsExact(hal.uart_lines_, "@OK\tQUIET\n"));
    assert(!hal.uart_tx_attached_);
    assert(!eng.c5p().blocksIdleQuiet());
    assert(!eng.radio().isSweepInProgress());
    eng.tick();
    assert(!containsPrefix(hal.uart_lines_, "@DONE\t"));
  }

  // Case 11: Regression for WARN-2 — #HELLO + #PLAN aborts preempted background Evil slice before setCountry,
  // and failed applyCountry keeps country_dirty_=true for automatic retry on ensureRadioAwake()
  {
    MockHal hal;
    hal.async_scan_mode_ = true;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    hal.now_ms_ += 1200;
    eng.tick();
    assert(eng.radio().isSweepInProgress());
    assert(eng.radio().sweepOwner() == ProtocolId::EvilUart);

    const int aborts_before = hal.async_abort_calls_;
    sendStr(eng, Origin::Usb, "#HELLO\n");
    sendStr(eng, Origin::Usb, "#PLAN,1,JP,00003FFE,00000000,30,80,110,0\n");
    assert(hal.async_abort_calls_ >= aborts_before + 1);
    assert(!eng.radio().isSweepInProgress());
    assert(strcmp(eng.radio().currentCountry().cc, "JP") == 0);

    // If applyCountry fails once, country_dirty_ stays latched so ensureRadioAwake() retries automatically
    hal.apply_country_ok_ = false;
    assert(!eng.radioMut().setCountry("DE"));
    const int calls_after_fail = hal.apply_country_calls_;
    hal.apply_country_ok_ = true;
    assert(eng.radioMut().ensureRadioAwake());
    assert(hal.apply_country_calls_ == calls_after_fail + 1);
    assert(strcmp(hal.last_country_.cc, "DE") == 0);
  }
}

// Helper: build raw IEEE 802.11 Beacon frame
static std::vector<uint8_t> buildBeaconFrame(const uint8_t bssid[6],
                                             const char* ssid,
                                             uint8_t ds_ch = 0U,
                                             bool hidden_zero_ssid = false) {
  std::vector<uint8_t> f(36U, 0U);
  f[0] = 0x80U;  // Mgmt Beacon
  memset(f.data() + 4, 0xFF, 6U);
  memcpy(f.data() + 10, bssid, 6U);
  memcpy(f.data() + 16, bssid, 6U);
  if (hidden_zero_ssid) {
    f.push_back(0x00U);
    f.push_back(0x04U);
    f.insert(f.end(), 4U, 0x00U);
  } else if (ssid) {
    const size_t slen = strlen(ssid);
    f.push_back(0x00U);
    f.push_back(static_cast<uint8_t>(slen));
    f.insert(f.end(), ssid, ssid + slen);
  }
  if (ds_ch > 0U) {
    f.push_back(0x03U);
    f.push_back(0x01U);
    f.push_back(ds_ch);
  }
  return f;
}

// Helper: build raw IEEE 802.11 Probe Request frame
static std::vector<uint8_t> buildProbeReqFrame(const uint8_t src_mac[6], const char* ssid) {
  std::vector<uint8_t> f(24U, 0U);
  f[0] = 0x40U;  // Mgmt Probe Request
  memset(f.data() + 4, 0xFF, 6U);
  memcpy(f.data() + 10, src_mac, 6U);
  memset(f.data() + 16, 0xFF, 6U);
  const size_t slen = ssid ? strlen(ssid) : 0U;
  f.push_back(0x00U);
  f.push_back(static_cast<uint8_t>(slen));
  if (slen > 0U) {
    f.insert(f.end(), ssid, ssid + slen);
  }
  return f;
}

// Custom test protocol exercising ITransportHal::setPortBaudRate() via DispatchEffect
class BaudTestAdapter final : public IProtocolAdapter {
 public:
  explicit BaudTestAdapter(ITransportHal& transport)
      : transport_(transport),
        desc_{static_cast<ProtocolId>(130U), "baudtest", 5U,
              static_cast<uint8_t>(kProtoCapSession), 6U},
        active_(false) {}

  const ProtocolDescriptor& descriptor() const override { return desc_; }

  MatchResult matchLine(const char* line, size_t len, bool, PortId) const override {
    if (fmt::strStartsWith(line, len, "!BAUD ") || fmt::strEq(line, len, "!DONE")) {
      return MatchResult::Match;
    }
    return MatchResult::NoMatch;
  }

  void reset() override { active_ = false; }
  void onSessionExit() override { active_ = false; }

  void handleLine(const LineContext& ctx, DispatchEffect& effect) override {
    if (fmt::strEq(ctx.line, ctx.len, "!DONE")) {
      active_ = false;
      fmt::writeLineStr(transport_, ctx.port, "!BYE");
      return;
    }
    uint32_t baud = 0U;
    if (fmt::parseStrictUint(ctx.line + 6, &baud)) {
      active_ = true;
      char ack[48];
      snprintf(ack, sizeof(ack), "!OK BAUD %u", static_cast<unsigned>(baud));
      fmt::writeLineStr(transport_, ctx.port, ack);
      effect.request_baud_rate = baud;
    }
  }

  bool isSessionActive() const override { return active_; }

 private:
  ITransportHal&     transport_;
  ProtocolDescriptor desc_;
  bool               active_;
};

// 13. OC5-CORE-03: Real lock-free SPSC promiscuous pipeline, MarauderLite live Beacon/Probe emit,
//     250ms per-MAC throttle, burst cap, port isolation, and UART baud-rate extension + fallback
void test_promiscuous_spsc_marauder_live_sniff_and_baud_hook() {
  // Case 1: MarauderLite sniffbeacon end-to-end SPSC drain -> Beacon emit, Probe filtered, sanitize '|'
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    hal.clearOutputs();

    sendStr(eng, Origin::Usb, "channel -s 149\n");
    sendStr(eng, Origin::Usb, "sniffbeacon\n");
    assert(hal.promiscuous_enabled_ && hal.promiscuous_ch_ == 149U);
    hal.clearOutputs();

    const uint8_t bssid1[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01};
    const uint8_t bssid2[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x02};
    const uint8_t sta1[6]   = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    auto b1 = buildBeaconFrame(bssid1, "Office|5G\x01");
    auto b2 = buildBeaconFrame(bssid2, nullptr, 0U, true);
    auto p1 = buildProbeReqFrame(sta1, "ShouldIgnoreInBeaconMode");

    assert(hal.pushMockPromiscuousFrame(0x80U, 149U, -52, b1.data(), b1.size(), 2000U));
    assert(hal.pushMockPromiscuousFrame(0x40U, 149U, -60, p1.data(), p1.size(), 2005U));
    assert(hal.pushMockPromiscuousFrame(0x80U, 149U, -71, b2.data(), b2.size(), 2010U));

    // Same MAC within 250ms window must be throttled
    assert(hal.pushMockPromiscuousFrame(0x80U, 149U, -53, b1.data(), b1.size(), 2100U));
    // Same MAC after >=250ms window must be emitted again
    assert(hal.pushMockPromiscuousFrame(0x80U, 149U, -54, b1.data(), b1.size(), 2260U));

    eng.tick();
    assert(hal.usb_lines_.size() == 3U);
    assert(hal.usb_lines_[0] == "BEACON|AA:BB:CC:DD:EE:01|149|-52|Office 5G \n");
    assert(hal.usb_lines_[1] == "BEACON|AA:BB:CC:DD:EE:02|149|-71|<hidden>\n");
    assert(hal.usb_lines_[2] == "BEACON|AA:BB:CC:DD:EE:01|149|-54|Office 5G \n");
    assert(hal.uart_lines_.empty());

    // Changing channel clears stale queued frames and resets throttle cache
    assert(hal.pushMockPromiscuousFrame(0x80U, 149U, -50, b1.data(), b1.size(), 2300U));
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "channel -s 6\n");
    assert(hal.promiscuous_ch_ == 6U);
    assert(hal.promisc_ring_.size() == 0U);
    hal.clearOutputs();
    // Immediate re-emit on new channel (even within 250ms of 2260ms) succeeds because cache cleared
    assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -49, b1.data(), b1.size(), 2310U));
    eng.tick();
    assert(hal.usb_lines_.size() == 1U);
    assert(hal.usb_lines_[0] == "BEACON|AA:BB:CC:DD:EE:01|6|-49|Office 5G \n");
  }

  // Case 2: MarauderLite sniffprobe emits ProbeReq only (including <broadcast>) and ignores Beacons
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "sniffprobe\n");
    hal.clearOutputs();

    const uint8_t bssid1[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x11};
    const uint8_t sta1[6]   = {0x12, 0x34, 0x56, 0x78, 0x9A, 0x01};
    const uint8_t sta2[6]   = {0x12, 0x34, 0x56, 0x78, 0x9A, 0x02};
    auto b1 = buildBeaconFrame(bssid1, "IgnoredBeacon", 1U);
    auto p1 = buildProbeReqFrame(sta1, "HomeWiFi");
    auto p2 = buildProbeReqFrame(sta2, "");

    assert(hal.pushMockPromiscuousFrame(0x80U, 1U, -45, b1.data(), b1.size(), 3000U));
    assert(hal.pushMockPromiscuousFrame(0x40U, 1U, -63, p1.data(), p1.size(), 3005U));
    assert(hal.pushMockPromiscuousFrame(0x40U, 1U, -77, p2.data(), p2.size(), 3010U));
    eng.tick();

    assert(hal.usb_lines_.size() == 2U);
    assert(hal.usb_lines_[0] == "PROBE|12:34:56:78:9A:01|1|-63|HomeWiFi\n");
    assert(hal.usb_lines_[1] == "PROBE|12:34:56:78:9A:02|1|-77|<broadcast>\n");
  }

  // Case 3: Single tick() burst cap (16 frames/tick) & stopscan discards pending queued frames
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "sniffbeacon\n");
    hal.clearOutputs();

    for (uint8_t i = 0; i < 24U; ++i) {
      uint8_t mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, i};
      auto b = buildBeaconFrame(mac, "BurstAP", 6U);
      assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -55, b.data(), b.size(), 4000U + i));
    }
    eng.tick();
    assert(hal.usb_lines_.size() == kC5cPromiscDrainBurst);
    assert(hal.promisc_ring_.size() == 8U);

    // stopscan must disable promiscuous AND drainDiscard remaining 8 frames (zero stale leak)
    hal.clearOutputs();
    sendStr(eng, Origin::Usb, "stopscan\n");
    assert(!hal.promiscuous_enabled_);
    assert(hal.promisc_ring_.size() == 0U);
    hal.clearOutputs();
    eng.tick();
    assert(hal.usb_lines_.empty());
  }

  // Case 4: UART1 source-port isolation + QUIET_HIZ guard stops sniff cleanly when detached
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Uart, "sniffbeacon\n");
    assert(hal.uart_tx_attached_);
    assert(eng.marauder().blocksIdleQuiet());
    hal.clearOutputs();

    const uint8_t mac1[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x01};
    auto b1 = buildBeaconFrame(mac1, "UartOnly", 36U);
    assert(hal.pushMockPromiscuousFrame(0x80U, 36U, -58, b1.data(), b1.size(), 5000U));
    eng.tick();
    assert(hal.uart_lines_.size() == 1U);
    assert(hal.uart_lines_[0] == "BEACON|AA:00:00:00:00:01|36|-58|UartOnly\n");
    assert(hal.usb_lines_.empty());

    // If UART1 TX becomes detached while sniffing, incoming frame must stop cleanly & emit 0 bytes
    assert(eng.marauder().sniffFramesEmitted() == 1U);
    hal.now_ms_ += kC5cUartIdleQuietMs + 500U;
    eng.tick();
    assert(hal.uart_tx_attached_);  // blocksIdleQuiet() MUST keep UART1 attached past 30s idle

    hal.clearOutputs();
    hal.uartTxDetach();
    const uint8_t mac2[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x02};
    auto b2 = buildBeaconFrame(mac2, "MustNotEmit", 36U);
    assert(hal.pushMockPromiscuousFrame(0x80U, 36U, -58, b2.data(), b2.size(), 5100U));
    eng.tick();
    assert(hal.uart_lines_.empty());
    assert(eng.marauder().sniffFramesEmitted() == 1U);  // Early-exit guard prevented increment
    assert(!hal.promiscuous_enabled_);
    assert(!eng.marauder().isActive());

    // Cross-port hijack regression: USB sniffbeacon MUST NOT be hijacked by UART1 query/refused cmd
    sendStr(eng, Origin::Usb, "sniffbeacon\n");
    hal.clearOutputs();
    sendStr(eng, Origin::Uart, "attack -t deauth\n");
    sendStr(eng, Origin::Uart, "channel\n");
    hal.clearOutputs();
    const uint8_t mac3[6] = {0xAA, 0x00, 0x00, 0x00, 0x00, 0x03};
    auto b3 = buildBeaconFrame(mac3, "StayOnUsb", 11U);
    // Also exercise frame.channel==0 -> fallback to parsed.ds_channel (11), plus ProbeResp (0x50) filter
    std::vector<uint8_t> pr = b3;
    pr[0] = 0x50U;
    assert(hal.pushMockPromiscuousFrame(0x50U, 0U, -62, pr.data(), pr.size(), 6000U));
    assert(hal.pushMockPromiscuousFrame(0x80U, 0U, -61, b3.data(), b3.size(), 6005U));
    eng.tick();
    assert(hal.uart_lines_.empty());
    assert(hal.usb_lines_.size() == 1U);
    assert(hal.usb_lines_[0] == "BEACON|AA:00:00:00:00:03|11|-61|StayOnUsb\n");
  }

  // Case 4b: 16-slot sniff throttle LRU eviction & uint32_t timestamp wrap-around (0xFFFFFFF0 -> 0x00000010)
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    eng.begin();
    sendStr(eng, Origin::Usb, "sniffbeacon\n");
    hal.clearOutputs();

    // Fill all 16 throttle slots at t = 0xFFFFFFF0..0xFFFFFFFF
    for (uint8_t i = 0; i < 16U; ++i) {
      uint8_t mac[6] = {0x02, 0xAA, 0x00, 0x00, 0x00, i};
      auto b = buildBeaconFrame(mac, "LruAp", 6U);
      assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -55, b.data(), b.size(),
                                          0xFFFFFFF0U + static_cast<uint32_t>(i)));
    }
    eng.tick();
    assert(hal.usb_lines_.size() == 16U);

    // MAC #15 at t = 0x00000010 (delta = 17ms < 250ms across uint32_t wrap) MUST be throttled
    hal.clearOutputs();
    uint8_t mac15[6] = {0x02, 0xAA, 0x00, 0x00, 0x00, 15U};
    auto b15 = buildBeaconFrame(mac15, "LruAp", 6U);
    assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -55, b15.data(), b15.size(), 0x00000010U));
    eng.tick();
    assert(hal.usb_lines_.empty());

    // Push 17th unique MAC -> evicts oldest entry (MAC #0 at 0xFFFFFFF0) while preserving MAC #15
    uint8_t mac16[6] = {0x02, 0xAA, 0x00, 0x00, 0x00, 16U};
    auto b16 = buildBeaconFrame(mac16, "Evictor", 6U);
    assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -50, b16.data(), b16.size(), 0x00000020U));
    // MAC #0 was evicted so it emits immediately; MAC #15 is still cached so it remains throttled
    uint8_t mac0[6] = {0x02, 0xAA, 0x00, 0x00, 0x00, 0U};
    auto b0 = buildBeaconFrame(mac0, "EvictedZero", 6U);
    assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -51, b0.data(), b0.size(), 0x00000025U));
    assert(hal.pushMockPromiscuousFrame(0x80U, 6U, -52, b15.data(), b15.size(), 0x00000030U));
    eng.tick();
    assert(hal.usb_lines_.size() == 2U);
    assert(hal.usb_lines_[0] == "BEACON|02:AA:00:00:00:10|6|-50|Evictor\n");
    assert(hal.usb_lines_[1] == "BEACON|02:AA:00:00:00:00|6|-51|EvictedZero\n");
  }

  // Case 5: ITransportHal::setPortBaudRate() ASCII handshake upgrade, invalid rejection,
  //         flush-before-switch ordering, session-exit / QUIET / 30s-idle fallback to 115200
  {
    MockHal hal;
    CompanionEngine eng(hal, hal, hal);
    BaudTestAdapter baud_proto(hal);
    assert(eng.registryMut().registerAdapter(&baud_proto));
    eng.begin();
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
    assert(hal.setPortBaudRate(kPortUsb, 921600U));
    assert(!hal.setPortBaudRate(2U, 921600U));

    // Invalid baud rate (out of [9600, 2000000]) rejected without changing UART1 baud
    sendStr(eng, Origin::Uart, "!BAUD 500\n");
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
    sendStr(eng, Origin::Uart, "!BAUD 5000000\n");
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);

    // Valid ASCII handshake upgrade to 921600: ACK written & flushed BEFORE baud switch
    const int flush_before = hal.uart_flush_calls_;
    hal.clearOutputs();
    sendStr(eng, Origin::Uart, "!BAUD 921600\n");
    assert(containsExact(hal.uart_lines_, "!OK BAUD 921600\n"));
    assert(hal.portBaudRate(kPortUart1) == 921600U);
    assert(hal.uart_lines_at_last_baud_change_ == 1U);  // ACK queued before hardware baud switch
    assert(hal.uart_flush_at_last_baud_change_ > flush_before);

    // Simulated hardware divider mismatch leaves baud unchanged
    hal.fail_baud_change_ = true;
    sendStr(eng, Origin::Uart, "!BAUD 460800\n");
    assert(hal.portBaudRate(kPortUart1) == 921600U);
    hal.fail_baud_change_ = false;

    // Session exit on UART1 must automatically flush & fall back to 115200
    const int flush_before_done = hal.uart_flush_calls_;
    sendStr(eng, Origin::Uart, "!DONE\n");
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
    assert(hal.uart_flush_at_last_baud_change_ > flush_before_done);

    // Upgrade again, then QUIET must flush + detach + fall back to 115200
    sendStr(eng, Origin::Uart, "!BAUD 460800\n");
    assert(hal.portBaudRate(kPortUart1) == 460800U);
    sendStr(eng, Origin::Uart, "QUIET\n");
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
#if C5C_UART1_QUIET_HIZ
    assert(!hal.uart_tx_attached_);
#endif

    // Upgrade again, then 30s UART idle timeout must restore 115200 (+ QUIET_HIZ on Cap boards)
    sendStr(eng, Origin::Uart, "!BAUD 921600\n");
    assert(hal.portBaudRate(kPortUart1) == 921600U);
    hal.now_ms_ += kC5cUartIdleQuietMs + 100U;
    eng.tick();
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
#if C5C_UART1_QUIET_HIZ
    assert(!hal.uart_tx_attached_);
#endif

    // Non-session elevated UART1 baud rate (no active_session_ on UART1) must still fall back to 115200 after 30s idle
    assert(eng.activeSessionProtocol() == ProtocolId::None);
    assert(hal.setPortBaudRate(kPortUart1, 460800U));
    assert(hal.portBaudRate(kPortUart1) == 460800U);
    hal.now_ms_ += kC5cUartIdleQuietMs + 100U;
    eng.tick();
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  }
}

void test_base01_dual_signature_framed_chan_and_baud() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  hal.clearOutputs();

  // 1. Bare C5+HELLO MUST stay exact 5-column TSV (4 tabs) and remain stateless
  sendStr(eng, Origin::Uart, "C5+HELLO\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] == "@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n");
  size_t hello_tabs = 0U;
  for (char c : hal.uart_lines_[0]) {
    if (c == '\t') hello_tabs++;
  }
  assert(hello_tabs == 4U);
  assert(eng.activeSessionProtocol() == ProtocolId::None);

  // 2. Stateless C5+IDENT MUST return exact 3-column TSV (2 tabs) without activating a session
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "C5+IDENT\n");
  assert(hal.uart_lines_.size() == 1U);
  const std::string expected_c5_ident =
      std::string("@OK\tIDENT\tbrand=") + C5C_BRAND_NAME +
      ",device=" + C5C_DEVICE_ID +
      ",rev=" + C5C_HW_REV +
      ",gnss=" + C5C_GNSS_PROFILE + "\n";
  assert(hal.uart_lines_[0] == expected_c5_ident);
  size_t ident_tabs = 0U;
  for (char c : hal.uart_lines_[0]) {
    if (c == '\t') ident_tabs++;
  }
  assert(ident_tabs == 2U);
  assert(eng.activeSessionProtocol() == ProtocolId::None);
#if C5C_BRAND_SCOUT_CAP
  assert(hal.uart_lines_[0] == "@OK\tIDENT\tbrand=PINGEQUA,device=scout-cap,rev=v1.0,gnss=AT6668_115200\n");
#else
  assert(hal.uart_lines_[0].find("gnss=none\n") != std::string::npos);
  assert(hal.uart_lines_[0].find("PINGEQUA") == std::string::npos);
#endif

  // 3. C5+HELLO v2.0 ACK appends \tbrand=...\tdevice=...\trev=...\tgnss=...
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "C5+HELLO\tv=2.0\thost=test\n");
  assert(hal.uart_lines_.size() == 1U);
  const std::string expected_v2_tail =
      std::string("\tbrand=") + C5C_BRAND_NAME +
      "\tdevice=" + C5C_DEVICE_ID +
      "\trev=" + C5C_HW_REV +
      "\tgnss=" + C5C_GNSS_PROFILE + "\n";
  assert(hal.uart_lines_[0].find("C5+HELLO_ACK\tv=2.0\tfw=") == 0U);
  assert(hal.uart_lines_[0].size() > expected_v2_tail.size());
  assert(hal.uart_lines_[0].compare(hal.uart_lines_[0].size() - expected_v2_tail.size(),
                                    expected_v2_tail.size(), expected_v2_tail) == 0);
  sendStr(eng, Origin::Uart, "C5+QUIET\n");
  hal.clearOutputs();

  // 4. Evil bare IDENT & framed @SC|<seq>|IDENT preserve exact first 9 keys + 10th gnss= key;
  //    bare PING stays untouched while framed @SC|<seq>|PING appends |device=...|gnss=...
  auto splitBar = [](const std::string& s) {
    std::vector<std::string> out;
    std::string trimmed = s;
    if (!trimmed.empty() && trimmed.back() == '\n') trimmed.pop_back();
    size_t start = 0U;
    while (start <= trimmed.size()) {
      size_t bar = trimmed.find('|', start);
      if (bar == std::string::npos) {
        out.push_back(trimmed.substr(start));
        break;
      }
      out.push_back(trimmed.substr(start, bar - start));
      start = bar + 1U;
    }
    return out;
  };

  sendStr(eng, Origin::Usb, "IDENT\n@SC|7|IDENT\nPING\n@SC|8|PING\n");
  assert(hal.usb_lines_.size() == 4U);
  const auto bare_toks = splitBar(hal.usb_lines_[0]);
  assert(bare_toks.size() == 11U);
  assert(bare_toks[0] == C5C_IDENT_PREFIX);
  assert(bare_toks[1] == std::string("brand=") + C5C_BRAND_NAME);
  assert(bare_toks[2] == std::string("device=") + C5C_DEVICE_ID);
  assert(bare_toks[3] == std::string("product=") + C5C_PRODUCT_NAME);
  assert(bare_toks[4] == std::string("hw=") + C5C_HARDWARE_NAME);
  assert(bare_toks[5] == std::string("hwRev=") + C5C_HW_REV);
  assert(bare_toks[6] == std::string("fw=") + C5C_FW_VERSION);
  assert(bare_toks[7] == "mac=44:BD:8D:DB:49:14");
  assert(bare_toks[8] == std::string("url=") + C5C_FLASH_URL);
  assert(bare_toks[9] == std::string("support=") + C5C_SUPPORT_URL);
  assert(bare_toks[10] == std::string("gnss=") + C5C_GNSS_PROFILE);

  const auto framed_toks = splitBar(hal.usb_lines_[1]);
  assert(framed_toks.size() == 13U);
  assert(framed_toks[0] == "ACK" && framed_toks[1] == "IDENT" && framed_toks[2] == "7");
  for (size_t k = 1U; k <= 10U; ++k) {
    assert(framed_toks[k + 2U] == bare_toks[k]);
  }

  assert(hal.usb_lines_[2] == std::string("PONG ") + C5C_PONG_KEY + "=" + C5C_FW_VERSION + "\n");
  assert(hal.usb_lines_[3] ==
         std::string("ACK|PING|8|pong=1|fw=") + C5C_FW_VERSION +
             "|device=" + C5C_DEVICE_ID + "|gnss=" + C5C_GNSS_PROFILE + "\n");

  // 5. Framed @SC|1|CHAN_SET|36,40,44,48 & @SC|2|CHAN_RESET + BAUD 230400 -> QUIET -> 115200 fallback
  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "@SC|1|CHAN_SET|36,40,44,48\n@SC|2|CHAN_LIST\n");
  assert(containsExact(hal.uart_lines_, "ACK|CHAN_SET|1|band=5G|count=4\n"));
  assert(containsExact(hal.uart_lines_, "ACK|CHAN_LIST|2|band=5G|count=4|channels=36,40,44,48\n"));

  hal.clearOutputs();
  sendStr(eng, Origin::Uart, "@SC|3|CHAN_RESET\n");
  assert(containsExact(hal.uart_lines_, "ACK|CHAN_RESET|3|band=ALL|count=38\n"));

  hal.clearOutputs();
  const int flush_before = hal.uart_flush_calls_;
  sendStr(eng, Origin::Uart, "BAUD 230400\n");
  assert(containsExact(hal.uart_lines_, "OK BAUD 230400\n"));
  assert(hal.portBaudRate(kPortUart1) == 230400U);
  assert(hal.uart_lines_at_last_baud_change_ == 1U);
  assert(hal.uart_flush_at_last_baud_change_ > flush_before);

  sendStr(eng, Origin::Uart, "QUIET\n");
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
#if C5C_UART1_QUIET_HIZ
  assert(!hal.isUartTxAttached());
#endif
}

}  // namespace

int main() {
  RUN_TEST(test_five_protocol_zero_collision_and_case_sensitivity);
  RUN_TEST(test_uart1_four_layer_quiet_hiz_gate);
  RUN_TEST(test_fw_opt_01_usb_backpressure_isolation);
  RUN_TEST(test_evil_workbench_full_compat);
  RUN_TEST(test_quartermaster_protocol_v1_full);
  RUN_TEST(test_porkchop_janus_hog);
  RUN_TEST(test_c5_plus_protocol);
  RUN_TEST(test_marauder_lite);
  RUN_TEST(test_radio_core_256_lru_and_dfs_fence);
  RUN_TEST(test_espnow_background_arbitration);
  RUN_TEST(test_boot_rf_recal_self_heal_and_guards);
  RUN_TEST(test_async_nonblocking_scan_and_millisecond_interrupt);
  RUN_TEST(test_promiscuous_spsc_marauder_live_sniff_and_baud_hook);
  RUN_TEST(test_base01_dual_signature_framed_chan_and_baud);

  printf("\nALL %d HOST UNIT TEST SUITES PASSED.\n", g_tests_run);
  return 0;
}
