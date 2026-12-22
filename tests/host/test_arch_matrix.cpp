#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "companion_engine.h"
#include "mock_hal.h"
#include "protocol_bundle.h"
#include "protocol_registry.h"
#include "radio_arbiter.h"
#include "radio_core.h"
#include "c5c_board_config.h"
#include "c5c_format.h"
#include "c5c_protocol.h"
#include "settings_store.h"

using namespace c5c;

namespace {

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

void sendStr(CompanionEngine& eng, PortId port, const char* s) {
  eng.feedBytes(port, reinterpret_cast<const uint8_t*>(s), strlen(s));
}

bool hasPrefix(const std::vector<std::string>& lines, const char* prefix) {
  const size_t n = strlen(prefix);
  for (const auto& s : lines) {
    if (s.size() >= n && memcmp(s.data(), prefix, n) == 0) return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// Custom 6th & 7th protocol plugins (zero edits to src/core/ or src/protocols/)
// Used to verify:
//   - Zero-engine-change plugin registration
//   - SessionScratchPool 4KB zeroing & anti-crosstalk across foreground sessions
//   - RawStream binary bypass + escape/QUIET/timeout recovery
//   - PromiscuousFrame observer fan-out & disabled_proto_mask gating
//   - Generalized PortId (port=2) routing & out-of-range port safety
// ---------------------------------------------------------------------------
class ProtoCustomPlugin final : public IProtocolAdapter {
 public:
  ProtoCustomPlugin(ProtocolDescriptor desc,
                    const char* prefix,
                    uint8_t fill_byte,
                    ITransportHal& transport)
      : desc_(desc),
        prefix_(prefix),
        fill_byte_(fill_byte),
        transport_(transport),
        pool_(nullptr),
        pool_bytes_(0),
        session_active_(false),
        saw_all_zero_on_enter_(false),
        enter_count_(0),
        exit_count_(0),
        raw_escape_pending_(false),
        blocks_idle_(false) {}

  const ProtocolDescriptor& descriptor() const override { return desc_; }

  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override {
    (void)is_active_session;
    (void)port;
    if (!line || len == 0) return MatchResult::NoMatch;
    if (!fmt::strStartsWith(line, len, prefix_)) return MatchResult::NoMatch;
    const size_t plen = strlen(prefix_);
    const char* rest = line + plen;
    const size_t rlen = len - plen;
    if (fmt::strEq(rest, rlen, "QUIET")) return MatchResult::MatchQuiet;
    if (fmt::strEq(rest, rlen, "HELLO") ||
        fmt::strEq(rest, rlen, "FILL") ||
        fmt::strEq(rest, rlen, "RAW") ||
        fmt::strEq(rest, rlen, "END")) {
      return MatchResult::Match;
    }
    return MatchResult::NoMatch;
  }

  void reset() override {
    pool_ = nullptr;
    pool_bytes_ = 0;
    session_active_ = false;
    raw_escape_pending_ = false;
    raw_rx_.clear();
    promisc_rx_.clear();
  }

  void onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) override {
    (void)port;
    enter_count_++;
    pool_ = static_cast<uint8_t*>(scratch_pool);
    pool_bytes_ = pool_bytes;
    saw_all_zero_on_enter_ = (pool_ != nullptr && pool_bytes_ == kC5cSessionPoolBytes);
    if (saw_all_zero_on_enter_) {
      for (size_t i = 0; i < pool_bytes_; ++i) {
        if (pool_[i] != 0U) {
          saw_all_zero_on_enter_ = false;
          break;
        }
      }
    }
    session_active_ = true;
  }

  void onSessionExit() override {
    exit_count_++;
    session_active_ = false;
    raw_escape_pending_ = false;
    pool_ = nullptr;
    pool_bytes_ = 0;
  }

  void handleLine(const LineContext& ctx, DispatchEffect& effect) override {
    const size_t plen = strlen(prefix_);
    const char* rest = ctx.line + plen;
    const size_t rlen = ctx.len - plen;

    if (fmt::strEq(rest, rlen, "QUIET")) {
      if (ctx.port_tx_attached) {
        fmt::writeLineStr(transport_, ctx.port, "@X6\tQUIET\n");
      }
      effect.request_quiet = true;
      return;
    }

    if (fmt::strEq(rest, rlen, "HELLO")) {
      char buf[64];
      snprintf(buf, sizeof(buf), "@CUSTOM\t%s\tPORT=%u\n",
               desc_.slug, static_cast<unsigned>(ctx.port));
      transport_.writeLinePort(ctx.port, buf, strlen(buf));
      return;
    }

    if (fmt::strEq(rest, rlen, "FILL")) {
      if (pool_ && pool_bytes_ == kC5cSessionPoolBytes) {
        memset(pool_, fill_byte_, pool_bytes_);
      }
      fmt::writeLineStr(transport_, ctx.port, "@CUSTOM\tFILLED\n");
      return;
    }

    if (fmt::strEq(rest, rlen, "RAW")) {
      raw_rx_.clear();
      raw_escape_pending_ = false;
      fmt::writeLineStr(transport_, ctx.port, "@CUSTOM\tRAW_READY\n");
      effect.enter_raw_stream = true;
      return;
    }

    if (fmt::strEq(rest, rlen, "END")) {
      session_active_ = false;
      fmt::writeLineStr(transport_, ctx.port, "@CUSTOM\tBYE\n");
      return;
    }
  }

  void onRawByte(PortId port, uint8_t byte, DispatchEffect& effect) override {
    // 0x18 triggers immediate QUIET_HIZ detach from RawStream
    if (byte == 0x18U) {
      raw_escape_pending_ = false;
      effect.request_quiet = true;
      return;
    }
    // Two consecutive 0x1B bytes cleanly exit RawStream back to ASCII line gate
    if (byte == 0x1BU) {
      if (raw_escape_pending_) {
        raw_escape_pending_ = false;
        effect.exit_raw_stream = true;
        return;
      }
      raw_escape_pending_ = true;
      return;
    }
    if (raw_escape_pending_) {
      raw_rx_.push_back(0x1BU);
      raw_escape_pending_ = false;
    }
    raw_rx_.push_back(byte);
    const uint8_t echoed = static_cast<uint8_t>(byte ^ 0xFFU);
    transport_.writeRawBytes(port, &echoed, 1U);
  }

  void onPromiscuousFrame(const PromiscuousFrame& frame) override {
    RecordedPromisc rec;
    rec.type_subtype = frame.type_subtype;
    rec.channel = frame.channel;
    rec.rssi = frame.rssi;
    rec.payload_len = frame.payload_len;
    rec.first_byte = (frame.payload && frame.payload_len > 0) ? frame.payload[0] : 0U;
    promisc_rx_.push_back(rec);
  }

  bool isSessionActive() const override { return session_active_; }
  bool blocksIdleQuiet() const override { return blocks_idle_; }

  struct RecordedPromisc {
    uint8_t  type_subtype;
    uint8_t  channel;
    int8_t   rssi;
    uint16_t payload_len;
    uint8_t  first_byte;
  };

  ProtocolDescriptor           desc_;
  const char*                  prefix_;
  uint8_t                      fill_byte_;
  ITransportHal&               transport_;
  uint8_t*                     pool_;
  size_t                       pool_bytes_;
  bool                         session_active_;
  bool                         saw_all_zero_on_enter_;
  int                          enter_count_;
  int                          exit_count_;
  bool                         raw_escape_pending_;
  bool                         blocks_idle_;
  std::vector<uint8_t>         raw_rx_;
  std::vector<RecordedPromisc> promisc_rx_;
};

// ===========================================================================
// Suite 1: Exhaustive 5-protocol lexical zero-collision & case-sensitivity
// ===========================================================================
void test_exhaustive_five_protocol_lexical_zero_collision_matrix() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  const ProtocolRegistry& reg = eng.registry();
  assert(reg.count() == 5U);

  struct CommandExpectation {
    const char* line;
    ProtocolId  proto;
    MatchResult match;
  };

  // Exhaustive command corpus covering EVERY whitelisted token/prefix across all 5 protocols
  const CommandExpectation corpus[] = {
      // --- Evil V2 UART: 32 standalone commands + QUIET ---
      {"QUIET", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"PING", ProtocolId::EvilUart, MatchResult::Match},
      {"IDENT", ProtocolId::EvilUart, MatchResult::Match},
      {"WHOAMI", ProtocolId::EvilUart, MatchResult::Match},
      {"INFO", ProtocolId::EvilUart, MatchResult::Match},
      {"CONFIG", ProtocolId::EvilUart, MatchResult::Match},
      {"HELP", ProtocolId::EvilUart, MatchResult::Match},
      {"START", ProtocolId::EvilUart, MatchResult::Match},
      {"STOP", ProtocolId::EvilUart, MatchResult::Match},
      {"SCAN", ProtocolId::EvilUart, MatchResult::Match},
      {"SCAN ALL", ProtocolId::EvilUart, MatchResult::Match},
      {"LIST", ProtocolId::EvilUart, MatchResult::Match},
      {"CHAN LIST", ProtocolId::EvilUart, MatchResult::Match},
      {"CHANNELS", ProtocolId::EvilUart, MatchResult::Match},
      {"CHAN RESET", ProtocolId::EvilUart, MatchResult::Match},
      {"CHAN CLEAR", ProtocolId::EvilUart, MatchResult::Match},
      {"BAND ALL", ProtocolId::EvilUart, MatchResult::Match},
      {"BAND 2G", ProtocolId::EvilUart, MatchResult::Match},
      {"BAND 5G", ProtocolId::EvilUart, MatchResult::Match},
      {"WARD ON", ProtocolId::EvilUart, MatchResult::Match},
      {"WARD OFF", ProtocolId::EvilUart, MatchResult::Match},
      {"SCANMODE FAST", ProtocolId::EvilUart, MatchResult::Match},
      {"SCANMODE FULL", ProtocolId::EvilUart, MatchResult::Match},
      {"SNIFF ON", ProtocolId::EvilUart, MatchResult::Match},
      {"SNIFF OFF", ProtocolId::EvilUart, MatchResult::Match},
      {"DEAUTH ON", ProtocolId::EvilUart, MatchResult::Match},
      {"DEAUTH OFF", ProtocolId::EvilUart, MatchResult::Match},
      {"LED ON", ProtocolId::EvilUart, MatchResult::Match},
      {"LED OFF", ProtocolId::EvilUart, MatchResult::Match},
      {"HISTORY CLEAR", ProtocolId::EvilUart, MatchResult::Match},
      {"FACTORY", ProtocolId::EvilUart, MatchResult::Match},
      {"RESET", ProtocolId::EvilUart, MatchResult::Match},
      // --- Evil V2 UART: 12 parameterized prefixes ---
      {"CHAN SET 1,6,11,36,149", ProtocolId::EvilUart, MatchResult::Match},
      {"CHAN ADD 44", ProtocolId::EvilUart, MatchResult::Match},
      {"MULTI CHAN_SET 1,6,11", ProtocolId::EvilUart, MatchResult::Match},
      {"WARD HISTORY 60000", ProtocolId::EvilUart, MatchResult::Match},
      {"DWELL 30 80 120", ProtocolId::EvilUart, MatchResult::Match},
      {"TXPACE 50", ProtocolId::EvilUart, MatchResult::Match},
      {"RSSIDELTA 8", ProtocolId::EvilUart, MatchResult::Match},
      {"INTERVAL 500", ProtocolId::EvilUart, MatchResult::Match},
      {"HISTORY 120", ProtocolId::EvilUart, MatchResult::Match},
      {"SNIFF_TIMEOUT 10", ProtocolId::EvilUart, MatchResult::Match},
      {"TARGET AA:BB:CC:DD:EE:FF", ProtocolId::EvilUart, MatchResult::Match},
      {"ESPNOW PEER FF:FF:FF:FF:FF:FF", ProtocolId::EvilUart, MatchResult::Match},
      {"BAUD 115200", ProtocolId::EvilUart, MatchResult::Match},
      {"BAUD 230400", ProtocolId::EvilUart, MatchResult::Match},
      // --- Evil V2 UART: framed CMD|<TYPE>|<SEQ> and @SC|<SEQ>|<TYPE> forms ---
      {"CMD|QUIET|0", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"CMD|QUIET|255", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"CMD|PING|1", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|IDENT|2", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|WHOAMI|3", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|INFO|4", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|CONFIG|5", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|HELP|6", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|START|7", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|STOP|8", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|SCAN|9", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|SCAN_ALL|10", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|LIST|11", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|CHAN_LIST|12", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|CHANNELS|13", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|CHAN_SET|14|36,40,44,48", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|CHAN_RESET|15", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|BAUD|16|230400", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|FACTORY|17", ProtocolId::EvilUart, MatchResult::Match},
      {"CMD|RESET|18|extra", ProtocolId::EvilUart, MatchResult::Match},
      {"@SC|0|QUIET", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"@SC|255|QUIET", ProtocolId::EvilUart, MatchResult::MatchQuiet},
      {"@SC|1|PING", ProtocolId::EvilUart, MatchResult::Match},
      {"@SC|2|IDENT", ProtocolId::EvilUart, MatchResult::Match},
      {"@SC|3|CHAN_SET|36,40,44,48", ProtocolId::EvilUart, MatchResult::Match},
      {"@SC|4|CHAN_RESET", ProtocolId::EvilUart, MatchResult::Match},
      {"@SC|5|BAUD|230400", ProtocolId::EvilUart, MatchResult::Match},

      // --- Quartermaster v1: all 16 recognized '#' commands ---
      {"#HELLO", ProtocolId::Quartermaster, MatchResult::Match},
      {"#HELLO,1*4A", ProtocolId::Quartermaster, MatchResult::Match},
      {"#PLAN,2,US,0x07FE,0x0000001E,30,90,120,0", ProtocolId::Quartermaster, MatchResult::Match},
      {"#START", ProtocolId::Quartermaster, MatchResult::Match},
      {"#STOP", ProtocolId::Quartermaster, MatchResult::Match},
      {"#IDENT,10", ProtocolId::Quartermaster, MatchResult::Match},
      {"#LED,off", ProtocolId::Quartermaster, MatchResult::Match},
      {"#BOOTLOADER", ProtocolId::Quartermaster, MatchResult::Match},
      {"#REBOOT", ProtocolId::Quartermaster, MatchResult::Match},
      {"#HUB", ProtocolId::Quartermaster, MatchResult::Match},
      {"#USB", ProtocolId::Quartermaster, MatchResult::Match},
      {"#AIR", ProtocolId::Quartermaster, MatchResult::Match},
      {"#UNPAIR", ProtocolId::Quartermaster, MatchResult::Match},
      {"#PAIR", ProtocolId::Quartermaster, MatchResult::Match},
      {"#ADMIT", ProtocolId::Quartermaster, MatchResult::Match},
      {"#FORGET", ProtocolId::Quartermaster, MatchResult::Match},
      {"#TO,1,HELLO", ProtocolId::Quartermaster, MatchResult::Match},

      // --- M5PORKCHOP / OnePork JanusHog: all 6 commands ---
      {"ping", ProtocolId::Porkchop, MatchResult::Match},
      {"pork_caps", ProtocolId::Porkchop, MatchResult::Match},
      {"scan_networks", ProtocolId::Porkchop, MatchResult::Match},
      {"show_scan_results", ProtocolId::Porkchop, MatchResult::Match},
      {"stop", ProtocolId::Porkchop, MatchResult::Match},
      {"channel_view", ProtocolId::Porkchop, MatchResult::Match},

      // --- C5+ Neutral Protocol: all 11 v1.0 / stateless commands ---
      {"C5+QUIET", ProtocolId::C5Plus, MatchResult::MatchQuiet},
      {"C5+HELLO", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+IDENT", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+SCAN", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+SCAN ALL", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+SCAN 2G", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+SCAN 5G", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+STOP", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+JSON", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+JSON 0", ProtocolId::C5Plus, MatchResult::Match},
      {"C5+JSON 1", ProtocolId::C5Plus, MatchResult::Match},

      // --- Marauder-Lite: all 14 commands / prefixes ---
      {"scanall", ProtocolId::MarauderLite, MatchResult::Match},
      {"sniffbeacon", ProtocolId::MarauderLite, MatchResult::Match},
      {"sniffprobe", ProtocolId::MarauderLite, MatchResult::Match},
      {"stopscan", ProtocolId::MarauderLite, MatchResult::Match},
      {"list -a", ProtocolId::MarauderLite, MatchResult::Match},
      {"channel", ProtocolId::MarauderLite, MatchResult::Match},
      {"channel -s 36", ProtocolId::MarauderLite, MatchResult::Match},
      {"wardrive", ProtocolId::MarauderLite, MatchResult::Match},
      {"clearlist", ProtocolId::MarauderLite, MatchResult::Match},
      {"attack", ProtocolId::MarauderLite, MatchResult::Match},
      {"attack -t deauth", ProtocolId::MarauderLite, MatchResult::Match},
      {"deauth", ProtocolId::MarauderLite, MatchResult::Match},
      {"deauth -t 1", ProtocolId::MarauderLite, MatchResult::Match},
      {"beaconspam", ProtocolId::MarauderLite, MatchResult::Match},
      {"beaconspam -r", ProtocolId::MarauderLite, MatchResult::Match},
  };

  const PortId ports[] = {kPortUart1, kPortUsb};
  const ProtocolId active_states[] = {
      ProtocolId::None,
      ProtocolId::EvilUart,
      ProtocolId::Quartermaster,
      ProtocolId::Porkchop,
      ProtocolId::C5Plus,
      ProtocolId::MarauderLite,
  };

  size_t total_checks = 0;
  for (const auto& item : corpus) {
    const size_t n = strlen(item.line);
    for (PortId p : ports) {
      for (ProtocolId active : active_states) {
        const size_t hits = reg.countMatches(item.line, n, active, p, 0UL);
        assert(hits == 1U);
        MatchResult mr = MatchResult::NoMatch;
        IProtocolAdapter* matched = reg.findMatch(item.line, n, active, p, 0UL, &mr);
        assert(matched != nullptr);
        assert(matched->descriptor().id == item.proto);
        assert(mr == item.match);
        total_checks++;
      }
    }
  }

  // Negative corpus: case inversions, malformed frames, trailing spaces, unknown commands -> 0 hits on UART1
  const char* negative_uart1[] = {
      "",
      " ",
      "Ping",
      "pIng",
      "PING ",
      " PING",
      "ping ",
      "Stop",
      "STOP ",
      "stop ",
      "scan",
      "Scan",
      "SCANALL",
      "Scanall",
      "STOPSCAN",
      "WARDRIVE",
      "PORK_CAPS",
      "SCAN_NETWORKS",
      "SHOW_SCAN_RESULTS",
      "CHANNEL_VIEW",
      "c5+hello",
      "C5+hello",
      "C5+HELLO ",
      "c5+ident",
      "C5+ident",
      "C5+IDENT ",
      "C5+UNKNOWN",
      "C5+",
      "baud 230400",
      "BAUD",
      "@sc|1|PING",
      "@SC||PING",
      "@SC|256|PING",
      "@SC|-1|PING",
      "@SC|1a|PING",
      "@SC|1|",
      "@SC|1|ping",
      "@SC|1|UNKNOWN",
      "cmd|PING|1",
      "CMD|ping|1",
      "CMD|PING|",
      "CMD|PING|256",
      "CMD|PING|999",
      "CMD|PING|1000",
      "CMD|PING|-1",
      "CMD|PING|1a",
      "CMD||1",
      "CMD|UNKNOWN|1",
      "#",
      "#hello",
      "#Hello",
      "#GARBAGE",
      "#UNKNOWN,1",
      "AT+RST",
      "help",
      "list",
      "list -s",
      "quiet",
      "band 5g",
      "attack_extra",
      "deauth_extra",
      "beaconspam_extra",
      "channel -s",
  };

  for (const char* bad : negative_uart1) {
    const size_t n = strlen(bad);
    assert(reg.countMatches(bad, n, ProtocolId::None, kPortUart1, 0UL) == 0U);
    assert(reg.findMatch(bad, n, ProtocolId::None, kPortUart1, 0UL) == nullptr);
  }

  printf("  [PASS] test_exhaustive_five_protocol_lexical_zero_collision_matrix (%u commands x 12 ctx = %u checks, %u negatives)\n",
         static_cast<unsigned>(sizeof(corpus) / sizeof(corpus[0])),
         static_cast<unsigned>(total_checks),
         static_cast<unsigned>(sizeof(negative_uart1) / sizeof(negative_uart1[0])));
}

// ===========================================================================
// Suite 2: SessionScratchPool 4KB zeroing & anti-crosstalk across transitions
// ===========================================================================
void test_session_scratch_pool_zeroing_and_crosstalk_isolation() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  const ProtocolDescriptor desc_a{
      static_cast<ProtocolId>(static_cast<uint8_t>(ProtocolId::CustomBase) + 0U),
      "custom_a",
      60U,
      kProtoCapSession,
      5U,
  };
  const ProtocolDescriptor desc_b{
      static_cast<ProtocolId>(static_cast<uint8_t>(ProtocolId::CustomBase) + 1U),
      "custom_b",
      61U,
      kProtoCapSession,
      6U,
  };

  ProtoCustomPlugin plugin_a(desc_a, "XA+", 0xA5U, hal);
  ProtoCustomPlugin plugin_b(desc_b, "XB+", 0x5AU, hal);
  assert(eng.registryMut().registerAdapter(&plugin_a));
  assert(eng.registryMut().registerAdapter(&plugin_b));
  assert(eng.registry().count() == 7U);

  // 1. Session A enters on USB -> gets clean 32KB zeroed pool, fills all 32768 bytes with 0xA5
  sendStr(eng, kPortUsb, "XA+FILL\n");
  assert(eng.activeSessionProtocol() == desc_a.id);
  assert(plugin_a.enter_count_ == 1);
  assert(plugin_a.pool_bytes_ == 32768U);
  assert(plugin_a.saw_all_zero_on_enter_);

  // A QM capability probe cannot select QM or take a different session's pool.
  for (PortId query_port : {kPortUsb, kPortUart1}) {
    hal.clearOutputs();
    sendStr(eng, query_port, "#CHANMASK,US\n");
    assert(eng.activeSessionProtocol() == desc_a.id);
    assert(plugin_a.enter_count_ == 1 && plugin_a.exit_count_ == 0);
    assert(plugin_a.pool_ && plugin_a.pool_[0] == 0xA5U);
    assert(!eng.qm().isSessionActive());
    assert(hal.uart_lines_.empty() && !hal.uart_tx_attached_);
  }

  // 2. Switch directly to Session B -> A exits, 32KB pool MUST be zeroed before B enters
  sendStr(eng, kPortUsb, "XB+FILL\n");
  assert(eng.activeSessionProtocol() == desc_b.id);
  assert(plugin_a.exit_count_ == 1);
  assert(plugin_b.enter_count_ == 1);
  assert(plugin_b.saw_all_zero_on_enter_);

  // 3. Switch from B to built-in Quartermaster (#HELLO) -> B exits, QM receives zeroed 4KB pool
  const uint8_t b1[6] = {0x02, 0xCC, 0x00, 0x00, 0x00, 0x01};
  hal.canned_aps_.push_back(MockHal::makeAp(b1, "PoolTestAP", 36, -55));
  hal.clearOutputs();
  sendStr(eng, kPortUsb, "#HELLO\n#START\n");
  hal.now_ms_ += 1000U;
  eng.tick();
  assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
  assert(plugin_b.exit_count_ == 1);
  assert(eng.qm().hasScratchPool());
  assert(hasPrefix(hal.usb_lines_, "@H,"));
  assert(hasPrefix(hal.usb_lines_, "@W,"));

  // 4. Switch from QM back to Session A -> QM exits cleanly, A receives zeroed 4KB pool again
  sendStr(eng, kPortUsb, "XA+HELLO\n");
  assert(eng.activeSessionProtocol() == desc_a.id);
  assert(!eng.qm().isSessionActive());
  assert(!eng.qm().hasScratchPool());
  assert(plugin_a.enter_count_ == 2);
  assert(plugin_a.saw_all_zero_on_enter_);

  // 5. Graceful self-termination via isSessionActive()==false clears active_session_ and pool
  sendStr(eng, kPortUsb, "XA+END\n");
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(plugin_a.exit_count_ == 2);

  // Re-entering Session A after self-termination MUST still receive a 4KB all-zero pool
  sendStr(eng, kPortUsb, "XA+FILL\n");
  assert(eng.activeSessionProtocol() == desc_a.id);
  assert(plugin_a.enter_count_ == 3);
  assert(plugin_a.saw_all_zero_on_enter_);

  // 6. Cross-port 30s idle detach isolation (including active USB QM #START):
  //    Session A or running QM #START on USB MUST NOT block UART1 30s idle QUIET_HIZ detach;
  //    while running QM #START on UART1 MUST block 30s detach, and idle Session A on UART1 MUST exit.
  sendStr(eng, kPortUart1, "PING\n");
  assert(hal.isUartTxAttached());
  sendStr(eng, kPortUsb, "XA+FILL\n");
  assert(eng.activeSessionProtocol() == desc_a.id);

  hal.now_ms_ += kC5cUartIdleQuietMs + 500U;
  eng.tick();
  assert(!hal.isUartTxAttached());
  assert(eng.activeSessionProtocol() == desc_a.id);  // USB session untouched!

  // USB running QM (#START) with USB heartbeat MUST NOT block idle UART1 from auto-detaching after 30s!
  sendStr(eng, kPortUart1, "PING\n");
  assert(hal.isUartTxAttached());
  sendStr(eng, kPortUsb, "#HELLO\n#START\n");
  assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
  assert(eng.qm().isRadioBusy());
  assert(!eng.qm().blocksIdleQuiet());
  // Keep USB QM heartbeat alive at +15s while UART1 stays idle
  hal.now_ms_ += 15000U;
  sendStr(eng, kPortUsb, "#HELLO\n");
  eng.tick();
  assert(hal.isUartTxAttached());
  assert(eng.qm().isRadioBusy());
  // Advance another 16s (UART1 idle 31s >= 30s; USB heartbeat only 16s old)
  hal.now_ms_ += 16000U;
  eng.tick();
  assert(!hal.isUartTxAttached());  // UART1 detached cleanly despite active USB QM!
  assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
  assert(eng.qm().isRadioBusy());

  // Conversely, UART1 running QM (#START) MUST block premature detach at 30s so host-timeout @L flushes
  hal.clearOutputs();
  sendStr(eng, kPortUart1, "#HELLO\n#START\n");
  assert(hal.isUartTxAttached());
  assert(eng.qm().blocksIdleQuiet());
  hal.now_ms_ += kC5cUartIdleQuietMs;
  eng.tick();
  assert(hal.isUartTxAttached());  // Blocked premature detach before onTick emitted timeout log
  assert(hasPrefix(hal.uart_lines_, "@L,"));
  assert(!eng.qm().isRadioBusy());
  assert(!eng.qm().blocksIdleQuiet());

  // Now move idle Session A to UART1 and advance 31s -> UART1 detaches AND Session A exits
  sendStr(eng, kPortUart1, "XA+FILL\n");
  assert(hal.isUartTxAttached());
  assert(eng.activeSessionProtocol() == desc_a.id);
  const int exits_before_timeout = plugin_a.exit_count_;
  hal.now_ms_ += kC5cUartIdleQuietMs + 500U;
  eng.tick();
  assert(!hal.isUartTxAttached());
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(plugin_a.exit_count_ == exits_before_timeout + 1);

  // 7. Engine safety-net: exitActiveSession() MUST release RadioArbiter lease even if a 3rd-party
  //    session plugin forgets to release it inside onSessionExit().
  sendStr(eng, kPortUsb, "XA+HELLO\n");
  assert(eng.activeSessionProtocol() == desc_a.id);
  assert(const_cast<RadioArbiter&>(eng.arbiter()).acquire(desc_a.id, RadioPriority::ForegroundSession));
  assert(eng.arbiter().currentOwner() == desc_a.id);
  sendStr(eng, kPortUsb, "C5+HELLO\n");  // Cross-protocol switch forces exitActiveSession()
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(!eng.arbiter().isBusy());

  printf("  [PASS] test_session_scratch_pool_zeroing_and_crosstalk_isolation\n");
}

// ===========================================================================
// Suite 3: SettingsStore NVS boundaries & disabled_proto_mask end-to-end
// ===========================================================================
void test_settings_store_nvs_boundaries_and_disabled_proto_mask() {
  // 1. Single-bit corruption in every field (payload + CRC32) MUST be rejected
  {
    MemorySettingsHal nvs;
    SettingsStore store(&nvs);
    C5cSettings valid;
    SettingsStore::fillDefaults(valid);
    valid.band_mode = static_cast<uint8_t>(BandMode::Band5G);
    valid.disabled_proto_mask = (1UL << 0);
    assert(store.apply(valid));
    assert(nvs.blob.size() == sizeof(C5cSettings));

    const std::vector<uint8_t> good_blob = nvs.blob;
    const size_t sample_offsets[] = {0, 3, 4, 8, 12, 24, sizeof(C5cSettings) - 5, sizeof(C5cSettings) - 1};
    for (size_t off : sample_offsets) {
      nvs.blob = good_blob;
      nvs.blob[off] ^= 0x01U;
      SettingsStore probe(&nvs);
      assert(!probe.load());
      assert(probe.data().band_mode == static_cast<uint8_t>(BandMode::All));
      assert(probe.data().disabled_proto_mask == 0UL);
    }

    // Wrong schema_ver (even with recomputed CRC) MUST be rejected
    C5cSettings bad_ver = valid;
    bad_ver.schema_ver = 99U;
    bad_ver.crc32 = SettingsStore::computeCrc32(bad_ver);
    nvs.blob.assign(reinterpret_cast<const uint8_t*>(&bad_ver),
                    reinterpret_cast<const uint8_t*>(&bad_ver) + sizeof(bad_ver));
    SettingsStore probe_ver(&nvs);
    assert(!probe_ver.load());
  }

  // 2. Transactional rollback on save failure & illegal LED GPIO rejection
  {
    MemorySettingsHal nvs;
    SettingsStore store(&nvs);
    C5cSettings s = store.data();
    s.active_min_ms = 55U;
    assert(store.apply(s));

    // Illegal LED GPIO (e.g. BOOT=28, USB=13/14, UART1=6/7 on Cap) must be rejected
    C5cSettings bad_led = store.data();
    SettingsStore::setLedConfig(bad_led, LedConfig{LedKind::Gpio, 28, false});
    assert(!SettingsStore::isValidLedConfig(LedConfig{LedKind::Gpio, 28, false}));
    assert(!SettingsStore::isValidLedConfig(LedConfig{LedKind::Gpio, 13, false}));
    assert(!SettingsStore::isValidLedConfig(LedConfig{LedKind::Gpio, 14, false}));
    assert(!store.apply(bad_led));
    assert(store.data().led_kind == static_cast<uint8_t>(LedKind::None));

    // NVS write failure leaves dirty_=true and rollbackInMemory() cleanly restores snapshot
    const C5cSettings snap = store.data();
    const bool was_dirty = store.isDirty();
    nvs.fail_save = true;
    C5cSettings next = store.data();
    next.active_min_ms = 77U;
    assert(!store.apply(next));
    assert(store.isDirty());
    store.rollbackInMemory(snap, was_dirty);
    assert(store.data().active_min_ms == 55U);
    assert(store.isDirty() == was_dirty);

    // Fail-closed validation strictly rejects illegal country / dwell / channel without mutating store
    nvs.fail_save = false;
    C5cSettings bad_country = store.data();
    bad_country.country[0] = 'Z';
    bad_country.country[1] = 'Z';
    bad_country.country[2] = '\0';
    assert(!store.apply(bad_country));
    assert(strcmp(store.data().country, "US") == 0);

    C5cSettings bad_dwell = store.data();
    bad_dwell.active_min_ms = 200U;
    bad_dwell.active_max_ms = 100U;  // max < min
    assert(!store.apply(bad_dwell));
    assert(store.data().active_min_ms == 55U);

    C5cSettings bad_passive = store.data();
    bad_passive.passive_ms = 1501U;  // > 1500ms upper bound
    assert(!store.apply(bad_passive));

    C5cSettings bad_ch = store.data();
    bad_ch.espnow_channel = 15U;  // > ch14
    assert(!store.apply(bad_ch));
  }

  // 3. Legacy individual LED migration does NOT overwrite an already-valid cfg_v2 blob
  {
    MemorySettingsHal nvs;
    SettingsStore s1(&nvs);
    C5cSettings cfg = s1.data();
#if C5C_QM_LOCK_LED_NONE
    cfg.band_mode = static_cast<uint8_t>(BandMode::Band5G);
    assert(!SettingsStore::isValidLedConfig(LedConfig{LedKind::Gpio, 4, true}));
    assert(s1.apply(cfg));

    nvs.has_legacy_led = true;
    nvs.legacy_led = LedConfig{LedKind::Ws2812, 8, false};
    SettingsStore s2(&nvs);
    assert(s2.load());
    assert(!s2.wasMigratedFromLegacy());
    assert(s2.data().band_mode == static_cast<uint8_t>(BandMode::Band5G));
    assert(s2.data().led_kind == static_cast<uint8_t>(LedKind::None));
    assert(s2.data().led_gpio == -1);
#else
    SettingsStore::setLedConfig(cfg, LedConfig{LedKind::Gpio, 4, true});
    assert(s1.apply(cfg));

    nvs.has_legacy_led = true;
    nvs.legacy_led = LedConfig{LedKind::Ws2812, 8, false};
    SettingsStore s2(&nvs);
    assert(s2.load());
    assert(!s2.wasMigratedFromLegacy());
    assert(s2.data().led_kind == static_cast<uint8_t>(LedKind::Gpio));
    assert(s2.data().led_gpio == 4);
#endif
  }

  // 4. End-to-end CompanionEngine disabled_proto_mask enforcement across reboot
  {
    MemorySettingsHal nvs;
    {
      SettingsStore seed(&nvs);
      C5cSettings cfg = seed.data();
      // Disable Evil (bit 0) and Porkchop (bit 2); keep QM(1), C5+(3), Marauder(4) enabled
      cfg.disabled_proto_mask = (1UL << 0) | (1UL << 2);
      assert(seed.apply(cfg));
    }

    MockHal hal;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();
    hal.clearOutputs();

    // Disabled Evil & Porkchop MUST NOT wake UART1 QUIET_HIZ
    sendStr(eng, kPortUart1, "PING\nping\n");
    assert(!hal.isUartTxAttached());
    assert(hal.uart_lines_.empty());

    // Disabled Evil & Porkchop on USB fall through to Unknown command
    sendStr(eng, kPortUsb, "PING\nping\n");
    assert(hal.usb_lines_.size() == 2U);
    assert(hal.usb_lines_[0] == "Unknown command. Type HELP.\n");
    assert(hal.usb_lines_[1] == "Unknown command. Type HELP.\n");

    // Disabled Evil background MUST NOT trigger any scan/ESP-NOW on tick()
    hal.clearOutputs();
    for (int i = 0; i < 10; ++i) {
      hal.now_ms_ += 1000U;
      eng.tick();
    }
    assert(hal.recorded_scans_.empty());
    assert(hal.recorded_espnow_.empty());

    // Enabled C5+, QM, Marauder continue working normally
    sendStr(eng, kPortUsb, "C5+HELLO\n");
    assert(hasPrefix(hal.usb_lines_, "@OK\tC5P\t1.0\t"));
    hal.clearOutputs();
    sendStr(eng, kPortUsb, "#HELLO\n");
    assert(hasPrefix(hal.usb_lines_, "@H,"));
    hal.clearOutputs();
    sendStr(eng, kPortUsb, "list -a\n");
    assert(!hal.usb_lines_.empty());
  }

  printf("  [PASS] test_settings_store_nvs_boundaries_and_disabled_proto_mask\n");
}

// ===========================================================================
// Suite 4: 6th custom protocol plugin + RawStream + Promiscuous + PortId=2
// ===========================================================================
void test_sixth_custom_protocol_plugin_rawstream_promiscuous_and_port2() {
  MockHal hal;
  MemorySettingsHal nvs;
  CompanionEngine eng(hal, hal, hal, &nvs);
  eng.begin();
  hal.clearOutputs();

  const ProtocolDescriptor custom6_desc{
      ProtocolId::CustomBase,
      "custom6",
      60U,
      static_cast<uint8_t>(kProtoCapSession | kProtoCapRawStream | kProtoCapSniffer),
      5U,
  };
  ProtoCustomPlugin custom6(custom6_desc, "X6+", 0x3CU, hal);
  assert(eng.registryMut().registerAdapter(&custom6));
  assert(eng.registry().count() == 6U);

  // 1. Lexical zero-collision with all 5 built-in protocols
  assert(eng.registry().countMatches("X6+HELLO", 8, ProtocolId::None, kPortUart1, 0UL) == 1U);
  assert(eng.registry().countMatches("X6+RAW", 6, ProtocolId::None, kPortUart1, 0UL) == 1U);
  assert(eng.registry().countMatches("X6+QUIET", 8, ProtocolId::None, kPortUart1, 0UL) == 1U);

  // 2. Idle UART1 MUST enforce 4-layer ASCII QUIET_HIZ gate before RawStream handshake
  const uint8_t idle_bin[] = {0x00, 0xFF, 0x02, 0xAA, 0x55, '\n'};
  eng.feedBytes(kPortUart1, idle_bin, sizeof(idle_bin));
  assert(!hal.isUartTxAttached());
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(custom6.raw_rx_.empty());
  assert(hal.uart_lines_.empty());

  // 3. Handshake X6+RAW on UART1 -> attaches TX, enters session + RawStream binary bypass
  sendStr(eng, kPortUart1, "X6+RAW\n");
  assert(hal.isUartTxAttached());
  assert(eng.activeSessionProtocol() == ProtocolId::CustomBase);
  assert(eng.isPortInRawStream(kPortUart1));
  assert(!eng.isPortInRawStream(kPortUsb));
  assert(hasPrefix(hal.uart_lines_, "@CUSTOM\tRAW_READY"));

  // Feed arbitrary binary bytes including NUL, CR, LF, 0x7F, 0x80, 0xFE, 0xFF
  const uint8_t payload[] = {0x00, 0x01, 0x0D, 0x0A, 0x7F, 0x80, 0xFE, 0xFF};
  eng.feedBytes(kPortUart1, payload, sizeof(payload));
  assert(custom6.raw_rx_.size() == sizeof(payload));
  assert(memcmp(custom6.raw_rx_.data(), payload, sizeof(payload)) == 0);
  // Raw echo bytes written via ITransportHal::writeRawBytes
  assert(hal.raw_bytes_[kPortUart1].size() == sizeof(payload));
  for (size_t i = 0; i < sizeof(payload); ++i) {
    assert(hal.raw_bytes_[kPortUart1][i] == static_cast<uint8_t>(payload[i] ^ 0xFFU));
  }

  // Exit RawStream cleanly via 0x1B 0x1B -> line gate resumes and Evil PING works immediately
  const uint8_t esc[] = {0x1B, 0x1B};
  eng.feedBytes(kPortUart1, esc, sizeof(esc));
  assert(!eng.isPortInRawStream(kPortUart1));
  hal.clearOutputs();
  sendStr(eng, kPortUart1, "PING\n");
  assert(hasPrefix(hal.uart_lines_, "PONG "));
  assert(eng.activeSessionProtocol() == ProtocolId::None);  // Cross-protocol switch exited custom6

  // 4. RawStream QUIET exit (0x18) detaches UART1 TX & clears raw_stream_owner_
  hal.clearOutputs();
  sendStr(eng, kPortUart1, "X6+RAW\n");
  assert(eng.isPortInRawStream(kPortUart1));
  eng.feedByte(kPortUart1, 0x18U);
  assert(!hal.isUartTxAttached());
  assert(!eng.isPortInRawStream(kPortUart1));

  // 5. RawStream 30s UART1 idle auto-detach cleans raw_stream_owner_ AND active session
  sendStr(eng, kPortUart1, "X6+RAW\n");
  assert(eng.isPortInRawStream(kPortUart1));
  assert(eng.activeSessionProtocol() == ProtocolId::CustomBase);
  hal.now_ms_ += kC5cUartIdleQuietMs + 500U;
  eng.tick();
  assert(!hal.isUartTxAttached());
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(eng.activeSessionProtocol() == ProtocolId::None);

  // 5b. Runtime disabled_proto_mask revocation immediately evicts active RawStream owner
  sendStr(eng, kPortUart1, "X6+RAW\n");
  assert(eng.isPortInRawStream(kPortUart1));
  const size_t rx_before_disable = custom6.raw_rx_.size();
  C5cSettings revoke_cfg = eng.settings().data();
  revoke_cfg.disabled_proto_mask = (1UL << 5);
  assert(eng.settingsMut().apply(revoke_cfg));
  eng.feedByte(kPortUart1, 0xAAU);
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(custom6.raw_rx_.size() == rx_before_disable);  // Revoked byte NOT delivered to onRawByte!
  revoke_cfg.disabled_proto_mask = 0UL;
  assert(eng.settingsMut().apply(revoke_cfg));

  // 6. PromiscuousFrame observer fan-out & disabled_proto_mask gating
  const uint8_t mgmt[4] = {0x80, 0x00, 0xAB, 0xCD};
  PromiscuousFrame frame{0x80U, 149U, -52, 4U, mgmt, 5000U};
  eng.onPromiscuousFrame(frame);
  assert(custom6.promisc_rx_.size() == 1U);
  assert(custom6.promisc_rx_[0].type_subtype == 0x80U);
  assert(custom6.promisc_rx_[0].channel == 149U);
  assert(custom6.promisc_rx_[0].rssi == -52);
  assert(custom6.promisc_rx_[0].payload_len == 4U);
  assert(custom6.promisc_rx_[0].first_byte == 0x80U);

  // Disable bit 5 (custom6) -> PromiscuousFrame MUST NOT be delivered
  C5cSettings cfg = eng.settings().data();
  cfg.disabled_proto_mask = (1UL << 5);
  assert(eng.settingsMut().apply(cfg));
  eng.onPromiscuousFrame(frame);
  assert(custom6.promisc_rx_.size() == 1U);  // Unchanged!

  // Re-enable bit 5
  cfg.disabled_proto_mask = 0UL;
  assert(eng.settingsMut().apply(cfg));

  // 7. Generalized PortId (port=2 reserved bus) isolation & out-of-bounds port safety
  hal.clearOutputs();
  const PortId kPortAux2 = 2U;
  sendStr(eng, kPortAux2, "X6+HELLO\n");
  assert(hasPrefix(hal.port_lines_[kPortAux2], "@CUSTOM\tcustom6\tPORT=2"));
  assert(hal.usb_lines_.empty());
  assert(hal.uart_lines_.empty());

  hal.clearOutputs();
  sendStr(eng, kPortAux2, "C5+HELLO\n");
  assert(hasPrefix(hal.port_lines_[kPortAux2], "@OK\tC5P\t1.0\t"));
  assert(hal.usb_lines_.empty());
  assert(hal.uart_lines_.empty());

  // Out-of-bounds PortId must safely no-op without memory corruption
  eng.notifyPortHardwareError(kC5cMaxPorts);
  eng.notifyPortHardwareError(255U);
  eng.feedByte(kC5cMaxPorts, 'P');
  eng.feedBytes(255U, reinterpret_cast<const uint8_t*>("PING\n"), 5U);
  assert(!eng.isPortInRawStream(kC5cMaxPorts));
  assert(!eng.isPortInRawStream(255U));

  printf("  [PASS] test_sixth_custom_protocol_plugin_rawstream_promiscuous_and_port2\n");
}

// ===========================================================================
// Suite 5: Radio-Off idle power management & CardputerZero USB-close standby
// ===========================================================================
void test_radio_off_idle_and_usb_host_close_standby() {
  // 1. Explicit STOP -> enters Radio-Off after 5s; IDENT/INFO do NOT spuriously wake RF;
  //    SCAN wakes RF transparently and re-applies country regulatory mask.
  {
    MockHal hal;
    const uint8_t b_env[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x06};
    hal.canned_aps_.push_back(MockHal::makeAp(b_env, "EnvAP", 6, -58));
    MemorySettingsHal nvs;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();
    assert(eng.isRadioPowered());
    assert(hal.radio_enabled_);

    sendStr(eng, kPortUsb, "STOP\n");
    eng.tick();
    assert(eng.isRadioPowered());  // Still within 5s grace window

    hal.now_ms_ += kC5cRadioIdleOffMs - 1U;
    eng.tick();
    assert(eng.isRadioPowered());

    hal.now_ms_ += 1U;
    eng.tick();
    assert(!eng.isRadioPowered());
    assert(!hal.radio_enabled_);
    assert(hal.radio_power_off_calls_ >= 1);

    // Querying IDENT / INFO while Radio-Off MUST keep RF powered down & report radioPower: OFF
    hal.clearOutputs();
    const int on_before = hal.radio_power_on_calls_;
    sendStr(eng, kPortUsb, "INFO\n");
    assert(hasPrefix(hal.usb_lines_, "radioPower: OFF"));
    assert(!eng.isRadioPowered());
    assert(hal.radio_power_on_calls_ == on_before);

    // Changing country while Radio-Off defers applyCountry() until RF wakes
    const int cc_before = hal.apply_country_calls_;
    assert(eng.radioMut().setCountry("JP"));
    assert(hal.apply_country_calls_ == cc_before);

    // Issuing SCAN wakes RF transparently and applies deferred JP country rule
    hal.clearOutputs();
    sendStr(eng, kPortUsb, "SCAN\n");
    assert(eng.isRadioPowered());
    assert(hal.radio_enabled_);
    assert(hal.radio_power_on_calls_ == on_before + 1);
    assert(hal.apply_country_calls_ == cc_before + 1);
    assert(strcmp(hal.last_country_.cc, "JP") == 0);
    assert(hal.erase_phy_cal_calls_ == 0);
    assert(!hal.recorded_scans_.empty());
  }

  // 2. CardputerZero USB close standby: USB host opens -> runs QM #START -> host closes port:
  //    After 5s, USB session exits, background Evil stays paused, RF enters Radio-Off (no light sleep).
  //    Re-opening USB port + sending #HELLO/#START seamlessly resumes with zero hard reset.
  {
    MockHal hal;
    const uint8_t b_env[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x06};
    hal.canned_aps_.push_back(MockHal::makeAp(b_env, "EnvAP", 6, -58));
    MemorySettingsHal nvs;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();

    sendStr(eng, kPortUsb, "#HELLO\n#START\n");
    assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
    assert(eng.qm().isRunning());
    assert(eng.isRadioPowered());

    // Host closes /dev/ttyACM0 (DTR/CDC drops)
    hal.usb_host_connected_ = false;
    eng.tick();
    assert(eng.qm().isRunning());
    assert(!eng.isUsbClosedStandby());

    hal.now_ms_ += kC5cRadioIdleOffMs;
    eng.tick();
    assert(eng.isUsbClosedStandby());
    assert(eng.activeSessionProtocol() == ProtocolId::None);
    assert(!eng.qm().isRunning());
    assert(eng.radio().isEspNowPaused());
    assert(!eng.isRadioPowered());
    assert(!hal.radio_enabled_);

    // Background ticks while USB remains closed MUST NOT wake RF or run background Evil
    const size_t scans_before = hal.recorded_scans_.size();
    hal.now_ms_ += 15000U;
    eng.tick();
    assert(!eng.isRadioPowered());
    assert(hal.recorded_scans_.size() == scans_before);

    // Host re-opens /dev/ttyACM0 (zero hard reset): multiple ticks BEFORE first command MUST NOT
    // let background Evil spuriously wake RF or block the incoming #HELLO.
    hal.usb_host_connected_ = true;
    hal.clearOutputs();
    for (int t = 0; t < 10; ++t) {
      hal.now_ms_ += 300U;
      eng.tick();
      assert(!eng.isRadioPowered());
      assert(hal.recorded_scans_.empty());
    }
    sendStr(eng, kPortUsb, "#HELLO\n");
    assert(hasPrefix(hal.usb_lines_, "@H,1,"));
    assert(!eng.isUsbClosedStandby());
    // Pure #HELLO without #START keeps RF off until actual scan
    assert(!eng.isRadioPowered());
    sendStr(eng, kPortUsb, "#START\n");
    hal.now_ms_ += 100U;
    eng.tick();
    assert(eng.isRadioPowered());
    assert(hal.radio_enabled_);
    assert(!hal.recorded_scans_.empty());

    // While USB stays open, #STOP idles the QM session -> Radio-Off after 5s, transparent wake on #START
    sendStr(eng, kPortUsb, "#STOP\n");
    assert(!eng.qm().isRunning());
    assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
    hal.now_ms_ += kC5cRadioIdleOffMs;
    eng.tick();
    assert(!eng.isRadioPowered());
    hal.clearOutputs();
    sendStr(eng, kPortUsb, "#START\n");
    hal.now_ms_ += 100U;
    eng.tick();
    assert(eng.isRadioPowered());
    assert(!hal.recorded_scans_.empty());
  }

  // 3. DTR-less USB client (isUsbHostConnected() always false): active USB session MUST NOT be killed after 5s
  {
    MockHal hal;
    hal.usb_host_connected_ = false;
    MemorySettingsHal nvs;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();

    sendStr(eng, kPortUsb, "#HELLO\n#START\n");
    assert(eng.qm().isRunning());
    for (int t = 0; t < 10; ++t) {
      hal.now_ms_ += 1000U;
      eng.tick();
      assert(eng.qm().isRunning());
      assert(!eng.isUsbClosedStandby());
      assert(eng.isRadioPowered());
    }
  }

  // 4. Cardputer ADV pure top-port (USB never connected) + hot UART1 takeover after USB standby
  {
    MockHal hal;
    hal.usb_host_connected_ = false;
    const uint8_t bssid[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01};
    hal.canned_aps_.push_back(MockHal::makeAp(bssid, "AdvTest", 1, -55));
    MemorySettingsHal nvs;
    CompanionEngine eng(hal, hal, hal, &nvs);
    eng.begin();

    hal.now_ms_ += 10000U;
    eng.tick();
    assert(!eng.isUsbClosedStandby());
    assert(!eng.radio().isEspNowPaused());
    assert(eng.isRadioPowered());
    assert(!hal.recorded_scans_.empty());
    assert(!hal.recorded_espnow_.empty());

    // Hot-plug USB, disconnect -> standby, then UART1 START takeover MUST keep ADV background alive >10s
    hal.usb_host_connected_ = true;
    eng.tick();
    hal.usb_host_connected_ = false;
    eng.tick();
    hal.now_ms_ += kC5cRadioIdleOffMs;
    eng.tick();
    assert(eng.isUsbClosedStandby());
    assert(!eng.isRadioPowered());

    sendStr(eng, kPortUart1, "START\n");
    assert(!eng.isUsbClosedStandby());
    hal.clearOutputs();
    hal.now_ms_ += 10000U;
    eng.tick();
    assert(!eng.isUsbClosedStandby());
    assert(!eng.radio().isEspNowPaused());
    assert(eng.isRadioPowered());
    assert(!hal.recorded_scans_.empty());
  }

  printf("  [PASS] test_radio_off_idle_and_usb_host_close_standby\n");
}

}  // namespace

int main() {
  printf("Running ESP32-C5 Companion architecture test matrix (fw=%s)...\n", C5C_FW_VERSION);
  test_exhaustive_five_protocol_lexical_zero_collision_matrix();
  test_session_scratch_pool_zeroing_and_crosstalk_isolation();
  test_settings_store_nvs_boundaries_and_disabled_proto_mask();
  test_sixth_custom_protocol_plugin_rawstream_promiscuous_and_port2();
  test_radio_off_idle_and_usb_host_close_standby();
  printf("ALL OC5-ARCH-04 ARCHITECTURE MATRIX TESTS PASSED.\n");
  return 0;
}
