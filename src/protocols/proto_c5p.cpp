#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_C5P
#include "proto_c5p.h"

#include <stdio.h>
#include <string.h>

#include "../core/c5c_format.h"
#include "../core/wifi_mgmt_parser.h"

namespace c5c {

namespace {

static const ProtocolDescriptor kC5PlusDescriptor = {
    ProtocolId::C5Plus,
    "c5p",
    20U,
    static_cast<uint8_t>(kProtoCapSession | kProtoCapRawStream | kProtoCapSniffer),
    3U,
};

bool isSupportedV2Baud(uint32_t baud) {
  return baud == 0U || baud == 115200U || baud == 230400U ||
         baud == 460800U || baud == 921600U;
}

bool parseUnsignedDec(const char* s, size_t len, uint32_t* out) {
  if (!s || len == 0U || len > 9U || !out) return false;
  uint32_t v = 0U;
  for (size_t i = 0; i < len; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10U + static_cast<uint32_t>(s[i] - '0');
  }
  *out = v;
  return true;
}

bool parseHex16(const char* s, size_t len, uint16_t* out) {
  if (!s || len == 0U || !out) return false;
  size_t pos = 0U;
  if (len >= 2U && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
    pos = 2U;
  }
  const size_t digits = len - pos;
  if (digits == 0U || digits > 4U) return false;
  uint16_t v = 0U;
  for (size_t i = pos; i < len; ++i) {
    const char c = s[i];
    uint16_t d = 0U;
    if (c >= '0' && c <= '9') d = static_cast<uint16_t>(c - '0');
    else if (c >= 'a' && c <= 'f') d = static_cast<uint16_t>(10 + (c - 'a'));
    else if (c >= 'A' && c <= 'F') d = static_cast<uint16_t>(10 + (c - 'A'));
    else return false;
    v = static_cast<uint16_t>((v << 4U) | d);
  }
  *out = v;
  return true;
}

int8_t clampRssi(int rssi) {
  if (rssi < -127) return -127;
  if (rssi > 0) return 0;
  return static_cast<int8_t>(rssi);
}

uint8_t encodeRssiOffset(int8_t rssi) {
  const int v = static_cast<int>(clampRssi(rssi)) + 128;
  if (v < 0) return 0U;
  if (v > 255) return 255U;
  return static_cast<uint8_t>(v);
}

uint16_t safeAgeMs16(uint32_t now_ms, uint32_t ts_ms) {
  const uint32_t delta = now_ms - ts_ms;
  if (delta >= 0x80000000UL) return 0U;
  return static_cast<uint16_t>(delta > 65535UL ? 65535UL : delta);
}

uint32_t hashBssidCh(const uint8_t bssid[6], uint8_t ch) {
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < 6U; ++i) {
    h ^= static_cast<uint32_t>(bssid[i]);
    h *= 16777619UL;
  }
  h ^= static_cast<uint32_t>(ch);
  h *= 16777619UL;
  return h;
}

}  // namespace

ProtoC5Plus::ProtoC5Plus(RadioCore& radio,
                         ITransportHal& transport,
                         RadioArbiter* arbiter,
                         ISystemHal* sys)
    : radio_(radio),
      transport_(transport),
      arbiter_(arbiter),
      sys_(sys),
      pool_(nullptr),
      json_mode_(false),
      scan_pending_(false),
      scan_lease_held_(false),
      scan_port_(kPortUsb),
      v2_state_(V2State::Off),
      v2_port_(kPortUsb),
      v2_lease_held_(false),
      last_tick_ms_(0U) {}

const ProtocolDescriptor& ProtoC5Plus::descriptor() const {
  return kC5PlusDescriptor;
}

bool ProtoC5Plus::parseV2BaudCmd(const char* line,
                                 size_t len,
                                 uint32_t* out_baud,
                                 uint16_t* out_token) {
  // Exact format: C5+BAUD\t<rate>\t<hex16>
  static constexpr const char kPrefix[] = "C5+BAUD\t";
  static constexpr size_t kPrefixLen = sizeof(kPrefix) - 1U;
  if (!line || len <= kPrefixLen || memcmp(line, kPrefix, kPrefixLen) != 0) {
    return false;
  }
  size_t tab2 = kPrefixLen;
  while (tab2 < len && line[tab2] != '\t') {
    tab2++;
  }
  if (tab2 == kPrefixLen || tab2 + 1U >= len) {
    return false;
  }
  // Reject extra tabs
  for (size_t i = tab2 + 1U; i < len; ++i) {
    if (line[i] == '\t') return false;
  }
  uint32_t baud = 0U;
  uint16_t tok = 0U;
  if (!parseUnsignedDec(line + kPrefixLen, tab2 - kPrefixLen, &baud)) {
    return false;
  }
  if (!isSupportedV2Baud(baud)) {
    return false;
  }
  if (!parseHex16(line + tab2 + 1U, len - (tab2 + 1U), &tok)) {
    return false;
  }
  if (out_baud) *out_baud = baud;
  if (out_token) *out_token = tok;
  return true;
}

MatchResult ProtoC5Plus::matchLine(const char* line,
                                   size_t len,
                                   bool is_active_session,
                                   PortId port) const {
  (void)is_active_session;
  (void)port;
  if (!line || len < 3U || !fmt::strStartsWith(line, len, "C5+")) {
    return MatchResult::NoMatch;
  }
  if (fmt::strEq(line, len, "C5+QUIET")) {
    return MatchResult::MatchQuiet;
  }
  if (fmt::strEq(line, len, "C5+HELLO") ||
      fmt::strEq(line, len, "C5+IDENT") ||
      fmt::strEq(line, len, "C5+SCAN") ||
      fmt::strEq(line, len, "C5+SCAN ALL") ||
      fmt::strEq(line, len, "C5+SCAN 2G") ||
      fmt::strEq(line, len, "C5+SCAN 5G") ||
      fmt::strEq(line, len, "C5+STOP") ||
      fmt::strEq(line, len, "C5+JSON") ||
      fmt::strEq(line, len, "C5+JSON 0") ||
      fmt::strEq(line, len, "C5+JSON 1")) {
    return MatchResult::Match;
  }
  // C5+ v2.0 tab-delimited capability handshake: C5+HELLO\tv=2.0...
  // Note: strictly requires '\t' (never matches "C5+HELLO " trailing space negative case).
  if (len > 9U && memcmp(line, "C5+HELLO\t", 9U) == 0) {
    return MatchResult::Match;
  }
  // C5+ v2.0 2PC baud switch: C5+BAUD\t<rate>\t<hex_token>
  if (parseV2BaudCmd(line, len, nullptr, nullptr)) {
    return MatchResult::Match;
  }
  return MatchResult::NoMatch;
}

void ProtoC5Plus::reset() {
  cancelPendingScan();
  stopV2RadioActivities();
  disarmTx();
  if (v2_lease_held_ && arbiter_) {
    arbiter_->release(ProtocolId::C5Plus);
  }
  v2_lease_held_ = false;
  v2_state_ = V2State::Off;
  pool_ = nullptr;
  json_mode_ = false;
  last_tick_ms_ = 0U;
}

void ProtoC5Plus::onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) {
  v2_port_ = port;
  if (scratch_pool && pool_bytes >= sizeof(C5pV2ScratchPool)) {
    pool_ = static_cast<C5pV2ScratchPool*>(scratch_pool);
  } else {
    pool_ = nullptr;
  }
}

void ProtoC5Plus::onSessionExit() {
  stopV2RadioActivities();
  disarmTx();
  if (v2_lease_held_ && arbiter_) {
    arbiter_->release(ProtocolId::C5Plus);
  }
  v2_lease_held_ = false;
  v2_state_ = V2State::Off;
  pool_ = nullptr;
}

bool ProtoC5Plus::isRadioBusy() const {
  if (scan_pending_) return true;
  if (v2_state_ == V2State::Active && pool_ != nullptr) {
    return pool_->v2_sweep_running || pool_->sniff_active || pool_->tx_armed ||
           (pool_->scan_mode != c5pv2::ScanCfgMode::Stop);
  }
  return false;
}

bool ProtoC5Plus::blocksIdleQuiet() const {
  if (scan_pending_ && (scan_port_ == kPortUart1)) {
    return true;
  }
  // During BaudVerify / Active on UART1, C5+ v2.0 owns its own 250ms / 1500ms dead-man switch.
  if ((v2_state_ == V2State::BaudVerify || v2_state_ == V2State::Active) &&
      (v2_port_ == kPortUart1)) {
    return true;
  }
  return false;
}

void ProtoC5Plus::cancelPendingScan() {
  radio_.abortSweepByOwner(ProtocolId::C5Plus);
  if (scan_lease_held_ && arbiter_) {
    arbiter_->release(ProtocolId::C5Plus);
  }
  scan_pending_ = false;
  scan_lease_held_ = false;
}

void ProtoC5Plus::finishPendingScan() {
  const PortId target = scan_port_;
  const bool had_lease = scan_lease_held_;
  scan_pending_ = false;
  scan_lease_held_ = false;
  if (had_lease && arbiter_) {
    arbiter_->release(ProtocolId::C5Plus);
  }
  if (target == kPortUart1 && !transport_.isUartTxAttached()) {
    return;
  }
  emitScanResults(target);
  if (target == kPortUart1) {
    transport_.uartTxFlush();
  }
}

void ProtoC5Plus::sendLine(PortId target, const char* s) {
  fmt::writeLineStr(transport_, target, s);
}

void ProtoC5Plus::sanitizeTsv(const uint8_t* src, size_t src_len, char* out, size_t out_cap) {
  fmt::sanitizeAscii(src, src_len, out, out_cap, "\t");
}

void ProtoC5Plus::escapeJson(const uint8_t* src, size_t src_len, char* out, size_t out_cap) {
  if (!out || out_cap == 0) return;
  size_t w = 0;
  for (size_t i = 0; i < src_len && w + 2 < out_cap; ++i) {
    const uint8_t c = src[i];
    if (c == '"' || c == '\\') {
      out[w++] = '\\';
      out[w++] = static_cast<char>(c);
    } else if (c >= 0x20U && c <= 0x7EU) {
      out[w++] = static_cast<char>(c);
    } else {
      out[w++] = ' ';
    }
  }
  out[w] = '\0';
}

void ProtoC5Plus::emitHello(PortId target) {
  if (json_mode_) {
    sendLine(target, "{\"type\":\"ok\",\"proto\":\"C5P\",\"ver\":\"1.0\",\"chip\":\"ESP32-C5\",\"bands\":[\"2G\",\"5G\"]}");
  } else {
    sendLine(target, "@OK\tC5P\t1.0\tESP32-C5\t2G,5G");
  }
}

void ProtoC5Plus::emitHelloV2Ack(PortId target) {
  char line[kC5cMaxLineBytes];
  const CountryRule& cc = radio_.currentCountry();
#if C5C_ENABLE_RESEARCH_TX
  static constexpr const char kCaps[] =
      "SCAN_2G,SCAN_5G,DFS_PAS,BIN_COBS,SNIFF_EAPOL,SPEC_HIST,TX_NON_DFS";
#else
  static constexpr const char kCaps[] =
      "SCAN_2G,SCAN_5G,DFS_PAS,BIN_COBS,SNIFF_EAPOL,SPEC_HIST";
#endif
  snprintf(line,
           sizeof(line),
           "C5+HELLO_ACK\tv=2.0\tfw=%s\tcaps=%s\treg=%c%c\tbrand=%s\tdevice=%s\trev=%s\tgnss=%s",
           C5C_FW_VERSION,
           kCaps,
           cc.cc[0] ? cc.cc[0] : 'U',
           cc.cc[1] ? cc.cc[1] : 'S',
           C5C_BRAND_NAME,
           C5C_DEVICE_ID,
           C5C_HW_REV,
           C5C_GNSS_PROFILE);
  sendLine(target, line);
}

void ProtoC5Plus::emitScanResults(PortId target) {
  size_t count = 0;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    const ApRecord& ap = radio_.slot(i);
    if (!ap.used) continue;
    char bssid[18];
    formatMacUpper(ap.bssid, bssid);
    char line[kC5cMaxLineBytes];

    if (json_mode_) {
      char ssid[72];
      escapeJson(ap.ssid, ap.ssid_len, ssid, sizeof(ssid));
      snprintf(line, sizeof(line),
               "{\"type\":\"ap\",\"bssid\":\"%s\",\"ch\":%u,\"rssi\":%d,\"enc\":\"%s\",\"ssid\":\"%s\"}",
               bssid,
               static_cast<unsigned>(ap.channel),
               static_cast<int>(ap.rssi),
               authToC5pName(ap.auth),
               ssid);
    } else {
      char ssid[40];
      sanitizeTsv(ap.ssid, ap.ssid_len, ssid, sizeof(ssid));
      snprintf(line, sizeof(line),
               "@AP\t%s\t%u\t%d\t%s\t%s",
               bssid,
               static_cast<unsigned>(ap.channel),
               static_cast<int>(ap.rssi),
               authToC5pName(ap.auth),
               ssid);
    }
    sendLine(target, line);
    count++;
  }

  char done[64];
  if (json_mode_) {
    snprintf(done, sizeof(done), "{\"type\":\"done\",\"count\":%u}", static_cast<unsigned>(count));
  } else {
    snprintf(done, sizeof(done), "@DONE\t%u", static_cast<unsigned>(count));
  }
  sendLine(target, done);
}

// =============================================================================
// C5+ v2.0 Binary Protocol Core
// =============================================================================

void ProtoC5Plus::initV2Scratch(uint32_t now_ms) {
  if (!pool_) return;
  memset(pool_, 0, sizeof(*pool_));
  pool_->last_rx_valid_ms = now_ms;
  pool_->last_hb_tx_ms = now_ms;
  pool_->last_spec_tx_ms = now_ms;
  pool_->scan_mode = c5pv2::ScanCfgMode::Stop;
  pool_->band_mask = c5pv2::kBandMask2G | c5pv2::kBandMask5G;
  pool_->cfg_flags = c5pv2::kScanCfgEmitSpecHist;
  pool_->noise_calib = -95;
  pool_->last_reported_gen = radio_.nextGeneration();
  pool_->next_sweep_allowed_ms = now_ms;
  for (size_t i = 0; i < c5pv2::kSpecBins2gCount; ++i) {
    pool_->bins_2g[i].peak_rssi = -127;
    pool_->bins_2g[i].ema_floor = -96;
  }
  for (size_t i = 0; i < c5pv2::kSpecBins5gCount; ++i) {
    pool_->bins_5g[i].peak_rssi = -127;
    pool_->bins_5g[i].ema_floor = -96;
  }
}

void ProtoC5Plus::stopV2RadioActivities() {
  if (!pool_) return;
  if (pool_->v2_sweep_running) {
    radio_.abortSweepByOwner(ProtocolId::C5Plus);
    pool_->v2_sweep_running = false;
  }
  if (pool_->sniff_active) {
    radio_.setPromiscuous(false, 0U);
    radio_.setPromiscuousDataEapol(false);
    pool_->sniff_active = false;
  }
  pool_->scan_mode = c5pv2::ScanCfgMode::Stop;
}

void ProtoC5Plus::disarmTx() {
  if (!pool_) return;
  pool_->tx_armed = false;
  pool_->tx_challenge_pending = false;
  pool_->tx_nonce = 0U;
  pool_->tx_lease_until_ms = 0U;
  // Intentionally preserve tx_window_head/count/ms across disarm/re-arm so CmdStop cannot reset 20fps limit
}

void ProtoC5Plus::tripCircuitBreaker(DispatchEffect& effect) {
  stopV2RadioActivities();
  disarmTx();
  if (v2_lease_held_ && arbiter_) {
    arbiter_->release(ProtocolId::C5Plus);
    v2_lease_held_ = false;
  }
  v2_state_ = V2State::Off;
  effect.exit_raw_stream = true;
  effect.request_bg_resume = true;
  if (v2_port_ == kPortUart1) {
    effect.request_quiet = true;
  }
}

bool ProtoC5Plus::sendV2Frame(c5pv2::MsgType type,
                              uint8_t flags,
                              const uint8_t* payload,
                              size_t payload_len,
                              QosClass qos) {
  if (!pool_) return false;

  // 4-level QoS backpressure gate against the 32-slot SPSC ring occupancy:
  //   P0 (control ack/pong/hb/err): never dropped by SPSC watermark
  //   P0Sniff (MSG_SNIFF_EAPOL 0x31): dropped only if ring completely full (>=31)
  //   P1 (MSG_AP_NEW 0x10 / MSG_SPEC_HIST 0x22): deferred when used >= 26 (81%)
  //   P2 (MSG_STA_PROBE 0x12): dropped when used >= 18 (56%)
  //   P3 (repeated Beacon): dropped when used >= 10 (31%)
  const size_t spsc_used = radio_.promiscuousQueueUsed();
  if (qos == QosClass::P0Sniff && spsc_used >= 31U) {
    pool_->drop_p0++;
    return false;
  }
  if (qos == QosClass::P1Primary && spsc_used >= 26U) {
    pool_->drop_p1++;
    return false;
  }
  if (qos == QosClass::P2Probe && spsc_used >= 18U) {
    pool_->drop_p2++;
    return false;
  }
  if (qos == QosClass::P3Beacon && spsc_used >= 10U) {
    pool_->drop_p3++;
    return false;
  }

  uint8_t wire[c5pv2::kMaxWireBytes];
  const uint8_t seq = pool_->tx_seq++;
  const size_t wire_len = c5pv2::encodeWireFrame(
      type, flags, seq, payload, payload_len, wire, sizeof(wire));
  if (wire_len == 0U) {
    return false;
  }
  const bool ok = transport_.writeRawBytes(v2_port_, wire, wire_len);
  if (!ok) {
    switch (qos) {
      case QosClass::P0Control:
      case QosClass::P0Sniff:   pool_->drop_p0++; break;
      case QosClass::P1Primary: pool_->drop_p1++; break;
      case QosClass::P2Probe:   pool_->drop_p2++; break;
      case QosClass::P3Beacon:  pool_->drop_p3++; break;
    }
  }
  return ok;
}

void ProtoC5Plus::sendV2Ack(c5pv2::MsgType ref_type, uint8_t ref_seq) {
  uint8_t pl[3];
  pl[0] = static_cast<uint8_t>(ref_type);
  pl[1] = ref_seq;
  pl[2] = static_cast<uint8_t>(c5pv2::ErrCode::Ok);
  (void)sendV2Frame(c5pv2::MsgType::Ack, 0U, pl, sizeof(pl), QosClass::P0Control);
}

void ProtoC5Plus::sendV2Err(c5pv2::MsgType ref_type, uint8_t ref_seq, c5pv2::ErrCode code) {
  uint8_t pl[3];
  pl[0] = static_cast<uint8_t>(ref_type);
  pl[1] = ref_seq;
  pl[2] = static_cast<uint8_t>(code);
  (void)sendV2Frame(c5pv2::MsgType::Err, 0U, pl, sizeof(pl), QosClass::P0Control);
}

void ProtoC5Plus::emitV2Heartbeat(uint32_t now_ms) {
  if (!pool_) return;
  uint8_t pl[19];
  c5pv2::writeLe32(pl + 0U, now_ms);

  uint8_t sf = 0U;
  if (pool_->v2_sweep_running ||
      pool_->scan_mode == c5pv2::ScanCfgMode::FullK1 ||
      pool_->scan_mode == c5pv2::ScanCfgMode::FastK3 ||
      pool_->scan_mode == c5pv2::ScanCfgMode::PassiveOnly) {
    sf |= c5pv2::kHbStateScanning;
  }
  if (pool_->sniff_active) sf |= c5pv2::kHbStateSniffing;
  if (pool_->tx_armed) sf |= c5pv2::kHbStateTxArmed;
  if (pool_->scan_mode == c5pv2::ScanCfgMode::FastK3) sf |= c5pv2::kHbStateFastK3;
  if (pool_->scan_mode == c5pv2::ScanCfgMode::PassiveOnly) sf |= c5pv2::kHbStatePassive;
  pl[4] = sf;
  pl[5] = pool_->cur_ch;
  const size_t used = radio_.promiscuousQueueUsed();
  pl[6] = static_cast<uint8_t>(used > 255U ? 255U : used);

  uint16_t tx_rem = 0U;
  if (pool_->tx_armed) {
    const int32_t rem = static_cast<int32_t>(pool_->tx_lease_until_ms - now_ms);
    if (rem > 0) {
      tx_rem = static_cast<uint16_t>(rem > 65535 ? 65535 : rem);
    }
  }
  c5pv2::writeLe16(pl + 7U, tx_rem);
  c5pv2::writeLe16(pl + 9U, pool_->drop_p0);
  c5pv2::writeLe16(pl + 11U, pool_->drop_p1);
  c5pv2::writeLe16(pl + 13U, pool_->drop_p2);
  c5pv2::writeLe16(pl + 15U, pool_->drop_p3);
  const uint32_t heap_kb = sys_ ? (sys_->freeHeapBytes() / 1024U) : 0U;
  c5pv2::writeLe16(pl + 17U, static_cast<uint16_t>(heap_kb > 65535U ? 65535U : heap_kb));

  (void)sendV2Frame(c5pv2::MsgType::Heartbeat, 0U, pl, sizeof(pl), QosClass::P0Control);
  pool_->last_hb_tx_ms = now_ms;
}

void ProtoC5Plus::updateSpecFromChannelObs(uint8_t ch,
                                           int8_t rssi,
                                           uint8_t ap_count_hint,
                                           uint8_t airtime_inc) {
  if (!pool_) return;
  C5pV2SpecBin* bin = nullptr;
  if (ch >= 1U && ch <= c5pv2::kSpecBins2gCount) {
    bin = &pool_->bins_2g[ch - 1U];
  } else {
    const uint8_t bit = channel5gToBitIndex(ch);
    if (bit >= 1U && bit <= c5pv2::kSpecBins5gCount) {
      bin = &pool_->bins_5g[bit - 1U];
    }
  }
  if (!bin) return;

  const int8_t r = clampRssi(rssi);
  if (r > bin->peak_rssi) {
    bin->peak_rssi = r;
  }
  // Smooth EMA floor tracking: 7/8 old + 1/8 new observation (clamped <= -30 dBm)
  const int floor_sample = (r < -30) ? static_cast<int>(r) : -30;
  const int ema = (static_cast<int>(bin->ema_floor) * 7 + floor_sample) / 8;
  bin->ema_floor = clampRssi(ema);

  if (ap_count_hint > bin->ap_cnt) {
    bin->ap_cnt = (ap_count_hint > 7U) ? 7U : ap_count_hint;
  }
  const unsigned next_air = static_cast<unsigned>(bin->airtime_score) + airtime_inc;
  bin->airtime_score = static_cast<uint8_t>(next_air > 31U ? 31U : next_air);
  pool_->cur_ch = ch;
}

void ProtoC5Plus::decaySpecBins() {
  if (!pool_) return;
  auto decay = [](C5pV2SpecBin& b) {
    if (b.peak_rssi > -120) {
      b.peak_rssi = static_cast<int8_t>(b.peak_rssi - 2);
    } else {
      b.peak_rssi = -127;
      b.ap_cnt = 0U;
    }
    if (b.ema_floor > -96) {
      b.ema_floor = static_cast<int8_t>(b.ema_floor - 1);
    }
    if (b.airtime_score > 0U) {
      b.airtime_score = static_cast<uint8_t>(b.airtime_score > 2U ? (b.airtime_score - 2U) : 0U);
    }
  };
  for (size_t i = 0; i < c5pv2::kSpecBins2gCount; ++i) {
    decay(pool_->bins_2g[i]);
  }
  for (size_t i = 0; i < c5pv2::kSpecBins5gCount; ++i) {
    decay(pool_->bins_5g[i]);
  }
}

void ProtoC5Plus::emitV2SpecHist(uint32_t now_ms) {
  if (!pool_) return;
  uint8_t pl[c5pv2::kSpecHistPayloadLen];
  memset(pl, 0, sizeof(pl));

  // Header [0..5]
  c5pv2::writeLe16(pl + 0U, pool_->sweep_seq);
  pl[2] = pool_->cur_ch;
  pl[3] = pool_->cur_dwell_ms;
  const size_t used = radio_.promiscuousQueueUsed();
  pl[4] = static_cast<uint8_t>(used > 255U ? 255U : used);
  pl[5] = static_cast<uint8_t>(pool_->noise_calib);

  // Bins_2G [6..44] (13 x 3B)
  for (size_t i = 0; i < c5pv2::kSpecBins2gCount; ++i) {
    const C5pV2SpecBin& b = pool_->bins_2g[i];
    const size_t off = 6U + i * 3U;
    pl[off + 0U] = encodeRssiOffset(b.peak_rssi);
    pl[off + 1U] = encodeRssiOffset(b.ema_floor);
    pl[off + 2U] = static_cast<uint8_t>(((b.ap_cnt & 0x07U) << 5U) | (b.airtime_score & 0x1FU));
  }

  // Bins_5G [45..119] (25 x 3B: UNII-1 / UNII-2A / UNII-2C / UNII-3)
  for (size_t i = 0; i < c5pv2::kSpecBins5gCount; ++i) {
    const C5pV2SpecBin& b = pool_->bins_5g[i];
    const size_t off = 45U + i * 3U;
    pl[off + 0U] = encodeRssiOffset(b.peak_rssi);
    pl[off + 1U] = encodeRssiOffset(b.ema_floor);
    pl[off + 2U] = static_cast<uint8_t>(((b.ap_cnt & 0x07U) << 5U) | (b.airtime_score & 0x1FU));
  }

  if (sendV2Frame(c5pv2::MsgType::SpecHist, 0U, pl, sizeof(pl), QosClass::P1Primary)) {
    pool_->last_spec_tx_ms = now_ms;
    decaySpecBins();
  }
}

void ProtoC5Plus::emitV2ApRecord(const ApRecord& ap, uint32_t now_ms, QosClass qos) {
  uint8_t pl[16U + 32U];
  memcpy(pl + 0U, ap.bssid, 6U);
  pl[6] = ap.channel;
  pl[7] = static_cast<uint8_t>(ap.rssi);
  pl[8] = static_cast<uint8_t>(ap.auth);
  pl[9] = static_cast<uint8_t>(ap.pairwise_cipher);
  pl[10] = static_cast<uint8_t>(ap.group_cipher);
  c5pv2::writeLe16(pl + 11U, ap.flags);
  c5pv2::writeLe16(pl + 13U, safeAgeMs16(now_ms, ap.last_seen_ms));
  const uint8_t slen = (ap.ssid_len <= 32U) ? ap.ssid_len : 32U;
  pl[15] = slen;
  if (slen > 0U) {
    memcpy(pl + 16U, ap.ssid, slen);
  }
  (void)sendV2Frame(c5pv2::MsgType::ApNew, 0U, pl, 16U + slen, qos);
}

void ProtoC5Plus::emitV2EapolFragmented(const PromiscuousFrame& frame, c5pv2::SniffKind kind) {
  if (!frame.payload || frame.payload_len == 0U) return;
  static constexpr size_t kSniffHdrBytes = 7U;
  static constexpr size_t kMaxChunkBytes = c5pv2::kMaxPayloadBytes - kSniffHdrBytes;  // 239 B

  size_t off = 0U;
  const size_t total = frame.payload_len;
  uint8_t frag_idx = 0U;
  while (off < total) {
    const size_t rem = total - off;
    const size_t chunk = (rem > kMaxChunkBytes) ? kMaxChunkBytes : rem;
    uint8_t flags = 0U;
    if (frag_idx > 0U) flags |= c5pv2::kFlagFragCont;
    if ((off + chunk) < total) flags |= c5pv2::kFlagMoreFrags;

    uint8_t pl[c5pv2::kMaxPayloadBytes];
    pl[0] = frame.channel;
    pl[1] = static_cast<uint8_t>(frame.rssi);
    pl[2] = static_cast<uint8_t>(kind);
    c5pv2::writeLe16(pl + 3U, static_cast<uint16_t>(total));
    c5pv2::writeLe16(pl + 5U, static_cast<uint16_t>(off));
    memcpy(pl + kSniffHdrBytes, frame.payload + off, chunk);

    if (!sendV2Frame(c5pv2::MsgType::SniffEapol,
                     flags,
                     pl,
                     kSniffHdrBytes + chunk,
                     QosClass::P0Sniff)) {
      break;
    }
    off += chunk;
    frag_idx++;
  }
}

bool ProtoC5Plus::shouldFilterBeaconDedupe(const uint8_t bssid[6],
                                           uint8_t ch,
                                           int8_t rssi,
                                           uint32_t now_ms) {
  if (!pool_) return false;
  const uint32_t key = hashBssidCh(bssid, ch);
  C5pV2DedupeEntry& entry = pool_->dedupe[key & 0xFFU];
  const uint16_t now_s = static_cast<uint16_t>((now_ms / 1000U) & 0xFFFFU);
  if ((entry.flags & 0x01U) != 0U && entry.key == key) {
    const uint16_t age_s = static_cast<uint16_t>(now_s - entry.last_seen_s);
    const int diff = static_cast<int>(rssi) - static_cast<int>(entry.last_rssi);
    const int abs_diff = (diff < 0) ? -diff : diff;
    if (age_s < 3U && abs_diff < 4) {
      return true;  // Duplicate beacon within 3s TTL and <4 dBm RSSI delta
    }
  }
  entry.key = key;
  entry.last_seen_s = now_s;
  entry.last_rssi = rssi;
  entry.flags = 0x01U;
  return false;
}

void ProtoC5Plus::launchNextV2Sweep(uint32_t now_ms) {
  if (!pool_) return;
  if (pool_->scan_mode != c5pv2::ScanCfgMode::FullK1 &&
      pool_->scan_mode != c5pv2::ScanCfgMode::FastK3 &&
      pool_->scan_mode != c5pv2::ScanCfgMode::PassiveOnly) {
    return;
  }

  BandMode band = BandMode::All;
  const bool want2g = (pool_->band_mask & c5pv2::kBandMask2G) != 0U;
  const bool want5g = (pool_->band_mask & c5pv2::kBandMask5G) != 0U;
  if (want2g && !want5g) band = BandMode::Band2G;
  else if (!want2g && want5g) band = BandMode::Band5G;

  ChannelBitmap bm{};
  uint16_t act_min = 28U;
  uint16_t act_max = 55U;
  uint16_t pas_ms  = 112U;
  bool force_passive = false;

  if (pool_->scan_mode == c5pv2::ScanCfgMode::FastK3) {
    bm = RadioCore::buildInterleavedBitmap(pool_->k3_bank_idx, band, radio_.currentCountry());
    act_min = 18U;
    act_max = 35U;
    pas_ms  = 106U;  // Locked 106 ms DFS inflection point (99.0% single-pass capture)
    pool_->cur_dwell_ms = 106U;
  } else if (pool_->scan_mode == c5pv2::ScanCfgMode::PassiveOnly) {
    bm = RadioCore::bitmapForBand(band, radio_.currentCountry());
    act_min = 0U;
    act_max = 0U;
    pas_ms  = 106U;
    force_passive = true;
    pool_->cur_dwell_ms = 106U;
  } else {
    bm = RadioCore::bitmapForBand(band, radio_.currentCountry());
    act_min = 28U;
    act_max = 55U;
    pas_ms  = 112U;
    pool_->cur_dwell_ms = 112U;
  }

  const bool started = radio_.startSweepAsync(
      ProtocolId::C5Plus, bm, act_min, act_max, pas_ms, true, v2_port_, force_passive);
  if (started) {
    pool_->v2_sweep_running = true;
  } else {
    pool_->v2_sweep_running = false;
    pool_->next_sweep_allowed_ms = now_ms + 200U;
  }
}

void ProtoC5Plus::consumeV2SweepIfReady(uint32_t now_ms) {
  if (!pool_ || !pool_->v2_sweep_running) return;
  SweepStats stats;
  if (!radio_.consumeSweepResult(ProtocolId::C5Plus, &stats)) {
    // Recover if an intervening action (e.g. TxRawFrame) aborted the underlying sweep
    if (!radio_.isSweepOwnedBy(ProtocolId::C5Plus)) {
      pool_->v2_sweep_running = false;
    }
    return;
  }
  pool_->v2_sweep_running = false;
  pool_->sweep_seq++;

  // Update per-channel spectrum bins & emit new/changed AP records under QoS
  for (uint16_t u = 0; u < stats.updated_count; ++u) {
    const uint16_t idx = stats.updated_indices[u];
    if (idx >= kC5cApTableCapacity) continue;
    const ApRecord& ap = radio_.slot(idx);
    if (!ap.used) continue;

    const uint16_t ch_cnt = radio_.countOnChannel(ap.channel);
    updateSpecFromChannelObs(
        ap.channel, ap.rssi, static_cast<uint8_t>(ch_cnt > 7U ? 7U : ch_cnt), 2U);

    // allocGeneration() returns next_generation_ before increment, so >= matches newly minted slots
    const bool is_fresh = (ap.first_seen_ms == ap.last_seen_ms) ||
                          (ap.generation >= pool_->last_reported_gen);
    if (is_fresh) {
      emitV2ApRecord(ap, now_ms, QosClass::P1Primary);
    } else if (!shouldFilterBeaconDedupe(ap.bssid, ap.channel, ap.rssi, now_ms)) {
      emitV2ApRecord(ap, now_ms, QosClass::P2Probe);
    }
  }
  pool_->last_reported_gen = radio_.nextGeneration();

  if (pool_->scan_mode == c5pv2::ScanCfgMode::FastK3) {
    pool_->k3_bank_idx = static_cast<uint8_t>((pool_->k3_bank_idx + 1U) % 3U);
  }
}

void ProtoC5Plus::handleV2Frame(const c5pv2::DecodedFrame& frame,
                                uint32_t now_ms,
                                DispatchEffect& effect) {
  if (!pool_) return;

  // Stage S3: BAUD_VERIFY only accepts matching MSG_PING(pending_token)
  if (v2_state_ == V2State::BaudVerify) {
    if (frame.type == c5pv2::MsgType::Ping && frame.payload_len == 2U) {
      const uint16_t rx_tok = c5pv2::readLe16(frame.payload);
      if (rx_tok == pool_->pending_token) {
        uint8_t pl[2];
        c5pv2::writeLe16(pl, rx_tok);
        (void)sendV2Frame(c5pv2::MsgType::Pong, 0U, pl, sizeof(pl), QosClass::P0Control);
        v2_state_ = V2State::Active;
        pool_->last_rx_valid_ms = now_ms;
        pool_->last_hb_tx_ms = now_ms;
        pool_->last_spec_tx_ms = now_ms;
        pool_->frm_err_count = 0U;
      }
    }
    return;
  }

  if (v2_state_ != V2State::Active) {
    return;
  }

  // Every valid COBS+CRC16 frame feeds the 1.5s dead-man watchdog and clears transient frm_err
  pool_->last_rx_valid_ms = now_ms;
  pool_->frm_err_count = 0U;

  switch (frame.type) {
    case c5pv2::MsgType::Ping: {
      if (frame.payload_len != 2U) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      (void)sendV2Frame(c5pv2::MsgType::Pong, 0U, frame.payload, 2U, QosClass::P0Control);
      return;
    }

    case c5pv2::MsgType::Heartbeat: {
      // Watchdog already fed above; optionally echo heartbeat if interval elapsed
      return;
    }

    case c5pv2::MsgType::CmdStop: {
      stopV2RadioActivities();
      disarmTx();
      if (v2_lease_held_ && arbiter_) {
        arbiter_->release(ProtocolId::C5Plus);
        v2_lease_held_ = false;
      }
      sendV2Ack(frame.type, frame.seq);
      return;
    }

    case c5pv2::MsgType::CmdQuiet: {
      stopV2RadioActivities();
      disarmTx();
      sendV2Ack(frame.type, frame.seq);
      tripCircuitBreaker(effect);
      return;
    }

    case c5pv2::MsgType::CmdSetCountry: {
      if (frame.payload_len != 2U) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      char cc[3] = {static_cast<char>(frame.payload[0]), static_cast<char>(frame.payload[1]), '\0'};
      if (!radio_.setCountry(cc)) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      sendV2Ack(frame.type, frame.seq);
      return;
    }

    case c5pv2::MsgType::CmdScanCfg: {
      if (frame.payload_len < 4U) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      const uint8_t raw_mode = frame.payload[0];
      if (raw_mode > static_cast<uint8_t>(c5pv2::ScanCfgMode::SniffCh)) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      const auto mode = static_cast<c5pv2::ScanCfgMode>(raw_mode);
      const uint8_t bmask = frame.payload[1];
      const uint8_t fch = frame.payload[2];
      const uint8_t cflags = frame.payload[3];

      if (mode == c5pv2::ScanCfgMode::Stop) {
        stopV2RadioActivities();
        if (v2_lease_held_ && arbiter_) {
          arbiter_->release(ProtocolId::C5Plus);
          v2_lease_held_ = false;
        }
        sendV2Ack(frame.type, frame.seq);
        return;
      }

      if (mode == c5pv2::ScanCfgMode::SniffCh) {
        if (!RadioCore::isChannelAllowedInCountry(fch, radio_.currentCountry())) {
          sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
          return;
        }
      } else if ((bmask & (c5pv2::kBandMask2G | c5pv2::kBandMask5G)) == 0U) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }

      if (arbiter_ && !v2_lease_held_) {
        if (!arbiter_->acquire(ProtocolId::C5Plus, RadioPriority::ForegroundSession)) {
          sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::Busy);
          return;
        }
        v2_lease_held_ = true;
      }

      stopV2RadioActivities();
      pool_->scan_mode = mode;
      pool_->band_mask = bmask;
      pool_->fixed_ch = fch;
      pool_->cfg_flags = cflags;
      pool_->k3_bank_idx = 0U;

      if (mode == c5pv2::ScanCfgMode::SniffCh) {
        pool_->cur_ch = fch;
        pool_->cur_dwell_ms = 0U;
        radio_.setPromiscuousDataEapol((cflags & c5pv2::kScanCfgEmitEapol) != 0U);
        radio_.setPromiscuous(true, fch);
        pool_->sniff_active = true;
      } else {
        launchNextV2Sweep(now_ms);
      }
      sendV2Ack(frame.type, frame.seq);
      return;
    }

#if C5C_ENABLE_RESEARCH_TX
    case c5pv2::MsgType::TxArmReq: {
      uint32_t nonce = radio_.randomU32();
      if (nonce == 0U) {
        nonce = 0x13572468UL;
      }
      pool_->tx_nonce = nonce;
      pool_->tx_challenge_pending = true;
      uint8_t pl[7];
      c5pv2::writeLe32(pl + 0U, nonce);
      c5pv2::writeLe16(pl + 4U, static_cast<uint16_t>(kC5pV2TxMaxLeaseMs));
      pl[6] = kC5pV2TxMaxFps;
      (void)sendV2Frame(c5pv2::MsgType::TxArmChallenge, 0U, pl, sizeof(pl), QosClass::P0Control);
      return;
    }

    case c5pv2::MsgType::TxArmConfirm: {
      if (frame.payload_len != 8U || !pool_->tx_challenge_pending) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      const uint32_t rx_nonce = c5pv2::readLe32(frame.payload + 0U);
      const uint32_t rx_tag   = c5pv2::readLe32(frame.payload + 4U);
      if (rx_nonce != pool_->tx_nonce || rx_tag != c5pv2::computeTxArmTag(pool_->tx_nonce)) {
        pool_->tx_challenge_pending = false;
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      if (arbiter_ && !v2_lease_held_) {
        if (!arbiter_->acquire(ProtocolId::C5Plus, RadioPriority::ForegroundSession)) {
          sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::Busy);
          return;
        }
        v2_lease_held_ = true;
      }
      pool_->tx_challenge_pending = false;
      pool_->tx_armed = true;
      pool_->tx_lease_until_ms = now_ms + kC5pV2TxMaxLeaseMs;
      sendV2Ack(frame.type, frame.seq);
      return;
    }

    case c5pv2::MsgType::TxRawFrame: {
      if (frame.payload_len < 4U) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }
      const uint8_t ch = frame.payload[0];
      const uint16_t flen = c5pv2::readLe16(frame.payload + 2U);
      if (static_cast<size_t>(flen) + 4U != static_cast<size_t>(frame.payload_len)) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }

      // Guard 2 (Immutable DFS & passive-only channel lockout — ALWAYS checked first!)
      if (!RadioCore::isTxAllowedChannel(ch, radio_.currentCountry())) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::DfsLockout);
        return;
      }

      // Guard 3a (Active 3s lease check)
      if (!pool_->tx_armed ||
          static_cast<int32_t>(now_ms - pool_->tx_lease_until_ms) >= 0) {
        disarmTx();
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::NotArmed);
        return;
      }

      // Frame header sanity check (24..242 B, unencrypted Mgmt or non-QoS Data)
      const uint8_t* raw_frame = frame.payload + 4U;
      if (!validateRawTxFrameHeader(raw_frame, flen)) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::InvalidArg);
        return;
      }

      // Guard 3b (Sliding 1000ms window <= 20 frames/s rate limiter)
      while (pool_->tx_window_count > 0U) {
        const uint32_t oldest = pool_->tx_window_ms[pool_->tx_window_head];
        if ((now_ms - oldest) >= 1000U) {
          pool_->tx_window_head =
              static_cast<uint8_t>((pool_->tx_window_head + 1U) % kC5pV2TxMaxFps);
          pool_->tx_window_count--;
        } else {
          break;
        }
      }
      if (pool_->tx_window_count >= kC5pV2TxMaxFps) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::RateLimit);
        return;
      }

      // Never allow cross-channel TX while sniffing a DFS/passive-only channel (zero DFS leak)
      if (pool_->sniff_active && isPassiveOnlyChannel(pool_->fixed_ch)) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::Busy);
        return;
      }

      if (!radio_.transmitRaw80211(ch, raw_frame, flen, true)) {
        sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::Busy);
        return;
      }
      if (pool_->v2_sweep_running && !radio_.isSweepOwnedBy(ProtocolId::C5Plus)) {
        pool_->v2_sweep_running = false;
      }
      // Cooldown before resuming continuous sweep so 20fps TX bursts do not thrash scan_start/stop
      pool_->next_sweep_allowed_ms = now_ms + 250U;

      const uint8_t tail =
          static_cast<uint8_t>((pool_->tx_window_head + pool_->tx_window_count) % kC5pV2TxMaxFps);
      pool_->tx_window_ms[tail] = now_ms;
      pool_->tx_window_count++;
      pool_->cur_ch = ch;
      sendV2Ack(frame.type, frame.seq);
      return;
    }
#else
    case c5pv2::MsgType::TxArmReq:
    case c5pv2::MsgType::TxArmConfirm:
    case c5pv2::MsgType::TxRawFrame: {
      sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::Unsupported);
      return;
    }
#endif

    default: {
      sendV2Err(frame.type, frame.seq, c5pv2::ErrCode::Unsupported);
      return;
    }
  }
}

void ProtoC5Plus::onRawByte(PortId port, uint8_t byte, DispatchEffect& effect) {
  if (port != v2_port_ || !pool_ ||
      (v2_state_ != V2State::BaudVerify && v2_state_ != V2State::Active)) {
    return;
  }

  const uint32_t now_ms = currentMs();
  if (byte == 0x00U) {
    if (pool_->rx_len > 0U && !pool_->rx_overflow) {
      c5pv2::DecodedFrame decoded;
      if (c5pv2::decodeCobsBody(pool_->rx_cobs, pool_->rx_len, &decoded)) {
        handleV2Frame(decoded, now_ms, effect);
      }
    }
    pool_->rx_len = 0U;
    pool_->rx_overflow = false;
    return;
  }

  if (pool_->rx_overflow) {
    return;  // Discard until next 0x00 delimiter for O(1) resync
  }
  if (pool_->rx_len >= c5pv2::kMaxCobsBodyBytes) {
    pool_->rx_overflow = true;
    pool_->rx_len = 0U;
    return;
  }
  pool_->rx_cobs[pool_->rx_len++] = byte;
}

void ProtoC5Plus::onPortHardwareError(PortId port, DispatchEffect& effect) {
  if (port != v2_port_ || !pool_) return;
  if (v2_state_ != V2State::BaudVerify && v2_state_ != V2State::Active) return;

  // Discard partial corrupted COBS body and count framing errors
  pool_->rx_len = 0U;
  pool_->rx_overflow = false;
  if (pool_->frm_err_count < 255U) {
    pool_->frm_err_count++;
  }
  if (pool_->frm_err_count >= kC5pV2MaxFrmErrs) {
    tripCircuitBreaker(effect);
  }
}

void ProtoC5Plus::onPromiscuousFrame(const PromiscuousFrame& frame) {
  if (v2_state_ != V2State::Active || !pool_ || !pool_->sniff_active) {
    return;
  }
  if (!frame.payload || frame.payload_len < 24U) {
    return;
  }

  const uint32_t now_ms = currentMs();
  updateSpecFromChannelObs(frame.channel, frame.rssi, 0U, 1U);

  // Check Data EAPOL (EtherType 0x888E) -> P0 lossless path
  if ((pool_->cfg_flags & c5pv2::kScanCfgEmitEapol) != 0U &&
      isEapolDataFrame(frame.payload, frame.payload_len)) {
    emitV2EapolFragmented(frame, c5pv2::SniffKind::Eapol);
    return;
  }

  ParsedMgmtFrame mgmt;
  if (!parseMgmtBeaconOrProbe(frame.payload, frame.payload_len, &mgmt)) {
    return;
  }

  if (mgmt.subtype == MgmtSubtype::ProbeReq) {
    if ((pool_->cfg_flags & c5pv2::kScanCfgEmitProbes) == 0U) {
      return;
    }
    uint8_t pl[11U + 32U];
    memcpy(pl + 0U, mgmt.src_mac, 6U);
    pl[6] = frame.channel;
    pl[7] = static_cast<uint8_t>(frame.rssi);
    c5pv2::writeLe16(pl + 8U, safeAgeMs16(now_ms, frame.seen_ms));
    const uint8_t slen = (mgmt.ssid_len <= 32U) ? mgmt.ssid_len : 32U;
    pl[10] = slen;
    if (slen > 0U) {
      memcpy(pl + 11U, mgmt.ssid, slen);
    }
    (void)sendV2Frame(c5pv2::MsgType::StaProbe, 0U, pl, 11U + slen, QosClass::P2Probe);
    return;
  }

  if (mgmt.subtype == MgmtSubtype::Beacon || mgmt.subtype == MgmtSubtype::ProbeResp) {
    const uint8_t ch = (mgmt.ds_channel != 0U) ? mgmt.ds_channel : frame.channel;
    if (shouldFilterBeaconDedupe(mgmt.bssid, ch, frame.rssi, now_ms)) {
      return;
    }
    RawApObservation obs;
    memset(&obs, 0, sizeof(obs));
    memcpy(obs.bssid, mgmt.bssid, 6U);
    memcpy(obs.ssid, mgmt.ssid, mgmt.ssid_len);
    obs.ssid_len = mgmt.ssid_len;
    obs.channel = ch;
    obs.rssi = frame.rssi;
    obs.auth = AuthMode::Unknown;
    obs.pairwise_cipher = CipherType::Unknown;
    obs.group_cipher = CipherType::Unknown;
    obs.flags = mgmt.ssid_hidden ? kApFlagHidden : 0U;
    obs.seen_ms = frame.seen_ms;

    bool is_new = false;
    const int slot_idx = radio_.upsertObservation(obs, &is_new);
    if (slot_idx >= 0) {
      const ApRecord& ap = radio_.slot(static_cast<size_t>(slot_idx));
      emitV2ApRecord(ap, now_ms, is_new ? QosClass::P1Primary : QosClass::P3Beacon);
    }
  }
}

void ProtoC5Plus::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  if (!ctx.line || ctx.len == 0) return;
  last_tick_ms_ = ctx.now_ms;

  // Bare v1.0 C5+HELLO (strict backward compatibility; never activates foreground session)
  if (fmt::strEq(ctx.line, ctx.len, "C5+HELLO")) {
    emitHello(ctx.port);
    return;
  }

  // Stateless single-shot identity query C5+IDENT (3-column TSV AckOk; never activates foreground session)
  if (fmt::strEq(ctx.line, ctx.len, "C5+IDENT")) {
    char ident_line[kC5cMaxLineBytes];
    if (json_mode_) {
      snprintf(ident_line,
               sizeof(ident_line),
               "{\"type\":\"ok\",\"cmd\":\"IDENT\",\"brand\":\"%s\",\"device\":\"%s\",\"rev\":\"%s\",\"gnss\":\"%s\"}",
               C5C_BRAND_NAME,
               C5C_DEVICE_ID,
               C5C_HW_REV,
               C5C_GNSS_PROFILE);
    } else {
      snprintf(ident_line,
               sizeof(ident_line),
               "@OK\tIDENT\tbrand=%s,device=%s,rev=%s,gnss=%s",
               C5C_BRAND_NAME,
               C5C_DEVICE_ID,
               C5C_HW_REV,
               C5C_GNSS_PROFILE);
    }
    sendLine(ctx.port, ident_line);
    return;
  }

  // v2.0 C5+HELLO\tv=2.0... capability negotiation (explicit handover allowed from another port)
  if (ctx.len > 9U && memcmp(ctx.line, "C5+HELLO\t", 9U) == 0) {
    const PortId prev_port = v2_port_;
    const bool leaving_uart = (v2_state_ != V2State::Off && prev_port == kPortUart1 && ctx.port != kPortUart1);
    cancelPendingScan();
    stopV2RadioActivities();
    disarmTx();
    if (leaving_uart && transport_.isUartTxAttached()) {
      transport_.uartTxFlush();
      transport_.uartTxDetach();
    }
    v2_port_ = ctx.port;
    v2_state_ = V2State::Negotiated;
    initV2Scratch(ctx.now_ms);
    emitHelloV2Ack(ctx.port);
    return;
  }

  // v2.0 2PC baud switch: C5+BAUD\t<rate>\t<hex_token>
  uint32_t req_baud = 0U;
  uint16_t req_token = 0U;
  if (parseV2BaudCmd(ctx.line, ctx.len, &req_baud, &req_token)) {
    if (v2_state_ != V2State::Off && v2_port_ != ctx.port) {
      sendLine(ctx.port, "@ERR\tBUSY");
      return;
    }
    if (ctx.port == kPortUart1 && req_baud == 0U) {
      sendLine(ctx.port, "@ERR\tINVALID_ARG");
      return;
    }
    cancelPendingScan();
    v2_port_ = ctx.port;
    if (v2_state_ == V2State::Off) {
      initV2Scratch(ctx.now_ms);
    }
    if (!pool_) {
      sendLine(ctx.port, "@ERR\tBUSY");
      return;
    }
    pool_->pending_baud = req_baud;
    pool_->pending_token = req_token;
    pool_->baud_verify_start_ms = ctx.now_ms;
    pool_->rx_len = 0U;
    pool_->rx_overflow = false;
    pool_->frm_err_count = 0U;
    v2_state_ = V2State::BaudVerify;

    char ack[64];
    snprintf(ack,
             sizeof(ack),
             "C5+BAUD_ACK\t%lu\t0x%04X",
             static_cast<unsigned long>(req_baud),
             static_cast<unsigned>(req_token));
    sendLine(ctx.port, ack);

    effect.enter_raw_stream = true;
    if (ctx.port == kPortUart1 && req_baud > 0U) {
      effect.request_baud_rate = req_baud;
    }
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "C5+JSON") ||
      fmt::strEq(ctx.line, ctx.len, "C5+JSON 0") ||
      fmt::strEq(ctx.line, ctx.len, "C5+JSON 1")) {
    if (fmt::strEq(ctx.line, ctx.len, "C5+JSON 1")) json_mode_ = true;
    else if (fmt::strEq(ctx.line, ctx.len, "C5+JSON 0")) json_mode_ = false;
    char buf[64];
    if (json_mode_) {
      snprintf(buf, sizeof(buf), "{\"type\":\"ok\",\"cmd\":\"JSON\",\"value\":1}");
    } else {
      snprintf(buf, sizeof(buf), "@OK\tJSON\t0");
    }
    sendLine(ctx.port, buf);
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "C5+SCAN") ||
      fmt::strEq(ctx.line, ctx.len, "C5+SCAN ALL") ||
      fmt::strEq(ctx.line, ctx.len, "C5+SCAN 2G") ||
      fmt::strEq(ctx.line, ctx.len, "C5+SCAN 5G")) {
    BandMode band = BandMode::All;
    if (fmt::strEq(ctx.line, ctx.len, "C5+SCAN 2G")) band = BandMode::Band2G;
    else if (fmt::strEq(ctx.line, ctx.len, "C5+SCAN 5G")) band = BandMode::Band5G;

    if (scan_pending_) {
      if (json_mode_) sendLine(ctx.port, "{\"type\":\"err\",\"code\":\"BUSY\"}");
      else sendLine(ctx.port, "@ERR\tBUSY");
      return;
    }

    if (arbiter_) {
      if (!arbiter_->acquire(ProtocolId::C5Plus, RadioPriority::OneShotScan)) {
        if (json_mode_) sendLine(ctx.port, "{\"type\":\"err\",\"code\":\"BUSY\"}");
        else sendLine(ctx.port, "@ERR\tBUSY");
        return;
      }
      scan_lease_held_ = true;
    } else {
      scan_lease_held_ = false;
    }

    radio_.clearApTable();
    const ChannelBitmap bm = RadioCore::bitmapForBand(band, radio_.currentCountry());
    scan_pending_ = true;
    scan_port_ = ctx.port;
    radio_.startSweepAsync(ProtocolId::C5Plus, bm, 30, 85, 120, true, ctx.port);
    if (radio_.consumeSweepResult(ProtocolId::C5Plus, nullptr)) {
      finishPendingScan();
    }
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "C5+STOP")) {
    cancelPendingScan();
    stopV2RadioActivities();
    disarmTx();
    if (v2_lease_held_ && arbiter_) {
      arbiter_->release(ProtocolId::C5Plus);
      v2_lease_held_ = false;
    }
    if (json_mode_) sendLine(ctx.port, "{\"type\":\"ok\",\"cmd\":\"STOP\"}");
    else sendLine(ctx.port, "@OK\tSTOP");
    effect.request_bg_resume = true;
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "C5+QUIET")) {
    cancelPendingScan();
    stopV2RadioActivities();
    disarmTx();
    if (v2_lease_held_ && arbiter_) {
      arbiter_->release(ProtocolId::C5Plus);
      v2_lease_held_ = false;
    }
    v2_state_ = V2State::Off;
    if (ctx.port == kPortUart1) {
      if (ctx.port_tx_attached) {
        if (json_mode_) sendLine(ctx.port, "{\"type\":\"ok\",\"cmd\":\"QUIET\"}");
        else sendLine(ctx.port, "@OK\tQUIET");
        effect.request_quiet = true;
      } else if (transport_.portBaudRate(kPortUart1) != kC5cUartDefaultBaud) {
        effect.request_quiet = true;
      }
    } else {
      effect.request_quiet = true;
      if (json_mode_) sendLine(ctx.port, "{\"type\":\"ok\",\"cmd\":\"QUIET\"}");
      else sendLine(ctx.port, "@OK\tQUIET");
    }
    effect.request_bg_resume = true;
    return;
  }
}

void ProtoC5Plus::onTick(uint32_t now_ms) {
  DispatchEffect dummy;
  onTickEffect(now_ms, dummy);
}

void ProtoC5Plus::onTickEffect(uint32_t now_ms, DispatchEffect& effect) {
  last_tick_ms_ = now_ms;

  // 1. Legacy v1.0 one-shot async scan handling
  if (scan_pending_) {
    if (scan_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
      cancelPendingScan();
    } else if (arbiter_ && arbiter_->currentOwner() != ProtocolId::C5Plus) {
      scan_pending_ = false;
      scan_lease_held_ = false;
      radio_.abortSweepByOwner(ProtocolId::C5Plus);
    } else if (radio_.consumeSweepResult(ProtocolId::C5Plus, nullptr)) {
      finishPendingScan();
    } else if (!radio_.isSweepOwnedBy(ProtocolId::C5Plus)) {
      cancelPendingScan();
    }
  }

  if (v2_state_ == V2State::Off || !pool_) {
    return;
  }

  // 2. Stage S3 BAUD_VERIFY timeout -> step-down fallback to 115200 ASCII Negotiated state
  if (v2_state_ == V2State::BaudVerify) {
    if ((now_ms - pool_->baud_verify_start_ms) >= kC5pV2BaudVerifyTimeoutMs) {
      v2_state_ = V2State::Negotiated;
      pool_->rx_len = 0U;
      pool_->rx_overflow = false;
      effect.exit_raw_stream = true;
      if (v2_port_ == kPortUart1) {
        effect.request_baud_rate = kC5cUartDefaultBaud;
      }
    }
    return;
  }

  if (v2_state_ != V2State::Active) {
    return;
  }

  // 3. Dead-man switch: 1500 ms without valid COBS traffic -> disarm + stop + 115200 + QUIET_HIZ
  if ((now_ms - pool_->last_rx_valid_ms) >= kC5pV2HeartbeatTimeoutMs) {
    tripCircuitBreaker(effect);
    return;
  }

  // 4. TX 3000 ms short lease expiry check
  if (pool_->tx_armed && static_cast<int32_t>(now_ms - pool_->tx_lease_until_ms) >= 0) {
    disarmTx();
  }

  // 5. Continuous v2.0 sweep state machine (K=1 / K=3 / PassiveOnly)
  if (pool_->v2_sweep_running) {
    consumeV2SweepIfReady(now_ms);
  }
  if (!pool_->v2_sweep_running &&
      static_cast<int32_t>(now_ms - pool_->next_sweep_allowed_ms) >= 0 &&
      (pool_->scan_mode == c5pv2::ScanCfgMode::FullK1 ||
       pool_->scan_mode == c5pv2::ScanCfgMode::FastK3 ||
       pool_->scan_mode == c5pv2::ScanCfgMode::PassiveOnly)) {
    launchNextV2Sweep(now_ms);
  }

  // 6. Periodic 10 Hz MSG_SPEC_HIST (0x22) spectrum histogram
  if ((pool_->cfg_flags & c5pv2::kScanCfgEmitSpecHist) != 0U &&
      (pool_->scan_mode != c5pv2::ScanCfgMode::Stop) &&
      (now_ms - pool_->last_spec_tx_ms) >= kC5pV2SpecHistIntervalMs) {
    emitV2SpecHist(now_ms);
  }

  // 7. Periodic 500 ms MSG_HEARTBEAT (0x03)
  if ((now_ms - pool_->last_hb_tx_ms) >= kC5pV2HeartbeatIntervalMs) {
    emitV2Heartbeat(now_ms);
  }
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_C5P
