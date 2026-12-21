#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_EVIL
#include "proto_evil.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../core/c5c_format.h"

namespace c5c {

namespace {

static const ProtocolDescriptor kEvilDescriptor = {
    ProtocolId::EvilUart,
    "evil",
    30U,
    kProtoCapBackground,
    0U,
};

static const uint8_t kDefault2gChannels[] = {
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13
};

static const uint8_t kDefault5gChannels[] = {
    36, 40, 44, 48, 52, 56, 60, 64,
    100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
    149, 153, 157, 161, 165
};

void sanitizeSsidAscii(const ApRecord& ap, char* out, size_t out_cap) {
  fmt::sanitizeAscii(ap.ssid, ap.ssid_len, out, out_cap, "|");
}

struct ParsedEvilFrame {
  MatchResult match = MatchResult::NoMatch;
  uint8_t     seq = 0U;
  const char* type_ptr = nullptr;
  size_t      type_len = 0U;
  const char* payload_ptr = nullptr;
  size_t      payload_len = 0U;
};

bool parseSeqByteSlice(const char* s, size_t len, uint8_t* out_seq) {
  if (!s || len == 0U || len > 3U) return false;
  uint32_t v = 0U;
  for (size_t i = 0U; i < len; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10U + static_cast<uint32_t>(s[i] - '0');
  }
  if (v > 255U) return false;
  if (out_seq) *out_seq = static_cast<uint8_t>(v);
  return true;
}

bool matchKnownEvilFramedType(const char* t, size_t tlen, bool* out_is_quiet) {
  const bool is_quiet = fmt::strEq(t, tlen, "QUIET");
  if (out_is_quiet) *out_is_quiet = is_quiet;
  return is_quiet ||
         fmt::strEq(t, tlen, "PING") || fmt::strEq(t, tlen, "IDENT") || fmt::strEq(t, tlen, "WHOAMI") ||
         fmt::strEq(t, tlen, "INFO") || fmt::strEq(t, tlen, "CONFIG") || fmt::strEq(t, tlen, "HELP") ||
         fmt::strEq(t, tlen, "START") || fmt::strEq(t, tlen, "STOP") ||
         fmt::strEq(t, tlen, "SCAN") || fmt::strEq(t, tlen, "SCAN_ALL") || fmt::strEq(t, tlen, "LIST") ||
         fmt::strEq(t, tlen, "CHAN_LIST") || fmt::strEq(t, tlen, "CHANNELS") ||
         fmt::strEq(t, tlen, "CHAN_SET") || fmt::strEq(t, tlen, "CHAN_RESET") ||
         fmt::strEq(t, tlen, "BAUD") ||
         fmt::strEq(t, tlen, "FACTORY") || fmt::strEq(t, tlen, "RESET");
}

ParsedEvilFrame parseEvilFramedLine(const char* s, size_t len) {
  ParsedEvilFrame res;
  if (!s || len < 6U) return res;
  const char* const end = s + len;

  if (fmt::strStartsWith(s, len, "CMD|")) {
    // Legacy framed form: CMD|<TYPE>|<SEQ>[|<PAYLOAD>]
    const char* p1 = s + 4U;
    const char* bar1 = static_cast<const char*>(memchr(p1, '|', static_cast<size_t>(end - p1)));
    if (!bar1 || bar1 == p1) return res;
    const size_t tlen = static_cast<size_t>(bar1 - p1);
    bool is_quiet = false;
    if (!matchKnownEvilFramedType(p1, tlen, &is_quiet)) return res;

    const char* p2 = bar1 + 1U;
    if (p2 >= end) return res;
    const char* bar2 = static_cast<const char*>(memchr(p2, '|', static_cast<size_t>(end - p2)));
    const char* seq_end = bar2 ? bar2 : end;
    uint8_t seq_v = 0U;
    if (!parseSeqByteSlice(p2, static_cast<size_t>(seq_end - p2), &seq_v)) return res;

    res.match = is_quiet ? MatchResult::MatchQuiet : MatchResult::Match;
    res.seq = seq_v;
    res.type_ptr = p1;
    res.type_len = tlen;
    if (bar2) {
      res.payload_ptr = bar2 + 1U;
      res.payload_len = static_cast<size_t>(end - (bar2 + 1U));
    }
    return res;
  }

  if (fmt::strStartsWith(s, len, "@SC|")) {
    // Canonical Evil V2 framed form: @SC|<SEQ>|<TYPE>[|<PAYLOAD>]
    const char* p1 = s + 4U;
    const char* bar1 = static_cast<const char*>(memchr(p1, '|', static_cast<size_t>(end - p1)));
    if (!bar1 || bar1 == p1) return res;
    uint8_t seq_v = 0U;
    if (!parseSeqByteSlice(p1, static_cast<size_t>(bar1 - p1), &seq_v)) return res;

    const char* p2 = bar1 + 1U;
    if (p2 >= end) return res;
    const char* bar2 = static_cast<const char*>(memchr(p2, '|', static_cast<size_t>(end - p2)));
    const char* type_end = bar2 ? bar2 : end;
    const size_t tlen = static_cast<size_t>(type_end - p2);
    bool is_quiet = false;
    if (!matchKnownEvilFramedType(p2, tlen, &is_quiet)) return res;

    res.match = is_quiet ? MatchResult::MatchQuiet : MatchResult::Match;
    res.seq = seq_v;
    res.type_ptr = p2;
    res.type_len = tlen;
    if (bar2) {
      res.payload_ptr = bar2 + 1U;
      res.payload_len = static_cast<size_t>(end - (bar2 + 1U));
    }
    return res;
  }

  return res;
}

}  // namespace

ProtoEvil::ProtoEvil(RadioCore& radio,
                     ITransportHal& transport,
                     ISystemHal& sys,
                     RadioArbiter* arbiter,
                     SettingsStore* settings)
    : radio_(radio),
      transport_(transport),
      sys_(sys),
      arbiter_(arbiter),
      settings_(settings),
      has_espnow_tx_(false),
      pending_tx_count_(0),
      tx_drain_cursor_(0),
      bg_cycle_pause_pending_(false),
      manual_scan_pending_(false),
      manual_scan_lease_held_(false),
      manual_scan_port_(kPortUsb),
      manual_scan_framed_(false),
      manual_scan_seq_(0),
      bg_sweep_pending_(false),
      bg_lease_held_(false) {
  reset();
}

const ProtocolDescriptor& ProtoEvil::descriptor() const {
  return kEvilDescriptor;
}

MatchResult ProtoEvil::matchFramedCmd(const char* s, size_t len) {
  return parseEvilFramedLine(s, len).match;
}

MatchResult ProtoEvil::matchLine(const char* line,
                                 size_t len,
                                 bool is_active_session,
                                 PortId port) const {
  (void)is_active_session;
  (void)port;
  if (!line || len == 0) return MatchResult::NoMatch;

  const MatchResult framed = matchFramedCmd(line, len);
  if (framed != MatchResult::NoMatch) {
    return framed;
  }

  if (fmt::strEq(line, len, "QUIET")) {
    return MatchResult::MatchQuiet;
  }

  if (fmt::strEq(line, len, "PING") ||
      fmt::strEq(line, len, "IDENT") ||
      fmt::strEq(line, len, "WHOAMI") ||
      fmt::strEq(line, len, "INFO") ||
      fmt::strEq(line, len, "CONFIG") ||
      fmt::strEq(line, len, "HELP") ||
      fmt::strEq(line, len, "START") ||
      fmt::strEq(line, len, "STOP") ||
      fmt::strEq(line, len, "SCAN") ||
      fmt::strEq(line, len, "SCAN ALL") ||
      fmt::strEq(line, len, "LIST") ||
      fmt::strEq(line, len, "CHAN LIST") ||
      fmt::strEq(line, len, "CHANNELS") ||
      fmt::strEq(line, len, "CHAN RESET") ||
      fmt::strEq(line, len, "CHAN CLEAR") ||
      fmt::strEq(line, len, "BAND ALL") ||
      fmt::strEq(line, len, "BAND 2G") ||
      fmt::strEq(line, len, "BAND 5G") ||
      fmt::strEq(line, len, "WARD ON") ||
      fmt::strEq(line, len, "WARD OFF") ||
      fmt::strEq(line, len, "SCANMODE FAST") ||
      fmt::strEq(line, len, "SCANMODE FULL") ||
      fmt::strEq(line, len, "SNIFF ON") ||
      fmt::strEq(line, len, "SNIFF OFF") ||
      fmt::strEq(line, len, "DEAUTH ON") ||
      fmt::strEq(line, len, "DEAUTH OFF") ||
      fmt::strEq(line, len, "LED ON") ||
      fmt::strEq(line, len, "LED OFF") ||
      fmt::strEq(line, len, "HISTORY CLEAR") ||
      fmt::strEq(line, len, "FACTORY") ||
      fmt::strEq(line, len, "RESET")) {
    return MatchResult::Match;
  }

  if (fmt::strStartsWith(line, len, "BAUD ") ||
      fmt::strStartsWith(line, len, "CHAN SET ") ||
      fmt::strStartsWith(line, len, "CHAN ADD ") ||
      fmt::strStartsWith(line, len, "MULTI CHAN_SET ") ||
      fmt::strStartsWith(line, len, "WARD HISTORY ") ||
      fmt::strStartsWith(line, len, "DWELL ") ||
      fmt::strStartsWith(line, len, "TXPACE ") ||
      fmt::strStartsWith(line, len, "RSSIDELTA ") ||
      fmt::strStartsWith(line, len, "INTERVAL ") ||
      fmt::strStartsWith(line, len, "HISTORY ") ||
      fmt::strStartsWith(line, len, "SNIFF_TIMEOUT ") ||
      fmt::strStartsWith(line, len, "TARGET ") ||
      fmt::strStartsWith(line, len, "ESPNOW ")) {
    return MatchResult::Match;
  }

  return MatchResult::NoMatch;
}

void ProtoEvil::clearSidecar() {
  memset(sidecar_, 0, sizeof(sidecar_));
  pending_tx_count_ = 0;
  tx_drain_cursor_ = 0;
}

void ProtoEvil::clearPendingTx() {
  if (pending_tx_count_ == 0U) return;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    sidecar_[i].pending_tx = 0U;
  }
  pending_tx_count_ = 0;
  tx_drain_cursor_ = 0;
}

bool ProtoEvil::isActiveChannel(uint8_t ch) const {
  for (size_t i = 0; i < active_channel_count_; ++i) {
    if (active_channels_[i] == ch) return true;
  }
  return false;
}

void ProtoEvil::reset() {
  resetDefaults();
  if (settings_) {
    syncFromSettings();
  }
}

void ProtoEvil::resetDefaults() {
  cancelManualScan();
  cancelBgSweep();
  ward_enabled_          = true;   // Safe passive wardriving default (matches jig v1.3.0)
  scan_running_          = true;
  deauth_enabled_        = false;
  sniff_enabled_         = false;
  led_enabled_           = false;
  band_mode_             = BandMode::All;
  scan_mode_             = WardScanMode::Fast;
  active_min_ms_         = 30;
  active_max_ms_         = 85;
  passive_ms_            = 120;
  tx_pace_ms_            = 18;
  rssi_delta_db_         = 8;
  ward_history_reset_ms_ = 15000;
  scan_interval_ms_      = 1000;
  last_bg_sweep_ms_      = 0;
  last_scan_ms_          = 0;
  ap_sent_total_         = 0;
  memset(espnow_peer_mac_, 0xFF, sizeof(espnow_peer_mac_));
  espnow_channel_        = 1;
  bg_cursor_             = 0;
  last_espnow_tx_ms_     = 0;
  has_espnow_tx_         = false;
  bg_cycle_pause_pending_ = false;
  clearSidecar();
  resetActiveChannelsForBand(BandMode::All);
}

void ProtoEvil::syncFromSettings() {
  if (!settings_) return;
  const C5cSettings& s = settings_->data();
  ward_enabled_          = (s.evil_flags & kEvilFlagWardEnabled) != 0U;
  scan_running_          = (s.evil_flags & kEvilFlagScanRunning) != 0U;
  led_enabled_           = (s.evil_flags & kEvilFlagLedEnabled) != 0U;
  band_mode_             = static_cast<BandMode>(s.band_mode);
  scan_mode_             = static_cast<WardScanMode>(s.scan_mode);
  active_min_ms_         = s.active_min_ms;
  active_max_ms_         = s.active_max_ms;
  passive_ms_            = s.passive_ms;
  tx_pace_ms_            = s.tx_pace_ms;
  rssi_delta_db_         = s.rssi_delta_db;
  ward_history_reset_ms_ = s.ward_history_reset_ms;
  scan_interval_ms_      = s.scan_interval_ms;
  espnow_channel_        = s.espnow_channel;
  memcpy(espnow_peer_mac_, s.espnow_peer_mac, sizeof(espnow_peer_mac_));
  resetActiveChannelsForBand(band_mode_);
}

void ProtoEvil::persistSettings() {
  if (!settings_) return;
  C5cSettings next = settings_->data();
  next.band_mode             = static_cast<uint8_t>(band_mode_);
  next.scan_mode             = static_cast<uint8_t>(scan_mode_);
  next.active_min_ms         = active_min_ms_;
  next.active_max_ms         = active_max_ms_;
  next.passive_ms            = passive_ms_;
  next.tx_pace_ms            = tx_pace_ms_;
  next.rssi_delta_db         = rssi_delta_db_;
  next.ward_history_reset_ms = ward_history_reset_ms_;
  next.scan_interval_ms      = scan_interval_ms_;
  next.espnow_channel        = espnow_channel_;
  memcpy(next.espnow_peer_mac, espnow_peer_mac_, sizeof(next.espnow_peer_mac));
  uint8_t flags = 0U;
  if (ward_enabled_) flags |= kEvilFlagWardEnabled;
  if (scan_running_) flags |= kEvilFlagScanRunning;
  if (led_enabled_)  flags |= kEvilFlagLedEnabled;
  next.evil_flags = flags;
  settings_->apply(next, settings_->hasHal());
}

void ProtoEvil::resetActiveChannelsForBand(BandMode band) {
  active_channel_count_ = 0;
  band_mode_ = band;
  if (band == BandMode::All || band == BandMode::Band2G) {
    for (size_t i = 0; i < sizeof(kDefault2gChannels) && active_channel_count_ < kC5cMaxChannels; ++i) {
      active_channels_[active_channel_count_++] = kDefault2gChannels[i];
    }
  }
  if (band == BandMode::All || band == BandMode::Band5G) {
    for (size_t i = 0; i < sizeof(kDefault5gChannels) && active_channel_count_ < kC5cMaxChannels; ++i) {
      active_channels_[active_channel_count_++] = kDefault5gChannels[i];
    }
  }
  bg_cursor_ = 0;
  bg_cycle_pause_pending_ = false;
  clearPendingTx();
}

void ProtoEvil::updateBandModeFromChannels() {
  bool has2 = false;
  bool has5 = false;
  for (size_t i = 0; i < active_channel_count_; ++i) {
    if (isChannel2g(active_channels_[i])) has2 = true;
    if (isChannel5g(active_channels_[i])) has5 = true;
  }
  if (has2 && has5) band_mode_ = BandMode::All;
  else if (has5) band_mode_ = BandMode::Band5G;
  else band_mode_ = BandMode::Band2G;
}

bool ProtoEvil::parseStrictUint(const char* s, uint32_t* out) {
  if (!s || *s == '\0' || !out) return false;
  while (*s == ' ') s++;
  if (*s < '0' || *s > '9') return false;
  uint32_t v = 0;
  while (*s >= '0' && *s <= '9') {
    const uint32_t d = static_cast<uint32_t>(*s - '0');
    if (v > (0xFFFFFFFFUL - d) / 10UL) return false;
    v = v * 10UL + d;
    s++;
  }
  while (*s == ' ') s++;
  if (*s != '\0') return false;
  *out = v;
  return true;
}

bool ProtoEvil::parseMac(const char* s, uint8_t out[6]) {
  if (!s || strlen(s) != 17) return false;
  auto hex_val = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
  };
  for (int i = 0; i < 6; ++i) {
    const int hi = hex_val(s[i * 3]);
    const int lo = hex_val(s[i * 3 + 1]);
    if (hi < 0 || lo < 0) return false;
    if (i < 5 && s[i * 3 + 2] != ':') return false;
    out[i] = static_cast<uint8_t>((hi << 4) | lo);
  }
  return true;
}

bool ProtoEvil::parseChannelCsv(const char* csv, bool replace) {
  if (!csv) return false;
  uint8_t parsed[kC5cMaxChannels];
  size_t count = 0;
  if (!replace) {
    for (size_t i = 0; i < active_channel_count_; ++i) {
      parsed[count++] = active_channels_[i];
    }
  }

  const char* p = csv;
  bool any_added = false;
  while (*p != '\0') {
    while (*p == ' ' || *p == ',') p++;
    if (*p == '\0') break;
    char tok[16];
    size_t tlen = 0;
    while (*p != '\0' && *p != ',' && *p != ' ') {
      if (tlen + 1 >= sizeof(tok)) {
        return false;
      }
      tok[tlen++] = *p++;
    }
    tok[tlen] = '\0';
    uint32_t ch = 0;
    if (!parseStrictUint(tok, &ch) || ch > 255U) {
      return false;
    }
    if (!isChannel2g(static_cast<uint8_t>(ch)) && !isChannel5g(static_cast<uint8_t>(ch))) {
      return false;
    }
    bool dup = false;
    for (size_t i = 0; i < count; ++i) {
      if (parsed[i] == static_cast<uint8_t>(ch)) {
        dup = true;
        break;
      }
    }
    if (!dup && count < kC5cMaxChannels) {
      parsed[count++] = static_cast<uint8_t>(ch);
    }
    any_added = true;
  }

  if (!any_added) return false;
  memcpy(active_channels_, parsed, count);
  active_channel_count_ = count;
  bg_cursor_ = 0;
  bg_cycle_pause_pending_ = false;
  clearPendingTx();
  updateBandModeFromChannels();
  return true;
}

void ProtoEvil::sendLine(PortId target, const char* s) {
  fmt::writeLineStr(transport_, target, s);
}

void ProtoEvil::sendFmt(PortId target, const char* format, ...) {
  static constexpr size_t kEvilBufCap = 320;
  char buf[kEvilBufCap + 2];
  va_list ap;
  va_start(ap, format);
  int n = vsnprintf(buf, kEvilBufCap, format, ap);
  va_end(ap);
  if (n < 0) return;
  size_t len = (static_cast<size_t>(n) >= kEvilBufCap) ? (kEvilBufCap - 1U) : static_cast<size_t>(n);
  if (len == 0 || buf[len - 1] != '\n') {
    buf[len++] = '\n';
    buf[len] = '\0';
  }
  transport_.writeLinePort(target, buf, len);
}

void ProtoEvil::emitBootBannerUsb() {
  uint8_t mac[6];
  char mac_str[18];
  sys_.getFactoryMac(mac);
  formatMacUpper(mac, mac_str);
  sendFmt(kPortUsb,
          "%s|boot|brand=%s|device=%s|product=%s|hw=%s|hwRev=%s|fw=%s|mac=%s",
          C5C_IDENT_PREFIX,
          C5C_BRAND_NAME,
          C5C_DEVICE_ID,
          C5C_PRODUCT_NAME,
          C5C_HARDWARE_NAME,
          C5C_HW_REV,
          C5C_FW_VERSION,
          mac_str);
}

void ProtoEvil::sendIdent(PortId target, bool framed, uint8_t seq) {
  uint8_t mac[6];
  char mac_str[18];
  sys_.getFactoryMac(mac);
  formatMacUpper(mac, mac_str);
  if (framed) {
    sendFmt(target,
            "ACK|IDENT|%u|brand=%s|device=%s|product=%s|hw=%s|hwRev=%s|fw=%s|mac=%s|url=%s|support=%s|gnss=%s",
            static_cast<unsigned>(seq),
            C5C_BRAND_NAME,
            C5C_DEVICE_ID,
            C5C_PRODUCT_NAME,
            C5C_HARDWARE_NAME,
            C5C_HW_REV,
            C5C_FW_VERSION,
            mac_str,
            C5C_FLASH_URL,
            C5C_SUPPORT_URL,
            C5C_GNSS_PROFILE);
  } else {
    sendFmt(target,
            "%s|brand=%s|device=%s|product=%s|hw=%s|hwRev=%s|fw=%s|mac=%s|url=%s|support=%s|gnss=%s",
            C5C_IDENT_PREFIX,
            C5C_BRAND_NAME,
            C5C_DEVICE_ID,
            C5C_PRODUCT_NAME,
            C5C_HARDWARE_NAME,
            C5C_HW_REV,
            C5C_FW_VERSION,
            mac_str,
            C5C_FLASH_URL,
            C5C_SUPPORT_URL,
            C5C_GNSS_PROFILE);
  }
}

void ProtoEvil::sendInfo(PortId target) {
  uint8_t mac[6];
  char mac_str[18];
  sys_.getFactoryMac(mac);
  formatMacUpper(mac, mac_str);

  char peer_str[18];
  formatMacUpper(espnow_peer_mac_, peer_str);

  const char* band_str = (band_mode_ == BandMode::All) ? "ALL"
                       : (band_mode_ == BandMode::Band2G) ? "2G" : "5G";

  sendLine(target, "=== Info ===");
  sendFmt(target, "brand: %s", C5C_BRAND_NAME);
  sendFmt(target, "product: %s", C5C_PRODUCT_NAME);
  sendFmt(target, "deviceId: %s", C5C_DEVICE_ID);
  sendFmt(target, "hardware: %s (%s)", C5C_HARDWARE_NAME, C5C_HW_REV);
  sendFmt(target, "deviceMac: %s", mac_str);
  sendFmt(target, "uptimeMs: %lu", static_cast<unsigned long>(sys_.millisNow()));
  sendFmt(target, "freeHeap: %lu", static_cast<unsigned long>(sys_.freeHeapBytes()));
  sendFmt(target, "largestFreeBlock: %lu", static_cast<unsigned long>(sys_.largestFreeBlockBytes()));
  sendFmt(target, "flashUrl: %s", C5C_FLASH_URL);
  sendFmt(target, "supportUrl: %s", C5C_SUPPORT_URL);
  sendFmt(target, "%s: %s", C5C_INFO_FW_KEY, C5C_FW_VERSION);
  sendFmt(target, "scSchema: %u", static_cast<unsigned>(C5C_NVS_SCHEMA_VER));
  sendFmt(target, "uartTxMode: %s", transport_.isUartTxAttached() ? "ACTIVE" : "QUIET_HIZ");
  sendFmt(target, "radioPower: %s", radio_.isRadioPowered() ? "ON" : "OFF");
  sendFmt(target, "rfRecal: %s", rfRecalStateName(radio_.rfRecalState()));
  sendLine(target, "persistence: NVS");
  sendFmt(target, "wardEnabled: %s", ward_enabled_ ? "ON" : "OFF");
  sendFmt(target, "wardHistoryReset: %lu", static_cast<unsigned long>(ward_history_reset_ms_));
  sendFmt(target, "scanRunning: %s", scan_running_ ? "ON" : "OFF");
  sendFmt(target, "deauthEnabled: %s", deauth_enabled_ ? "ON" : "OFF");
  sendFmt(target, "sniffEnabled: %s", sniff_enabled_ ? "ON" : "OFF");
  sendFmt(target, "bandMode: %s", band_str);
  sendFmt(target, "espnowPeer: %s", peer_str);
  sendFmt(target, "espnowTxChannel: %u", static_cast<unsigned>(espnow_channel_));

  // Build channels(N): c1,c2,...
  char ch_buf[kC5cMaxLineBytes];
  int pos = snprintf(ch_buf, sizeof(ch_buf), "channels(%u): ",
                     static_cast<unsigned>(active_channel_count_));
  for (size_t i = 0; i < active_channel_count_ && pos > 0 && static_cast<size_t>(pos) + 5 < sizeof(ch_buf); ++i) {
    pos += snprintf(ch_buf + pos, sizeof(ch_buf) - static_cast<size_t>(pos),
                    "%s%u", (i > 0) ? "," : "", static_cast<unsigned>(active_channels_[i]));
  }
  sendLine(target, ch_buf);

  sendFmt(target, "scanMode: %s", (scan_mode_ == WardScanMode::Fast) ? "FAST" : "FULL");
  sendFmt(target, "dwellMs: %u/%u/%u",
          static_cast<unsigned>(active_min_ms_),
          static_cast<unsigned>(active_max_ms_),
          static_cast<unsigned>(passive_ms_));
  sendFmt(target, "txPaceMs: %u", static_cast<unsigned>(tx_pace_ms_));
  sendFmt(target, "rssiDeltaDb: %u", static_cast<unsigned>(rssi_delta_db_));
  sendFmt(target, "lastCycleMs: %lu", static_cast<unsigned long>(radio_.lastSweepMs()));
  sendFmt(target, "apSentTotal: %lu", static_cast<unsigned long>(ap_sent_total_));
}

void ProtoEvil::sendChannelList(PortId target, bool framed, uint8_t seq) {
  const char* band_str = (band_mode_ == BandMode::All) ? "ALL"
                       : (band_mode_ == BandMode::Band2G) ? "2G" : "5G";
  char csv[160];
  size_t pos = 0;
  csv[0] = '\0';
  for (size_t i = 0; i < active_channel_count_ && pos + 5 < sizeof(csv); ++i) {
    int w = snprintf(csv + pos, sizeof(csv) - pos, "%s%u",
                     (i > 0) ? "," : "", static_cast<unsigned>(active_channels_[i]));
    if (w > 0) pos += static_cast<size_t>(w);
  }
  if (framed) {
    sendFmt(target, "ACK|CHAN_LIST|%u|band=%s|count=%u|channels=%s",
            static_cast<unsigned>(seq), band_str,
            static_cast<unsigned>(active_channel_count_), csv);
  } else {
    sendFmt(target, "Band: %s", band_str);
    sendFmt(target, "Channels(%u): %s", static_cast<unsigned>(active_channel_count_), csv);
  }
}

void ProtoEvil::sendScanList(PortId target, bool framed, uint8_t seq) {
  size_t count = radio_.apCount();
  if (framed) {
    sendFmt(target, "EVT|LIST_HEADER|%u|count=%u|ms=%lu",
            static_cast<unsigned>(seq),
            static_cast<unsigned>(count),
            static_cast<unsigned long>(last_scan_ms_));
  } else {
    sendFmt(target, "Last scan: %u AP(s) at %lu ms",
            static_cast<unsigned>(count),
            static_cast<unsigned long>(last_scan_ms_));
    sendLine(target, "idx | ch | rssi | auth | bssid | ssid");
  }

  size_t out_idx = 0;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    const ApRecord& ap = radio_.slot(i);
    if (!ap.used) continue;
    char bssid[18];
    char ssid[36];
    formatMacUpper(ap.bssid, bssid);
    sanitizeSsidAscii(ap, ssid, sizeof(ssid));
    if (framed) {
      sendFmt(target, "EVT|LIST_LINE|%u|%u|%u|%d|%s|%s|%s",
              static_cast<unsigned>(seq),
              static_cast<unsigned>(out_idx),
              static_cast<unsigned>(ap.channel),
              static_cast<int>(ap.rssi),
              authToEvilName(ap.auth),
              bssid,
              ssid);
    } else {
      sendFmt(target, "%u | %u | %d | %s | %s | %s",
              static_cast<unsigned>(out_idx),
              static_cast<unsigned>(ap.channel),
              static_cast<int>(ap.rssi),
              authToEvilName(ap.auth),
              bssid,
              ssid);
    }
    out_idx++;
  }
  if (framed) {
    sendFmt(target, "EVT|DONE|%u|count=%u",
            static_cast<unsigned>(seq), static_cast<unsigned>(out_idx));
  }
}

void ProtoEvil::sendHelp(PortId target) {
  sendLine(target, "Commands:");
  sendLine(target, "  PING | IDENT | INFO | HELP | QUIET | BAUD 115200|230400");
  sendLine(target, "  START | STOP | SCAN | SCAN ALL | LIST");
  sendLine(target, "  BAND ALL|2G|5G | CHAN LIST|CHANNELS|SET|ADD|RESET");
  sendLine(target, "  WARD ON|OFF | SCANMODE FAST|FULL | ESPNOW INFO | FACTORY");
}

void ProtoEvil::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  if (!ctx.line || ctx.len == 0 || ctx.len >= kC5cMaxLineBytes) return;
  char line_z[kC5cMaxLineBytes];
  memcpy(line_z, ctx.line, ctx.len);
  line_z[ctx.len] = '\0';
  const char* line = line_z;
  const size_t len = ctx.len;
  const PortId port = ctx.port;

  // Support framed @SC|<SEQ>|<TYPE>[|<PAYLOAD>] and CMD|<TYPE>|<SEQ>[|<PAYLOAD>]
  bool framed = false;
  uint8_t seq = 0;
  char ftype[24] = {0};
  char fpayload[kC5cMaxLineBytes] = {0};
  bool has_fpayload = false;

  if (fmt::strStartsWith(line, len, "@SC|") || fmt::strStartsWith(line, len, "CMD|")) {
    const ParsedEvilFrame pf = parseEvilFramedLine(line, len);
    if (pf.match == MatchResult::NoMatch || pf.type_len >= sizeof(ftype)) return;
    framed = true;
    seq = pf.seq;
    memcpy(ftype, pf.type_ptr, pf.type_len);
    ftype[pf.type_len] = '\0';
    if (pf.payload_ptr && pf.payload_len < sizeof(fpayload)) {
      has_fpayload = true;
      memcpy(fpayload, pf.payload_ptr, pf.payload_len);
      fpayload[pf.payload_len] = '\0';
    }
  }

  // QUIET (strict pipelined two-step quiet behavior for adv-qc-jig v1.3.0)
  if ((!framed && fmt::strEq(line, len, "QUIET")) || (framed && fmt::strEqZ(ftype, "QUIET"))) {
    cancelManualScan();
    if (port == kPortUart1) {
      if (ctx.port_tx_attached) {
        if (framed) {
          sendFmt(port, "ACK|QUIET|%u|quiet=1", static_cast<unsigned>(seq));
        } else {
          sendLine(port, "OK QUIET");
        }
        effect.request_quiet = true;
      } else if (transport_.portBaudRate(kPortUart1) != kC5cUartDefaultBaud) {
        effect.request_quiet = true;
      }
      // If port_tx_attached == false: 0 bytes emitted!
    } else {
      effect.request_quiet = true;
      if (framed) sendFmt(port, "ACK|QUIET|%u|quiet=1", static_cast<unsigned>(seq));
      else sendLine(port, "UART TX: QUIET (Hi-Z)");
    }
    effect.request_bg_resume = true;
    return;
  }

  // PING
  if ((!framed && fmt::strEq(line, len, "PING")) || (framed && fmt::strEqZ(ftype, "PING"))) {
    if (framed) {
      sendFmt(port,
              "ACK|PING|%u|pong=1|fw=%s|device=%s|gnss=%s",
              static_cast<unsigned>(seq),
              C5C_FW_VERSION,
              C5C_DEVICE_ID,
              C5C_GNSS_PROFILE);
    } else {
      sendFmt(port, "PONG %s=%s", C5C_PONG_KEY, C5C_FW_VERSION);
    }
    return;
  }

  // BAUD <115200|230400> (wired UART high-speed switching with automatic QUIET/idle fallback to 115200)
  if ((!framed && fmt::strStartsWith(line, len, "BAUD ")) ||
      (framed && fmt::strEqZ(ftype, "BAUD"))) {
    const char* arg = framed ? (has_fpayload ? fpayload : "") : (line + 5);
    uint32_t req_baud = 0U;
    if (arg[0] != '\0' && parseStrictUint(arg, &req_baud) &&
        (req_baud == 115200U || req_baud == 230400U)) {
      if (framed) {
        sendFmt(port, "ACK|BAUD|%u|baud=%lu",
                static_cast<unsigned>(seq),
                static_cast<unsigned long>(req_baud));
      } else {
        sendFmt(port, "OK BAUD %lu", static_cast<unsigned long>(req_baud));
      }
      effect.request_baud_rate = req_baud;
    } else {
      if (framed) {
        sendFmt(port, "ERR|BAUD|%u|BAD_BAUD|115200_or_230400", static_cast<unsigned>(seq));
      } else {
        sendLine(port, "ERR BAD_BAUD 115200|230400");
      }
    }
    return;
  }

  // IDENT / WHOAMI
  if ((!framed && (fmt::strEq(line, len, "IDENT") || fmt::strEq(line, len, "WHOAMI"))) ||
      (framed && (fmt::strEqZ(ftype, "IDENT") || fmt::strEqZ(ftype, "WHOAMI")))) {
    sendIdent(port, framed, seq);
    return;
  }

  // INFO / CONFIG
  if ((!framed && (fmt::strEq(line, len, "INFO") || fmt::strEq(line, len, "CONFIG"))) ||
      (framed && (fmt::strEqZ(ftype, "INFO") || fmt::strEqZ(ftype, "CONFIG")))) {
    sendInfo(port);
    if (framed) sendFmt(port, "ACK|INFO|%u|ok", static_cast<unsigned>(seq));
    return;
  }

  // HELP
  if ((!framed && fmt::strEq(line, len, "HELP")) || (framed && fmt::strEqZ(ftype, "HELP"))) {
    sendHelp(port);
    if (framed) sendFmt(port, "ACK|HELP|%u|ok", static_cast<unsigned>(seq));
    return;
  }

  // FACTORY / RESET
  if ((!framed && (fmt::strEq(line, len, "FACTORY") || fmt::strEq(line, len, "RESET"))) ||
      (framed && (fmt::strEqZ(ftype, "FACTORY") || fmt::strEqZ(ftype, "RESET")))) {
    cancelManualScan();
    cancelBgSweep();
    if (settings_) {
      settings_->factoryReset();
    }
    resetDefaults();
    radio_.reset();
    sys_.factoryResetStorage();
    if (framed) sendFmt(port, "ACK|FACTORY|%u|ok", static_cast<unsigned>(seq));
    else sendLine(port, "Factory reset. All state cleared.");
    if (port == kPortUart1 && transport_.portBaudRate(kPortUart1) != kC5cUartDefaultBaud) {
      effect.request_baud_rate = kC5cUartDefaultBaud;
    }
    return;
  }

  // START / STOP
  if ((!framed && fmt::strEq(line, len, "STOP")) || (framed && fmt::strEqZ(ftype, "STOP"))) {
    cancelManualScan();
    cancelBgSweep();
    clearPendingTx();
    bg_cycle_pause_pending_ = false;
    scan_running_ = false;
    persistSettings();
    if (framed) sendFmt(port, "ACK|STOP|%u|ok", static_cast<unsigned>(seq));
    else sendLine(port, "Scan STOP");
    return;
  }
  if ((!framed && fmt::strEq(line, len, "START")) || (framed && fmt::strEqZ(ftype, "START"))) {
    scan_running_ = true;
    persistSettings();
    effect.request_bg_resume = true;
    if (framed) sendFmt(port, "ACK|START|%u|ok", static_cast<unsigned>(seq));
    else sendLine(port, "Scan START");
    return;
  }

  // BAND ALL|2G|5G
  if (!framed && (fmt::strEq(line, len, "BAND ALL") ||
                  fmt::strEq(line, len, "BAND 2G") ||
                  fmt::strEq(line, len, "BAND 5G"))) {
    if (fmt::strEq(line, len, "BAND ALL")) resetActiveChannelsForBand(BandMode::All);
    else if (fmt::strEq(line, len, "BAND 2G")) resetActiveChannelsForBand(BandMode::Band2G);
    else resetActiveChannelsForBand(BandMode::Band5G);
    persistSettings();
    sendFmt(port, "Band: %s",
            (band_mode_ == BandMode::All) ? "ALL" : (band_mode_ == BandMode::Band2G) ? "2G" : "5G");
    return;
  }

  // CHAN LIST / CHANNELS / CHAN RESET / CHAN CLEAR / CHAN SET / CHAN ADD
  if ((!framed && (fmt::strEq(line, len, "CHAN LIST") || fmt::strEq(line, len, "CHANNELS"))) ||
      (framed && (fmt::strEqZ(ftype, "CHAN_LIST") || fmt::strEqZ(ftype, "CHANNELS")))) {
    sendChannelList(port, framed, seq);
    return;
  }
  if ((!framed && fmt::strEq(line, len, "CHAN RESET")) ||
      (framed && fmt::strEqZ(ftype, "CHAN_RESET"))) {
    if (framed && has_fpayload && fpayload[0] != '\0') {
      sendFmt(port, "ERR|CHAN_RESET|%u|BAD_ARG|unexpected_payload", static_cast<unsigned>(seq));
      return;
    }
    resetActiveChannelsForBand(BandMode::All);
    persistSettings();
    if (framed) {
      sendFmt(port,
              "ACK|CHAN_RESET|%u|band=ALL|count=%u",
              static_cast<unsigned>(seq),
              static_cast<unsigned>(active_channel_count_));
    } else {
      sendLine(port, "Channels reset.");
    }
    return;
  }
  if (!framed && fmt::strEq(line, len, "CHAN CLEAR")) {
    cancelBgSweep();
    clearPendingTx();
    active_channel_count_ = 0;
    bg_cursor_ = 0;
    bg_cycle_pause_pending_ = false;
    sendLine(port, "Channels cleared.");
    return;
  }
  if ((!framed && (fmt::strStartsWith(line, len, "CHAN SET ") ||
                   fmt::strStartsWith(line, len, "MULTI CHAN_SET "))) ||
      (framed && fmt::strEqZ(ftype, "CHAN_SET"))) {
    const char* arg = framed
                          ? (has_fpayload ? fpayload : "")
                          : (fmt::strStartsWith(line, len, "CHAN SET ") ? (line + 9) : (line + 15));
    if (arg[0] != '\0' && parseChannelCsv(arg, true)) {
      persistSettings();
      if (framed) {
        const char* band_str = (band_mode_ == BandMode::All) ? "ALL"
                             : (band_mode_ == BandMode::Band2G) ? "2G" : "5G";
        sendFmt(port,
                "ACK|CHAN_SET|%u|band=%s|count=%u",
                static_cast<unsigned>(seq),
                band_str,
                static_cast<unsigned>(active_channel_count_));
      } else {
        sendLine(port, "Channels set.");
      }
    } else {
      if (framed) {
        sendFmt(port, "ERR|CHAN_SET|%u|BAD_CHAN|invalid", static_cast<unsigned>(seq));
      } else {
        sendLine(port, "ERR BAD_CHAN invalid");
      }
    }
    return;
  }
  if (!framed && fmt::strStartsWith(line, len, "CHAN ADD ")) {
    if (parseChannelCsv(line + 9, false)) {
      persistSettings();
      sendLine(port, "Channels added.");
    } else {
      sendLine(port, "ERR BAD_CHAN invalid");
    }
    return;
  }

  // SCAN / SCAN ALL / LIST
  if ((!framed && fmt::strEq(line, len, "SCAN")) || (framed && fmt::strEqZ(ftype, "SCAN"))) {
    if (active_channel_count_ == 0) {
      if (framed) sendFmt(port, "ERR|SCAN|%u|EMPTY|no_channels", static_cast<unsigned>(seq));
      else sendLine(port, "ERR EMPTY no_channels");
      return;
    }
    if (manual_scan_pending_) {
      if (framed) sendFmt(port, "ERR|SCAN|%u|BUSY|radio_busy", static_cast<unsigned>(seq));
      else sendLine(port, "ERR BUSY radio_busy");
      return;
    }
    if (arbiter_) {
      if (!arbiter_->acquire(ProtocolId::EvilUart, RadioPriority::OneShotScan)) {
        if (framed) sendFmt(port, "ERR|SCAN|%u|BUSY|radio_busy", static_cast<unsigned>(seq));
        else sendLine(port, "ERR BUSY radio_busy");
        return;
      }
      manual_scan_lease_held_ = true;
    } else {
      manual_scan_lease_held_ = false;
    }
    bg_sweep_pending_ = false;
    bg_lease_held_ = false;
    clearPendingTx();

    if (!framed) sendLine(port, "Manual scan requested.");
    else sendFmt(port, "ACK|SCAN|%u|ok", static_cast<unsigned>(seq));
    radio_.clearApTable();
    const ChannelBitmap bm = RadioCore::bitmapFromChannelList(active_channels_, active_channel_count_);
    manual_scan_pending_ = true;
    manual_scan_port_ = port;
    manual_scan_framed_ = framed;
    manual_scan_seq_ = seq;
    radio_.startSweepAsync(ProtocolId::EvilUart, bm, active_min_ms_, active_max_ms_, passive_ms_, true, port);
    if (radio_.consumeSweepResult(ProtocolId::EvilUart, nullptr)) {
      finishManualScan();
    }
    return;
  }
  if ((!framed && fmt::strEq(line, len, "SCAN ALL")) || (framed && fmt::strEqZ(ftype, "SCAN_ALL"))) {
    if (manual_scan_pending_) {
      if (framed) sendFmt(port, "ERR|SCAN_ALL|%u|BUSY|radio_busy", static_cast<unsigned>(seq));
      else sendLine(port, "ERR BUSY radio_busy");
      return;
    }
    if (arbiter_) {
      if (!arbiter_->acquire(ProtocolId::EvilUart, RadioPriority::OneShotScan)) {
        if (framed) sendFmt(port, "ERR|SCAN_ALL|%u|BUSY|radio_busy", static_cast<unsigned>(seq));
        else sendLine(port, "ERR BUSY radio_busy");
        return;
      }
      manual_scan_lease_held_ = true;
    } else {
      manual_scan_lease_held_ = false;
    }
    bg_sweep_pending_ = false;
    bg_lease_held_ = false;
    clearPendingTx();

    if (!framed) sendLine(port, "Full scan requested (REFERENCE).");
    else sendFmt(port, "ACK|SCAN_ALL|%u|ok", static_cast<unsigned>(seq));
    radio_.clearApTable();
    const ChannelBitmap bm = RadioCore::bitmapForBand(BandMode::All, radio_.currentCountry());
    manual_scan_pending_ = true;
    manual_scan_port_ = port;
    manual_scan_framed_ = framed;
    manual_scan_seq_ = seq;
    radio_.startSweepAsync(ProtocolId::EvilUart, bm, active_min_ms_, active_max_ms_, passive_ms_, true, port);
    if (radio_.consumeSweepResult(ProtocolId::EvilUart, nullptr)) {
      finishManualScan();
    }
    return;
  }
  if ((!framed && fmt::strEq(line, len, "LIST")) || (framed && fmt::strEqZ(ftype, "LIST"))) {
    if (framed) sendFmt(port, "ACK|LIST|%u|ok", static_cast<unsigned>(seq));
    sendScanList(port, framed, seq);
    return;
  }

  // WARD ON|OFF / WARD HISTORY
  if (!framed && fmt::strEq(line, len, "WARD ON")) {
    ward_enabled_ = true;
    persistSettings();
    sendLine(port, "Wardriving ON");
    return;
  }
  if (!framed && fmt::strEq(line, len, "WARD OFF")) {
    cancelBgSweep();
    clearPendingTx();
    bg_cycle_pause_pending_ = false;
    ward_enabled_ = false;
    persistSettings();
    sendLine(port, "Wardriving OFF");
    return;
  }
  if (!framed && fmt::strStartsWith(line, len, "WARD HISTORY ")) {
    uint32_t v = 0;
    if (parseStrictUint(line + 13, &v) && v <= 3600000U) {
      ward_history_reset_ms_ = v;
      persistSettings();
      sendFmt(port, "Ward history: %lu ms", static_cast<unsigned long>(v));
    } else {
      sendLine(port, "ERR OUT_OF_RANGE 0..3600000");
    }
    return;
  }

  // SCANMODE / DWELL / TXPACE / RSSIDELTA
  if (!framed && fmt::strEq(line, len, "SCANMODE FAST")) {
    scan_mode_ = WardScanMode::Fast;
    persistSettings();
    sendLine(port, "Scan mode: FAST");
    return;
  }
  if (!framed && fmt::strEq(line, len, "SCANMODE FULL")) {
    scan_mode_ = WardScanMode::Full;
    persistSettings();
    sendLine(port, "Scan mode: FULL");
    return;
  }
  if (!framed && fmt::strStartsWith(line, len, "DWELL ")) {
    unsigned int a = 0, b = 0, c = 0;
    if (sscanf(line + 6, "%u %u %u", &a, &b, &c) == 3 &&
        a <= 1500U && b >= 1U && b <= 1500U && b >= a && c >= 1U && c <= 1500U) {
      active_min_ms_ = static_cast<uint16_t>(a);
      active_max_ms_ = static_cast<uint16_t>(b);
      passive_ms_    = static_cast<uint16_t>(c);
      persistSettings();
      sendFmt(port, "Dwell: %u/%u/%u ms", a, b, c);
    } else {
      sendLine(port, "ERR BAD_DWELL");
    }
    return;
  }
  if (!framed && fmt::strStartsWith(line, len, "TXPACE ")) {
    uint32_t v = 0;
    if (parseStrictUint(line + 7, &v) && v <= 1000U) {
      tx_pace_ms_ = static_cast<uint16_t>(v);
      persistSettings();
      sendFmt(port, "TX pace: %u ms", static_cast<unsigned>(tx_pace_ms_));
    } else {
      sendLine(port, "ERR OUT_OF_RANGE 0..1000");
    }
    return;
  }
  if (!framed && fmt::strStartsWith(line, len, "RSSIDELTA ")) {
    uint32_t v = 0;
    if (parseStrictUint(line + 10, &v) && v <= 50U) {
      rssi_delta_db_ = static_cast<uint8_t>(v);
      persistSettings();
      sendFmt(port, "RSSI delta: %u dB", static_cast<unsigned>(rssi_delta_db_));
    } else {
      sendLine(port, "ERR OUT_OF_RANGE 0..50");
    }
    return;
  }

  // DEAUTH / SNIFF safety gates (passive companion default refuses RF jam/deauth unless dedicated image)
  if (!framed && (fmt::strEq(line, len, "DEAUTH OFF") || fmt::strEq(line, len, "SNIFF OFF"))) {
    if (fmt::strEq(line, len, "DEAUTH OFF")) deauth_enabled_ = false;
    else sniff_enabled_ = false;
    sendLine(port, "OK");
    return;
  }
  if (!framed && (fmt::strEq(line, len, "DEAUTH ON") || fmt::strEq(line, len, "SNIFF ON"))) {
    sendLine(port, "ERR UNSUPPORTED passive_companion_only");
    return;
  }

  // ESPNOW PEER / CH / INFO
  if (!framed && fmt::strStartsWith(line, len, "ESPNOW ")) {
    const char* sub = line + 7;
    if (fmt::strEqZ(sub, "INFO")) {
      char peer[18];
      formatMacUpper(espnow_peer_mac_, peer);
      sendFmt(port, "ESP-NOW peer: %s", peer);
      sendFmt(port, "channel: %u", static_cast<unsigned>(espnow_channel_));
      sendLine(port, "note: tx_forced_ch1");
      return;
    }
    if (fmt::strStartsWithZ(sub, "PEER ")) {
      uint8_t mac[6];
      if (parseMac(sub + 5, mac)) {
        memcpy(espnow_peer_mac_, mac, 6);
        persistSettings();
        sendFmt(port, "ESP-NOW peer set.");
      } else {
        sendLine(port, "ERR BAD_MAC format");
      }
      return;
    }
    if (fmt::strStartsWithZ(sub, "CH ")) {
      espnow_channel_ = 1;
      persistSettings();
      sendLine(port, "ESP-NOW channel: 1");
      return;
    }
    sendLine(port, "ERR BAD_SUB PEER/CH/INFO");
    return;
  }

  if (!framed && fmt::strStartsWith(line, len, "INTERVAL ")) {
    uint32_t v = 0;
    if (parseStrictUint(line + 9, &v) && v <= 60000U) {
      scan_interval_ms_ = v;
      persistSettings();
      sendLine(port, "OK");
    } else {
      sendLine(port, "ERR OUT_OF_RANGE 0..60000");
    }
    return;
  }

  if (!framed && (fmt::strEq(line, len, "LED ON") || fmt::strEq(line, len, "LED OFF") ||
                  fmt::strEq(line, len, "HISTORY CLEAR") ||
                  fmt::strStartsWith(line, len, "HISTORY ") ||
                  fmt::strStartsWith(line, len, "SNIFF_TIMEOUT ") ||
                  fmt::strStartsWith(line, len, "TARGET "))) {
    if (fmt::strEq(line, len, "LED ON")) {
      led_enabled_ = true;
      persistSettings();
    } else if (fmt::strEq(line, len, "LED OFF")) {
      led_enabled_ = false;
      persistSettings();
    } else if (fmt::strEq(line, len, "HISTORY CLEAR")) {
      radio_.clearApTable();
      clearSidecar();
    }
    sendLine(port, "OK");
    return;
  }
}

void ProtoEvil::cancelManualScan() {
  if (!manual_scan_pending_) return;
  radio_.abortSweepByOwner(ProtocolId::EvilUart);
  if (manual_scan_lease_held_ && arbiter_) {
    arbiter_->release(ProtocolId::EvilUart);
  }
  manual_scan_pending_ = false;
  manual_scan_lease_held_ = false;
}

void ProtoEvil::finishManualScan() {
  const PortId target = manual_scan_port_;
  const bool framed = manual_scan_framed_;
  const uint8_t seq = manual_scan_seq_;
  const bool had_lease = manual_scan_lease_held_;
  manual_scan_pending_ = false;
  manual_scan_lease_held_ = false;
  if (had_lease && arbiter_) {
    arbiter_->release(ProtocolId::EvilUart);
  }
  last_scan_ms_ = sys_.millisNow();
  if (target == kPortUart1 && !transport_.isUartTxAttached()) {
    return;
  }
  sendScanList(target, framed, seq);
  if (target == kPortUart1) {
    transport_.uartTxFlush();
  }
}

void ProtoEvil::cancelBgSweep() {
  if (!bg_sweep_pending_) return;
  if (!manual_scan_pending_) {
    radio_.abortSweepByOwner(ProtocolId::EvilUart);
    if (bg_lease_held_ && arbiter_ && arbiter_->currentOwner() == ProtocolId::EvilUart) {
      arbiter_->release(ProtocolId::EvilUart);
    }
  }
  bg_sweep_pending_ = false;
  bg_lease_held_ = false;
}

void ProtoEvil::onTick(uint32_t now_ms) {
  if (manual_scan_pending_) {
    if (manual_scan_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
      cancelManualScan();
      return;
    }
    if (arbiter_ && arbiter_->currentOwner() != ProtocolId::EvilUart) {
      manual_scan_pending_ = false;
      manual_scan_lease_held_ = false;
      radio_.abortSweepByOwner(ProtocolId::EvilUart);
      return;
    }
    if (radio_.consumeSweepResult(ProtocolId::EvilUart, nullptr)) {
      finishManualScan();
      return;
    }
    if (!radio_.isSweepOwnedBy(ProtocolId::EvilUart)) {
      cancelManualScan();
    }
    return;
  }
  tickBackground(now_ms);
}

void ProtoEvil::processBackgroundSweepResults(const SweepStats& st) {
  const uint32_t tx_now = sys_.millisNow();
  for (uint16_t k = 0; k < st.updated_count; ++k) {
    const uint16_t slot_idx = st.updated_indices[k];
    if (slot_idx >= kC5cApTableCapacity) continue;
    const ApRecord& ap = radio_.slot(slot_idx);
    if (!ap.used) continue;
    EvilSlotState& slot_st = sidecar_[slot_idx];
    const bool valid_prev = (slot_st.sent_once != 0U) &&
                            (ap.generation != 0U) &&
                            (slot_st.generation == ap.generation);
    const bool due_ttl = !valid_prev ||
                         (ward_history_reset_ms_ > 0U &&
                          (tx_now - slot_st.last_sent_ms) >= ward_history_reset_ms_);
    const bool due_rssi = valid_prev &&
                          (static_cast<int>(ap.rssi) - static_cast<int>(slot_st.last_sent_rssi) >=
                           static_cast<int>(rssi_delta_db_));
    if ((due_ttl || due_rssi) && slot_st.pending_tx == 0U) {
      slot_st.pending_tx = 1U;
      pending_tx_count_++;
    }
  }
  drainPendingEspNowTx(tx_now);
}

bool ProtoEvil::drainPendingEspNowTx(uint32_t now_ms) {
  if (pending_tx_count_ == 0U) {
    return false;
  }
  if (!ward_enabled_ || !scan_running_ || radio_.isEspNowPaused()) {
    return false;
  }
  if (arbiter_ && !arbiter_->canRunBackground()) {
    return false;
  }
  if (has_espnow_tx_ && (now_ms - last_espnow_tx_ms_) < tx_pace_ms_) {
    return true;
  }
  bool sent_one = false;
  bool found_any = false;
  for (uint16_t step = 0; step < kC5cApTableCapacity; ++step) {
    const uint16_t idx =
        static_cast<uint16_t>((tx_drain_cursor_ + step) % kC5cApTableCapacity);
    EvilSlotState& slot_st = sidecar_[idx];
    if (slot_st.pending_tx == 0U) {
      continue;
    }
    slot_st.pending_tx = 0U;
    if (pending_tx_count_ > 0U) {
      pending_tx_count_--;
    }
    tx_drain_cursor_ = static_cast<uint16_t>((idx + 1U) % kC5cApTableCapacity);
    found_any = true;
    const ApRecord& ap = radio_.slot(idx);
    if (!ap.used || !isActiveChannel(ap.channel)) {
      continue;
    }
    if (radio_.sendEvilApBroadcast(espnow_peer_mac_, espnow_channel_, ap, 1)) {
      slot_st.generation = ap.generation;
      slot_st.sent_once = 1U;
      slot_st.last_sent_ms = now_ms;
      slot_st.last_sent_rssi = ap.rssi;
      last_espnow_tx_ms_ = now_ms;
      has_espnow_tx_ = true;
      ap_sent_total_++;
      sent_one = true;
    }
    break;
  }
  if (!found_any) {
    pending_tx_count_ = 0U;
  }
  return sent_one || (pending_tx_count_ > 0U);
}

void ProtoEvil::runBackgroundSlice(uint32_t now_ms) {
  last_bg_sweep_ms_ = now_ms;

  // Time-sliced batch scan (<=3 active channels OR <=2 passive/DFS channels per tick,
  // driven asynchronously so main loop() remains responsive every 2ms).
  uint8_t batch[4];
  size_t batch_len = 0;
  if (bg_cursor_ >= active_channel_count_) {
    bg_cursor_ = 0;
  }
  const bool first_is_passive = isPassiveOnlyChannel(active_channels_[bg_cursor_]);
  const size_t max_in_batch = first_is_passive ? 2U : 3U;
  while (batch_len < max_in_batch && bg_cursor_ < active_channel_count_) {
    const uint8_t ch = active_channels_[bg_cursor_];
    if (batch_len > 0 && isPassiveOnlyChannel(ch) != first_is_passive) {
      break;
    }
    batch[batch_len++] = ch;
    bg_cursor_++;
  }
  if (bg_cursor_ >= active_channel_count_) {
    bg_cursor_ = 0;
    bg_cycle_pause_pending_ = true;
  }

  const ChannelBitmap bm = RadioCore::bitmapFromChannelList(batch, batch_len);
  bg_sweep_pending_ = true;
  radio_.startSweepAsync(ProtocolId::EvilUart, bm, active_min_ms_, active_max_ms_, passive_ms_, true);
  SweepStats st;
  if (radio_.consumeSweepResult(ProtocolId::EvilUart, &st)) {
    bg_sweep_pending_ = false;
    if (bg_lease_held_ && arbiter_ && arbiter_->currentOwner() == ProtocolId::EvilUart) {
      arbiter_->release(ProtocolId::EvilUart);
    }
    bg_lease_held_ = false;
    last_bg_sweep_ms_ = sys_.millisNow();
    processBackgroundSweepResults(st);
  }
}

void ProtoEvil::tickBackground(uint32_t now_ms) {
  if (bg_sweep_pending_) {
    if (!ward_enabled_ || !scan_running_ || radio_.isEspNowPaused() ||
        (arbiter_ && arbiter_->currentOwner() != ProtocolId::EvilUart)) {
      cancelBgSweep();
      return;
    }
    SweepStats st;
    if (radio_.consumeSweepResult(ProtocolId::EvilUart, &st)) {
      bg_sweep_pending_ = false;
      if (bg_lease_held_ && arbiter_ && arbiter_->currentOwner() == ProtocolId::EvilUart) {
        arbiter_->release(ProtocolId::EvilUart);
      }
      bg_lease_held_ = false;
      last_bg_sweep_ms_ = sys_.millisNow();
      processBackgroundSweepResults(st);
      return;
    }
    if (!radio_.isSweepOwnedBy(ProtocolId::EvilUart)) {
      cancelBgSweep();
    }
    return;
  }

  if (!ward_enabled_ || !scan_running_ || radio_.isEspNowPaused()) {
    return;
  }
  if (arbiter_ && !arbiter_->canRunBackground()) {
    return;
  }
  if (active_channel_count_ == 0) {
    return;
  }
  if (drainPendingEspNowTx(now_ms)) {
    return;
  }
  if (has_espnow_tx_ && (now_ms - last_espnow_tx_ms_) < tx_pace_ms_) {
    return;
  }
  if (bg_cycle_pause_pending_) {
    if ((now_ms - last_bg_sweep_ms_) < scan_interval_ms_) {
      return;
    }
    bg_cycle_pause_pending_ = false;
  }

  if (arbiter_) {
    if (!arbiter_->acquire(ProtocolId::EvilUart, RadioPriority::Background)) {
      return;
    }
    bg_lease_held_ = true;
  } else {
    bg_lease_held_ = false;
  }
  runBackgroundSlice(now_ms);
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_EVIL
