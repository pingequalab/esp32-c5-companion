#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_MARAUDER
#include "proto_marauder.h"

#include <stdio.h>
#include <string.h>

#include "../core/c5c_format.h"
#include "../core/wifi_mgmt_parser.h"

namespace c5c {

namespace {

static const ProtocolDescriptor kMarauderDescriptor = {
    ProtocolId::MarauderLite,
    "marauder",
    50U,
    static_cast<uint8_t>(kProtoCapSession | kProtoCapSniffer),
    4U,
};

bool parseChannelNum(const char* s, uint8_t* out) {
  if (!s || *s == '\0' || !out) return false;
  uint32_t v = 0;
  if (!fmt::parseStrictUint(s, &v) || v > 200U) return false;
  const uint8_t ch = static_cast<uint8_t>(v);
  if (!isChannel2g(ch) && !isChannel5g(ch)) return false;
  *out = ch;
  return true;
}

}  // namespace

ProtoMarauderLite::ProtoMarauderLite(RadioCore& radio,
                                     ITransportHal& transport,
                                     ISystemHal& sys,
                                     RadioArbiter* arbiter)
    : radio_(radio),
      transport_(transport),
      sys_(sys),
      arbiter_(arbiter),
      mode_(Mode::Idle),
      active_port_(kPortUsb),
      current_channel_(1),
      last_tick_ms_(0),
      scanall_pending_(false),
      scanall_lease_held_(false),
      scanall_port_(kPortUsb),
      wardrive_sweep_pending_(false),
      sniff_frames_emitted_(0U) {
  clearSniffCache();
}

const ProtocolDescriptor& ProtoMarauderLite::descriptor() const {
  return kMarauderDescriptor;
}

MatchResult ProtoMarauderLite::matchLine(const char* line,
                                         size_t len,
                                         bool is_active_session,
                                         PortId port) const {
  (void)is_active_session;
  (void)port;
  if (!line || len == 0) return MatchResult::NoMatch;
  if (fmt::strEq(line, len, "scanall") ||
      fmt::strEq(line, len, "sniffbeacon") ||
      fmt::strEq(line, len, "sniffprobe") ||
      fmt::strEq(line, len, "stopscan") ||
      fmt::strEq(line, len, "list -a") ||
      fmt::strEq(line, len, "channel") ||
      fmt::strEq(line, len, "wardrive") ||
      fmt::strEq(line, len, "clearlist") ||
      fmt::strStartsWith(line, len, "channel -s ") ||
      fmt::strEq(line, len, "attack") ||
      fmt::strStartsWith(line, len, "attack ") ||
      fmt::strEq(line, len, "deauth") ||
      fmt::strStartsWith(line, len, "deauth ") ||
      fmt::strEq(line, len, "beaconspam") ||
      fmt::strStartsWith(line, len, "beaconspam ")) {
    return MatchResult::Match;
  }
  return MatchResult::NoMatch;
}

void ProtoMarauderLite::clearSniffCache() {
  memset(sniff_cache_, 0, sizeof(sniff_cache_));
}

bool ProtoMarauderLite::allowSniffEmit(const uint8_t mac[6], uint32_t now_ms) {
  size_t empty_idx = kSniffCacheCapacity;
  size_t oldest_idx = 0U;
  uint32_t oldest_age = 0U;

  for (size_t i = 0; i < kSniffCacheCapacity; ++i) {
    if (sniff_cache_[i].used) {
      if (memcmp(sniff_cache_[i].mac, mac, 6U) == 0) {
        const uint32_t age = now_ms - sniff_cache_[i].last_emit_ms;
        if (age < kSniffThrottleWindowMs) {
          return false;
        }
        sniff_cache_[i].last_emit_ms = now_ms;
        return true;
      }
      const uint32_t age = now_ms - sniff_cache_[i].last_emit_ms;
      if (age >= oldest_age) {
        oldest_age = age;
        oldest_idx = i;
      }
    } else if (empty_idx == kSniffCacheCapacity) {
      empty_idx = i;
    }
  }

  const size_t target_idx = (empty_idx < kSniffCacheCapacity) ? empty_idx : oldest_idx;
  memcpy(sniff_cache_[target_idx].mac, mac, 6U);
  sniff_cache_[target_idx].used = 1U;
  sniff_cache_[target_idx].last_emit_ms = now_ms;
  return true;
}

void ProtoMarauderLite::reset() {
  stop();
  active_port_ = kPortUsb;
  current_channel_ = 1;
  last_tick_ms_ = 0;
  sniff_frames_emitted_ = 0U;
  clearSniffCache();
}

void ProtoMarauderLite::onSessionExit() {
  stop();
}

void ProtoMarauderLite::cancelScanAll() {
  if (scanall_pending_) {
    radio_.abortSweepByOwner(ProtocolId::MarauderLite);
    if (scanall_lease_held_ && arbiter_) {
      arbiter_->release(ProtocolId::MarauderLite);
    }
    scanall_pending_ = false;
    scanall_lease_held_ = false;
  }
}

void ProtoMarauderLite::finishScanAll() {
  const PortId target = scanall_port_;
  const bool had_lease = scanall_lease_held_;
  scanall_pending_ = false;
  scanall_lease_held_ = false;
  if (had_lease && arbiter_) {
    arbiter_->release(ProtocolId::MarauderLite);
  }
  if (target == kPortUart1 && !transport_.isUartTxAttached()) {
    return;
  }
  char msg[64];
  snprintf(msg, sizeof(msg), "Scan complete: %u APs found",
           static_cast<unsigned>(radio_.apCount()));
  sendLine(target, msg);
  if (target == kPortUart1) {
    transport_.uartTxFlush();
  }
}

void ProtoMarauderLite::emitWardriveSweep(const SweepStats& st) {
  for (uint16_t i = 0; i < st.updated_count; ++i) {
    const ApRecord& ap = radio_.slot(st.updated_indices[i]);
    if (!ap.used) continue;
    char bssid[18];
    formatMacUpper(ap.bssid, bssid);
    char line[kC5cMaxLineBytes];
    snprintf(line, sizeof(line), "WD|%s|%u|%d|%s",
             bssid,
             static_cast<unsigned>(ap.channel),
             static_cast<int>(ap.rssi),
             authToEvilName(ap.auth));
    sendLine(active_port_, line);
  }
  if (active_port_ == kPortUart1 && transport_.isUartTxAttached()) {
    transport_.uartTxFlush();
  }
}

void ProtoMarauderLite::stop() {
  radio_.abortSweepByOwner(ProtocolId::MarauderLite);
  scanall_pending_ = false;
  scanall_lease_held_ = false;
  wardrive_sweep_pending_ = false;
  if (mode_ != Mode::Idle) {
    mode_ = Mode::Idle;
    radio_.setPromiscuous(false, current_channel_);
  }
  clearSniffCache();
  if (arbiter_) {
    arbiter_->release(ProtocolId::MarauderLite);
  }
}

void ProtoMarauderLite::sendLine(PortId target, const char* s) {
  fmt::writeLineStr(transport_, target, s);
}

void ProtoMarauderLite::emitApList(PortId target) {
  size_t idx = 0;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    const ApRecord& ap = radio_.slot(i);
    if (!ap.used) continue;
    char bssid[18];
    formatMacUpper(ap.bssid, bssid);
    char ssid[33];
    fmt::sanitizeAscii(ap.ssid, ap.ssid_len, ssid, sizeof(ssid));

    char line[kC5cMaxLineBytes];
    snprintf(line, sizeof(line), "[%u] Ch:%u RSSI:%d %s %s %s",
             static_cast<unsigned>(idx),
             static_cast<unsigned>(ap.channel),
             static_cast<int>(ap.rssi),
             bssid,
             authToEvilName(ap.auth),
             ssid);
    sendLine(target, line);
    idx++;
  }
  if (idx == 0) {
    sendLine(target, "No APs in list");
  }
}

void ProtoMarauderLite::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  if (!ctx.line || ctx.len == 0) return;

  // Active offensive commands -> refuse cleanly and direct user to dedicated image.
  // Never overwrite active_port_ on refused or read-only queries (prevents cross-port hijack).
  if (fmt::strStartsWith(ctx.line, ctx.len, "attack") ||
      fmt::strEq(ctx.line, ctx.len, "deauth") ||
      fmt::strStartsWith(ctx.line, ctx.len, "deauth ") ||
      fmt::strEq(ctx.line, ctx.len, "beaconspam") ||
      fmt::strStartsWith(ctx.line, ctx.len, "beaconspam ")) {
    sendLine(ctx.port, C5C_MARAUDER_HINT);
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "scanall")) {
    stop();
    if (arbiter_) {
      if (!arbiter_->acquire(ProtocolId::MarauderLite, RadioPriority::OneShotScan)) {
        sendLine(ctx.port, "Radio busy");
        return;
      }
      scanall_lease_held_ = true;
    } else {
      scanall_lease_held_ = false;
    }
    radio_.clearApTable();
    const ChannelBitmap bm = RadioCore::bitmapForBand(BandMode::All, radio_.currentCountry());
    scanall_pending_ = true;
    scanall_port_ = ctx.port;
    radio_.startSweepAsync(ProtocolId::MarauderLite, bm, 30, 85, 120, true, ctx.port);
    if (radio_.consumeSweepResult(ProtocolId::MarauderLite, nullptr)) {
      finishScanAll();
    }
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "sniffbeacon")) {
    cancelScanAll();
    wardrive_sweep_pending_ = false;
    if (arbiter_ && !arbiter_->acquire(ProtocolId::MarauderLite, RadioPriority::ForegroundSession)) {
      sendLine(ctx.port, "Radio busy");
      return;
    }
    mode_ = Mode::SniffBeacon;
    active_port_ = ctx.port;
    clearSniffCache();
    last_tick_ms_ = (ctx.now_ms != 0U) ? ctx.now_ms : sys_.millisNow();
    radio_.setPromiscuous(true, current_channel_);
    sendLine(ctx.port, "Starting Beacon Sniff");
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "sniffprobe")) {
    cancelScanAll();
    wardrive_sweep_pending_ = false;
    if (arbiter_ && !arbiter_->acquire(ProtocolId::MarauderLite, RadioPriority::ForegroundSession)) {
      sendLine(ctx.port, "Radio busy");
      return;
    }
    mode_ = Mode::SniffProbe;
    active_port_ = ctx.port;
    clearSniffCache();
    last_tick_ms_ = (ctx.now_ms != 0U) ? ctx.now_ms : sys_.millisNow();
    radio_.setPromiscuous(true, current_channel_);
    sendLine(ctx.port, "Starting Probe Sniff");
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "wardrive")) {
    cancelScanAll();
    wardrive_sweep_pending_ = false;
    if (arbiter_ && !arbiter_->acquire(ProtocolId::MarauderLite, RadioPriority::ForegroundSession)) {
      sendLine(ctx.port, "Radio busy");
      return;
    }
    mode_ = Mode::Wardrive;
    active_port_ = ctx.port;
    last_tick_ms_ = 0;
    radio_.setPromiscuous(false, current_channel_);
    sendLine(ctx.port, "Starting Dual-Band Wardrive");
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "stopscan")) {
    stop();
    sendLine(ctx.port, "Stopping WiFi");
    effect.request_bg_resume = true;
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "list -a")) {
    emitApList(ctx.port);
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "clearlist")) {
    radio_.clearApTable();
    sendLine(ctx.port, "AP list cleared");
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "channel")) {
    char msg[32];
    snprintf(msg, sizeof(msg), "Current channel: %u", static_cast<unsigned>(current_channel_));
    sendLine(ctx.port, msg);
    return;
  }

  if (fmt::strStartsWith(ctx.line, ctx.len, "channel -s ")) {
    uint8_t ch = 0;
    if (parseChannelNum(ctx.line + 11, &ch)) {
      current_channel_ = ch;
      if (mode_ == Mode::SniffBeacon || mode_ == Mode::SniffProbe) {
        clearSniffCache();
        radio_.setPromiscuous(true, current_channel_);
      }
      char msg[32];
      snprintf(msg, sizeof(msg), "Channel set: %u", static_cast<unsigned>(current_channel_));
      sendLine(ctx.port, msg);
    } else {
      sendLine(ctx.port, "Invalid channel");
    }
    return;
  }
}

void ProtoMarauderLite::onTick(uint32_t now_ms) {
  if (scanall_pending_) {
    if (scanall_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
      cancelScanAll();
      return;
    }
    if (arbiter_ && arbiter_->currentOwner() != ProtocolId::MarauderLite) {
      scanall_pending_ = false;
      scanall_lease_held_ = false;
      radio_.abortSweepByOwner(ProtocolId::MarauderLite);
      return;
    }
    if (radio_.consumeSweepResult(ProtocolId::MarauderLite, nullptr)) {
      finishScanAll();
      return;
    }
    if (!radio_.isSweepOwnedBy(ProtocolId::MarauderLite)) {
      cancelScanAll();
    }
    return;
  }

  if (mode_ == Mode::Idle) return;
  if (active_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
    stop();
    return;
  }
  if (arbiter_ && arbiter_->currentOwner() != ProtocolId::MarauderLite) {
    stop();
    return;
  }
  if (mode_ != Mode::Wardrive) return;

  if (wardrive_sweep_pending_) {
    SweepStats st;
    if (radio_.consumeSweepResult(ProtocolId::MarauderLite, &st)) {
      wardrive_sweep_pending_ = false;
      last_tick_ms_ = sys_.millisNow();
      emitWardriveSweep(st);
    } else if (!radio_.isSweepOwnedBy(ProtocolId::MarauderLite)) {
      wardrive_sweep_pending_ = false;
    }
    return;
  }

  if (last_tick_ms_ != 0U && (now_ms - last_tick_ms_) < 1500U) return;
  last_tick_ms_ = now_ms;
  const ChannelBitmap bm = RadioCore::bitmapForBand(BandMode::All, radio_.currentCountry());
  wardrive_sweep_pending_ = true;
  radio_.startSweepAsync(ProtocolId::MarauderLite, bm, 30, 85, 120, true, active_port_);
  SweepStats st;
  if (radio_.consumeSweepResult(ProtocolId::MarauderLite, &st)) {
    wardrive_sweep_pending_ = false;
    emitWardriveSweep(st);
  }
}

void ProtoMarauderLite::onPromiscuousFrame(const PromiscuousFrame& frame) {
  if (mode_ != Mode::SniffBeacon && mode_ != Mode::SniffProbe) {
    return;
  }
  if (active_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
    stop();
    return;
  }
  if (arbiter_ && arbiter_->currentOwner() != ProtocolId::MarauderLite) {
    stop();
    return;
  }

  ParsedMgmtFrame parsed;
  if (!parseMgmtBeaconOrProbe(frame.payload, frame.payload_len, &parsed)) {
    return;
  }

  const bool is_beacon_mode = (mode_ == Mode::SniffBeacon);
  if (is_beacon_mode && parsed.subtype != MgmtSubtype::Beacon) {
    return;
  }
  if (!is_beacon_mode && parsed.subtype != MgmtSubtype::ProbeReq) {
    return;
  }

  const uint8_t* mac = is_beacon_mode ? parsed.bssid : parsed.src_mac;
  const uint32_t ts = (frame.seen_ms != 0U) ? frame.seen_ms : sys_.millisNow();
  if (!allowSniffEmit(mac, ts)) {
    return;
  }

  uint8_t ch = current_channel_;
  if (isChannel2g(frame.channel) || isChannel5g(frame.channel)) {
    ch = frame.channel;
  } else if (parsed.ds_channel != 0U) {
    ch = parsed.ds_channel;
  }

  char mac_str[18];
  formatMacUpper(mac, mac_str);

  char ssid_str[33];
  if (parsed.ssid_hidden) {
    snprintf(ssid_str, sizeof(ssid_str), "%s", is_beacon_mode ? "<hidden>" : "<broadcast>");
  } else {
    fmt::sanitizeAscii(parsed.ssid, parsed.ssid_len, ssid_str, sizeof(ssid_str), "|");
  }

  char line[kC5cMaxLineBytes];
  snprintf(line, sizeof(line), "%s|%s|%u|%d|%s",
           is_beacon_mode ? "BEACON" : "PROBE",
           mac_str,
           static_cast<unsigned>(ch),
           static_cast<int>(frame.rssi),
           ssid_str);
  sendLine(active_port_, line);
  sniff_frames_emitted_++;
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_MARAUDER
