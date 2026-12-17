#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_PORKCHOP
#include "proto_porkchop.h"

#include <stdio.h>
#include <string.h>

#include "../core/c5c_format.h"

namespace c5c {

namespace {

static const ProtocolDescriptor kPorkchopDescriptor = {
    ProtocolId::Porkchop,
    "porkchop",
    40U,
    0U,
    2U,
};

}  // namespace

ProtoPorkchop::ProtoPorkchop(RadioCore& radio,
                             ITransportHal& transport,
                             RadioArbiter* arbiter)
    : radio_(radio),
      transport_(transport),
      arbiter_(arbiter),
      scan_pending_(false),
      scan_lease_held_(false),
      scan_port_(kPortUsb) {}

const ProtocolDescriptor& ProtoPorkchop::descriptor() const {
  return kPorkchopDescriptor;
}

MatchResult ProtoPorkchop::matchLine(const char* line,
                                     size_t len,
                                     bool is_active_session,
                                     PortId port) const {
  (void)is_active_session;
  (void)port;
  if (!line || len == 0) return MatchResult::NoMatch;
  if (fmt::strEq(line, len, "ping") ||
      fmt::strEq(line, len, "pork_caps") ||
      fmt::strEq(line, len, "scan_networks") ||
      fmt::strEq(line, len, "show_scan_results") ||
      fmt::strEq(line, len, "stop") ||
      fmt::strEq(line, len, "channel_view")) {
    return MatchResult::Match;
  }
  return MatchResult::NoMatch;
}

void ProtoPorkchop::reset() {
  cancelPendingScan();
}

void ProtoPorkchop::cancelPendingScan() {
  radio_.abortSweepByOwner(ProtocolId::Porkchop);
  if (scan_lease_held_ && arbiter_) {
    arbiter_->release(ProtocolId::Porkchop);
  }
  scan_pending_ = false;
  scan_lease_held_ = false;
}

void ProtoPorkchop::finishPendingScan() {
  const PortId target = scan_port_;
  const bool had_lease = scan_lease_held_;
  scan_pending_ = false;
  scan_lease_held_ = false;
  if (had_lease && arbiter_) {
    arbiter_->release(ProtocolId::Porkchop);
  }
  if (target == kPortUart1 && !transport_.isUartTxAttached()) {
    return;
  }
  sendLine(target, "WiFi scan completed");
  if (target == kPortUart1) {
    transport_.uartTxFlush();
  }
}

void ProtoPorkchop::sendLine(PortId target, const char* s) {
  fmt::writeLineStr(transport_, target, s);
}

void ProtoPorkchop::sanitizeCsvField(const uint8_t* src,
                                     size_t src_len,
                                     char* out,
                                     size_t out_cap) {
  fmt::sanitizeAscii(src, src_len, out, out_cap, "\",");
}

void ProtoPorkchop::emitScanResultsCsv(PortId target) {
  // 8-column quoted CSV, 1-based index:
  // "idx","SSID","vendor","BSSID","ch","sec","RSSI","band"
  size_t out_idx = 0;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    const ApRecord& ap = radio_.slot(i);
    if (!ap.used) continue;
    out_idx++;

    char ssid[36];
    sanitizeCsvField(ap.ssid, ap.ssid_len, ssid, sizeof(ssid));
    char bssid[18];
    formatMacUpper(ap.bssid, bssid);
    const char* band = isChannel5g(ap.channel) ? "5GHz" : "2.4GHz";

    char line[kC5cMaxLineBytes];
    snprintf(line, sizeof(line),
             "\"%u\",\"%s\",\"Unknown\",\"%s\",\"%u\",\"%s\",\"%d\",\"%s\"",
             static_cast<unsigned>(out_idx),
             ssid,
             bssid,
             static_cast<unsigned>(ap.channel),
             authToPorkchopName(ap.auth),
             static_cast<int>(ap.rssi),
             band);
    sendLine(target, line);
  }
  sendLine(target, "Scan results printed");
}

void ProtoPorkchop::emitChannelView(PortId target) {
  sendLine(target, "channel_view_start");
  sendLine(target, "band:24");
  char line[32];
  for (uint8_t ch = 1; ch <= 13; ++ch) {
    snprintf(line, sizeof(line), "ch%u:%u",
             static_cast<unsigned>(ch),
             static_cast<unsigned>(radio_.countOnChannel(ch)));
    sendLine(target, line);
  }
  sendLine(target, "band:5");
  for (uint8_t i = 0; i < kChannel5gCount; ++i) {
    const uint8_t ch = kChannels5g[i];
    const uint16_t cnt = radio_.countOnChannel(ch);
    if (cnt > 0 || ch <= 165) {
      snprintf(line, sizeof(line), "ch%u:%u",
               static_cast<unsigned>(ch),
               static_cast<unsigned>(cnt));
      sendLine(target, line);
    }
  }
  sendLine(target, "channel_view_end");
}

void ProtoPorkchop::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  if (!ctx.line || ctx.len == 0) return;

  if (fmt::strEq(ctx.line, ctx.len, "ping")) {
    sendLine(ctx.port, "pong");
    return;
  }
  if (fmt::strEq(ctx.line, ctx.len, "pork_caps")) {
    sendLine(ctx.port, "pork_caps|proto=1|file_get=0|gps=0|fw=c5-companion");
    return;
  }
  if (fmt::strEq(ctx.line, ctx.len, "scan_networks")) {
    if (scan_pending_) {
      sendLine(ctx.port, "WiFi scan busy");
      return;
    }
    if (arbiter_) {
      if (!arbiter_->acquire(ProtocolId::Porkchop, RadioPriority::OneShotScan)) {
        sendLine(ctx.port, "WiFi scan busy");
        return;
      }
      scan_lease_held_ = true;
    } else {
      scan_lease_held_ = false;
    }
    radio_.clearApTable();
    const ChannelBitmap bm = RadioCore::bitmapForBand(BandMode::All, radio_.currentCountry());
    scan_pending_ = true;
    scan_port_ = ctx.port;
    radio_.startSweepAsync(ProtocolId::Porkchop, bm, 30, 85, 120, true, ctx.port);
    if (radio_.consumeSweepResult(ProtocolId::Porkchop, nullptr)) {
      finishPendingScan();
    }
    return;
  }
  if (fmt::strEq(ctx.line, ctx.len, "show_scan_results")) {
    if (scan_pending_ ||
        (radio_.isSweepInProgress() && radio_.isSweepOwnedBy(ProtocolId::Porkchop))) {
      sendLine(ctx.port, "Scan still in progress...");
      return;
    }
    emitScanResultsCsv(ctx.port);
    return;
  }
  if (fmt::strEq(ctx.line, ctx.len, "stop")) {
    cancelPendingScan();
    sendLine(ctx.port, "Stop command received");
    effect.request_bg_resume = true;
    return;
  }
  if (fmt::strEq(ctx.line, ctx.len, "channel_view")) {
    emitChannelView(ctx.port);
    return;
  }
}

void ProtoPorkchop::onTick(uint32_t now_ms) {
  (void)now_ms;
  if (!scan_pending_) return;
  if (scan_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
    cancelPendingScan();
    return;
  }
  if (arbiter_ && arbiter_->currentOwner() != ProtocolId::Porkchop) {
    scan_pending_ = false;
    scan_lease_held_ = false;
    radio_.abortSweepByOwner(ProtocolId::Porkchop);
    return;
  }
  if (radio_.consumeSweepResult(ProtocolId::Porkchop, nullptr)) {
    finishPendingScan();
    return;
  }
  if (!radio_.isSweepOwnedBy(ProtocolId::Porkchop)) {
    cancelPendingScan();
  }
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_PORKCHOP
