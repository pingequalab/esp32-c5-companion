#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_C5P
#include "proto_c5p.h"

#include <stdio.h>
#include <string.h>

#include "../core/c5c_format.h"

namespace c5c {

namespace {

static const ProtocolDescriptor kC5PlusDescriptor = {
    ProtocolId::C5Plus,
    "c5p",
    20U,
    0U,
    3U,
};

}  // namespace

ProtoC5Plus::ProtoC5Plus(RadioCore& radio,
                         ITransportHal& transport,
                         RadioArbiter* arbiter)
    : radio_(radio),
      transport_(transport),
      arbiter_(arbiter),
      json_mode_(false),
      scan_pending_(false),
      scan_lease_held_(false),
      scan_port_(kPortUsb) {}

const ProtocolDescriptor& ProtoC5Plus::descriptor() const {
  return kC5PlusDescriptor;
}

MatchResult ProtoC5Plus::matchLine(const char* line,
                                   size_t len,
                                   bool is_active_session,
                                   PortId port) const {
  (void)is_active_session;
  (void)port;
  if (!line || len < 3 || !fmt::strStartsWith(line, len, "C5+")) {
    return MatchResult::NoMatch;
  }
  if (fmt::strEq(line, len, "C5+QUIET")) {
    return MatchResult::MatchQuiet;
  }
  if (fmt::strEq(line, len, "C5+HELLO") ||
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
  return MatchResult::NoMatch;
}

void ProtoC5Plus::reset() {
  cancelPendingScan();
  json_mode_ = false;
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

void ProtoC5Plus::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  if (!ctx.line || ctx.len == 0) return;

  if (fmt::strEq(ctx.line, ctx.len, "C5+HELLO")) {
    emitHello(ctx.port);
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
    if (json_mode_) sendLine(ctx.port, "{\"type\":\"ok\",\"cmd\":\"STOP\"}");
    else sendLine(ctx.port, "@OK\tSTOP");
    effect.request_bg_resume = true;
    return;
  }

  if (fmt::strEq(ctx.line, ctx.len, "C5+QUIET")) {
    cancelPendingScan();
    if (ctx.port == kPortUart1) {
      if (ctx.port_tx_attached) {
        if (json_mode_) sendLine(ctx.port, "{\"type\":\"ok\",\"cmd\":\"QUIET\"}");
        else sendLine(ctx.port, "@OK\tQUIET");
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
  (void)now_ms;
  if (!scan_pending_) return;
  if (scan_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
    cancelPendingScan();
    return;
  }
  if (arbiter_ && arbiter_->currentOwner() != ProtocolId::C5Plus) {
    scan_pending_ = false;
    scan_lease_held_ = false;
    radio_.abortSweepByOwner(ProtocolId::C5Plus);
    return;
  }
  if (radio_.consumeSweepResult(ProtocolId::C5Plus, nullptr)) {
    finishPendingScan();
    return;
  }
  if (!radio_.isSweepOwnedBy(ProtocolId::C5Plus)) {
    cancelPendingScan();
  }
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_C5P
