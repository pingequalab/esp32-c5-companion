#include "../core/c5c_board_config.h"

#if C5C_ENABLE_PROTO_QM
#include "proto_qm.h"

#include <stdio.h>
#include <string.h>

#include "../core/c5c_format.h"

namespace c5c {

namespace {

static const ProtocolDescriptor kQmDescriptor = {
    ProtocolId::Quartermaster,
    "qm",
    10U,
    kProtoCapSession,
    1U,
};

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  return -1;
}

}  // namespace

ProtoQuartermaster::ProtoQuartermaster(RadioCore& radio,
                                       ITransportHal& transport,
                                       ISystemHal& sys,
                                       RadioArbiter* arbiter,
                                       SettingsStore* settings)
    : radio_(radio),
      transport_(transport),
      sys_(sys),
      arbiter_(arbiter),
      settings_(settings),
      pool_(nullptr) {
  reset();
}

const ProtocolDescriptor& ProtoQuartermaster::descriptor() const {
  return kQmDescriptor;
}

bool ProtoQuartermaster::isRecognizedCommand(const char* cmd, size_t clen) {
  if (!cmd || clen == 0) return false;
  return fmt::strEq(cmd, clen, "HELLO") ||
         fmt::strEq(cmd, clen, "PLAN") ||
         fmt::strEq(cmd, clen, "START") ||
         fmt::strEq(cmd, clen, "STOP") ||
         fmt::strEq(cmd, clen, "IDENT") ||
         fmt::strEq(cmd, clen, "LED") ||
         fmt::strEq(cmd, clen, "BOOTLOADER") ||
         fmt::strEq(cmd, clen, "REBOOT") ||
         fmt::strEq(cmd, clen, "HUB") ||
         fmt::strEq(cmd, clen, "USB") ||
         fmt::strEq(cmd, clen, "AIR") ||
         fmt::strEq(cmd, clen, "UNPAIR") ||
         fmt::strEq(cmd, clen, "PAIR") ||
         fmt::strEq(cmd, clen, "ADMIT") ||
         fmt::strEq(cmd, clen, "FORGET") ||
         fmt::strEq(cmd, clen, "TO");
}

MatchResult ProtoQuartermaster::matchLine(const char* line,
                                          size_t len,
                                          bool is_active_session,
                                          PortId port) const {
  if (!line || len < 2 || line[0] != '#') {
    return MatchResult::NoMatch;
  }
  size_t cmd_end = 1;
  while (cmd_end < len && line[cmd_end] != ',' && line[cmd_end] != '*') {
    cmd_end++;
  }
  const char* cmd = line + 1;
  const size_t clen = cmd_end - 1;
  if (isRecognizedCommand(cmd, clen)) {
    return MatchResult::Match;
  }
  // Allow unknown '#' commands to return QM err,unknown on USB or inside an active QM session
  // bound to the SAME port (prevents an active USB QM session from letting UART1 SPI glitches
  // wake QUIET_HIZ TX).
  if (port == kPortUsb || (is_active_session && session_active_ && port == active_port_)) {
    return MatchResult::Match;
  }
  return MatchResult::NoMatch;
}

void ProtoQuartermaster::clearPool() {
  if (pool_) {
    memset(pool_, 0, sizeof(QmScratchPoolLayout));
  }
}

void ProtoQuartermaster::reset() {
  radio_.abortSweepByOwner(ProtocolId::Quartermaster);
  if (arbiter_) {
    arbiter_->release(ProtocolId::Quartermaster);
  }
  pool_               = nullptr;
  active_port_        = kPortUsb;
  session_active_     = false;
  running_            = false;
  has_plan_           = false;
  memset(&plan_, 0, sizeof(plan_));
  memcpy(plan_.country, "01", 3);
  plan_.active_min_ms = 30;
  plan_.active_max_ms = 80;
  plan_.passive_ms    = 110;
  seq_                = 0;
  lines_dropped_      = 0;
  last_host_line_ms_  = 0;
  last_status_ms_     = 0;
  last_hello_ms_      = 0;
  last_sweep_tick_ms_ = 0;
  sweep_pending_      = false;
  reset_note_emitted_ = false;
}

void ProtoQuartermaster::onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) {
  active_port_ = port;
  session_active_ = true;
  const uintptr_t addr = reinterpret_cast<uintptr_t>(scratch_pool);
  const bool aligned = (addr % alignof(QmScratchPoolLayout)) == 0U;
  if (scratch_pool && aligned && pool_bytes >= sizeof(QmScratchPoolLayout)) {
    pool_ = static_cast<QmScratchPoolLayout*>(scratch_pool);
    clearPool();
  } else {
    pool_ = nullptr;
  }
}

void ProtoQuartermaster::onSessionExit() {
  stopSession();
  pool_ = nullptr;
}

void ProtoQuartermaster::stopSession() {
  radio_.abortSweepByOwner(ProtocolId::Quartermaster);
  sweep_pending_ = false;
  running_ = false;
  session_active_ = false;
  if (arbiter_) {
    arbiter_->release(ProtocolId::Quartermaster);
  }
}

uint8_t ProtoQuartermaster::computeXor(const char* data, size_t len) {
  uint8_t x = 0;
  for (size_t i = 0; i < len; ++i) {
    x ^= static_cast<uint8_t>(data[i]);
  }
  return x;
}

bool ProtoQuartermaster::verifyOptionalChecksum(const char* line,
                                                size_t len,
                                                size_t* out_body_len) {
  if (!line || len == 0) return false;
  const char* star = nullptr;
  for (size_t i = 0; i < len; ++i) {
    if (line[i] == '*') {
      star = line + i;
      break;
    }
  }
  if (!star) {
    if (out_body_len) *out_body_len = len;
    return true;
  }
  const size_t body_len = static_cast<size_t>(star - line);
  if (body_len < 1U || len != body_len + 3U) {
    return false;
  }
  const int hi = hexNibble(star[1]);
  const int lo = hexNibble(star[2]);
  if (hi < 0 || lo < 0) {
    return false;
  }
  // NMEA XOR over bytes strictly after '#' and before '*'
  const uint8_t expected = computeXor(line + 1, body_len - 1U);
  const uint8_t got = static_cast<uint8_t>((hi << 4) | lo);
  if (expected != got) {
    return false;
  }
  if (out_body_len) *out_body_len = body_len;
  return true;
}

void ProtoQuartermaster::sanitizeFreeText(const char* in, char* out, size_t out_cap) {
  if (!out || out_cap == 0) return;
  size_t w = 0;
  if (in) {
    for (size_t i = 0; in[i] != '\0' && w + 1 < out_cap; ++i) {
      const uint8_t c = static_cast<uint8_t>(in[i]);
      if (c < 0x20U || c > 0x7EU || c == ',' || c == '*') {
        out[w++] = '_';
      } else {
        out[w++] = static_cast<char>(c);
      }
    }
  }
  out[w] = '\0';
}

void ProtoQuartermaster::encodeHexLower(const uint8_t* in, size_t in_len, char* out, size_t out_cap) {
  static const char kHex[] = "0123456789abcdef";
  size_t w = 0;
  for (size_t i = 0; i < in_len && (w + 2) < out_cap; ++i) {
    out[w++] = kHex[(in[i] >> 4) & 0x0FU];
    out[w++] = kHex[in[i] & 0x0FU];
  }
  if (out_cap > 0) {
    out[w] = '\0';
  }
}

bool ProtoQuartermaster::parseHexU32(const char* s, uint32_t* out) {
  if (!s || *s == '\0' || !out) return false;
  uint32_t v = 0;
  size_t digits = 0;
  while (*s != '\0') {
    const int n = hexNibble(*s++);
    if (n < 0 || digits >= 8) return false;
    v = (v << 4) | static_cast<uint32_t>(n);
    digits++;
  }
  *out = v;
  return digits > 0;
}

bool ProtoQuartermaster::parseDecU32(const char* s, uint32_t* out) {
  return fmt::parseStrictUint(s, out);
}

bool ProtoQuartermaster::isAllowedC5LedGpio(int gpio) {
  LedConfig cfg;
  cfg.kind = LedKind::Gpio;
  cfg.gpio = (gpio >= -128 && gpio <= 127) ? static_cast<int8_t>(gpio) : static_cast<int8_t>(-1);
  cfg.active_low = false;
  return SettingsStore::isValidLedConfig(cfg);
}

bool ProtoQuartermaster::sendFramed(PortId target, const char* body_without_at_and_star) {
  // Final wire line: "@" + body + "*HH\n" <= 240 bytes
  const size_t body_len = strlen(body_without_at_and_star);
  // Reserve 1('@') + 3('*HH') + 1('\n') = 5 bytes -> max body_len = 235
  const size_t safe_len = (body_len > (kC5cMaxLineBytes - 5U)) ? (kC5cMaxLineBytes - 5U) : body_len;

  char wire[kC5cMaxLineBytes + 1];
  wire[0] = '@';
  memcpy(wire + 1, body_without_at_and_star, safe_len);
  const uint8_t x = computeXor(wire + 1, safe_len);
  snprintf(wire + 1 + safe_len, 5, "*%02X\n", static_cast<unsigned>(x));
  const size_t total_len = 1U + safe_len + 4U;

  if (!transport_.writeLinePort(target, wire, total_len)) {
    lines_dropped_++;
    return false;
  }
  return true;
}

void ProtoQuartermaster::emitHello(PortId target) {
  uint8_t mac[6];
  char node_id[13];
  sys_.getFactoryMac(mac);
  formatNodeIdLower(mac, node_id);

  // @H has 11 fields after type letter:
  // 1,node_id,fw,chip_rev,flash_mb,psram_mb,board,capabilities,country,plan_ver,state
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "H,1,%s,%s,%s,%u,%u,%s,%s,%s,%lu,%s",
           node_id,
           C5C_FW_VERSION,
           sys_.chipRevisionStr(),
           static_cast<unsigned>(C5C_FLASH_MB),
           static_cast<unsigned>(C5C_PSRAM_MB),
           C5C_QM_BOARD_NAME,
           C5C_QM_CAPABILITIES,
           plan_.country,
           static_cast<unsigned long>(has_plan_ ? plan_.version : 0UL),
           running_ ? "run" : "idle");
  sendFramed(target, body);
  last_hello_ms_ = sys_.millisNow();
}

void ProtoQuartermaster::emitAck(PortId target, const char* cmd, bool ok, const char* detail) {
  char safe_cmd[24];
  char safe_detail[80];
  sanitizeFreeText(cmd, safe_cmd, sizeof(safe_cmd));
  sanitizeFreeText(detail ? detail : "", safe_detail, sizeof(safe_detail));

  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body), "A,%lu,%s,%s,%s",
           static_cast<unsigned long>(seq_++),
           safe_cmd,
           ok ? "ok" : "err",
           safe_detail);
  sendFramed(target, body);
}

void ProtoQuartermaster::emitLog(PortId target, const char* note) {
  char safe_note[160];
  sanitizeFreeText(note, safe_note, sizeof(safe_note));
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body), "L,%lu,%s",
           static_cast<unsigned long>(seq_++),
           safe_note);
  sendFramed(target, body);
}

void ProtoQuartermaster::emitStatus(PortId target, uint32_t now_ms) {
  // @S: seq,uptime_ms,sweeps,last_sweep_ms,networks_reported,devices_reported,lines_dropped,plan_ver,free_heap,state
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "S,%lu,%lu,%lu,%lu,%lu,0,%lu,%lu,%lu,%s",
           static_cast<unsigned long>(seq_++),
           static_cast<unsigned long>(now_ms),
           static_cast<unsigned long>(radio_.totalSweeps()),
           static_cast<unsigned long>(radio_.lastSweepMs()),
           static_cast<unsigned long>(radio_.networksAddedTotal()),
           static_cast<unsigned long>(lines_dropped_),
           static_cast<unsigned long>(has_plan_ ? plan_.version : 0UL),
           static_cast<unsigned long>(sys_.freeHeapBytes()),
           running_ ? "run" : "idle");
  sendFramed(target, body);
  last_status_ms_ = now_ms;
}

void ProtoQuartermaster::emitSightingIfDue(PortId target,
                                           size_t slot_idx,
                                           const ApRecord& ap,
                                           uint32_t now_ms) {
  if (slot_idx >= kC5cApTableCapacity) return;

  bool should_report = false;
  bool same_gen = false;
  if (pool_) {
    const QmSlotState& st = pool_->slots[slot_idx];
    same_gen = (st.reported_once != 0U) &&
               (ap.generation != 0U) &&
               (st.generation == ap.generation);
    if (!same_gen) {
      should_report = true;
    } else if (ap.rssi > st.reported_strongest_rssi) {
      should_report = true;
    } else if (ap.rssi < st.reported_weakest_rssi && ap.rssi >= kC5cQmWeakFloorDbm) {
      should_report = true;
    } else if ((now_ms - st.last_reported_ms) >= kC5cQmReReportMs) {
      should_report = true;
    }
  } else {
    // Safe fallback if invoked without an attached SessionScratchPool
    should_report = true;
  }

  if (!should_report) return;

  char bssid[18];
  formatMacUpper(ap.bssid, bssid);
  char ssid_hex[65];
  encodeHexLower(ap.ssid, ap.ssid_len, ssid_hex, sizeof(ssid_hex));

  const uint32_t age_delta = now_ms - ap.last_seen_ms;
  const uint32_t age_ms = (age_delta < 0x80000000UL) ? age_delta : 0UL;
  const uint16_t freq = channelToFrequencyMhz(ap.channel);

  // @W: seq,age_ms,BSSID,RSSI,channel,freq_mhz,auth,pairwise,group,flags_hex,ssid_hex
  char body[kC5cMaxLineBytes];
  snprintf(body, sizeof(body),
           "W,%lu,%lu,%s,%d,%u,%u,%u,%u,%u,%x,%s",
           static_cast<unsigned long>(seq_++),
           static_cast<unsigned long>(age_ms),
           bssid,
           static_cast<int>(ap.rssi),
           static_cast<unsigned>(ap.channel),
           static_cast<unsigned>(freq),
           static_cast<unsigned>(ap.auth),
           static_cast<unsigned>(ap.pairwise_cipher),
           static_cast<unsigned>(ap.group_cipher),
           static_cast<unsigned>(ap.flags),
           ssid_hex);
  if (sendFramed(target, body) && pool_) {
    QmSlotState& st = pool_->slots[slot_idx];
    if (!same_gen) {
      st.generation = ap.generation;
      st.reported_once = 1U;
      st.reported_strongest_rssi = ap.rssi;
      st.reported_weakest_rssi = ap.rssi;
    } else {
      if (ap.rssi > st.reported_strongest_rssi) st.reported_strongest_rssi = ap.rssi;
      if (ap.rssi < st.reported_weakest_rssi) st.reported_weakest_rssi = ap.rssi;
    }
    st.last_reported_ms = now_ms;
  }
}

void ProtoQuartermaster::handlePlan(PortId target, const char* args) {
  // #PLAN,version,country,bm2_hex,bm5_hex,active_min,active_max,passive,ble
  const char* fields[8] = {nullptr};
  char copy[kC5cMaxLineBytes];
  const size_t alen = args ? strlen(args) : 0;
  if (alen == 0 || alen >= sizeof(copy)) {
    emitAck(target, "PLAN", false, "args");
    return;
  }
  memcpy(copy, args, alen + 1);

  int count = 0;
  char* p = copy;
  while (count < 8) {
    fields[count++] = p;
    char* comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
    if (count == 8) {
      emitAck(target, "PLAN", false, "args");
      return;
    }
  }
  if (count != 8) {
    emitAck(target, "PLAN", false, "args");
    return;
  }

  uint32_t ver = 0;
  if (!parseDecU32(fields[0], &ver) || ver < 1U) {
    emitAck(target, "PLAN", false, "version");
    return;
  }

  const CountryRule* rule = findCountryRule(fields[1]);
  if (!rule) {
    emitAck(target, "PLAN", false, "country");
    return;
  }

  uint32_t bm2_raw = 0;
  uint32_t bm5_raw = 0;
  if (!parseHexU32(fields[2], &bm2_raw) || !parseHexU32(fields[3], &bm5_raw) ||
      bm2_raw > 0xFFFFU || (bm2_raw & 0x8000U) != 0U || (bm5_raw & 0xE0000000UL) != 0UL) {
    emitAck(target, "PLAN", false, "bitmap");
    return;
  }
  ChannelBitmap bm;
  bm.ghz_2_channels = static_cast<uint16_t>(bm2_raw);
  bm.ghz_5_channels = bm5_raw;

  ChannelBitmap act_bm, pas_bm;
  RadioCore::splitActivePassive(bm, *rule, act_bm, pas_bm);
  if (!RadioCore::bitmapHasAnyChannel(act_bm) && !RadioCore::bitmapHasAnyChannel(pas_bm)) {
    emitAck(target, "PLAN", false, "bitmap");
    return;
  }

  uint32_t act_min = 0, act_max = 0, pas_ms = 0, ble = 0;
  if (!parseDecU32(fields[4], &act_min) ||
      !parseDecU32(fields[5], &act_max) ||
      !parseDecU32(fields[6], &pas_ms) ||
      act_min > 1500U || act_max < 1U || act_max > 1500U || act_max < act_min ||
      pas_ms < 1U || pas_ms > 1500U) {
    emitAck(target, "PLAN", false, "time");
    return;
  }

  if (!parseDecU32(fields[7], &ble) || (ble != 0U && ble != 1U)) {
    emitAck(target, "PLAN", false, "ble");
    return;
  }

  plan_.version       = ver;
  memcpy(plan_.country, rule->cc, 3);
  plan_.bitmap        = bm;
  plan_.active_min_ms = static_cast<uint16_t>(act_min);
  plan_.active_max_ms = static_cast<uint16_t>(act_max);
  plan_.passive_ms    = static_cast<uint16_t>(pas_ms);
  plan_.ble_requested = (ble == 1U);
  has_plan_           = true;

  radio_.setCountry(plan_.country);
  radio_.clearApTable();
  clearPool();

  char ver_buf[16];
  snprintf(ver_buf, sizeof(ver_buf), "%lu", static_cast<unsigned long>(ver));
  emitAck(target, "PLAN", true, ver_buf);
  if (plan_.ble_requested) {
    emitLog(target, "ble disabled: no psram");
  }
}

void ProtoQuartermaster::handleIdent(PortId target, const char* args) {
  uint32_t sec = 5;
  if (args && *args != '\0') {
    if (!parseDecU32(args, &sec) || sec < 1U || sec > 60U) {
      emitAck(target, "IDENT", false, "seconds");
      return;
    }
  }
  sys_.setLedIdent(static_cast<uint16_t>(sec));
  char buf[16];
  snprintf(buf, sizeof(buf), "%lu", static_cast<unsigned long>(sec));
  emitAck(target, "IDENT", true, buf);
}

void ProtoQuartermaster::handleLed(PortId target, const char* args) {
  if (!args || *args == '\0') {
    emitAck(target, "LED", false, "args");
    return;
  }
  char copy[64];
  const size_t alen = strlen(args);
  if (alen >= sizeof(copy)) {
    emitAck(target, "LED", false, "args");
    return;
  }
  memcpy(copy, args, alen + 1);

  char* parts[4] = {nullptr};
  int count = 0;
  char* p = copy;
  while (count < 4) {
    parts[count++] = p;
    char* comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }

  LedConfig cfg;
  cfg.kind = LedKind::None;
  cfg.gpio = -1;
  cfg.active_low = false;

  if (fmt::strEqZ(parts[0], "none")) {
    if (count != 1) {
      emitAck(target, "LED", false, "args");
      return;
    }
  } else if (fmt::strEqZ(parts[0], "gpio") || fmt::strEqZ(parts[0], "ws2812")) {
    if (count < 2 || count > 3) {
      emitAck(target, "LED", false, "args");
      return;
    }
    uint32_t pin = 0;
    if (!parseDecU32(parts[1], &pin) || !isAllowedC5LedGpio(static_cast<int>(pin))) {
      emitAck(target, "LED", false, "gpio");
      return;
    }
    bool act_low = false;
    if (count == 3) {
      if (fmt::strEqZ(parts[2], "1")) act_low = true;
      else if (fmt::strEqZ(parts[2], "0")) act_low = false;
      else {
        emitAck(target, "LED", false, "active_low");
        return;
      }
    }
    cfg.kind = fmt::strEqZ(parts[0], "gpio") ? LedKind::Gpio : LedKind::Ws2812;
    cfg.gpio = static_cast<int8_t>(pin);
    cfg.active_low = (cfg.kind == LedKind::Gpio) ? act_low : false;
  } else {
    emitAck(target, "LED", false, "kind");
    return;
  }

  if (!SettingsStore::isValidLedConfig(cfg)) {
    emitAck(target, "LED", false, "gpio");
    return;
  }

  if (settings_) {
    const C5cSettings prev_settings = settings_->data();
    const bool prev_dirty = settings_->isDirty();
    C5cSettings next = prev_settings;
    SettingsStore::setLedConfig(next, cfg);

    if (settings_->hasHal()) {
      // Persist cfg_v2 first so hardware GPIO & legacy NVS are never mutated if v2 storage fails.
      if (!settings_->apply(next, true)) {
        settings_->rollbackInMemory(prev_settings, prev_dirty);
        emitAck(target, "LED", false, "storage");
        return;
      }
      if (!sys_.saveLedConfig(cfg)) {
        if (!settings_->apply(prev_settings, true)) {
          settings_->rollbackInMemory(prev_settings, prev_dirty);
        }
        emitAck(target, "LED", false, "storage");
        return;
      }
    } else {
      if (!sys_.saveLedConfig(cfg)) {
        emitAck(target, "LED", false, "storage");
        return;
      }
      if (!settings_->apply(next, false)) {
        settings_->rollbackInMemory(prev_settings, prev_dirty);
        emitAck(target, "LED", false, "storage");
        return;
      }
    }
  } else if (!sys_.saveLedConfig(cfg)) {
    emitAck(target, "LED", false, "storage");
    return;
  }
  emitAck(target, "LED", true, "");
}

void ProtoQuartermaster::handleLine(const LineContext& ctx, DispatchEffect& effect) {
  (void)effect;
  if (!ctx.line || ctx.len < 2 || ctx.line[0] != '#') {
    return;
  }

  active_port_ = ctx.port;
  session_active_ = true;
  const uint32_t now = (ctx.now_ms != 0U) ? ctx.now_ms : sys_.millisNow();
  last_host_line_ms_ = now;

  if (!reset_note_emitted_) {
    reset_note_emitted_ = true;
    const char* rnote = sys_.resetReasonNote();
    if (rnote && *rnote != '\0') {
      emitLog(ctx.port, rnote);
    }
  }

  // Extract command token early so checksum error can still quote <command>
  size_t cmd_end = 1;
  while (cmd_end < ctx.len && ctx.line[cmd_end] != ',' && ctx.line[cmd_end] != '*') {
    cmd_end++;
  }
  char cmd[24];
  const size_t clen = ((cmd_end - 1U) < (sizeof(cmd) - 1U)) ? (cmd_end - 1U) : (sizeof(cmd) - 1U);
  memcpy(cmd, ctx.line + 1, clen);
  cmd[clen] = '\0';

  size_t body_len = 0;
  if (!verifyOptionalChecksum(ctx.line, ctx.len, &body_len)) {
    emitAck(ctx.port, cmd, false, "checksum");
    return;
  }

  char body[kC5cMaxLineBytes];
  if (body_len >= sizeof(body)) {
    emitAck(ctx.port, cmd, false, "args");
    return;
  }
  memcpy(body, ctx.line, body_len);
  body[body_len] = '\0';

  const char* args = nullptr;
  if (cmd_end < body_len && body[cmd_end] == ',') {
    args = body + cmd_end + 1;
  }

  if (fmt::strEqZ(cmd, "HELLO")) {
    emitAck(ctx.port, "HELLO", true, "");
    emitHello(ctx.port);
  } else if (fmt::strEqZ(cmd, "PLAN")) {
    // Stop any in-flight scan (including a preempted background Evil slice) before applying new country mask
    if (radio_.isSweepInProgress()) {
      radio_.abortSweep();
    }
    sweep_pending_ = false;
    handlePlan(ctx.port, args);
  } else if (fmt::strEqZ(cmd, "START")) {
    if (arbiter_ && !arbiter_->acquire(ProtocolId::Quartermaster, RadioPriority::ForegroundSession)) {
      running_ = false;
      emitAck(ctx.port, "START", false, "busy");
      return;
    }
    radio_.abortSweep();
    sweep_pending_ = false;
    if (!has_plan_) {
      radio_.setCountry(plan_.country);
      plan_.bitmap = RadioCore::bitmapForBand(BandMode::All, radio_.currentCountry());
      plan_.active_min_ms = 30;
      plan_.active_max_ms = 80;
      plan_.passive_ms    = 110;
    }
    radio_.clearApTable();
    clearPool();
    running_ = true;
    last_status_ms_ = now;
    last_sweep_tick_ms_ = 0;
    emitAck(ctx.port, "START", true, "");
  } else if (fmt::strEqZ(cmd, "STOP")) {
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    running_ = false;
    if (arbiter_) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitAck(ctx.port, "STOP", true, "");
  } else if (fmt::strEqZ(cmd, "IDENT")) {
    handleIdent(ctx.port, args);
  } else if (fmt::strEqZ(cmd, "LED")) {
    handleLed(ctx.port, args);
  } else if (fmt::strEqZ(cmd, "BOOTLOADER")) {
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    running_ = false;
    if (arbiter_) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitAck(ctx.port, "BOOTLOADER", true, "");
    if (ctx.port == kPortUart1) transport_.uartTxFlush();
    sys_.requestBootloader();
  } else if (fmt::strEqZ(cmd, "REBOOT")) {
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    running_ = false;
    if (arbiter_) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitAck(ctx.port, "REBOOT", true, "");
    if (ctx.port == kPortUart1) transport_.uartTxFlush();
    sys_.requestReboot();
  } else if (fmt::strEqZ(cmd, "HUB") || fmt::strEqZ(cmd, "USB") || fmt::strEqZ(cmd, "AIR") ||
             fmt::strEqZ(cmd, "UNPAIR") || fmt::strEqZ(cmd, "PAIR") || fmt::strEqZ(cmd, "ADMIT") ||
             fmt::strEqZ(cmd, "FORGET") || fmt::strEqZ(cmd, "TO")) {
    emitAck(ctx.port, cmd, false, "unsupported");
  } else {
    emitAck(ctx.port, cmd, false, "unknown");
  }
}

void ProtoQuartermaster::processSweepCompletion(const SweepStats& st, uint32_t now_ms) {
  if (st.had_error) {
    emitLog(active_port_, "scan failed");
  }
  for (uint16_t k = 0; k < st.updated_count; ++k) {
    const uint16_t slot_idx = st.updated_indices[k];
    const ApRecord& ap = radio_.slot(slot_idx);
    if (ap.used) {
      emitSightingIfDue(active_port_, slot_idx, ap, now_ms);
    }
  }
  if (active_port_ == kPortUart1 && transport_.isUartTxAttached()) {
    transport_.uartTxFlush();
  }
}

void ProtoQuartermaster::onTick(uint32_t now_ms) {
  if (!session_active_) return;

  // 30s host silence timeout while running (PROTOCOL.md line 54)
  if (running_ && (now_ms - last_host_line_ms_) >= kC5cQmHostTimeoutMs) {
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    running_ = false;
    if (arbiter_) {
      arbiter_->release(ProtocolId::Quartermaster);
    }
    emitLog(active_port_, "host timeout: stopped");
    return;
  }

  // Do not emit periodic idle @H onto a detached QUIET_HIZ UART1 port
  if (active_port_ == kPortUart1 && !transport_.isUartTxAttached()) {
    if (sweep_pending_) {
      radio_.abortSweepByOwner(ProtocolId::Quartermaster);
      sweep_pending_ = false;
    }
    return;
  }

  // Periodic @H heartbeat (every 10s while idle, every 30s while running)
  const uint32_t hello_interval = running_ ? kC5cQmHelloRunMs : kC5cQmHelloIdleMs;
  if ((now_ms - last_hello_ms_) >= hello_interval) {
    emitHello(active_port_);
  }

  if (!running_) return;

  if (arbiter_ && arbiter_->currentOwner() != ProtocolId::Quartermaster) {
    radio_.abortSweepByOwner(ProtocolId::Quartermaster);
    sweep_pending_ = false;
    running_ = false;
    return;
  }

  // Non-blocking sweep cycle driver + due @W emission
  uint32_t status_now = now_ms;
  if (sweep_pending_) {
    SweepStats st;
    if (radio_.consumeSweepResult(ProtocolId::Quartermaster, &st)) {
      sweep_pending_ = false;
      status_now = sys_.millisNow();
      last_sweep_tick_ms_ = status_now;
      processSweepCompletion(st, status_now);
    } else if (!radio_.isSweepOwnedBy(ProtocolId::Quartermaster)) {
      sweep_pending_ = false;
    }
  } else if (last_sweep_tick_ms_ == 0U || (now_ms - last_sweep_tick_ms_) >= 50U) {
    last_sweep_tick_ms_ = now_ms;
    sweep_pending_ = true;
    radio_.startSweepAsync(ProtocolId::Quartermaster,
                           plan_.bitmap,
                           plan_.active_min_ms,
                           plan_.active_max_ms,
                           plan_.passive_ms,
                           true,
                           active_port_);
    SweepStats st;
    if (radio_.consumeSweepResult(ProtocolId::Quartermaster, &st)) {
      sweep_pending_ = false;
      status_now = sys_.millisNow();
      processSweepCompletion(st, status_now);
    }
  }

  // @S every 2s while running (even while async sweep is in progress)
  if ((status_now - last_status_ms_) >= kC5cQmStatusIntervalMs) {
    emitStatus(active_port_, status_now);
  }
}

}  // namespace c5c
#endif  // C5C_ENABLE_PROTO_QM
