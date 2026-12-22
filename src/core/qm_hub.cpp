#include "qm_hub.h"

#include <stdio.h>
#include <string.h>

namespace c5c {
namespace {
constexpr uint8_t kBroadcast[6] = {255, 255, 255, 255, 255, 255};
constexpr size_t kSavedBytes = 4U + 1U + 16U + 1U + kQmHubPeers * 6U;
constexpr uint32_t kJoinLife = 30000U, kForgetLife = 60000U;

uint32_t read32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
         (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
}
void write32(uint8_t* p, uint32_t n) {
  for (unsigned i = 0; i < 4U; ++i) p[i] = static_cast<uint8_t>(n >> (i * 8U));
}
bool before(uint32_t now, uint32_t end) { return static_cast<int32_t>(end - now) > 0; }
uint32_t elapsed(uint32_t now, uint32_t then) { return before(now, then) ? 0U : (now - then); }
uint32_t saturatingAdd(uint32_t a, uint32_t b) { return UINT32_MAX - a < b ? UINT32_MAX : a + b; }
void secureZero(void* ptr, size_t len) {
  volatile uint8_t* p = static_cast<volatile uint8_t*>(ptr);
  while (len--) *p++ = 0U;
}
struct ScopedZero {
  void* ptr;
  size_t len;
  ~ScopedZero() { secureZero(ptr, len); }
};
bool nonzero(const uint8_t* bytes, size_t count) {
  uint8_t combined = 0U;
  for (size_t i = 0; i < count; ++i) combined |= bytes[i];
  return combined != 0U;
}
bool validMac(const uint8_t* mac) { return (mac[0] & 1U) == 0U && nonzero(mac, 6U); }
int hexDigit(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}
bool hexBytes(const char* text, size_t count, uint8_t* out) {
  if (!text || strlen(text) != count * 2U) return false;
  for (size_t i = 0; i < count; ++i) {
    const int hi = hexDigit(text[i * 2U]), lo = hexDigit(text[i * 2U + 1U]);
    if (hi < 0 || lo < 0) return false;
    out[i] = static_cast<uint8_t>((hi << 4) | lo);
  }
  return true;
}
void macText(const uint8_t* mac, char out[13]) {
  static const char hex[] = "0123456789abcdef";
  for (size_t i = 0; i < 6U; ++i) { out[2U * i] = hex[mac[i] >> 4U]; out[2U * i + 1U] = hex[mac[i] & 15U]; }
  out[12] = '\0';
}
bool decimal(const char* text, uint32_t maximum, uint32_t& value) {
  if (!text || !*text) return false;
  value = 0U;
  size_t count = 0U;
  for (; *text; ++text) {
    if (++count > 10U || *text < '0' || *text > '9') return false;
    const unsigned digit = static_cast<unsigned>(*text - '0');
    if (value > maximum / 10U || (value == maximum / 10U && digit > maximum % 10U)) return false;
    value = value * 10U + digit;
  }
  return true;
}
bool clean(const char* text, size_t maximum) {
  if (!text) return false;
  for (size_t i = 0; ; ++i) {
    const unsigned char ch = static_cast<unsigned char>(text[i]);
    if (!ch) return i <= maximum;
    if (i >= maximum || ch < 32U || ch > 126U || ch == '*' || ch == '#') return false;
  }
}
void result(QmHubResult& out, bool ok, const char* detail) {
  out.ok = ok;
  snprintf(out.detail, sizeof(out.detail), "%s", detail ? detail : "");
}
bool same(const uint8_t* a, const uint8_t* b) { return memcmp(a, b, 6U) == 0; }
bool split(char* text, char** fields, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    fields[i] = text;
    char* comma = strchr(text, ',');
    if (i == count - 1U) return comma == nullptr;
    if (!comma) return false;
    *comma = '\0'; text = comma + 1;
  }
  return false;
}
bool hubArguments(const char* args, uint8_t& channel, uint8_t key[16], QmHubResult& out) {
  char buffer[48] = {}; char* parts[2]; uint32_t value = 6U;
  ScopedZero wipe_buf{buffer, sizeof(buffer)};
  result(out, false, "args");
  if (!clean(args, sizeof(buffer) - 1U)) return false;
  strcpy(buffer, args);
  if (!split(buffer, parts, 2U)) return false;
  if ((*parts[0] && !decimal(parts[0], 11U, value)) || value < 1U || value > 11U) {
    result(out, false, "channel"); return false;
  }
  if (!hexBytes(parts[1], 16U, key) || !nonzero(key, 16U)) {
    secureZero(key, 16U);
    result(out, false, "key"); return false;
  }
  channel = static_cast<uint8_t>(value); result(out, true, ""); return true;
}
// Rewrite only the age field of W/B. All other records, especially Q/O/T, remain
// opaque. The source timestamp is in the sender's own wrapping clock.
bool agedLine(const char* input, uint32_t wait, char* output, size_t capacity) {
  if (input[0] != '@' || input[2] != ',') return false;
  if (input[1] != 'W' && input[1] != 'B') {
    const size_t size = strlen(input);
    if (size >= capacity) return false;
    memcpy(output, input, size + 1U); return true;
  }
  const char* age = strchr(input + 3, ',');
  if (!age) return false;
  ++age;
  const char* end = strchr(age, ',');
  if (!end || end - age > 10 || end == age) return false;
  char number[11]; memcpy(number, age, static_cast<size_t>(end - age)); number[end - age] = '\0';
  uint32_t value;
  if (!decimal(number, UINT32_MAX, value)) return false;
  const int size = snprintf(output, capacity, "%.*s%lu%s", static_cast<int>(age - input), input,
                            static_cast<unsigned long>(saturatingAdd(value, wait)), end);
  return size >= 0 && static_cast<size_t>(size) < capacity;
}
bool permittedLine(const char* line) {
  return strlen(line) >= 3U && line[0] == '@' && line[2] == ',' &&
         strchr("IHWBSALQOT", line[1]) != nullptr && clean(line, kQmHubInnerBytes);
}
}  // namespace

QmHub::QmHub(IQmHubHal& hal, IQmHubOutput& output)
    : hal_(hal), output_(output), hub_(false), running_(false), pairing_(false),
      report_pending_(false), loaded_(false), storage_valid_(true), stopping_(false), report_started_(false), channel_(6U), key_{}, country_{'0','1','\0'},
      host_at_(0U), pairing_until_(0U), report_at_(0U), boot_(0U), relayed_(0U), dropped_(0U),
      peers_{}, joins_{}, relay_{}, relay_head_(0U), relay_count_(0U), report_cursor_(0U), rx_{} {}
QmHub::~QmHub() { reset(); }
bool QmHub::validateHubArguments(const char* args, QmHubResult& out) {
  uint8_t channel = 0U, key[16] = {};
  ScopedZero wipe_key{key, sizeof(key)};
  return hubArguments(args, channel, key, out);
}
void QmHub::setCountry(const char cc[3]) {
  if (cc && ((cc[0] >= 'A' && cc[0] <= 'Z' && cc[1] >= 'A' && cc[1] <= 'Z') ||
             (cc[0] == '0' && cc[1] == '1')) && cc[2] == '\0') memcpy(country_, cc, 3U);
}
void QmHub::reset() {
  if (hub_) hal_.end();
  hub_ = running_ = pairing_ = report_pending_ = stopping_ = report_started_ = false;
  relay_head_ = relay_count_ = report_cursor_ = 0U;
  memset(joins_, 0, sizeof(joins_));
  memset(peers_, 0, sizeof(peers_));
  secureZero(key_, sizeof(key_));
  loaded_ = false;
}
void QmHub::noteHost(uint32_t now) { host_at_ = now; }
void QmHub::requestReport() { if (hub_) report_pending_ = true; }
size_t QmHub::peerCount() const {
  size_t count = 0U;
  for (const Peer& item : peers_) if (item.used && !item.forgotten) ++count;
  return count;
}
QmHub::Peer* QmHub::peer(const uint8_t mac[6]) {
  for (Peer& item : peers_) if (item.used && same(item.mac, mac)) return &item;
  return nullptr;
}
const QmHub::Peer* QmHub::peer(const uint8_t mac[6]) const {
  for (const Peer& item : peers_) if (item.used && same(item.mac, mac)) return &item;
  return nullptr;
}
QmHub::Join* QmHub::join(const uint8_t mac[6]) {
  for (Join& item : joins_) if (item.used && same(item.mac, mac)) return &item;
  return nullptr;
}
size_t QmHub::commandsQueued(const uint8_t mac[6]) const {
  const Peer* item = peer(mac); return item && !item->forgotten ? item->command_count : 0U;
}
bool QmHub::loadSaved() {
  if (loaded_) return storage_valid_;
  loaded_ = true;
  storage_valid_ = false;
  memset(peers_, 0, sizeof(peers_)); secureZero(key_, sizeof(key_));
  uint8_t blob[kSavedBytes] = {};
  ScopedZero wipe_blob{blob, sizeof(blob)};
  const size_t size = hal_.load(blob, sizeof(blob));
  if (size == 0U) { storage_valid_ = true; return true; }
  if (size != sizeof(blob) || memcmp(blob, "QMH1", 4U) != 0 ||
      blob[4] < 1U || blob[4] > 11U || !nonzero(blob + 5, 16U) || blob[21] > kQmHubPeers) return false;
  for (size_t i = 0; i < blob[21]; ++i) {
    const uint8_t* mac = blob + 22U + i * 6U;
    if (!validMac(mac)) return false;
    for (size_t j = 0; j < i; ++j) if (same(mac, blob + 22U + j * 6U)) return false;
  }
  channel_ = blob[4]; memcpy(key_, blob + 5U, 16U);
  memset(peers_, 0, sizeof(peers_));
  for (size_t i = 0; i < blob[21]; ++i) { peers_[i].used = true; memcpy(peers_[i].mac, blob + 22U + i * 6U, 6U); }
  storage_valid_ = true; return true;
}
bool QmHub::saveSaved(uint8_t channel, const uint8_t key[16], const Peer* peers) {
  uint8_t blob[kSavedBytes] = {};
  ScopedZero wipe_blob{blob, sizeof(blob)};
  memcpy(blob, "QMH1", 4U); blob[4] = channel; memcpy(blob + 5U, key, 16U);
  for (size_t i = 0U; i < kQmHubPeers; ++i) if (peers[i].used && !peers[i].forgotten) {
    memcpy(blob + 22U + static_cast<size_t>(blob[21]) * 6U, peers[i].mac, 6U); ++blob[21];
  }
  return hal_.save(blob, sizeof(blob));
}
bool QmHub::startHub(uint8_t channel, const uint8_t key[16], uint32_t now, const char*& failure) {
  if (!loadSaved()) { failure = "storage"; return false; }
  if (hub_ && !stopping_ && channel_ == channel && memcmp(key_, key, 16U) == 0) { report_pending_ = true; return true; }
  const bool retain = memcmp(key_, key, 16U) == 0;
  if (retain && peerCount() > hal_.peerCapacity()) { failure = "full"; return false; }
  if (hub_) {
    stopping_ = true; running_ = pairing_ = false; hal_.end();
    if (!hal_.cleanupComplete()) { failure = "busy"; return false; }
  }
  stopping_ = false;
  hub_ = running_ = pairing_ = false;
  relay_count_ = relay_head_ = 0U; memset(joins_, 0, sizeof(joins_));
  if (!retain) memset(peers_, 0, sizeof(peers_));
  for (Peer& item : peers_) {
    const bool keep = item.used && !item.forgotten;
    uint8_t mac[6]; memcpy(mac, item.mac, sizeof(mac)); memset(&item, 0, sizeof(item));
    if (keep) { item.used = true; memcpy(item.mac, mac, sizeof(mac)); }
  }
  if (!hal_.begin(channel, key)) { failure = "radio"; loaded_ = false; return false; }
  if (boot_ == 0U && (!hal_.randomBytes(reinterpret_cast<uint8_t*>(&boot_), sizeof(boot_)) || boot_ == 0U)) {
    hal_.end(); failure = "radio"; loaded_ = false; return false;
  }
  for (const Peer& item : peers_) if (item.used && !hal_.addPeer(item.mac, key)) {
    hal_.end(); failure = "radio"; loaded_ = false; return false;
  }
  if (!saveSaved(channel, key, peers_)) { hal_.end(); failure = "storage"; loaded_ = false; return false; }
  channel_ = channel; memcpy(key_, key, 16U); hub_ = true; host_at_ = now;
  report_at_ = now; report_pending_ = true; report_started_ = false; report_cursor_ = 0U; relayed_ = dropped_ = 0U;
  return true;
}
bool QmHub::pairingOpen(uint32_t now) const { return hub_ && pairing_ && before(now, pairing_until_); }

void QmHub::receiveJoin(const QmHubRx& packet, uint32_t now) {
  if (!pairingOpen(now) || packet.length != 84U || packet.data[19] != 4U || !validMac(packet.source) ||
      elapsed(now, packet.received_ms) > kJoinLife) return;
  Join* item = join(packet.source);
  if (!item) for (Join& value : joins_) if (!value.used || (!value.conflict && elapsed(now, value.last_seen) > kJoinLife)) {
    item = &value; memset(item, 0, sizeof(*item)); item->used = true;
    memcpy(item->mac, packet.source, 6U); memcpy(item->public_key, packet.data + 19U, 65U); break;
  }
  if (!item) return;
  if (memcmp(item->public_key, packet.data + 19U, 65U) != 0) item->conflict = true;
  item->last_seen = packet.received_ms; item->rssi = packet.rssi;
  if (item->conflict) return;
  for (size_t i = 0; i < 8U; ++i) {
    const uint8_t fw = packet.data[3U + i], board = packet.data[11U + i];
    item->firmware[i] = (fw >= 32U && fw <= 126U && fw != ',' && fw != '*' && fw != '#')
                            ? static_cast<char>(fw)
                            : (fw == 0U ? '\0' : '_');
    item->board[i] = (board >= 32U && board <= 126U && board != ',' && board != '*' && board != '#')
                         ? static_cast<char>(board)
                         : (board == 0U ? '\0' : '_');
  }
  item->firmware[8] = item->board[8] = '\0';
  const uint32_t remaining = (pairing_until_ - now + 999U) / 1000U;
  uint8_t reply[12] = {'Q', 1U, 2U}; memcpy(reply + 3U, packet.source, 6U); reply[9] = channel_;
  reply[10] = static_cast<uint8_t>(remaining); reply[11] = static_cast<uint8_t>(remaining >> 8U);
  hal_.send(kBroadcast, reply, sizeof(reply), false);
  if (!item->reported || elapsed(now, item->last_report) >= 5000U) {
    char id[13], fields[64]; macText(item->mac, id);
    snprintf(fields, sizeof(fields), "%s,%d,%s,%s", id, item->rssi, item->firmware, item->board);
    if (output_.emitHubRecord('J', fields, true)) { item->last_report = now; item->reported = true; }
  }
}

bool QmHub::admit(const uint8_t mac[6], uint32_t now, const char*& failure) {
  Join* pending = join(mac);
  if (!pairingOpen(now) || !pending || pending->conflict || elapsed(now, pending->last_seen) > kJoinLife) {
    failure = "node"; return false;
  }
  Peer* item = peer(mac);
  if (item && item->forgotten) { failure = "node"; return false; }
  bool added = false;
  if (!item) {
    size_t installed = 0U;
    for (const Peer& value : peers_) if (value.used) ++installed;
    if (installed >= hal_.peerCapacity()) { failure = "full"; return false; }
    for (Peer& value : peers_) if (!value.used) { item = &value; break; }
    if (!item) { failure = "full"; return false; }
    added = true;
  }
  uint8_t packet[99] = {'Q', 1U, 3U}; memcpy(packet + 3U, mac, 6U); packet[9] = channel_;
  if (!hal_.makeAdmission(mac, pending->public_key, key_, packet + 10U, packet + 75U, packet + 91U) ||
      !hal_.addPeer(mac, key_)) { failure = "radio"; return false; }
  if (added) { memset(item, 0, sizeof(*item)); item->used = item->newly_admitted = true; memcpy(item->mac, mac, 6U); }
  if (!saveSaved(channel_, key_, peers_)) {
    if (added) { hal_.removePeer(mac); memset(item, 0, sizeof(*item)); }
    failure = "storage"; return false;
  }
  if (!hal_.send(kBroadcast, packet, sizeof(packet), false)) {
    if (added) {
      hal_.removePeer(mac);
      memset(item, 0, sizeof(*item));
      if (!saveSaved(channel_, key_, peers_)) loaded_ = false;
    }
    failure = "radio";
    return false;
  }
  if (pairing_until_ - now < 30000U) pairing_until_ = now + 30000U;
  report_pending_ = true;
  return true;
}
bool QmHub::forget(const uint8_t mac[6], uint32_t now, const char*& failure) {
  Peer* item = peer(mac);
  if (!item || item->forgotten) { failure = "node"; return false; }
  item->forgotten = true;
  if (!saveSaved(channel_, key_, peers_)) { item->forgotten = false; failure = "storage"; return false; }
  item->forget_until = now + kForgetLife; item->command_count = 0U;
  report_pending_ = true; return true;
}

bool QmHub::forward(const char* args, const char*& failure, uint8_t target[6]) {
  if (!args || strlen(args) < 14U || args[12] != ',') { failure = "args"; return false; }
  char id[13]; memcpy(id, args, 12U); id[12] = '\0';
  if (!hexBytes(id, 6U, target) || !validMac(target)) { failure = "node"; return false; }
  Peer* item = peer(target);
  if (!item || item->forgotten) { failure = "node"; return false; }
  const char* body = args + 13U;
  const char* comma = strchr(body, ','); const size_t size = comma ? static_cast<size_t>(comma - body) : strlen(body);
  if (size == 0U || size > 9U || !clean(body, kQmHubCommandBytes - 2U)) { failure = "args"; return false; }
  char name[10]; memcpy(name, body, size); name[size] = '\0';
  if (strcmp(name, "HELLO") && strcmp(name, "PLAN") && strcmp(name, "IDENT") &&
      strcmp(name, "LED") && strcmp(name, "REBOOT") && strcmp(name, "COORD") &&
      strcmp(name, "CLOCK")) { failure = "command"; return false; }
  if (item->command_count == 4U) { failure = "busy"; return false; }
  Command& value = item->commands[item->command_count++];
  value.id = item->command_ids_valid ? item->next_command++ : 0U;
  value.length = static_cast<uint8_t>(strlen(body) + 1U);
  value.text[0] = '#'; memcpy(value.text + 1U, body, strlen(body) + 1U);
  return true;
}

void QmHub::answer(Peer& item, uint32_t session, uint32_t frame, uint8_t flags, bool poll) {
  uint8_t bytes[3U + 9U + 1U + 4U * (2U + kQmHubCommandBytes)] = {'Q', 1U, 5U};
  write32(bytes + 3U, session); write32(bytes + 7U, frame);
  bytes[11] = static_cast<uint8_t>((running_ && !item.forgotten ? 1U : 0U) |
                                  (item.forgotten ? 2U : 0U) | (poll ? 4U : 0U) | flags);
  // No relay bit: native leaves consequently do not offer multihop service.
  bytes[12] = item.forgotten || !item.command_ids_valid ? 0U : item.command_count;
  size_t offset = 13U;
  for (size_t i = 0; i < bytes[12]; ++i) {
    const Command& command = item.commands[i];
    bytes[offset++] = command.id; bytes[offset++] = command.length;
    memcpy(bytes + offset, command.text, command.length); offset += command.length;
  }
  hal_.send(item.mac, bytes, offset, true);
}

void QmHub::receiveData(const QmHubRx& packet, uint32_t now) {
  Peer* item = peer(packet.source);
  if (!item || packet.length < 18U || packet.length > kQmHubPacketBytes || (packet.data[16] & 0xf0U) ||
      elapsed(now, packet.received_ms) > 0x7fffffffU) return;
  const uint32_t session = read32(packet.data + 3U), frame = read32(packet.data + 7U), clock = read32(packet.data + 11U);
  const uint8_t flags = packet.data[16], count = packet.data[17];
  const bool poll = (flags & 2U) != 0U;
  if (poll && count != 0U) return;
  if (item->forgotten) { answer(*item, session, frame, 0U, poll); return; }
  size_t offset = 18U;
  char input[kQmHubInnerBytes + 1U], aged[kQmHubInnerBytes + 1U];
  for (size_t i = 0; i < count; ++i) {
    if (offset + 5U > packet.length) return;
    const size_t length = packet.data[offset++]; const uint32_t written = read32(packet.data + offset); offset += 4U;
    if (length < 3U || length > kQmHubInnerBytes || offset + length > packet.length || clock - written > 0x7fffffffU) return;
    memcpy(input, packet.data + offset, length); input[length] = '\0'; offset += length;
    // Reserve enough decimal age space before acknowledging admission. Queue
    // wait must never make an already accepted line exceed the serial bound.
    if (strlen(input) != length || !permittedLine(input) || !agedLine(input, UINT32_MAX, aged, sizeof(aged))) return;
  }
  if (offset != packet.length) return;
  if (item->heard && item->session != session) {
    for (size_t k = 0U; k < item->previous_session_count; ++k) {
      if (item->previous_sessions[k] == session) return;
    }
  }
  const bool new_session = !item->heard || item->session != session;
  // A native poll does not consume the sender's data sequence. Its following
  // data packet deliberately reuses that number, including a CLOCK reply.
  const bool comparable = !poll && !new_session && item->sequence_valid;
  const bool duplicate = comparable && frame == item->frame;
  if (comparable && static_cast<int32_t>(frame - item->frame) < 0) {
    ++item->resent; item->last_seen = packet.received_ms; item->rssi = packet.rssi;
    answer(*item, session, frame, 0U, poll); return;
  }
  if (!duplicate && count > kQmHubRelaySlots - relay_count_) {
    // No records or frame sequence are committed when admission is incomplete.
    answer(*item, session, frame, 8U, true); return;
  }
  if (new_session) {
    if (item->heard) {
      item->previous_sessions[item->session_cursor++ % 4U] = item->session;
      if (item->previous_session_count < 4U) ++item->previous_session_count;
    }
    item->sequence_valid = false;
    item->command_ids_valid = false;
  }
  if (!item->command_ids_valid) {
    item->next_command = (flags & 1U) ? static_cast<uint8_t>(packet.data[15] + 1U) : 0U;
    for (size_t i = 0; i < item->command_count; ++i) item->commands[i].id = item->next_command++;
    item->command_ids_valid = true;
  } else if (flags & 1U) {
    for (size_t i = 0; i < item->command_count; ++i) if (item->commands[i].id == packet.data[15]) {
      const size_t remove = i + 1U;
      memmove(item->commands, item->commands + remove, (item->command_count - remove) * sizeof(Command));
      item->command_count = static_cast<uint8_t>(item->command_count - remove); break;
    }
  }
  if (duplicate) {
    ++item->resent; item->last_seen = packet.received_ms; item->rssi = packet.rssi;
    answer(*item, session, frame, 0U, poll); return;
  }
  offset = 18U;
  for (size_t i = 0; i < count; ++i) {
    const size_t length = packet.data[offset++]; const uint32_t written = read32(packet.data + offset); offset += 4U;
    memcpy(input, packet.data + offset, length); input[length] = '\0'; offset += length;
    Relay& row = relay_[(relay_head_ + relay_count_) % kQmHubRelaySlots];
    memcpy(row.mac, packet.source, 6U); row.received = packet.received_ms;
    agedLine(input, clock - written, row.line, sizeof(row.line)); ++relay_count_;
  }
  const bool first = !item->heard;
  item->session = session; item->heard = true;
  if (!poll) { item->frame = frame; item->sequence_valid = true; }
  item->newly_admitted = false; item->last_seen = packet.received_ms; item->rssi = packet.rssi;
  if (count != 0U) ++item->frames;
  answer(*item, session, frame, 0U, poll);
  if (first) report_pending_ = true;
}

bool QmHub::emitPeer(const Peer& item, uint32_t now) {
  char id[13], fields[120]; macText(item.mac, id);
  if (!item.heard) snprintf(fields, sizeof(fields), "%s,%s,,,0,0,,1", id, item.newly_admitted ? "new" : "lost");
  else snprintf(fields, sizeof(fields), "%s,%s,%lu,%d,%lu,%lu,,1", id,
                elapsed(now, item.last_seen) < 60000U ? "up" : "lost",
                static_cast<unsigned long>(elapsed(now, item.last_seen)), item.rssi,
                static_cast<unsigned long>(item.frames), static_cast<unsigned long>(item.resent));
  return output_.emitHubRecord('N', fields, true);
}
void QmHub::report(uint32_t now) {
  char fields[100];
  const uint32_t seconds = pairingOpen(now) ? (pairing_until_ - now + 999U) / 1000U : 0U;
  snprintf(fields, sizeof(fields), "%u,%lu,%u,%s,%lu,%lu", channel_, static_cast<unsigned long>(seconds),
           static_cast<unsigned>(peerCount()), running_ ? "run" : "idle", static_cast<unsigned long>(relayed_),
           static_cast<unsigned long>(dropped_));
  if (!report_started_) {
    if (!output_.emitHubRecord('C', fields, true)) { report_pending_ = true; return; }
    report_started_ = true; report_cursor_ = 0U;
  }
  while (report_cursor_ < kQmHubPeers) {
    const Peer& item = peers_[report_cursor_];
    if (item.used && !item.forgotten && !emitPeer(item, now)) { report_pending_ = true; return; }
    ++report_cursor_;
  }
  report_pending_ = report_started_ = false; report_at_ = now;
}
void QmHub::coord(const char* args, uint32_t now, QmHubResult& out) {
  char buffer[80]; char* fields[5]; uint8_t token[8], boot[4], epoch[4]; uint32_t plan, deadline;
  if (!clean(args, sizeof(buffer) - 1U)) { result(out, false, "args"); return; }
  strcpy(buffer, args);
  if (!split(buffer, fields, 5U) || !hexBytes(fields[0], 8U, token) || !hexBytes(fields[1], 4U, boot) ||
      !hexBytes(fields[2], 4U, epoch) || !decimal(fields[3], UINT32_MAX, plan) ||
      !decimal(fields[4], UINT32_MAX, deadline)) { result(out, false, "args"); return; }
  // Hubs never own Wi-Fi scan channels. Only a probe is meaningful; even other
  // syntactically valid requests receive current, unarmed state, not success.
  char payload[140];
  snprintf(payload, sizeof(payload), "1,%s,%08lx,00000000,0,1,1,0,%s,hub,%u,0,0,%lu", fields[0],
           static_cast<unsigned long>(boot_), country_, running_ ? 1U : 0U, static_cast<unsigned long>(now));
  result(out, output_.emitHubRecord('Q', payload, false), "");
}

bool QmHub::command(const char* name, const char* arguments, uint32_t now, QmHubResult& out) {
  const char* args = arguments ? arguments : "";
  if (!name) return false;
  const bool specific = !strcmp(name, "HUB") || !strcmp(name, "USB") || !strcmp(name, "PAIR") ||
      !strcmp(name, "ADMIT") || !strcmp(name, "FORGET") || !strcmp(name, "TO") || !strcmp(name, "AIR") ||
      !strcmp(name, "UNPAIR");
  if (!specific && (!hub_ || (strcmp(name, "START") && strcmp(name, "STOP") && strcmp(name, "PLAN") && strcmp(name, "COORD")))) return false;
  noteHost(now); result(out, false, "args");
  if (!clean(args, 230U)) return true;
  if (!strcmp(name, "HUB")) {
    uint8_t channel = 0U, key[16] = {};
    ScopedZero wipe_key{key, sizeof(key)};
    if (!hubArguments(args, channel, key, out)) return true;
    const char* failure = "radio";
    if (!startHub(static_cast<uint8_t>(channel), key, now, failure)) result(out, false, failure);
    else { char detail[4]; snprintf(detail, sizeof(detail), "%u", static_cast<unsigned>(channel)); result(out, true, detail); }
  } else if (!strcmp(name, "USB")) {
    if (*args) return true;
    if (hub_) {
      stopping_ = true; running_ = pairing_ = false; hal_.end();
      if (!hal_.cleanupComplete()) { result(out, false, "busy"); return true; }
    }
    reset(); result(out, true, "");
  } else if (!strcmp(name, "AIR") || !strcmp(name, "UNPAIR")) {
    result(out, false, "unsupported");
  } else if (!hub_) {
    result(out, false, "role");
  } else if (stopping_) {
    result(out, false, "busy");
  } else if (!strcmp(name, "PAIR")) {
    uint32_t seconds = 60U;
    if (*args && !decimal(args, 600U, seconds)) { result(out, false, "seconds"); return true; }
    if (!pairingOpen(now) || seconds == 0U) memset(joins_, 0, sizeof(joins_));
    pairing_ = seconds != 0U; pairing_until_ = now + seconds * 1000U; report_pending_ = true;
    char detail[4]; snprintf(detail, sizeof(detail), "%u", static_cast<unsigned>(seconds)); result(out, true, detail);
  } else if (!strcmp(name, "ADMIT") || !strcmp(name, "FORGET")) {
    uint8_t mac[6]; const char* failure = "node";
    if (!hexBytes(args, 6U, mac) || !validMac(mac)) { result(out, false, "node"); return true; }
    const bool ok = !strcmp(name, "ADMIT") ? admit(mac, now, failure) : forget(mac, now, failure);
    char id[13]; macText(mac, id); result(out, ok, ok ? id : failure);
  } else if (!strcmp(name, "TO")) {
    uint8_t mac[6] = {}; const char* failure = "args";
    const bool ok = forward(args, failure, mac); char id[13]; macText(mac, id); result(out, ok, ok ? id : failure);
  } else if (!strcmp(name, "START") || !strcmp(name, "STOP")) {
    if (*args) return true;
    running_ = !strcmp(name, "START"); report_pending_ = true; result(out, true, "");
  } else if (!strcmp(name, "PLAN")) result(out, false, "hub");
  else if (!strcmp(name, "COORD")) coord(args, now, out);
  return true;
}

void QmHub::tick(uint32_t now) {
  if (!hub_) return;
  if (stopping_) {
    hal_.end();
    if (hal_.cleanupComplete()) reset();
    return;
  }
  if (running_ && elapsed(now, host_at_) >= 30000U) { running_ = false; report_pending_ = true; }
  if (pairing_ && !pairingOpen(now)) { pairing_ = false; memset(joins_, 0, sizeof(joins_)); report_pending_ = true; }
  for (Peer& item : peers_) if (item.used && item.forgotten && !before(now, item.forget_until)) {
    hal_.removePeer(item.mac); memset(&item, 0, sizeof(item));
  }
  for (size_t i = 0; i < 8U && hal_.receive(rx_); ++i) {
    if (rx_.length < 3U || rx_.length > kQmHubPacketBytes || rx_.data[0] != 'Q' || rx_.data[1] != 1U) continue;
    if (rx_.data[2] == 1U) receiveJoin(rx_, now);
    else if (rx_.data[2] == 4U) receiveData(rx_, now);
  }
  if (report_pending_ || elapsed(now, report_at_) >= 5000U) report(now);
  for (size_t i = 0; i < 8U && relay_count_ != 0U; ++i) {
    const Relay& row = relay_[relay_head_];
    const Peer* source = peer(row.mac);
    if (!source || source->forgotten) { relay_head_ = (relay_head_ + 1U) % kQmHubRelaySlots; --relay_count_; continue; }
    char id[13], line[kQmHubInnerBytes + 1U], payload[kQmHubInnerBytes + 14U]; macText(row.mac, id);
    if (!agedLine(row.line, elapsed(now, row.received), line, sizeof(line))) {
      ++dropped_; relay_head_ = (relay_head_ + 1U) % kQmHubRelaySlots; --relay_count_; continue;
    }
    snprintf(payload, sizeof(payload), "%s,%s", id, line);
    if (!output_.emitHubRecord('R', payload, false)) break;
    ++relayed_; relay_head_ = (relay_head_ + 1U) % kQmHubRelaySlots; --relay_count_;
  }
}
}  // namespace c5c
