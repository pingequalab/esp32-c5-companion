#include "qm_hub.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <array>
#include <deque>
#include <string>
#include <vector>

using namespace c5c;
namespace {
using Mac = std::array<uint8_t, 6>;
const char* kHub = "6,112233445566778899aabbccddeeff01";
Mac mac(unsigned n) { return {{2U, 3U, 4U, 5U, 6U, static_cast<uint8_t>(n)}}; }
std::string id(const Mac& value) {
  char text[13]; snprintf(text, sizeof(text), "%02x%02x%02x%02x%02x%02x", value[0], value[1], value[2], value[3], value[4], value[5]);
  return text;
}
void put32(uint8_t* out, uint32_t value) {
  for (unsigned i = 0U; i < 4U; ++i) out[i] = static_cast<uint8_t>(value >> (i * 8U));
}
struct Sent { Mac mac; std::vector<uint8_t> bytes; bool encrypted; };
struct Record { char kind; std::string fields; bool sequenced; };
class Fake final : public IQmHubHal, public IQmHubOutput {
 public:
  bool active = false, fail_begin = false, fail_save = false, fail_peer = false, fail_send = false, fail_join = false;
  bool block_output = false, block_relay = false;
  bool cleanup_ready = true;
  size_t capacity = 17U, begin_calls = 0U, end_calls = 0U, saves = 0U;
  size_t output_budget = SIZE_MAX;
  uint32_t rx_dropped = 0U;
  std::vector<uint8_t> saved;
  std::vector<Mac> peers;
  std::deque<QmHubRx> incoming;
  std::vector<Sent> sent;
  std::vector<Record> records;
  bool begin(uint8_t ch, const uint8_t*) override {
    ++begin_calls; assert(ch >= 1U && ch <= 11U);
    if (fail_begin) return false;
    assert(!active); active = true; return true;
  }
  void end() override {
    ++end_calls;
    if (cleanup_ready) { active = false; peers.clear(); incoming.clear(); }
  }
  bool cleanupComplete() const override { return !active; }
  bool isActive() const override { return active; }
  size_t peerCapacity() const override { return capacity; }
  bool addPeer(const uint8_t* value, const uint8_t*) override {
    assert(active); Mac m; memcpy(m.data(), value, 6U);
    if (fail_peer) return false;
    if (std::find(peers.begin(), peers.end(), m) != peers.end()) return true;
    if (peers.size() >= capacity) return false;
    peers.push_back(m); return true;
  }
  void removePeer(const uint8_t* value) override {
    Mac m; memcpy(m.data(), value, 6U); peers.erase(std::remove(peers.begin(), peers.end(), m), peers.end());
  }
  bool send(const uint8_t* to, const uint8_t* bytes, size_t size, bool encrypted) override {
    assert(active); assert(size <= kQmHubPacketBytes);
    if (fail_send) return false;
    Sent packet; memcpy(packet.mac.data(), to, 6U); packet.bytes.assign(bytes, bytes + size); packet.encrypted = encrypted;
    sent.push_back(packet); return true;
  }
  bool receive(QmHubRx& out) override {
    if (incoming.empty()) return false;
    out = incoming.front(); incoming.pop_front(); return true;
  }
  uint32_t rxDropped() const override { return rx_dropped; }
  size_t load(void* data, size_t size) override {
    if (!saved.empty() && saved.size() <= size) memcpy(data, saved.data(), saved.size());
    return saved.size();
  }
  bool save(const void* data, size_t size) override {
    ++saves; if (fail_save) return false;
    const auto* bytes = static_cast<const uint8_t*>(data); saved.assign(bytes, bytes + size); return true;
  }
  bool randomBytes(uint8_t* out, size_t size) override { assert(active); memset(out, 0x12, size); return true; }
  bool makeAdmission(const uint8_t*, const uint8_t* public_key, const uint8_t*, uint8_t* pub, uint8_t* wrapped, uint8_t* check) override {
    // A deterministic mock of the library boundary, not a cryptographic implementation.
    if (fail_join || public_key[0] != 4U) return false;
    memset(pub, 0x22, 65U); pub[0] = 4U; memset(wrapped, 0x33, 16U); memset(check, 0x44, 8U); return true;
  }
  bool emitHubRecord(char kind, const char* fields, bool sequenced) override {
    if (block_output || (block_relay && kind == 'R') || output_budget == 0U) return false;
    if (output_budget != SIZE_MAX) --output_budget;
    records.push_back({kind, fields, sequenced}); return true;
  }
  size_t count(char kind) const {
    return static_cast<size_t>(std::count_if(records.begin(), records.end(), [kind](const Record& record) { return record.kind == kind; }));
  }
};
struct Rig {
  Fake hal;
  QmHub hub;
  uint32_t now = 1000U;
  Rig() : hub(hal, hal) {}
  QmHubResult command(const char* name, const std::string& args = "") {
    QmHubResult out{}; assert(hub.command(name, args.c_str(), now, out)); return out;
  }
  void start() { const auto out = command("HUB", kHub); assert(out.ok); assert(hub.isHub()); hub.tick(now); }
  void join(unsigned n, const char* board = "c5", unsigned public_variant = 0U) {
    QmHubRx packet{}; const auto address = mac(n); memcpy(packet.source, address.data(), 6U);
    packet.rssi = -42; packet.received_ms = now; packet.length = 84U;
    packet.data[0] = 'Q'; packet.data[1] = 1U; packet.data[2] = 1U;
    memcpy(packet.data + 3U, "1.3.3", 5U); memcpy(packet.data + 11U, board, strlen(board));
    memset(packet.data + 19U, static_cast<int>(n + public_variant), 65U); packet.data[19] = 4U;
    hal.incoming.push_back(packet); hub.tick(now);
  }
  void admit(unsigned n, const char* board = "c5") {
    assert(command("PAIR", "600").ok); join(n, board); assert(command("ADMIT", id(mac(n))).ok);
  }
  QmHubRx data(unsigned n, uint32_t session, uint32_t frame, const std::vector<std::string>& lines = {},
               uint8_t flags = 0U, uint8_t last = 0U, uint32_t clock = 2000U, uint32_t written = 1900U) {
    QmHubRx packet{}; auto address = mac(n); memcpy(packet.source, address.data(), 6U);
    packet.rssi = -50; packet.received_ms = now;
    packet.data[0] = 'Q'; packet.data[1] = 1U; packet.data[2] = 4U;
    put32(packet.data + 3U, session); put32(packet.data + 7U, frame); put32(packet.data + 11U, clock);
    packet.data[15] = last; packet.data[16] = flags; packet.data[17] = static_cast<uint8_t>(lines.size());
    size_t offset = 18U;
    for (const auto& line : lines) {
      assert(line.size() <= 255U); assert(offset + 5U + line.size() <= kQmHubPacketBytes);
      packet.data[offset++] = static_cast<uint8_t>(line.size()); put32(packet.data + offset, written); offset += 4U;
      memcpy(packet.data + offset, line.data(), line.size()); offset += line.size();
    }
    packet.length = offset; return packet;
  }
  void receive(const QmHubRx& packet) { hal.incoming.push_back(packet); hub.tick(now); }
};

void test_roles_and_validation() {
  Rig test; QmHubResult out{};
  for (const char* args : {"", "6", "0,112233445566778899aabbccddeeff01", "12,112233445566778899aabbccddeeff01",
                           "6,00000000000000000000000000000000", "6,112233445566778899aabbccddeeff01,extra", "6,nothex"}) {
    assert(!QmHub::validateHubArguments(args, out)); assert(!test.command("HUB", args).ok);
  }
  assert(test.hal.begin_calls == 0U);
  assert(!test.command("PAIR").ok); assert(!test.command("AIR").ok); assert(!test.command("UNPAIR").ok);
  assert(!test.hub.command("START", "", test.now, out));
  test.start(); assert(!test.hub.running()); assert(test.hal.count('C') == 1U);
  assert(!test.command("PLAN", "1,US,1,2,30,80,110,0").ok);
  assert(test.command("START").ok); assert(test.hub.running());
  assert(!test.command("STOP", "extra").ok); assert(test.hub.running());
  test.now += 30000U; test.hub.tick(test.now); assert(!test.hub.running());
  assert(test.command("USB").ok); assert(!test.hub.isHub()); assert(!test.hal.active);
  assert(test.command("USB").ok);
}

void test_admission_capacity_conflict_and_storage() {
  Rig test; test.start(); assert(test.command("PAIR", "600").ok);
  test.join(1); assert(test.hal.count('J') == 1U); test.join(1); assert(test.hal.count('J') == 1U);
  test.join(1, "c5", 1U); assert(!test.command("ADMIT", id(mac(1))).ok);
  assert(test.command("PAIR", "0").ok); assert(test.command("PAIR").ok); test.join(1);
  test.hal.fail_save = true; assert(!test.command("ADMIT", id(mac(1))).ok);
  assert(test.hub.peerCount() == 0U); assert(test.hal.peers.empty());
  test.hal.fail_save = false; assert(test.command("ADMIT", id(mac(1))).ok);
  assert(test.hub.peerCount() == 1U); assert(test.hal.sent.back().bytes.size() == 99U); assert(!test.hal.sent.back().encrypted);
  test.hal.fail_peer = true; test.join(2); assert(!test.command("ADMIT", id(mac(2))).ok); test.hal.fail_peer = false;
  for (unsigned i = 2U; i <= 17U; ++i) test.admit(i, i % 4U == 0U ? "c3" : i % 4U == 1U ? "c5" : i % 4U == 2U ? "c6" : "s3");
  assert(test.hub.peerCount() == 17U); assert(test.hal.peers.size() == 17U);
  test.join(18U); assert(!test.command("ADMIT", id(mac(18U))).ok);
  const auto saved = test.hal.saved;
  assert(test.command("USB").ok); test.hal.capacity = 7U;
  assert(!test.command("HUB", kHub).ok); assert(!test.hub.isHub()); assert(!test.hal.active); assert(test.hal.saved == saved);
  test.hal.capacity = 17U; test.start(); assert(test.hub.peerCount() == 17U);
  const auto begins = test.hal.begin_calls; assert(test.command("HUB", kHub).ok); assert(test.hal.begin_calls == begins);
  assert(test.command("HUB", "6,ffeeddccbbaa99887766554433221101").ok); assert(test.hub.peerCount() == 0U);

  Rig damaged; damaged.hal.saved = {1U, 2U, 3U}; assert(!damaged.command("HUB", kHub).ok);
  assert(damaged.hal.begin_calls == 0U && damaged.hal.saves == 0U);
  Rig failure; failure.hal.fail_save = true; assert(!failure.command("HUB", kHub).ok);
  assert(!failure.hub.isHub() && !failure.hal.active);
}

void test_seven_peer_sdk_and_restore_failure() {
  Rig test; test.hal.capacity = 7U; test.start();
  for (unsigned i = 1U; i <= 7U; ++i) test.admit(i);
  test.join(8U); auto out = test.command("ADMIT", id(mac(8U))); assert(!out.ok && !strcmp(out.detail, "full"));
  const auto saved = test.hal.saved; assert(test.command("USB").ok);
  test.hal.fail_peer = true; assert(!test.command("HUB", kHub).ok);
  assert(!test.hub.isHub() && !test.hal.active && test.hal.peers.empty()); assert(test.hal.saved == saved);
  test.hal.fail_peer = false; test.start(); assert(test.hub.peerCount() == 7U);
}

void test_ordered_commands_session_fences_and_direct_only() {
  Rig test; test.start(); test.admit(1U);
  for (const char* command : {"HELLO", "PLAN,1,US,1,2,30,80,110,1", "COORD,1234567812345678,00000000,00000000,0,0", "IDENT,5"})
    assert(test.command("TO", id(mac(1U)) + "," + command).ok);
  assert(test.hub.commandsQueued(mac(1U).data()) == 4U);
  auto result = test.command("TO", id(mac(1U)) + ",HELLO"); assert(!result.ok && !strcmp(result.detail, "busy"));
  assert(!test.command("TO", id(mac(1U)) + ",START").ok);
  test.receive(test.data(1U, 11U, 1U, {}, 3U, 254U));
  const auto answer = test.hal.sent.back().bytes;
  assert(answer[11] == 4U && answer[12] == 4U && answer[13] == 255U); // first frame cannot acknowledge queued work
  assert((answer[11] & 16U) == 0U); // no multihop advertisement
  test.receive(test.data(1U, 11U, 2U, {}, 3U, 0U)); assert(test.hub.commandsQueued(mac(1U).data()) == 2U);
  test.receive(test.data(1U, 11U, 2U, {}, 3U, 1U)); assert(test.hub.commandsQueued(mac(1U).data()) == 1U);
  test.receive(test.data(1U, 12U, 1U, {}, 3U, 2U)); assert(test.hub.commandsQueued(mac(1U).data()) == 1U);
  assert(test.hal.sent.back().bytes[13] == 3U); // new incarnation numbers from its own baseline
  const auto sends = test.hal.sent.size(); test.receive(test.data(1U, 11U, 100U)); assert(test.hal.sent.size() == sends);
  test.receive(test.data(1U, 12U, 2U, {}, 3U, 3U)); assert(test.hub.commandsQueued(mac(1U).data()) == 0U);
  test.command("START"); test.receive(test.data(1U, 12U, 3U)); assert(test.hal.sent.back().bytes[11] & 1U);
  test.command("STOP"); test.receive(test.data(1U, 12U, 4U)); assert(!(test.hal.sent.back().bytes[11] & 1U));

  // Verify retired session == 0U is also recorded in previous_sessions and rejected on replay
  test.admit(2U);
  test.receive(test.data(2U, 0U, 1U));
  test.receive(test.data(2U, 7U, 1U));
  const auto sends_before_zero_replay = test.hal.sent.size();
  test.receive(test.data(2U, 0U, 2U));
  assert(test.hal.sent.size() == sends_before_zero_replay);
}

void test_atomic_backpressure_dedupe_and_age() {
  Rig test; test.start(); test.admit(1U); test.hal.block_relay = true;
  const std::string line = "@W,1,20,AA:BB:CC:DD:EE:FF,-40,6,2437,3,4,4,1,61";
  for (unsigned i = 0U; i < 32U; ++i) test.receive(test.data(1U, 10U, i, {line}));
  assert(test.hub.relayQueued() == 32U);
  const auto blocked = test.data(1U, 10U, 32U, {line}); test.receive(blocked);
  assert(test.hal.sent.back().bytes[11] & 8U); assert(test.hub.relayQueued() == 32U); assert(test.hub.linesDropped() == 0U);
  test.now += 500U; test.hal.block_relay = false; test.hub.tick(test.now);
  assert(test.hub.relayQueued() == 24U); assert(test.hal.count('R') == 8U);
  auto first = std::find_if(test.hal.records.begin(), test.hal.records.end(), [](const Record& r) { return r.kind == 'R'; });
  assert(first->fields.find("@W,1,620,") != std::string::npos); assert(!first->sequenced);
  test.receive(blocked); const size_t after = test.hub.relayQueued();
  test.hal.block_relay = true; test.receive(blocked); assert(test.hub.relayQueued() == after);
  test.hal.block_relay = false;
  while (test.hub.relayQueued()) test.hub.tick(test.now);
  assert(test.hal.count('R') == 33U);
  const std::string proof = "@Q,1,1234567812345678,00000001,00000002,4,1,2,1,US,air,1,1,9000,4000";
  test.receive(test.data(1U, 10U, 33U, {proof}));
  assert(test.hal.records.back().fields == id(mac(1U)) + "," + proof);
  auto malformed = test.data(1U, 10U, 34U, {line, line}); --malformed.length;
  const auto sends = test.hal.sent.size(), relayed = test.hal.count('R'); test.receive(malformed);
  assert(test.hal.sent.size() == sends && test.hal.count('R') == relayed);
  test.receive(test.data(1U, 10U, 34U, {"@R,020304050602,@H,1,020304050602,1,c5"}));
  assert(test.hal.sent.size() == sends); // no unimplemented descendant route accepted
}

void test_forget_persistence_timeout_and_probe() {
  Rig test; test.now = UINT32_MAX - 10000U; test.start(); test.admit(1U); test.command("START");
  const size_t before = test.hal.count('Q');
  assert(test.command("COORD", "1234567812345678,00000000,00000000,0,0").ok);
  assert(test.hal.count('Q') == before + 1U);
  const auto& proof = test.hal.records.back(); assert(!proof.sequenced);
  assert(proof.fields.find(",00000000,0,1,1,0,01,hub,1,0,0,") != std::string::npos);
  assert(!test.command("COORD", "bad").ok);
  test.hal.fail_save = true; assert(!test.command("FORGET", id(mac(1U))).ok); assert(test.hub.peerCount() == 1U);
  test.hal.fail_save = false; assert(test.command("FORGET", id(mac(1U))).ok); assert(test.hub.peerCount() == 0U);
  test.receive(test.data(1U, 1U, 1U)); assert(test.hal.sent.back().bytes[11] & 2U); assert(!(test.hal.sent.back().bytes[11] & 1U));
  assert(test.hal.peers.size() == 1U); test.now += 60001U; test.hub.tick(test.now); assert(test.hal.peers.empty());
  assert(!test.hub.running()); test.command("USB"); test.start(); assert(test.hub.peerCount() == 0U);
  test.hal.rx_dropped += 7U; test.hub.tick(test.now); assert(test.hub.linesDropped() == 0U); // retriable packets, not lost lines
}

void test_full_direct_cluster_and_untrusted_frames() {
  Rig test; test.start();
  for (unsigned i = 1U; i <= 17U; ++i) test.admit(i);
  test.hal.records.clear();
  for (unsigned round = 0U; round < 50U; ++round) {
    test.now += 100U; test.hub.noteHost(test.now);
    for (unsigned i = 1U; i <= 17U; ++i) test.receive(test.data(i, i, round, {"@L,1,ready"}));
  }
  assert(test.hal.count('R') == 17U * 50U); assert(test.hub.peerCount() == 17U);
  const auto count = test.hal.sent.size(); test.receive(test.data(99U, 1U, 1U)); assert(test.hal.sent.size() == count);
  auto frame = test.data(1U, 1U, 55U, {"@L,1,bad"}); frame.data[1] = 9U; test.receive(frame); assert(test.hal.sent.size() == count);
}
void test_cleanup_barrier_and_automatic_settlement() {
  Rig test; test.start(); test.admit(1U); test.command("START");
  test.hal.cleanup_ready = false;
  auto out = test.command("USB"); assert(!out.ok && !strcmp(out.detail, "busy"));
  assert(test.hub.isHub() && !test.hub.running()); assert(!test.command("START").ok);
  const auto begins = test.hal.begin_calls;
  assert(!test.command("HUB", kHub).ok); assert(test.hal.begin_calls == begins);
  test.hub.tick(test.now); assert(test.hub.isHub());
  test.hal.cleanup_ready = true; test.hub.tick(test.now);
  assert(!test.hub.isHub() && !test.hal.active && test.hub.relayQueued() == 0U);
  test.start(); assert(test.hub.peerCount() == 1U); // durable admissions survived
  test.hal.cleanup_ready = false;
  out = test.command("HUB", "7,ffeeddccbbaa99887766554433221101");
  assert(!out.ok && !strcmp(out.detail, "busy") && test.hub.isHub());
  test.hal.cleanup_ready = true; test.hub.tick(test.now); assert(!test.hub.isHub());
  test.start(); assert(test.hub.peerCount() == 1U); // rejected replacement never persisted
}
void test_report_backpressure_progress_and_age_room() {
  Rig test; test.start();
  for (unsigned i = 1U; i <= 17U; ++i) test.admit(i);
  test.hal.records.clear(); test.hal.output_budget = 0U;
  test.receive(test.data(1U, 1U, 1U, {"@L,1,ready"}));
  assert(test.hub.relayQueued() == 1U);
  for (unsigned i = 0U; i < 25U; ++i) {
    test.hal.output_budget = 1U; ++test.now; test.hub.tick(test.now);
  }
  assert(test.hal.count('C') == 1U && test.hal.count('N') == 17U && test.hal.count('R') == 1U);
  assert(test.hub.relayQueued() == 0U);
  std::string long_line = "@W,1,0," + std::string(213U, 'a'); // fits now, but not when age grows
  assert(long_line.size() == 220U);
  const auto sends = test.hal.sent.size();
  test.receive(test.data(1U, 1U, 2U, {long_line}));
  assert(test.hal.sent.size() == sends && test.hub.linesDropped() == 0U);
}
void test_preempted_future_received_ms_does_not_underflow() {
  Rig test;
  test.now = 5000U;
  test.start();
  assert(test.command("PAIR", "600").ok);

  // Simulate Wi-Fi callback stamping received_ms 1ms and 50ms ahead of loopTask snapshot `now`
  QmHubRx join_pkt{};
  const auto m1 = mac(1U);
  memcpy(join_pkt.source, m1.data(), 6U);
  join_pkt.rssi = -45;
  join_pkt.received_ms = test.now + 1U;
  join_pkt.length = 84U;
  join_pkt.data[0] = 'Q';
  join_pkt.data[1] = 1U;
  join_pkt.data[2] = 1U;
  memcpy(join_pkt.data + 3U, "1.3.3", 5U);
  memcpy(join_pkt.data + 11U, "c5", 2U);
  memset(join_pkt.data + 19U, 0x05, 65U);
  join_pkt.data[19] = 4U;
  test.hal.incoming.push_back(join_pkt);
  test.hub.tick(test.now);
  assert(test.hal.count('J') == 1U);
  assert(test.command("ADMIT", id(m1)).ok);

  // Data packet stamped 50ms ahead of `now` must NOT underflow and drop or corrupt @N/@R age
  const std::string line = "@W,1,20,AA:BB:CC:DD:EE:FF,-40,6,2437,3,4,4,1,61";
  auto data_pkt = test.data(1U, 10U, 1U, {line});
  data_pkt.received_ms = test.now + 50U;
  test.hal.records.clear();
  test.hal.incoming.push_back(data_pkt);
  test.hub.requestReport();
  test.hub.tick(test.now);

  auto peer_rec = std::find_if(test.hal.records.begin(), test.hal.records.end(),
                               [](const Record& r) { return r.kind == 'N'; });
  assert(peer_rec != test.hal.records.end());
  assert(peer_rec->fields.find(",up,0,") != std::string::npos);
  assert(peer_rec->fields.find("4294967") == std::string::npos);

  auto relay_rec = std::find_if(test.hal.records.begin(), test.hal.records.end(),
                                [](const Record& r) { return r.kind == 'R'; });
  assert(relay_rec != test.hal.records.end());
  assert(relay_rec->fields.find("@W,1,120,") != std::string::npos);
  assert(relay_rec->fields.find("4294967") == std::string::npos);
}
void test_admit_send_failure_rolls_back_peer_and_storage() {
  Rig test;
  test.hal.capacity = 1U;
  test.start();
  assert(test.command("PAIR", "600").ok);
  test.join(1U);
  test.hal.fail_send = true;
  auto res = test.command("ADMIT", id(mac(1U)));
  assert(!res.ok && !strcmp(res.detail, "radio"));
  assert(test.hub.peerCount() == 0U);
  assert(test.hal.peers.empty());

  // Quota and NVS must be cleanly rolled back so retry succeeds and persists
  test.hal.fail_send = false;
  assert(test.command("ADMIT", id(mac(1U))).ok);
  assert(test.hub.peerCount() == 1U);
  assert(test.hal.peers.size() == 1U);
}

void test_clock_and_observation_provenance_survive_relay_wait() {
  Rig test; test.start(); test.admit(1U); test.command("START");
  assert(test.command("TO", id(mac(1U)) + ",CLOCK,0123456789abcdef,1111111111111111").ok);
  const std::string clock = "@T,1,0123456789abcdef,1111111111111111,87654321,fffffff0";
  const std::string timed = "@O,1,0123456789abcdef,87654321,ffffff20,ffffff80,W,2,100,02:03:04:05:06:07,-50,36,5180,3,3,3,0,6170";
  test.hal.block_relay = true;
  test.receive(test.data(1U, 33U, 1U, {clock, timed}, 0U, 0U, 700U, 100U));
  assert(test.hub.relayQueued() == 2U);
  const auto before = test.hal.count('R');
  test.now += 8000U;
  // STOP/START cannot refresh an already queued source observation or clock.
  assert(test.command("STOP").ok); assert(test.command("START").ok);
  test.hal.block_relay = false; test.hub.tick(test.now);
  assert(test.hal.count('R') == before + 2U);
  assert(test.hal.records[test.hal.records.size() - 2U].fields == id(mac(1U)) + "," + clock);
  assert(test.hal.records.back().fields == id(mac(1U)) + "," + timed);
  // A repeated packet cannot repeat the record or retime it to this receipt.
  test.receive(test.data(1U, 33U, 1U, {clock, timed}, 0U, 0U, 9000U, 100U));
  assert(test.hal.count('R') == before + 2U);
}

void test_poll_does_not_consume_native_data_sequence() {
  Rig test; test.start(); test.admit(1U); test.command("START");
  const std::string clock = "@T,1,0123456789abcdef,1111111111111111,87654321,00000001";
  const std::string observation = "@W,1,0,AA:BB:CC:DD:EE:FF,-40,6,2437,3,4,4,1,61";
  assert(test.command("TO", id(mac(1U)) + ",CLOCK,0123456789abcdef,1111111111111111").ok);
  test.receive(test.data(1U, 41U, 9U, {}, 2U));
  assert(test.hub.commandsQueued(mac(1U).data()) == 1U);
  assert(test.hal.sent.back().bytes[11] & 4U);
  const auto command_id = test.hal.sent.back().bytes[13];
  test.receive(test.data(1U, 41U, 9U, {}, 3U, command_id));
  assert(test.hub.commandsQueued(mac(1U).data()) == 0U);
  test.receive(test.data(1U, 41U, 9U, {clock}));
  assert(test.hal.count('R') == 1U);
  test.receive(test.data(1U, 41U, 9U, {clock}));
  assert(test.hal.count('R') == 1U); // data retries remain deduplicated
  test.receive(test.data(1U, 41U, 10U, {}, 2U));
  test.receive(test.data(1U, 41U, 10U, {observation}));
  assert(test.hal.count('R') == 2U);
  // An empty poll cannot erase the last accepted data sequence.
  test.receive(test.data(1U, 41U, 999U, {}, 2U));
  test.receive(test.data(1U, 41U, 9U, {observation}));
  assert(test.hal.count('R') == 2U);
  test.receive(test.data(1U, 41U, 11U, {observation}));
  assert(test.hal.count('R') == 3U);
  // Session changes are recorded even if the first contact contains no data.
  test.receive(test.data(1U, 42U, 0U, {}, 2U));
  const auto sends = test.hal.sent.size();
  test.receive(test.data(1U, 41U, 12U, {}, 2U));
  assert(test.hal.sent.size() == sends);
  test.receive(test.data(1U, 42U, 0U, {clock}));
  assert(test.hal.count('R') == 4U);
  const auto valid_sends = test.hal.sent.size();
  test.receive(test.data(1U, 42U, 1U, {clock}, 2U));
  assert(test.hal.sent.size() == valid_sends && test.hal.count('R') == 4U);
  // A retired session 0 (established via poll-only contact) must remain rejected.
  test.receive(test.data(1U, 0U, 0U, {}, 2U));
  test.receive(test.data(1U, 43U, 0U, {}, 2U));
  const auto before_zero_replay = test.hal.sent.size();
  test.receive(test.data(1U, 0U, 1U, {clock}));
  assert(test.hal.sent.size() == before_zero_replay && test.hal.count('R') == 4U);
}
}  // namespace

int main() {
  static_assert(sizeof(QmHub) <= 32768U, "hub must fit companion session pool");
  test_roles_and_validation();
  test_admission_capacity_conflict_and_storage();
  test_seven_peer_sdk_and_restore_failure();
  test_ordered_commands_session_fences_and_direct_only();
  test_atomic_backpressure_dedupe_and_age();
  test_forget_persistence_timeout_and_probe();
  test_full_direct_cluster_and_untrusted_frames();
  test_cleanup_barrier_and_automatic_settlement();
  test_report_backpressure_progress_and_age_room();
  test_preempted_future_received_ms_does_not_underflow();
  test_admit_send_failure_rolls_back_peer_and_storage();
  test_clock_and_observation_provenance_survive_relay_wait();
  test_poll_does_not_consume_native_data_sequence();
  printf("Quartermaster native hub tests passed (core %zu bytes)\n", sizeof(QmHub));
  return 0;
}
