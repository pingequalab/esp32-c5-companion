#pragma once

#include <stddef.h>
#include <stdint.h>

namespace c5c {

// Native Quartermaster direct-node hub. Wire layouts are implemented from the
// public protocol description, independently of the node firmware sources.
static constexpr size_t kQmHubPeers = 17U;
static constexpr size_t kQmHubPacketBytes = 1400U;
static constexpr size_t kQmHubCommandBytes = 96U;
static constexpr size_t kQmHubRelaySlots = 32U;
static constexpr size_t kQmHubInnerBytes = 220U;

struct QmHubRx {
  uint8_t source[6];
  int8_t rssi;
  uint32_t received_ms;
  size_t length;
  uint8_t data[kQmHubPacketBytes];
};

class IQmHubHal {
 public:
  virtual ~IQmHubHal() = default;
  // A successful begin owns the ESP-NOW radio exclusively. After failure or
  // end, cleanupComplete must be confirmed before another radio owner starts.
  // Data RX is restricted to installed encrypted peers
  // addressed to this hub; plain broadcast joins are the only exception.
  virtual bool begin(uint8_t channel, const uint8_t cluster_key[16]) = 0;
  virtual void end() = 0;
  virtual bool cleanupComplete() const { return true; }
  virtual bool isActive() const { return true; }
  virtual size_t peerCapacity() const { return kQmHubPeers; }
  virtual bool addPeer(const uint8_t mac[6], const uint8_t cluster_key[16]) = 0;
  virtual void removePeer(const uint8_t mac[6]) = 0;
  virtual bool send(const uint8_t mac[6], const uint8_t* data, size_t length, bool encrypted) = 0;
  virtual bool receive(QmHubRx& out) = 0;
  virtual uint32_t rxDropped() const { return 0U; }
  // Dedicated hub storage, separate from the companion's ordinary settings.
  virtual size_t load(void* out, size_t capacity) = 0;
  virtual bool save(const void* data, size_t length) = 0;
  virtual bool randomBytes(uint8_t* out, size_t length) = 0;
  // Established-library implementation of the documented native join. No
  // private scalar or secret is exposed to the portable scheduler.
  virtual bool makeAdmission(const uint8_t node[6], const uint8_t public_key[65],
                             const uint8_t cluster_key[16], uint8_t hub_public[65],
                             uint8_t wrapped_key[16], uint8_t check[8]) = 0;
};

class IQmHubOutput {
 public:
  virtual ~IQmHubOutput() = default;
  // Complete all-or-nothing queue admission. The caller supplies normal '@'
  // framing/checksum and its observation sequence when sequenced is true.
  virtual bool emitHubRecord(char kind, const char* fields, bool sequenced) = 0;
};

struct QmHubResult {
  bool ok;
  char detail[32];
};

class QmHub {
 public:
  QmHub(IQmHubHal& hal, IQmHubOutput& output);
  ~QmHub();
  QmHub(const QmHub&) = delete;
  QmHub& operator=(const QmHub&) = delete;
  static bool validateHubArguments(const char* args, QmHubResult& result);
  // name/args exclude '#', checksum and newline. Returns false only when the
  // command belongs to the ordinary local-node implementation.
  bool command(const char* name, const char* args, uint32_t now_ms, QmHubResult& result);
  void noteHost(uint32_t now_ms);
  void tick(uint32_t now_ms);
  void reset();
  void requestReport();
  void setCountry(const char country[3]);
  bool isHub() const { return hub_; }
  bool running() const { return running_; }
  size_t peerCount() const;
  size_t relayQueued() const { return relay_count_; }
  size_t commandsQueued(const uint8_t mac[6]) const;
  uint32_t linesRelayed() const { return relayed_; }
  uint32_t linesDropped() const { return dropped_; }

 private:
  struct Command { uint8_t id, length; char text[kQmHubCommandBytes]; };
  struct Peer {
    bool used, forgotten, newly_admitted, heard, sequence_valid, command_ids_valid;
    uint8_t mac[6];
    uint32_t last_seen, forget_until, session, frame, frames, resent;
    uint32_t previous_sessions[4];
    uint8_t session_cursor, previous_session_count, next_command, command_count;
    int8_t rssi;
    Command commands[4];
  };
  struct Join {
    bool used, conflict, reported;
    uint8_t mac[6], public_key[65];
    char firmware[9], board[9];
    int8_t rssi;
    uint32_t last_seen, last_report;
  };
  struct Relay { uint8_t mac[6]; uint32_t received; char line[kQmHubInnerBytes + 1U]; };
  IQmHubHal& hal_;
  IQmHubOutput& output_;
  bool hub_, running_, pairing_, report_pending_, loaded_, storage_valid_, stopping_, report_started_;
  uint8_t channel_, key_[16];
  char country_[3];
  uint32_t host_at_, pairing_until_, report_at_, boot_, relayed_, dropped_;
  Peer peers_[kQmHubPeers];
  Join joins_[kQmHubPeers];
  Relay relay_[kQmHubRelaySlots];
  size_t relay_head_, relay_count_, report_cursor_;
  QmHubRx rx_;
  Peer* peer(const uint8_t mac[6]);
  const Peer* peer(const uint8_t mac[6]) const;
  Join* join(const uint8_t mac[6]);
  bool loadSaved();
  bool saveSaved(uint8_t channel, const uint8_t key[16], const Peer* peers);
  bool startHub(uint8_t channel, const uint8_t key[16], uint32_t now_ms, const char*& failure);
  void receiveJoin(const QmHubRx& packet, uint32_t now_ms);
  void receiveData(const QmHubRx& packet, uint32_t now_ms);
  void answer(Peer& peer, uint32_t session, uint32_t frame, uint8_t flags, bool poll);
  void report(uint32_t now_ms);
  bool emitPeer(const Peer& peer, uint32_t now_ms);
  bool pairingOpen(uint32_t now_ms) const;
  bool admit(const uint8_t mac[6], uint32_t now_ms, const char*& failure);
  bool forget(const uint8_t mac[6], uint32_t now_ms, const char*& failure);
  bool forward(const char* args, const char*& failure, uint8_t target[6]);
  void coord(const char* args, uint32_t now_ms, QmHubResult& result);
};

}  // namespace c5c
