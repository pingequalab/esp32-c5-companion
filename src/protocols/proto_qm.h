#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"
#include "../core/settings_store.h"

namespace c5c {

// Per-AP QM reporting state stored inside the shared 4KB SessionScratchPool (zero persistent RAM).
struct QmSlotState {
  uint32_t generation;
  uint32_t last_reported_ms;
  int8_t   reported_strongest_rssi;
  int8_t   reported_weakest_rssi;
  uint8_t  reported_once;
  uint8_t  reserved;
};
static_assert(sizeof(QmSlotState) == 12,
              "QmSlotState must stay compact at 12 bytes");

struct QmScratchPoolLayout {
  QmSlotState slots[kC5cApTableCapacity];
};
static_assert(sizeof(QmScratchPoolLayout) <= kC5cSessionPoolBytes,
              "QmScratchPoolLayout must fit within the 4KB SessionScratchPool");

// Clean-room wired subset of Quartermaster Node serial protocol v1
// Implemented strictly from public PROTOCOL.md (zero GPL code).
class ProtoQuartermaster final : public IProtocolAdapter {
 public:
  ProtoQuartermaster(RadioCore& radio,
                     ITransportHal& transport,
                     ISystemHal& sys,
                     RadioArbiter* arbiter = nullptr,
                     SettingsStore* settings = nullptr);

  const ProtocolDescriptor& descriptor() const override;
  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override;
  void reset() override;
  void onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) override;
  void onSessionExit() override;
  void handleLine(const LineContext& ctx, DispatchEffect& effect) override;
  void onTick(uint32_t now_ms) override;

  bool isSessionActive() const override { return session_active_; }
  bool isRadioBusy() const override { return running_; }
  bool blocksIdleQuiet() const override { return running_ && (active_port_ == kPortUart1); }

  void stopSession();

  // Compute NMEA-style XOR checksum of bytes in [data, data + len)
  static uint8_t computeXor(const char* data, size_t len);

  // Verify optional "*hh" checksum at end of a '#' host command.
  // Returns true if no checksum present OR checksum matches.
  // Writes payload length (excluding "*hh") into *out_body_len.
  static bool verifyOptionalChecksum(const char* line,
                                     size_t len,
                                     size_t* out_body_len);

  static bool isRecognizedCommand(const char* cmd, size_t clen);
  static bool isAllowedC5LedGpio(int gpio);

  bool isRunning() const { return running_; }
  bool hasScratchPool() const { return pool_ != nullptr; }
  uint32_t linesDropped() const { return lines_dropped_; }
  uint32_t nextSeq() const { return seq_; }

 private:
  void clearPool();
  bool sendFramed(PortId target, const char* body_without_at_and_star);
  void emitHello(PortId target);
  void emitAck(PortId target, const char* cmd, bool ok, const char* detail);
  void emitLog(PortId target, const char* note);
  void emitStatus(PortId target, uint32_t now_ms);
  void emitSightingIfDue(PortId target, size_t slot_idx, const ApRecord& ap, uint32_t now_ms);
  void processSweepCompletion(const SweepStats& st, uint32_t now_ms);
  void handlePlan(PortId target, const char* args);
  void handleIdent(PortId target, const char* args);
  void handleLed(PortId target, const char* args);

  static void sanitizeFreeText(const char* in, char* out, size_t out_cap);
  static void encodeHexLower(const uint8_t* in, size_t in_len, char* out, size_t out_cap);
  static bool parseHexU32(const char* s, uint32_t* out);
  static bool parseDecU32(const char* s, uint32_t* out);

  RadioCore&           radio_;
  ITransportHal&       transport_;
  ISystemHal&          sys_;
  RadioArbiter*        arbiter_;
  SettingsStore*       settings_;
  QmScratchPoolLayout* pool_;

  PortId   active_port_;
  bool     session_active_;
  bool     running_;
  bool     has_plan_;
  ScanPlan plan_;

  uint32_t seq_;
  uint32_t lines_dropped_;
  uint32_t last_host_line_ms_;
  uint32_t last_status_ms_;
  uint32_t last_hello_ms_;
  uint32_t last_sweep_tick_ms_;
  bool     sweep_pending_;
  bool     reset_note_emitted_;
};

}  // namespace c5c
