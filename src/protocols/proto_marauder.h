#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"

namespace c5c {

// Marauder-Lite passive reconnaissance subset (<3KB Flash)
// Offensive attack commands return a clear dedicated-firmware flash notice.
class ProtoMarauderLite final : public IProtocolAdapter {
 public:
  ProtoMarauderLite(RadioCore& radio,
                    ITransportHal& transport,
                    ISystemHal& sys,
                    RadioArbiter* arbiter = nullptr);

  const ProtocolDescriptor& descriptor() const override;
  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override;
  void reset() override;
  void onSessionExit() override;
  void handleLine(const LineContext& ctx, DispatchEffect& effect) override;
  void onTick(uint32_t now_ms) override;
  void onPromiscuousFrame(const PromiscuousFrame& frame) override;

  bool isSessionActive() const override { return mode_ != Mode::Idle || scanall_pending_; }
  bool isRadioBusy() const override { return mode_ != Mode::Idle || scanall_pending_; }
  bool blocksIdleQuiet() const override {
    return (mode_ != Mode::Idle && active_port_ == kPortUart1) ||
           (scanall_pending_ && scanall_port_ == kPortUart1);
  }

  void stop();
  bool isActive() const { return mode_ != Mode::Idle || scanall_pending_; }
  uint8_t currentChannel() const { return current_channel_; }
  uint32_t sniffFramesEmitted() const { return sniff_frames_emitted_; }

 private:
  enum class Mode : uint8_t {
    Idle = 0,
    SniffBeacon,
    SniffProbe,
    Wardrive,
  };

  static constexpr size_t   kSniffCacheCapacity    = 16U;
  static constexpr uint32_t kSniffThrottleWindowMs = 250U;

  struct SniffThrottleEntry {
    uint8_t  mac[6];
    uint8_t  used;
    uint8_t  reserved;
    uint32_t last_emit_ms;
  };

  void clearSniffCache();
  bool allowSniffEmit(const uint8_t mac[6], uint32_t now_ms);
  void cancelScanAll();
  void finishScanAll();
  void emitWardriveSweep(const SweepStats& st);
  void sendLine(PortId target, const char* s);
  void emitApList(PortId target);

  RadioCore&     radio_;
  ITransportHal& transport_;
  ISystemHal&    sys_;
  RadioArbiter*  arbiter_;

  Mode               mode_;
  PortId             active_port_;
  uint8_t            current_channel_;
  uint32_t           last_tick_ms_;
  bool               scanall_pending_;
  bool               scanall_lease_held_;
  PortId             scanall_port_;
  bool               wardrive_sweep_pending_;
  uint32_t           sniff_frames_emitted_;
  SniffThrottleEntry sniff_cache_[kSniffCacheCapacity];
};

}  // namespace c5c
