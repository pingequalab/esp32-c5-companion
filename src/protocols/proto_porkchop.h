#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"

namespace c5c {

// M5PORKCHOP / OnePork JanusHog companion protocol (MIT, verified against janus_hog.cpp)
class ProtoPorkchop final : public IProtocolAdapter {
 public:
  ProtoPorkchop(RadioCore& radio,
                ITransportHal& transport,
                RadioArbiter* arbiter = nullptr);

  const ProtocolDescriptor& descriptor() const override;
  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override;
  void reset() override;
  void handleLine(const LineContext& ctx, DispatchEffect& effect) override;
  void onTick(uint32_t now_ms) override;

  bool isRadioBusy() const override { return scan_pending_; }
  bool blocksIdleQuiet() const override { return scan_pending_ && (scan_port_ == kPortUart1); }

 private:
  void cancelPendingScan();
  void finishPendingScan();
  void sendLine(PortId target, const char* s);
  void emitScanResultsCsv(PortId target);
  void emitChannelView(PortId target);
  static void sanitizeCsvField(const uint8_t* src, size_t src_len, char* out, size_t out_cap);

  RadioCore&     radio_;
  ITransportHal& transport_;
  RadioArbiter*  arbiter_;
  bool           scan_pending_;
  bool           scan_lease_held_;
  PortId         scan_port_;
};

}  // namespace c5c
