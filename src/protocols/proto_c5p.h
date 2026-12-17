#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"

namespace c5c {

// C5+ Neutral Protocol (CC0 1.0) - compact TSV with optional JSONL mode
class ProtoC5Plus final : public IProtocolAdapter {
 public:
  ProtoC5Plus(RadioCore& radio,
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
  bool jsonMode() const { return json_mode_; }

 private:
  void cancelPendingScan();
  void finishPendingScan();
  void sendLine(PortId target, const char* s);
  void emitHello(PortId target);
  void emitScanResults(PortId target);
  static void sanitizeTsv(const uint8_t* src, size_t src_len, char* out, size_t out_cap);
  static void escapeJson(const uint8_t* src, size_t src_len, char* out, size_t out_cap);

  RadioCore&     radio_;
  ITransportHal& transport_;
  RadioArbiter*  arbiter_;
  bool           json_mode_;
  bool           scan_pending_;
  bool           scan_lease_held_;
  PortId         scan_port_;
};

}  // namespace c5c
