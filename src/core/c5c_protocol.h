#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_types.h"

namespace c5c {

// Protocol adapter capability bitmask
static constexpr uint8_t kProtoCapBackground = (1U << 0);  // Periodic background sweep / broadcast
static constexpr uint8_t kProtoCapSession    = (1U << 1);  // Stateful session borrowing SessionScratchPool
static constexpr uint8_t kProtoCapRawStream  = (1U << 2);  // Reserved: can switch port to raw binary stream
static constexpr uint8_t kProtoCapSniffer    = (1U << 3);  // Reserved: consumes PromiscuousFrame callbacks

enum class MatchResult : uint8_t {
  NoMatch = 0,
  Match = 1,       // Standard command: may wake UART1 TX from QUIET_HIZ
  MatchQuiet = 2,  // Quiet command (QUIET / C5+QUIET): must NOT re-attach already-detached UART1 TX
};

struct ProtocolDescriptor {
  ProtocolId  id;
  const char* slug;
  uint8_t     priority;       // Lower value is evaluated earlier (e.g. '#' = 10, "C5+" = 20)
  uint8_t     capabilities;
  uint8_t     enable_bit;     // Bit index [0..31] in C5cSettings::disabled_proto_mask
};

struct LineContext {
  PortId      port;
  const char* line;
  size_t      len;
  uint32_t    now_ms;
  bool        port_tx_attached;
  bool        is_active_session;
};

struct DispatchEffect {
  bool     request_quiet = false;
  bool     request_bg_resume = false;
  bool     enter_raw_stream = false;
  bool     exit_raw_stream = false;
  uint32_t request_baud_rate = 0U;  // 0 = unchanged; >0 = switch port baud AFTER ASCII ACK flush
};

class IProtocolAdapter {
 public:
  virtual ~IProtocolAdapter() = default;

  virtual const ProtocolDescriptor& descriptor() const = 0;

  // Case-sensitive lexical self-matcher (single source of truth; MUST NOT mutate case).
  virtual MatchResult matchLine(const char* line,
                                size_t len,
                                bool is_active_session,
                                PortId port) const = 0;

  virtual void reset() = 0;

  // Session lifecycle hooks (invoked on foreground session transitions; scratch_pool is zeroed).
  virtual void onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) {
    (void)port;
    (void)scratch_pool;
    (void)pool_bytes;
  }
  virtual void onSessionExit() {}

  virtual void handleLine(const LineContext& ctx, DispatchEffect& effect) = 0;
  virtual void onTick(uint32_t now_ms) { (void)now_ms; }

  // Extended tick hook allowing stateful/raw-stream adapters to request engine-level
  // transitions (e.g. exit_raw_stream, request_baud_rate fallback, or request_quiet).
  virtual void onTickEffect(uint32_t now_ms, DispatchEffect& effect) {
    onTick(now_ms);
    (void)effect;
  }

  // Reserved extension hooks (zero overhead when unused)
  virtual void onRawByte(PortId port, uint8_t byte, DispatchEffect& effect) {
    (void)port;
    (void)byte;
    (void)effect;
  }
  virtual void onPortHardwareError(PortId port, DispatchEffect& effect) {
    (void)port;
    (void)effect;
  }
  virtual void onPromiscuousFrame(const PromiscuousFrame& frame) { (void)frame; }

  // Engine & arbiter queries
  virtual bool isSessionActive() const { return false; }
  // Optional explicit owner port for port-pinned sessions (returns kC5cMaxPorts if port-agnostic)
  virtual PortId sessionPort() const { return kC5cMaxPorts; }
  virtual bool isRadioBusy() const { return false; }
  virtual bool wantsBackgroundRadio() const { return false; }
  virtual bool blocksIdleQuiet() const { return false; }
};

}  // namespace c5c
