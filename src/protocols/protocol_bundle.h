#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "../core/protocol_registry.h"
#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_board_config.h"
#include "../core/c5c_hal.h"
#include "../core/settings_store.h"

#if C5C_ENABLE_PROTO_EVIL
#include "proto_evil.h"
#endif

#if C5C_ENABLE_PROTO_QM
#include "proto_qm.h"
#endif

#if C5C_ENABLE_PROTO_PORKCHOP
#include "proto_porkchop.h"
#endif

#if C5C_ENABLE_PROTO_C5P
#include "proto_c5p.h"
#endif

#if C5C_ENABLE_PROTO_MARAUDER
#include "proto_marauder.h"
#endif

namespace c5c {

// Shared 32KB static scratch pool borrowed by mutually exclusive foreground session protocols.
struct alignas(8) SessionScratchPool {
  uint8_t bytes[kC5cSessionPoolBytes];

  void clear() { memset(bytes, 0, sizeof(bytes)); }
};
static_assert(sizeof(SessionScratchPool) == kC5cSessionPoolBytes,
              "SessionScratchPool must match kC5cSessionPoolBytes (32KB)");
static_assert(alignof(SessionScratchPool) >= 8,
              "SessionScratchPool must be at least 8-byte aligned");

// Compile-time selectable protocol bundle (zero dynamic heap allocation).
// Disabling any C5C_ENABLE_PROTO_* macro compiles out both RAM state and registration.
class ProtocolBundle {
 public:
  static constexpr uint32_t kCompiledProtoMask =
      0UL
#if C5C_ENABLE_PROTO_EVIL
      | (1UL << 0)
#endif
#if C5C_ENABLE_PROTO_QM
      | (1UL << 1)
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
      | (1UL << 2)
#endif
#if C5C_ENABLE_PROTO_C5P
      | (1UL << 3)
#endif
#if C5C_ENABLE_PROTO_MARAUDER
      | (1UL << 4)
#endif
      ;

  static constexpr size_t kCompiledProtoCount =
      0U
#if C5C_ENABLE_PROTO_EVIL
      + 1U
#endif
#if C5C_ENABLE_PROTO_QM
      + 1U
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
      + 1U
#endif
#if C5C_ENABLE_PROTO_C5P
      + 1U
#endif
#if C5C_ENABLE_PROTO_MARAUDER
      + 1U
#endif
      ;

  ProtocolBundle(RadioCore& radio,
                 ITransportHal& transport,
                 ISystemHal& sys,
                 RadioArbiter* arbiter = nullptr,
                 SettingsStore* settings = nullptr);

  // Register all compile-time enabled adapters into `registry`.
  void registerAll(ProtocolRegistry& registry);

  // Reset all compile-time enabled adapters.
  void resetAll();

  // Emit USB boot banner via Evil adapter when compiled in (no-op if disabled).
  void emitBootBannerUsb();

  // Generic lookup by ProtocolId (returns nullptr if protocol was compiled out).
  IProtocolAdapter* adapterById(ProtocolId id);
  const IProtocolAdapter* adapterById(ProtocolId id) const;

#if C5C_ENABLE_PROTO_EVIL
  ProtoEvil& evil() { return evil_; }
  const ProtoEvil& evil() const { return evil_; }
#endif

#if C5C_ENABLE_PROTO_QM
  ProtoQuartermaster& qm() { return qm_; }
  const ProtoQuartermaster& qm() const { return qm_; }
#endif

#if C5C_ENABLE_PROTO_PORKCHOP
  ProtoPorkchop& porkchop() { return porkchop_; }
  const ProtoPorkchop& porkchop() const { return porkchop_; }
#endif

#if C5C_ENABLE_PROTO_C5P
  ProtoC5Plus& c5p() { return c5p_; }
  const ProtoC5Plus& c5p() const { return c5p_; }
#endif

#if C5C_ENABLE_PROTO_MARAUDER
  ProtoMarauderLite& marauder() { return marauder_; }
  const ProtoMarauderLite& marauder() const { return marauder_; }
#endif

 private:
#if C5C_ENABLE_PROTO_EVIL
  ProtoEvil          evil_;
#endif
#if C5C_ENABLE_PROTO_QM
  ProtoQuartermaster qm_;
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
  ProtoPorkchop      porkchop_;
#endif
#if C5C_ENABLE_PROTO_C5P
  ProtoC5Plus        c5p_;
#endif
#if C5C_ENABLE_PROTO_MARAUDER
  ProtoMarauderLite  marauder_;
#endif
};

}  // namespace c5c
