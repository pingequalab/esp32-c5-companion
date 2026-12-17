#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_board_config.h"
#include "c5c_protocol.h"

namespace c5c {

// Fixed-capacity, priority-ordered protocol plugin registry (zero heap allocation).
class ProtocolRegistry {
 public:
  ProtocolRegistry();

  void clear();

  // Register a protocol adapter sorted by ascending descriptor().priority.
  // Rejects nullptr, empty slug, ProtocolId::None, duplicate id, or full table.
  bool registerAdapter(IProtocolAdapter* adapter);

  size_t count() const { return count_; }
  IProtocolAdapter* at(size_t index) const;
  IProtocolAdapter* findById(ProtocolId id) const;

  // Find the first enabled adapter matching line (strict case-sensitive).
  IProtocolAdapter* findMatch(const char* line,
                              size_t len,
                              ProtocolId active_session_id,
                              PortId port,
                              uint32_t disabled_proto_mask,
                              MatchResult* out_match = nullptr) const;

  // Diagnostic/test helper: count how many enabled adapters match a line (must be <=1 for zero collision).
  size_t countMatches(const char* line,
                      size_t len,
                      ProtocolId active_session_id,
                      PortId port,
                      uint32_t disabled_proto_mask) const;

  static bool isEnabled(const ProtocolDescriptor& desc, uint32_t disabled_proto_mask);

 private:
  IProtocolAdapter* slots_[kC5cMaxProtocols];
  size_t            count_;
};

}  // namespace c5c
