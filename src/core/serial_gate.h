#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_board_config.h"

namespace c5c {

// 4-layer hardware & lexical ASCII line gate per transport port (protocol-agnostic).
// Guarantees:
//   1. Hardware UART framing/parity/overflow error discards the in-progress line.
//   2. Printable ASCII only (0x20..0x7E); any control/high byte discards the line.
//   3. Hard 240-byte line cap (aligned with Quartermaster PROTOCOL.md).
//   4. Case-preserving trim (leading/trailing ASCII space only; NEVER calls toUpperCase()).
//
// Protocol-specific lexical whitelists live solely inside each IProtocolAdapter::matchLine().
class LineAccumulator {
 public:
  LineAccumulator();

  void reset();
  void markHardwareError();

  // Feed one incoming byte.
  // Returns true when a clean, complete, non-empty line is ready in out_line.
  bool feedByte(uint8_t byte, char* out_line, size_t out_cap, size_t* out_len);

 private:
  char   buf_[kC5cMaxLineBytes + 1];
  size_t len_;
  bool   discard_;
};

}  // namespace c5c
