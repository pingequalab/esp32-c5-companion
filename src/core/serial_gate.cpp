#include "serial_gate.h"

#include <string.h>

namespace c5c {

LineAccumulator::LineAccumulator() : len_(0), discard_(false) {
  buf_[0] = '\0';
}

void LineAccumulator::reset() {
  len_ = 0;
  discard_ = false;
  buf_[0] = '\0';
}

void LineAccumulator::markHardwareError() {
  discard_ = true;
  len_ = 0;
  buf_[0] = '\0';
}

bool LineAccumulator::feedByte(uint8_t byte,
                               char* out_line,
                               size_t out_cap,
                               size_t* out_len) {
  if (byte == '\n') {
    if (!discard_ && len_ > 0) {
      // Trim leading/trailing ASCII spaces only (never change case)
      size_t start = 0;
      while (start < len_ && buf_[start] == ' ') {
        start++;
      }
      size_t end = len_;
      while (end > start && buf_[end - 1] == ' ') {
        end--;
      }
      const size_t clean_len = end - start;
      len_ = 0;
      discard_ = false;
      if (clean_len > 0 && out_line && out_cap > clean_len) {
        memcpy(out_line, buf_ + start, clean_len);
        out_line[clean_len] = '\0';
        if (out_len) *out_len = clean_len;
        return true;
      }
    }
    len_ = 0;
    discard_ = false;
    return false;
  }

  if (byte == '\r') {
    return false;
  }

  if (byte == '\t' || (byte >= 0x20U && byte <= 0x7EU)) {
    if (!discard_) {
      // Max 239 payload bytes + '\n' = 240 bytes total (Quartermaster PROTOCOL.md limit)
      if (len_ < (kC5cMaxLineBytes - 1U)) {
        buf_[len_++] = static_cast<char>(byte);
      } else {
        discard_ = true;
        len_ = 0;
      }
    }
    return false;
  }

  // Non-printable / framing noise -> discard entire line
  discard_ = true;
  len_ = 0;
  return false;
}

}  // namespace c5c
