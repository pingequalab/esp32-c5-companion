#pragma once

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "c5c_board_config.h"
#include "c5c_hal.h"
#include "c5c_types.h"

namespace c5c {
namespace fmt {

inline bool strEq(const char* s, size_t len, const char* lit) {
  if (!s || !lit) return false;
  const size_t llen = strlen(lit);
  return len == llen && memcmp(s, lit, llen) == 0;
}

inline bool strEqZ(const char* s, const char* lit) {
  return s && lit && strcmp(s, lit) == 0;
}

inline bool strStartsWith(const char* s, size_t len, const char* prefix) {
  if (!s || !prefix) return false;
  const size_t plen = strlen(prefix);
  return len >= plen && memcmp(s, prefix, plen) == 0;
}

inline bool strStartsWithZ(const char* s, const char* prefix) {
  if (!s || !prefix) return false;
  return strncmp(s, prefix, strlen(prefix)) == 0;
}

// Strict unsigned base-10 integer parser (no signs, whitespace, or overflow)
inline bool parseStrictUint(const char* s, uint32_t* out) {
  if (!s || !out || *s == '\0') return false;
  uint32_t val = 0;
  for (const char* p = s; *p != '\0'; ++p) {
    if (*p < '0' || *p > '9') return false;
    const uint32_t digit = static_cast<uint32_t>(*p - '0');
    if (val > (0xFFFFFFFFUL - digit) / 10UL) return false;
    val = val * 10UL + digit;
  }
  *out = val;
  return true;
}

// Sanitize raw bytes into printable ASCII, replacing control/non-ASCII or forbidden chars with ' '
inline void sanitizeAscii(const uint8_t* src,
                          size_t src_len,
                          char* out,
                          size_t out_cap,
                          const char* forbidden = nullptr) {
  if (!out || out_cap == 0) return;
  if (!src || src_len == 0) {
    out[0] = '\0';
    return;
  }
  size_t pos = 0;
  for (size_t i = 0; i < src_len && (pos + 1) < out_cap; ++i) {
    const uint8_t c = src[i];
    bool bad = (c < 0x20U || c > 0x7EU);
    if (!bad && forbidden) {
      for (const char* f = forbidden; *f != '\0'; ++f) {
        if (static_cast<char>(c) == *f) {
          bad = true;
          break;
        }
      }
    }
    out[pos++] = bad ? ' ' : static_cast<char>(c);
  }
  out[pos] = '\0';
}

inline bool writeLineStr(ITransportHal& transport, PortId port, const char* s) {
  if (!s) return false;
  char buf[kC5cMaxLineBytes + 1];
  const size_t max_payload = kC5cMaxLineBytes - 1U;
  const size_t n = strnlen(s, max_payload);
  memcpy(buf, s, n);
  buf[n] = '\n';
  buf[n + 1U] = '\0';
  return transport.writeLinePort(port, buf, n + 1U);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 3, 4)))
#endif
inline bool writeLineFmt(ITransportHal& transport, PortId port, const char* format, ...) {
  if (!format) return false;
  char buf[kC5cMaxLineBytes + 1];
  va_list ap;
  va_start(ap, format);
  int n = vsnprintf(buf, kC5cMaxLineBytes, format, ap);
  va_end(ap);
  if (n < 0) return false;
  size_t len = static_cast<size_t>(n);
  if (len >= kC5cMaxLineBytes) {
    len = kC5cMaxLineBytes - 1U;
  }
  buf[len] = '\n';
  buf[len + 1U] = '\0';
  return transport.writeLinePort(port, buf, len + 1U);
}

}  // namespace fmt
}  // namespace c5c
