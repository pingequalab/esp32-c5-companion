#pragma once

// =============================================================================
// C5+ v2.0 Binary Framing Codec (COBS + Little-Endian CRC-16/CCITT)
// License: CC0 1.0 Universal (Public Domain Dedication)
// Zero dynamic heap allocation; safe for 384KB no-PSRAM ESP32-C5 & C++17 host.
//
// Inner frame layout (before COBS encoding):
//   [0] MsgType    (1B)
//   [1] Flags      (1B)
//   [2] Seq        (1B)
//   [3] PayloadLen (1B, 0..246)
//   [4..4+Len-1]   Payload (0..246B)
//   [4+Len..5+Len] CRC16_LE (2B, CRC-16/CCITT-FALSE poly=0x1021 init=0xFFFF)
//
// Wire layout (after COBS + 0x00 delimiter):
//   Inner length <= 252 B -> COBS encoded <= 253 B -> +1B 0x00 delimiter <= 254 B.
// =============================================================================

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace c5c {
namespace c5pv2 {

static constexpr size_t kHeaderBytes        = 4U;
static constexpr size_t kCrcBytes           = 2U;
static constexpr size_t kMaxPayloadBytes    = 246U;
static constexpr size_t kMaxInnerBytes      = kHeaderBytes + kMaxPayloadBytes + kCrcBytes;  // 252
static constexpr size_t kMaxCobsBodyBytes   = kMaxInnerBytes + 1U;                          // 253
static constexpr size_t kMaxWireBytes       = kMaxCobsBodyBytes + 1U;                       // 254 (incl 0x00)
static constexpr size_t kSpecHistPayloadLen = 120U;
static constexpr size_t kSpecBins2gCount    = 13U;
static constexpr size_t kSpecBins5gCount    = 25U;

// Frame flags
static constexpr uint8_t kFlagMoreFrags = (1U << 0);
static constexpr uint8_t kFlagFragCont  = (1U << 1);

// Message types
enum class MsgType : uint8_t {
  Ping            = 0x01,
  Pong            = 0x02,
  Heartbeat       = 0x03,
  Ack             = 0x04,
  Err             = 0x05,
  CmdScanCfg      = 0x06,
  CmdStop         = 0x07,
  CmdQuiet        = 0x08,
  CmdSetCountry   = 0x09,

  ApNew           = 0x10,
  StaProbe        = 0x12,
  SpecHist        = 0x22,
  SniffEapol      = 0x31,

  TxArmReq        = 0xE0,
  TxArmChallenge  = 0xE1,
  TxArmConfirm    = 0xE2,
  TxRawFrame      = 0xE3,
};

// Error codes (carried in MSG_ERR payload[2])
enum class ErrCode : uint8_t {
  Ok          = 0x00,
  Busy        = 0x41,
  InvalidArg  = 0x42,
  DfsLockout  = 0x43,
  NotArmed    = 0x44,
  RateLimit   = 0x45,
  Unsupported = 0x46,
};

// Scan configuration modes for MSG_CMD_SCAN_CFG
enum class ScanCfgMode : uint8_t {
  Stop        = 0,
  FullK1      = 1,
  FastK3      = 2,
  PassiveOnly = 3,
  SniffCh     = 4,
};

// Band mask bits for MSG_CMD_SCAN_CFG
static constexpr uint8_t kBandMask2G = (1U << 0);
static constexpr uint8_t kBandMask5G = (1U << 1);

// Feature flag bits for MSG_CMD_SCAN_CFG
static constexpr uint8_t kScanCfgEmitSpecHist = (1U << 0);
static constexpr uint8_t kScanCfgEmitEapol    = (1U << 1);
static constexpr uint8_t kScanCfgEmitProbes   = (1U << 2);

// Sniff frame kind in MSG_SNIFF_EAPOL
enum class SniffKind : uint8_t {
  Eapol   = 1,
  Pmkid   = 2,
  MgmtRaw = 3,
};

// Heartbeat state_flags bits
static constexpr uint8_t kHbStateScanning = (1U << 0);
static constexpr uint8_t kHbStateSniffing = (1U << 1);
static constexpr uint8_t kHbStateTxArmed  = (1U << 2);
static constexpr uint8_t kHbStateFastK3   = (1U << 3);
static constexpr uint8_t kHbStatePassive  = (1U << 4);

struct DecodedFrame {
  MsgType  type;
  uint8_t  flags;
  uint8_t  seq;
  uint8_t  payload_len;
  uint8_t  payload[kMaxPayloadBytes];
};

// Little-endian helpers (alignment-safe)
inline uint16_t readLe16(const uint8_t* p) {
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                               (static_cast<uint16_t>(p[1]) << 8U));
}

inline uint32_t readLe32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8U) |
         (static_cast<uint32_t>(p[2]) << 16U) |
         (static_cast<uint32_t>(p[3]) << 24U);
}

inline void writeLe16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void writeLe32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
  p[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
  p[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

// CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000)
inline uint16_t crc16Ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFU;
  if (!data) return crc;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8U);
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1U);
      }
    }
  }
  return crc;
}

// Deterministic non-secret handshake tag preventing accidental TX arming from UART line noise.
// Computes FNV-1a 32-bit over ASCII "C5P-TX-ARM-V2" || nonce_le(4B).
inline uint32_t computeTxArmTag(uint32_t nonce) {
  static const uint8_t kSalt[] = {
      'C', '5', 'P', '-', 'T', 'X', '-', 'A', 'R', 'M', '-', 'V', '2'
  };
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < sizeof(kSalt); ++i) {
    h ^= static_cast<uint32_t>(kSalt[i]);
    h *= 16777619UL;
  }
  uint8_t nb[4];
  writeLe32(nb, nonce);
  for (size_t i = 0; i < 4U; ++i) {
    h ^= static_cast<uint32_t>(nb[i]);
    h *= 16777619UL;
  }
  return h;
}

// COBS encode (without trailing 0x00 delimiter).
// Returns encoded byte count, or 0 on invalid arguments / insufficient out_cap.
inline size_t cobsEncode(const uint8_t* in, size_t in_len, uint8_t* out, size_t out_cap) {
  if (!out || out_cap == 0U) return 0U;
  if (in_len > 0U && !in) return 0U;

  size_t read_idx  = 0U;
  size_t write_idx = 1U;
  size_t code_idx  = 0U;
  uint8_t code     = 1U;

  while (read_idx < in_len) {
    if (in[read_idx] == 0x00U) {
      out[code_idx] = code;
      code = 1U;
      code_idx = write_idx;
      if (write_idx >= out_cap) return 0U;
      write_idx++;
      read_idx++;
    } else {
      if (write_idx >= out_cap) return 0U;
      out[write_idx++] = in[read_idx++];
      code++;
      if (code == 0xFFU) {
        out[code_idx] = code;
        if (read_idx == in_len) {
          return write_idx;  // Exact 254 non-zero block at end of input needs no trailing code
        }
        code = 1U;
        code_idx = write_idx;
        if (write_idx >= out_cap) return 0U;
        write_idx++;
      }
    }
  }
  if (code_idx >= out_cap) return 0U;
  out[code_idx] = code;
  return write_idx;
}

// COBS decode (input MUST exclude trailing 0x00 delimiter).
// Returns decoded byte count (>0), or 0 on malformed/truncated input or overflow.
inline size_t cobsDecode(const uint8_t* in, size_t in_len, uint8_t* out, size_t out_cap) {
  if (!in || !out || in_len == 0U || out_cap == 0U) return 0U;

  size_t read_idx  = 0U;
  size_t write_idx = 0U;

  while (read_idx < in_len) {
    const uint8_t code = in[read_idx];
    if (code == 0x00U) {
      return 0U;  // Embedded zero forbidden in COBS body
    }
    read_idx++;
    const size_t copy_len = static_cast<size_t>(code - 1U);
    if (copy_len > (in_len - read_idx)) {
      return 0U;  // Truncated block
    }
    if (copy_len > (out_cap - write_idx)) {
      return 0U;  // Output overflow
    }
    for (size_t i = 0; i < copy_len; ++i) {
      const uint8_t b = in[read_idx++];
      if (b == 0x00U) {
        return 0U;  // Embedded zero forbidden
      }
      out[write_idx++] = b;
    }
    if (code < 0xFFU && read_idx < in_len) {
      if (write_idx >= out_cap) {
        return 0U;
      }
      out[write_idx++] = 0x00U;
    }
  }
  return write_idx;
}

// Build complete COBS-encoded wire frame including trailing 0x00 delimiter.
// Returns total wire length (<= kMaxWireBytes = 254), or 0 on error.
inline size_t encodeWireFrame(MsgType type,
                              uint8_t flags,
                              uint8_t seq,
                              const uint8_t* payload,
                              size_t payload_len,
                              uint8_t* wire_out,
                              size_t wire_cap) {
  if (!wire_out || payload_len > kMaxPayloadBytes) return 0U;
  if (payload_len > 0U && !payload) return 0U;

  uint8_t inner[kMaxInnerBytes];
  inner[0] = static_cast<uint8_t>(type);
  inner[1] = flags;
  inner[2] = seq;
  inner[3] = static_cast<uint8_t>(payload_len);
  if (payload_len > 0U) {
    memcpy(inner + kHeaderBytes, payload, payload_len);
  }
  const size_t body_len = kHeaderBytes + payload_len;
  const uint16_t crc = crc16Ccitt(inner, body_len);
  writeLe16(inner + body_len, crc);
  const size_t inner_len = body_len + kCrcBytes;

  if (wire_cap < 2U) return 0U;
  const size_t cobs_len = cobsEncode(inner, inner_len, wire_out, wire_cap - 1U);
  if (cobs_len == 0U || (cobs_len + 1U) > kMaxWireBytes) {
    return 0U;
  }
  wire_out[cobs_len] = 0x00U;
  return cobs_len + 1U;
}

// Decode a COBS frame body (excluding trailing 0x00 delimiter) and verify CRC-16 + length.
inline bool decodeCobsBody(const uint8_t* cobs_body, size_t body_len, DecodedFrame* out) {
  if (!cobs_body || !out || body_len == 0U || body_len > kMaxCobsBodyBytes) {
    return false;
  }

  uint8_t inner[kMaxInnerBytes];
  const size_t inner_len = cobsDecode(cobs_body, body_len, inner, sizeof(inner));
  if (inner_len < (kHeaderBytes + kCrcBytes) || inner_len > kMaxInnerBytes) {
    return false;
  }

  const uint8_t payload_len = inner[3];
  if (payload_len > kMaxPayloadBytes) {
    return false;
  }
  const size_t expected_len = kHeaderBytes + static_cast<size_t>(payload_len) + kCrcBytes;
  if (inner_len != expected_len) {
    return false;
  }

  const uint16_t rx_crc = readLe16(inner + kHeaderBytes + payload_len);
  const uint16_t calc_crc = crc16Ccitt(inner, kHeaderBytes + payload_len);
  if (rx_crc != calc_crc) {
    return false;
  }

  out->type = static_cast<MsgType>(inner[0]);
  out->flags = inner[1];
  out->seq = inner[2];
  out->payload_len = payload_len;
  if (payload_len > 0U) {
    memcpy(out->payload, inner + kHeaderBytes, payload_len);
  }
  return true;
}

}  // namespace c5pv2
}  // namespace c5c
