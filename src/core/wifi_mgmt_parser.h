#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "c5c_types.h"

namespace c5c {

enum class MgmtSubtype : uint8_t {
  Other     = 0,
  ProbeReq  = 4,
  ProbeResp = 5,
  Beacon    = 8,
};

struct ParsedMgmtFrame {
  MgmtSubtype subtype;
  uint8_t     src_mac[6];   // 802.11 addr2 (Transmitter / STA for Probe Request)
  uint8_t     bssid[6];     // 802.11 addr3 (BSSID for Beacon / Probe Response)
  uint8_t     ssid[32];
  uint8_t     ssid_len;
  bool        has_ssid_ie;
  bool        ssid_hidden;  // true if no SSID IE, length == 0, or all-zero bytes
  uint8_t     ds_channel;   // IE 3 DS Parameter Set (0 if absent or out-of-range)
};

// Bounds-checked, zero-heap IEEE 802.11 management frame parser for Beacon (0x80),
// Probe Request (0x40), and Probe Response (0x50).
// Returns false on null/truncated/non-management or unsupported subtype frames.
inline bool parseMgmtBeaconOrProbe(const uint8_t* payload,
                                   size_t payload_len,
                                   ParsedMgmtFrame* out) {
  if (!payload || !out || payload_len < 24U) {
    return false;
  }

  // IEEE 802.11 Frame Control Byte 0:
  //   bits[1:0] = Protocol Version (must be 0)
  //   bits[3:2] = Type (0 = Management)
  //   bits[7:4] = Subtype (4 = ProbeReq, 5 = ProbeResp, 8 = Beacon)
  const uint8_t fc0 = payload[0];
  if ((fc0 & 0x0FU) != 0x00U) {
    return false;
  }

  const uint8_t sub = static_cast<uint8_t>((fc0 >> 4U) & 0x0FU);
  size_t ie_offset = 0U;
  MgmtSubtype parsed_sub = MgmtSubtype::Other;

  if (sub == 0x08U) {
    if (payload_len < 36U) return false;  // 24B MAC hdr + 12B Beacon fixed params
    parsed_sub = MgmtSubtype::Beacon;
    ie_offset = 36U;
  } else if (sub == 0x04U) {
    parsed_sub = MgmtSubtype::ProbeReq;
    ie_offset = 24U;
  } else if (sub == 0x05U) {
    if (payload_len < 36U) return false;  // 24B MAC hdr + 12B ProbeResp fixed params
    parsed_sub = MgmtSubtype::ProbeResp;
    ie_offset = 36U;
  } else {
    return false;
  }

  memset(out, 0, sizeof(*out));
  out->subtype = parsed_sub;
  memcpy(out->src_mac, payload + 10U, 6U);  // addr2
  memcpy(out->bssid, payload + 16U, 6U);    // addr3
  out->ssid_hidden = true;

  size_t pos = ie_offset;
  while (pos + 2U <= payload_len) {
    const uint8_t ie_id = payload[pos];
    const uint8_t ie_len = payload[pos + 1U];
    pos += 2U;

    // Subtraction-based guard avoids unsigned wrap on malformed ie_len
    if (static_cast<size_t>(ie_len) > (payload_len - pos)) {
      break;
    }

    if (ie_id == 0U && !out->has_ssid_ie) {
      out->has_ssid_ie = true;
      const size_t copy_len = (ie_len <= 32U) ? static_cast<size_t>(ie_len) : 32U;
      if (copy_len > 0U) {
        memcpy(out->ssid, payload + pos, copy_len);
      }
      out->ssid_len = static_cast<uint8_t>(copy_len);

      bool all_zero = (copy_len == 0U);
      if (!all_zero) {
        all_zero = true;
        for (size_t i = 0; i < copy_len; ++i) {
          if (out->ssid[i] != 0U) {
            all_zero = false;
            break;
          }
        }
      }
      out->ssid_hidden = all_zero;
    } else if (ie_id == 3U && ie_len == 1U && out->ds_channel == 0U) {
      const uint8_t ch = payload[pos];
      if (isChannel2g(ch) || isChannel5g(ch)) {
        out->ds_channel = ch;
      }
    }

    pos += static_cast<size_t>(ie_len);
  }

  return true;
}

}  // namespace c5c
