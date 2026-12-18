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

// O(1) bounds-checked IEEE 802.11 Data EAPOL (EtherType 0x888E) detector.
// Dynamically skips 24B base header, optional 6B Address4 (ToDS&FromDS), optional 2B QoS,
// and optional 4B HT-Control (Order bit on QoS Data), then matches LLC/SNAP 0x888E.
// Rejects encrypted data frames (Protected bit set) and Null/CF-Poll Data subtypes.
inline bool isEapolDataFrame(const uint8_t* payload,
                             size_t payload_len,
                             size_t* out_eapol_offset = nullptr) {
  if (!payload || payload_len < 36U) {
    return false;
  }
  const uint8_t fc0 = payload[0];
  const uint8_t fc1 = payload[1];

  // Protocol Version == 0, Type == 2 (Data: bits[3:2] == 0b10 -> 0x08)
  if ((fc0 & 0x0FU) != 0x08U) {
    return false;
  }
  // Reject Protected (encrypted) frames; EAPOL handshakes are sent unencrypted
  if ((fc1 & 0x40U) != 0x00U) {
    return false;
  }
  // Reject Null-data subtypes (bit6 = 0x40 set on subtypes 4..7 and 12..15)
  const uint8_t sub = static_cast<uint8_t>((fc0 >> 4U) & 0x0FU);
  if ((sub & 0x04U) != 0x00U) {
    return false;
  }

  size_t hdr_len = 24U;
  // 4-Address WDS frame when ToDS (bit0) and FromDS (bit1) are both set
  if ((fc1 & 0x03U) == 0x03U) {
    hdr_len += 6U;
  }
  // QoS Data (bit3 of subtype == 1 -> subtypes 8..11)
  const bool is_qos = (sub & 0x08U) != 0x00U;
  if (is_qos) {
    hdr_len += 2U;
    // HT-Control field present when Order bit (fc1 bit7) is set on QoS Data
    if ((fc1 & 0x80U) != 0x00U) {
      hdr_len += 4U;
    }
  }

  // Require 8B LLC/SNAP + at least 4B 802.1X EAPOL header
  if (payload_len < hdr_len + 12U) {
    return false;
  }

  const uint8_t* llc = payload + hdr_len;
  // Standard LLC/SNAP header for 802.1X EAPOL: AA AA 03 00 00 00 88 8E
  if (llc[0] != 0xAAU || llc[1] != 0xAAU || llc[2] != 0x03U ||
      llc[3] != 0x00U || llc[4] != 0x00U || llc[5] != 0x00U ||
      llc[6] != 0x88U || llc[7] != 0x8EU) {
    return false;
  }

  if (out_eapol_offset) {
    *out_eapol_offset = hdr_len + 8U;
  }
  return true;
}

// Validate raw 802.11 frame header before esp_wifi_80211_tx():
// Must be 24..242 bytes, Protocol Version 0, Protected == 0,
// and either a Management frame (Type 0) or non-QoS Data frame (Type 2, bit7 == 0).
inline bool validateRawTxFrameHeader(const uint8_t* frame, size_t len) {
  if (!frame || len < 24U || len > 242U) {
    return false;
  }
  const uint8_t fc0 = frame[0];
  const uint8_t fc1 = frame[1];
  if ((fc0 & 0x03U) != 0x00U) {
    return false;  // Protocol version must be 0
  }
  if ((fc1 & 0x40U) != 0x00U) {
    return false;  // Encrypted frames are rejected by esp_wifi_80211_tx()
  }
  const uint8_t frame_type = static_cast<uint8_t>((fc0 >> 2U) & 0x03U);
  if (frame_type == 0x00U) {
    return true;  // Management frame (Beacon / Probe / Deauth / Disassoc / Auth / Action)
  }
  if (frame_type == 0x02U) {
    const uint8_t sub = static_cast<uint8_t>((fc0 >> 4U) & 0x0FU);
    return (sub & 0x08U) == 0x00U;  // Non-QoS Data only
  }
  return false;
}

}  // namespace c5c
