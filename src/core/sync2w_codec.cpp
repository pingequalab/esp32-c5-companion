// SPDX-License-Identifier: MIT
#include "sync2w_codec.h"

#include <stdio.h>
#include <string.h>

namespace c5c {

namespace {

static int parseHexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

}  // namespace

Sync2WireCodec::Sync2WireCodec()
    : tx_head_(0U),
      tx_tail_(0U),
      tx_count_(0U),
      rx_head_(0U),
      rx_tail_(0U),
      rx_count_(0U),
      active_frame_has_data_(false),
      active_frame_is_ack_only_(false),
      active_frame_is_empty_(true),
      active_frame_clocked_(false),
      tx_seq_(0U),
      rx_ack_seq_(0xFFU),
      has_rx_ack_seq_(false),
      ack_dirty_(false),
      dl_err_flag_(false),
      dl_dup_flag_(false),
      data_ack_armed_(false),
      exit_pulse_streak_(0U),
      state_(Sync2wState::UplinkSpi),
      exit_requested_(false),
      in_high_(false),
      dirty_pulse_(false),
      has_last_fall_(false),
      has_cur_low_gap_(false),
      rise_us_(0ULL),
      last_fall_us_(0ULL),
      cur_low_gap_us_(0ULL),
      last_edge_us_(0ULL),
      last_frame_activity_us_(0ULL),
      dl_bit_count_(0U),
      dl_byte_count_(0U),
      dl_cur_byte_(0U),
      dl_malformed_(false),
      tx_frames_acked_(0U),
      tx_frames_retried_(0U),
      dl_frames_ok_(0U),
      dl_frames_dup_(0U),
      dl_frames_err_(0U),
      dl_restarts_(0U),
      coalesced_glitches_(0U),
      resync_count_(0U) {
  for (size_t i = 0U; i < kC5cSync2wFrameBytes; ++i) {
    active_tx_frame_[i] = 0U;
  }
  for (size_t i = 0U; i < kC5cSync2wMaxDlFrameBytes; ++i) {
    dl_buf_[i] = 0U;
  }
}

void Sync2WireCodec::reset(uint64_t now_us) {
  tx_head_ = 0U;
  tx_tail_ = 0U;
  tx_count_ = 0U;
  rx_head_ = 0U;
  rx_tail_ = 0U;
  rx_count_ = 0U;

  tx_seq_ = 0U;
  rx_ack_seq_ = 0xFFU;
  has_rx_ack_seq_ = false;
  ack_dirty_ = false;
  dl_err_flag_ = false;
  dl_dup_flag_ = false;
  data_ack_armed_ = false;
  exit_pulse_streak_ = 0U;

  state_ = Sync2wState::UplinkSpi;
  exit_requested_ = false;
  in_high_ = false;
  dirty_pulse_ = false;
  has_last_fall_ = false;
  has_cur_low_gap_ = false;
  rise_us_ = now_us;
  last_fall_us_ = now_us;
  cur_low_gap_us_ = 0ULL;
  last_edge_us_ = now_us;
  last_frame_activity_us_ = now_us;

  resetDownlinkBufferIsr();

  tx_frames_acked_ = 0U;
  tx_frames_retried_ = 0U;
  dl_frames_ok_ = 0U;
  dl_frames_dup_ = 0U;
  dl_frames_err_ = 0U;
  dl_restarts_ = 0U;
  coalesced_glitches_ = 0U;
  resync_count_ = 0U;

  loadEmptyFrameIsr();
}

C5C_SYNC2W_IRAM uint16_t Sync2WireCodec::crc16Ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFU;
  if (!data) {
    return crc;
  }
  for (size_t i = 0U; i < len; ++i) {
    uint8_t x = static_cast<uint8_t>((crc >> 8U) ^ data[i]);
    x ^= static_cast<uint8_t>(x >> 4U);
    crc = static_cast<uint16_t>((crc << 8U) ^
                                (static_cast<uint16_t>(x) << 12U) ^
                                (static_cast<uint16_t>(x) << 5U) ^
                                static_cast<uint16_t>(x));
  }
  return crc;
}

uint8_t Sync2WireCodec::computeNmeaXor(const char* data, size_t len) {
  uint8_t x = 0U;
  if (!data) return 0U;
  for (size_t i = 0U; i < len; ++i) {
    x ^= static_cast<uint8_t>(data[i]);
  }
  return x;
}

Sync2wCmdParse Sync2WireCodec::parseControlCommand(const char* line,
                                                   size_t len,
                                                   uint8_t* out_mode) {
  if (!line || len < 7U || memcmp(line, "#SYNC2W", 7U) != 0) {
    return Sync2wCmdParse::NotSync2w;
  }
  // Must be exact "#SYNC2W" token followed by end, ',' or '*'
  if (len > 7U && line[7] != ',' && line[7] != '*') {
    return Sync2wCmdParse::NotSync2w;
  }

  // Strict 4-layer gate requires exact "#SYNC2W,<0|1>*<HH>" (length 12, mandatory *HH checksum)
  const char* star = nullptr;
  for (size_t i = 1U; i < len; ++i) {
    if (line[i] == '*') {
      if (star != nullptr) {
        return Sync2wCmdParse::InvalidChecksum;
      }
      star = line + i;
    }
  }
  if (!star) {
    return Sync2wCmdParse::InvalidChecksum;
  }
  const size_t star_pos = static_cast<size_t>(star - line);
  if ((star_pos + 3U) != len) {
    return Sync2wCmdParse::InvalidChecksum;
  }
  const int hi = parseHexNibble(line[star_pos + 1U]);
  const int lo = parseHexNibble(line[star_pos + 2U]);
  if (hi < 0 || lo < 0) {
    return Sync2wCmdParse::InvalidChecksum;
  }
  const uint8_t got_xor = static_cast<uint8_t>((hi << 4) | lo);
  const uint8_t expected_xor = computeNmeaXor(line + 1U, star_pos - 1U);
  if (got_xor != expected_xor) {
    return Sync2wCmdParse::InvalidChecksum;
  }

  // Exact body between '#' and '*' must be "SYNC2W,0" or "SYNC2W,1" (8 bytes -> star_pos == 9)
  if (star_pos != 9U || line[7] != ',') {
    return Sync2wCmdParse::InvalidArg;
  }
  if (line[8] == '1') {
    if (out_mode) *out_mode = 1U;
    return Sync2wCmdParse::Valid;
  }
  if (line[8] == '0') {
    if (out_mode) *out_mode = 0U;
    return Sync2wCmdParse::Valid;
  }
  return Sync2wCmdParse::InvalidArg;
}

size_t Sync2WireCodec::formatAckLine(char* out,
                                     size_t out_cap,
                                     const char* status,
                                     const char* detail) {
  if (!out || out_cap < 16U || !status || !detail) {
    return 0U;
  }
  char body[80];
  const int bn = snprintf(body, sizeof(body), "A,0,SYNC2W,%s,%s", status, detail);
  if (bn <= 0 || static_cast<size_t>(bn) >= sizeof(body)) {
    return 0U;
  }
  const size_t blen = static_cast<size_t>(bn);
  const uint8_t x = computeNmeaXor(body, blen);
  // "@" + body + "*HH\n" + '\0'
  if (out_cap < (blen + 6U)) {
    return 0U;
  }
  out[0] = '@';
  memcpy(out + 1U, body, blen);
  snprintf(out + 1U + blen, 5U, "*%02X\n", static_cast<unsigned>(x));
  return 1U + blen + 4U;
}

size_t Sync2WireCodec::encodeDownlinkFrame(uint8_t dl_seq,
                                           const uint8_t* payload,
                                           size_t len,
                                           uint8_t* out_frame,
                                           size_t out_cap) {
  if (!out_frame || len > kC5cSync2wMaxDlPayload) {
    return 0U;
  }
  if (len > 0U && !payload) {
    return 0U;
  }
  const size_t total = 3U + len + 2U;
  if (out_cap < total) {
    return 0U;
  }
  out_frame[0] = kC5cSync2wDownlinkMagic;
  out_frame[1] = dl_seq;
  out_frame[2] = static_cast<uint8_t>(len);
  for (size_t i = 0U; i < len; ++i) {
    out_frame[3U + i] = payload[i];
  }
  const uint16_t crc = crc16Ccitt(out_frame, 3U + len);
  out_frame[3U + len] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  out_frame[4U + len] = static_cast<uint8_t>(crc & 0xFFU);
  return total;
}

bool Sync2WireCodec::decodeUplinkFrame(const uint8_t frame[kC5cSync2wFrameBytes],
                                       Sync2wUplinkMeta* out_meta) {
  if (!frame || !out_meta) {
    return false;
  }
  Sync2wUplinkMeta m{};
  m.magic = frame[0];
  if (m.magic == kC5cSync2wEmptyMagic) {
    m.is_empty_fast = true;
    m.crc_ok = true;
    *out_meta = m;
    return true;
  }
  if (m.magic != kC5cSync2wUplinkMagic) {
    *out_meta = m;
    return false;
  }
  m.version = static_cast<uint8_t>((frame[1] >> 4U) & 0x0FU);
  m.flags = static_cast<uint8_t>(frame[1] & 0x0FU);
  m.tx_seq = frame[2];
  m.rx_ack_seq = frame[3];
  m.payload_len = frame[4];

  const uint16_t expected_crc = crc16Ccitt(frame, kC5cSync2wFrameBytes - 2U);
  const uint16_t got_crc = static_cast<uint16_t>(
      (static_cast<uint16_t>(frame[kC5cSync2wFrameBytes - 2U]) << 8U) |
      static_cast<uint16_t>(frame[kC5cSync2wFrameBytes - 1U]));
  m.crc_ok = (m.version == kC5cSync2wProtoVer) &&
             (m.payload_len <= kC5cSync2wMaxTxPayload) &&
             (got_crc == expected_crc);
  *out_meta = m;
  return m.crc_ok;
}

bool Sync2WireCodec::enqueueTxAtomic(const uint8_t* data, size_t len) {
  if (len == 0U) {
    return true;
  }
  if (!data || len > (kC5cSync2wTxRingCap - tx_count_)) {
    return false;
  }
  const size_t mask = kC5cSync2wTxRingCap - 1U;
  for (size_t i = 0U; i < len; ++i) {
    tx_ring_[tx_head_] = data[i];
    tx_head_ = (tx_head_ + 1U) & mask;
  }
  tx_count_ += len;
  return true;
}

int Sync2WireCodec::dequeueRxByte() {
  if (rx_count_ == 0U) {
    return -1;
  }
  const uint8_t b = rx_ring_[rx_tail_];
  rx_tail_ = (rx_tail_ + 1U) & (kC5cSync2wRxRingCap - 1U);
  rx_count_--;
  return static_cast<int>(b);
}

C5C_SYNC2W_IRAM uint8_t Sync2WireCodec::buildVerFlagsIsr() const {
  uint8_t vf = static_cast<uint8_t>((kC5cSync2wProtoVer & 0x0FU) << 4U);
  if (tx_count_ > 0U) {
    vf |= kSync2wFlagMoreTx;
  }
  if ((kC5cSync2wRxRingCap - rx_count_) < kC5cSync2wMaxDlPayload) {
    vf |= kSync2wFlagRxFull;
  }
  if (dl_err_flag_) {
    vf |= kSync2wFlagDlErr;
  }
  if (dl_dup_flag_) {
    vf |= kSync2wFlagDlDup;
  }
  return vf;
}

C5C_SYNC2W_IRAM void Sync2WireCodec::writeUplinkCrcIsr() {
  const uint16_t crc = crc16Ccitt(active_tx_frame_, kC5cSync2wFrameBytes - 2U);
  active_tx_frame_[kC5cSync2wFrameBytes - 2U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  active_tx_frame_[kC5cSync2wFrameBytes - 1U] = static_cast<uint8_t>(crc & 0xFFU);
}

C5C_SYNC2W_IRAM void Sync2WireCodec::loadEmptyFrameIsr() {
  // Volatile write loop guarantees -O2 never lowers this into a Flash-resident memset() call.
  volatile uint8_t* dst = active_tx_frame_;
  for (size_t i = 0U; i < kC5cSync2wFrameBytes; ++i) {
    dst[i] = kC5cSync2wEmptyMagic;
  }
  active_frame_has_data_ = false;
  active_frame_is_ack_only_ = false;
  active_frame_is_empty_ = true;
  active_frame_clocked_ = false;
}

C5C_SYNC2W_IRAM void Sync2WireCodec::prepareNextTxFrameIsr() {
  if (tx_count_ > 0U) {
    const size_t mask = kC5cSync2wTxRingCap - 1U;
    const size_t n = (tx_count_ > kC5cSync2wMaxTxPayload) ? kC5cSync2wMaxTxPayload : tx_count_;
    active_tx_frame_[0] = kC5cSync2wUplinkMagic;
    active_tx_frame_[2] = tx_seq_;
    active_tx_frame_[3] = rx_ack_seq_;
    active_tx_frame_[4] = static_cast<uint8_t>(n);
    for (size_t i = 0U; i < n; ++i) {
      active_tx_frame_[5U + i] = tx_ring_[tx_tail_];
      tx_tail_ = (tx_tail_ + 1U) & mask;
    }
    tx_count_ -= n;
    volatile uint8_t* pad = active_tx_frame_;
    for (size_t i = n; i < kC5cSync2wMaxTxPayload; ++i) {
      pad[5U + i] = 0U;
    }
    // Compute ver_flags AFTER popping n bytes so FLAG_MORE_TX accurately reflects remaining TX data
    active_tx_frame_[1] = buildVerFlagsIsr();
    writeUplinkCrcIsr();
    active_frame_has_data_ = true;
    active_frame_is_ack_only_ = false;
    active_frame_is_empty_ = false;
    active_frame_clocked_ = false;
    return;
  }

  if (ack_dirty_ || dl_err_flag_ || dl_dup_flag_) {
    active_tx_frame_[0] = kC5cSync2wUplinkMagic;
    active_tx_frame_[1] = buildVerFlagsIsr();
    active_tx_frame_[2] = tx_seq_;
    active_tx_frame_[3] = rx_ack_seq_;
    active_tx_frame_[4] = 0U;
    volatile uint8_t* pad = active_tx_frame_;
    for (size_t i = 0U; i < kC5cSync2wMaxTxPayload; ++i) {
      pad[5U + i] = 0U;
    }
    writeUplinkCrcIsr();
    active_frame_has_data_ = false;
    active_frame_is_ack_only_ = true;
    active_frame_is_empty_ = false;
    active_frame_clocked_ = false;
    return;
  }

  loadEmptyFrameIsr();
}

C5C_SYNC2W_IRAM void Sync2WireCodec::refreshActiveHeaderFlagsIsr() {
  if (active_frame_has_data_) {
    // Keep in-flight payload & tx_seq intact while piggybacking the latest rx_ack_seq & flags
    active_tx_frame_[1] = buildVerFlagsIsr();
    active_tx_frame_[3] = rx_ack_seq_;
    writeUplinkCrcIsr();
    active_frame_clocked_ = false;
    return;
  }
  // Empty or prior ack-only frame: rebuild so fresh TX bytes or updated rx_ack_seq take effect
  prepareNextTxFrameIsr();
}

C5C_SYNC2W_IRAM void Sync2WireCodec::resetDownlinkBufferIsr() {
  dl_bit_count_ = 0U;
  dl_byte_count_ = 0U;
  dl_cur_byte_ = 0U;
  dl_malformed_ = false;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::resyncToUplinkIsr() {
  resync_count_++;
  resetDownlinkBufferIsr();
  state_ = Sync2wState::UplinkSpi;
  refreshActiveHeaderFlagsIsr();
  return Sync2wEdgeAction::ReloadTxFrame;
}

C5C_SYNC2W_IRAM void Sync2WireCodec::commitDownlinkIsr() {
  if (dl_malformed_ || dl_bit_count_ < 40U || (dl_bit_count_ & 7U) != 0U) {
    dl_err_flag_ = true;
    dl_dup_flag_ = false;
    ack_dirty_ = true;
    dl_frames_err_++;
    return;
  }

  const uint8_t magic = dl_buf_[0];
  const uint8_t dl_seq = dl_buf_[1];
  const uint8_t payload_len = dl_buf_[2];
  const uint16_t expected_bytes = static_cast<uint16_t>(5U + payload_len);
  if (magic != kC5cSync2wDownlinkMagic ||
      payload_len > kC5cSync2wMaxDlPayload ||
      static_cast<uint16_t>(dl_byte_count_) != expected_bytes) {
    dl_err_flag_ = true;
    dl_dup_flag_ = false;
    ack_dirty_ = true;
    dl_frames_err_++;
    return;
  }

  const size_t crc_off = static_cast<size_t>(3U + payload_len);
  const uint16_t expected_crc = crc16Ccitt(dl_buf_, crc_off);
  const uint16_t got_crc = static_cast<uint16_t>(
      (static_cast<uint16_t>(dl_buf_[crc_off]) << 8U) |
      static_cast<uint16_t>(dl_buf_[crc_off + 1U]));
  if (got_crc != expected_crc) {
    dl_err_flag_ = true;
    dl_dup_flag_ = false;
    ack_dirty_ = true;
    dl_frames_err_++;
    return;
  }

  // Idempotent duplicate check (host missed our rx_ack_seq and resent the same dl_seq)
  if (has_rx_ack_seq_ && dl_seq == rx_ack_seq_) {
    dl_err_flag_ = false;
    dl_dup_flag_ = true;
    ack_dirty_ = true;
    dl_frames_dup_++;
    return;
  }

  // Atomic RX ring backpressure check: never write partial downlink payload
  if (static_cast<size_t>(payload_len) > (kC5cSync2wRxRingCap - rx_count_)) {
    dl_err_flag_ = false;
    dl_dup_flag_ = false;
    ack_dirty_ = true;
    return;
  }

  const size_t mask = kC5cSync2wRxRingCap - 1U;
  for (uint8_t i = 0U; i < payload_len; ++i) {
    rx_ring_[rx_head_] = dl_buf_[3U + i];
    rx_head_ = (rx_head_ + 1U) & mask;
  }
  rx_count_ += static_cast<size_t>(payload_len);

  rx_ack_seq_ = dl_seq;
  has_rx_ack_seq_ = true;
  dl_err_flag_ = false;
  dl_dup_flag_ = false;
  ack_dirty_ = true;
  dl_frames_ok_++;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::handleUplinkPulseIsr(uint64_t pulse_us,
                                                                      uint64_t now_us,
                                                                      bool ack_gap_ok) {
  if (pulse_us < kC5cSync2wClkMaxUs) {
    // Record that at least one SPI clock pulse shifted bits out of the currently loaded frame.
    active_frame_clocked_ = true;
    return Sync2wEdgeAction::None;
  }

  if (pulse_us >= kC5cSync2wAckMinUs && pulse_us <= kC5cSync2wAckMaxUs) {
    last_frame_activity_us_ = now_us;
    if (active_frame_has_data_) {
      // SYNC-2W v2 dual-pulse ACK_DATA (2x 160..340 us, low gap 15..250 us):
      // - First pulse (after at least one SPI clock bit) arms data_ack_armed_ and immediately
      //   reloads the original data frame at bit 0 so an over-window preemption gap never shifts
      //   out a depleted 0x00 false-empty frame.
      // - Second pulse arriving within 15..250 us advances tx_seq_ and loads the next frame.
      if (ack_gap_ok) {
        tx_seq_ = static_cast<uint8_t>(tx_seq_ + 1U);
        tx_frames_acked_++;
        ack_dirty_ = false;
        dl_err_flag_ = false;
        dl_dup_flag_ = false;
        prepareNextTxFrameIsr();
        return Sync2wEdgeAction::ReloadTxFrame;
      }
      if (active_frame_clocked_) {
        data_ack_armed_ = true;
      }
      refreshActiveHeaderFlagsIsr();
      return Sync2wEdgeAction::ReloadTxFrame;
    }

    // Empty (0x00) and ACK-only (0xA5, len=0) frames stay single-pulse ACK
    if (!active_frame_is_empty_) {
      if (!active_frame_clocked_) {
        refreshActiveHeaderFlagsIsr();
        return Sync2wEdgeAction::ReloadTxFrame;
      }
      ack_dirty_ = false;
      dl_err_flag_ = false;
      dl_dup_flag_ = false;
    }
    prepareNextTxFrameIsr();
    return Sync2wEdgeAction::ReloadTxFrame;
  }

  if (pulse_us >= kC5cSync2wEnterDlMinUs && pulse_us <= kC5cSync2wEnterDlMaxUs) {
    last_frame_activity_us_ = now_us;
    state_ = Sync2wState::DownlinkPwm;
    resetDownlinkBufferIsr();
    return Sync2wEdgeAction::EnterDownlink;
  }

  if (pulse_us >= kC5cSync2wNakMinUs && pulse_us <= kC5cSync2wNakMaxUs) {
    last_frame_activity_us_ = now_us;
    tx_frames_retried_++;
    // Keep in-flight data frame & tx_seq intact; if currently empty, opportunistically prime
    refreshActiveHeaderFlagsIsr();
    return Sync2wEdgeAction::ReloadTxFrame;
  }

  // Guard band between windows -> ignore (data_ack_armed_ already cleared by onClockEdgeIsr)
  return Sync2wEdgeAction::None;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::handleDownlinkPulseIsr(uint64_t pulse_us,
                                                                        uint64_t now_us) {
  if (pulse_us >= kC5cSync2wDlBit0MinUs && pulse_us <= kC5cSync2wDlBit0MaxUs) {
    if (!dl_malformed_) {
      if (dl_byte_count_ >= kC5cSync2wMaxDlFrameBytes) {
        dl_malformed_ = true;
      } else {
        dl_cur_byte_ = static_cast<uint8_t>(dl_cur_byte_ << 1U);
        dl_bit_count_++;
        if ((dl_bit_count_ & 7U) == 0U) {
          dl_buf_[dl_byte_count_++] = dl_cur_byte_;
          dl_cur_byte_ = 0U;
        }
      }
    }
    return Sync2wEdgeAction::None;
  }

  if (pulse_us >= kC5cSync2wDlBit1MinUs && pulse_us <= kC5cSync2wDlBit1MaxUs) {
    if (!dl_malformed_) {
      if (dl_byte_count_ >= kC5cSync2wMaxDlFrameBytes) {
        dl_malformed_ = true;
      } else {
        dl_cur_byte_ = static_cast<uint8_t>((dl_cur_byte_ << 1U) | 1U);
        dl_bit_count_++;
        if ((dl_bit_count_ & 7U) == 0U) {
          dl_buf_[dl_byte_count_++] = dl_cur_byte_;
          dl_cur_byte_ = 0U;
        }
      }
    }
    return Sync2wEdgeAction::None;
  }

  if (pulse_us >= kC5cSync2wAckMinUs && pulse_us <= kC5cSync2wAckMaxUs) {
    // COMMIT pulse: validate, deduplicate, enqueue RX, refresh uplink frame with new rx_ack_seq
    last_frame_activity_us_ = now_us;
    commitDownlinkIsr();
    resetDownlinkBufferIsr();
    state_ = Sync2wState::UplinkSpi;
    refreshActiveHeaderFlagsIsr();
    return Sync2wEdgeAction::ReloadTxFrame;
  }

  if (pulse_us >= kC5cSync2wEnterDlMinUs && pulse_us <= kC5cSync2wEnterDlMaxUs) {
    // RESTART_DOWNLINK: host detected OS preemption mid-frame and resets RX bit accumulator
    last_frame_activity_us_ = now_us;
    resetDownlinkBufferIsr();
    dl_restarts_++;
    return Sync2wEdgeAction::None;
  }

  if (pulse_us >= kC5cSync2wNakMinUs && pulse_us <= kC5cSync2wNakMaxUs) {
    // Host aborted downlink and requested uplink retry -> drop partial RX & return to UplinkSpi
    last_frame_activity_us_ = now_us;
    resetDownlinkBufferIsr();
    state_ = Sync2wState::UplinkSpi;
    refreshActiveHeaderFlagsIsr();
    return Sync2wEdgeAction::ReloadTxFrame;
  }

  // Distorted / dead-band pulse during downlink bit stream -> taint frame until COMMIT or RESTART
  dl_malformed_ = true;
  return Sync2wEdgeAction::None;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::onClockEdgeIsr(bool level_high, uint64_t now_us) {
  last_edge_us_ = now_us;
  if (state_ == Sync2wState::Exiting) {
    return Sync2wEdgeAction::None;
  }

  if (level_high) {
    if (in_high_) {
      // Missed an intervening falling edge (e.g., high-speed SPI clock burst coalescing):
      // taint this pulse so a clock burst can NEVER masquerade as a control pulse,
      // and break any multi-pulse low-gap streak.
      dirty_pulse_ = true;
      has_cur_low_gap_ = false;
      cur_low_gap_us_ = 0ULL;
      data_ack_armed_ = false;
      exit_pulse_streak_ = 0U;
      coalesced_glitches_++;
    } else {
      if (has_last_fall_ && now_us >= last_fall_us_) {
        has_cur_low_gap_ = true;
        cur_low_gap_us_ = now_us - last_fall_us_;
      } else {
        has_cur_low_gap_ = false;
        cur_low_gap_us_ = 0ULL;
      }
    }
    in_high_ = true;
    rise_us_ = now_us;
    return Sync2wEdgeAction::None;
  }

  // Falling edge
  if (!in_high_) {
    data_ack_armed_ = false;
    exit_pulse_streak_ = 0U;
    has_last_fall_ = true;
    last_fall_us_ = now_us;
    return Sync2wEdgeAction::None;
  }
  const uint64_t pulse_us = (now_us >= rise_us_) ? (now_us - rise_us_) : 0ULL;
  const bool was_dirty = dirty_pulse_;
  const bool has_gap = has_cur_low_gap_;
  const uint64_t low_gap_us = cur_low_gap_us_;

  in_high_ = false;
  dirty_pulse_ = false;
  has_cur_low_gap_ = false;
  cur_low_gap_us_ = 0ULL;
  has_last_fall_ = true;
  last_fall_us_ = now_us;

  const bool prev_ack_armed = data_ack_armed_;
  data_ack_armed_ = false;

  // SYNC-2W v2 >= 3000 us pulse discrimination:
  // - 3 consecutive >= 3000 us pulses with 40..2000 us low gaps -> EXIT_TO_UART
  // - Single (or <3) >= 3000 us OS preemption stretch -> lossless RESYNC back to UplinkSpi bit 0
  if (pulse_us >= kC5cSync2wExitMinUs) {
    if (!was_dirty &&
        exit_pulse_streak_ > 0U &&
        has_gap &&
        low_gap_us >= kC5cSync2wExitGapMinUs &&
        low_gap_us <= kC5cSync2wExitGapMaxUs) {
      exit_pulse_streak_ = static_cast<uint8_t>(exit_pulse_streak_ + 1U);
    } else {
      exit_pulse_streak_ = was_dirty ? 0U : 1U;
    }
    if (exit_pulse_streak_ >= kC5cSync2wExitPulseCount) {
      exit_requested_ = true;
      state_ = Sync2wState::Exiting;
      return Sync2wEdgeAction::ExitToUart;
    }
    return resyncToUplinkIsr();
  }

  // Any < 3000 us pulse resets the 3-pulse EXIT_TO_UART streak
  exit_pulse_streak_ = 0U;

  if (was_dirty) {
    if (state_ == Sync2wState::DownlinkPwm) {
      dl_malformed_ = true;
    } else if (state_ == Sync2wState::UplinkSpi) {
      // Coalesced high-speed SPI clock burst proves host actively clocked the current uplink frame
      active_frame_clocked_ = true;
    }
    return Sync2wEdgeAction::None;
  }

  if (state_ == Sync2wState::UplinkSpi) {
    const bool ack_gap_ok = prev_ack_armed &&
                            has_gap &&
                            (low_gap_us >= kC5cSync2wAckDataGapMinUs) &&
                            (low_gap_us <= kC5cSync2wAckDataGapMaxUs);
    return handleUplinkPulseIsr(pulse_us, now_us, ack_gap_ok);
  }
  return handleDownlinkPulseIsr(pulse_us, now_us);
}

bool Sync2WireCodec::checkWatchdogExpired(uint64_t now_us) const {
  if (state_ == Sync2wState::Exiting) {
    return false;
  }
  if (now_us < last_frame_activity_us_) {
    return false;
  }
  const uint64_t timeout_us = static_cast<uint64_t>(kC5cSync2wWatchdogMs) * 1000ULL;
  return (now_us - last_frame_activity_us_) >= timeout_us;
}

}  // namespace c5c
