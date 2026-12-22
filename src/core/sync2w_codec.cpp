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

Sync2WireCodec::Sync2WireCodec() { reset(0ULL); }

void Sync2WireCodec::reset(uint64_t now_us) {
  tx_head_ = tx_tail_ = tx_count_ = 0U;
  rx_head_ = rx_tail_ = rx_count_ = 0U;
  tx_seq_ = 0U;
  rx_ack_seq_ = 0xFFU;
  has_rx_ack_seq_ = ack_dirty_ = dl_err_flag_ = dl_dup_flag_ = data_ack_armed_ = false;
  exit_pulse_streak_ = 0U;

  state_ = Sync2wState::UplinkSpi;
  exit_requested_ = in_high_ = dirty_pulse_ = has_last_fall_ = has_cur_low_gap_ = false;
  rise_us_ = last_fall_us_ = last_frame_activity_us_ = now_us;
  cur_low_gap_us_ = 0ULL;

  for (size_t i = 0U; i < kC5cSync2wFrameBytes; ++i) active_tx_frame_[i] = 0U;
  for (size_t i = 0U; i < kC5cSync2wMaxDlFrameBytes; ++i) dl_buf_[i] = 0U;
  resetDownlinkBufferIsr();

  tx_frames_acked_ = tx_frames_retried_ = 0U;
  dl_frames_ok_ = dl_frames_dup_ = dl_frames_err_ = dl_restarts_ = 0U;
  coalesced_glitches_ = resync_count_ = 0U;
  loadEmptyFrameIsr();
}

C5C_SYNC2W_IRAM uint16_t Sync2WireCodec::crc16Ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFU;
  if (!data) return crc;
  for (size_t i = 0U; i < len; ++i) {
    uint8_t x = static_cast<uint8_t>((crc >> 8U) ^ data[i]);
    x ^= static_cast<uint8_t>(x >> 4U);
    crc = static_cast<uint16_t>((crc << 8U) ^ (static_cast<uint16_t>(x) << 12U) ^
                                (static_cast<uint16_t>(x) << 5U) ^ static_cast<uint16_t>(x));
  }
  return crc;
}

uint8_t Sync2WireCodec::computeNmeaXor(const char* data, size_t len) {
  uint8_t x = 0U;
  if (!data) return 0U;
  for (size_t i = 0U; i < len; ++i) x ^= static_cast<uint8_t>(data[i]);
  return x;
}

Sync2wCmdParse Sync2WireCodec::parseControlCommand(const char* line, size_t len, uint8_t* out_mode) {
  if (!line || len < 7U || memcmp(line, "#SYNC2W", 7U) != 0) return Sync2wCmdParse::NotSync2w;
  if (len > 7U && line[7] != ',' && line[7] != '*') return Sync2wCmdParse::NotSync2w;

  const char* star = nullptr;
  for (size_t i = 1U; i < len; ++i) {
    if (line[i] == '*') {
      if (star != nullptr) return Sync2wCmdParse::InvalidChecksum;
      star = line + i;
    }
  }
  if (!star) return Sync2wCmdParse::InvalidChecksum;
  const size_t star_pos = static_cast<size_t>(star - line);
  if ((star_pos + 3U) != len) return Sync2wCmdParse::InvalidChecksum;

  const int hi = parseHexNibble(line[star_pos + 1U]);
  const int lo = parseHexNibble(line[star_pos + 2U]);
  if (hi < 0 || lo < 0) return Sync2wCmdParse::InvalidChecksum;
  if (static_cast<uint8_t>((hi << 4) | lo) != computeNmeaXor(line + 1U, star_pos - 1U)) {
    return Sync2wCmdParse::InvalidChecksum;
  }
  if (star_pos != 9U || line[7] != ',') return Sync2wCmdParse::InvalidArg;
  if (line[8] == '1' || line[8] == '0') {
    if (out_mode) *out_mode = static_cast<uint8_t>(line[8] - '0');
    return Sync2wCmdParse::Valid;
  }
  return Sync2wCmdParse::InvalidArg;
}

size_t Sync2WireCodec::formatAckLine(char* out, size_t out_cap,
                                     const char* status, const char* detail) {
  if (!out || out_cap < 16U || !status || !detail) return 0U;
  char body[80];
  const int bn = snprintf(body, sizeof(body), "A,0,SYNC2W,%s,%s", status, detail);
  if (bn <= 0 || static_cast<size_t>(bn) >= sizeof(body)) return 0U;
  const size_t blen = static_cast<size_t>(bn);
  if (out_cap < (blen + 6U)) return 0U;
  out[0] = '@';
  memcpy(out + 1U, body, blen);
  snprintf(out + 1U + blen, 5U, "*%02X\n", static_cast<unsigned>(computeNmeaXor(body, blen)));
  return 1U + blen + 4U;
}

size_t Sync2WireCodec::encodeDownlinkFrame(uint8_t dl_seq, const uint8_t* payload, size_t len,
                                           uint8_t* out_frame, size_t out_cap) {
  if (!out_frame || len > kC5cSync2wMaxDlPayload || (len > 0U && !payload)) return 0U;
  const size_t total = 3U + len + 2U;
  if (out_cap < total) return 0U;
  out_frame[0] = kC5cSync2wDownlinkMagic;
  out_frame[1] = dl_seq;
  out_frame[2] = static_cast<uint8_t>(len);
  for (size_t i = 0U; i < len; ++i) out_frame[3U + i] = payload[i];
  const uint16_t crc = crc16Ccitt(out_frame, 3U + len);
  out_frame[3U + len] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  out_frame[4U + len] = static_cast<uint8_t>(crc & 0xFFU);
  return total;
}

bool Sync2WireCodec::decodeUplinkFrame(const uint8_t* frame, size_t buf_len,
                                       Sync2wUplinkMeta* out_meta) {
  if (!out_meta) return false;
  Sync2wUplinkMeta m{};
  if (!frame || buf_len == 0U) {
    *out_meta = m;
    return false;
  }
  m.magic = frame[0];
  if (m.magic == kC5cSync2wEmptyMagic) {
    m.is_empty_fast = m.crc_ok = true;
    *out_meta = m;
    return true;
  }
  if (m.magic != kC5cSync2wUplinkMagic || buf_len < kC5cSync2wMinUplinkBytes) {
    *out_meta = m;
    return false;
  }
  m.version = static_cast<uint8_t>((frame[1] >> 4U) & 0x0FU);
  m.flags = static_cast<uint8_t>(frame[1] & 0x0FU);
  m.tx_seq = frame[2];
  m.rx_ack_seq = frame[3];
  m.payload_len = frame[4];
  if (m.version != kC5cSync2wProtoVer || m.payload_len > kC5cSync2wMaxTxPayload ||
      buf_len < (kC5cSync2wMinUplinkBytes + static_cast<size_t>(m.payload_len))) {
    *out_meta = m;
    return false;
  }
  const size_t crc_off = 5U + static_cast<size_t>(m.payload_len);
  const uint16_t got_crc = static_cast<uint16_t>(
      (static_cast<uint16_t>(frame[crc_off]) << 8U) | static_cast<uint16_t>(frame[crc_off + 1U]));
  m.crc_ok = (got_crc == crc16Ccitt(frame, crc_off));
  *out_meta = m;
  return m.crc_ok;
}

bool Sync2WireCodec::enqueueTxAtomic(const uint8_t* data, size_t len) {
  if (len == 0U) return true;
  if (!data || len > (kC5cSync2wTxRingCap - tx_count_)) return false;
  const size_t mask = kC5cSync2wTxRingCap - 1U;
  for (size_t i = 0U; i < len; ++i) {
    tx_ring_[tx_head_] = data[i];
    tx_head_ = (tx_head_ + 1U) & mask;
  }
  tx_count_ += len;
  return true;
}

int Sync2WireCodec::dequeueRxByte() {
  if (rx_count_ == 0U) return -1;
  const uint8_t b = rx_ring_[rx_tail_];
  rx_tail_ = (rx_tail_ + 1U) & (kC5cSync2wRxRingCap - 1U);
  rx_count_--;
  return static_cast<int>(b);
}

C5C_SYNC2W_IRAM uint8_t Sync2WireCodec::buildVerFlagsIsr() const {
  uint8_t vf = static_cast<uint8_t>((kC5cSync2wProtoVer & 0x0FU) << 4U);
  if (tx_count_ > 0U) vf |= kSync2wFlagMoreTx;
  if ((kC5cSync2wRxRingCap - rx_count_) < kC5cSync2wMaxDlPayload) vf |= kSync2wFlagRxFull;
  if (dl_err_flag_) vf |= kSync2wFlagDlErr;
  if (dl_dup_flag_) vf |= kSync2wFlagDlDup;
  return vf;
}

C5C_SYNC2W_ALWAYS_INLINE void Sync2WireCodec::writeUplinkCrcIsr(size_t n) {
  const uint16_t crc = crc16Ccitt(active_tx_frame_, 5U + n);
  active_tx_frame_[5U + n] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  active_tx_frame_[6U + n] = static_cast<uint8_t>(crc & 0xFFU);
  active_wire_len_ = static_cast<uint8_t>(7U + n);
}

C5C_SYNC2W_IRAM void Sync2WireCodec::loadEmptyFrameIsr() {
  // Volatile 4B clear avoids 64B loop and prevents -O2/-Os lowering into Flash-resident memset().
  volatile uint8_t* dst = active_tx_frame_;
  dst[0] = kC5cSync2wEmptyMagic;
  dst[1] = 0U;
  dst[2] = 0U;
  dst[3] = 0U;
  active_wire_len_ = 1U;
  active_frame_has_data_ = active_frame_clocked_ = false;
  active_frame_is_empty_ = true;
}

C5C_SYNC2W_IRAM void Sync2WireCodec::prepareNextTxFrameIsr() {
  if (tx_count_ == 0U && !ack_dirty_ && !dl_err_flag_ && !dl_dup_flag_) {
    loadEmptyFrameIsr();
    return;
  }
  const size_t n = (tx_count_ > kC5cSync2wMaxTxPayload) ? kC5cSync2wMaxTxPayload : tx_count_;
  const size_t mask = kC5cSync2wTxRingCap - 1U;
  for (size_t i = 0U; i < n; ++i) {
    active_tx_frame_[5U + i] = tx_ring_[tx_tail_];
    tx_tail_ = (tx_tail_ + 1U) & mask;
  }
  tx_count_ -= n;
  active_tx_frame_[0] = kC5cSync2wUplinkMagic;
  active_tx_frame_[1] = buildVerFlagsIsr();
  active_tx_frame_[2] = tx_seq_;
  active_tx_frame_[3] = rx_ack_seq_;
  active_tx_frame_[4] = static_cast<uint8_t>(n);
  writeUplinkCrcIsr(n);
  active_frame_has_data_ = (n > 0U);
  active_frame_is_empty_ = active_frame_clocked_ = false;
}

C5C_SYNC2W_IRAM void Sync2WireCodec::refreshActiveHeaderFlagsIsr() {
  if (!active_frame_has_data_) {
    prepareNextTxFrameIsr();
    return;
  }
  active_tx_frame_[1] = buildVerFlagsIsr();
  active_tx_frame_[3] = rx_ack_seq_;
  writeUplinkCrcIsr(active_tx_frame_[4]);
  active_frame_clocked_ = false;
}

C5C_SYNC2W_ALWAYS_INLINE void Sync2WireCodec::resetDownlinkBufferIsr() {
  dl_bit_count_ = 0U;
  dl_byte_count_ = dl_cur_byte_ = 0U;
  dl_malformed_ = false;
}

C5C_SYNC2W_ALWAYS_INLINE void Sync2WireCodec::pushDlBitIsr(uint8_t bit) {
  if (dl_malformed_) return;
  if (dl_byte_count_ >= kC5cSync2wMaxDlFrameBytes) {
    dl_malformed_ = true;
    return;
  }
  dl_cur_byte_ = static_cast<uint8_t>((dl_cur_byte_ << 1U) | bit);
  if ((++dl_bit_count_ & 7U) == 0U) {
    dl_buf_[dl_byte_count_++] = dl_cur_byte_;
    dl_cur_byte_ = 0U;
  }
}

C5C_SYNC2W_ALWAYS_INLINE void Sync2WireCodec::markDlErrorIsr() {
  dl_err_flag_ = ack_dirty_ = true;
  dl_dup_flag_ = false;
  dl_frames_err_++;
}

C5C_SYNC2W_ALWAYS_INLINE Sync2wEdgeAction Sync2WireCodec::finishToUplinkIsr() {
  resetDownlinkBufferIsr();
  state_ = Sync2wState::UplinkSpi;
  refreshActiveHeaderFlagsIsr();
  return Sync2wEdgeAction::ReloadTxFrame;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::resyncToUplinkIsr() {
  resync_count_++;
  return finishToUplinkIsr();
}

C5C_SYNC2W_IRAM void Sync2WireCodec::commitDownlinkIsr() {
  if (dl_malformed_ || dl_bit_count_ < 40U || (dl_bit_count_ & 7U) != 0U) {
    markDlErrorIsr();
    return;
  }
  const uint8_t dl_seq = dl_buf_[1];
  const uint8_t payload_len = dl_buf_[2];
  if (dl_buf_[0] != kC5cSync2wDownlinkMagic || payload_len > kC5cSync2wMaxDlPayload ||
      static_cast<uint16_t>(dl_byte_count_) != static_cast<uint16_t>(5U + payload_len)) {
    markDlErrorIsr();
    return;
  }
  const size_t crc_off = static_cast<size_t>(3U + payload_len);
  const uint16_t got_crc = static_cast<uint16_t>(
      (static_cast<uint16_t>(dl_buf_[crc_off]) << 8U) | static_cast<uint16_t>(dl_buf_[crc_off + 1U]));
  if (got_crc != crc16Ccitt(dl_buf_, crc_off)) {
    markDlErrorIsr();
    return;
  }
  if (has_rx_ack_seq_ && dl_seq == rx_ack_seq_) {
    dl_err_flag_ = false;
    dl_dup_flag_ = ack_dirty_ = true;
    dl_frames_dup_++;
    return;
  }
  if (static_cast<size_t>(payload_len) > (kC5cSync2wRxRingCap - rx_count_)) {
    dl_err_flag_ = dl_dup_flag_ = false;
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
  has_rx_ack_seq_ = ack_dirty_ = true;
  dl_err_flag_ = dl_dup_flag_ = false;
  dl_frames_ok_++;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::handleUplinkPulseIsr(uint64_t pulse_us,
                                                                      uint64_t now_us,
                                                                      bool ack_gap_ok) {
  if (pulse_us < kC5cSync2wClkMaxUs) {
    active_frame_clocked_ = true;
    return Sync2wEdgeAction::None;
  }
  if (pulse_us >= kC5cSync2wAckMinUs && pulse_us <= kC5cSync2wAckMaxUs) {
    last_frame_activity_us_ = now_us;
    if (active_frame_has_data_) {
      if (ack_gap_ok) {
        tx_seq_ = static_cast<uint8_t>(tx_seq_ + 1U);
        tx_frames_acked_++;
        ack_dirty_ = dl_err_flag_ = dl_dup_flag_ = false;
        prepareNextTxFrameIsr();
        return Sync2wEdgeAction::ReloadTxFrame;
      }
      if (active_frame_clocked_) data_ack_armed_ = true;
      refreshActiveHeaderFlagsIsr();
      return Sync2wEdgeAction::ReloadTxFrame;
    }
    if (!active_frame_is_empty_) {
      if (!active_frame_clocked_) {
        refreshActiveHeaderFlagsIsr();
        return Sync2wEdgeAction::ReloadTxFrame;
      }
      ack_dirty_ = dl_err_flag_ = dl_dup_flag_ = false;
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
    refreshActiveHeaderFlagsIsr();
    return Sync2wEdgeAction::ReloadTxFrame;
  }
  return Sync2wEdgeAction::None;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::handleDownlinkPulseIsr(uint64_t pulse_us,
                                                                        uint64_t now_us) {
  if (pulse_us >= kC5cSync2wDlBit0MinUs && pulse_us <= kC5cSync2wDlBit0MaxUs) {
    pushDlBitIsr(0U);
    return Sync2wEdgeAction::None;
  }
  if (pulse_us >= kC5cSync2wDlBit1MinUs && pulse_us <= kC5cSync2wDlBit1MaxUs) {
    pushDlBitIsr(1U);
    return Sync2wEdgeAction::None;
  }
  if (pulse_us >= kC5cSync2wCommitMinUs && pulse_us <= kC5cSync2wCommitMaxUs) {
    last_frame_activity_us_ = now_us;
    commitDownlinkIsr();
    return finishToUplinkIsr();
  }
  if (pulse_us >= kC5cSync2wEnterDlMinUs && pulse_us <= kC5cSync2wEnterDlMaxUs) {
    last_frame_activity_us_ = now_us;
    resetDownlinkBufferIsr();
    dl_restarts_++;
    return Sync2wEdgeAction::None;
  }
  if (pulse_us >= kC5cSync2wNakMinUs && pulse_us <= kC5cSync2wNakMaxUs) {
    last_frame_activity_us_ = now_us;
    return finishToUplinkIsr();
  }
  dl_malformed_ = true;
  return Sync2wEdgeAction::None;
}

C5C_SYNC2W_IRAM Sync2wEdgeAction Sync2WireCodec::onClockEdgeIsr(bool level_high, uint64_t now_us) {
  if (state_ == Sync2wState::Exiting) return Sync2wEdgeAction::None;

  if (level_high) {
    if (in_high_) {
      dirty_pulse_ = true;
      has_cur_low_gap_ = data_ack_armed_ = false;
      cur_low_gap_us_ = 0ULL;
      exit_pulse_streak_ = 0U;
      coalesced_glitches_++;
    } else if (has_last_fall_ && now_us >= last_fall_us_) {
      has_cur_low_gap_ = true;
      cur_low_gap_us_ = now_us - last_fall_us_;
    } else {
      has_cur_low_gap_ = false;
      cur_low_gap_us_ = 0ULL;
    }
    in_high_ = true;
    rise_us_ = now_us;
    return Sync2wEdgeAction::None;
  }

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
  const bool prev_ack_armed = data_ack_armed_;

  in_high_ = dirty_pulse_ = has_cur_low_gap_ = data_ack_armed_ = false;
  cur_low_gap_us_ = 0ULL;
  has_last_fall_ = true;
  last_fall_us_ = now_us;

  if (pulse_us >= kC5cSync2wExitMinUs) {
    if (!was_dirty && exit_pulse_streak_ > 0U && has_gap &&
        low_gap_us >= kC5cSync2wExitGapMinUs && low_gap_us <= kC5cSync2wExitGapMaxUs) {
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

  exit_pulse_streak_ = 0U;
  if (was_dirty) {
    if (state_ == Sync2wState::DownlinkPwm) dl_malformed_ = true;
    else if (state_ == Sync2wState::UplinkSpi) active_frame_clocked_ = true;
    return Sync2wEdgeAction::None;
  }

  if (state_ == Sync2wState::UplinkSpi) {
    const bool ack_gap_ok = prev_ack_armed && has_gap &&
                            (low_gap_us >= kC5cSync2wAckDataGapMinUs) &&
                            (low_gap_us <= kC5cSync2wAckDataGapMaxUs);
    return handleUplinkPulseIsr(pulse_us, now_us, ack_gap_ok);
  }
  return handleDownlinkPulseIsr(pulse_us, now_us);
}

bool Sync2WireCodec::checkWatchdogExpired(uint64_t now_us) const {
  if (state_ == Sync2wState::Exiting || now_us < last_frame_activity_us_) return false;
  return (now_us - last_frame_activity_us_) >= (static_cast<uint64_t>(kC5cSync2wWatchdogMs) * 1000ULL);
}

}  // namespace c5c
