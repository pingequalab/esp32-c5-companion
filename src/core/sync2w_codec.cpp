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
  active_frame_has_data_ = false;
  has_rx_ack_seq_ = ack_dirty_ = dl_err_flag_ = dl_dup_flag_ = false;
  grant_rx_ready_ = false;
  phase_ = Sync2wPhase::UplinkTx;
  exit_requested_ = false;
  last_frame_activity_us_ = now_us;

  for (size_t i = 0U; i < kC5cSync2wFrameBytes; ++i) active_tx_frame_[i] = 0U;
  for (size_t i = 0U; i < sizeof(active_grant_frame_); ++i) active_grant_frame_[i] = 0U;

  tx_frames_acked_ = tx_frames_retried_ = token_errors_ = 0U;
  dl_frames_ok_ = dl_frames_dup_ = dl_frames_err_ = resync_count_ = 0U;
  prepareNextTxFrameIsr();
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

C5C_SYNC2W_IRAM uint8_t Sync2WireCodec::crc7Byte(uint8_t b) {
  uint8_t crc = 0U;
  for (int i = 0; i < 8; ++i) {
    crc <<= 1U;
    if (((b & 0x80U) ^ (crc & 0x80U)) != 0U) {
      crc ^= 0x09U;
    }
    b <<= 1U;
  }
  return static_cast<uint8_t>(crc & 0x7FU);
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

C5C_SYNC2W_IRAM void Sync2WireCodec::encodeToken(Sync2wTokenOp op, uint8_t seq_lo5, uint8_t out_tok[2]) {
  const uint8_t b0 = static_cast<uint8_t>((static_cast<uint8_t>(op) << 5U) | (seq_lo5 & 0x1FU));
  out_tok[0] = b0;
  out_tok[1] = static_cast<uint8_t>((crc7Byte(b0) << 1U) | 0x01U);
}

C5C_SYNC2W_IRAM bool Sync2WireCodec::decodeToken(const uint8_t tok[2], Sync2wTokenOp* out_op,
                                                 uint8_t* out_seq_lo5) {
  if (!tok) return false;
  const uint8_t b0 = tok[0];
  const uint8_t b1 = tok[1];
  const uint8_t exp_b1 = static_cast<uint8_t>((crc7Byte(b0) << 1U) | 0x01U);
  if (b1 != exp_b1) return false;
  const uint8_t raw_op = static_cast<uint8_t>(b0 >> 5U);
  if (raw_op > static_cast<uint8_t>(Sync2wTokenOp::ExitToUart)) return false;
  if (out_op) *out_op = static_cast<Sync2wTokenOp>(raw_op);
  if (out_seq_lo5) *out_seq_lo5 = static_cast<uint8_t>(b0 & 0x1FU);
  return true;
}

size_t Sync2WireCodec::encodeDownlinkFrame(uint8_t dl_seq, const uint8_t* payload, size_t len,
                                           uint8_t* out_frame, size_t out_cap) {
  if (!out_frame || len > kC5cSync2wMaxDlPayload || (len > 0U && !payload)) return 0U;
  if (out_cap < kC5cSync2wDownlinkWireBytes) return 0U;
  out_frame[0] = kC5cSync2wDownlinkMagic;
  out_frame[1] = dl_seq;
  out_frame[2] = static_cast<uint8_t>(len);
  for (size_t i = 0U; i < len; ++i) out_frame[3U + i] = payload[i];
  for (size_t i = len; i < kC5cSync2wMaxDlPayload; ++i) out_frame[3U + i] = 0U;
  const uint16_t crc = crc16Ccitt(out_frame, 60U);
  out_frame[60] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  out_frame[61] = static_cast<uint8_t>(crc & 0xFFU);
  out_frame[62] = static_cast<uint8_t>((static_cast<uint8_t>(~dl_seq) << 1U) | 0x01U);
  return kC5cSync2wDownlinkWireBytes;
}

bool Sync2WireCodec::decodeUplinkFrame(const uint8_t* frame, size_t buf_len,
                                       Sync2wUplinkMeta* out_meta) {
  if (!out_meta) return false;
  Sync2wUplinkMeta m{};
  if (!frame || buf_len < kC5cSync2wUplinkWireBytes) {
    *out_meta = m;
    return false;
  }
  m.magic = frame[0];
  if (m.magic != kC5cSync2wUplinkMagic) {
    *out_meta = m;
    return false;
  }
  m.version = static_cast<uint8_t>((frame[1] >> 4U) & 0x0FU);
  m.flags = static_cast<uint8_t>(frame[1] & 0x0FU);
  m.tx_seq = frame[2];
  m.rx_ack_seq = frame[3];
  m.payload_len = frame[4];
  if (m.version != kC5cSync2wProtoVer || m.payload_len > kC5cSync2wMaxTxPayload) {
    *out_meta = m;
    return false;
  }
  const uint16_t got_crc = static_cast<uint16_t>(
      (static_cast<uint16_t>(frame[61]) << 8U) | static_cast<uint16_t>(frame[62]));
  m.crc_ok = (got_crc == crc16Ccitt(frame, 61U));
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

C5C_SYNC2W_IRAM void Sync2WireCodec::writeUplinkCrcAndBusyIsr() {
  const uint16_t crc = crc16Ccitt(active_tx_frame_, 61U);
  active_tx_frame_[61] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
  active_tx_frame_[62] = static_cast<uint8_t>(crc & 0xFFU);
  // Bit 504 (Byte 63 MSB) = 0 locks GPIO7 LOW (BUSY=0) on clock 505!
  active_tx_frame_[63] = 0x00U;
}

C5C_SYNC2W_IRAM void Sync2WireCodec::prepareNextTxFrameIsr() {
  const size_t n = (tx_count_ > kC5cSync2wMaxTxPayload) ? kC5cSync2wMaxTxPayload : tx_count_;
  const size_t mask = kC5cSync2wTxRingCap - 1U;
  volatile uint8_t* dst = active_tx_frame_;
  dst[0] = kC5cSync2wUplinkMagic;
  for (size_t i = 0U; i < n; ++i) {
    dst[5U + i] = tx_ring_[tx_tail_];
    tx_tail_ = (tx_tail_ + 1U) & mask;
  }
  tx_count_ -= n;
  for (size_t i = n; i < kC5cSync2wMaxTxPayload; ++i) {
    dst[5U + i] = 0U;
  }
  dst[1] = buildVerFlagsIsr();
  dst[2] = tx_seq_;
  dst[3] = rx_ack_seq_;
  dst[4] = static_cast<uint8_t>(n);
  writeUplinkCrcAndBusyIsr();
  active_frame_has_data_ = (n > 0U);
}

C5C_SYNC2W_IRAM void Sync2WireCodec::refreshActiveHeaderFlagsIsr() {
  if (!active_frame_has_data_) {
    prepareNextTxFrameIsr();
    return;
  }
  active_tx_frame_[1] = buildVerFlagsIsr();
  active_tx_frame_[3] = rx_ack_seq_;
  writeUplinkCrcAndBusyIsr();
}

C5C_SYNC2W_IRAM void Sync2WireCodec::ackCurrentUplinkIsr(uint8_t seq_lo5) {
  if (active_frame_has_data_) {
    if (seq_lo5 == static_cast<uint8_t>(tx_seq_ & 0x1FU)) {
      tx_seq_ = static_cast<uint8_t>(tx_seq_ + 1U);
      tx_frames_acked_++;
      ack_dirty_ = dl_err_flag_ = dl_dup_flag_ = false;
      prepareNextTxFrameIsr();
    } else {
      tx_frames_retried_++;
      refreshActiveHeaderFlagsIsr();
    }
    return;
  }
  ack_dirty_ = dl_err_flag_ = dl_dup_flag_ = false;
  prepareNextTxFrameIsr();
}

C5C_SYNC2W_IRAM void Sync2WireCodec::buildGrantFrameIsr() {
  grant_rx_ready_ = ((kC5cSync2wRxRingCap - rx_count_) >= kC5cSync2wMaxDlPayload);
  const uint8_t b0 = static_cast<uint8_t>(
      0x40U | (grant_rx_ready_ ? 0x20U : 0x00U) | (tx_seq_ & 0x1FU));
  volatile uint8_t* g = active_grant_frame_;
  g[0] = b0;
  g[1] = static_cast<uint8_t>(~b0);
  // Byte 2 MSB = 0 locks GPIO7 LOW (BUSY=0) on clock 17! Pad W0..W3 to 16B AFIFO width.
  for (size_t i = 2U; i < sizeof(active_grant_frame_); ++i) {
    g[i] = 0U;
  }
}

C5C_SYNC2W_IRAM void Sync2WireCodec::commitDownlinkIsr(
    const uint8_t rx_bytes[kC5cSync2wDownlinkWireBytes]) {
  const uint8_t magic = rx_bytes[0];
  const uint8_t dl_seq = rx_bytes[1];
  const uint8_t payload_len = rx_bytes[2];
  const uint8_t exp_tail = static_cast<uint8_t>((static_cast<uint8_t>(~dl_seq) << 1U) | 0x01U);
  const uint16_t got_crc = static_cast<uint16_t>(
      (static_cast<uint16_t>(rx_bytes[60]) << 8U) | static_cast<uint16_t>(rx_bytes[61]));
  if (magic != kC5cSync2wDownlinkMagic || payload_len > kC5cSync2wMaxDlPayload ||
      rx_bytes[62] != exp_tail || got_crc != crc16Ccitt(rx_bytes, 60U)) {
    dl_err_flag_ = ack_dirty_ = true;
    dl_dup_flag_ = false;
    dl_frames_err_++;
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
    rx_ring_[rx_head_] = rx_bytes[3U + i];
    rx_head_ = (rx_head_ + 1U) & mask;
  }
  rx_count_ += static_cast<size_t>(payload_len);
  rx_ack_seq_ = dl_seq;
  has_rx_ack_seq_ = ack_dirty_ = true;
  dl_err_flag_ = dl_dup_flag_ = false;
  dl_frames_ok_++;
}

C5C_SYNC2W_IRAM Sync2wPcntAction Sync2WireCodec::onPcntThresholdIsr(const uint8_t* rx_bytes,
                                                                    uint64_t now_us) {
  if (phase_ == Sync2wPhase::Exiting) {
    return Sync2wPcntAction::None;
  }
  last_frame_activity_us_ = now_us;

  if (phase_ == Sync2wPhase::UplinkTx) {
    phase_ = Sync2wPhase::TokenRx;
    return Sync2wPcntAction::ArmRx16;
  }

  if (phase_ == Sync2wPhase::TokenRx) {
    Sync2wTokenOp op = Sync2wTokenOp::NackRetry;
    uint8_t seq_lo5 = 0U;
    if (!rx_bytes || !decodeToken(rx_bytes, &op, &seq_lo5)) {
      token_errors_++;
      tx_frames_retried_++;
      refreshActiveHeaderFlagsIsr();
      phase_ = Sync2wPhase::UplinkTx;
      return Sync2wPcntAction::ArmTx505;
    }
    if (op == Sync2wTokenOp::ExitToUart && seq_lo5 == kC5cSync2wExitTokenMagicSeq) {
      exit_requested_ = true;
      phase_ = Sync2wPhase::Exiting;
      return Sync2wPcntAction::ExitToUart;
    }
    if (op == Sync2wTokenOp::AckNext) {
      ackCurrentUplinkIsr(seq_lo5);
      phase_ = Sync2wPhase::UplinkTx;
      return Sync2wPcntAction::ArmTx505;
    }
    if (op == Sync2wTokenOp::ReqDlAck || op == Sync2wTokenOp::ReqDlNack) {
      if (op == Sync2wTokenOp::ReqDlAck) {
        ackCurrentUplinkIsr(seq_lo5);
      } else {
        tx_frames_retried_++;
        refreshActiveHeaderFlagsIsr();
      }
      buildGrantFrameIsr();
      phase_ = Sync2wPhase::DlGrantTx;
      return Sync2wPcntAction::ArmTx17;
    }
    // NackRetry (or malformed ExitToUart magic)
    tx_frames_retried_++;
    refreshActiveHeaderFlagsIsr();
    phase_ = Sync2wPhase::UplinkTx;
    return Sync2wPcntAction::ArmTx505;
  }

  if (phase_ == Sync2wPhase::DlGrantTx) {
    if (grant_rx_ready_) {
      phase_ = Sync2wPhase::DownlinkRx;
      return Sync2wPcntAction::ArmRx504;
    }
    refreshActiveHeaderFlagsIsr();
    phase_ = Sync2wPhase::UplinkTx;
    return Sync2wPcntAction::ArmTx505;
  }

  // phase_ == Sync2wPhase::DownlinkRx
  if (rx_bytes) {
    commitDownlinkIsr(rx_bytes);
  } else {
    dl_err_flag_ = ack_dirty_ = true;
    dl_dup_flag_ = false;
    dl_frames_err_++;
  }
  refreshActiveHeaderFlagsIsr();
  phase_ = Sync2wPhase::UplinkTx;
  return Sync2wPcntAction::ArmTx505;
}

C5C_SYNC2W_IRAM Sync2wPcntAction Sync2WireCodec::onIntraFrameResyncIsr(uint64_t now_us) {
  if (phase_ == Sync2wPhase::Exiting) {
    return Sync2wPcntAction::None;
  }
  (void)now_us;
  resync_count_++;
  grant_rx_ready_ = false;
  refreshActiveHeaderFlagsIsr();
  phase_ = Sync2wPhase::UplinkTx;
  return Sync2wPcntAction::ArmTx505;
}

bool Sync2WireCodec::checkWatchdogExpired(uint64_t now_us) const {
  if (phase_ == Sync2wPhase::Exiting || now_us < last_frame_activity_us_) return false;
  return (now_us - last_frame_activity_us_) >= (static_cast<uint64_t>(kC5cSync2wWatchdogMs) * 1000ULL);
}

}  // namespace c5c
