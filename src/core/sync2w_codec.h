// SPDX-License-Identifier: MIT
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_board_config.h"

#ifdef ARDUINO
#include <esp_attr.h>
#define C5C_SYNC2W_IRAM IRAM_ATTR
#else
#define C5C_SYNC2W_IRAM
#endif

#if defined(__GNUC__) || defined(__clang__)
#define C5C_SYNC2W_ALWAYS_INLINE __attribute__((always_inline)) inline
#else
#define C5C_SYNC2W_ALWAYS_INLINE inline
#endif

namespace c5c {

enum class Sync2wPhase : uint8_t {
  UplinkTx = 0,    // C5 -> Host: 505 clocks (63B frame + 1b BUSY=0)
  TokenRx = 1,     // Host -> C5: 16 clocks (2B CRC-7 token, Bit 15=1 Pre-Tri-State)
  DlGrantTx = 2,   // C5 -> Host: 17 clocks (2B grant + 1b BUSY=0)
  DownlinkRx = 3,  // Host -> C5: 504 clocks (63B DL frame, Bit 503=1 Pre-Tri-State)
  Exiting = 4
};

enum class Sync2wPcntAction : uint8_t {
  None = 0,
  ArmTx505 = 1,
  ArmRx16 = 2,
  ArmTx17 = 3,
  ArmRx504 = 4,
  ExitToUart = 5
};

enum class Sync2wTokenOp : uint8_t {
  AckNext = 0,
  NackRetry = 1,
  ReqDlAck = 2,
  ReqDlNack = 3,
  ExitToUart = 4
};

enum class Sync2wCmdParse : uint8_t { NotSync2w = 0, Valid = 1, InvalidChecksum = 2, InvalidArg = 3 };

// Uplink ver_flags bit definitions (low 4 bits; high 4 bits carry kC5cSync2wProtoVer = 4)
static constexpr uint8_t kSync2wFlagMoreTx = 0x01U;
static constexpr uint8_t kSync2wFlagRxFull = 0x02U;
static constexpr uint8_t kSync2wFlagDlErr  = 0x04U;
static constexpr uint8_t kSync2wFlagDlDup  = 0x08U;

struct Sync2wUplinkMeta {
  uint8_t magic = 0U, version = 0U, flags = 0U, tx_seq = 0U, rx_ack_seq = 0U, payload_len = 0U;
  bool    crc_ok = false;
};

// Protocol-agnostic SYNC-2W v4 hardware half-duplex (GPSPI2 Mode 1 + PCNT) transport codec.
// Zero dynamic heap allocation; all ISR-reachable paths reside strictly in IRAM with zero Flash rodata.
class Sync2WireCodec {
 public:
  Sync2WireCodec();
  void reset(uint64_t now_us);

  static uint16_t crc16Ccitt(const uint8_t* data, size_t len);
  static uint8_t crc7Byte(uint8_t b);
  static uint8_t computeNmeaXor(const char* data, size_t len);
  static Sync2wCmdParse parseControlCommand(const char* line, size_t len, uint8_t* out_mode);
  static size_t formatAckLine(char* out, size_t out_cap, const char* status, const char* detail);

  static void encodeToken(Sync2wTokenOp op, uint8_t seq_lo5, uint8_t out_tok[2]);
  static bool decodeToken(const uint8_t tok[2], Sync2wTokenOp* out_op, uint8_t* out_seq_lo5);

  static size_t encodeDownlinkFrame(uint8_t dl_seq, const uint8_t* payload, size_t len,
                                    uint8_t* out_frame, size_t out_cap);
  static bool decodeUplinkFrame(const uint8_t* frame, size_t buf_len, Sync2wUplinkMeta* out_meta);
  static C5C_SYNC2W_ALWAYS_INLINE bool decodeUplinkFrame(const uint8_t frame[kC5cSync2wFrameBytes],
                                                         Sync2wUplinkMeta* out_meta) {
    return decodeUplinkFrame(frame, kC5cSync2wUplinkWireBytes, out_meta);
  }

  bool enqueueTxAtomic(const uint8_t* data, size_t len);
  int dequeueRxByte();

  // Hardware PCNT threshold ISR entry point (rx_bytes valid when phase == TokenRx or DownlinkRx).
  Sync2wPcntAction onPcntThresholdIsr(const uint8_t* rx_bytes, uint64_t now_us);
  // Intra-frame stall self-healing (>=250ms mid-transaction with zero PCNT progress).
  Sync2wPcntAction onIntraFrameResyncIsr(uint64_t now_us);
  bool checkWatchdogExpired(uint64_t now_us) const;

  C5C_SYNC2W_ALWAYS_INLINE const uint8_t* activeTxFrame() const { return active_tx_frame_; }
  C5C_SYNC2W_ALWAYS_INLINE const uint8_t* activeGrantFrame() const { return active_grant_frame_; }
  C5C_SYNC2W_ALWAYS_INLINE bool activeFrameHasData() const { return active_frame_has_data_; }
  C5C_SYNC2W_ALWAYS_INLINE Sync2wPhase phase() const { return phase_; }
  C5C_SYNC2W_ALWAYS_INLINE bool isExitRequested() const { return exit_requested_; }

  C5C_SYNC2W_ALWAYS_INLINE size_t txAvailable() const { return tx_count_; }
  C5C_SYNC2W_ALWAYS_INLINE size_t txFreeSpace() const { return kC5cSync2wTxRingCap - tx_count_; }
  C5C_SYNC2W_ALWAYS_INLINE size_t rxAvailable() const { return rx_count_; }
  C5C_SYNC2W_ALWAYS_INLINE size_t rxFreeSpace() const { return kC5cSync2wRxRingCap - rx_count_; }

  C5C_SYNC2W_ALWAYS_INLINE uint8_t currentTxSeq() const { return tx_seq_; }
  C5C_SYNC2W_ALWAYS_INLINE uint8_t lastRxAckSeq() const { return rx_ack_seq_; }
  C5C_SYNC2W_ALWAYS_INLINE bool hasRxAckSeq() const { return has_rx_ack_seq_; }

  C5C_SYNC2W_ALWAYS_INLINE uint32_t txFramesAcked() const { return tx_frames_acked_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t txFramesRetried() const { return tx_frames_retried_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t tokenErrors() const { return token_errors_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlFramesOk() const { return dl_frames_ok_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlFramesDup() const { return dl_frames_dup_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlFramesErr() const { return dl_frames_err_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t resyncCount() const { return resync_count_; }

 private:
  static_assert((kC5cSync2wTxRingCap & (kC5cSync2wTxRingCap - 1U)) == 0U, "TX ring power-of-two");
  static_assert((kC5cSync2wRxRingCap & (kC5cSync2wRxRingCap - 1U)) == 0U, "RX ring power-of-two");
  static_assert(kC5cSync2wFrameBytes == 64U, "SYNC-2W buffer must match 64B GPSPI2 W0..W15");
  static_assert(5U + kC5cSync2wMaxTxPayload + 2U == kC5cSync2wUplinkWireBytes,
                "SYNC-2W v4 uplink 63B layout mismatch");
  static_assert(3U + kC5cSync2wMaxDlPayload + 2U + 1U == kC5cSync2wDownlinkWireBytes,
                "SYNC-2W v4 downlink 63B layout mismatch");

  uint8_t buildVerFlagsIsr() const;
  void writeUplinkCrcAndBusyIsr();
  void prepareNextTxFrameIsr();
  void refreshActiveHeaderFlagsIsr();
  void ackCurrentUplinkIsr(uint8_t seq_lo5);
  void buildGrantFrameIsr();
  void commitDownlinkIsr(const uint8_t rx_bytes[kC5cSync2wDownlinkWireBytes]);

  uint8_t     tx_ring_[kC5cSync2wTxRingCap];
  size_t      tx_head_, tx_tail_, tx_count_;
  uint8_t     rx_ring_[kC5cSync2wRxRingCap];
  size_t      rx_head_, rx_tail_, rx_count_;
  uint8_t     active_tx_frame_[kC5cSync2wFrameBytes];
  uint8_t     active_grant_frame_[16];  // W0..W3 padded to 16B AFIFO prefetch width; B2=0x00 locks BUSY=0
  uint8_t     tx_seq_, rx_ack_seq_;
  bool        active_frame_has_data_;
  bool        has_rx_ack_seq_, ack_dirty_, dl_err_flag_, dl_dup_flag_;
  bool        grant_rx_ready_;
  Sync2wPhase phase_;
  bool        exit_requested_;
  uint64_t    last_frame_activity_us_;
  uint32_t    tx_frames_acked_, tx_frames_retried_, token_errors_;
  uint32_t    dl_frames_ok_, dl_frames_dup_, dl_frames_err_, resync_count_;
};

}  // namespace c5c
