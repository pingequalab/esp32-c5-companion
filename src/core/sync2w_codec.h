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

enum class Sync2wState : uint8_t { UplinkSpi = 0, DownlinkPwm = 1, Exiting = 2 };
enum class Sync2wEdgeAction : uint8_t { None = 0, ReloadTxFrame = 1, EnterDownlink = 2, ExitToUart = 3 };
enum class Sync2wCmdParse : uint8_t { NotSync2w = 0, Valid = 1, InvalidChecksum = 2, InvalidArg = 3 };

// Uplink ver_flags bit definitions (low 4 bits; high 4 bits carry kC5cSync2wProtoVer = 3)
static constexpr uint8_t kSync2wFlagMoreTx = 0x01U;
static constexpr uint8_t kSync2wFlagRxFull = 0x02U;
static constexpr uint8_t kSync2wFlagDlErr  = 0x04U;
static constexpr uint8_t kSync2wFlagDlDup  = 0x08U;

struct Sync2wUplinkMeta {
  uint8_t magic = 0U, version = 0U, flags = 0U, tx_seq = 0U, rx_ack_seq = 0U, payload_len = 0U;
  bool    is_empty_fast = false, crc_ok = false;
};

// Protocol-agnostic SYNC-2W v3 variable-length early-stop two-wire synchronous transport codec.
// Zero dynamic heap allocation; all ISR-reachable paths reside strictly in IRAM with zero Flash rodata.
class Sync2WireCodec {
 public:
  Sync2WireCodec();
  void reset(uint64_t now_us);

  static uint16_t crc16Ccitt(const uint8_t* data, size_t len);
  static uint8_t computeNmeaXor(const char* data, size_t len);
  static Sync2wCmdParse parseControlCommand(const char* line, size_t len, uint8_t* out_mode);
  static size_t formatAckLine(char* out, size_t out_cap, const char* status, const char* detail);

  static size_t encodeDownlinkFrame(uint8_t dl_seq, const uint8_t* payload, size_t len,
                                    uint8_t* out_frame, size_t out_cap);
  static bool decodeUplinkFrame(const uint8_t* frame, size_t buf_len, Sync2wUplinkMeta* out_meta);
  static C5C_SYNC2W_ALWAYS_INLINE bool decodeUplinkFrame(const uint8_t frame[kC5cSync2wFrameBytes],
                                                         Sync2wUplinkMeta* out_meta) {
    return decodeUplinkFrame(frame, kC5cSync2wFrameBytes, out_meta);
  }

  bool enqueueTxAtomic(const uint8_t* data, size_t len);
  int dequeueRxByte();
  Sync2wEdgeAction onClockEdgeIsr(bool level_high, uint64_t now_us);
  bool checkWatchdogExpired(uint64_t now_us) const;

  C5C_SYNC2W_ALWAYS_INLINE const uint8_t* activeTxFrame() const { return active_tx_frame_; }
  C5C_SYNC2W_ALWAYS_INLINE size_t activeTxWireLen() const { return active_wire_len_; }
  C5C_SYNC2W_ALWAYS_INLINE bool activeFrameHasData() const { return active_frame_has_data_; }
  C5C_SYNC2W_ALWAYS_INLINE bool activeFrameIsEmpty() const { return active_frame_is_empty_; }
  C5C_SYNC2W_ALWAYS_INLINE bool activeFrameWasClocked() const { return active_frame_clocked_; }
  C5C_SYNC2W_ALWAYS_INLINE bool isDataAckArmed() const { return data_ack_armed_; }
  C5C_SYNC2W_ALWAYS_INLINE uint8_t exitPulseStreak() const { return exit_pulse_streak_; }
  C5C_SYNC2W_ALWAYS_INLINE Sync2wState state() const { return state_; }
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
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlFramesOk() const { return dl_frames_ok_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlFramesDup() const { return dl_frames_dup_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlFramesErr() const { return dl_frames_err_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t dlRestarts() const { return dl_restarts_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t coalescedGlitches() const { return coalesced_glitches_; }
  C5C_SYNC2W_ALWAYS_INLINE uint32_t resyncCount() const { return resync_count_; }

 private:
  static_assert((kC5cSync2wTxRingCap & (kC5cSync2wTxRingCap - 1U)) == 0U, "TX ring power-of-two");
  static_assert((kC5cSync2wRxRingCap & (kC5cSync2wRxRingCap - 1U)) == 0U, "RX ring power-of-two");
  static_assert(kC5cSync2wFrameBytes == 64U, "SYNC-2W buffer must match 64B GPSPI2 W0..W15");
  static_assert(kC5cSync2wMinUplinkBytes == 7U, "SYNC-2W v3 min uplink frame is 7B");
  static_assert(kC5cSync2wMinUplinkBytes + kC5cSync2wMaxTxPayload == kC5cSync2wFrameBytes,
                "SYNC-2W v3 uplink layout mismatch");
  static_assert(3U + kC5cSync2wMaxDlPayload + 2U == kC5cSync2wMaxDlFrameBytes,
                "SYNC-2W downlink layout mismatch");

  uint8_t buildVerFlagsIsr() const;
  C5C_SYNC2W_ALWAYS_INLINE void writeUplinkCrcIsr(size_t n);
  void loadEmptyFrameIsr();
  void prepareNextTxFrameIsr();
  void refreshActiveHeaderFlagsIsr();
  C5C_SYNC2W_ALWAYS_INLINE void resetDownlinkBufferIsr();
  C5C_SYNC2W_ALWAYS_INLINE void pushDlBitIsr(uint8_t bit);
  C5C_SYNC2W_ALWAYS_INLINE void markDlErrorIsr();
  C5C_SYNC2W_ALWAYS_INLINE Sync2wEdgeAction finishToUplinkIsr();
  Sync2wEdgeAction resyncToUplinkIsr();
  void commitDownlinkIsr();
  Sync2wEdgeAction handleUplinkPulseIsr(uint64_t pulse_us, uint64_t now_us, bool ack_gap_ok);
  Sync2wEdgeAction handleDownlinkPulseIsr(uint64_t pulse_us, uint64_t now_us);

  uint8_t     tx_ring_[kC5cSync2wTxRingCap];
  size_t      tx_head_, tx_tail_, tx_count_;
  uint8_t     rx_ring_[kC5cSync2wRxRingCap];
  size_t      rx_head_, rx_tail_, rx_count_;
  uint8_t     active_tx_frame_[kC5cSync2wFrameBytes];
  uint8_t     active_wire_len_, tx_seq_, rx_ack_seq_, exit_pulse_streak_;
  bool        active_frame_has_data_, active_frame_is_empty_, active_frame_clocked_;
  bool        has_rx_ack_seq_, ack_dirty_, dl_err_flag_, dl_dup_flag_, data_ack_armed_;
  Sync2wState state_;
  bool        exit_requested_, in_high_, dirty_pulse_, has_last_fall_, has_cur_low_gap_;
  uint64_t    rise_us_, last_fall_us_, cur_low_gap_us_, last_frame_activity_us_;
  uint8_t     dl_buf_[kC5cSync2wMaxDlFrameBytes];
  uint16_t    dl_bit_count_;
  uint8_t     dl_byte_count_, dl_cur_byte_;
  bool        dl_malformed_;
  uint32_t    tx_frames_acked_, tx_frames_retried_, dl_frames_ok_, dl_frames_dup_;
  uint32_t    dl_frames_err_, dl_restarts_, coalesced_glitches_, resync_count_;
};

}  // namespace c5c
