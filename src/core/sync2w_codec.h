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

namespace c5c {

enum class Sync2wState : uint8_t {
  UplinkSpi = 0,
  DownlinkPwm = 1,
  Exiting = 2,
};

enum class Sync2wEdgeAction : uint8_t {
  None = 0,
  ReloadTxFrame = 1,
  EnterDownlink = 2,
  ExitToUart = 3,
};

enum class Sync2wCmdParse : uint8_t {
  NotSync2w = 0,
  Valid = 1,
  InvalidChecksum = 2,
  InvalidArg = 3,
};

// Uplink ver_flags bit definitions (low 4 bits; high 4 bits carry kC5cSync2wProtoVer = 1)
static constexpr uint8_t kSync2wFlagMoreTx = 0x01U;
static constexpr uint8_t kSync2wFlagRxFull = 0x02U;
static constexpr uint8_t kSync2wFlagDlErr  = 0x04U;
static constexpr uint8_t kSync2wFlagDlDup  = 0x08U;

struct Sync2wUplinkMeta {
  uint8_t magic = 0U;
  uint8_t version = 0U;
  uint8_t flags = 0U;
  uint8_t tx_seq = 0U;
  uint8_t rx_ack_seq = 0U;
  uint8_t payload_len = 0U;
  bool    is_empty_fast = false;
  bool    crc_ok = false;
};

// Protocol-agnostic SYNC-2W v1 transparent two-wire synchronous transport codec.
// Zero dynamic heap allocation; all ISR-reachable methods are marked C5C_SYNC2W_IRAM
// and avoid Flash-resident libc calls so GPIO interrupts stay safe during NVS writes.
class Sync2WireCodec {
 public:
  Sync2WireCodec();

  // Resets all rings, sequence counters, pulse detector, and loads an initial 64B empty frame.
  void reset(uint64_t now_us);

  // Pure static protocol helpers (host + MCU shared)
  static uint16_t crc16Ccitt(const uint8_t* data, size_t len);
  static uint8_t computeNmeaXor(const char* data, size_t len);
  static Sync2wCmdParse parseControlCommand(const char* line, size_t len, uint8_t* out_mode);
  static size_t formatAckLine(char* out, size_t out_cap, const char* status, const char* detail);

  // Wire frame helpers (used by host tests & diagnostics)
  static size_t encodeDownlinkFrame(uint8_t dl_seq,
                                    const uint8_t* payload,
                                    size_t len,
                                    uint8_t* out_frame,
                                    size_t out_cap);
  static bool decodeUplinkFrame(const uint8_t frame[kC5cSync2wFrameBytes],
                                Sync2wUplinkMeta* out_meta);

  // Atomic TX enqueue (all-or-nothing backpressure guard: never writes partial lines).
  // Caller must hold ISR-safe critical section when concurrent with onClockEdgeIsr().
  bool enqueueTxAtomic(const uint8_t* data, size_t len);

  // Single-byte RX pop for CompanionEngine main loop (-1 if empty).
  // Caller must hold ISR-safe critical section when concurrent with onClockEdgeIsr().
  int dequeueRxByte();

  // ISR entrypoint for GPIO6 (FSPICLK_IN) both-edge pulse discrimination & frame state machine.
  Sync2wEdgeAction onClockEdgeIsr(bool level_high, uint64_t now_us);

  // Primes an idle empty frame with newly queued TX bytes only when bus has been LOW for >=50us.
  // Returns true if activeTxFrame() was updated and hardware GPSPI2 must be reloaded.
  bool tryPrimeIdleTxFrame(uint64_t now_us);

  // Watchdog check: returns true if no valid SYNC-2W frame/control heartbeat occurred for >=30s.
  bool checkWatchdogExpired(uint64_t now_us) const;

  // Inspection & diagnostics (activeTxFrame is always_inline so ISR never jumps to Flash)
  __attribute__((always_inline)) inline const uint8_t* activeTxFrame() const {
    return active_tx_frame_;
  }
  bool activeFrameIsEmpty() const { return active_frame_is_empty_; }
  bool activeFrameWasClocked() const { return active_frame_clocked_; }
  Sync2wState state() const { return state_; }
  bool isExitRequested() const { return exit_requested_; }

  size_t txAvailable() const { return tx_count_; }
  size_t txFreeSpace() const { return kC5cSync2wTxRingCap - tx_count_; }
  size_t rxAvailable() const { return rx_count_; }
  size_t rxFreeSpace() const { return kC5cSync2wRxRingCap - rx_count_; }

  uint8_t currentTxSeq() const { return tx_seq_; }
  uint8_t lastRxAckSeq() const { return rx_ack_seq_; }
  bool hasRxAckSeq() const { return has_rx_ack_seq_; }

  uint32_t txFramesAcked() const { return tx_frames_acked_; }
  uint32_t txFramesRetried() const { return tx_frames_retried_; }
  uint32_t dlFramesOk() const { return dl_frames_ok_; }
  uint32_t dlFramesDup() const { return dl_frames_dup_; }
  uint32_t dlFramesErr() const { return dl_frames_err_; }
  uint32_t dlRestarts() const { return dl_restarts_; }
  uint32_t coalescedGlitches() const { return coalesced_glitches_; }

 private:
  static_assert((kC5cSync2wTxRingCap & (kC5cSync2wTxRingCap - 1U)) == 0U,
                "kC5cSync2wTxRingCap must be power of two");
  static_assert((kC5cSync2wRxRingCap & (kC5cSync2wRxRingCap - 1U)) == 0U,
                "kC5cSync2wRxRingCap must be power of two");
  static_assert(kC5cSync2wFrameBytes == 64U, "SYNC-2W uplink frame must match 64B GPSPI2 W0..W15");
  static_assert(5U + kC5cSync2wMaxTxPayload + 2U == kC5cSync2wFrameBytes,
                "SYNC-2W uplink layout mismatch");
  static_assert(3U + kC5cSync2wMaxDlPayload + 2U == kC5cSync2wMaxDlFrameBytes,
                "SYNC-2W downlink layout mismatch");

  uint8_t buildVerFlagsIsr() const;
  void writeUplinkCrcIsr();
  void loadEmptyFrameIsr();
  void prepareNextTxFrameIsr();
  void refreshActiveHeaderFlagsIsr();
  void resetDownlinkBufferIsr();
  void commitDownlinkIsr();
  Sync2wEdgeAction handleUplinkPulseIsr(uint64_t pulse_us, uint64_t now_us);
  Sync2wEdgeAction handleDownlinkPulseIsr(uint64_t pulse_us, uint64_t now_us);

  uint8_t  tx_ring_[kC5cSync2wTxRingCap];
  size_t   tx_head_;
  size_t   tx_tail_;
  size_t   tx_count_;

  uint8_t  rx_ring_[kC5cSync2wRxRingCap];
  size_t   rx_head_;
  size_t   rx_tail_;
  size_t   rx_count_;

  uint8_t  active_tx_frame_[kC5cSync2wFrameBytes];
  bool     active_frame_has_data_;
  bool     active_frame_is_ack_only_;
  bool     active_frame_is_empty_;
  bool     active_frame_clocked_;

  uint8_t  tx_seq_;
  uint8_t  rx_ack_seq_;
  bool     has_rx_ack_seq_;
  bool     ack_dirty_;
  bool     dl_err_flag_;
  bool     dl_dup_flag_;

  Sync2wState state_;
  bool        exit_requested_;
  bool        in_high_;
  bool        dirty_pulse_;
  uint64_t    rise_us_;
  uint64_t    last_edge_us_;
  uint64_t    last_frame_activity_us_;

  uint8_t  dl_buf_[kC5cSync2wMaxDlFrameBytes];
  uint16_t dl_bit_count_;
  uint8_t  dl_byte_count_;
  uint8_t  dl_cur_byte_;
  bool     dl_malformed_;

  uint32_t tx_frames_acked_;
  uint32_t tx_frames_retried_;
  uint32_t dl_frames_ok_;
  uint32_t dl_frames_dup_;
  uint32_t dl_frames_err_;
  uint32_t dl_restarts_;
  uint32_t coalesced_glitches_;
};

}  // namespace c5c
