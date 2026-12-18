#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/c5c_board_config.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"
#include "../core/c5p_v2_codec.h"
#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"

namespace c5c {

// Per-channel spectrum accumulator for MSG_SPEC_HIST (0x22)
struct C5pV2SpecBin {
  int8_t  peak_rssi;
  int8_t  ema_floor;
  uint8_t ap_cnt;
  uint8_t airtime_score;
};

// 256-slot sliding TTL deduplication entry for P3 repeated Beacon filtering
struct C5pV2DedupeEntry {
  uint32_t key;
  uint16_t last_seen_s;
  int8_t   last_rssi;
  uint8_t  flags;
};

// Zero-persistent-RAM session state stored inside CompanionEngine's 4096 B SessionScratchPool
struct C5pV2ScratchPool {
  uint8_t  rx_cobs[c5pv2::kMaxWireBytes + 2U];
  uint16_t rx_len;
  bool     rx_overflow;
  uint8_t  tx_seq;

  // 2PC baud switch & verification
  uint32_t pending_baud;
  uint16_t pending_token;
  uint32_t baud_verify_start_ms;

  // Heartbeat & circuit breaker
  uint32_t last_rx_valid_ms;
  uint32_t last_hb_tx_ms;
  uint32_t last_spec_tx_ms;
  uint8_t  frm_err_count;

  // Continuous scan / sniff state
  c5pv2::ScanCfgMode scan_mode;
  uint8_t            band_mask;
  uint8_t            fixed_ch;
  uint8_t            cfg_flags;
  uint8_t            k3_bank_idx;
  uint8_t            cur_ch;
  uint8_t            cur_dwell_ms;
  uint16_t           sweep_seq;
  uint32_t           last_reported_gen;
  uint32_t           next_sweep_allowed_ms;
  bool               v2_sweep_running;
  bool               sniff_active;

  // Spectrum histogram accumulators (13 x 2.4G + 25 x 5G)
  C5pV2SpecBin       bins_2g[c5pv2::kSpecBins2gCount];
  C5pV2SpecBin       bins_5g[c5pv2::kSpecBins5gCount];
  int8_t             noise_calib;

  // QoS backpressure drop counters (reported in MSG_HEARTBEAT)
  uint16_t           drop_p0;
  uint16_t           drop_p1;
  uint16_t           drop_p2;
  uint16_t           drop_p3;

  // Controlled non-DFS TX challenge-response lease & 20fps sliding window
  uint32_t           tx_nonce;
  bool               tx_challenge_pending;
  bool               tx_armed;
  uint32_t           tx_lease_until_ms;
  uint32_t           tx_window_ms[kC5pV2TxMaxFps];
  uint8_t            tx_window_head;
  uint8_t            tx_window_count;

  // 256-slot sliding TTL dedupe hash table
  C5pV2DedupeEntry   dedupe[256];
};

static_assert(sizeof(C5pV2ScratchPool) <= kC5cSessionPoolBytes,
              "C5pV2ScratchPool must fit inside the shared 4096 B SessionScratchPool");

// C5+ Neutral Protocol (CC0 1.0):
//   - v1.0 compact TSV / JSONL mode (100% backward compatible, zero session lock)
//   - v2.0 2PC 921600 + COBS+CRC16 binary stream + K=3 interleaving + MSG_SPEC_HIST +
//     4-level QoS backpressure + controlled non-DFS 802.11 TX & dead-man switch
class ProtoC5Plus final : public IProtocolAdapter {
 public:
  enum class V2State : uint8_t {
    Off = 0,
    Negotiated = 1,
    BaudVerify = 2,
    Active = 3,
  };

  ProtoC5Plus(RadioCore& radio,
              ITransportHal& transport,
              RadioArbiter* arbiter = nullptr,
              ISystemHal* sys = nullptr);

  const ProtocolDescriptor& descriptor() const override;
  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override;
  void reset() override;
  void onSessionEnter(PortId port, void* scratch_pool, size_t pool_bytes) override;
  void onSessionExit() override;
  void handleLine(const LineContext& ctx, DispatchEffect& effect) override;
  void onTick(uint32_t now_ms) override;
  void onTickEffect(uint32_t now_ms, DispatchEffect& effect) override;
  void onRawByte(PortId port, uint8_t byte, DispatchEffect& effect) override;
  void onPortHardwareError(PortId port, DispatchEffect& effect) override;
  void onPromiscuousFrame(const PromiscuousFrame& frame) override;

  bool isSessionActive() const override { return v2_state_ != V2State::Off; }
  PortId sessionPort() const override {
    return (v2_state_ != V2State::Off) ? v2_port_ : kC5cMaxPorts;
  }
  bool isRadioBusy() const override;
  bool blocksIdleQuiet() const override;

  bool jsonMode() const { return json_mode_; }
  V2State v2State() const { return v2_state_; }
  bool isTxArmed() const { return pool_ != nullptr && pool_->tx_armed; }

 private:
  enum class QosClass : uint8_t {
    P0Control = 0,
    P0Sniff   = 1,
    P1Primary = 2,
    P2Probe   = 3,
    P3Beacon  = 4,
  };

  void cancelPendingScan();
  void finishPendingScan();
  void sendLine(PortId target, const char* s);
  void emitHello(PortId target);
  void emitHelloV2Ack(PortId target);
  void emitScanResults(PortId target);
  static void sanitizeTsv(const uint8_t* src, size_t src_len, char* out, size_t out_cap);
  static void escapeJson(const uint8_t* src, size_t src_len, char* out, size_t out_cap);

  // v2.0 helpers
  uint32_t currentMs() const { return sys_ ? sys_->millisNow() : last_tick_ms_; }
  void initV2Scratch(uint32_t now_ms);
  void stopV2RadioActivities();
  void disarmTx();
  void tripCircuitBreaker(DispatchEffect& effect);

  bool sendV2Frame(c5pv2::MsgType type,
                   uint8_t flags,
                   const uint8_t* payload,
                   size_t payload_len,
                   QosClass qos);
  void sendV2Ack(c5pv2::MsgType ref_type, uint8_t ref_seq);
  void sendV2Err(c5pv2::MsgType ref_type, uint8_t ref_seq, c5pv2::ErrCode code);
  void emitV2Heartbeat(uint32_t now_ms);
  void emitV2SpecHist(uint32_t now_ms);
  void emitV2ApRecord(const ApRecord& ap, uint32_t now_ms, QosClass qos);
  void emitV2EapolFragmented(const PromiscuousFrame& frame, c5pv2::SniffKind kind);

  void handleV2Frame(const c5pv2::DecodedFrame& frame, uint32_t now_ms, DispatchEffect& effect);
  void launchNextV2Sweep(uint32_t now_ms);
  void consumeV2SweepIfReady(uint32_t now_ms);
  void updateSpecFromChannelObs(uint8_t ch, int8_t rssi, uint8_t ap_count_hint, uint8_t airtime_inc);
  void decaySpecBins();
  bool shouldFilterBeaconDedupe(const uint8_t bssid[6], uint8_t ch, int8_t rssi, uint32_t now_ms);

  static bool parseV2BaudCmd(const char* line,
                             size_t len,
                             uint32_t* out_baud,
                             uint16_t* out_token);

  RadioCore&        radio_;
  ITransportHal&    transport_;
  RadioArbiter*     arbiter_;
  ISystemHal*       sys_;
  C5pV2ScratchPool* pool_;

  bool     json_mode_;
  bool     scan_pending_;
  bool     scan_lease_held_;
  PortId   scan_port_;

  V2State  v2_state_;
  PortId   v2_port_;
  bool     v2_lease_held_;
  uint32_t last_tick_ms_;
};

}  // namespace c5c
