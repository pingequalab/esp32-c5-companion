#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_hal.h"
#include "c5c_types.h"

namespace c5c {

struct SweepStats {
  uint16_t observed_count;
  uint16_t updated_indices[kC5cApTableCapacity];
  uint16_t updated_count;
  uint32_t sweep_duration_ms;
  bool     had_error;
};

// Bounds in the same wrapping millisecond clock as ISystemHal::millisNow().
// A half-range or larger span means unknown, never a zero-duration RF event.
struct ApObservationInterval {
  uint32_t earliest_ms;
  uint32_t span_ms;
  bool known() const { return span_ms < 0x80000000UL; }
};

class RadioCore {
 public:
  RadioCore(IRadioHal& radio, ISystemHal& sys);

  void reset();
  void clearApTable();

  // Country & regulatory masks
  bool setCountry(const char* cc);
  const CountryRule& currentCountry() const { return country_; }

  // Channel bitmap splitting (enforces passive-only on 2G ch12-14, 5G DFS ch52-144, ch169-177)
  static void splitActivePassive(const ChannelBitmap& requested,
                                 const CountryRule& rule,
                                 ChannelBitmap& out_active,
                                 ChannelBitmap& out_passive);

  static ChannelBitmap bitmapFromChannelList(const uint8_t* channels, size_t count);
  static ChannelBitmap bitmapForBand(BandMode band, const CountryRule& rule);
  static ChannelBitmap buildInterleavedBitmap(uint8_t bank_idx,
                                              BandMode band,
                                              const CountryRule& rule);
  static bool isChannelAllowedInCountry(uint8_t ch, const CountryRule& rule);
  static bool isTxAllowedChannel(uint8_t ch, const CountryRule& rule);
  static bool bitmapHas2g(const ChannelBitmap& bm);
  static bool bitmapHas5g(const ChannelBitmap& bm);
  static bool bitmapHasAnyChannel(const ChannelBitmap& bm);

  // Execute dual-phase (active + forced-passive) sweep and upsert into static 256-slot table.
  SweepStats runSweep(const ChannelBitmap& requested,
                      uint16_t active_min_ms,
                      uint16_t active_max_ms,
                      uint16_t passive_ms,
                      bool show_hidden = true,
                      bool force_passive_all = false);

  // Non-blocking dual-phase + RF self-heal async sweep state machine.
  // On Sync HALs, completes inline inside startSweepAsync() so callers can immediately consume.
  static constexpr uint32_t kAsyncScanPhaseTimeoutMs = 15000U;

  bool startSweepAsync(ProtocolId owner,
                       const ChannelBitmap& requested,
                       uint16_t active_min_ms,
                       uint16_t active_max_ms,
                       uint16_t passive_ms,
                       bool show_hidden = true,
                       PortId port = kPortUsb,
                       bool force_passive_all = false);
  void tickSweep(uint32_t now_ms);
  void abortSweep();
  void abortSweepByOwner(ProtocolId owner);
  bool isSweepInProgress() const;
  bool isSweepActiveOrCompleted() const { return sweep_state_ != SweepState::Idle; }
  bool isSweepOwnedBy(ProtocolId owner) const {
    return sweep_state_ != SweepState::Idle && sweep_owner_ == owner;
  }
  bool isSweepCompletedFor(ProtocolId owner) const {
    return sweep_state_ == SweepState::Completed && sweep_owner_ == owner;
  }
  bool consumeSweepResult(ProtocolId owner, SweepStats* out_stats);
  ProtocolId sweepOwner() const { return sweep_owner_; }
  PortId sweepPort() const { return sweep_port_; }

  // Upsert a single observation into the 256-entry static dedup table.
  // Returns slot index in [0, kC5cApTableCapacity-1], or -1 if invalid.
  int upsertObservation(const RawApObservation& obs, bool* out_is_new = nullptr);

  // Query AP table
  size_t apCount() const;
  const ApRecord& slot(size_t idx) const { return table_[idx]; }
  ApRecord& slotMut(size_t idx) {
    intervals_[idx] = {0U, UINT32_MAX};
    return table_[idx];
  }
  const ApObservationInterval& slotInterval(size_t idx) const { return intervals_[idx]; }

  // Count APs on a given channel
  uint16_t countOnChannel(uint8_t ch) const;

  // Counters
  uint32_t totalSweeps() const { return total_sweeps_; }
  uint32_t lastSweepMs() const { return last_sweep_ms_; }
  uint32_t networksAddedTotal() const { return networks_added_total_; }
  uint32_t nextGeneration() const { return next_generation_; }

  // Background Evil ESP-NOW broadcast (paused whenever any serial protocol owns scanning)
  void setEspNowPaused(bool paused) { espnow_paused_ = paused; }
  bool isEspNowPaused() const { return espnow_paused_; }
  bool sendEvilApBroadcast(const uint8_t peer_mac[6],
                           uint8_t home_ch,
                           const ApRecord& ap,
                           int32_t board_id = 1);

  void setPromiscuous(bool enable, uint8_t ch);
  void setPromiscuousDataEapol(bool enable);
  void setPromiscuousCallback(PromiscuousCallback cb, void* ctx);
  size_t drainPromiscuousFrames(size_t max_frames = kC5cPromiscDrainBurst);
  uint32_t promiscuousDroppedCount() const { return radio_.promiscuousDroppedCount(); }
  size_t promiscuousQueueUsed() const { return radio_.promiscuousQueueUsed(); }
  bool isPromiscuousActive() const { return promiscuous_active_; }

  // Controlled non-DFS raw 802.11 transmit (immutable DFS 52..144 / passive lockout enforced here)
  bool transmitRaw80211(uint8_t ch, const uint8_t* frame, size_t len, bool en_sys_seq = true);
  uint32_t randomU32() { return radio_.randomU32(); }

  // Radio-Off idle standby power management (never enters USB-breaking light sleep)
  bool setRadioPower(bool enable);
  bool ensureRadioAwake();
  bool isRadioPowered() const { return radio_enabled_; }
  IQmHubHal* qmHubHal() { return radio_.qmHubHal(); }

  // Boot dual-band 0-AP RF calibration self-heal observability (max 1 attempt per boot)
  RfRecalState rfRecalState() const { return rf_recal_state_; }
  bool rfRecalAttempted() const { return rf_recal_attempted_; }
  bool everObservedAp() const { return ever_observed_ap_; }
  bool tryOneShotPhyRecalOnEmptyDualBand();

  // On-demand minimal passive NimBLE GAP Observer forwarding
  bool supportsBleObserver() const;
  bool startBleObserver();
  void stopBleObserver();
  bool isBleObserverActive() const;
  bool startBleScanWindow(uint16_t duration_ms);
  bool isBleScanWindowPending() const;
  void cancelBleScanWindow();
  size_t drainBleObservations(RawBleObservation* out_buf, size_t max_count);

 private:
  enum class SweepState : uint8_t {
    Idle = 0,
    RunningActive,
    RunningPassive,
    RecalActive,
    RecalPassive,
    Completed,
  };

  uint32_t allocGeneration();
  bool setRadioPowerInternal(bool enable, bool abort_active_sweep);
  void ingestPhaseObservations(int n,
                               uint32_t phase_start_ms,
                               uint32_t phase_end_ms,
                               SweepStats& stats,
                               bool seen_slot[kC5cApTableCapacity]);
  bool launchAsyncPhase(const ChannelBitmap& bm, bool passive, uint32_t now_ms);
  void advanceAfterPhaseComplete(uint32_t now_ms);
  void finishSweepAndRecord(uint32_t now_ms);

  IRadioHal&   radio_;
  ISystemHal&  sys_;
  CountryRule  country_;
  ApRecord     table_[kC5cApTableCapacity];
  ApObservationInterval intervals_[kC5cApTableCapacity];
  RawApObservation scratch_buf_[64];
  uint32_t     next_generation_;
  uint32_t     total_sweeps_;
  uint32_t     last_sweep_ms_;
  uint32_t     networks_added_total_;
  bool         espnow_paused_;
  bool         promiscuous_active_;
  bool         radio_enabled_;
  bool         country_dirty_;
  bool         ever_observed_ap_;
  bool         rf_recal_attempted_;
  RfRecalState rf_recal_state_;

  // Static async sweep state (single hardware radio -> single in-flight sweep, zero heap)
  SweepState    sweep_state_;
  ProtocolId    sweep_owner_;
  PortId        sweep_port_;
  ChannelBitmap sweep_active_bm_;
  ChannelBitmap sweep_passive_bm_;
  uint16_t      sweep_active_min_ms_;
  uint16_t      sweep_active_max_ms_;
  uint16_t      sweep_passive_ms_;
  bool          sweep_show_hidden_;
  uint32_t      sweep_t0_ms_;
  uint32_t      sweep_phase_start_ms_;
  SweepStats    sweep_stats_;
  bool          sweep_seen_slot_[kC5cApTableCapacity];
};

}  // namespace c5c
