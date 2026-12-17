#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"
#include "../core/settings_store.h"

namespace c5c {

// Independent lightweight Evil background sidecar (~3KB, compiled out when C5C_ENABLE_PROTO_EVIL=0)
struct EvilSlotState {
  uint32_t generation;
  uint32_t last_sent_ms;
  int8_t   last_sent_rssi;
  uint8_t  sent_once;
  uint8_t  pending_tx;
  uint8_t  reserved;
};
static_assert(sizeof(EvilSlotState) == 12,
              "EvilSlotState must stay compact at 12 bytes");
static_assert(sizeof(EvilSlotState) * kC5cApTableCapacity <= 3072,
              "Evil sidecar must stay within 3KB static RAM budget");

class ProtoEvil final : public IProtocolAdapter {
 public:
  ProtoEvil(RadioCore& radio,
            ITransportHal& transport,
            ISystemHal& sys,
            RadioArbiter* arbiter = nullptr,
            SettingsStore* settings = nullptr);

  const ProtocolDescriptor& descriptor() const override;
  MatchResult matchLine(const char* line,
                        size_t len,
                        bool is_active_session,
                        PortId port) const override;
  void reset() override;
  void handleLine(const LineContext& ctx, DispatchEffect& effect) override;
  void onTick(uint32_t now_ms) override;

  void resetDefaults();
  void syncFromSettings();
  void clearSidecar();

  // Periodic background wardriving step (ESP-NOW 124B broadcast on Ch1)
  void tickBackground(uint32_t now_ms);

  bool wardEnabled() const { return ward_enabled_; }
  bool scanRunning() const { return scan_running_; }
  bool isRadioBusy() const override { return manual_scan_pending_; }
  bool blocksIdleQuiet() const override {
    return manual_scan_pending_ && (manual_scan_port_ == kPortUart1);
  }
  bool wantsBackgroundRadio() const override { return ward_enabled_ && scan_running_; }
  BandMode bandMode() const { return band_mode_; }
  uint32_t apSentTotal() const { return ap_sent_total_; }

  // Emit boot banner to USB-CDC only (never touches UART1 QUIET_HIZ)
  void emitBootBannerUsb();

 private:
  void persistSettings();
  void cancelManualScan();
  void finishManualScan();
  void cancelBgSweep();
  void clearPendingTx();
  bool isActiveChannel(uint8_t ch) const;
  void processBackgroundSweepResults(const SweepStats& st);
  bool drainPendingEspNowTx(uint32_t now_ms);
  void runBackgroundSlice(uint32_t now_ms);
  void sendLine(PortId target, const char* s);
  void sendFmt(PortId target, const char* fmt, ...);
  void sendIdent(PortId target, bool framed, uint8_t seq);
  void sendInfo(PortId target);
  void sendChannelList(PortId target, bool framed, uint8_t seq);
  void sendScanList(PortId target, bool framed, uint8_t seq);
  void sendHelp(PortId target);
  void resetActiveChannelsForBand(BandMode band);
  void updateBandModeFromChannels();
  bool parseChannelCsv(const char* csv, bool replace);
  static bool parseStrictUint(const char* s, uint32_t* out);
  static bool parseMac(const char* s, uint8_t out[6]);
  static MatchResult matchFramedCmd(const char* s, size_t len);

  RadioCore&     radio_;
  ITransportHal& transport_;
  ISystemHal&    sys_;
  RadioArbiter*  arbiter_;
  SettingsStore* settings_;

  bool         ward_enabled_;
  bool         scan_running_;
  bool         deauth_enabled_;
  bool         sniff_enabled_;
  bool         led_enabled_;
  BandMode     band_mode_;
  WardScanMode scan_mode_;

  uint16_t active_min_ms_;
  uint16_t active_max_ms_;
  uint16_t passive_ms_;
  uint16_t tx_pace_ms_;
  uint8_t  rssi_delta_db_;
  uint32_t ward_history_reset_ms_;
  uint32_t scan_interval_ms_;
  uint32_t last_bg_sweep_ms_;
  uint32_t last_scan_ms_;
  uint32_t ap_sent_total_;

  uint8_t espnow_peer_mac_[6];
  uint8_t espnow_channel_;

  uint8_t active_channels_[kC5cMaxChannels];
  size_t  active_channel_count_;
  size_t  bg_cursor_;
  uint32_t last_espnow_tx_ms_;
  bool     has_espnow_tx_;
  uint16_t pending_tx_count_;
  uint16_t tx_drain_cursor_;
  bool     bg_cycle_pause_pending_;

  bool    manual_scan_pending_;
  bool    manual_scan_lease_held_;
  PortId  manual_scan_port_;
  bool    manual_scan_framed_;
  uint8_t manual_scan_seq_;
  bool    bg_sweep_pending_;
  bool    bg_lease_held_;

  EvilSlotState sidecar_[kC5cApTableCapacity];
};

}  // namespace c5c
