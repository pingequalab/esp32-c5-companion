#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/radio_arbiter.h"
#include "../core/radio_core.h"
#include "../core/c5c_hal.h"
#include "../core/c5c_protocol.h"
#include "../core/c5c_types.h"
#include "../core/settings_store.h"
#include "../core/qm_hub.h"

namespace c5c {

// Compact 12-byte Wi-Fi BSSID deduplication entry stored inside the 32KB SessionScratchPool.
struct QmWifiDedupEntry {
  uint32_t last_reported_ms;
  uint8_t  bssid[6];
  int8_t   strongest_rssi;
  int8_t   weakest_rssi;
};
static_assert(sizeof(QmWifiDedupEntry) == 12,
              "QmWifiDedupEntry must stay compact at 12 bytes");

// Compact 12-byte BLE address deduplication entry (reserved for QM-02 on-demand NimBLE @B).
struct QmBleDedupEntry {
  uint32_t last_reported_ms;
  uint8_t  addr[6];
  int8_t   strongest_rssi;
  int8_t   weakest_rssi;
};
static_assert(sizeof(QmBleDedupEntry) == 12,
              "QmBleDedupEntry must stay compact at 12 bytes");

struct QmScratchPoolLayout {
  QmWifiDedupEntry wifi_entries[kC5cQmWifiDedupSlots];     // 2048 * 12 = 24,576 B
  QmBleDedupEntry  ble_entries[kC5cQmBleDedupSlots];       //  512 * 12 =  6,144 B
  uint32_t         wifi_used[kC5cQmWifiDedupSlots / 32U];  //   64 *  4 =    256 B
  uint32_t         ble_used[kC5cQmBleDedupSlots / 32U];    //   16 *  4 =     64 B
  uint8_t          ble_meta[kC5cQmBleDedupSlots];          //  512 *  1 =    512 B
};
static_assert(sizeof(QmScratchPoolLayout) <= kC5cSessionPoolBytes,
              "QmScratchPoolLayout must fit within the 32KB SessionScratchPool");
static_assert(sizeof(QmHub) <= kC5cSessionPoolBytes,
              "QmHub must fit within the 32KB SessionScratchPool");
static_assert(kC5cQmWifiDedupSlots > 0U &&
                  (kC5cQmWifiDedupSlots & (kC5cQmWifiDedupSlots - 1U)) == 0U,
              "kC5cQmWifiDedupSlots must be a power of two");
static_assert(kC5cQmBleDedupSlots > 0U &&
                  (kC5cQmBleDedupSlots & (kC5cQmBleDedupSlots - 1U)) == 0U,
              "kC5cQmBleDedupSlots must be a power of two");

struct QmScanSlice {
  ChannelBitmap bitmap;
  bool          passive;
};

// Quartermaster Node serial protocol v1 scanner and native direct-node hub.
// Implemented from the public protocol specification.
class ProtoQuartermaster final : public IProtocolAdapter, private IQmHubOutput {
 public:
  static constexpr uint8_t  kMaxSlices = 5U;
  // W: kind + 11 commas + maximum decimal/hex field widths + 32-byte SSID.
  static constexpr size_t kMaxNativeWifiBodyBytes = 1U + 11U + 10U + 10U + 17U + 4U +
      3U + 5U + 3U + 3U + 3U + 4U + 64U;
  static constexpr size_t kMaxTimedWifiWireBytes = 5U + 48U + kMaxNativeWifiBodyBytes;
  static_assert(kMaxTimedWifiWireBytes <= 210U, "Timed Wi-Fi must fit native leaf transport");
  static_assert(kMaxTimedWifiWireBytes + 16U <= kC5cMaxLineBytes,
                "Relayed timed Wi-Fi must fit the existing host line limit");
  // Pre-start admission watermark (ESP-IDF 5.5 TLSF post-#STOP split reports 24,564 B = 24 KiB - 12 B header;
  // 16 KiB avoids the TLSF bucket cliff while remaining well above NimBLE's ~5 KiB host stack / ~6.4 KiB ring)
  static constexpr uint32_t kBleMinLargestBlockBytes        = 16384UL;  // 16 KiB
  static constexpr uint32_t kBleMinFreeHeapBytes            = 65536UL;  // 64 KiB
  // Post-start runtime safety floor (HIL-calibrated on ESP32-C5 4MB no-PSRAM: ~40.5 KiB free / ~23.5 KiB largest block)
  static constexpr uint32_t kBleRuntimeMinLargestBlockBytes = 12288UL;  // 12 KiB
  static constexpr uint32_t kBleRuntimeMinFreeHeapBytes     = 24576UL;  // 24 KiB
  static constexpr uint16_t kBleSliceDurationMs             = 200U;     // 200 ms stagger window
  static constexpr uint8_t  kBleMetaAddrRandom       = (1U << 0);
  static constexpr uint8_t  kBleMetaReportedName     = (1U << 1);
  static constexpr uint8_t  kBleMetaReportedMfg      = (1U << 2);

  ProtoQuartermaster(RadioCore& radio,
                     ITransportHal& transport,
                     ISystemHal& sys,
                     RadioArbiter* arbiter = nullptr,
                     SettingsStore* settings = nullptr);
  ~ProtoQuartermaster() override { destroyHub(); }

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

  bool isSessionActive() const override { return session_active_; }
  bool isRadioBusy() const override {
    return running_ || (hub_ && hub_->isHub()) || hubCleanupPending();
  }
  bool blocksIdleQuiet() const override { return isRadioBusy() && (active_port_ == kPortUart1); }

  void stopSession();

  // Compute NMEA-style XOR checksum of bytes in [data, data + len)
  static uint8_t computeXor(const char* data, size_t len);

  // Verify optional "*hh" checksum at end of a '#' host command.
  // Returns true if no checksum present OR checksum matches.
  // Writes payload length (excluding "*hh") into *out_body_len.
  static bool verifyOptionalChecksum(const char* line,
                                     size_t len,
                                     size_t* out_body_len);

  static bool isRecognizedCommand(const char* cmd, size_t clen);
  static bool isAllowedC5LedGpio(int gpio);
  static uint32_t hashMac6(const uint8_t mac[6]);
  static uint32_t hashBleAddr(const uint8_t addr[6], uint8_t addr_type);

  bool isRunning() const { return running_; }
  bool hasScratchPool() const { return pool_ != nullptr; }
  uint32_t linesDropped() const { return lines_dropped_; }
  uint32_t nextSeq() const { return seq_; }
  uint8_t sliceCount() const { return slice_count_; }
  const QmScanSlice& sliceAt(uint8_t idx) const { return slices_[idx]; }
  uint32_t sweepsCompleted() const { return sweeps_completed_; }
  uint32_t lastFullSweepMs() const { return last_full_sweep_ms_; }
  uint32_t networksReported() const { return networks_reported_; }
  uint32_t devicesReported() const { return devices_reported_; }
  size_t wifiDedupCount() const;
  size_t bleDedupCount() const;
  bool isBleActive() const { return ble_active_; }
  bool isBleDisabledLowMem() const { return ble_disabled_low_mem_; }
  bool isBleWindowPending() const { return ble_window_pending_; }

 private:
  bool emitHubRecord(char kind, const char* fields, bool sequenced) override;
  bool handleHubCommand(PortId target, const char* cmd, const char* args, uint32_t now_ms);
  void destroyHub();
  void syncHubWithHal();
  bool hubCleanupPending() const {
    IQmHubHal* hal = radio_.qmHubHal();
    return hal && !hal->cleanupComplete() && !hub_;
  }
  void clearPool();
  bool isWifiSlotUsed(size_t idx) const;
  void markWifiSlotUsed(size_t idx);
  void lookupWifiDedupSlot(const uint8_t bssid[6],
                           uint32_t now_ms,
                           size_t* out_idx,
                           bool* out_found) const;
  bool isBleSlotUsed(size_t idx) const;
  void markBleSlotUsed(size_t idx);
  void lookupBleDedupSlot(const uint8_t addr[6],
                          uint8_t addr_type,
                          uint32_t now_ms,
                          size_t* out_idx,
                          bool* out_found) const;
  bool checkBleAdmissionHeap() const;
  bool checkBleRuntimeHeap() const;
  void teardownBleObserver();
  void degradeBleLowMemory(PortId target);
  void tryActivateBleObserver(PortId target);
  void drainAndEmitBleObservations(uint32_t emit_ms);
  void emitBleSightingIfDue(PortId target, const RawBleObservation& obs, uint32_t emit_ms);
  bool advanceSliceAfterWifiOrBle(uint32_t end_ms);
  void rebuildScanSlices();
  bool sendFramed(PortId target, const char* body_without_at_and_star);
  void emitIdentity(PortId target,
                              const uint8_t factory_mac[6],
                              const char factory_hex12[13]);
  void emitHello(PortId target);
  void emitAck(PortId target, const char* cmd, bool ok, const char* detail);
  void emitLog(PortId target, const char* note);
  void emitStatus(PortId target, uint32_t now_ms);
  void emitSightingIfDue(PortId target, const ApRecord& ap,
                        const ApObservationInterval& interval, uint32_t emit_ms);
  void handleClock(PortId target, const char* args);
  void invalidateTiming();
  void processSliceCompletion(const SweepStats& st);
  void launchAsyncSlice(uint32_t now_ms);
  void handlePlan(PortId target, const char* args);
  void handleIdent(PortId target, const char* args);
  void handleLed(PortId target, const char* args);

  static void sanitizeFreeText(const char* in, char* out, size_t out_cap);
  static void encodeHexLower(const uint8_t* in, size_t in_len, char* out, size_t out_cap);
  static bool parseHexU32(const char* s, uint32_t* out);
  static bool parseDecU32(const char* s, uint32_t* out);

  RadioCore&           radio_;
  ITransportHal&       transport_;
  ISystemHal&          sys_;
  RadioArbiter*        arbiter_;
  SettingsStore*       settings_;
  QmScratchPoolLayout* pool_;
  void*               scratch_;
  QmHub*              hub_;

  PortId      active_port_;
  bool        session_active_;
  bool        running_;
  bool        has_plan_;
  ScanPlan    plan_;
  QmScanSlice slices_[kMaxSlices];
  uint8_t     slice_count_;
  uint8_t     slice_idx_;

  uint32_t seq_;
  uint32_t timing_boot_;
  uint32_t timing_started_ms_;
  char timing_session_[17];
  uint32_t lines_dropped_;
  uint32_t sweeps_completed_;
  uint32_t last_full_sweep_ms_;
  uint32_t networks_reported_;
  uint32_t devices_reported_;
  uint32_t ble_window_start_ms_;
  uint32_t last_host_line_ms_;
  uint32_t last_status_ms_;
  uint32_t last_hello_ms_;
  uint32_t cycle_start_ms_;
  uint32_t last_cycle_end_ms_;
  uint32_t cycle_observed_count_;
  bool     cycle_had_error_;
  bool     slices_cover_dual_band_;
  bool     has_completed_cycle_;
  bool     sweep_pending_;
  bool     ble_active_;
  bool     ble_window_pending_;
  bool     ble_disabled_low_mem_;
  bool     reset_note_emitted_;
};

}  // namespace c5c
