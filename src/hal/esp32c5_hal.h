#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <atomic>
#include <esp_event.h>
#include <esp_intr_alloc.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/task.h>
#include <stdint.h>

#include "../core/promiscuous_ring.h"
#include "../core/sync2w_codec.h"
#include "../core/c5c_hal.h"
#include "qm_hub_hal.h"

namespace c5c {

class Esp32C5Hal : public IRadioHal,
                   public ITransportHal,
                   public ISettingsHal,
                   public ISystemHal {
 public:
  Esp32C5Hal();

  void begin();
  void pollBootButtonReset();
  void pollLedIdent();

  // Generalized PortId RX draining helpers for main loop
  uint32_t consumePortRxErrorCount(PortId port);
  bool consumePortRxErrorFlag(PortId port);
  int readPortByte(PortId port);

  // Backward-compatible USB/UART1 RX draining wrappers
  bool consumeUartRxErrorFlag() { return consumePortRxErrorFlag(kPortUart1); }
  int readUsbByte() { return readPortByte(kPortUsb); }
  int readUartByte() { return readPortByte(kPortUart1); }

  // IRadioHal
  IQmHubHal* qmHubHal() override {
#if C5C_ENABLE_PROTO_QM
    return &qm_hub_;
#else
    return nullptr;
#endif
  }
  bool applyCountry(const CountryRule& rule) override;
  int scanBitmap(const ScanRequest& req,
                 RawApObservation* out_buf,
                 size_t max_count) override;
  RadioScanMode supportedScanMode() const override;
  bool startScanAsync(const ScanRequest& req) override;
  AsyncScanPoll pollScanAsync() override;
  int collectScanAsync(RawApObservation* out_buf, size_t max_count) override;
  void abortScanAsync() override;
  bool espNowSendAp(const uint8_t peer_mac[6],
                    uint8_t home_ch,
                    const EvilStructMessage& msg) override;
  void setPromiscuous(bool enable, uint8_t channel) override;
  void setPromiscuousDataEapol(bool enable) override;
  void setPromiscuousCallback(PromiscuousCallback cb, void* ctx) override;
  size_t drainPromiscuousFrames(size_t max_frames = kC5cPromiscDrainBurst) override;
  uint32_t promiscuousDroppedCount() const override { return promisc_ring_.droppedCount(); }
  size_t promiscuousQueueUsed() const override { return promisc_ring_.size(); }
  bool transmitRaw80211(uint8_t channel,
                        const uint8_t* frame,
                        size_t len,
                        bool en_sys_seq) override;
  uint32_t randomU32() override;
  bool setRadioEnabled(bool enable) override;
  bool isRadioEnabled() const override { return radio_enabled_; }
  bool erasePhyCalData() override;
  bool supportsBleObserver() const override;
  bool startBleObserver() override;
  void stopBleObserver() override;
  bool isBleObserverActive() const override { return ble_observer_active_; }
  bool startBleScanWindow(uint16_t duration_ms) override;
  bool isBleScanWindowPending() const override;
  void cancelBleScanWindow() override;
  size_t drainBleObservations(RawBleObservation* out_buf, size_t max_count) override;
  // Trampoline entrypoint invoked exclusively by NimBLE host task callback
  void handleBleGapEventInternal(void* raw_event, uint32_t epoch);

  // ITransportHal
  bool writeLine(Origin target, const char* data, size_t len) override;
  bool writeLinePort(PortId port, const char* data, size_t len) override;
  bool writeRawBytes(PortId port, const uint8_t* data, size_t len) override;
  void uartTxAttach() override;
  void uartTxDetach() override;
  bool isUartTxAttached() const override {
    return uart_tx_attached_ || loadSync2wActive();
  }
  void uartTxFlush() override;
  bool setPortBaudRate(PortId port, uint32_t baud_rate) override;
  uint32_t portBaudRate(PortId port) const override;
  bool isUsbHostConnected() const override;
  bool canEnterSync2w() const override;
  bool enterSync2w() override;
  void exitSync2w() override;
  bool isSync2wActive() const override;
  bool pollSync2w(uint32_t now_ms) override;

  // ISettingsHal (NVS namespace "c5c", key "cfg_v2" + legacy individual LED migration)
  size_t loadBlob(void* out_buf, size_t max_len) override;
  bool saveBlob(const void* data, size_t len) override;
  void clearBlob() override;
  bool loadLegacyLedConfig(LedConfig* out_cfg) override;

  // ISystemHal
  uint32_t millisNow() const override { return millis(); }
  uint32_t freeHeapBytes() const override { return esp_get_free_heap_size(); }
  uint32_t largestFreeBlockBytes() const override;
  void getFactoryMac(uint8_t out_mac[6]) const override;
  void getLegacyEui64Mac(uint8_t out_mac[6]) const override;
  const char* chipRevisionStr() const override { return chip_rev_str_; }
  const char* resetReasonNote() const override;
  bool saveLedConfig(const LedConfig& cfg) override;
  void setLedIdent(uint16_t seconds) override;
  void requestReboot() override;
  void requestBootloader() override;
  void factoryResetStorage() override;

 private:
  friend class Esp32QmHubHal;
  bool prepareQmHubRadio();
  bool qmHubOwnsRadio() const {
#if C5C_ENABLE_PROTO_QM
    return qm_hub_.ownsRadio();
#else
    return false;
#endif
  }
  static void onWifiScanDone(void* arg,
                             esp_event_base_t base,
                             int32_t event_id,
                             void* event_data);
  static void onPromiscuousRx(void* buf, wifi_promiscuous_pkt_type_t type);
  static void onBleReset(int reason);
  static void onBleSync(void);
  static void bleHostTask(void* param);
  static void onSync2wPcntIsr(void* arg);
  static void armSync2wPcntThresIsr(int thres);
  static void armSync2wTxIsr(const uint8_t* frame, size_t wire_len, int pcnt_target, bool clear_fspiq_ff = false);
  static void armSync2wRxIsr(int pcnt_target);
  static void readSync2wRxBytesIsr(uint8_t out_bytes[kC5cSync2wFrameBytes]);
  static void parkGpspi2VirtualCsIsr();
  static void forceTxPinHiZIsr();
  __attribute__((always_inline)) inline bool loadSync2wActive() const {
    return __atomic_load_n(&sync2w_active_, __ATOMIC_ACQUIRE) != 0U;
  }
  __attribute__((always_inline)) inline void storeSync2wActive(bool active) {
    __atomic_store_n(&sync2w_active_, active ? 1U : 0U, __ATOMIC_RELEASE);
  }
  __attribute__((always_inline)) inline bool exchangeSync2wActive(bool active) {
    return __atomic_exchange_n(&sync2w_active_, active ? 1U : 0U, __ATOMIC_ACQ_REL) != 0U;
  }
  void restoreUart1QuietHiz();
  void disablePromiscuousInternal();
  void ensureEspNowReady(const uint8_t peer_mac[6], uint8_t home_ch);
  void applyLedState(bool on);
  bool writeBytesPort(PortId port, const uint8_t* data, size_t len);

  HardwareSerial uart1_;
  Preferences    prefs_;
#if C5C_ENABLE_PROTO_QM
  Esp32QmHubHal  qm_hub_;
#endif

  esp_event_handler_instance_t scan_done_handler_;
  portMUX_TYPE                 scan_mux_;
  uint8_t                      async_scan_state_;
  uint32_t                     async_scan_epoch_;
  uint32_t                     active_scan_epoch_;

  DefaultPromiscuousRing promisc_ring_;
  PromiscuousCallback    promisc_cb_;
  void*                  promisc_cb_ctx_;
  std::atomic<bool>      promisc_active_;
  std::atomic<bool>      promisc_include_eapol_;
  std::atomic<uint8_t>   promisc_channel_;

  bool     uart_tx_attached_;
  uint32_t uart1_baud_;
  bool     radio_enabled_;
  bool     espnow_initialized_;
  bool     espnow_peer_added_;
  uint8_t  espnow_peer_ch_;
  uint8_t  espnow_peer_mac_[6];
  uint8_t  factory_mac_[6];
  uint8_t  legacy_eui64_mac_[6];
  char     chip_rev_str_[12];
  LedConfig led_cfg_;
  uint32_t led_ident_until_ms_;
  bool     usb_stall_active_;
  uint32_t usb_stall_until_ms_;

  // Protocol-agnostic SYNC-2W v4 hardware half-duplex (GPSPI2 Mode 1 + PCNT) zero-heap transport state.
  // sync2w_active_ uses 4B-aligned volatile uint32_t + inline GCC __atomic_* builtins so
  // -Os never emits an out-of-line .flash.text std::atomic<bool>::load call inside PCNT ISR.
  portMUX_TYPE                 sync2w_mux_;
  Sync2WireCodec               sync2w_codec_;
  alignas(4) volatile uint32_t sync2w_active_;
  intr_handle_t                sync2w_pcnt_isr_h_;
  uint64_t                     sync2w_last_progress_us_;
  int                          sync2w_last_seen_pcnt_;
  uint8_t                      sync2w_rx_scratch_[kC5cSync2wFrameBytes];

  // On-demand minimal passive NimBLE GAP Observer state (0 heap allocation when inactive)
  portMUX_TYPE       ble_mux_;
  RawBleObservation* ble_ring_;
  uint8_t            ble_ring_head_;
  uint8_t            ble_ring_tail_;
  uint8_t            ble_ring_count_;
  bool                  ble_observer_active_;
  std::atomic<bool>     ble_scan_pending_;
  std::atomic<uint32_t> ble_scan_epoch_;

  // Runtime SW_BOOT (GPIO28) 5s factory reset state
  bool     boot_guard_passed_;
  bool     boot_active_;
  bool     boot_confirmed_;
  bool     boot_wait_release_;
  bool     boot_stuck_locked_;
  bool     boot_high_seen_;
  uint32_t boot_low_start_ms_;
  uint32_t boot_high_start_ms_;
  uint32_t boot_wait_rel_start_ms_;
};

}  // namespace c5c

#endif  // ARDUINO
