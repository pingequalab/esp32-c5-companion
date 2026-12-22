#pragma once

#include <stdint.h>
#include <string.h>

#include <atomic>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "promiscuous_ring.h"
#include "sync2w_codec.h"
#include "c5c_hal.h"

namespace c5c {

struct RecordedScan {
  ScanRequest req;
};

struct RecordedEspNow {
  uint8_t           peer[6];
  uint8_t           ch;
  EvilStructMessage msg;
};

struct RecordedRawTx {
  uint8_t              channel;
  bool                 en_sys_seq;
  std::vector<uint8_t> frame;
};

class MockHal : public IRadioHal, public ITransportHal, public ISystemHal {
 public:
  MockHal()
      : now_ms_(1000),
        free_heap_(210000),
        uart_tx_attached_(false),
        usb_backpressure_full_(false),
        scan_error_(false),
        reboot_requested_(false),
        bootloader_requested_(false),
        factory_reset_count_(0),
        led_ident_seconds_(0),
        promiscuous_enabled_(false),
        promiscuous_ch_(0),
        radio_enabled_(true),
        usb_host_connected_(true),
        reset_reason_note_(nullptr) {
    const uint8_t mac[6] = {0x44, 0xBD, 0x8D, 0xDB, 0x49, 0x14};
    memcpy(factory_mac_, mac, 6);
    memcpy(legacy_eui64_mac_, mac, 6);
    memset(&last_country_, 0, sizeof(last_country_));
    memset(&saved_led_, 0, sizeof(saved_led_));
  }

  // Test fixtures
  uint32_t now_ms_;
  uint32_t free_heap_;
  bool     uart_tx_attached_;
  bool     usb_backpressure_full_;
  bool     scan_error_;
  bool     reboot_requested_;
  bool     bootloader_requested_;
  int      factory_reset_count_;
  uint16_t led_ident_seconds_;
  uint32_t override_seen_ms_ = 0;
  bool     promiscuous_enabled_;
  bool     promiscuous_data_eapol_ = false;
  uint8_t  promiscuous_ch_;
  int      promisc_queue_used_override_ = -1;
  uint32_t next_random_u32_ = 0x55AA1234UL;
  bool     raw_tx_ok_ = true;
  DefaultPromiscuousRing promisc_ring_;
  PromiscuousCallback    promisc_cb_ = nullptr;
  void*                  promisc_cb_ctx_ = nullptr;
  bool     radio_enabled_;
  bool     usb_host_connected_;
  uint32_t uart1_baud_ = kC5cUartDefaultBaud;
  int      uart_flush_calls_ = 0;
  int      uart_flush_at_last_baud_change_ = 0;
  size_t   uart_lines_at_last_baud_change_ = 0;
  bool     fail_baud_change_ = false;
  std::vector<std::pair<PortId, uint32_t>> baud_changes_;
  int      radio_power_on_calls_ = 0;
  int      radio_power_off_calls_ = 0;
  bool     radio_power_on_ok_ = true;
  bool     radio_power_off_ok_ = true;
  int      apply_country_calls_ = 0;
  bool     apply_country_ok_ = true;
  bool     erase_phy_cal_ok_ = true;
  int      erase_phy_cal_calls_ = 0;
  bool     erase_phy_called_while_radio_off_ = false;
  std::vector<RawApObservation> post_recal_aps_;

  // On-demand NimBLE GAP Observer mock controls (defaults false to preserve legacy tests)
  bool                           ble_observer_supported_ = false;
  bool                           ble_observer_active_ = false;
  bool                           ble_start_fail_ = false;
  bool                           ble_window_pending_ = false;
  bool                           ble_window_start_fail_ = false;
  uint32_t                       ble_window_start_ms_ = 0U;
  uint16_t                       ble_window_duration_ms_ = 0U;
  uint32_t                       ble_heap_cost_bytes_ = 0U;
  int64_t                        largest_free_block_override_ = -1;
  int                            ble_start_calls_ = 0;
  int                            ble_stop_calls_ = 0;
  int                            ble_window_start_calls_ = 0;
  int                            ble_window_cancel_calls_ = 0;
  std::vector<RawBleObservation> ble_queue_;

  void pushMockBleFrame(const uint8_t addr[6],
                        uint8_t addr_type,
                        int8_t rssi,
                        uint8_t hci_evtype,
                        const uint8_t* ad_data,
                        size_t ad_len,
                        uint32_t seen_ms_override = 0U) {
    RawBleObservation obs{};
    obs.seen_ms = (seen_ms_override != 0U) ? seen_ms_override : now_ms_;
    memcpy(obs.addr, addr, 6U);
    obs.addr_type = addr_type;
    obs.rssi = rssi;
    obs.flags = mapBleAdvEventTypeToFlags(hci_evtype);
    parseBleAdvertisingData(ad_data, ad_len, &obs);
    ble_queue_.push_back(obs);
  }

  // Async scan mock controls (defaults to Sync mode to preserve legacy tests)
  bool          async_scan_mode_ = false;
  bool          async_start_fail_ = false;
  bool          async_auto_complete_ = false;
  uint32_t      async_scan_duration_ms_ = 250U;
  int           async_start_calls_ = 0;
  int           async_abort_calls_ = 0;
  int           async_collect_calls_ = 0;
  AsyncScanPoll async_state_ = AsyncScanPoll::Idle;
  ScanRequest   async_pending_req_{};
  uint32_t      async_started_ms_ = 0;

  void completeAsyncScanNow(bool ok = true) {
    if (async_state_ == AsyncScanPoll::Pending) {
      async_state_ = ok ? AsyncScanPoll::Completed : AsyncScanPoll::Failed;
    }
  }

  const char* reset_reason_note_;
  uint8_t  factory_mac_[6];
  uint8_t  legacy_eui64_mac_[6];
  CountryRule last_country_;
  LedConfig saved_led_;
  bool     led_save_ok_ = true;
  int      led_save_calls_ = 0;

  std::vector<RawApObservation> canned_aps_;
  std::vector<RecordedScan>     recorded_scans_;
  std::vector<RecordedEspNow>   recorded_espnow_;
  std::vector<RecordedRawTx>    recorded_raw_tx_;
  std::vector<std::string>      usb_lines_;
  std::vector<std::string>      uart_lines_;
  std::vector<std::string>      port_lines_[kC5cMaxPorts];
  std::vector<uint8_t>          raw_bytes_[kC5cMaxPorts];
  int                           uart_attach_calls_ = 0;
  int                           uart_detach_calls_ = 0;

  // SYNC-2W v4 mock transport controls & simulated 64B GPSPI2 + PCNT hardware state
  bool                         sync2w_supported_ = false;
  bool                         sync2w_enter_runtime_fail_ = false;
  bool                         sync2w_active_ = false;
  alignas(4) volatile uint32_t sync2w_atomic_active_ = 0U;
  mutable std::mutex           sync2w_mux_;
  std::atomic<bool>            sync2w_cache_disabled_{false};
  std::atomic<uint32_t>        sync2w_cache_off_edges_{0U};
  uint64_t                     sync2w_now_us_ = 0ULL;
  int                          sync2w_enter_calls_ = 0;
  int                          sync2w_exit_calls_ = 0;
  int                          sync2w_reload_calls_ = 0;
  int                          sync2w_park_cs_calls_ = 0;
  int                          sync2w_isr_hiz_calls_ = 0;
  int                          sync2w_pcnt_target_ = kC5cSync2wUplinkClocks;
  uint8_t                      sync2w_hw_fifo_[kC5cSync2wFrameBytes]{};
  bool                         sync2w_cs_parked_ = true;
  bool                         sync2w_sdio_is_input_ = true;
  Sync2WireCodec               sync2w_codec_;

  __attribute__((always_inline)) inline bool loadSync2wActiveSim() const {
    return __atomic_load_n(&sync2w_atomic_active_, __ATOMIC_ACQUIRE) != 0U;
  }
  __attribute__((always_inline)) inline void storeSync2wActiveSim(bool active) {
    sync2w_active_ = active;
    __atomic_store_n(&sync2w_atomic_active_, active ? 1U : 0U, __ATOMIC_RELEASE);
  }
  __attribute__((always_inline)) inline bool exchangeSync2wActiveSim(bool active) {
    sync2w_active_ = active;
    return __atomic_exchange_n(&sync2w_atomic_active_, active ? 1U : 0U, __ATOMIC_ACQ_REL) != 0U;
  }

  void latchHwGpspi2FrameLocked() {
    memcpy(sync2w_hw_fifo_, sync2w_codec_.activeTxFrame(), kC5cSync2wFrameBytes);
    sync2w_pcnt_target_ = kC5cSync2wUplinkClocks;
    sync2w_cs_parked_ = false;
    sync2w_sdio_is_input_ = false;
    sync2w_reload_calls_++;
  }

  Sync2wPcntAction sync2wPcntFire(const uint8_t* rx_bytes, uint64_t now_us) {
    if (!loadSync2wActiveSim()) {
      return Sync2wPcntAction::None;
    }
    if (sync2w_cache_disabled_.load(std::memory_order_acquire)) {
      sync2w_cache_off_edges_.fetch_add(1U, std::memory_order_relaxed);
    }
    std::lock_guard<std::mutex> lock(sync2w_mux_);
    if (now_us > sync2w_now_us_) sync2w_now_us_ = now_us;
    const Sync2wPcntAction act = sync2w_codec_.onPcntThresholdIsr(rx_bytes, now_us);
    if (act == Sync2wPcntAction::ArmTx505) {
      latchHwGpspi2FrameLocked();
    } else if (act == Sync2wPcntAction::ArmRx16) {
      sync2w_pcnt_target_ = kC5cSync2wTokenClocks;
      sync2w_cs_parked_ = false;
      sync2w_sdio_is_input_ = true;
    } else if (act == Sync2wPcntAction::ArmTx17) {
      memset(sync2w_hw_fifo_, 0, sizeof(sync2w_hw_fifo_));
      memcpy(sync2w_hw_fifo_, sync2w_codec_.activeGrantFrame(), 16U);
      sync2w_pcnt_target_ = kC5cSync2wGrantClocks;
      sync2w_cs_parked_ = false;
      sync2w_sdio_is_input_ = false;
      sync2w_reload_calls_++;
    } else if (act == Sync2wPcntAction::ArmRx504) {
      sync2w_pcnt_target_ = kC5cSync2wDownlinkClocks;
      sync2w_cs_parked_ = false;
      sync2w_sdio_is_input_ = true;
    } else if (act == Sync2wPcntAction::ExitToUart) {
      sync2w_cs_parked_ = true;
      sync2w_sdio_is_input_ = true;
      sync2w_park_cs_calls_++;
      sync2w_isr_hiz_calls_++;
    }
    return act;
  }

  Sync2wPcntAction sync2wIntraFrameResync(uint64_t now_us) {
    if (!loadSync2wActiveSim()) return Sync2wPcntAction::None;
    std::lock_guard<std::mutex> lock(sync2w_mux_);
    if (now_us > sync2w_now_us_) sync2w_now_us_ = now_us;
    const Sync2wPcntAction act = sync2w_codec_.onIntraFrameResyncIsr(now_us);
    if (act == Sync2wPcntAction::ArmTx505) latchHwGpspi2FrameLocked();
    return act;
  }

  int sync2wReadRxByte() {
    if (!loadSync2wActiveSim()) return -1;
    std::lock_guard<std::mutex> lock(sync2w_mux_);
    return sync2w_codec_.dequeueRxByte();
  }

  void clearOutputs() {
    usb_lines_.clear();
    uart_lines_.clear();
    for (size_t p = 0; p < kC5cMaxPorts; ++p) {
      port_lines_[p].clear();
      raw_bytes_[p].clear();
    }
    recorded_scans_.clear();
    recorded_espnow_.clear();
    recorded_raw_tx_.clear();
  }

  static RawApObservation makeAp(const uint8_t bssid[6],
                                 const char* ssid,
                                 uint8_t ch,
                                 int8_t rssi,
                                 AuthMode auth = AuthMode::Wpa2Psk,
                                 CipherType pair = CipherType::Ccmp,
                                 CipherType grp = CipherType::Ccmp,
                                 uint16_t flags = kApFlag11n) {
    RawApObservation o;
    memset(&o, 0, sizeof(o));
    memcpy(o.bssid, bssid, 6);
    const size_t slen = ssid ? strlen(ssid) : 0;
    const size_t cp = slen > 32 ? 32 : slen;
    memcpy(o.ssid, ssid, cp);
    o.ssid_len = static_cast<uint8_t>(cp);
    o.channel = ch;
    o.rssi = rssi;
    o.auth = auth;
    o.pairwise_cipher = pair;
    o.group_cipher = grp;
    o.flags = flags;
    return o;
  }

  size_t fillMatchingAps(const ScanRequest& req,
                         RawApObservation* out_buf,
                         size_t max_count) const {
    size_t written = 0;
    for (const auto& ap : canned_aps_) {
      bool match = false;
      if (isChannel2g(ap.channel)) {
        if ((req.bitmap.ghz_2_channels & 0x0001U) == 0U) {
          match = (req.bitmap.ghz_2_channels & static_cast<uint16_t>(1U << ap.channel)) != 0U;
        }
      } else if (isChannel5g(ap.channel)) {
        if ((req.bitmap.ghz_5_channels & 0x00000001UL) == 0UL) {
          match = (req.bitmap.ghz_5_channels & channel5gMaskForChannel(ap.channel)) != 0UL;
        }
      }
      if (match && written < max_count) {
        out_buf[written] = ap;
        out_buf[written].seen_ms = override_seen_ms_;  // 0U -> RadioCore stamps midpoint
        written++;
      }
    }
    return written;
  }

  // IRadioHal
  bool applyCountry(const CountryRule& rule) override {
    last_country_ = rule;
    apply_country_calls_++;
    return apply_country_ok_;
  }

  int scanBitmap(const ScanRequest& req,
                 RawApObservation* out_buf,
                 size_t max_count) override {
    recorded_scans_.push_back(RecordedScan{req});
    now_ms_ += req.passive ? 120U : 60U;
    if (scan_error_) return -1;
    return static_cast<int>(fillMatchingAps(req, out_buf, max_count));
  }

  RadioScanMode supportedScanMode() const override {
    return async_scan_mode_ ? RadioScanMode::Async : RadioScanMode::Sync;
  }

  bool startScanAsync(const ScanRequest& req) override {
    if (!async_scan_mode_) return false;
    if (async_state_ != AsyncScanPoll::Idle) {
      abortScanAsync();
    }
    async_start_calls_++;
    recorded_scans_.push_back(RecordedScan{req});
    if (async_start_fail_) {
      async_state_ = AsyncScanPoll::Idle;
      return false;
    }
    async_pending_req_ = req;
    async_started_ms_ = now_ms_;
    async_state_ = AsyncScanPoll::Pending;
    return true;
  }

  AsyncScanPoll pollScanAsync() override {
    if (async_state_ == AsyncScanPoll::Pending && async_auto_complete_ &&
        (now_ms_ - async_started_ms_) >= async_scan_duration_ms_) {
      async_state_ = scan_error_ ? AsyncScanPoll::Failed : AsyncScanPoll::Completed;
    }
    return async_state_;
  }

  int collectScanAsync(RawApObservation* out_buf, size_t max_count) override {
    async_collect_calls_++;
    const AsyncScanPoll st = async_state_;
    async_state_ = AsyncScanPoll::Idle;
    if (st != AsyncScanPoll::Completed || scan_error_) {
      return -1;
    }
    return static_cast<int>(fillMatchingAps(async_pending_req_, out_buf, max_count));
  }

  void abortScanAsync() override {
    if (async_state_ != AsyncScanPoll::Idle) {
      async_abort_calls_++;
      async_state_ = AsyncScanPoll::Idle;
    }
  }

  bool supportsBleObserver() const override { return ble_observer_supported_; }

  bool startBleObserver() override {
    if (!ble_observer_supported_ || ble_start_fail_) {
      return false;
    }
    if (ble_observer_active_) {
      return true;
    }
    ble_start_calls_++;
    ble_observer_active_ = true;
    if (ble_heap_cost_bytes_ > 0U && free_heap_ >= ble_heap_cost_bytes_) {
      free_heap_ -= ble_heap_cost_bytes_;
    }
    return true;
  }

  void stopBleObserver() override {
    if (!ble_observer_active_) {
      return;
    }
    ble_stop_calls_++;
    ble_observer_active_ = false;
    ble_window_pending_ = false;
    if (ble_heap_cost_bytes_ > 0U) {
      free_heap_ += ble_heap_cost_bytes_;
    }
  }

  bool isBleObserverActive() const override { return ble_observer_active_; }

  bool startBleScanWindow(uint16_t duration_ms) override {
    if (!ble_observer_active_ || ble_window_start_fail_ || duration_ms == 0U) {
      return false;
    }
    ble_window_start_calls_++;
    ble_window_pending_ = true;
    ble_window_start_ms_ = now_ms_;
    ble_window_duration_ms_ = duration_ms;
    return true;
  }

  bool isBleScanWindowPending() const override {
    if (!ble_observer_active_ || !ble_window_pending_) {
      return false;
    }
    return (now_ms_ - ble_window_start_ms_) < static_cast<uint32_t>(ble_window_duration_ms_);
  }

  void cancelBleScanWindow() override {
    if (ble_window_pending_) {
      ble_window_cancel_calls_++;
      ble_window_pending_ = false;
    }
  }

  size_t drainBleObservations(RawBleObservation* out_buf, size_t max_count) override {
    if (!out_buf || max_count == 0U || ble_queue_.empty()) {
      return 0U;
    }
    const size_t n = (ble_queue_.size() < max_count) ? ble_queue_.size() : max_count;
    for (size_t i = 0U; i < n; ++i) {
      out_buf[i] = ble_queue_[i];
    }
    ble_queue_.erase(ble_queue_.begin(), ble_queue_.begin() + static_cast<ptrdiff_t>(n));
    return n;
  }

  bool espNowSendAp(const uint8_t peer_mac[6],
                    uint8_t home_ch,
                    const EvilStructMessage& msg) override {
    RecordedEspNow rec;
    memcpy(rec.peer, peer_mac, 6);
    rec.ch = home_ch;
    rec.msg = msg;
    recorded_espnow_.push_back(rec);
    return true;
  }

  void setPromiscuous(bool enable, uint8_t channel) override {
    promiscuous_enabled_ = enable;
    promiscuous_ch_ = channel;
    if (!enable) {
      promiscuous_data_eapol_ = false;
    }
    (void)promisc_ring_.drainDiscard();
  }

  void setPromiscuousDataEapol(bool enable) override {
    promiscuous_data_eapol_ = enable;
  }

  void setPromiscuousCallback(PromiscuousCallback cb, void* ctx) override {
    promisc_cb_ = cb;
    promisc_cb_ctx_ = ctx;
  }

  bool pushMockPromiscuousFrame(uint8_t type_subtype,
                                uint8_t channel,
                                int8_t rssi,
                                const uint8_t* payload,
                                size_t payload_len,
                                uint32_t seen_ms) {
    if (!promiscuous_enabled_) {
      return false;
    }
    return promisc_ring_.tryPush(type_subtype, channel, rssi, payload, payload_len, seen_ms);
  }

  size_t drainPromiscuousFrames(size_t max_frames = kC5cPromiscDrainBurst) override {
    if (max_frames == 0U) return 0U;
    size_t drained = 0U;
    while (drained < max_frames) {
      const DefaultPromiscuousRing::Slot* slot = promisc_ring_.peek();
      if (!slot) break;
      DefaultPromiscuousRing::Slot copy = *slot;
      promisc_ring_.consume();
      if (promisc_cb_ && promiscuous_enabled_) {
        PromiscuousFrame frame{
            copy.type_subtype,
            copy.channel,
            copy.rssi,
            copy.payload_len,
            copy.payload,
            copy.seen_ms,
        };
        promisc_cb_(frame, promisc_cb_ctx_);
      }
      drained++;
    }
    return drained;
  }

  uint32_t promiscuousDroppedCount() const override { return promisc_ring_.droppedCount(); }

  size_t promiscuousQueueUsed() const override {
    if (promisc_queue_used_override_ >= 0) {
      return static_cast<size_t>(promisc_queue_used_override_);
    }
    return promisc_ring_.size();
  }

  bool transmitRaw80211(uint8_t channel,
                        const uint8_t* frame,
                        size_t len,
                        bool en_sys_seq) override {
    if (!raw_tx_ok_ || !frame || len == 0U) return false;
    RecordedRawTx rec;
    rec.channel = channel;
    rec.en_sys_seq = en_sys_seq;
    rec.frame.assign(frame, frame + len);
    recorded_raw_tx_.push_back(std::move(rec));
    return true;
  }

  uint32_t randomU32() override { return next_random_u32_++; }

  bool setRadioEnabled(bool enable) override {
    if (enable) {
      radio_power_on_calls_++;
      if (!radio_power_on_ok_) return false;
    } else {
      radio_power_off_calls_++;
      if (!radio_power_off_ok_) return false;
    }
    radio_enabled_ = enable;
    return true;
  }

  bool isRadioEnabled() const override { return radio_enabled_; }

  bool erasePhyCalData() override {
    erase_phy_cal_calls_++;
    erase_phy_called_while_radio_off_ = !radio_enabled_;
    if (!erase_phy_cal_ok_) {
      return false;
    }
    if (!post_recal_aps_.empty()) {
      canned_aps_ = post_recal_aps_;
    }
    return true;
  }

  // ITransportHal
  bool writeLine(Origin target, const char* data, size_t len) override {
    return writeLinePort(originToPort(target), data, len);
  }

  bool writeLinePort(PortId port, const char* data, size_t len) override {
    if (port >= kC5cMaxPorts) return false;
    if (port == kPortUsb) {
      if (usb_backpressure_full_) {
        return false;
      }
      usb_lines_.emplace_back(data, len);
      port_lines_[port].emplace_back(data, len);
      return true;
    }
    if (port == kPortUart1) {
      if (loadSync2wActiveSim()) {
        std::lock_guard<std::mutex> lock(sync2w_mux_);
        return sync2w_codec_.enqueueTxAtomic(
            reinterpret_cast<const uint8_t*>(data), len);
      }
      if (!uart_tx_attached_) {
        return false;
      }
      uart_lines_.emplace_back(data, len);
      port_lines_[port].emplace_back(data, len);
      return true;
    }
    port_lines_[port].emplace_back(data, len);
    return true;
  }

  bool writeRawBytes(PortId port, const uint8_t* data, size_t len) override {
    if (port >= kC5cMaxPorts || !data) return false;
    if (port == kPortUsb && usb_backpressure_full_) return false;
    if (port == kPortUart1) {
      if (loadSync2wActiveSim()) {
        std::lock_guard<std::mutex> lock(sync2w_mux_);
        return sync2w_codec_.enqueueTxAtomic(data, len);
      }
      if (!uart_tx_attached_) return false;
    }
    raw_bytes_[port].insert(raw_bytes_[port].end(), data, data + len);
    return true;
  }

  void uartTxAttach() override {
    if (loadSync2wActiveSim()) return;
    if (!uart_tx_attached_) {
      uart_tx_attached_ = true;
      uart_attach_calls_++;
    }
  }

  void uartTxDetach() override {
    if (loadSync2wActiveSim()) return;
    if (uart_tx_attached_) {
      uart_tx_attached_ = false;
      uart_detach_calls_++;
    }
  }

  bool isUartTxAttached() const override { return uart_tx_attached_ || loadSync2wActiveSim(); }
  void uartTxFlush() override {
    if (loadSync2wActiveSim()) return;
    uart_flush_calls_++;
  }
  bool setPortBaudRate(PortId port, uint32_t baud_rate) override {
    if (port == kPortUsb) {
      return true;
    }
    if (port != kPortUart1 || loadSync2wActiveSim()) {
      return false;
    }
    if (fail_baud_change_ || baud_rate < kC5cUartMinBaud || baud_rate > kC5cUartMaxBaud) {
      return false;
    }
    uart_flush_at_last_baud_change_ = uart_flush_calls_;
    uart_lines_at_last_baud_change_ = uart_lines_.size();
    uart1_baud_ = baud_rate;
    baud_changes_.emplace_back(port, baud_rate);
    return true;
  }
  uint32_t portBaudRate(PortId port) const override {
    return (port == kPortUart1) ? uart1_baud_ : 0U;
  }
  bool isUsbHostConnected() const override { return usb_host_connected_; }

  bool canEnterSync2w() const override { return sync2w_supported_; }

  bool enterSync2w() override {
    if (!sync2w_supported_) return false;
    if (sync2w_enter_runtime_fail_) {
      // Mirror Esp32C5Hal rollback behavior: restores QUIET_HIZ (uart_tx_attached_ = false)
#if C5C_UART1_QUIET_HIZ
      uart_tx_attached_ = false;
#endif
      return false;
    }
    if (loadSync2wActiveSim()) return true;
    sync2w_enter_calls_++;
    uart_tx_attached_ = false;
    {
      std::lock_guard<std::mutex> lock(sync2w_mux_);
      sync2w_now_us_ = static_cast<uint64_t>(now_ms_) * 1000ULL;
      sync2w_codec_.reset(sync2w_now_us_);
      latchHwGpspi2FrameLocked();
    }
    storeSync2wActiveSim(true);
    return true;
  }

  void exitSync2w() override {
    if (!exchangeSync2wActiveSim(false)) return;
    sync2w_exit_calls_++;
    {
      std::lock_guard<std::mutex> lock(sync2w_mux_);
      sync2w_cs_parked_ = true;
    }
    uart1_baud_ = kC5cUartDefaultBaud;
#if C5C_UART1_QUIET_HIZ
    uart_tx_attached_ = false;
#else
    uart_tx_attached_ = true;
#endif
  }

  bool isSync2wActive() const override { return loadSync2wActiveSim(); }

  bool pollSync2w(uint32_t now_ms) override {
    if (!loadSync2wActiveSim()) return false;
    bool need_exit = false;
    {
      std::lock_guard<std::mutex> lock(sync2w_mux_);
      const uint64_t now_us = static_cast<uint64_t>(now_ms) * 1000ULL;
      if (now_us > sync2w_now_us_) {
        sync2w_now_us_ = now_us;
      }
      if (sync2w_codec_.isExitRequested() || sync2w_codec_.checkWatchdogExpired(sync2w_now_us_)) {
        need_exit = true;
      }
    }
    if (need_exit) {
      exitSync2w();
      return true;
    }
    return false;
  }

  // ISystemHal
  uint32_t millisNow() const override { return now_ms_; }
  uint32_t freeHeapBytes() const override { return free_heap_; }
  uint32_t largestFreeBlockBytes() const override {
    if (largest_free_block_override_ >= 0) {
      return static_cast<uint32_t>(largest_free_block_override_);
    }
    return free_heap_;
  }
  void getFactoryMac(uint8_t out_mac[6]) const override { memcpy(out_mac, factory_mac_, 6); }
  void getLegacyEui64Mac(uint8_t out_mac[6]) const override {
    memcpy(out_mac, legacy_eui64_mac_, 6);
  }
  void setLegacyEui64Mac(const uint8_t mac[6]) { memcpy(legacy_eui64_mac_, mac, 6); }
  const char* chipRevisionStr() const override { return "1.0"; }
  const char* resetReasonNote() const override { return reset_reason_note_; }
  bool saveLedConfig(const LedConfig& cfg) override {
    led_save_calls_++;
    if (!led_save_ok_) return false;
    saved_led_ = cfg;
    return true;
  }
  void setLedIdent(uint16_t seconds) override { led_ident_seconds_ = seconds; }
  void requestReboot() override { reboot_requested_ = true; }
  void requestBootloader() override { bootloader_requested_ = true; }
  void factoryResetStorage() override { factory_reset_count_++; }
};

}  // namespace c5c
