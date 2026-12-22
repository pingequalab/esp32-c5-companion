#ifdef ARDUINO

#include "esp32c5_hal.h"

#include "../core/settings_store.h"
#include "../core/wifi_mgmt_parser.h"

#include <WiFi.h>
#include <atomic>
#include <driver/gpio.h>
#include <esp_chip_info.h>
#include <esp_heap_caps.h>
#include <esp_intr_alloc.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_phy_init.h>
#include <esp_private/periph_ctrl.h>
#include <esp_random.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <hal/gpio_ll.h>
#include <hal/pcnt_ll.h>
#include <hal/pcnt_types.h>
#include <hal/spi_ll.h>
#include <nvs.h>
#include <soc/gpio_pins.h>
#include <soc/gpio_sig_map.h>
#include <soc/gpio_struct.h>
#include <soc/interrupts.h>
#include <soc/lp_aon_reg.h>
#include <soc/pcnt_struct.h>
#include <soc/soc.h>
#include <soc/spi_struct.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
// Keeps BLE controller static segment available across initArduino() without booting the stack.
// Verified in arduino-esp32 3.3.12 esp32-hal-misc.c:358 & esp32-hal-alloc-ble-mem.h.
#include <esp32-hal-alloc-ble-mem.h>
#include <esp32-hal-bt.h>
#include <esp_bt.h>
#include <host/ble_gap.h>
#include <host/ble_hs.h>
#include <host/ble_hs_id.h>
#include <nimble/ble.h>
#include <nimble/hci_common.h>
#include <nimble/nimble_port.h>
#include <nimble/nimble_port_freertos.h>
#endif

namespace c5c {

namespace {

static std::atomic<uint32_t> g_uart1_rx_err_count{0U};
static std::atomic<Esp32C5Hal*> g_promisc_hal{nullptr};
static constexpr uint8_t kBleRingCap = 32U;
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
static std::atomic<Esp32C5Hal*> g_ble_hal{nullptr};
static std::atomic<uint32_t>    g_ble_cb_inflight{0U};
static std::atomic<bool>        g_ble_synced{false};
static std::atomic<bool>        g_ble_host_task_running{false};
static std::atomic<uint8_t>     g_ble_own_addr_type{BLE_OWN_ADDR_PUBLIC};
#endif

static void onUart1RxError(hardwareSerial_error_t err) {
  // Count true line-level framing/parity/break errors; ignore buffer/FIFO backpressure overflows
  if (err == UART_FRAME_ERROR || err == UART_PARITY_ERROR || err == UART_BREAK_ERROR) {
    g_uart1_rx_err_count.fetch_add(1U, std::memory_order_acq_rel);
  }
}

static AuthMode mapEspAuth(wifi_auth_mode_t m) {
  switch (m) {
    case WIFI_AUTH_OPEN:                    return AuthMode::Open;
    case WIFI_AUTH_WEP:                     return AuthMode::Wep;
    case WIFI_AUTH_WPA_PSK:                 return AuthMode::WpaPsk;
    case WIFI_AUTH_WPA2_PSK:                return AuthMode::Wpa2Psk;
    case WIFI_AUTH_WPA_WPA2_PSK:            return AuthMode::WpaWpa2Psk;
    case WIFI_AUTH_WPA2_ENTERPRISE:         return AuthMode::Wpa2Enterprise;
    case WIFI_AUTH_WPA3_PSK:                return AuthMode::Wpa3Psk;
    case WIFI_AUTH_WPA2_WPA3_PSK:           return AuthMode::Wpa2Wpa3Psk;
    case WIFI_AUTH_WAPI_PSK:                return AuthMode::WapiPsk;
    case WIFI_AUTH_OWE:                     return AuthMode::Owe;
    case WIFI_AUTH_WPA3_ENT_192:            return AuthMode::Wpa3Ent192;
    case WIFI_AUTH_WPA3_EXT_PSK:            return AuthMode::Wpa3ExtPsk;
    case WIFI_AUTH_WPA3_EXT_PSK_MIXED_MODE: return AuthMode::Wpa3ExtPskMixed;
    case WIFI_AUTH_DPP:                     return AuthMode::Dpp;
    case WIFI_AUTH_WPA3_ENTERPRISE:         return AuthMode::Wpa3Enterprise;
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE:    return AuthMode::Wpa2Wpa3Enterprise;
    case WIFI_AUTH_WPA_ENTERPRISE:          return AuthMode::WpaEnterprise;
    default:                                return AuthMode::Unknown;
  }
}

static CipherType mapEspCipher(wifi_cipher_type_t c) {
  switch (c) {
    case WIFI_CIPHER_TYPE_NONE:        return CipherType::None;
    case WIFI_CIPHER_TYPE_WEP40:       return CipherType::Wep40;
    case WIFI_CIPHER_TYPE_WEP104:      return CipherType::Wep104;
    case WIFI_CIPHER_TYPE_TKIP:        return CipherType::Tkip;
    case WIFI_CIPHER_TYPE_CCMP:        return CipherType::Ccmp;
    case WIFI_CIPHER_TYPE_TKIP_CCMP:   return CipherType::TkipCcmp;
    case WIFI_CIPHER_TYPE_AES_CMAC128: return CipherType::AesCmac128;
    case WIFI_CIPHER_TYPE_SMS4:        return CipherType::Sms4;
    case WIFI_CIPHER_TYPE_GCMP:        return CipherType::Gcmp;
    case WIFI_CIPHER_TYPE_GCMP256:     return CipherType::Gcmp256;
    case WIFI_CIPHER_TYPE_AES_GMAC128: return CipherType::AesGmac128;
    case WIFI_CIPHER_TYPE_AES_GMAC256: return CipherType::AesGmac256;
    default:                           return CipherType::Unknown;
  }
}

static constexpr uint8_t kAsyncScanIdle      = 0U;
static constexpr uint8_t kAsyncScanPending   = 1U;
static constexpr uint8_t kAsyncScanCompleted = 2U;
static constexpr uint8_t kAsyncScanFailed    = 3U;

static void buildWifiScanConfig(const ScanRequest& req, wifi_scan_config_t* out_cfg) {
  memset(out_cfg, 0, sizeof(*out_cfg));
  out_cfg->channel = 0;  // Required to use channel_bitmap
  out_cfg->show_hidden = req.show_hidden;
  out_cfg->scan_type = req.passive ? WIFI_SCAN_TYPE_PASSIVE : WIFI_SCAN_TYPE_ACTIVE;
  if (req.passive) {
    out_cfg->scan_time.passive = req.passive_ms;
  } else {
    out_cfg->scan_time.active.min = req.active_min_ms;
    out_cfg->scan_time.active.max = req.active_max_ms;
  }
  out_cfg->channel_bitmap.ghz_2_channels = req.bitmap.ghz_2_channels;
  out_cfg->channel_bitmap.ghz_5_channels = req.bitmap.ghz_5_channels;
}

static void fillObservationFromEspRecord(const wifi_ap_record_t& src, RawApObservation* dst) {
  memset(dst, 0, sizeof(*dst));
  memcpy(dst->bssid, src.bssid, 6);
  const size_t slen = strnlen(reinterpret_cast<const char*>(src.ssid), 32);
  memcpy(dst->ssid, src.ssid, slen);
  dst->ssid_len = static_cast<uint8_t>(slen);
  dst->channel = src.primary;
  dst->rssi = src.rssi;
  dst->auth = mapEspAuth(src.authmode);
  dst->pairwise_cipher = mapEspCipher(src.pairwise_cipher);
  dst->group_cipher = mapEspCipher(src.group_cipher);

  uint16_t flags = 0;
  if (slen == 0) flags |= kApFlagHidden;
  if (src.wps) flags |= kApFlagWps;
  if (src.phy_11b) flags |= kApFlag11b;
  if (src.phy_11g) flags |= kApFlag11g;
  if (src.phy_11n) flags |= kApFlag11n;
  if (src.phy_11a) flags |= kApFlag11a;
  if (src.phy_11ac) flags |= kApFlag11ac;
  if (src.phy_11ax) flags |= kApFlag11ax;
  if (src.ftm_responder) flags |= kApFlagFtm;
  dst->flags = flags;
  dst->seen_ms = 0;  // Let RadioCore stamp exact midpoint timestamp
}

// Stream scanned AP records one-by-one onto a single stack struct (96 B) instead
// of retaining a permanent 6,144 B static wifi_ap_record_t[64] buffer in DRAM.
static int collectScannedRecords(RawApObservation* out_buf, size_t max_count) {
  const size_t limit = (max_count < 64U) ? max_count : 64U;
  size_t count = 0U;
  wifi_ap_record_t rec;
  while (count < limit) {
    const esp_err_t err = esp_wifi_scan_get_ap_record(&rec);
    if (err == ESP_OK) {
      fillObservationFromEspRecord(rec, &out_buf[count++]);
    } else if (err == ESP_FAIL) {
      break;
    } else {
      (void)esp_wifi_clear_ap_list();
      return -1;
    }
  }
  // Free any remaining driver-buffered records beyond limit (no-op when empty).
  (void)esp_wifi_clear_ap_list();
  return static_cast<int>(count);
}

}  // namespace

Esp32C5Hal::Esp32C5Hal()
    : uart1_(1),
#if C5C_ENABLE_PROTO_QM
      qm_hub_(*this),
#endif
      scan_done_handler_(nullptr),
      scan_mux_(portMUX_INITIALIZER_UNLOCKED),
      async_scan_state_(kAsyncScanIdle),
      async_scan_epoch_(0U),
      active_scan_epoch_(0U),
      promisc_ring_(),
      promisc_cb_(nullptr),
      promisc_cb_ctx_(nullptr),
      promisc_active_(false),
      promisc_include_eapol_(false),
      promisc_channel_(1U),
      uart_tx_attached_(false),
      uart1_baud_(kC5cUartDefaultBaud),
      radio_enabled_(false),
      espnow_initialized_(false),
      espnow_peer_added_(false),
      espnow_peer_ch_(0),
      led_ident_until_ms_(0),
      usb_stall_active_(false),
      usb_stall_until_ms_(0),
      sync2w_mux_(portMUX_INITIALIZER_UNLOCKED),
      sync2w_codec_(),
      sync2w_active_(0U),
      sync2w_pcnt_isr_h_(nullptr),
      sync2w_last_progress_us_(0ULL),
      sync2w_last_seen_pcnt_(0),
      sync2w_rx_scratch_{},
      ble_mux_(portMUX_INITIALIZER_UNLOCKED),
      ble_ring_(nullptr),
      ble_ring_head_(0U),
      ble_ring_tail_(0U),
      ble_ring_count_(0U),
      ble_observer_active_(false),
      ble_scan_pending_(false),
      ble_scan_epoch_(0U),
      boot_guard_passed_(false),
      boot_active_(false),
      boot_confirmed_(false),
      boot_wait_release_(false),
      boot_stuck_locked_(false),
      boot_high_seen_(false),
      boot_low_start_ms_(0),
      boot_high_start_ms_(0),
      boot_wait_rel_start_ms_(0) {
  memset(espnow_peer_mac_, 0, sizeof(espnow_peer_mac_));
  memset(factory_mac_, 0, sizeof(factory_mac_));
  memset(legacy_eui64_mac_, 0, sizeof(legacy_eui64_mac_));
  strcpy(chip_rev_str_, "1.0");
  led_cfg_.kind = static_cast<LedKind>(C5C_LED_KIND);
  led_cfg_.gpio = C5C_LED_PIN;
  led_cfg_.active_low = (C5C_LED_ACTIVE_LOW != 0);
}

void Esp32C5Hal::begin() {
  // Chip revision & factory MAC
  esp_chip_info_t cinfo;
  esp_chip_info(&cinfo);
  snprintf(chip_rev_str_, sizeof(chip_rev_str_), "%u.%u",
           static_cast<unsigned>(cinfo.revision / 100U),
           static_cast<unsigned>(cinfo.revision % 100U));
  if (esp_read_mac(factory_mac_, ESP_MAC_EFUSE_FACTORY) != ESP_OK) {
    esp_read_mac(factory_mac_, ESP_MAC_WIFI_STA);
  }
  // On IEEE 802.15.4-capable SoCs (ESP32-C5/C6/H2), esp_efuse_mac_get_default() writes an
  // 8-byte EUI-64 buffer whose first 6 bytes diverge from the 6-byte MAC-48 factory MAC.
  uint8_t eui64_buf[8] = {0};
  if (esp_efuse_mac_get_default(eui64_buf) == ESP_OK) {
    memcpy(legacy_eui64_mac_, eui64_buf, 6);
  } else {
    memcpy(legacy_eui64_mac_, factory_mac_, 6);
  }

  // BOOT runtime factory-reset pin (internal/external pull-up, active-LOW)
  pinMode(C5C_BOOT_BTN_PIN, INPUT_PULLUP);

  // USB-CDC: 1KB RX + 4KB TX ring buffers (avoids 256B default overflow on pipelined commands
  // and INFO/SCAN/@W bursts) + 20ms tx_timeout_ms (keeps HWCDC::flush() bounded ~20ms before
  // reboot/bootloader; writeLine guards availableForWrite() >= len so connected writes never hit
  // HWCDC::write()'s 20x internal retry loop).
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(4096);
  Serial.setTxTimeoutMs(20);
#endif
  Serial.begin(115200);

  // UART1 setup with QUIET_HIZ enforcement on shared-bus cap hardware
  restoreUart1QuietHiz();

  // Keep LED off with compile-time board defaults until CompanionEngine::begin() loads cfg_v2
  applyLedState(false);

  // Power-rail & crystal stabilization window before first Wi-Fi / PHY RF calibration.
  // Executed strictly AFTER QUIET_HIZ (GPIO7=INPUT) is latched so shared bus stays glitch-free.
  delay(150);

  // Wi-Fi STA init (Wi-Fi ONLY; never start BLE or 802.15.4 concurrently on 384KB SRAM).
  // CRITICAL: Never call WiFi.disconnect(true, true) here: in arduino-esp32 3.3.12
  // (WiFiSTA.cpp:134-141 -> STA.cpp:325-331 -> WiFiGeneric.cpp:624-638), wifioff=true
  // invokes STA.end() -> WiFi.mode(WIFI_MODE_NULL) -> espWiFiStop(), leaving every
  // esp_wifi_scan_start() failing immediately with ESP_ERR_WIFI_NOT_STARTED.
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(WIFI_PS_NONE);
  const bool sta_ok = WiFi.mode(WIFI_STA);
  if (sta_ok) {
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    esp_wifi_set_max_tx_power(84);
  }
  if (!scan_done_handler_) {
    const esp_err_t reg_err = esp_event_handler_instance_register(
        WIFI_EVENT, WIFI_EVENT_SCAN_DONE, &Esp32C5Hal::onWifiScanDone, this, &scan_done_handler_);
    if (reg_err != ESP_OK) {
      scan_done_handler_ = nullptr;
    }
  }
  portENTER_CRITICAL(&scan_mux_);
  async_scan_state_ = kAsyncScanIdle;
  active_scan_epoch_ = 0U;
  portEXIT_CRITICAL(&scan_mux_);

  promisc_active_.store(false, std::memory_order_release);
  promisc_ring_.resetUnsafe();
  g_promisc_hal.store(this, std::memory_order_release);
  radio_enabled_ = sta_ok;
}

uint32_t Esp32C5Hal::consumePortRxErrorCount(PortId port) {
  if (port == kPortUart1) {
    if (loadSync2wActive()) {
      return 0U;
    }
    return g_uart1_rx_err_count.exchange(0U, std::memory_order_acq_rel);
  }
  return 0U;
}

bool Esp32C5Hal::consumePortRxErrorFlag(PortId port) {
  return consumePortRxErrorCount(port) > 0U;
}

int Esp32C5Hal::readPortByte(PortId port) {
  if (port == kPortUsb) {
    return Serial.available() ? Serial.read() : -1;
  }
  if (port == kPortUart1) {
    if (loadSync2wActive()) {
      portENTER_CRITICAL(&sync2w_mux_);
      const int b = sync2w_codec_.dequeueRxByte();
      portEXIT_CRITICAL(&sync2w_mux_);
      return b;
    }
    return uart1_.available() ? uart1_.read() : -1;
  }
  return -1;
}

bool Esp32C5Hal::applyCountry(const CountryRule& rule) {
  if (qmHubOwnsRadio()) return false;
  if (!radio_enabled_) return false;
  wifi_country_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.cc[0] = rule.cc[0];
  cfg.cc[1] = rule.cc[1];
  cfg.cc[2] = '\0';
  cfg.schan = rule.schan_2g;
  cfg.nchan = rule.nchan_2g;
  cfg.policy = WIFI_COUNTRY_POLICY_MANUAL;
#if CONFIG_SOC_WIFI_SUPPORT_5G
  cfg.wifi_5g_channel_mask = rule.mask_5g;
#endif
  return esp_wifi_set_country(&cfg) == ESP_OK;
}

void Esp32C5Hal::onWifiScanDone(void* arg,
                                esp_event_base_t base,
                                int32_t event_id,
                                void* event_data) {
  if (!arg || base != WIFI_EVENT || event_id != WIFI_EVENT_SCAN_DONE) {
    return;
  }
  Esp32C5Hal* self = static_cast<Esp32C5Hal*>(arg);
  const auto* ev = static_cast<const wifi_event_sta_scan_done_t*>(event_data);
  const uint8_t next = (ev && ev->status == 0U) ? kAsyncScanCompleted : kAsyncScanFailed;
  portENTER_CRITICAL(&self->scan_mux_);
  if (self->async_scan_state_ == kAsyncScanPending &&
      self->active_scan_epoch_ != 0U &&
      self->active_scan_epoch_ == self->async_scan_epoch_) {
    self->async_scan_state_ = next;
  }
  portEXIT_CRITICAL(&self->scan_mux_);
}

RadioScanMode Esp32C5Hal::supportedScanMode() const {
  return (scan_done_handler_ != nullptr) ? RadioScanMode::Async : RadioScanMode::Sync;
}

bool Esp32C5Hal::startScanAsync(const ScanRequest& req) {
  if (qmHubOwnsRadio()) return false;
  if (!scan_done_handler_) return false;
  uint8_t cur_state = kAsyncScanIdle;
  portENTER_CRITICAL(&scan_mux_);
  cur_state = async_scan_state_;
  portEXIT_CRITICAL(&scan_mux_);
  if (cur_state != kAsyncScanIdle) {
    abortScanAsync();
  }
  if (promisc_active_.load(std::memory_order_acquire)) {
    disablePromiscuousInternal();
  }
  if (!radio_enabled_ && !setRadioEnabled(true)) return false;

  wifi_scan_config_t cfg;
  buildWifiScanConfig(req, &cfg);

  esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  portENTER_CRITICAL(&scan_mux_);
  uint32_t next_epoch = ++async_scan_epoch_;
  if (next_epoch == 0U) {
    next_epoch = ++async_scan_epoch_;
  }
  active_scan_epoch_ = next_epoch;
  async_scan_state_ = kAsyncScanPending;
  portEXIT_CRITICAL(&scan_mux_);

  const esp_err_t err = esp_wifi_scan_start(&cfg, false);
  if (err != ESP_OK) {
    portENTER_CRITICAL(&scan_mux_);
    if (active_scan_epoch_ == next_epoch) {
      async_scan_state_ = kAsyncScanIdle;
      active_scan_epoch_ = 0U;
    }
    portEXIT_CRITICAL(&scan_mux_);
    return false;
  }
  return true;
}

AsyncScanPoll Esp32C5Hal::pollScanAsync() {
  uint8_t st = kAsyncScanIdle;
  portENTER_CRITICAL(&scan_mux_);
  st = async_scan_state_;
  portEXIT_CRITICAL(&scan_mux_);
  switch (st) {
    case kAsyncScanPending:   return AsyncScanPoll::Pending;
    case kAsyncScanCompleted: return AsyncScanPoll::Completed;
    case kAsyncScanFailed:    return AsyncScanPoll::Failed;
    default:                  return AsyncScanPoll::Idle;
  }
}

int Esp32C5Hal::collectScanAsync(RawApObservation* out_buf, size_t max_count) {
  uint8_t st = kAsyncScanIdle;
  portENTER_CRITICAL(&scan_mux_);
  st = async_scan_state_;
  async_scan_state_ = kAsyncScanIdle;
  active_scan_epoch_ = 0U;
  portEXIT_CRITICAL(&scan_mux_);

  if (st != kAsyncScanCompleted) {
    if (radio_enabled_) {
      (void)esp_wifi_clear_ap_list();
    }
    return -1;
  }
  if (!radio_enabled_) {
    return -1;
  }
  if (!out_buf || max_count == 0) {
    (void)esp_wifi_clear_ap_list();
    return 0;
  }

  return collectScannedRecords(out_buf, max_count);
}

void Esp32C5Hal::abortScanAsync() {
  uint8_t prev = kAsyncScanIdle;
  portENTER_CRITICAL(&scan_mux_);
  prev = async_scan_state_;
  async_scan_state_ = kAsyncScanIdle;
  active_scan_epoch_ = 0U;
  portEXIT_CRITICAL(&scan_mux_);

  if (prev != kAsyncScanIdle && radio_enabled_) {
    if (prev == kAsyncScanPending) {
      (void)esp_wifi_scan_stop();
      // Yield 1 tick so higher-priority sys_evt (prio 20 > loopTask prio 1 on unicore C5)
      // drains any stale/stop-generated WIFI_EVENT_SCAN_DONE while active_scan_epoch_==0.
      vTaskDelay(1);
    }
    (void)esp_wifi_clear_ap_list();
  }
}

int Esp32C5Hal::scanBitmap(const ScanRequest& req,
                           RawApObservation* out_buf,
                           size_t max_count) {
  if (qmHubOwnsRadio()) return -1;
  if (!out_buf || max_count == 0) return 0;
  abortScanAsync();
  if (promisc_active_.load(std::memory_order_acquire)) {
    disablePromiscuousInternal();
  }
  if (!radio_enabled_ && !setRadioEnabled(true)) return -1;

  wifi_scan_config_t cfg;
  buildWifiScanConfig(req, &cfg);

  esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  esp_err_t err = esp_wifi_scan_start(&cfg, true);
  if (err != ESP_OK) {
    return -1;
  }

  return collectScannedRecords(out_buf, max_count);
}

void Esp32C5Hal::ensureEspNowReady(const uint8_t peer_mac[6], uint8_t home_ch) {
  if (qmHubOwnsRadio()) return;
  const uint8_t ch = home_ch ? home_ch : 1U;
  esp_wifi_set_band(WIFI_BAND_2G);
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);

  if (!espnow_initialized_) {
    if (esp_now_init() == ESP_OK) {
      espnow_initialized_ = true;
    } else {
      return;
    }
  }
  if (!espnow_peer_added_ ||
      memcmp(espnow_peer_mac_, peer_mac, 6) != 0 ||
      espnow_peer_ch_ != ch) {
    if (espnow_peer_added_) {
      esp_now_del_peer(espnow_peer_mac_);
      espnow_peer_added_ = false;
      espnow_peer_ch_ = 0U;
    }
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, peer_mac, 6);
    peer.channel = ch;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) {
      memcpy(espnow_peer_mac_, peer_mac, 6);
      espnow_peer_ch_ = ch;
      espnow_peer_added_ = true;
    }
  }
}

bool Esp32C5Hal::espNowSendAp(const uint8_t peer_mac[6],
                              uint8_t home_ch,
                              const EvilStructMessage& msg) {
  if (qmHubOwnsRadio()) return false;
  abortScanAsync();
  if (promisc_active_.load(std::memory_order_acquire)) {
    disablePromiscuousInternal();
  }
  ensureEspNowReady(peer_mac, home_ch);
  if (!espnow_initialized_ || !espnow_peer_added_) {
    return false;
  }
  return esp_now_send(peer_mac,
                      reinterpret_cast<const uint8_t*>(&msg),
                      sizeof(msg)) == ESP_OK;
}

void Esp32C5Hal::onPromiscuousRx(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (!buf || (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA)) return;
  Esp32C5Hal* self = g_promisc_hal.load(std::memory_order_acquire);
  if (!self || !self->promisc_active_.load(std::memory_order_acquire)) return;

  const auto* pkt = reinterpret_cast<const wifi_promiscuous_pkt_t*>(buf);
  if (pkt->rx_ctrl.rx_state != 0) return;

#if CONFIG_SOC_WIFI_HE_SUPPORT && (CONFIG_SOC_WIFI_MAC_VERSION_NUM == 3)
  // Verified against esp32c5-libs 3.3.12 esp_wifi_he_types.h:239-243:
  // dump_len excludes 4-byte FCS whereas sig_len includes FCS.
  const uint16_t raw_len =
      (pkt->rx_ctrl.dump_len > 0U && pkt->rx_ctrl.dump_len <= pkt->rx_ctrl.sig_len)
          ? static_cast<uint16_t>(pkt->rx_ctrl.dump_len)
          : static_cast<uint16_t>(pkt->rx_ctrl.sig_len);
#else
  const uint16_t raw_len = static_cast<uint16_t>(pkt->rx_ctrl.sig_len);
#endif
  if (raw_len < 24U) return;

  const uint8_t fc0 = pkt->payload[0];
  if (type == WIFI_PKT_MGMT) {
    if ((fc0 & 0x0FU) != 0x00U) return;  // Protocol Version 0 + Management Type 0 only
  } else {
    // WIFI_PKT_DATA: strictly filter for unencrypted 802.1X EAPOL (EtherType 0x888E)
    // so bulk TCP/UDP traffic never floods the 32-slot SPSC ring.
    if (!self->promisc_include_eapol_.load(std::memory_order_acquire)) return;
    if (!isEapolDataFrame(pkt->payload, raw_len)) return;
  }

  const uint8_t rx_ch = static_cast<uint8_t>(pkt->rx_ctrl.channel);
  const uint8_t ch =
      (rx_ch > 0U) ? rx_ch : self->promisc_channel_.load(std::memory_order_relaxed);
  const uint32_t seen_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
  (void)self->promisc_ring_.tryPush(
      fc0, ch, static_cast<int8_t>(pkt->rx_ctrl.rssi), pkt->payload, raw_len, seen_ms);
}

void Esp32C5Hal::disablePromiscuousInternal() {
  promisc_active_.store(false, std::memory_order_release);
  promisc_include_eapol_.store(false, std::memory_order_release);
  if (radio_enabled_) {
    (void)esp_wifi_set_promiscuous(false);
    (void)esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  }
  (void)promisc_ring_.drainDiscard();
}

void Esp32C5Hal::setPromiscuousCallback(PromiscuousCallback cb, void* ctx) {
  promisc_cb_ = cb;
  promisc_cb_ctx_ = ctx;
}

size_t Esp32C5Hal::drainPromiscuousFrames(size_t max_frames) {
  if (max_frames == 0U) return 0U;
  size_t drained = 0U;
  while (drained < max_frames) {
    const DefaultPromiscuousRing::Slot* slot = promisc_ring_.peek();
    if (!slot) break;
    // Copy slot to stack before consuming so callback re-entrancy (e.g. stop/re-enable)
    // cannot dangle pointers or mis-advance read_idx_.
    DefaultPromiscuousRing::Slot copy = *slot;
    promisc_ring_.consume();
    if (promisc_cb_ && promisc_active_.load(std::memory_order_acquire)) {
      PromiscuousFrame frame;
      frame.type_subtype = copy.type_subtype;
      frame.channel      = copy.channel;
      frame.rssi         = copy.rssi;
      frame.payload_len  = copy.payload_len;
      frame.payload      = copy.payload;
      frame.seen_ms      = copy.seen_ms;
      promisc_cb_(frame, promisc_cb_ctx_);
    }
    drained++;
  }
  return drained;
}

void Esp32C5Hal::setPromiscuousDataEapol(bool enable) {
  promisc_include_eapol_.store(enable, std::memory_order_release);
}

void Esp32C5Hal::setPromiscuous(bool enable, uint8_t channel) {
  if (qmHubOwnsRadio()) return;
  if (!enable) {
    disablePromiscuousInternal();
    return;
  }

  abortScanAsync();
  if (!radio_enabled_ && !setRadioEnabled(true)) {
    return;
  }

  // Gate producer off while configuring filter/callback/channel so stale channel frames never enter
  promisc_active_.store(false, std::memory_order_release);
  g_promisc_hal.store(this, std::memory_order_release);

  wifi_promiscuous_filter_t filter;
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
  if (promisc_include_eapol_.load(std::memory_order_acquire)) {
    filter.filter_mask |= WIFI_PROMIS_FILTER_MASK_DATA;
  }
  (void)esp_wifi_set_promiscuous_filter(&filter);
  (void)esp_wifi_set_promiscuous_rx_cb(&Esp32C5Hal::onPromiscuousRx);

  if (esp_wifi_set_promiscuous(true) != ESP_OK) {
    (void)promisc_ring_.drainDiscard();
    return;
  }

  if (channel > 0U) {
    // Verified against esp32c5-libs 3.3.12 esp_wifi.h:1706:
    // Prefer esp_wifi_set_channel directly in WIFI_BAND_MODE_AUTO; fall back to set_band if needed.
    esp_err_t ch_err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    if (ch_err != ESP_OK) {
      (void)esp_wifi_set_band(isChannel5g(channel) ? WIFI_BAND_5G : WIFI_BAND_2G);
      ch_err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    }
    if (ch_err != ESP_OK) {
      disablePromiscuousInternal();
      return;
    }
    promisc_channel_.store(channel, std::memory_order_relaxed);
  }

  (void)promisc_ring_.drainDiscard();
  promisc_active_.store(true, std::memory_order_release);
}

bool Esp32C5Hal::transmitRaw80211(uint8_t channel,
                                  const uint8_t* frame,
                                  size_t len,
                                  bool en_sys_seq) {
  if (qmHubOwnsRadio()) return false;
#if C5C_ENABLE_RESEARCH_TX
  if (!frame || (!isChannel2g(channel) && !isChannel5g(channel)) ||
      isPassiveOnlyChannel(channel) || !validateRawTxFrameHeader(frame, len)) {
    return false;
  }
  abortScanAsync();
  if (!radio_enabled_ && !setRadioEnabled(true)) {
    return false;
  }
  const bool was_promisc = promisc_active_.load(std::memory_order_acquire);
  const uint8_t prev_promisc_ch = promisc_channel_.load(std::memory_order_relaxed);
  const bool need_ch_switch = (was_promisc && prev_promisc_ch > 0U && prev_promisc_ch != channel);

  // Never transmit across a DFS/passive-only sniff channel switch (zero-radiation DFS fence)
  if (need_ch_switch && isPassiveOnlyChannel(prev_promisc_ch)) {
    return false;
  }
  // Gate promiscuous producer off during off-channel TX to prevent ring contamination
  if (need_ch_switch) {
    promisc_active_.store(false, std::memory_order_release);
    (void)esp_wifi_set_promiscuous(false);
  }

  bool band_forced = false;
  esp_err_t ch_err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  if (ch_err != ESP_OK) {
    (void)esp_wifi_set_band(isChannel5g(channel) ? WIFI_BAND_5G : WIFI_BAND_2G);
    band_forced = true;
    ch_err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  }
  bool tx_ok = false;
  if (ch_err == ESP_OK) {
    tx_ok = esp_wifi_80211_tx(WIFI_IF_STA, frame, static_cast<int>(len), en_sys_seq) == ESP_OK;
  }

  if (need_ch_switch) {
    // esp_wifi_80211_tx() enqueues asynchronously; wait for PHY TX FIFO drain before hopping back
    if (tx_ok) {
      vTaskDelay(pdMS_TO_TICKS(8));
    }
    esp_err_t rest_err = esp_wifi_set_channel(prev_promisc_ch, WIFI_SECOND_CHAN_NONE);
    if (rest_err != ESP_OK) {
      (void)esp_wifi_set_band(isChannel5g(prev_promisc_ch) ? WIFI_BAND_5G : WIFI_BAND_2G);
      rest_err = esp_wifi_set_channel(prev_promisc_ch, WIFI_SECOND_CHAN_NONE);
    }
    (void)promisc_ring_.drainDiscard();
    if (rest_err == ESP_OK && esp_wifi_set_promiscuous(true) == ESP_OK) {
      promisc_active_.store(true, std::memory_order_release);
    }
  } else if (band_forced && !was_promisc) {
    if (tx_ok) {
      vTaskDelay(pdMS_TO_TICKS(8));
    }
    (void)esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  }
  return tx_ok;
#else
  (void)channel;
  (void)frame;
  (void)len;
  (void)en_sys_seq;
  return false;
#endif
}

uint32_t Esp32C5Hal::randomU32() {
  return esp_random();
}

bool Esp32C5Hal::prepareQmHubRadio() {
  if (qmHubOwnsRadio()) return false;
  esp_now_peer_num_t peers{};
  const esp_err_t espnow_state = esp_now_get_peer_num(&peers);
  if (!espnow_initialized_ && espnow_state != ESP_ERR_ESPNOW_NOT_INIT) return false;
  if (!setRadioEnabled(true)) return false;
  abortScanAsync();
  stopBleObserver();
  if (ble_observer_active_) return false;
  disablePromiscuousInternal();
  if (espnow_initialized_) {
    const esp_err_t ended = esp_now_deinit();
    if (ended != ESP_OK && ended != ESP_ERR_ESPNOW_NOT_INIT) return false;
    espnow_initialized_ = false;
    espnow_peer_added_ = false;
    espnow_peer_ch_ = 0U;
    memset(espnow_peer_mac_, 0, sizeof(espnow_peer_mac_));
  }
  return true;
}

bool Esp32C5Hal::setRadioEnabled(bool enable) {
  if (!enable) {
#if C5C_ENABLE_PROTO_QM
    qm_hub_.end();
#endif
    if (qmHubOwnsRadio()) return false;
    if (!radio_enabled_) return true;
    abortScanAsync();
    if (espnow_initialized_) {
      (void)esp_now_deinit();
      espnow_initialized_ = false;
      espnow_peer_added_ = false;
      espnow_peer_ch_ = 0U;
    }
    disablePromiscuousInternal();
    const esp_err_t err = esp_wifi_stop();
    if (err == ESP_OK || err == ESP_ERR_WIFI_NOT_STARTED || err == ESP_ERR_WIFI_NOT_INIT) {
      radio_enabled_ = false;
      return true;
    }
    return false;
  }

  if (radio_enabled_) return true;
  WiFi.setSleep(WIFI_PS_NONE);
  if (WiFi.getMode() != WIFI_MODE_STA) {
    if (!WiFi.mode(WIFI_STA)) {
      return false;
    }
  } else {
    const esp_err_t err = esp_wifi_start();
    if (err != ESP_OK) {
      return false;
    }
  }
  if (!scan_done_handler_) {
    const esp_err_t reg_err = esp_event_handler_instance_register(
        WIFI_EVENT, WIFI_EVENT_SCAN_DONE, &Esp32C5Hal::onWifiScanDone, this, &scan_done_handler_);
    if (reg_err != ESP_OK) {
      scan_done_handler_ = nullptr;
    }
  }
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  esp_wifi_set_max_tx_power(84);
  radio_enabled_ = true;
  return true;
}

bool Esp32C5Hal::erasePhyCalData() {
  // Verified against esp32c5-libs 3.3.12 include/esp_phy/include/esp_phy_init.h:153:
  // Erases ONLY the "phy" NVS calibration namespace while preserving user "c5c" settings.
  const esp_err_t err = esp_phy_erase_cal_data_in_nvs();
  if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) {
    delay(50);
    return true;
  }
  return false;
}

uint32_t Esp32C5Hal::largestFreeBlockBytes() const {
  return static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

bool Esp32C5Hal::supportsBleObserver() const {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  return true;
#else
  return false;
#endif
}

void Esp32C5Hal::onBleReset(int reason) {
  (void)reason;
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  g_ble_synced.store(false, std::memory_order_release);
#endif
}

void Esp32C5Hal::onBleSync(void) {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  uint8_t addr_type = BLE_OWN_ADDR_PUBLIC;
  (void)ble_hs_id_infer_auto(0, &addr_type);
  g_ble_own_addr_type.store(addr_type, std::memory_order_release);
  g_ble_synced.store(true, std::memory_order_release);
#endif
}

void Esp32C5Hal::bleHostTask(void* param) {
  (void)param;
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  nimble_port_run();
  g_ble_host_task_running.store(false, std::memory_order_release);
  // Suspend instead of calling nimble_port_freertos_deinit() inside this task:
  // libbt.a's esp_nimble_disable() calls vTaskDelete(host_task_h) before clearing
  // host_task_h = 0, so self-deletion skips clearing the handle and leaks TCB cleanup.
  for (;;) {
    vTaskSuspend(nullptr);
  }
#endif
}

void Esp32C5Hal::handleBleGapEventInternal(void* raw_event, uint32_t epoch) {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  auto* event = static_cast<struct ble_gap_event*>(raw_event);
  if (!event) {
    return;
  }
  if (epoch != ble_scan_epoch_.load(std::memory_order_acquire)) {
    return;  // Ignore stale callbacks from a superseded or cancelled scan window
  }
  if (event->type == BLE_GAP_EVENT_DISC) {
    const struct ble_gap_disc_desc& d = event->disc;
    if (d.rssi == 127) {
      return;  // RSSI unavailable per ble_gap.h:522
    }
    RawBleObservation obs{};
    obs.seen_ms = millis();
    // NimBLE stores bd_addr little-endian in addr.val[0..5]; reverse to big-endian network order
    for (size_t i = 0; i < 6U; ++i) {
      obs.addr[i] = d.addr.val[5U - i];
    }
    obs.addr_type = (d.addr.type == BLE_ADDR_PUBLIC || d.addr.type == BLE_ADDR_PUBLIC_ID) ? 0U : 1U;
    obs.rssi = d.rssi;
    obs.flags = mapBleAdvEventTypeToFlags(d.event_type);
    parseBleAdvertisingData(d.data, d.length_data, &obs);

    portENTER_CRITICAL(&ble_mux_);
    if (ble_ring_ && ble_ring_count_ < kBleRingCap) {
      ble_ring_[ble_ring_head_] = obs;
      ble_ring_head_ = static_cast<uint8_t>((ble_ring_head_ + 1U) % kBleRingCap);
      ble_ring_count_++;
    }
    portEXIT_CRITICAL(&ble_mux_);
  } else if (event->type == BLE_GAP_EVENT_DISC_COMPLETE) {
    if (epoch == ble_scan_epoch_.load(std::memory_order_acquire)) {
      ble_scan_pending_.store(false, std::memory_order_release);
    }
  }
#else
  (void)raw_event;
  (void)epoch;
#endif
}

#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
static int onBleGapEventTrampoline(struct ble_gap_event* event, void* arg) {
  const uint32_t epoch = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
  Esp32C5Hal* self = g_ble_hal.load(std::memory_order_acquire);
  if (!self) {
    return 0;
  }
  g_ble_cb_inflight.fetch_add(1U, std::memory_order_acq_rel);
  // Double-check after incrementing inflight counter to synchronize with stopBleObserver()
  self = g_ble_hal.load(std::memory_order_acquire);
  if (self) {
    self->handleBleGapEventInternal(event, epoch);
  }
  g_ble_cb_inflight.fetch_sub(1U, std::memory_order_acq_rel);
  return 0;
}
#endif

bool Esp32C5Hal::startBleObserver() {
  if (qmHubOwnsRadio()) return false;
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  if (ble_observer_active_) {
    if (g_ble_synced.load(std::memory_order_acquire) &&
        g_ble_hal.load(std::memory_order_acquire) == this) {
      return true;
    }
    stopBleObserver();
    if (ble_observer_active_) {
      return false;
    }
  }

  RawBleObservation* ring =
      static_cast<RawBleObservation*>(calloc(kBleRingCap, sizeof(RawBleObservation)));
  if (!ring) {
    return false;
  }

  // NOTE: Under ESP-IDF 5.x NimBLE (arduino-esp32 3.3.12 BLEDevice.cpp:414),
  // nimble_port_init() initializes and enables the BLE controller internally;
  // pre-calling btStartMode(BT_MODE_BLE) leaves the controller ENABLED and causes
  // nimble_port_init() to fail with ESP_ERR_INVALID_STATE.
  const esp_err_t init_err = nimble_port_init();
  if (init_err != ESP_OK) {
    (void)btStop();
    free(ring);
    return false;
  }

  // Strictly passive Observer: disable GATT server hooks, SMP bonding, and NVS store callbacks
  ble_hs_cfg.gatts_register_cb = nullptr;
  ble_hs_cfg.gatts_register_arg = nullptr;
  ble_hs_cfg.store_gen_key_cb = nullptr;
  ble_hs_cfg.store_read_cb = nullptr;
  ble_hs_cfg.store_write_cb = nullptr;
  ble_hs_cfg.store_delete_cb = nullptr;
  ble_hs_cfg.store_status_cb = nullptr;
  ble_hs_cfg.store_status_arg = nullptr;
  ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
  ble_hs_cfg.sm_oob_data_flag = 0;
  ble_hs_cfg.sm_bonding = 0;
  ble_hs_cfg.sm_mitm = 0;
  ble_hs_cfg.sm_sc = 0;
  ble_hs_cfg.sm_sc_only = 0;
  ble_hs_cfg.sm_our_key_dist = 0;
  ble_hs_cfg.sm_their_key_dist = 0;
  ble_hs_cfg.reset_cb = &Esp32C5Hal::onBleReset;
  ble_hs_cfg.sync_cb = &Esp32C5Hal::onBleSync;

  portENTER_CRITICAL(&ble_mux_);
  ble_ring_ = ring;
  ble_ring_head_ = 0U;
  ble_ring_tail_ = 0U;
  ble_ring_count_ = 0U;
  portEXIT_CRITICAL(&ble_mux_);
  ble_scan_pending_.store(false, std::memory_order_release);

  g_ble_synced.store(false, std::memory_order_release);
  g_ble_own_addr_type.store(BLE_OWN_ADDR_PUBLIC, std::memory_order_release);
  g_ble_hal.store(this, std::memory_order_release);
  g_ble_host_task_running.store(true, std::memory_order_release);
  ble_observer_active_ = true;

  nimble_port_freertos_init(&Esp32C5Hal::bleHostTask);

  const uint32_t wait_start_ms = millis();
  while (!g_ble_synced.load(std::memory_order_acquire) && (millis() - wait_start_ms) < 1000UL) {
    delay(2);
  }
  if (!g_ble_synced.load(std::memory_order_acquire)) {
    stopBleObserver();
    return false;
  }
  return true;
#else
  return false;
#endif
}

void Esp32C5Hal::stopBleObserver() {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  if (!ble_observer_active_) {
    return;
  }
  cancelBleScanWindow();
  // Invalidate callback trampoline and wait for any in-flight GAP callback to exit
  g_ble_hal.store(nullptr, std::memory_order_release);
  g_ble_synced.store(false, std::memory_order_release);

  const uint32_t cb_wait_start = millis();
  while (g_ble_cb_inflight.load(std::memory_order_acquire) != 0U &&
         (millis() - cb_wait_start) < 200UL) {
    vTaskDelay(1);
  }
  if (g_ble_cb_inflight.load(std::memory_order_acquire) != 0U) {
    // Fail-safe: refuse to tear down NimBLE/ring while a callback is still active (prevent UAF)
    return;
  }

  (void)nimble_port_stop();
  const uint32_t wait_start_ms = millis();
  while (g_ble_host_task_running.load(std::memory_order_acquire) &&
         (millis() - wait_start_ms) < 500UL) {
    vTaskDelay(1);
  }
  if (g_ble_host_task_running.load(std::memory_order_acquire)) {
    // Fail-safe: refuse to deinit/free while NimBLE host task has not exited (prevent stack tear)
    return;
  }
  // Delete host task synchronously from loopTask so libbt.a clears host_task_h = 0
  // and immediately reclaims the 5,120 B host task stack before tearing down NimBLE.
  nimble_port_freertos_deinit();
  (void)nimble_port_deinit();
  // Return controller to IDLE (frees dynamic allocations) without irreversible btMemRelease()
  (void)btStop();

  RawBleObservation* ring_to_free = nullptr;
  portENTER_CRITICAL(&ble_mux_);
  ring_to_free = ble_ring_;
  ble_ring_ = nullptr;
  ble_ring_head_ = 0U;
  ble_ring_tail_ = 0U;
  ble_ring_count_ = 0U;
  portEXIT_CRITICAL(&ble_mux_);
  ble_scan_pending_.store(false, std::memory_order_release);

  if (ring_to_free) {
    free(ring_to_free);
  }
  ble_observer_active_ = false;
#endif
}

bool Esp32C5Hal::startBleScanWindow(uint16_t duration_ms) {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  if (!ble_observer_active_ || !g_ble_synced.load(std::memory_order_acquire) || duration_ms == 0U) {
    return false;
  }
  cancelBleScanWindow();
  if (ble_scan_pending_.load(std::memory_order_acquire)) {
    return false;  // Previous scan did not stop cleanly
  }

  struct ble_gap_disc_params params;
  memset(&params, 0, sizeof(params));
  params.itvl = 0x0050U;   // 50 ms (units of 0.625 ms)
  params.window = 0x0050U; // 50 ms (100% duty across 200 ms stagger slice, covering ch 37/38/39)
  params.filter_policy = BLE_HCI_SCAN_FILT_NO_WL;
  params.limited = 0;
  params.passive = 1;      // Strictly passive Observer: zero SCAN_REQ transmissions
  params.filter_duplicates = 0;
  params.disable_observer_mode = 0;

  const uint32_t epoch = ble_scan_epoch_.fetch_add(1U, std::memory_order_acq_rel) + 1U;
  ble_scan_pending_.store(true, std::memory_order_release);

  const uint8_t own_addr_type = g_ble_own_addr_type.load(std::memory_order_acquire);
  const int rc = ble_gap_disc(own_addr_type,
                              static_cast<int32_t>(duration_ms),
                              &params,
                              &onBleGapEventTrampoline,
                              reinterpret_cast<void*>(static_cast<uintptr_t>(epoch)));
  if (rc != 0) {
    ble_scan_pending_.store(false, std::memory_order_release);
    return false;
  }
  return true;
#else
  (void)duration_ms;
  return false;
#endif
}

bool Esp32C5Hal::isBleScanWindowPending() const {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  return ble_observer_active_ && ble_scan_pending_.load(std::memory_order_acquire);
#else
  return false;
#endif
}

void Esp32C5Hal::cancelBleScanWindow() {
#if defined(CONFIG_BT_ENABLED) && defined(CONFIG_BT_NIMBLE_ENABLED)
  if (!ble_observer_active_) {
    return;
  }
  ble_scan_epoch_.fetch_add(1U, std::memory_order_acq_rel);
  if (ble_gap_disc_active()) {
    const int rc = ble_gap_disc_cancel();
    if (rc != 0 && rc != BLE_HS_EALREADY && ble_gap_disc_active()) {
      return;  // Keep ble_scan_pending_ true while controller scan remains active
    }
  }
  ble_scan_pending_.store(false, std::memory_order_release);
#endif
}

size_t Esp32C5Hal::drainBleObservations(RawBleObservation* out_buf, size_t max_count) {
  if (!out_buf || max_count == 0U) {
    return 0U;
  }
  size_t drained = 0U;
  portENTER_CRITICAL(&ble_mux_);
  while (ble_ring_ && ble_ring_count_ > 0U && drained < max_count) {
    out_buf[drained++] = ble_ring_[ble_ring_tail_];
    ble_ring_tail_ = static_cast<uint8_t>((ble_ring_tail_ + 1U) % kBleRingCap);
    ble_ring_count_--;
  }
  portEXIT_CRITICAL(&ble_mux_);
  return drained;
}

bool Esp32C5Hal::isUsbHostConnected() const {
#if ARDUINO_USB_CDC_ON_BOOT
  return static_cast<bool>(Serial);
#else
  return false;
#endif
}

bool Esp32C5Hal::writeBytesPort(PortId port, const uint8_t* data, size_t len) {
  if (!data || len == 0) return true;

  if (port == kPortUsb) {
    // FW-OPT-01:
    // 1. When !Serial (!isCDC_Connected()), HWCDC::write() is strictly non-blocking (0-wait
    //    flushTXBuffer() + re-arms IN_EMPTY ISR so boot banner & host pickup recover cleanly).
    // 2. When connected but host stops draining, wait <=5ms then enter 200ms stall cooldown so
    //    bursts never accumulate N*20ms loop() stalls.
#if ARDUINO_USB_CDC_ON_BOOT
    if (!Serial) {
      usb_stall_active_ = false;
      return Serial.write(data, len) == len;
    }
#endif
    const uint32_t now = millis();
    if (Serial.availableForWrite() < static_cast<int>(len)) {
      if (usb_stall_active_ &&
          static_cast<int32_t>(usb_stall_until_ms_ - now) > 0) {
        return false;
      }
      const uint32_t t0 = now;
      while (Serial.availableForWrite() < static_cast<int>(len)) {
        if ((millis() - t0) >= 5UL) {
          usb_stall_active_ = true;
          usb_stall_until_ms_ = millis() + 200UL;
          return false;
        }
        delay(1);
      }
    }
    usb_stall_active_ = false;
    return Serial.write(data, len) == len;
  }

  if (port == kPortUart1) {
    // kPortUart1: write strictly to SYNC-2W TX ring or UART1 (never cross-write to USB-CDC!).
    // Hardware GPSPI2 FIFO is loaded exclusively inside onSync2wClkEdgeIsr() falling edges.
    if (loadSync2wActive()) {
      portENTER_CRITICAL(&sync2w_mux_);
      const bool ok = sync2w_codec_.enqueueTxAtomic(data, len);
      portEXIT_CRITICAL(&sync2w_mux_);
      return ok;
    }
    if (!uart_tx_attached_) {
      return false;
    }
    return uart1_.write(data, len) == len;
  }

  return false;
}

bool Esp32C5Hal::writeLine(Origin target, const char* data, size_t len) {
  return writeLinePort(originToPort(target), data, len);
}

bool Esp32C5Hal::writeLinePort(PortId port, const char* data, size_t len) {
  return writeBytesPort(port, reinterpret_cast<const uint8_t*>(data), len);
}

bool Esp32C5Hal::writeRawBytes(PortId port, const uint8_t* data, size_t len) {
  return writeBytesPort(port, data, len);
}

void Esp32C5Hal::uartTxAttach() {
  if (loadSync2wActive()) return;
  if (uart_tx_attached_) return;
  if (!uart1_.setPins(C5C_UART1_RX_PIN, C5C_UART1_TX_PIN)) return;
  delayMicroseconds(200);
  uart_tx_attached_ = true;
}

void Esp32C5Hal::uartTxDetach() {
  if (loadSync2wActive()) return;
#if C5C_UART1_QUIET_HIZ
  if (!uart_tx_attached_) return;
  uart1_.flush(true);
  pinMode(C5C_UART1_TX_PIN, INPUT);
  uart_tx_attached_ = false;
#endif
}

void Esp32C5Hal::uartTxFlush() {
  if (loadSync2wActive()) return;
  if (uart_tx_attached_) {
    uart1_.flush(true);
  }
}

bool Esp32C5Hal::setPortBaudRate(PortId port, uint32_t baud_rate) {
  if (port == kPortUsb) {
    return true;
  }
  if (port != kPortUart1) {
    return false;
  }
  if (loadSync2wActive()) {
    return false;
  }
  if (baud_rate < kC5cUartMinBaud || baud_rate > kC5cUartMaxBaud) {
    return false;
  }
  if (baud_rate == uart1_baud_) {
    return true;
  }
  if (uart_tx_attached_) {
    // Wait for pending ASCII ACK bytes to finish shifting out + 2 ms guard silence before
    // switching UART clock divider (prevents tail-bit framing glitches).
    uart1_.flush(true);
    delay(2);
  }
  // Verified against arduino-esp32 3.3.12 HardwareSerial.cpp:497-499 & esp32-hal-uart.c:1799-1855:
  // updateBaudRate() updates only the baud divider & clock source without re-attaching GPIO TX pin,
  // strictly preserving QUIET_HIZ state when detached.
  uart1_.updateBaudRate(baud_rate);
  const uint32_t actual = uart1_.baudRate();
  const uint32_t diff = (actual >= baud_rate) ? (actual - baud_rate) : (baud_rate - actual);
  if (actual == 0U || diff > (baud_rate / 20U + 1U)) {
    // Roll back hardware divider to previous known-good baud so software/hardware never diverge.
    uart1_.updateBaudRate(uart1_baud_);
    return false;
  }
  g_uart1_rx_err_count.store(0U, std::memory_order_release);
  uart1_baud_ = baud_rate;
  return true;
}

uint32_t Esp32C5Hal::portBaudRate(PortId port) const {
  if (port == kPortUart1) {
    return uart1_baud_;
  }
  return 0U;
}

void Esp32C5Hal::restoreUart1QuietHiz() {
  const gpio_num_t rx_pin = static_cast<gpio_num_t>(C5C_UART1_RX_PIN);
  gpio_set_pull_mode(rx_pin, GPIO_PULLUP_ONLY);
  uart1_.setRxBufferSize(1024);
  uart1_.onReceiveError(onUart1RxError);
  g_uart1_rx_err_count.store(0U, std::memory_order_release);
  uart1_baud_ = kC5cUartDefaultBaud;
#if C5C_UART1_QUIET_HIZ
  pinMode(static_cast<gpio_num_t>(C5C_UART1_TX_PIN), INPUT);
  uart1_.begin(kC5cUartDefaultBaud, SERIAL_8N1, C5C_UART1_RX_PIN, -1);
  uart_tx_attached_ = false;
#else
  uart1_.begin(kC5cUartDefaultBaud, SERIAL_8N1, C5C_UART1_RX_PIN, C5C_UART1_TX_PIN);
  uart_tx_attached_ = true;
#endif
}

void IRAM_ATTR Esp32C5Hal::parkGpspi2VirtualCsIsr() {
  // Disconnect active virtual CS (CONST_ONE_INPUT = inactive HIGH) so GPSPI2 ignores clocks
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICS0_IN_IDX, false);
}

void IRAM_ATTR Esp32C5Hal::forceTxPinHiZIsr() {
  // Release GPIO7 (SDIO) purely to Hi-Z INPUT (zero active high pre-charge!)
  gpio_ll_matrix_out_default(&GPIO, static_cast<uint32_t>(C5C_UART1_TX_PIN));
  gpio_ll_output_disable(&GPIO, static_cast<uint32_t>(C5C_UART1_TX_PIN));
  gpio_ll_input_enable(&GPIO, static_cast<uint32_t>(C5C_UART1_TX_PIN));
}

void IRAM_ATTR Esp32C5Hal::armSync2wPcntThresIsr(int thres) {
  // Verified on ESP32-C5 silicon: PCNT.ctrl.clk_en=1 and set_thres_value MUST precede clear_count
  // so shadow comparator latches the new threshold cleanly before counting starts.
  PCNT.ctrl.clk_en = 1;
  pcnt_ll_stop_count(&PCNT, 0);
  pcnt_ll_set_thres_value(&PCNT, 0, 0, thres);
  pcnt_ll_clear_count(&PCNT, 0);
  pcnt_ll_clear_intr_status(&PCNT, PCNT_LL_UNIT_WATCH_EVENT(0));
  pcnt_ll_start_count(&PCNT, 0);
}

void IRAM_ATTR Esp32C5Hal::armSync2wTxIsr(const uint8_t* frame, size_t wire_len, int pcnt_target,
                                          bool clear_fspiq_ff) {
  const uint32_t sdio_pin = static_cast<uint32_t>(C5C_UART1_TX_PIN);
  const uint32_t clk_pin = static_cast<uint32_t>(C5C_UART1_RX_PIN);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICS0_IN_IDX, false);
  if (clear_fspiq_ff) {
    // Disconnected internal 2-bit zero clock with 1us APB settle delays clears Mode 1 FSPIQ
    // output flip-flop to 0 without disturbing GPIO7 (if already output during resync, matrix
    // falls back to GPIO_OUT=0; if Hi-Z INPUT on entry, stays Hi-Z until armed at function end).
    gpio_ll_set_level(&GPIO, sdio_pin, 0U);
    gpio_ll_matrix_out_default(&GPIO, sdio_pin);
    spi_ll_slave_reset(&GPSPI2);
    GPSPI2.data_buf[0].buf = 0U;
    spi_ll_cpu_tx_fifo_reset(&GPSPI2);
    spi_ll_user_start(&GPSPI2);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICLK_IN_IDX, false);
    esp_rom_delay_us(1);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICS0_IN_IDX, false);
    esp_rom_delay_us(1);
    for (int pulse = 0; pulse < 2; ++pulse) {
      esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICLK_IN_IDX, false);
      esp_rom_delay_us(1);
      esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICLK_IN_IDX, false);
      esp_rom_delay_us(1);
    }
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICS0_IN_IDX, false);
    esp_rom_delay_us(1);
    esp_rom_gpio_connect_in_signal(clk_pin, FSPICLK_IN_IDX, false);
    esp_rom_delay_us(1);
  }
  spi_ll_slave_reset(&GPSPI2);
  spi_ll_set_data_pin_idle_level(&GPSPI2, false);
  size_t valid_words = (wire_len + 3U) >> 2U;
  if (valid_words == 0U) valid_words = 1U;
  else if (valid_words > 16U) valid_words = 16U;
  for (size_t w = 0U; w < valid_words; ++w) {
    const size_t b = w * 4U;
    uint32_t word = 0U;
    if (b < wire_len) word |= static_cast<uint32_t>(frame[b]);
    if ((b + 1U) < wire_len) word |= (static_cast<uint32_t>(frame[b + 1U]) << 8U);
    if ((b + 2U) < wire_len) word |= (static_cast<uint32_t>(frame[b + 2U]) << 16U);
    if ((b + 3U) < wire_len) word |= (static_cast<uint32_t>(frame[b + 3U]) << 24U);
    GPSPI2.data_buf[w].buf = word;
  }
  for (size_t w = valid_words; w < 4U; ++w) {
    GPSPI2.data_buf[w].buf = 0U;
  }
  spi_ll_cpu_tx_fifo_reset(&GPSPI2);
  spi_ll_cpu_rx_fifo_reset(&GPSPI2);
  spi_ll_clear_int_stat(&GPSPI2);
  spi_ll_user_start(&GPSPI2);
  armSync2wPcntThresIsr(pcnt_target);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICS0_IN_IDX, false);
  esp_rom_gpio_connect_out_signal(sdio_pin, FSPIQ_OUT_IDX, false, false);
  gpio_ll_output_enable(&GPIO, sdio_pin);
}

void IRAM_ATTR Esp32C5Hal::armSync2wRxIsr(int pcnt_target) {
  // CRITICAL SILICON INVARIANT (Turnaround A):
  // Latch GPIO7 LOW via GPIO_OUT=0 BEFORE raising virtual FSPICS0_IN_IDX=1 (which immediately
  // deasserts peripheral FSPIQ_OEN). Only after zero-prefill GPSPI2 RX and PCNT are fully armed
  // do we switch GPIO7 purely to Hi-Z INPUT so pull-up rises cleanly to 1 (RX_READY).
  const uint32_t sdio_pin = static_cast<uint32_t>(C5C_UART1_TX_PIN);
  gpio_ll_set_level(&GPIO, sdio_pin, 0U);
  gpio_ll_matrix_out_default(&GPIO, sdio_pin);
  gpio_ll_output_enable(&GPIO, sdio_pin);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICS0_IN_IDX, false);
  spi_ll_slave_reset(&GPSPI2);
  for (size_t w = 0U; w < 16U; ++w) {
    GPSPI2.data_buf[w].buf = 0U;
  }
  spi_ll_cpu_rx_fifo_reset(&GPSPI2);
  spi_ll_cpu_tx_fifo_reset(&GPSPI2);
  spi_ll_clear_int_stat(&GPSPI2);
  spi_ll_user_start(&GPSPI2);
  armSync2wPcntThresIsr(pcnt_target);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICS0_IN_IDX, false);
  forceTxPinHiZIsr();
}

void IRAM_ATTR Esp32C5Hal::readSync2wRxBytesIsr(uint8_t out_bytes[kC5cSync2wFrameBytes]) {
  // Silicon invariant: raise virtual FSPICS0_IN_IDX=1 BEFORE reading non-DMA data_buf[0..15]
  // so partial tail words (16b token / 504b 63B downlink) flush into SRAM on the same transaction.
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICS0_IN_IDX, false);
  for (size_t w = 0U; w < 16U; ++w) {
    const uint32_t word = GPSPI2.data_buf[w].buf;
    out_bytes[w * 4U + 0U] = static_cast<uint8_t>(word & 0xFFU);
    out_bytes[w * 4U + 1U] = static_cast<uint8_t>((word >> 8U) & 0xFFU);
    out_bytes[w * 4U + 2U] = static_cast<uint8_t>((word >> 16U) & 0xFFU);
    out_bytes[w * 4U + 3U] = static_cast<uint8_t>((word >> 24U) & 0xFFU);
  }
}

void IRAM_ATTR Esp32C5Hal::onSync2wPcntIsr(void* arg) {
  const uint32_t intr_st = pcnt_ll_get_intr_status(&PCNT);
  if (intr_st == 0U) {
    return;
  }
  pcnt_ll_clear_intr_status(&PCNT, intr_st);
  auto* self = static_cast<Esp32C5Hal*>(arg);
  if (!self || !self->loadSync2wActive()) {
    return;
  }
  const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
  portENTER_CRITICAL_ISR(&self->sync2w_mux_);
  self->sync2w_last_progress_us_ = now_us;
  self->sync2w_last_seen_pcnt_ = 0;

  const Sync2wPhase cur_phase = self->sync2w_codec_.phase();
  const uint8_t* rx_ptr = nullptr;
  if (cur_phase == Sync2wPhase::TokenRx || cur_phase == Sync2wPhase::DownlinkRx) {
    readSync2wRxBytesIsr(self->sync2w_rx_scratch_);
    rx_ptr = self->sync2w_rx_scratch_;
  }
  const Sync2wPcntAction act = self->sync2w_codec_.onPcntThresholdIsr(rx_ptr, now_us);
  if (act == Sync2wPcntAction::ArmTx505) {
    armSync2wTxIsr(self->sync2w_codec_.activeTxFrame(), kC5cSync2wFrameBytes,
                   kC5cSync2wUplinkClocks, false);
  } else if (act == Sync2wPcntAction::ArmRx16) {
    armSync2wRxIsr(kC5cSync2wTokenClocks);
  } else if (act == Sync2wPcntAction::ArmTx17) {
    armSync2wTxIsr(self->sync2w_codec_.activeGrantFrame(), 16U,
                   kC5cSync2wGrantClocks, false);
  } else if (act == Sync2wPcntAction::ArmRx504) {
    armSync2wRxIsr(kC5cSync2wDownlinkClocks);
  } else if (act == Sync2wPcntAction::ExitToUart) {
    pcnt_ll_stop_count(&PCNT, 0);
    parkGpspi2VirtualCsIsr();
    forceTxPinHiZIsr();
  }
  portEXIT_CRITICAL_ISR(&self->sync2w_mux_);
}

bool Esp32C5Hal::canEnterSync2w() const {
#if C5C_UART1_QUIET_HIZ
  return (C5C_UART1_RX_PIN >= 0) && (C5C_UART1_TX_PIN >= 0);
#else
  return false;
#endif
}

bool Esp32C5Hal::enterSync2w() {
  if (loadSync2wActive()) {
    return true;
  }
  if (!canEnterSync2w()) {
    return false;
  }

  // Ensure pending ASCII #SYNC2W,1 ACK stop-bit finishes shifting out before detaching UART1
  if (uart_tx_attached_) {
    uart1_.flush(true);
    delay(2);
  }
  uart1_.end();
  uart_tx_attached_ = false;
  g_uart1_rx_err_count.store(0U, std::memory_order_release);

  const gpio_num_t clk_pin = static_cast<gpio_num_t>(C5C_UART1_RX_PIN);
  const gpio_num_t sdio_pin = static_cast<gpio_num_t>(C5C_UART1_TX_PIN);

  // GPIO6 (CLK): INPUT + PULLDOWN + Schmitt Hysteresis + NO GPIO edge interrupt + NO IO_MUX RC pin_filter
  gpio_reset_pin(clk_pin);
  gpio_set_direction(clk_pin, GPIO_MODE_INPUT);
  gpio_set_pull_mode(clk_pin, GPIO_PULLDOWN_ONLY);
  gpio_set_intr_type(clk_pin, GPIO_INTR_DISABLE);
  gpio_intr_disable(clk_pin);
  gpio_ll_pin_filter_disable(&GPIO, static_cast<uint32_t>(clk_pin));
  gpio_ll_pin_input_hysteresis_enable(&GPIO, static_cast<uint32_t>(clk_pin));

  // Wait up to 60ms for Host to drop CLK from UART-idle HIGH to SPI-idle LOW BEFORE arming PCNT,
  // preventing the initial 1->0 transition from being miscounted as falling clock edge #1 of 505.
  const uint32_t clk_wait_t0 = millis();
  while (gpio_ll_get_level(&GPIO, static_cast<uint32_t>(clk_pin)) != 0 &&
         (millis() - clk_wait_t0) < 60U) {
    delay(1);
  }

  // GPIO7 (SDIO): weakest drive CAP_0 (~5 mA) + internal pull-up + input always enabled + hysteresis
  gpio_reset_pin(sdio_pin);
  gpio_ll_od_disable(&GPIO, static_cast<uint32_t>(sdio_pin));
  gpio_ll_set_drive_capability(&GPIO, static_cast<uint32_t>(sdio_pin), GPIO_DRIVE_CAP_0);
  gpio_ll_pulldown_dis(&GPIO, static_cast<uint32_t>(sdio_pin));
  gpio_ll_pullup_en(&GPIO, static_cast<uint32_t>(sdio_pin));
  gpio_ll_input_enable(&GPIO, static_cast<uint32_t>(sdio_pin));
  gpio_ll_pin_filter_disable(&GPIO, static_cast<uint32_t>(sdio_pin));
  gpio_ll_pin_input_hysteresis_enable(&GPIO, static_cast<uint32_t>(sdio_pin));

  // Enable and reset GPSPI2 via ESP32-C5 RCC atomic macro
  PERIPH_RCC_ATOMIC() {
    spi_ll_enable_bus_clock(SPI2_HOST, true);
    spi_ll_reset_register(SPI2_HOST);
    spi_ll_enable_clock(SPI2_HOST, true);
  }
  spi_ll_slave_init(&GPSPI2);
  spi_ll_slave_set_mode(&GPSPI2, 1, false);  // Mode 1 (CPOL=0, CPHA=1)
  spi_ll_set_tx_lsbfirst(&GPSPI2, false);
  spi_ll_set_rx_lsbfirst(&GPSPI2, false);
  spi_ll_set_half_duplex(&GPSPI2, false);
  spi_ll_dma_tx_enable(&GPSPI2, false);
  spi_ll_dma_rx_enable(&GPSPI2, false);
  spi_ll_enable_miso(&GPSPI2, 1);
  spi_ll_enable_mosi(&GPSPI2, 1);
  spi_ll_set_data_pin_idle_level(&GPSPI2, false);
  spi_ll_disable_int(&GPSPI2);
  GPSPI2.clk_gate.clk_en = 1;

  // Enable and reset PCNT Unit 0 Ch 0 (count falling SCLK edges with 3-cycle 75ns APB digital filter)
  PERIPH_RCC_ATOMIC() {
    pcnt_ll_enable_bus_clock(0, true);
    pcnt_ll_reset_register(0);
  }
  PCNT.ctrl.clk_en = 1;
  pcnt_ll_stop_count(&PCNT, 0);
  pcnt_ll_disable_all_events(&PCNT, 0);
  pcnt_ll_set_edge_action(&PCNT, 0, 0,
                          PCNT_CHANNEL_EDGE_ACTION_HOLD,
                          PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_ll_set_level_action(&PCNT, 0, 0,
                           PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                           PCNT_CHANNEL_LEVEL_ACTION_KEEP);
  pcnt_ll_set_glitch_filter_thres(&PCNT, 0, kC5cSync2wPcntFilterCycles);
  pcnt_ll_enable_glitch_filter(&PCNT, 0, true);
  pcnt_ll_set_high_limit_value(&PCNT, 0, 4096);
  pcnt_ll_set_low_limit_value(&PCNT, 0, -4096);
  pcnt_ll_enable_thres_event(&PCNT, 0, 0, true);
  pcnt_ll_clear_count(&PCNT, 0);
  pcnt_ll_clear_intr_status(&PCNT, PCNT_LL_UNIT_WATCH_EVENT(0));

  // Route GPIO6 -> FSPICLK_IN_IDX & PCNT_SIG_CH0_IN0_IDX; GPIO7 -> FSPID_IN_IDX
  esp_rom_gpio_connect_in_signal(static_cast<uint32_t>(clk_pin), FSPICLK_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(static_cast<uint32_t>(clk_pin), PCNT_SIG_CH0_IN0_IDX, false);
  esp_rom_gpio_connect_in_signal(static_cast<uint32_t>(sdio_pin), FSPID_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, FSPICS0_IN_IDX, false);

  sync2w_pcnt_isr_h_ = nullptr;
  esp_err_t isr_err = esp_intr_alloc(ETS_PCNT_INTR_SOURCE,
                                     ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3,
                                     &Esp32C5Hal::onSync2wPcntIsr, this, &sync2w_pcnt_isr_h_);
  if (isr_err != ESP_OK) {
    storeSync2wActive(true);
    exitSync2w();
    return false;
  }
  pcnt_ll_enable_intr(&PCNT, PCNT_LL_UNIT_WATCH_EVENT(0), true);

  const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
  portENTER_CRITICAL(&sync2w_mux_);
  sync2w_codec_.reset(now_us);
  sync2w_last_progress_us_ = now_us;
  sync2w_last_seen_pcnt_ = 0;
  storeSync2wActive(true);
  // Pre-clear Mode 1 FSPIQ flip-flop to 0 once on entry, then arm Phase 1 UPLINK_TX (505 clocks)
  armSync2wTxIsr(sync2w_codec_.activeTxFrame(), kC5cSync2wFrameBytes,
                 kC5cSync2wUplinkClocks, true);
  portEXIT_CRITICAL(&sync2w_mux_);
  return true;
}

void Esp32C5Hal::exitSync2w() {
  if (!exchangeSync2wActive(false)) {
    return;
  }

  pcnt_ll_enable_intr(&PCNT, PCNT_LL_UNIT_WATCH_EVENT(0), false);
  pcnt_ll_stop_count(&PCNT, 0);
  if (sync2w_pcnt_isr_h_ != nullptr) {
    (void)esp_intr_free(sync2w_pcnt_isr_h_);
    sync2w_pcnt_isr_h_ = nullptr;
  }

  portENTER_CRITICAL(&sync2w_mux_);
  parkGpspi2VirtualCsIsr();
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPICLK_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, FSPID_IN_IDX, false);
  esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, PCNT_SIG_CH0_IN0_IDX, false);
  forceTxPinHiZIsr();
  portEXIT_CRITICAL(&sync2w_mux_);

  PERIPH_RCC_ATOMIC() {
    pcnt_ll_reset_register(0);
    pcnt_ll_enable_bus_clock(0, false);
    spi_ll_reset_register(SPI2_HOST);
    spi_ll_enable_clock(SPI2_HOST, false);
    spi_ll_enable_bus_clock(SPI2_HOST, false);
  }

  restoreUart1QuietHiz();
}

bool Esp32C5Hal::isSync2wActive() const {
  return loadSync2wActive();
}

bool Esp32C5Hal::pollSync2w(uint32_t now_ms) {
  (void)now_ms;
  if (!loadSync2wActive()) {
    return false;
  }
  bool need_exit = false;
  portENTER_CRITICAL(&sync2w_mux_);
  const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
  if (sync2w_codec_.isExitRequested() || sync2w_codec_.checkWatchdogExpired(now_us)) {
    need_exit = true;
  } else {
    const Sync2wPhase ph = sync2w_codec_.phase();
    const int cur_cnt = pcnt_ll_get_count(&PCNT, 0);
    if (ph == Sync2wPhase::UplinkTx && cur_cnt == 0) {
      sync2w_last_seen_pcnt_ = 0;
      sync2w_last_progress_us_ = now_us;
    } else if (cur_cnt != sync2w_last_seen_pcnt_) {
      sync2w_last_seen_pcnt_ = cur_cnt;
      sync2w_last_progress_us_ = now_us;
    } else if (now_us > sync2w_last_progress_us_ &&
               (now_us - sync2w_last_progress_us_) >=
                   (static_cast<uint64_t>(kC5cSync2wIntraFrameResyncMs) * 1000ULL)) {
      if (sync2w_codec_.onIntraFrameResyncIsr(now_us) == Sync2wPcntAction::ArmTx505) {
        armSync2wTxIsr(sync2w_codec_.activeTxFrame(), kC5cSync2wFrameBytes,
                       kC5cSync2wUplinkClocks, true);
      }
      sync2w_last_seen_pcnt_ = 0;
      sync2w_last_progress_us_ = now_us;
    }
  }
  portEXIT_CRITICAL(&sync2w_mux_);

  if (need_exit) {
    exitSync2w();
    return true;
  }
  return false;
}

void Esp32C5Hal::getFactoryMac(uint8_t out_mac[6]) const {
  memcpy(out_mac, factory_mac_, 6);
}

void Esp32C5Hal::getLegacyEui64Mac(uint8_t out_mac[6]) const {
  memcpy(out_mac, legacy_eui64_mac_, 6);
}

const char* Esp32C5Hal::resetReasonNote() const {
  switch (esp_reset_reason()) {
    case ESP_RST_PANIC:      return "reset: panic";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:        return "reset: watchdog";
    case ESP_RST_BROWNOUT:   return "reset: brownout";
    case ESP_RST_CPU_LOCKUP: return "reset: lockup";
    default:                 return nullptr;
  }
}

void Esp32C5Hal::applyLedState(bool on) {
#if C5C_QM_LOCK_LED_NONE
  (void)on;
  return;
#else
  if (led_cfg_.kind == LedKind::Gpio && led_cfg_.gpio >= 0) {
    pinMode(led_cfg_.gpio, OUTPUT);
    const bool level = led_cfg_.active_low ? !on : on;
    digitalWrite(led_cfg_.gpio, level ? HIGH : LOW);
  } else if (led_cfg_.kind == LedKind::Ws2812 && led_cfg_.gpio >= 0) {
#if defined(RGB_BUILTIN) || defined(SOC_RMT_SUPPORTED)
    rgbLedWrite(led_cfg_.gpio, on ? 0 : 0, on ? 24 : 0, on ? 24 : 0);
#endif
  }
#endif
}

size_t Esp32C5Hal::loadBlob(void* out_buf, size_t max_len) {
  if (!out_buf || max_len == 0) return 0;
  if (!prefs_.begin("c5c", true)) {
    return 0;
  }
  const size_t blob_len = prefs_.getBytesLength("cfg_v2");
  if (blob_len == 0 || blob_len > max_len) {
    prefs_.end();
    return 0;
  }
  const size_t read_len = prefs_.getBytes("cfg_v2", out_buf, blob_len);
  prefs_.end();
  return read_len;
}

bool Esp32C5Hal::saveBlob(const void* data, size_t len) {
  if (!data || len == 0) return false;
  if (!prefs_.begin("c5c", false)) {
    return false;
  }
  const size_t written = prefs_.putBytes("cfg_v2", data, len);
  prefs_.end();
  return written == len;
}

void Esp32C5Hal::clearBlob() {
  if (prefs_.begin("c5c", false)) {
    prefs_.remove("cfg_v2");
    // Also wipe legacy individual LED keys so a subsequent boot cannot resurrect them
    prefs_.remove("led_kind");
    prefs_.remove("led_gpio");
    prefs_.remove("led_alow");
    prefs_.end();
  }
}

bool Esp32C5Hal::loadLegacyLedConfig(LedConfig* out_cfg) {
#if C5C_QM_LOCK_LED_NONE
  (void)out_cfg;
  return false;
#else
  if (!out_cfg) return false;
  if (!prefs_.begin("c5c", true)) {
    return false;
  }
  if (!prefs_.isKey("led_kind")) {
    prefs_.end();
    return false;
  }
  const uint8_t kind = prefs_.getUChar("led_kind", static_cast<uint8_t>(LedKind::None));
  const int8_t gpio = static_cast<int8_t>(prefs_.getChar("led_gpio", -1));
  const bool alow = prefs_.getBool("led_alow", false);
  prefs_.end();

  if (kind > static_cast<uint8_t>(LedKind::Ws2812)) {
    return false;
  }
  out_cfg->kind = static_cast<LedKind>(kind);
  out_cfg->gpio = gpio;
  out_cfg->active_low = alow;
  return true;
#endif
}

bool Esp32C5Hal::saveLedConfig(const LedConfig& cfg) {
  if (!SettingsStore::isValidLedConfig(cfg)) {
    return false;
  }
  // Turn off previous LED and cancel any active #IDENT blink before rebinding pins
  applyLedState(false);
  led_ident_until_ms_ = 0U;
  led_cfg_ = cfg;
  applyLedState(false);
  return true;
}

void Esp32C5Hal::setLedIdent(uint16_t seconds) {
#if C5C_QM_LOCK_LED_NONE
  (void)seconds;
  led_ident_until_ms_ = 0U;
#else
  led_ident_until_ms_ = millis() + static_cast<uint32_t>(seconds) * 1000UL;
#endif
}

void Esp32C5Hal::pollLedIdent() {
  if (led_ident_until_ms_ == 0U) return;
  const uint32_t now = millis();
  if (static_cast<int32_t>(led_ident_until_ms_ - now) <= 0) {
    led_ident_until_ms_ = 0U;
    applyLedState(false);
    return;
  }
  applyLedState(((now / 250U) % 2U) == 0U);
}

void Esp32C5Hal::requestReboot() {
  Serial.flush();
  delay(30);
  esp_restart();
}

void Esp32C5Hal::requestBootloader() {
  // Verified against esp32c5/register/soc/lp_aon_reg.h:190-201:
  // LP_AON_FORCE_DOWNLOAD_BOOT [30:29] = 0b01 -> force download boot0 (uart/usb)
  Serial.flush();
  delay(30);
  REG_SET_FIELD(LP_AON_SYS_CFG_REG, LP_AON_FORCE_DOWNLOAD_BOOT, 1);
  esp_restart();
}

void Esp32C5Hal::factoryResetStorage() {
#if C5C_ENABLE_PROTO_QM
  qm_hub_.end();
  qm_hub_.clearStorage();
#endif
  if (prefs_.begin("c5c", false)) {
    prefs_.clear();
    prefs_.end();
  }
#if C5C_BRAND_SCOUT_CAP
  if (prefs_.begin("sc5", false)) {
    prefs_.clear();
    prefs_.end();
  }
#endif
  // Clear stored PHY RF calibration too so factory reset forces a fresh full RF calibration
  (void)erasePhyCalData();
  // Turn off currently-configured LED before restoring board-default LED pins
  applyLedState(false);
  led_cfg_.kind = static_cast<LedKind>(C5C_LED_KIND);
  led_cfg_.gpio = C5C_LED_PIN;
  led_cfg_.active_low = (C5C_LED_ACTIVE_LOW != 0);
  led_ident_until_ms_ = 0U;
  applyLedState(false);
}

void Esp32C5Hal::pollBootButtonReset() {
  if (led_cfg_.kind != LedKind::None && led_cfg_.gpio == C5C_BOOT_BTN_PIN) {
    return;
  }
  const uint32_t now = millis();
  if (!boot_guard_passed_) {
    if (now < 2000UL) return;
    boot_guard_passed_ = true;
  }

  const bool pressed = (digitalRead(C5C_BOOT_BTN_PIN) == LOW);
  if (boot_stuck_locked_) {
    if (!pressed) {
      if (!boot_high_seen_) {
        boot_high_seen_ = true;
        boot_high_start_ms_ = now;
      } else if ((now - boot_high_start_ms_) >= 50UL) {
        boot_stuck_locked_ = false;
        boot_high_seen_ = false;
      }
    } else {
      boot_high_seen_ = false;
    }
    return;
  }

  if (boot_wait_release_) {
    if (!pressed) {
      char msg[96];
      const int n = snprintf(msg, sizeof(msg),
                             C5C_IDENT_PREFIX "|boot_btn_reset|pin=GPIO%d|restarting=1\n",
                             static_cast<int>(C5C_BOOT_BTN_PIN));
      if (n > 0) {
        const size_t wlen = (static_cast<size_t>(n) < sizeof(msg)) ? static_cast<size_t>(n) : (sizeof(msg) - 1U);
        writeLinePort(kPortUsb, msg, wlen);
      }
      requestReboot();
    } else if ((now - boot_wait_rel_start_ms_) >= 15000UL) {
      boot_wait_release_ = false;
      boot_stuck_locked_ = true;
      char msg[112];
      const int n = snprintf(msg, sizeof(msg),
                             C5C_IDENT_PREFIX "|boot_btn_reset|pin=GPIO%d|stuck_low_skip_restart=1\n",
                             static_cast<int>(C5C_BOOT_BTN_PIN));
      if (n > 0) {
        const size_t wlen = (static_cast<size_t>(n) < sizeof(msg)) ? static_cast<size_t>(n) : (sizeof(msg) - 1U);
        writeLinePort(kPortUsb, msg, wlen);
      }
    }
    return;
  }

  if (pressed) {
    if (!boot_active_) {
      boot_active_ = true;
      boot_confirmed_ = false;
      boot_low_start_ms_ = now;
    } else if (!boot_confirmed_ && (now - boot_low_start_ms_) >= 50UL) {
      boot_confirmed_ = true;
    } else if (boot_confirmed_ && (now - boot_low_start_ms_) >= 5000UL) {
      factoryResetStorage();
      char msg[128];
      const int n = snprintf(msg, sizeof(msg),
                             C5C_IDENT_PREFIX "|boot_btn_reset|pin=GPIO%d|status=factory_defaults_restored|wait_release=1\n",
                             static_cast<int>(C5C_BOOT_BTN_PIN));
      if (n > 0) {
        const size_t wlen = (static_cast<size_t>(n) < sizeof(msg)) ? static_cast<size_t>(n) : (sizeof(msg) - 1U);
        writeLinePort(kPortUsb, msg, wlen);
      }
      boot_active_ = false;
      boot_confirmed_ = false;
      boot_wait_release_ = true;
      boot_wait_rel_start_ms_ = now;
    }
  } else {
    boot_active_ = false;
    boot_confirmed_ = false;
  }
}

}  // namespace c5c

#endif  // ARDUINO
