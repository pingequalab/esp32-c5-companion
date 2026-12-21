#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_types.h"

namespace c5c {

class IQmHubHal;

enum class LedKind : uint8_t {
  None = 0,
  Gpio = 1,
  Ws2812 = 2,
};

struct LedConfig {
  LedKind kind;
  int8_t  gpio;
  bool    active_low;
};

struct ScanRequest {
  ChannelBitmap bitmap;
  bool          passive;
  uint16_t      active_min_ms;
  uint16_t      active_max_ms;
  uint16_t      passive_ms;
  bool          show_hidden;
};

enum class AsyncScanPoll : uint8_t {
  Idle = 0,
  Pending = 1,
  Completed = 2,
  Failed = 3,
};

using PromiscuousCallback = void (*)(const PromiscuousFrame& frame, void* ctx);

class IRadioHal {
 public:
  virtual ~IRadioHal() = default;

  // Optional native Quartermaster hub support. A null pointer means that this
  // platform has no viable hub implementation and must not advertise it.
  virtual IQmHubHal* qmHubHal() { return nullptr; }

  virtual bool applyCountry(const CountryRule& rule) = 0;

  // Execute a single scan pass (either active-only or passive-only).
  // Returns number of APs filled into out_buf (<= max_count), or <0 on radio error.
  virtual int scanBitmap(const ScanRequest& req,
                         RawApObservation* out_buf,
                         size_t max_count) = 0;

  // Background Evil ESP-NOW AP broadcast on Ch1 (124B packed struct)
  virtual bool espNowSendAp(const uint8_t peer_mac[6],
                            uint8_t home_ch,
                            const EvilStructMessage& msg) = 0;

  virtual void setPromiscuous(bool enable, uint8_t channel) = 0;

  // Observer hook for real 802.11 management-frame promiscuous callbacks (invoked on main loop)
  virtual void setPromiscuousCallback(PromiscuousCallback cb, void* ctx) {
    (void)cb;
    (void)ctx;
  }

  // Drain up to max_frames queued promiscuous management frames on the main loop
  // and deliver each to the registered PromiscuousCallback.
  virtual size_t drainPromiscuousFrames(size_t max_frames = kC5cPromiscDrainBurst) {
    (void)max_frames;
    return 0U;
  }

  // Cumulative frames dropped by the lock-free SPSC ring when full.
  virtual uint32_t promiscuousDroppedCount() const { return 0U; }

  // Current occupancy of the lock-free promiscuous SPSC ring (0..32) for QoS backpressure.
  virtual size_t promiscuousQueueUsed() const { return 0U; }

  // Optional toggle for capturing unencrypted 802.11 Data EAPOL (EtherType 0x888E) alongside MGMT.
  // Default no-op preserves compatibility with management-only mocks/HALs.
  virtual void setPromiscuousDataEapol(bool enable) { (void)enable; }

  // Controlled raw IEEE 802.11 frame transmit on a verified non-DFS channel (esp_wifi_80211_tx).
  // HAL implementation MUST enforce non-DFS safety lock & en_sys_seq=true.
  virtual bool transmitRaw80211(uint8_t channel,
                                const uint8_t* frame,
                                size_t len,
                                bool en_sys_seq) {
    (void)channel;
    (void)frame;
    (void)len;
    (void)en_sys_seq;
    return false;
  }

  // Hardware RNG 32-bit value (used for C5+ v2.0 challenge-response TX arming nonce).
  virtual uint32_t randomU32() { return 0xA5A55A5AUL; }

  // Non-blocking async scan primitives (supportedScanMode() == RadioScanMode::Async).
  // Default no-ops preserve compatibility with Sync-only host mocks.
  virtual RadioScanMode supportedScanMode() const { return RadioScanMode::Sync; }
  virtual bool startScanAsync(const ScanRequest& req) {
    (void)req;
    return false;
  }
  virtual AsyncScanPoll pollScanAsync() { return AsyncScanPoll::Idle; }
  virtual int collectScanAsync(RawApObservation* out_buf, size_t max_count) {
    (void)out_buf;
    (void)max_count;
    return -1;
  }
  virtual void abortScanAsync() {}

  // Radio-Off idle standby control (esp_wifi_stop / esp_wifi_start while keeping USB-CDC alive).
  // Default no-op preserves compatibility with minimal host mocks.
  virtual bool setRadioEnabled(bool enable) {
    (void)enable;
    return true;
  }
  virtual bool isRadioEnabled() const { return true; }

  // Erase only the ESP-IDF "phy" NVS calibration namespace (preserves user "c5c" settings).
  // Used as a one-shot boot self-heal when initial dual-band scan returns 0 APs.
  virtual bool erasePhyCalData() { return false; }

  // On-demand minimal passive NimBLE GAP Observer (0 RAM tax when inactive).
  // Default no-ops preserve compatibility with Wi-Fi-only host mocks/boards.
  virtual bool supportsBleObserver() const { return false; }
  virtual bool startBleObserver() { return false; }
  virtual void stopBleObserver() {}
  virtual bool isBleObserverActive() const { return false; }
  virtual bool startBleScanWindow(uint16_t duration_ms) {
    (void)duration_ms;
    return false;
  }
  virtual bool isBleScanWindowPending() const { return false; }
  virtual void cancelBleScanWindow() {}
  virtual size_t drainBleObservations(RawBleObservation* out_buf, size_t max_count) {
    (void)out_buf;
    (void)max_count;
    return 0U;
  }
};

class ITransportHal {
 public:
  virtual ~ITransportHal() = default;

  // Non-blocking write with backpressure guard.
  // Returns true if the complete line was queued/written, false if dropped due to backpressure.
  virtual bool writeLine(Origin target, const char* data, size_t len) = 0;

  // Generalized port-indexed output (defaults to Origin bridge for backward compatibility)
  virtual bool writeLinePort(PortId port, const char* data, size_t len) {
    return writeLine(portToOrigin(port), data, len);
  }

  // Reserved raw binary stream write hook (used only after protocol enters RawStream mode)
  virtual bool writeRawBytes(PortId port, const uint8_t* data, size_t len) {
    return writeLinePort(port, reinterpret_cast<const char*>(data), len);
  }

  // UART1 TX Hi-Z control (QUIET_HIZ)
  virtual void uartTxAttach() = 0;
  virtual void uartTxDetach() = 0;
  virtual bool isUartTxAttached() const = 0;
  virtual void uartTxFlush() = 0;

  // Reserved UART baud-rate negotiation hook (ASCII handshake upgrade, idle fallback to 115200).
  // USB-CDC (kPortUsb) ignores baud changes and returns true; unsupported ports return false.
  virtual bool setPortBaudRate(PortId port, uint32_t baud_rate) {
    (void)port;
    (void)baud_rate;
    return false;
  }
  virtual uint32_t portBaudRate(PortId port) const {
    return (port == kPortUart1) ? kC5cUartDefaultBaud : 0U;
  }

  // USB-CDC host port open state (HWCDC::isConnected() / DTR).
  // Defaults to true so legacy host unit tests stay unaffected unless explicitly simulating disconnect.
  virtual bool isUsbHostConnected() const { return true; }

  // Protocol-agnostic SYNC-2W v1 two-wire synchronous transport hooks (kPortUart1 only).
  // Defaults preserve legacy host mocks and boards without SYNC-2W hardware backing.
  virtual bool canEnterSync2w() const { return false; }
  virtual bool enterSync2w() { return false; }
  virtual void exitSync2w() {}
  virtual bool isSync2wActive() const { return false; }
  // Polls SYNC-2W hardware exit pulse flag, 30s frame heartbeat watchdog, and idle TX priming.
  // Returns true if SYNC-2W just exited back to 115200 UART1 + QUIET_HIZ.
  virtual bool pollSync2w(uint32_t now_ms) {
    (void)now_ms;
    return false;
  }
};

class ISettingsHal {
 public:
  virtual ~ISettingsHal() = default;

  // Load/save/clear opaque settings blob (e.g., NVS "c5c"/"cfg_v2").
  // loadBlob returns exact byte count read (0 if absent or size mismatch).
  virtual size_t loadBlob(void* out_buf, size_t max_len) = 0;
  virtual bool saveBlob(const void* data, size_t len) = 0;
  virtual void clearBlob() = 0;

  // Optional one-way migration hook from legacy individual LED NVS keys
  virtual bool loadLegacyLedConfig(LedConfig* out_cfg) {
    (void)out_cfg;
    return false;
  }
};

class ISystemHal {
 public:
  virtual ~ISystemHal() = default;

  virtual uint32_t millisNow() const = 0;
  virtual uint32_t freeHeapBytes() const = 0;
  // Largest contiguous allocatable 8-bit heap block (defaults to freeHeapBytes() for simple mocks).
  virtual uint32_t largestFreeBlockBytes() const { return freeHeapBytes(); }
  virtual void getFactoryMac(uint8_t out_mac[6]) const = 0;
  // Optional 6-byte prefix of legacy 8-byte EUI-64 default eFuse MAC (ESP32-C5/C6 IEEE 802.15.4).
  // Defaults to copying getFactoryMac() so platforms/mocks without EUI-64 divergence emit no @I.
  virtual void getLegacyEui64Mac(uint8_t out_mac[6]) const {
    getFactoryMac(out_mac);
  }
  virtual const char* chipRevisionStr() const = 0;
  virtual const char* resetReasonNote() const = 0;  // nullptr if normal reset

  virtual bool saveLedConfig(const LedConfig& cfg) = 0;
  virtual void setLedIdent(uint16_t seconds) = 0;
  virtual void requestReboot() = 0;
  virtual void requestBootloader() = 0;
  virtual void factoryResetStorage() = 0;
};

}  // namespace c5c
