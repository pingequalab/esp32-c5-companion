#pragma once

#ifdef ARDUINO

#include "../core/c5c_board_config.h"
#if C5C_ENABLE_PROTO_QM

#include <atomic>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/queue.h>

#include "../core/qm_hub.h"

namespace c5c {

class Esp32C5Hal;

// Platform support for the native Quartermaster protocol. All GPIO and serial
// ownership remains with Esp32C5Hal; this class only owns its ESP-NOW instance.
class Esp32QmHubHal final : public IQmHubHal {
 public:
  explicit Esp32QmHubHal(Esp32C5Hal& radio);
  ~Esp32QmHubHal() override;
  bool begin(uint8_t channel, const uint8_t cluster_key[16]) override;
  void end() override;
  bool cleanupComplete() const override {
    return !owned_ && queue_ == nullptr && rx_stage_ == nullptr && !saved_radio_;
  }
  bool isActive() const override { return active_.load(std::memory_order_acquire) && owned_; }
  size_t peerCapacity() const override;
  bool addPeer(const uint8_t mac[6], const uint8_t cluster_key[16]) override;
  void removePeer(const uint8_t mac[6]) override;
  bool send(const uint8_t mac[6], const uint8_t* data, size_t length, bool encrypted) override;
  bool receive(QmHubRx& out) override;
  uint32_t rxDropped() const override { return dropped_.load(std::memory_order_relaxed); }
  size_t load(void* out, size_t capacity) override;
  bool save(const void* data, size_t length) override;
  bool randomBytes(uint8_t* out, size_t length) override;
  bool makeAdmission(const uint8_t node[6], const uint8_t public_key[65],
                     const uint8_t cluster_key[16], uint8_t hub_public[65],
                     uint8_t wrapped_key[16], uint8_t check[8]) override;

  bool ownsRadio() const { return owned_ || saved_radio_; }
  void clearStorage();

 private:
  static void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int length);
  static void onSent(const esp_now_send_info_t* info, esp_now_send_status_t status);
  void accept(const esp_now_recv_info_t& info, const uint8_t* data, size_t length);
  bool hasPeer(const uint8_t mac[6]) const;
  void restoreRadio();

  Esp32C5Hal& radio_;
  QueueHandle_t queue_;
  mutable portMUX_TYPE peers_mux_;
  uint8_t peers_[kQmHubPeers][6];
  bool peer_used_[kQmHubPeers];
  uint8_t local_mac_[6];
  uint8_t channel_;
  bool owned_;
  bool saved_radio_;
  wifi_band_mode_t previous_mode_;
  wifi_band_t previous_band_;
  wifi_ps_type_t previous_ps_;
  uint8_t previous_channel_;
  wifi_second_chan_t previous_secondary_;
  std::atomic<bool> active_;
  std::atomic<bool> sending_;
  std::atomic<uint32_t> dropped_;
  std::atomic<bool> rx_staging_;
  QmHubRx* rx_stage_;
};

}  // namespace c5c

#endif  // C5C_ENABLE_PROTO_QM
#endif  // ARDUINO
