#ifdef ARDUINO

#include "qm_hub_hal.h"

#if C5C_ENABLE_PROTO_QM

#include <Arduino.h>
#include <esp_random.h>
#include <mbedtls/ecdh.h>
#include <mbedtls/ecp.h>
#include <mbedtls/md.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/sha256.h>
#include <nvs.h>
#include <new>
#include <string.h>

#include "esp32c5_hal.h"

namespace c5c {
namespace {

constexpr size_t kRxSlots = 6U;
constexpr size_t kSavedBytes = 1024U;
constexpr uint8_t kBroadcast[6] = {255, 255, 255, 255, 255, 255};
constexpr char kStorage[] = "c5c_qm_hub";
std::atomic<Esp32QmHubHal*> g_hub(nullptr);
std::atomic<uint32_t> g_callbacks(0U);

bool unicast(const uint8_t mac[6]) {
  if (!mac || (mac[0] & 1U)) return false;
  uint8_t any = 0;
  for (size_t i = 0; i < 6U; ++i) any |= mac[i];
  return any != 0U;
}

bool keyPresent(const uint8_t key[16]) {
  if (!key) return false;
  uint8_t any = 0;
  for (size_t i = 0; i < 16U; ++i) any |= key[i];
  return any != 0U;
}

int hardwareRandom(void*, unsigned char* out, size_t length) {
  esp_fill_random(out, length);
  return 0;
}

bool hmac(const uint8_t* key, size_t key_length, const uint8_t* input,
          size_t length, uint8_t output[32]) {
  const mbedtls_md_info_t* md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  return md && mbedtls_md_hmac(md, key, key_length, input, length, output) == 0;
}

}  // namespace

Esp32QmHubHal::Esp32QmHubHal(Esp32C5Hal& radio)
    : radio_(radio), queue_(nullptr), peers_mux_(portMUX_INITIALIZER_UNLOCKED),
      channel_(0), owned_(false), saved_radio_(false), previous_mode_(WIFI_BAND_MODE_AUTO),
      previous_band_(WIFI_BAND_2G), previous_ps_(WIFI_PS_NONE), previous_channel_(1),
      previous_secondary_(WIFI_SECOND_CHAN_NONE), active_(false), sending_(false), dropped_(0),
      rx_staging_(false), rx_stage_(nullptr) {
  memset(peers_, 0, sizeof(peers_));
  memset(peer_used_, 0, sizeof(peer_used_));
  memset(local_mac_, 0, sizeof(local_mac_));
}

Esp32QmHubHal::~Esp32QmHubHal() { end(); }

size_t Esp32QmHubHal::peerCapacity() const {
#ifdef CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM
  const size_t capacity = CONFIG_ESP_WIFI_ESPNOW_MAX_ENCRYPT_NUM;
#else
  const size_t capacity = ESP_NOW_MAX_ENCRYPT_PEER_NUM;
#endif
  return capacity < kQmHubPeers ? capacity : kQmHubPeers;
}

bool Esp32QmHubHal::begin(uint8_t channel, const uint8_t key[16]) {
  if (owned_ || saved_radio_ || queue_ || rx_stage_ || g_hub.load(std::memory_order_acquire) ||
      channel < 1U || channel > 11U || !keyPresent(key) || peerCapacity() == 0U) return false;
  // The main-loop owner must already hold the foreground radio lease. Only
  // Esp32C5Hal's known background instance may be released for this handoff.
  if (!radio_.prepareQmHubRadio()) return false;
  if (esp_wifi_get_band_mode(&previous_mode_) != ESP_OK ||
      esp_wifi_get_band(&previous_band_) != ESP_OK ||
      esp_wifi_get_channel(&previous_channel_, &previous_secondary_) != ESP_OK ||
      esp_wifi_get_ps(&previous_ps_) != ESP_OK) return false;
  saved_radio_ = true;
  queue_ = xQueueCreate(kRxSlots, sizeof(QmHubRx));
  rx_stage_ = new (std::nothrow) QmHubRx{};
  if (!queue_ || !rx_stage_) {
    if (queue_) { vQueueDelete(queue_); queue_ = nullptr; }
    if (rx_stage_) { delete rx_stage_; rx_stage_ = nullptr; }
    restoreRadio();
    return false;
  }
  if (esp_wifi_set_band_mode(WIFI_BAND_MODE_2G_ONLY) != ESP_OK ||
      esp_wifi_set_band(WIFI_BAND_2G) != ESP_OK ||
      esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK ||
      esp_wifi_get_mac(WIFI_IF_STA, local_mac_) != ESP_OK ||
      esp_now_init() != ESP_OK) {
    vQueueDelete(queue_); queue_ = nullptr;
    delete rx_stage_; rx_stage_ = nullptr;
    restoreRadio();
    return false;
  }
  owned_ = true;
  channel_ = channel;
  uint8_t pmk[32] = {};
  const uint8_t label[] = {'q', 'm', '-', 'p', 'm', 'k'};
  const bool derived = hmac(key, 16U, label, sizeof(label), pmk);
  const bool configured = derived && esp_now_set_pmk(pmk) == ESP_OK;
  mbedtls_platform_zeroize(pmk, sizeof(pmk));
  esp_now_peer_info_t broadcast{};
  memcpy(broadcast.peer_addr, kBroadcast, sizeof(kBroadcast));
  broadcast.channel = channel;
  broadcast.ifidx = WIFI_IF_STA;
  broadcast.encrypt = false;
  if (!configured || esp_now_add_peer(&broadcast) != ESP_OK ||
      esp_now_register_recv_cb(&Esp32QmHubHal::onReceive) != ESP_OK ||
      esp_now_register_send_cb(&Esp32QmHubHal::onSent) != ESP_OK) {
    end(); return false;
  }
  dropped_.store(0U, std::memory_order_relaxed);
  sending_.store(false, std::memory_order_release);
  rx_staging_.store(false, std::memory_order_release);
  active_.store(true, std::memory_order_release);
  g_hub.store(this, std::memory_order_release);
  return true;
}

void Esp32QmHubHal::restoreRadio() {
  if (!saved_radio_) return;
  wifi_band_mode_t effective_mode = previous_mode_;
  if (esp_wifi_set_band_mode(previous_mode_) != ESP_OK) {
    if (esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO) == ESP_OK) {
      effective_mode = WIFI_BAND_MODE_AUTO;
    }
  }
  if (effective_mode == WIFI_BAND_MODE_AUTO) {
    (void)esp_wifi_set_band(previous_band_);
  }
  if (previous_channel_ != 0U) {
    if (esp_wifi_set_channel(previous_channel_, previous_secondary_) != ESP_OK) {
      if (effective_mode == WIFI_BAND_MODE_AUTO) {
        (void)esp_wifi_set_band(previous_channel_ > 14U ? WIFI_BAND_5G : WIFI_BAND_2G);
      }
      if (esp_wifi_set_channel(previous_channel_, previous_secondary_) != ESP_OK) {
        if (effective_mode == WIFI_BAND_MODE_AUTO) {
          (void)esp_wifi_set_band(WIFI_BAND_2G);
        }
        (void)esp_wifi_set_channel(1U, WIFI_SECOND_CHAN_NONE);
      }
    }
  }
  if (esp_wifi_set_ps(previous_ps_) != ESP_OK) {
    (void)esp_wifi_set_ps(WIFI_PS_NONE);
  }
  saved_radio_ = false;
}

void Esp32QmHubHal::end() {
  active_.store(false, std::memory_order_release);
  Esp32QmHubHal* expected = this;
  (void)g_hub.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel);
  if (owned_) {
    (void)esp_now_unregister_recv_cb();
    (void)esp_now_unregister_send_cb();
    const uint32_t start = millis();
    while (g_callbacks.load(std::memory_order_acquire) != 0U && millis() - start < 200U) delay(1);
    // Keep ownership and storage if a callback has not drained. A subsequent
    // begin must fail rather than free data beneath the Wi-Fi task.
    if (g_callbacks.load(std::memory_order_acquire) != 0U) return;
    const esp_err_t error = esp_now_deinit();
    if (error != ESP_OK && error != ESP_ERR_ESPNOW_NOT_INIT) return;
    owned_ = false;
  }
  if (queue_) { vQueueDelete(queue_); queue_ = nullptr; }
  if (rx_stage_) { delete rx_stage_; rx_stage_ = nullptr; }
  portENTER_CRITICAL(&peers_mux_);
  memset(peer_used_, 0, sizeof(peer_used_));
  memset(peers_, 0, sizeof(peers_));
  portEXIT_CRITICAL(&peers_mux_);
  sending_.store(false, std::memory_order_release);
  channel_ = 0;
  restoreRadio();
}

bool Esp32QmHubHal::hasPeer(const uint8_t mac[6]) const {
  bool found = false;
  portENTER_CRITICAL(&peers_mux_);
  for (size_t i = 0; i < kQmHubPeers; ++i)
    if (peer_used_[i] && memcmp(peers_[i], mac, 6U) == 0) { found = true; break; }
  portEXIT_CRITICAL(&peers_mux_);
  return found;
}

bool Esp32QmHubHal::addPeer(const uint8_t mac[6], const uint8_t key[16]) {
  if (!active_.load(std::memory_order_acquire) || !unicast(mac) || !keyPresent(key) ||
      memcmp(mac, local_mac_, 6U) == 0) return false;
  size_t slot = kQmHubPeers, used = 0U;
  bool existing = false;
  for (size_t i = 0; i < kQmHubPeers; ++i) {
    if (peer_used_[i]) {
      ++used;
      if (memcmp(peers_[i], mac, 6U) == 0) { slot = i; existing = true; }
    } else if (slot == kQmHubPeers) slot = i;
  }
  if (slot == kQmHubPeers || (!existing && used >= peerCapacity())) return false;
  uint8_t input[12] = {'q', 'm', '-', 'l', 'm', 'k'}, digest[32] = {};
  memcpy(input + 6U, mac, 6U);
  if (!hmac(key, 16U, input, sizeof(input), digest)) {
    mbedtls_platform_zeroize(digest, sizeof(digest));
    return false;
  }
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, mac, 6U);
  memcpy(peer.lmk, digest, 16U);
  peer.channel = channel_;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = true;
  const bool ok = (existing ? esp_now_mod_peer(&peer) : esp_now_add_peer(&peer)) == ESP_OK;
  mbedtls_platform_zeroize(digest, sizeof(digest));
  mbedtls_platform_zeroize(peer.lmk, sizeof(peer.lmk));
  if (ok) {
    portENTER_CRITICAL(&peers_mux_);
    memcpy(peers_[slot], mac, 6U);
    peer_used_[slot] = true;
    portEXIT_CRITICAL(&peers_mux_);
  }
  return ok;
}

void Esp32QmHubHal::removePeer(const uint8_t mac[6]) {
  if (!mac || !owned_) return;
  portENTER_CRITICAL(&peers_mux_);
  for (size_t i = 0; i < kQmHubPeers; ++i) {
    if (peer_used_[i] && memcmp(peers_[i], mac, 6U) == 0) {
      peer_used_[i] = false;
      memset(peers_[i], 0, 6U);
    }
  }
  portEXIT_CRITICAL(&peers_mux_);
  (void)esp_now_del_peer(mac);
}

bool Esp32QmHubHal::send(const uint8_t mac[6], const uint8_t* data, size_t length, bool encrypted) {
  if (!active_.load(std::memory_order_acquire) || !mac || !data || length == 0U ||
      length > kQmHubPacketBytes || (encrypted ? !hasPeer(mac) : memcmp(mac, kBroadcast, 6U) != 0)) return false;
  bool expected = false;
  if (!sending_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) return false;
  if (esp_now_send(mac, data, length) == ESP_OK) return true;
  sending_.store(false, std::memory_order_release);
  return false;
}

void Esp32QmHubHal::onSent(const esp_now_send_info_t*, esp_now_send_status_t) {
  g_callbacks.fetch_add(1U, std::memory_order_acq_rel);
  Esp32QmHubHal* hub = g_hub.load(std::memory_order_acquire);
  if (hub) hub->sending_.store(false, std::memory_order_release);
  g_callbacks.fetch_sub(1U, std::memory_order_acq_rel);
}

void Esp32QmHubHal::onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int length) {
  g_callbacks.fetch_add(1U, std::memory_order_acq_rel);
  Esp32QmHubHal* hub = g_hub.load(std::memory_order_acquire);
  if (hub && info && data && length > 0) hub->accept(*info, data, static_cast<size_t>(length));
  g_callbacks.fetch_sub(1U, std::memory_order_acq_rel);
}

void Esp32QmHubHal::accept(const esp_now_recv_info_t& info, const uint8_t* data, size_t length) {
  if (!active_.load(std::memory_order_acquire) || !queue_ || !rx_stage_ || !info.src_addr || !info.des_addr || !info.rx_ctrl ||
      !unicast(info.src_addr) || length < 3U || length > kQmHubPacketBytes ||
      data[0] != 'Q' || data[1] != 1U || memcmp(info.src_addr, local_mac_, 6U) == 0) return;
  const bool join = data[2] == 1U && length == 84U && memcmp(info.des_addr, kBroadcast, 6U) == 0;
  // IDF exposes no per-frame authentication bit. Its configured encrypted peer
  // policy supplies link protection; never invent such metadata in QmHubRx.
  const bool admitted = data[2] == 4U && hasPeer(info.src_addr) && memcmp(info.des_addr, local_mac_, 6U) == 0;
  if (!join && !admitted) return;
  bool expected = false;
  if (!rx_staging_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    dropped_.fetch_add(1U, std::memory_order_relaxed);
    return;
  }
  memcpy(rx_stage_->source, info.src_addr, 6U);
  rx_stage_->rssi = info.rx_ctrl->rssi;
  rx_stage_->received_ms = millis();
  rx_stage_->length = length;
  memcpy(rx_stage_->data, data, length);
  if (length < sizeof(rx_stage_->data)) {
    memset(rx_stage_->data + length, 0, sizeof(rx_stage_->data) - length);
  }
  if (xQueueSend(queue_, rx_stage_, 0) != pdTRUE) {
    dropped_.fetch_add(1U, std::memory_order_relaxed);
  }
  rx_staging_.store(false, std::memory_order_release);
}

bool Esp32QmHubHal::receive(QmHubRx& out) {
  if (!active_.load(std::memory_order_acquire) || !queue_) return false;
  while (xQueueReceive(queue_, &out, 0) == pdTRUE) {
    // Forget can occur after a callback enqueues a frame but before this drain.
    if (out.data[2] == 1U || hasPeer(out.source)) return true;
  }
  return false;
}

size_t Esp32QmHubHal::load(void* out, size_t capacity) {
  if (!out || capacity == 0U || capacity > kSavedBytes) return SIZE_MAX;
  nvs_handle_t handle;
  const esp_err_t opened = nvs_open(kStorage, NVS_READONLY, &handle);
  if (opened == ESP_ERR_NVS_NOT_FOUND) return 0U;
  if (opened != ESP_OK) return SIZE_MAX;
  size_t length = 0U;
  const esp_err_t measured = nvs_get_blob(handle, "hub", nullptr, &length);
  if (measured == ESP_ERR_NVS_NOT_FOUND) { nvs_close(handle); return 0U; }
  const bool size_ok = measured == ESP_OK && length > 0U && length <= capacity && length <= kSavedBytes;
  const bool ok = size_ok && nvs_get_blob(handle, "hub", out, &length) == ESP_OK;
  nvs_close(handle);
  return ok ? length : SIZE_MAX;
}

bool Esp32QmHubHal::save(const void* data, size_t length) {
  if (!data || length == 0U || length > kSavedBytes) return false;
  nvs_handle_t handle;
  if (nvs_open(kStorage, NVS_READWRITE, &handle) != ESP_OK) return false;
  const bool ok = nvs_set_blob(handle, "hub", data, length) == ESP_OK && nvs_commit(handle) == ESP_OK;
  nvs_close(handle);
  return ok;
}

void Esp32QmHubHal::clearStorage() {
  nvs_handle_t handle;
  if (nvs_open(kStorage, NVS_READWRITE, &handle) != ESP_OK) return;
  if (nvs_erase_all(handle) == ESP_OK) (void)nvs_commit(handle);
  nvs_close(handle);
}

bool Esp32QmHubHal::randomBytes(uint8_t* out, size_t length) {
  if (!out || length == 0U || length > 256U || !active_.load(std::memory_order_acquire)) return false;
  esp_fill_random(out, length);
  return true;
}

bool Esp32QmHubHal::makeAdmission(const uint8_t node[6], const uint8_t public_key[65],
                                 const uint8_t key[16], uint8_t hub_public[65],
                                 uint8_t wrapped[16], uint8_t check[8]) {
  if (!active_.load(std::memory_order_acquire) || !unicast(node) || !public_key ||
      public_key[0] != 4U || !keyPresent(key) || !hub_public || !wrapped || !check) return false;
  mbedtls_ecp_group group;
  mbedtls_ecp_point remote, local;
  mbedtls_mpi private_key, secret;
  mbedtls_ecp_group_init(&group);
  mbedtls_ecp_point_init(&remote);
  mbedtls_ecp_point_init(&local);
  mbedtls_mpi_init(&private_key);
  mbedtls_mpi_init(&secret);
  uint8_t material[51] = {'q', 'm', '-', 'j', 'o', 'i', 'n'};
  uint8_t kek[32] = {}, tag[32] = {};
  size_t written = 0U;
  bool ok = mbedtls_ecp_group_load(&group, MBEDTLS_ECP_DP_SECP256R1) == 0 &&
      mbedtls_ecp_point_read_binary(&group, &remote, public_key, 65U) == 0 &&
      mbedtls_ecp_check_pubkey(&group, &remote) == 0 &&
      mbedtls_ecp_gen_keypair(&group, &private_key, &local, hardwareRandom, nullptr) == 0 &&
      mbedtls_ecdh_compute_shared(&group, &secret, &remote, &private_key, hardwareRandom, nullptr) == 0 &&
      mbedtls_mpi_write_binary(&secret, material + 7U, 32U) == 0 &&
      mbedtls_ecp_point_write_binary(&group, &local, MBEDTLS_ECP_PF_UNCOMPRESSED,
                                     &written, hub_public, 65U) == 0 && written == 65U;
  if (ok) {
    memcpy(material + 39U, node, 6U);
    memcpy(material + 45U, local_mac_, 6U);
    ok = mbedtls_sha256(material, sizeof(material), kek, 0) == 0 &&
         hmac(kek + 16U, 16U, key, 16U, tag);
  }
  if (ok) {
    for (size_t i = 0U; i < 16U; ++i) wrapped[i] = key[i] ^ kek[i];
    memcpy(check, tag, 8U);
  } else {
    mbedtls_platform_zeroize(hub_public, 65U);
    mbedtls_platform_zeroize(wrapped, 16U);
    mbedtls_platform_zeroize(check, 8U);
  }
  mbedtls_platform_zeroize(material, sizeof(material));
  mbedtls_platform_zeroize(kek, sizeof(kek));
  mbedtls_platform_zeroize(tag, sizeof(tag));
  mbedtls_mpi_free(&secret);
  mbedtls_mpi_free(&private_key);
  mbedtls_ecp_point_free(&local);
  mbedtls_ecp_point_free(&remote);
  mbedtls_ecp_group_free(&group);
  return ok;
}

}  // namespace c5c

#endif  // C5C_ENABLE_PROTO_QM
#endif  // ARDUINO
