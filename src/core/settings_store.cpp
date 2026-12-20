#include "settings_store.h"

#include <string.h>

namespace c5c {

SettingsStore::SettingsStore(ISettingsHal* hal)
    : hal_(hal), dirty_(false), migrated_legacy_(false) {
  fillDefaults(data_);
}

uint32_t SettingsStore::computeCrc32Bytes(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    for (int b = 0; b < 8; ++b) {
      const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1UL)));
      crc = (crc >> 1) ^ (0xEDB88320UL & mask);
    }
  }
  return ~crc;
}

uint32_t SettingsStore::computeCrc32(const C5cSettings& s) {
  return computeCrc32Bytes(reinterpret_cast<const uint8_t*>(&s),
                           offsetof(C5cSettings, crc32));
}

LedConfig SettingsStore::extractLedConfig(const C5cSettings& s) {
  LedConfig cfg;
  cfg.kind = static_cast<LedKind>(s.led_kind);
  cfg.gpio = s.led_gpio;
  cfg.active_low = (s.led_active_low != 0U);
  return cfg;
}

void SettingsStore::setLedConfig(C5cSettings& s, const LedConfig& cfg) {
  s.led_kind = static_cast<uint8_t>(cfg.kind);
  s.led_gpio = cfg.gpio;
  s.led_active_low = cfg.active_low ? 1U : 0U;
}

bool SettingsStore::isValidLedConfig(const LedConfig& cfg) {
  if (static_cast<uint8_t>(cfg.kind) > static_cast<uint8_t>(LedKind::Ws2812)) {
    return false;
  }
  if (cfg.kind == LedKind::None) {
    return cfg.gpio == -1;
  }
#if C5C_QM_LOCK_LED_NONE
  // Hardware-locked no-LED cap boards forbid persisting or loading any GPIO/WS2812 LED
  // (protects top-port shared pins and BL1532MSOP USB4 SEL GPIO24 across OTA upgrades).
  return false;
#else
  // ESP32-C5 safe external LED GPIO range (matches Quartermaster PROTOCOL.md & proto_qm.cpp):
  // 0..10 and 23..28 only (excludes GPIO11..12, USB-CDC GPIO13..14, and internal SPI Flash GPIO15..22).
  const bool in_c5_safe_range =
      (cfg.gpio >= 0 && cfg.gpio <= 10) || (cfg.gpio >= 23 && cfg.gpio <= 28);
  if (!in_c5_safe_range) {
    return false;
  }
  if (cfg.gpio == C5C_UART1_RX_PIN ||
      cfg.gpio == C5C_UART1_TX_PIN ||
      cfg.gpio == C5C_BOOT_BTN_PIN) {
    return false;
  }
#if defined(C5C_TARGET_WAVESHARE_C5_WIFI6_KIT)
  if (cfg.gpio == 6) {
    return false;
  }
#endif
  return true;
#endif
}

void SettingsStore::fillDefaults(C5cSettings& out) {
  memset(&out, 0, sizeof(out));
  out.magic = kC5cSettingsMagic;
  out.schema_ver = C5C_NVS_SCHEMA_VER;
  out.payload_size = static_cast<uint16_t>(sizeof(C5cSettings));

  out.led_kind = static_cast<uint8_t>(C5C_LED_KIND);
  out.led_gpio = static_cast<int8_t>(C5C_LED_PIN);
  out.led_active_low = (C5C_LED_ACTIVE_LOW != 0) ? 1U : 0U;

  out.country[0] = 'U';
  out.country[1] = 'S';
  out.country[2] = '\0';
  out.band_mode = static_cast<uint8_t>(BandMode::All);

  out.active_min_ms = 30;
  out.active_max_ms = 85;
  out.passive_ms = 120;
  out.tx_pace_ms = 18;
  out.rssi_delta_db = 8;
  out.evil_flags = kEvilFlagWardEnabled | kEvilFlagScanRunning;
  out.espnow_channel = 1;
  out.scan_mode = static_cast<uint8_t>(WardScanMode::Fast);
  memset(out.espnow_peer_mac, 0xFF, sizeof(out.espnow_peer_mac));

  out.ward_history_reset_ms = 15000U;
  out.scan_interval_ms = 1000U;
  out.disabled_proto_mask = 0UL;
  out.crc32 = computeCrc32(out);
}

void SettingsStore::normalize(const C5cSettings& src, C5cSettings& out) {
  memset(&out, 0, sizeof(out));
  out.magic = kC5cSettingsMagic;
  out.schema_ver = C5C_NVS_SCHEMA_VER;
  out.payload_size = static_cast<uint16_t>(sizeof(C5cSettings));
  out.led_kind = src.led_kind;
  out.led_gpio = src.led_gpio;
  out.led_active_low = src.led_active_low;
  out.country[0] = src.country[0];
  out.country[1] = src.country[1];
  out.country[2] = src.country[2];
  out.band_mode = src.band_mode;
  out.active_min_ms = src.active_min_ms;
  out.active_max_ms = src.active_max_ms;
  out.passive_ms = src.passive_ms;
  out.tx_pace_ms = src.tx_pace_ms;
  out.rssi_delta_db = src.rssi_delta_db;
  out.evil_flags = src.evil_flags;
  out.espnow_channel = src.espnow_channel;
  out.scan_mode = src.scan_mode;
  memcpy(out.espnow_peer_mac, src.espnow_peer_mac, sizeof(out.espnow_peer_mac));
  out.ward_history_reset_ms = src.ward_history_reset_ms;
  out.scan_interval_ms = src.scan_interval_ms;
  out.disabled_proto_mask = src.disabled_proto_mask;
  out.crc32 = computeCrc32(out);
}

bool SettingsStore::validate(const C5cSettings& s) {
  if (s.magic != kC5cSettingsMagic) return false;
  if (s.schema_ver != C5C_NVS_SCHEMA_VER) return false;
  if (s.payload_size != sizeof(C5cSettings)) return false;
  if (s.crc32 != computeCrc32(s)) return false;
  if (s.led_active_low > 1U) return false;

  if (!isValidLedConfig(extractLedConfig(s))) {
    return false;
  }
  if (s.country[2] != '\0' || findCountryRule(s.country) == nullptr) {
    return false;
  }
  if (s.band_mode > static_cast<uint8_t>(BandMode::Band5G)) return false;
  if (s.scan_mode > static_cast<uint8_t>(WardScanMode::Full)) return false;
  if (s.espnow_channel < 1 || s.espnow_channel > 14) return false;
  if (s.active_min_ms > 1500U || s.active_max_ms < 1U ||
      s.active_max_ms > 1500U || s.active_max_ms < s.active_min_ms) {
    return false;
  }
  if (s.passive_ms < 1U || s.passive_ms > 1500U) return false;
  if (s.tx_pace_ms > 1000U) return false;
  if (s.rssi_delta_db > 50U) return false;
  if (s.ward_history_reset_ms > 3600000UL) return false;
  if (s.scan_interval_ms > 60000UL) return false;
  return true;
}

bool SettingsStore::load() {
  migrated_legacy_ = false;
  dirty_ = false;

  if (!hal_) {
    fillDefaults(data_);
    return false;
  }

  C5cSettings candidate;
  memset(&candidate, 0, sizeof(candidate));
  const size_t n = hal_->loadBlob(&candidate, sizeof(candidate));
  if (n == sizeof(C5cSettings)) {
#if C5C_QM_LOCK_LED_NONE
    // Sanitize pre-upgrade NVS blobs carrying a non-None LED pin on locked no-LED boards
    if (candidate.magic == kC5cSettingsMagic &&
        candidate.schema_ver == C5C_NVS_SCHEMA_VER &&
        candidate.payload_size == sizeof(C5cSettings) &&
        candidate.crc32 == computeCrc32(candidate) &&
        (candidate.led_kind != static_cast<uint8_t>(LedKind::None) ||
         candidate.led_gpio != -1 ||
         candidate.led_active_low != 0U)) {
      candidate.led_kind = static_cast<uint8_t>(LedKind::None);
      candidate.led_gpio = -1;
      candidate.led_active_low = 0U;
      candidate.crc32 = computeCrc32(candidate);
      if (validate(candidate)) {
        data_ = candidate;
        (void)hal_->saveBlob(&data_, sizeof(data_));
        return true;
      }
    }
#endif
    if (validate(candidate)) {
      data_ = candidate;
      return true;
    }
  }

  // Fallback to compile-time defaults, then attempt one-way legacy LED migration
  fillDefaults(data_);
  LedConfig legacy_led;
  memset(&legacy_led, 0, sizeof(legacy_led));
  if (hal_->loadLegacyLedConfig(&legacy_led) && isValidLedConfig(legacy_led)) {
    C5cSettings migrated = data_;
    setLedConfig(migrated, legacy_led);
    if (apply(migrated, false) && save(true)) {
      migrated_legacy_ = true;
      return true;
    }
    // Persistence failed: restore clean defaults so state stays honest
    fillDefaults(data_);
    dirty_ = false;
  }
  return false;
}

bool SettingsStore::apply(const C5cSettings& candidate, bool persist) {
  C5cSettings clean;
  normalize(candidate, clean);
  if (!validate(clean)) {
    return false;
  }
  const bool changed = (memcmp(&clean, &data_, sizeof(C5cSettings)) != 0);
  data_ = clean;
  if (changed) {
    dirty_ = true;
  }
  if (persist) {
    return save(false);
  }
  return true;
}

bool SettingsStore::save(bool force) {
  if (!dirty_ && !force) {
    return true;
  }
  C5cSettings clean;
  normalize(data_, clean);
  if (!validate(clean)) {
    return false;
  }
  data_ = clean;
  if (!hal_) {
    // Keep dirty_=true so attaching HAL later will still persist
    return false;
  }
  if (hal_->saveBlob(&data_, sizeof(data_))) {
    dirty_ = false;
    return true;
  }
  return false;
}

void SettingsStore::factoryReset() {
  fillDefaults(data_);
  dirty_ = false;
  migrated_legacy_ = false;
  if (hal_) {
    hal_->clearBlob();
  }
}

void SettingsStore::rollbackInMemory(const C5cSettings& snapshot, bool was_dirty) {
  C5cSettings clean;
  normalize(snapshot, clean);
  if (validate(clean)) {
    data_ = clean;
    dirty_ = was_dirty;
  }
}

}  // namespace c5c
