#pragma once

#include <stddef.h>
#include <stdint.h>

#include <type_traits>

#include "c5c_board_config.h"
#include "c5c_hal.h"
#include "c5c_types.h"

namespace c5c {

static constexpr uint32_t kC5cSettingsMagic = 0x43354332UL;  // "C5C2"

static constexpr uint8_t kEvilFlagWardEnabled = (1U << 0);
static constexpr uint8_t kEvilFlagScanRunning = (1U << 1);
static constexpr uint8_t kEvilFlagLedEnabled  = (1U << 2);

// Unified static POD persisted in NVS ("c5c"/"cfg_v2").
// Uses explicit fixed-width fields (no bool) so layout & CRC32 are deterministic across ABIs.
struct C5cSettings {
  uint32_t magic;
  uint16_t schema_ver;
  uint16_t payload_size;
  uint8_t  led_kind;        // LedKind numeric value
  int8_t   led_gpio;        // -1 when led_kind == None; 0..28 otherwise
  uint8_t  led_active_low;  // 0 or 1
  uint8_t  reserved0;
  char     country[3];
  uint8_t  band_mode;
  uint16_t active_min_ms;
  uint16_t active_max_ms;
  uint16_t passive_ms;
  uint16_t tx_pace_ms;
  uint8_t  rssi_delta_db;
  uint8_t  evil_flags;
  uint8_t  espnow_channel;
  uint8_t  scan_mode;
  uint8_t  espnow_peer_mac[6];
  uint16_t reserved1;
  uint32_t ward_history_reset_ms;
  uint32_t scan_interval_ms;
  uint32_t disabled_proto_mask;
  uint32_t crc32;
};

static_assert(std::is_trivially_copyable<C5cSettings>::value,
              "C5cSettings must be trivially copyable");
static_assert(sizeof(C5cSettings) == 52,
              "C5cSettings binary size changed; bump C5C_NVS_SCHEMA_VER if intentional");
static_assert(sizeof(C5cSettings) <= 128,
              "C5cSettings must stay within 128-byte static budget");
static_assert(offsetof(C5cSettings, crc32) == sizeof(C5cSettings) - sizeof(uint32_t),
              "crc32 must be the trailing field of C5cSettings");

class SettingsStore {
 public:
  explicit SettingsStore(ISettingsHal* hal = nullptr);

  void attachHal(ISettingsHal* hal) { hal_ = hal; }
  bool hasHal() const { return hal_ != nullptr; }

  // Populate compile-time board defaults (does not touch NVS)
  static void fillDefaults(C5cSettings& out);

  // Convert between POD fields and LedConfig helper
  static LedConfig extractLedConfig(const C5cSettings& s);
  static void setLedConfig(C5cSettings& s, const LedConfig& cfg);

  // Validate LED pin safety for ESP32-C5 board (avoids UART1/BOOT/USB-CDC pins)
  static bool isValidLedConfig(const LedConfig& cfg);

  // Load from NVS with CRC32 + schema validation; migrates legacy individual LED keys if needed.
  // Returns true if loaded from persisted storage (v2 blob or successfully migrated legacy).
  bool load();

  // Transactional update: validates candidate BEFORE mutating in-memory data_.
  // If invalid, returns false and leaves data_ & dirty_ completely untouched.
  // If valid and persist==true, commits to NVS (dirty_ stays true if saveBlob fails).
  bool apply(const C5cSettings& candidate, bool persist = true);

  // Persist current in-memory settings if dirty (or force=true).
  // Returns false if no HAL is attached or saveBlob fails (preserving dirty_=true).
  bool save(bool force = false);

  // Reset in-memory settings to defaults and wipe persistent blob.
  void factoryReset();

  // Roll back in-memory state after a failed multi-step persistence transaction.
  void rollbackInMemory(const C5cSettings& snapshot, bool was_dirty);

  const C5cSettings& data() const { return data_; }
  bool isDirty() const { return dirty_; }
  bool wasMigratedFromLegacy() const { return migrated_legacy_; }

  static uint32_t computeCrc32Bytes(const uint8_t* data, size_t len);
  static uint32_t computeCrc32(const C5cSettings& s);
  static bool validate(const C5cSettings& s);

 private:
  static void normalize(const C5cSettings& src, C5cSettings& out);

  ISettingsHal* hal_;
  C5cSettings   data_;
  bool          dirty_;
  bool          migrated_legacy_;
};

}  // namespace c5c
