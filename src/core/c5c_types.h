#pragma once

#include <stddef.h>
#include <stdint.h>

#include "c5c_board_config.h"

namespace c5c {

enum class Origin : uint8_t {
  Usb = 0,
  Uart = 1,
};

// Generalized port identifier (0=USB-CDC, 1=UART1, 2..3 reserved for future buses)
using PortId = uint8_t;
static constexpr PortId kPortUsb   = 0;
static constexpr PortId kPortUart1 = 1;

inline PortId originToPort(Origin origin) {
  return static_cast<PortId>(origin);
}

inline Origin portToOrigin(PortId port) {
  return (port == kPortUart1) ? Origin::Uart : Origin::Usb;
}

enum class ProtocolId : uint8_t {
  None = 0,
  EvilUart,
  Quartermaster,
  Porkchop,
  C5Plus,
  MarauderLite,
  CustomBase = 128,
};

enum class RadioScanMode : uint8_t {
  Sync = 0,
  Async = 1,
};

enum class RadioPriority : uint8_t {
  None = 0,
  Background = 1,
  OneShotScan = 2,
  ForegroundSession = 3,
};

enum class RfRecalState : uint8_t {
  None = 0,
  Recovered = 1,
  PendingReboot = 2,
  EraseError = 3,
};

struct PromiscuousFrame {
  uint8_t        type_subtype;
  uint8_t        channel;
  int8_t         rssi;
  uint16_t       payload_len;
  const uint8_t* payload;
  uint32_t       seen_ms;
};

enum class BandMode : uint8_t {
  All = 0,
  Band2G = 1,
  Band5G = 2,
};

enum class WardScanMode : uint8_t {
  Fast = 0,
  Full = 1,
};

// Matches ESP-IDF 5.5 wifi_auth_mode_t numeric values (verified in esp_wifi_types_generic.h:86-105)
enum class AuthMode : uint8_t {
  Open = 0,
  Wep = 1,
  WpaPsk = 2,
  Wpa2Psk = 3,
  WpaWpa2Psk = 4,
  Wpa2Enterprise = 5,
  Wpa3Psk = 6,
  Wpa2Wpa3Psk = 7,
  WapiPsk = 8,
  Owe = 9,
  Wpa3Ent192 = 10,
  Wpa3ExtPsk = 11,
  Wpa3ExtPskMixed = 12,
  Dpp = 13,
  Wpa3Enterprise = 14,
  Wpa2Wpa3Enterprise = 15,
  WpaEnterprise = 16,
  Unknown = 255,
};

// Matches ESP-IDF 5.5 wifi_cipher_type_t numeric values
enum class CipherType : uint8_t {
  None = 0,
  Wep40 = 1,
  Wep104 = 2,
  Tkip = 3,
  Ccmp = 4,
  TkipCcmp = 5,
  AesCmac128 = 6,
  Sms4 = 7,
  Gcmp = 8,
  Gcmp256 = 9,
  AesGmac128 = 10,
  AesGmac256 = 11,
  Unknown = 12,
};

// Quartermaster @W flags bitmask (PROTOCOL.md line 32)
static constexpr uint16_t kApFlagHidden = (1U << 0);
static constexpr uint16_t kApFlagWps    = (1U << 1);
static constexpr uint16_t kApFlag11b    = (1U << 2);
static constexpr uint16_t kApFlag11g    = (1U << 3);
static constexpr uint16_t kApFlag11n    = (1U << 4);
static constexpr uint16_t kApFlag11a    = (1U << 5);
static constexpr uint16_t kApFlag11ac   = (1U << 6);
static constexpr uint16_t kApFlag11ax   = (1U << 7);
static constexpr uint16_t kApFlagFtm    = (1U << 8);

// Quartermaster @B flags bitmask (PROTOCOL.md line 41)
static constexpr uint8_t kBleFlagConnectable  = (1U << 0);
static constexpr uint8_t kBleFlagScannable    = (1U << 1);
static constexpr uint8_t kBleFlagScanResponse = (1U << 2);

// Standard BLE HCI legacy advertising report event types (nimble/hci_common.h:2799-2803)
static constexpr uint8_t kBleAdvEvtInd        = 0U;
static constexpr uint8_t kBleAdvEvtDirInd     = 1U;
static constexpr uint8_t kBleAdvEvtScanInd    = 2U;
static constexpr uint8_t kBleAdvEvtNonconnInd = 3U;
static constexpr uint8_t kBleAdvEvtScanRsp    = 4U;

static constexpr size_t kBleMaxNameBytes = 64U;

struct RawBleObservation {
  uint32_t seen_ms;
  uint16_t mfg_id;
  uint8_t  addr[6];    // Big-endian network byte order: addr[0]=AA .. addr[5]=FF
  uint8_t  addr_type;  // 0 = public, 1 = random
  int8_t   rssi;
  uint8_t  flags;      // kBleFlag*
  bool     has_mfg_id;
  uint8_t  name_len;   // 0..kBleMaxNameBytes
  uint8_t  name[kBleMaxNameBytes];
};

struct RawApObservation {
  uint8_t    bssid[6];
  uint8_t    ssid[32];
  uint8_t    ssid_len;
  uint8_t    channel;
  int8_t     rssi;
  AuthMode   auth;
  CipherType pairwise_cipher;
  CipherType group_cipher;
  uint16_t   flags;
  uint32_t   seen_ms;
};

struct ApRecord {
  uint32_t   generation;
  uint32_t   first_seen_ms;
  uint32_t   last_seen_ms;
  uint16_t   flags;
  uint8_t    bssid[6];
  uint8_t    ssid[32];
  uint8_t    ssid_len;
  uint8_t    channel;
  int8_t     rssi;
  int8_t     strongest_rssi;
  int8_t     weakest_rssi;
  AuthMode   auth;
  CipherType pairwise_cipher;
  CipherType group_cipher;
  bool       used;
};
static_assert(sizeof(ApRecord) <= 64,
              "Purified ApRecord must contain zero protocol-private fields and stay <= 64 bytes");

struct ChannelBitmap {
  // Matches ESP-IDF 5.5 wifi_scan_channel_bitmap_t:
  // ghz_2_channels: bit0 = bypass 2.4G band, bit1..14 = ch 1..14
  // ghz_5_channels: bit0 = bypass 5G band, bit1..28 = ch 36..177
  uint16_t ghz_2_channels;
  uint32_t ghz_5_channels;
};

struct CountryRule {
  char     cc[3];
  uint8_t  schan_2g;
  uint8_t  nchan_2g;
  uint32_t mask_5g;  // wifi_5g_channel_bit_t bits 1..28
};

struct ScanPlan {
  uint32_t      version;
  char          country[3];
  ChannelBitmap bitmap;
  uint16_t      active_min_ms;
  uint16_t      active_max_ms;
  uint16_t      passive_ms;
  bool          ble_requested;
};

// Evil-M5Project 124-byte ESP-NOW wardriving payload (exact wire layout)
struct __attribute__((packed)) EvilStructMessage {
  char    bssid[64];
  char    ssid[32];
  char    encryptionType[16];
  int32_t channel;
  int32_t rssi;
  int32_t boardID;
};
static_assert(sizeof(EvilStructMessage) == 124,
              "EvilStructMessage must remain exactly 124 bytes");

// Evil-M5Project 250-byte fragmented frame struct (exact wire layout)
static constexpr size_t kEvilEspNowMaxDataLen = 250;
static constexpr size_t kEvilMaxFragmentSize  = kEvilEspNowMaxDataLen - 5;

struct __attribute__((packed)) EvilFrameFragment {
  uint16_t frame_len;
  uint8_t  fragment_number;
  uint8_t  last_fragment;
  uint8_t  boardID;
  uint8_t  frame[kEvilMaxFragmentSize];
};
static_assert(sizeof(EvilFrameFragment) == 250,
              "EvilFrameFragment must remain exactly 250 bytes");

// 5 GHz channel table mapping bit position (1..28) <-> channel number (36..177)
// Verified against arduino-esp32 3.3.12 esp_wifi_types_generic.h:439-468 (wifi_5g_channel_bit_t)
static constexpr uint8_t kChannel5gCount = 28;
static constexpr uint8_t kChannels5g[kChannel5gCount] = {
    36,  40,  44,  48,                          // BIT(1)..BIT(4)   UNII-1 (active)
    52,  56,  60,  64,                          // BIT(5)..BIT(8)   UNII-2A (DFS passive)
    100, 104, 108, 112, 116, 120, 124, 128,     // BIT(9)..BIT(16)  UNII-2C (DFS passive)
    132, 136, 140, 144,                         // BIT(17)..BIT(20) UNII-2C (DFS passive)
    149, 153, 157, 161, 165,                    // BIT(21)..BIT(25) UNII-3  (active)
    169, 173, 177,                              // BIT(26)..BIT(28) UNII-4  (passive)
};

// Helper declarations
uint16_t channelToFrequencyMhz(uint8_t ch);
bool isChannel5g(uint8_t ch);
bool isChannel2g(uint8_t ch);
bool isPassiveOnlyChannel(uint8_t ch);
uint8_t channel5gToBitIndex(uint8_t ch);
uint8_t bitIndexToChannel5g(uint8_t bit_idx);
uint32_t channel5gMaskForChannel(uint8_t ch);
const CountryRule* findCountryRule(const char* cc);
size_t countryRuleCount();

const char* authToEvilName(AuthMode auth);
const char* authToPorkchopName(AuthMode auth);
const char* authToC5pName(AuthMode auth);
const char* rfRecalStateName(RfRecalState state);
void formatMacUpper(const uint8_t bssid[6], char out[18]);
void formatNodeIdLower(const uint8_t mac[6], char out[13]);

// Single-source-of-truth BLE legacy advertising helpers (shared by ESP32-C5 NimBLE HAL & host tests)
uint8_t mapBleAdvEventTypeToFlags(uint8_t hci_evtype);
void parseBleAdvertisingData(const uint8_t* data, size_t data_len, RawBleObservation* out_obs);

}  // namespace c5c
