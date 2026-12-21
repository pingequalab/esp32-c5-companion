#include "radio_core.h"

#include <stdio.h>
#include <string.h>

#include "wifi_mgmt_parser.h"

namespace c5c {

namespace {

// 5 GHz regulatory masks built strictly from wifi_5g_channel_bit_t (BIT(1)..BIT(28)):
// UNII-1: 36,40,44,48         -> bits 1..4   = 0x0000001EU
// UNII-2A (DFS): 52,56,60,64  -> bits 5..8   = 0x000001E0U
// UNII-2C (DFS): 100..144     -> bits 9..20  = 0x001FFE00U
// UNII-2C no-144: 100..140    -> bits 9..19  = 0x000FFE00U
// UNII-3: 149,153,157,161,165 -> bits 21..25 = 0x03E00000U
// UNII-4: 169,173,177         -> bits 26..28 = 0x1C000000U
static constexpr uint32_t kMaskUnii1        = 0x0000001EU;
static constexpr uint32_t kMaskUnii2aDfs    = 0x000001E0U;
static constexpr uint32_t kMaskUnii2cDfs    = 0x001FFE00U;
static constexpr uint32_t kMaskUnii2cNo144  = 0x000FFE00U;
static constexpr uint32_t kMaskUnii3        = 0x03E00000U;
static constexpr uint32_t kMaskUnii4Passive = 0x1C000000U;

static constexpr uint32_t kMaskWorldSafe5g = kMaskUnii1 | kMaskUnii2aDfs;
static constexpr uint32_t kMaskUs5g        = kMaskUnii1 | kMaskUnii2aDfs | kMaskUnii2cDfs | kMaskUnii3;
static constexpr uint32_t kMaskEu5g        = kMaskUnii1 | kMaskUnii2aDfs | kMaskUnii2cNo144;
static constexpr uint32_t kMaskCn5g        = kMaskUnii1 | kMaskUnii2aDfs | kMaskUnii3;
static constexpr uint32_t kMaskJp5g        = kMaskUnii1 | kMaskUnii2aDfs | kMaskUnii2cDfs;

// All 45 countries enumerated in Quartermaster PROTOCOL.md line 52 (ESP-IDF 5.5 set)
static const CountryRule kCountryRules[] = {
    {"01", 1, 11, kMaskWorldSafe5g},  // Worldwide safe (1-11, 36-64)
    {"AT", 1, 13, kMaskEu5g},
    {"AU", 1, 13, kMaskUs5g},
    {"BE", 1, 13, kMaskEu5g},
    {"BG", 1, 13, kMaskEu5g},
    {"BR", 1, 13, kMaskUs5g},
    {"CA", 1, 11, kMaskUs5g},
    {"CH", 1, 13, kMaskEu5g},
    {"CN", 1, 13, kMaskCn5g},
    {"CY", 1, 13, kMaskEu5g},
    {"CZ", 1, 13, kMaskEu5g},
    {"DE", 1, 13, kMaskEu5g},
    {"DK", 1, 13, kMaskEu5g},
    {"EE", 1, 13, kMaskEu5g},
    {"ES", 1, 13, kMaskEu5g},
    {"FI", 1, 13, kMaskEu5g},
    {"FR", 1, 13, kMaskEu5g},
    {"GB", 1, 13, kMaskEu5g},
    {"GR", 1, 13, kMaskEu5g},
    {"HK", 1, 13, kMaskUs5g},
    {"HR", 1, 13, kMaskEu5g},
    {"HU", 1, 13, kMaskEu5g},
    {"IE", 1, 13, kMaskEu5g},
    {"IN", 1, 13, kMaskCn5g},
    {"IS", 1, 13, kMaskEu5g},
    {"IT", 1, 13, kMaskEu5g},
    {"JP", 1, 14, kMaskJp5g},
    {"KR", 1, 13, kMaskUs5g},
    {"LI", 1, 13, kMaskEu5g},
    {"LT", 1, 13, kMaskEu5g},
    {"LU", 1, 13, kMaskEu5g},
    {"LV", 1, 13, kMaskEu5g},
    {"MT", 1, 13, kMaskEu5g},
    {"MX", 1, 11, kMaskUs5g},
    {"NL", 1, 13, kMaskEu5g},
    {"NO", 1, 13, kMaskEu5g},
    {"NZ", 1, 13, kMaskUs5g},
    {"PL", 1, 13, kMaskEu5g},
    {"PT", 1, 13, kMaskEu5g},
    {"RO", 1, 13, kMaskEu5g},
    {"SE", 1, 13, kMaskEu5g},
    {"SI", 1, 13, kMaskEu5g},
    {"SK", 1, 13, kMaskEu5g},
    {"TW", 1, 11, kMaskUs5g},
    {"US", 1, 11, kMaskUs5g},
};

// Passive-only channel bitmasks (hard regulatory safety fence):
// 2.4 GHz: ch 12, 13, 14 -> bits 12..14
static constexpr uint16_t kPassive2gMask =
    static_cast<uint16_t>((1U << 12) | (1U << 13) | (1U << 14));
// 5 GHz: DFS ch 52..144 (bits 5..20) + UNII-4 ch 169..177 (bits 26..28)
static constexpr uint32_t kPassive5gMask =
    kMaskUnii2aDfs | kMaskUnii2cDfs | kMaskUnii4Passive;

uint16_t country2gMask(const CountryRule& rule) {
  uint16_t m = 0;
  for (uint8_t ch = rule.schan_2g;
       ch < static_cast<uint8_t>(rule.schan_2g + rule.nchan_2g) && ch <= 14;
       ++ch) {
    m |= static_cast<uint16_t>(1U << ch);
  }
  return m;
}

}  // namespace

uint16_t channelToFrequencyMhz(uint8_t ch) {
  if (ch >= 1 && ch <= 13) {
    return static_cast<uint16_t>(2407U + static_cast<uint16_t>(ch) * 5U);
  }
  if (ch == 14) {
    return 2484U;
  }
  if (ch >= 36 && ch <= 177) {
    return static_cast<uint16_t>(5000U + static_cast<uint16_t>(ch) * 5U);
  }
  return 0U;
}

bool isChannel2g(uint8_t ch) {
  return ch >= 1 && ch <= 14;
}

bool isChannel5g(uint8_t ch) {
  return channel5gToBitIndex(ch) != 0;
}

bool isPassiveOnlyChannel(uint8_t ch) {
  if (ch >= 12 && ch <= 14) return true;
  if (ch >= 52 && ch <= 144) return true;
  if (ch >= 169 && ch <= 177) return true;
  return false;
}

uint8_t channel5gToBitIndex(uint8_t ch) {
  for (uint8_t i = 0; i < kChannel5gCount; ++i) {
    if (kChannels5g[i] == ch) {
      return static_cast<uint8_t>(i + 1U);
    }
  }
  return 0;
}

uint8_t bitIndexToChannel5g(uint8_t bit_idx) {
  if (bit_idx < 1 || bit_idx > kChannel5gCount) {
    return 0;
  }
  return kChannels5g[bit_idx - 1U];
}

uint32_t channel5gMaskForChannel(uint8_t ch) {
  const uint8_t bit = channel5gToBitIndex(ch);
  return bit ? (1UL << bit) : 0UL;
}

const CountryRule* findCountryRule(const char* cc) {
  if (!cc || cc[0] == '\0' || cc[1] == '\0' || cc[2] != '\0') {
    return nullptr;
  }
  for (size_t i = 0; i < countryRuleCount(); ++i) {
    if (kCountryRules[i].cc[0] == cc[0] && kCountryRules[i].cc[1] == cc[1]) {
      return &kCountryRules[i];
    }
  }
  return nullptr;
}

size_t countryRuleCount() {
  return sizeof(kCountryRules) / sizeof(kCountryRules[0]);
}

const char* authToEvilName(AuthMode auth) {
  switch (auth) {
    case AuthMode::Open:           return "OPEN";
    case AuthMode::Wep:            return "WEP";
    case AuthMode::WpaPsk:         return "WPA";
    case AuthMode::Wpa2Psk:        return "WPA2";
    case AuthMode::WpaWpa2Psk:     return "WPA/WPA2";
    case AuthMode::Wpa2Enterprise: return "WPA2-ENT";
    case AuthMode::Wpa3Psk:        return "WPA3";
    case AuthMode::Wpa2Wpa3Psk:    return "WPA2/WPA3";
    case AuthMode::WapiPsk:        return "WAPI";
    case AuthMode::Owe:            return "OWE";
    case AuthMode::Wpa3Ent192:     return "WPA3-ENT";
    default:                       return "UNKNOWN";
  }
}

const char* authToPorkchopName(AuthMode auth) {
  // Exact strings verified in 0ct0sec/M5PORKCHOP janus_hog.cpp
  switch (auth) {
    case AuthMode::Open:           return "OPEN";
    case AuthMode::Wep:            return "WEP";
    case AuthMode::WpaPsk:         return "WPA_PSK";
    case AuthMode::Wpa2Psk:        return "WPA2_PSK";
    case AuthMode::WpaWpa2Psk:     return "WPA_WPA2_PSK";
    case AuthMode::Wpa2Enterprise: return "WPA2_ENTERPRISE";
    case AuthMode::Wpa3Psk:        return "WPA3_PSK";
    case AuthMode::Wpa2Wpa3Psk:    return "WPA2_WPA3_PSK";
    case AuthMode::WapiPsk:        return "WAPI_PSK";
    default:                       return "WPA2_PSK";
  }
}

const char* authToC5pName(AuthMode auth) {
  switch (auth) {
    case AuthMode::Open:           return "OPEN";
    case AuthMode::Wep:            return "WEP";
    case AuthMode::WpaPsk:         return "WPA";
    case AuthMode::Wpa2Psk:        return "WPA2";
    case AuthMode::WpaWpa2Psk:     return "WPA_WPA2";
    case AuthMode::Wpa2Enterprise: return "WPA2_ENT";
    case AuthMode::Wpa3Psk:        return "WPA3";
    case AuthMode::Wpa2Wpa3Psk:    return "WPA2_WPA3";
    case AuthMode::WapiPsk:        return "WAPI";
    case AuthMode::Owe:            return "OWE";
    default:                       return "UNKNOWN";
  }
}

void formatMacUpper(const uint8_t bssid[6], char out[18]) {
  snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
           bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
}

void formatNodeIdLower(const uint8_t mac[6], char out[13]) {
  snprintf(out, 13, "%02x%02x%02x%02x%02x%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

const char* rfRecalStateName(RfRecalState state) {
  switch (state) {
    case RfRecalState::None:          return "none";
    case RfRecalState::Recovered:     return "recovered";
    case RfRecalState::PendingReboot: return "pending_reboot";
    case RfRecalState::EraseError:    return "erase_err";
    default:                          return "none";
  }
}

// ---------------------------------------------------------------------------
// RadioCore
// ---------------------------------------------------------------------------

RadioCore::RadioCore(IRadioHal& radio, ISystemHal& sys)
    : radio_(radio),
      sys_(sys),
      country_(kCountryRules[0]),
      next_generation_(1U),
      total_sweeps_(0),
      last_sweep_ms_(0),
      networks_added_total_(0),
      espnow_paused_(false),
      promiscuous_active_(false),
      radio_enabled_(true),
      country_dirty_(false),
      ever_observed_ap_(false),
      rf_recal_attempted_(false),
      rf_recal_state_(RfRecalState::None),
      sweep_state_(SweepState::Idle),
      sweep_owner_(ProtocolId::None),
      sweep_port_(kPortUsb),
      sweep_active_min_ms_(30),
      sweep_active_max_ms_(85),
      sweep_passive_ms_(120),
      sweep_show_hidden_(true),
      sweep_t0_ms_(0),
      sweep_phase_start_ms_(0) {
  memset(&sweep_active_bm_, 0, sizeof(sweep_active_bm_));
  memset(&sweep_passive_bm_, 0, sizeof(sweep_passive_bm_));
  memset(&sweep_stats_, 0, sizeof(sweep_stats_));
  memset(sweep_seen_slot_, 0, sizeof(sweep_seen_slot_));
  clearApTable();
  // Default to US regulatory mask for dual-band UNII-1..3 testing unless overridden by #PLAN
  const CountryRule* us = findCountryRule("US");
  if (us) {
    country_ = *us;
  }
}

uint32_t RadioCore::allocGeneration() {
  uint32_t gen = next_generation_++;
  if (gen == 0U) {
    gen = next_generation_++;
  }
  return gen;
}

void RadioCore::reset() {
  abortSweep();
  radio_.stopBleObserver();
  if (promiscuous_active_) {
    radio_.setPromiscuous(false, 0U);
    promiscuous_active_ = false;
  }
  clearApTable();
  total_sweeps_ = 0;
  last_sweep_ms_ = 0;
  networks_added_total_ = 0;
  espnow_paused_ = false;
  ever_observed_ap_ = false;
  rf_recal_attempted_ = false;
  rf_recal_state_ = RfRecalState::None;
  radio_enabled_ = radio_.setRadioEnabled(true);
  country_dirty_ = !radio_enabled_;
  const CountryRule* us = findCountryRule("US");
  country_ = us ? *us : kCountryRules[0];
  if (radio_enabled_) {
    radio_.applyCountry(country_);
  }
}

void RadioCore::clearApTable() {
  for (auto& interval : intervals_) interval = {0U, UINT32_MAX};
  memset(table_, 0, sizeof(table_));
  networks_added_total_ = 0;
}

bool RadioCore::setRadioPowerInternal(bool enable, bool abort_active_sweep) {
  if (!enable) {
    if (abort_active_sweep) {
      abortSweep();
    }
    radio_.stopBleObserver();
    if (!radio_enabled_) {
      return true;
    }
    radio_.setPromiscuous(false, 0);
    promiscuous_active_ = false;
    if (!radio_.setRadioEnabled(false)) {
      return false;
    }
    radio_enabled_ = false;
    country_dirty_ = true;
    return true;
  }
  if (!radio_enabled_) {
    if (!radio_.setRadioEnabled(true)) {
      return false;
    }
    radio_enabled_ = true;
    country_dirty_ = true;
  }
  if (country_dirty_) {
    if (!radio_.applyCountry(country_)) {
      return false;
    }
    country_dirty_ = false;
  }
  return true;
}

bool RadioCore::setRadioPower(bool enable) {
  return setRadioPowerInternal(enable, true);
}

bool RadioCore::ensureRadioAwake() {
  return setRadioPower(true);
}

bool RadioCore::setCountry(const char* cc) {
  const CountryRule* rule = findCountryRule(cc);
  if (!rule) {
    return false;
  }
  country_ = *rule;
  if (!radio_enabled_) {
    country_dirty_ = true;
    return true;
  }
  const bool ok = radio_.applyCountry(country_);
  country_dirty_ = !ok;
  return ok;
}

void RadioCore::splitActivePassive(const ChannelBitmap& requested,
                                   const CountryRule& rule,
                                   ChannelBitmap& out_active,
                                   ChannelBitmap& out_passive) {
  const uint16_t allowed_2g = country2gMask(rule);
  const uint32_t allowed_5g = rule.mask_5g & 0x1FFFFFFEU;

  uint16_t req_2g = 0;
  if ((requested.ghz_2_channels & 0x0001U) == 0U) {
    uint16_t bits = static_cast<uint16_t>(requested.ghz_2_channels & 0x7FFEU);
    req_2g = (bits == 0U) ? allowed_2g : static_cast<uint16_t>(bits & allowed_2g);
  }

  uint32_t req_5g = 0;
  if ((requested.ghz_5_channels & 0x00000001UL) == 0UL) {
    uint32_t bits = requested.ghz_5_channels & 0x1FFFFFFEU;
    req_5g = (bits == 0UL) ? allowed_5g : (bits & allowed_5g);
  }

  const uint16_t act_2g = static_cast<uint16_t>(req_2g & ~kPassive2gMask);
  const uint16_t pas_2g = static_cast<uint16_t>(req_2g & kPassive2gMask);
  const uint32_t act_5g = req_5g & ~kPassive5gMask;
  const uint32_t pas_5g = req_5g & kPassive5gMask;

  // Set bit0 (band bypass) whenever a band has zero channels in that phase
  out_active.ghz_2_channels  = act_2g ? act_2g : 0x0001U;
  out_active.ghz_5_channels  = act_5g ? act_5g : 0x00000001UL;
  out_passive.ghz_2_channels = pas_2g ? pas_2g : 0x0001U;
  out_passive.ghz_5_channels = pas_5g ? pas_5g : 0x00000001UL;
}

ChannelBitmap RadioCore::bitmapFromChannelList(const uint8_t* channels, size_t count) {
  uint16_t m2 = 0;
  uint32_t m5 = 0;
  for (size_t i = 0; i < count; ++i) {
    const uint8_t ch = channels[i];
    if (isChannel2g(ch)) {
      m2 |= static_cast<uint16_t>(1U << ch);
    } else {
      m5 |= channel5gMaskForChannel(ch);
    }
  }
  ChannelBitmap bm;
  bm.ghz_2_channels = m2 ? m2 : 0x0001U;
  bm.ghz_5_channels = m5 ? m5 : 0x00000001UL;
  return bm;
}

ChannelBitmap RadioCore::bitmapForBand(BandMode band, const CountryRule& rule) {
  ChannelBitmap bm;
  const uint16_t m2 = country2gMask(rule);
  const uint32_t m5 = rule.mask_5g & 0x1FFFFFFEU;
  if (band == BandMode::Band2G) {
    bm.ghz_2_channels = m2 ? m2 : 0x0001U;
    bm.ghz_5_channels = 0x00000001UL;
  } else if (band == BandMode::Band5G) {
    bm.ghz_2_channels = 0x0001U;
    bm.ghz_5_channels = m5 ? m5 : 0x00000001UL;
  } else {
    bm.ghz_2_channels = m2 ? m2 : 0x0001U;
    bm.ghz_5_channels = m5 ? m5 : 0x00000001UL;
  }
  return bm;
}

ChannelBitmap RadioCore::buildInterleavedBitmap(uint8_t bank_idx,
                                                BandMode band,
                                                const CountryRule& rule) {
  // K=3 hot/cold interleaved channel schedule:
  // Hot (every sub-cycle): 2.4G ch 1,6,11 + 5G non-DFS UNII-1 (36-48) & UNII-3 (149-165)
  static constexpr uint16_t kHot2g =
      static_cast<uint16_t>((1U << 1) | (1U << 6) | (1U << 11));
  static constexpr uint32_t kHot5g = kMaskUnii1 | kMaskUnii3;

  // Cold banks (rotated across 3 sub-cycles; TDWR weather radar 120-128 isolated in Bank C):
  // Bank 0 (A): 2.4G {2,3,4}           + 5G DFS {52,56,60,64,100}
  // Bank 1 (B): 2.4G {5,7,8}           + 5G DFS {104,108,112,116,132}
  // Bank 2 (C): 2.4G {9,10,12,13,14}   + 5G DFS {120,124,128,136,140,144}
  static constexpr uint16_t kCold2g[3] = {
      static_cast<uint16_t>((1U << 2) | (1U << 3) | (1U << 4)),
      static_cast<uint16_t>((1U << 5) | (1U << 7) | (1U << 8)),
      static_cast<uint16_t>((1U << 9) | (1U << 10) | (1U << 12) | (1U << 13) | (1U << 14)),
  };
  static constexpr uint32_t kCold5g[3] = {
      // BIT(5..8)=52..64, BIT(9)=100
      (1UL << 5) | (1UL << 6) | (1UL << 7) | (1UL << 8) | (1UL << 9),
      // BIT(10..13)=104..116, BIT(17)=132
      (1UL << 10) | (1UL << 11) | (1UL << 12) | (1UL << 13) | (1UL << 17),
      // BIT(14..16)=120..128 (TDWR), BIT(18..20)=136..144
      (1UL << 14) | (1UL << 15) | (1UL << 16) | (1UL << 18) | (1UL << 19) | (1UL << 20),
  };

  const uint8_t b = static_cast<uint8_t>(bank_idx % 3U);
  const uint16_t allowed_2g = country2gMask(rule);
  const uint32_t allowed_5g = rule.mask_5g & 0x1FFFFFFEU;

  const uint16_t m2 = static_cast<uint16_t>((kHot2g | kCold2g[b]) & allowed_2g);
  const uint32_t m5 = (kHot5g | kCold5g[b]) & allowed_5g;

  ChannelBitmap bm;
  if (band == BandMode::Band2G) {
    bm.ghz_2_channels = m2 ? m2 : 0x0001U;
    bm.ghz_5_channels = 0x00000001UL;
  } else if (band == BandMode::Band5G) {
    bm.ghz_2_channels = 0x0001U;
    bm.ghz_5_channels = m5 ? m5 : 0x00000001UL;
  } else {
    bm.ghz_2_channels = m2 ? m2 : 0x0001U;
    bm.ghz_5_channels = m5 ? m5 : 0x00000001UL;
  }
  return bm;
}

bool RadioCore::isChannelAllowedInCountry(uint8_t ch, const CountryRule& rule) {
  if (ch == 0U) {
    return false;
  }
  if (isChannel2g(ch)) {
    return (country2gMask(rule) & static_cast<uint16_t>(1U << ch)) != 0U;
  }
  if (isChannel5g(ch)) {
    return ((rule.mask_5g & 0x1FFFFFFEU) & channel5gMaskForChannel(ch)) != 0UL;
  }
  return false;
}

bool RadioCore::isTxAllowedChannel(uint8_t ch, const CountryRule& rule) {
  if (ch == 0U || isPassiveOnlyChannel(ch)) {
    return false;  // Immutable DFS (52..144) & passive-only (12..14, 169..177) lockout
  }
  if (isChannel2g(ch)) {
    const uint16_t allowed_2g = static_cast<uint16_t>(country2gMask(rule) & ~kPassive2gMask);
    return (allowed_2g & static_cast<uint16_t>(1U << ch)) != 0U;
  }
  if (isChannel5g(ch)) {
    const uint32_t allowed_5g = (rule.mask_5g & 0x1FFFFFFEU) & ~kPassive5gMask;
    return (allowed_5g & channel5gMaskForChannel(ch)) != 0UL;
  }
  return false;
}

bool RadioCore::bitmapHas2g(const ChannelBitmap& bm) {
  return ((bm.ghz_2_channels & 0x0001U) == 0U) && ((bm.ghz_2_channels & 0x7FFEU) != 0U);
}

bool RadioCore::bitmapHas5g(const ChannelBitmap& bm) {
  return ((bm.ghz_5_channels & 0x00000001UL) == 0UL) && ((bm.ghz_5_channels & 0x1FFFFFFEU) != 0UL);
}

bool RadioCore::bitmapHasAnyChannel(const ChannelBitmap& bm) {
  return bitmapHas2g(bm) || bitmapHas5g(bm);
}

void RadioCore::ingestPhaseObservations(int n,
                                        uint32_t phase_start_ms,
                                        uint32_t phase_end_ms,
                                        SweepStats& stats,
                                        bool seen_slot[kC5cApTableCapacity]) {
  if (n < 0) {
    stats.had_error = true;
    return;
  }
  const size_t cap = sizeof(scratch_buf_) / sizeof(scratch_buf_[0]);
  const uint32_t phase_span = phase_end_ms - phase_start_ms;
  const uint32_t mid_ms = phase_start_ms + phase_span / 2U;
  const size_t count = (static_cast<size_t>(n) > cap) ? cap : static_cast<size_t>(n);
  for (size_t i = 0; i < count; ++i) {
    RawApObservation obs = scratch_buf_[i];
    if (obs.seen_ms == 0U) {
      obs.seen_ms = (mid_ms != 0U) ? mid_ms : 1U;
    }
    const int idx = upsertObservation(obs);
    if (idx >= 0) {
      // Include one millisecond on each edge for timestamp quantization. An
      // out-of-phase HAL stamp cannot turn into timing evidence for this scan.
      if (phase_span < 0x7ffffffeUL && obs.seen_ms - phase_start_ms <= phase_span) {
        intervals_[idx] = {phase_start_ms - 1U, phase_span + 2U};
      }
      stats.observed_count++;
      if (!seen_slot[idx] && stats.updated_count < kC5cApTableCapacity) {
        seen_slot[idx] = true;
        stats.updated_indices[stats.updated_count++] = static_cast<uint16_t>(idx);
      }
    }
  }
}

bool RadioCore::launchAsyncPhase(const ChannelBitmap& bm, bool passive, uint32_t now_ms) {
  ScanRequest req;
  req.bitmap = bm;
  req.passive = passive;
  req.active_min_ms = sweep_active_min_ms_;
  req.active_max_ms = sweep_active_max_ms_;
  req.passive_ms = sweep_passive_ms_;
  req.show_hidden = sweep_show_hidden_;
  sweep_phase_start_ms_ = now_ms;
  return radio_.startScanAsync(req);
}

void RadioCore::finishSweepAndRecord(uint32_t now_ms) {
  sweep_stats_.sweep_duration_ms = now_ms - sweep_t0_ms_;
  total_sweeps_++;
  last_sweep_ms_ = sweep_stats_.sweep_duration_ms;
  sweep_state_ = SweepState::Completed;
}

bool RadioCore::tryOneShotPhyRecalOnEmptyDualBand() {
  if (ever_observed_ap_ || rf_recal_attempted_) {
    return false;
  }
  rf_recal_attempted_ = true;
  if (!setRadioPowerInternal(false, false)) {
    rf_recal_state_ = RfRecalState::EraseError;
    return false;
  }
  if (!radio_.erasePhyCalData()) {
    rf_recal_state_ = RfRecalState::EraseError;
    (void)setRadioPowerInternal(true, false);
    return false;
  }
  if (!setRadioPowerInternal(true, false)) {
    rf_recal_state_ = RfRecalState::PendingReboot;
    return false;
  }
  rf_recal_state_ = RfRecalState::Recovered;
  return true;
}

void RadioCore::advanceAfterPhaseComplete(uint32_t now_ms) {
  const bool has_active = bitmapHasAnyChannel(sweep_active_bm_);
  const bool has_passive = bitmapHasAnyChannel(sweep_passive_bm_);

  if (sweep_state_ == SweepState::RunningActive) {
    if (has_passive) {
      if (launchAsyncPhase(sweep_passive_bm_, true, now_ms)) {
        sweep_state_ = SweepState::RunningPassive;
        return;
      }
      sweep_stats_.had_error = true;
    }
    // Fall through to first-pass completion
  } else if (sweep_state_ == SweepState::RecalActive) {
    if (has_passive) {
      if (launchAsyncPhase(sweep_passive_bm_, true, now_ms)) {
        sweep_state_ = SweepState::RecalPassive;
        return;
      }
      sweep_stats_.had_error = true;
    }
    // Fall through to recal-pass completion
  }

  if (sweep_state_ == SweepState::RunningActive || sweep_state_ == SweepState::RunningPassive) {
    if (sweep_stats_.observed_count > 0U) {
      ever_observed_ap_ = true;
    }

    const bool swept_dual_band =
        (bitmapHas2g(sweep_active_bm_) || bitmapHas2g(sweep_passive_bm_)) &&
        (bitmapHas5g(sweep_active_bm_) || bitmapHas5g(sweep_passive_bm_));
    if (swept_dual_band &&
        !sweep_stats_.had_error &&
        sweep_stats_.observed_count == 0U &&
        !ever_observed_ap_ &&
        !rf_recal_attempted_) {
      rf_recal_attempted_ = true;
      if (!setRadioPowerInternal(false, false)) {
        rf_recal_state_ = RfRecalState::EraseError;
        sweep_stats_.had_error = true;
        finishSweepAndRecord(sys_.millisNow());
        return;
      }
      if (!radio_.erasePhyCalData()) {
        rf_recal_state_ = RfRecalState::EraseError;
        if (!setRadioPowerInternal(true, false)) {
          sweep_stats_.had_error = true;
        }
        finishSweepAndRecord(sys_.millisNow());
        return;
      }
      if (!setRadioPowerInternal(true, false)) {
        rf_recal_state_ = RfRecalState::PendingReboot;
        sweep_stats_.had_error = true;
        finishSweepAndRecord(sys_.millisNow());
        return;
      }

      memset(sweep_seen_slot_, 0, sizeof(sweep_seen_slot_));
      sweep_stats_.observed_count = 0;
      sweep_stats_.updated_count = 0;
      sweep_stats_.had_error = false;
      const uint32_t recal_now = sys_.millisNow();

      if (has_active) {
        if (launchAsyncPhase(sweep_active_bm_, false, recal_now)) {
          sweep_state_ = SweepState::RecalActive;
          return;
        }
        sweep_stats_.had_error = true;
        if (has_passive && launchAsyncPhase(sweep_passive_bm_, true, recal_now)) {
          sweep_state_ = SweepState::RecalPassive;
          return;
        }
      } else if (has_passive) {
        if (launchAsyncPhase(sweep_passive_bm_, true, recal_now)) {
          sweep_state_ = SweepState::RecalPassive;
          return;
        }
        sweep_stats_.had_error = true;
      }
      rf_recal_state_ = RfRecalState::PendingReboot;
      finishSweepAndRecord(sys_.millisNow());
      return;
    }

    finishSweepAndRecord(now_ms);
    return;
  }

  // RecalActive / RecalPassive finished
  if (sweep_stats_.observed_count > 0U) {
    ever_observed_ap_ = true;
    rf_recal_state_ = RfRecalState::Recovered;
  } else {
    rf_recal_state_ = RfRecalState::PendingReboot;
  }
  finishSweepAndRecord(now_ms);
}

bool RadioCore::startSweepAsync(ProtocolId owner,
                                const ChannelBitmap& requested,
                                uint16_t active_min_ms,
                                uint16_t active_max_ms,
                                uint16_t passive_ms,
                                bool show_hidden,
                                PortId port,
                                bool force_passive_all) {
  if (sweep_state_ != SweepState::Idle) {
    abortSweep();
  }
  if (promiscuous_active_) {
    radio_.setPromiscuous(false, 0U);
    promiscuous_active_ = false;
  }

  if (radio_.supportedScanMode() == RadioScanMode::Sync) {
    sweep_stats_ = runSweep(
        requested, active_min_ms, active_max_ms, passive_ms, show_hidden, force_passive_all);
    sweep_owner_ = owner;
    sweep_port_ = port;
    sweep_state_ = SweepState::Completed;
    return true;
  }

  memset(&sweep_stats_, 0, sizeof(sweep_stats_));
  memset(sweep_seen_slot_, 0, sizeof(sweep_seen_slot_));
  sweep_owner_ = owner;
  sweep_port_ = port;
  sweep_active_min_ms_ = active_min_ms;
  sweep_active_max_ms_ = active_max_ms;
  sweep_passive_ms_ = passive_ms;
  sweep_show_hidden_ = show_hidden;
  sweep_t0_ms_ = sys_.millisNow();

  if (!ensureRadioAwake()) {
    sweep_stats_.had_error = true;
    finishSweepAndRecord(sys_.millisNow());
    return true;
  }

  splitActivePassive(requested, country_, sweep_active_bm_, sweep_passive_bm_);
  if (force_passive_all) {
    const uint16_t merged_2g = static_cast<uint16_t>(
        (bitmapHas2g(sweep_active_bm_) ? (sweep_active_bm_.ghz_2_channels & 0x7FFEU) : 0U) |
        (bitmapHas2g(sweep_passive_bm_) ? (sweep_passive_bm_.ghz_2_channels & 0x7FFEU) : 0U));
    const uint32_t merged_5g =
        (bitmapHas5g(sweep_active_bm_) ? (sweep_active_bm_.ghz_5_channels & 0x1FFFFFFEU) : 0UL) |
        (bitmapHas5g(sweep_passive_bm_) ? (sweep_passive_bm_.ghz_5_channels & 0x1FFFFFFEU) : 0UL);
    sweep_active_bm_.ghz_2_channels  = 0x0001U;
    sweep_active_bm_.ghz_5_channels  = 0x00000001UL;
    sweep_passive_bm_.ghz_2_channels = merged_2g ? merged_2g : 0x0001U;
    sweep_passive_bm_.ghz_5_channels = merged_5g ? merged_5g : 0x00000001UL;
  }
  const uint32_t now = sys_.millisNow();

  if (bitmapHasAnyChannel(sweep_active_bm_)) {
    if (launchAsyncPhase(sweep_active_bm_, false, now)) {
      sweep_state_ = SweepState::RunningActive;
      return true;
    }
    sweep_stats_.had_error = true;
    if (bitmapHasAnyChannel(sweep_passive_bm_) &&
        launchAsyncPhase(sweep_passive_bm_, true, now)) {
      sweep_state_ = SweepState::RunningPassive;
      return true;
    }
    finishSweepAndRecord(now);
    return true;
  }

  if (bitmapHasAnyChannel(sweep_passive_bm_)) {
    if (launchAsyncPhase(sweep_passive_bm_, true, now)) {
      sweep_state_ = SweepState::RunningPassive;
      return true;
    }
    sweep_stats_.had_error = true;
  }

  finishSweepAndRecord(now);
  return true;
}

void RadioCore::tickSweep(uint32_t now_ms) {
  if (!isSweepInProgress()) {
    return;
  }

  const AsyncScanPoll poll = radio_.pollScanAsync();
  if (poll == AsyncScanPoll::Pending) {
    if ((now_ms - sweep_phase_start_ms_) >= kAsyncScanPhaseTimeoutMs) {
      radio_.abortScanAsync();
      sweep_stats_.had_error = true;
      advanceAfterPhaseComplete(now_ms);
    }
    return;
  }

  if (poll == AsyncScanPoll::Completed) {
    const int n = radio_.collectScanAsync(
        scratch_buf_, sizeof(scratch_buf_) / sizeof(scratch_buf_[0]));
    const uint32_t collected_ms = sys_.millisNow();
    ingestPhaseObservations(n, sweep_phase_start_ms_, collected_ms, sweep_stats_, sweep_seen_slot_);
    advanceAfterPhaseComplete(now_ms);
    return;
  }

  // AsyncScanPoll::Failed or unexpected Idle while sweep is active
  radio_.abortScanAsync();
  sweep_stats_.had_error = true;
  advanceAfterPhaseComplete(now_ms);
}

bool RadioCore::isSweepInProgress() const {
  return sweep_state_ == SweepState::RunningActive ||
         sweep_state_ == SweepState::RunningPassive ||
         sweep_state_ == SweepState::RecalActive ||
         sweep_state_ == SweepState::RecalPassive;
}

void RadioCore::abortSweep() {
  if (sweep_state_ == SweepState::Idle) {
    return;
  }
  if (isSweepInProgress()) {
    radio_.abortScanAsync();
  }
  sweep_state_ = SweepState::Idle;
  sweep_owner_ = ProtocolId::None;
}

void RadioCore::abortSweepByOwner(ProtocolId owner) {
  if (sweep_state_ != SweepState::Idle && sweep_owner_ == owner) {
    abortSweep();
  }
}

bool RadioCore::consumeSweepResult(ProtocolId owner, SweepStats* out_stats) {
  if (sweep_state_ != SweepState::Completed || sweep_owner_ != owner) {
    return false;
  }
  if (out_stats) {
    *out_stats = sweep_stats_;
  }
  sweep_state_ = SweepState::Idle;
  sweep_owner_ = ProtocolId::None;
  return true;
}

SweepStats RadioCore::runSweep(const ChannelBitmap& requested,
                               uint16_t active_min_ms,
                               uint16_t active_max_ms,
                               uint16_t passive_ms,
                               bool show_hidden,
                               bool force_passive_all) {
  abortSweep();
  if (promiscuous_active_) {
    radio_.setPromiscuous(false, 0U);
    promiscuous_active_ = false;
  }
  SweepStats stats;
  memset(&stats, 0, sizeof(stats));

  if (!ensureRadioAwake()) {
    stats.had_error = true;
    return stats;
  }

  ChannelBitmap active_bm;
  ChannelBitmap passive_bm;
  splitActivePassive(requested, country_, active_bm, passive_bm);
  if (force_passive_all) {
    const uint16_t merged_2g = static_cast<uint16_t>(
        (bitmapHas2g(active_bm) ? (active_bm.ghz_2_channels & 0x7FFEU) : 0U) |
        (bitmapHas2g(passive_bm) ? (passive_bm.ghz_2_channels & 0x7FFEU) : 0U));
    const uint32_t merged_5g =
        (bitmapHas5g(active_bm) ? (active_bm.ghz_5_channels & 0x1FFFFFFEU) : 0UL) |
        (bitmapHas5g(passive_bm) ? (passive_bm.ghz_5_channels & 0x1FFFFFFEU) : 0UL);
    active_bm.ghz_2_channels  = 0x0001U;
    active_bm.ghz_5_channels  = 0x00000001UL;
    passive_bm.ghz_2_channels = merged_2g ? merged_2g : 0x0001U;
    passive_bm.ghz_5_channels = merged_5g ? merged_5g : 0x00000001UL;
  }

  const uint32_t t0 = sys_.millisNow();

  bool seen_slot[kC5cApTableCapacity];
  memset(seen_slot, 0, sizeof(seen_slot));

  auto run_phase = [&](const ChannelBitmap& bm, bool passive) {
    if (!bitmapHasAnyChannel(bm)) {
      return;
    }
    ScanRequest req;
    req.bitmap = bm;
    req.passive = passive;
    req.active_min_ms = active_min_ms;
    req.active_max_ms = active_max_ms;
    req.passive_ms = passive_ms;
    req.show_hidden = show_hidden;

    const uint32_t phase_start = sys_.millisNow();
    const int n = radio_.scanBitmap(req, scratch_buf_, sizeof(scratch_buf_) / sizeof(scratch_buf_[0]));
    const uint32_t phase_end = sys_.millisNow();
    ingestPhaseObservations(n, phase_start, phase_end, stats, seen_slot);
  };

  run_phase(active_bm, false);
  run_phase(passive_bm, true);

  if (stats.observed_count > 0U) {
    ever_observed_ap_ = true;
  }

  // One-shot boot RF calibration self-heal:
  // Trigger ONLY if this sweep covered BOTH 2.4G and 5G channels cleanly (no radio error),
  // returned 0 APs, no AP has ever been observed since boot, and we have not attempted yet.
  // Never calls esp_restart() mid-sweep so active USB-CDC / workbench sessions stay connected.
  const bool swept_dual_band =
      (bitmapHas2g(active_bm) || bitmapHas2g(passive_bm)) &&
      (bitmapHas5g(active_bm) || bitmapHas5g(passive_bm));
  if (swept_dual_band &&
      !stats.had_error &&
      stats.observed_count == 0U &&
      !ever_observed_ap_ &&
      !rf_recal_attempted_) {
    rf_recal_attempted_ = true;
    if (!setRadioPower(false)) {
      rf_recal_state_ = RfRecalState::EraseError;
      stats.had_error = true;
    } else if (!radio_.erasePhyCalData()) {
      rf_recal_state_ = RfRecalState::EraseError;
      if (!setRadioPower(true)) {
        stats.had_error = true;
      }
    } else if (!setRadioPower(true)) {
      rf_recal_state_ = RfRecalState::PendingReboot;
      stats.had_error = true;
    } else {
      memset(seen_slot, 0, sizeof(seen_slot));
      stats.observed_count = 0;
      stats.updated_count = 0;
      stats.had_error = false;
      run_phase(active_bm, false);
      run_phase(passive_bm, true);
      if (stats.observed_count > 0U) {
        ever_observed_ap_ = true;
        rf_recal_state_ = RfRecalState::Recovered;
      } else {
        rf_recal_state_ = RfRecalState::PendingReboot;
      }
    }
  }

  const uint32_t t1 = sys_.millisNow();
  stats.sweep_duration_ms = t1 - t0;
  total_sweeps_++;
  last_sweep_ms_ = stats.sweep_duration_ms;
  return stats;
}

int RadioCore::upsertObservation(const RawApObservation& obs, bool* out_is_new) {
  if (obs.channel == 0) {
    return -1;
  }

  // 1. Existing BSSID match
  int empty_idx = -1;
  int lru_idx = 0;
  uint32_t oldest_age = 0;
  const uint32_t now = (obs.seen_ms != 0U) ? obs.seen_ms : sys_.millisNow();

  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    if (table_[i].used) {
      if (memcmp(table_[i].bssid, obs.bssid, 6) == 0) {
        ApRecord& rec = table_[i];
        intervals_[i] = {0U, UINT32_MAX};
        if (obs.ssid_len > 0 || rec.ssid_len == 0) {
          const uint8_t slen = (obs.ssid_len > 32) ? 32 : obs.ssid_len;
          memcpy(rec.ssid, obs.ssid, slen);
          if (slen < 32) {
            memset(rec.ssid + slen, 0, 32 - slen);
          }
          rec.ssid_len = slen;
        }
        rec.channel = obs.channel;
        rec.rssi = obs.rssi;
        if (obs.rssi > rec.strongest_rssi) rec.strongest_rssi = obs.rssi;
        if (obs.rssi < rec.weakest_rssi) rec.weakest_rssi = obs.rssi;
        rec.auth = obs.auth;
        rec.pairwise_cipher = obs.pairwise_cipher;
        rec.group_cipher = obs.group_cipher;
        rec.flags = obs.flags;
        rec.last_seen_ms = now;
        ever_observed_ap_ = true;
        if (out_is_new) *out_is_new = false;
        return static_cast<int>(i);
      }
      // Pure physical LRU eviction based solely on last_seen_ms (zero protocol state)
      const uint32_t ref_ts = table_[i].last_seen_ms;
      const uint32_t delta = now - ref_ts;
      const uint32_t age = (delta < 0x80000000UL) ? delta : 0UL;
      if (age >= oldest_age) {
        oldest_age = age;
        lru_idx = static_cast<int>(i);
      }
    } else if (empty_idx < 0) {
      empty_idx = static_cast<int>(i);
    }
  }

  const int target = (empty_idx >= 0) ? empty_idx : lru_idx;
  ApRecord& rec = table_[target];
  intervals_[target] = {0U, UINT32_MAX};
  memset(&rec, 0, sizeof(rec));
  rec.used = true;
  rec.generation = allocGeneration();
  memcpy(rec.bssid, obs.bssid, 6);
  const uint8_t slen = (obs.ssid_len > 32) ? 32 : obs.ssid_len;
  memcpy(rec.ssid, obs.ssid, slen);
  rec.ssid_len = slen;
  rec.channel = obs.channel;
  rec.rssi = obs.rssi;
  rec.strongest_rssi = obs.rssi;
  rec.weakest_rssi = obs.rssi;
  rec.auth = obs.auth;
  rec.pairwise_cipher = obs.pairwise_cipher;
  rec.group_cipher = obs.group_cipher;
  rec.flags = obs.flags;
  rec.first_seen_ms = now;
  rec.last_seen_ms = now;
  networks_added_total_++;
  ever_observed_ap_ = true;
  if (out_is_new) *out_is_new = true;
  return target;
}

size_t RadioCore::apCount() const {
  size_t c = 0;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    if (table_[i].used) {
      c++;
    }
  }
  return c;
}

uint16_t RadioCore::countOnChannel(uint8_t ch) const {
  uint16_t c = 0;
  for (size_t i = 0; i < kC5cApTableCapacity; ++i) {
    if (table_[i].used && table_[i].channel == ch) {
      c++;
    }
  }
  return c;
}

bool RadioCore::sendEvilApBroadcast(const uint8_t peer_mac[6],
                                    uint8_t home_ch,
                                    const ApRecord& ap,
                                    int32_t board_id) {
  if (espnow_paused_) {
    return false;
  }
  abortSweep();
  if (!ensureRadioAwake()) {
    return false;
  }
  if (promiscuous_active_) {
    radio_.setPromiscuous(false, 0U);
    promiscuous_active_ = false;
  }
  EvilStructMessage msg;
  memset(&msg, 0, sizeof(msg));
  formatMacUpper(ap.bssid, msg.bssid);
  const size_t copy_len = (ap.ssid_len < sizeof(msg.ssid) - 1U) ? ap.ssid_len : (sizeof(msg.ssid) - 1U);
  for (size_t i = 0; i < copy_len; ++i) {
    const uint8_t ch = ap.ssid[i];
    msg.ssid[i] = (ch >= 0x20 && ch <= 0x7E) ? static_cast<char>(ch) : ' ';
  }
  msg.ssid[copy_len] = '\0';
  snprintf(msg.encryptionType, sizeof(msg.encryptionType), "%s", authToEvilName(ap.auth));
  msg.channel = static_cast<int32_t>(ap.channel);
  msg.rssi = static_cast<int32_t>(ap.rssi);
  msg.boardID = board_id;
  return radio_.espNowSendAp(peer_mac, home_ch, msg);
}

void RadioCore::setPromiscuous(bool enable, uint8_t ch) {
  if (enable) {
    abortSweep();
    if (!ensureRadioAwake()) {
      promiscuous_active_ = false;
      return;
    }
    radio_.setPromiscuous(true, ch);
    promiscuous_active_ = true;
    return;
  }
  promiscuous_active_ = false;
  if (radio_enabled_) {
    radio_.setPromiscuous(false, ch);
  }
}

void RadioCore::setPromiscuousDataEapol(bool enable) {
  radio_.setPromiscuousDataEapol(enable);
}

void RadioCore::setPromiscuousCallback(PromiscuousCallback cb, void* ctx) {
  radio_.setPromiscuousCallback(cb, ctx);
}

size_t RadioCore::drainPromiscuousFrames(size_t max_frames) {
  return radio_.drainPromiscuousFrames(max_frames);
}

bool RadioCore::transmitRaw80211(uint8_t ch,
                                 const uint8_t* frame,
                                 size_t len,
                                 bool en_sys_seq) {
#if C5C_ENABLE_RESEARCH_TX
  if (!isTxAllowedChannel(ch, country_)) {
    return false;
  }
  if (!validateRawTxFrameHeader(frame, len)) {
    return false;
  }
  if (isSweepInProgress()) {
    abortSweep();
  }
  if (!ensureRadioAwake()) {
    return false;
  }
  // Always enforce en_sys_seq = true per ESP-IDF esp_wifi_80211_tx guidance
  (void)en_sys_seq;
  return radio_.transmitRaw80211(ch, frame, len, true);
#else
  (void)ch;
  (void)frame;
  (void)len;
  (void)en_sys_seq;
  return false;
#endif
}

uint8_t mapBleAdvEventTypeToFlags(uint8_t hci_evtype) {
  // PROTOCOL.md line 41: bit0 connectable, bit1 scannable, bit2 scan response.
  // Scan response reports bits 1 and 2 set, with bit 0 strictly 0.
  switch (hci_evtype) {
    case kBleAdvEvtInd:
      return static_cast<uint8_t>(kBleFlagConnectable | kBleFlagScannable);
    case kBleAdvEvtDirInd:
      return kBleFlagConnectable;
    case kBleAdvEvtScanInd:
      return kBleFlagScannable;
    case kBleAdvEvtNonconnInd:
      return 0x00U;
    case kBleAdvEvtScanRsp:
      return static_cast<uint8_t>(kBleFlagScannable | kBleFlagScanResponse);
    default:
      return 0x00U;
  }
}

void parseBleAdvertisingData(const uint8_t* data, size_t data_len, RawBleObservation* out_obs) {
  if (!out_obs) {
    return;
  }
  out_obs->has_mfg_id = false;
  out_obs->mfg_id = 0U;
  out_obs->name_len = 0U;
  if (!data || data_len == 0U) {
    return;
  }

  bool has_complete_name = false;
  size_t pos = 0U;
  while (pos < data_len) {
    const uint8_t field_len = data[pos];
    if (field_len == 0U) {
      break;  // Core Spec zero padding terminates AD structures
    }
    const size_t total_len = 1U + static_cast<size_t>(field_len);
    if (total_len > (data_len - pos)) {
      break;  // Malformed truncated AD element; stop safely without OOB read
    }
    const uint8_t ad_type = data[pos + 1U];
    const uint8_t* payload = data + pos + 2U;
    const size_t payload_len = static_cast<size_t>(field_len) - 1U;

    if (ad_type == 0xFFU) {
      if (!out_obs->has_mfg_id && payload_len >= 2U) {
        out_obs->mfg_id = static_cast<uint16_t>(payload[0]) |
                          static_cast<uint16_t>(static_cast<uint16_t>(payload[1]) << 8U);
        out_obs->has_mfg_id = true;
      }
    } else if (ad_type == 0x09U) {
      if (!has_complete_name && payload_len > 0U) {
        const size_t copy_len = (payload_len < kBleMaxNameBytes) ? payload_len : kBleMaxNameBytes;
        memcpy(out_obs->name, payload, copy_len);
        out_obs->name_len = static_cast<uint8_t>(copy_len);
        has_complete_name = true;
      }
    } else if (ad_type == 0x08U) {
      if (!has_complete_name && out_obs->name_len == 0U && payload_len > 0U) {
        const size_t copy_len = (payload_len < kBleMaxNameBytes) ? payload_len : kBleMaxNameBytes;
        memcpy(out_obs->name, payload, copy_len);
        out_obs->name_len = static_cast<uint8_t>(copy_len);
      }
    }
    pos += total_len;
  }
}

bool RadioCore::supportsBleObserver() const {
  return radio_.supportsBleObserver();
}

bool RadioCore::startBleObserver() {
  return radio_.startBleObserver();
}

void RadioCore::stopBleObserver() {
  radio_.stopBleObserver();
}

bool RadioCore::isBleObserverActive() const {
  return radio_.isBleObserverActive();
}

bool RadioCore::startBleScanWindow(uint16_t duration_ms) {
  return radio_.startBleScanWindow(duration_ms);
}

bool RadioCore::isBleScanWindowPending() const {
  return radio_.isBleScanWindowPending();
}

void RadioCore::cancelBleScanWindow() {
  radio_.cancelBleScanWindow();
}

size_t RadioCore::drainBleObservations(RawBleObservation* out_buf, size_t max_count) {
  return radio_.drainBleObservations(out_buf, max_count);
}

}  // namespace c5c
