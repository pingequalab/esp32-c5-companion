// AUTO-GENERATED FILE — DO NOT EDIT DIRECTLY.
// Source of truth: boards/version.json & boards/*.json
// Regenerate with: python3 scripts/gen_boards.py
#pragma once

#ifndef C5C_FW_VERSION
#define C5C_FW_VERSION "0.4.0-rc"
#endif

#ifndef C5C_NVS_SCHEMA_VER
#define C5C_NVS_SCHEMA_VER 2
#endif

// LED driver kind constants
#define C5C_LED_KIND_NONE   0
#define C5C_LED_KIND_GPIO   1
#define C5C_LED_KIND_WS2812 2

#ifndef C5C_BRAND_SCOUT_CAP
#define C5C_BRAND_SCOUT_CAP 0
#endif

// Legacy board-macro + brand-flag compatibility bridge -> canonical C5C_TARGET_*
#if !defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP) && \
    !defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP) && \
    !defined(C5C_TARGET_ESP32_C5_DEVKITC_1) && \
    !defined(C5C_TARGET_SEEED_XIAO_ESP32C5) && \
    !defined(C5C_TARGET_WAVESHARE_C5_WIFI6_KIT) && \
    !defined(C5C_TARGET_VALLEYTECH_PALPACK)
  #if ((defined(C5C_BOARD_CARDPUTER_ADV_EXT_CAP) ? 1 : 0) + \
      (defined(C5C_BOARD_ESP32_C5_DEVKITC_1) ? 1 : 0) + \
      (defined(C5C_BOARD_SEEED_XIAO_ESP32C5) ? 1 : 0) + \
      (defined(C5C_BOARD_VALLEYTECH_PALPACK) ? 1 : 0) + \
      (defined(C5C_BOARD_WAVESHARE_C5_WIFI6_KIT) ? 1 : 0)) > 1
    #error "At most one legacy C5C_BOARD_* macro may be defined"
  #endif
  #if defined(C5C_BOARD_CARDPUTER_ADV_EXT_CAP) && C5C_BRAND_SCOUT_CAP
    #define C5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP 1
  #elif defined(C5C_BOARD_CARDPUTER_ADV_EXT_CAP)
    #define C5C_TARGET_CARDPUTER_ADV_EXT_CAP 1
  #elif defined(C5C_BOARD_ESP32_C5_DEVKITC_1)
    #define C5C_TARGET_ESP32_C5_DEVKITC_1 1
  #elif defined(C5C_BOARD_SEEED_XIAO_ESP32C5)
    #define C5C_TARGET_SEEED_XIAO_ESP32C5 1
  #elif defined(C5C_BOARD_VALLEYTECH_PALPACK)
    #define C5C_TARGET_VALLEYTECH_PALPACK 1
  #elif defined(C5C_BOARD_WAVESHARE_C5_WIFI6_KIT)
    #define C5C_TARGET_WAVESHARE_C5_WIFI6_KIT 1
  #elif C5C_BRAND_SCOUT_CAP
    #define C5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP 1
  #else
    #define C5C_TARGET_CARDPUTER_ADV_EXT_CAP 1
  #endif
#endif

// Enforce single-target selection (reject multiple simultaneous C5C_TARGET_* macros)
#if ((defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP) ? 1 : 0) + \
    (defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP) ? 1 : 0) + \
    (defined(C5C_TARGET_ESP32_C5_DEVKITC_1) ? 1 : 0) + \
    (defined(C5C_TARGET_SEEED_XIAO_ESP32C5) ? 1 : 0) + \
    (defined(C5C_TARGET_WAVESHARE_C5_WIFI6_KIT) ? 1 : 0) + \
    (defined(C5C_TARGET_VALLEYTECH_PALPACK) ? 1 : 0)) != 1
  #error "Exactly one C5C_TARGET_* board configuration must be defined"
#endif

#if defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP)
  #define C5C_TARGET_NAME       "cardputer-adv-ext-cap"
  #define C5C_BOARD_SLUG        "cardputer-adv-ext-cap"
  #define C5C_UART1_RX_PIN      6
  #define C5C_UART1_TX_PIN      7
  #define C5C_UART1_QUIET_HIZ   1
  #define C5C_BOOT_BTN_PIN      28
  #define C5C_LED_KIND          C5C_LED_KIND_NONE
  #define C5C_LED_PIN           (-1)
  #define C5C_LED_ACTIVE_LOW    0
  #define C5C_FLASH_MB          4
  #define C5C_PSRAM_MB          0
  #define C5C_IDENT_PREFIX      "C5COMPANION"
  #define C5C_BRAND_NAME        "ESP32-C5 Companion"
  #define C5C_PRODUCT_NAME      "ESP32-C5 Companion"
  #define C5C_DEVICE_ID         "cardputer-adv-ext-cap"
  #define C5C_HARDWARE_NAME     "ESP32-C5-4MB"
  #define C5C_HW_REV            "generic"
  #define C5C_GNSS_PROFILE      "none"
  #define C5C_FLASH_URL         "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_SUPPORT_URL       "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_APP_DESC_NAME     "esp32-c5-companion"
  #define C5C_QM_BOARD_NAME     "c5"
  #define C5C_QM_CAPABILITIES   "wifi24+wifi5+compat+noled"
  #define C5C_QM_LOCK_LED_NONE  1
  #define C5C_PONG_KEY          "fw"
  #define C5C_INFO_FW_KEY       "fwVersion"
  #define C5C_MARAUDER_HINT     "Marauder-Lite is recon-only. Flash dedicated ESP32Marauder firmware for active ops."
  #undef C5C_BRAND_SCOUT_CAP
  #define C5C_BRAND_SCOUT_CAP   0
#elif defined(C5C_TARGET_CARDPUTER_ADV_EXT_CAP_SCOUTCAP)
  #define C5C_TARGET_NAME       "cardputer-adv-ext-cap-scoutcap"
  #define C5C_BOARD_SLUG        "cardputer-adv-ext-cap"
  #define C5C_UART1_RX_PIN      6
  #define C5C_UART1_TX_PIN      7
  #define C5C_UART1_QUIET_HIZ   1
  #define C5C_BOOT_BTN_PIN      28
  #define C5C_LED_KIND          C5C_LED_KIND_NONE
  #define C5C_LED_PIN           (-1)
  #define C5C_LED_ACTIVE_LOW    0
  #define C5C_FLASH_MB          4
  #define C5C_PSRAM_MB          0
  #define C5C_IDENT_PREFIX      "PINGEQUA"
  #define C5C_BRAND_NAME        "PINGEQUA"
  #define C5C_PRODUCT_NAME      "Scout Cap"
  #define C5C_DEVICE_ID         "scout-cap"
  #define C5C_HARDWARE_NAME     "ESP32-C5HF4-4MB"
  #define C5C_HW_REV            "v1.0"
  #define C5C_GNSS_PROFILE      "AT6668_115200"
  #define C5C_FLASH_URL         "https://flash.pingequa.com/devices/scout-cap"
  #define C5C_SUPPORT_URL       "https://www.pingequa.com"
  #define C5C_APP_DESC_NAME     "PINGEQUA-scout-cap"
  #define C5C_QM_BOARD_NAME     "scout-c5"
  #define C5C_QM_CAPABILITIES   "wifi24+wifi5+compat+noled"
  #define C5C_QM_LOCK_LED_NONE  1
  #define C5C_PONG_KEY          "scoutCapFw"
  #define C5C_INFO_FW_KEY       "scoutCapFw"
  #define C5C_MARAUDER_HINT     "Marauder-Lite is recon-only. Flash dedicated firmware at flash.pingequa.com"
  #undef C5C_BRAND_SCOUT_CAP
  #define C5C_BRAND_SCOUT_CAP   1
#elif defined(C5C_TARGET_ESP32_C5_DEVKITC_1)
  #define C5C_TARGET_NAME       "esp32-c5-devkitc-1"
  #define C5C_BOARD_SLUG        "esp32-c5-devkitc-1"
  #define C5C_UART1_RX_PIN      4
  #define C5C_UART1_TX_PIN      5
  #define C5C_UART1_QUIET_HIZ   0
  #define C5C_BOOT_BTN_PIN      28
  #define C5C_LED_KIND          C5C_LED_KIND_WS2812
  #define C5C_LED_PIN           (27)
  #define C5C_LED_ACTIVE_LOW    0
  #define C5C_FLASH_MB          4
  #define C5C_PSRAM_MB          0
  #define C5C_IDENT_PREFIX      "C5COMPANION"
  #define C5C_BRAND_NAME        "ESP32-C5 Companion"
  #define C5C_PRODUCT_NAME      "ESP32-C5 Companion"
  #define C5C_DEVICE_ID         "esp32-c5-devkitc-1"
  #define C5C_HARDWARE_NAME     "ESP32-C5-4MB"
  #define C5C_HW_REV            "generic"
  #define C5C_GNSS_PROFILE      "none"
  #define C5C_FLASH_URL         "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_SUPPORT_URL       "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_APP_DESC_NAME     "esp32-c5-companion"
  #define C5C_QM_BOARD_NAME     "c5"
  #define C5C_QM_CAPABILITIES   "wifi24+wifi5+compat"
  #define C5C_QM_LOCK_LED_NONE  0
  #define C5C_PONG_KEY          "fw"
  #define C5C_INFO_FW_KEY       "fwVersion"
  #define C5C_MARAUDER_HINT     "Marauder-Lite is recon-only. Flash dedicated ESP32Marauder firmware for active ops."
  #undef C5C_BRAND_SCOUT_CAP
  #define C5C_BRAND_SCOUT_CAP   0
#elif defined(C5C_TARGET_SEEED_XIAO_ESP32C5)
  #define C5C_TARGET_NAME       "seeed-xiao-esp32c5"
  #define C5C_BOARD_SLUG        "seeed-xiao-esp32c5"
  #define C5C_UART1_RX_PIN      12
  #define C5C_UART1_TX_PIN      11
  #define C5C_UART1_QUIET_HIZ   0
  #define C5C_BOOT_BTN_PIN      28
  #define C5C_LED_KIND          C5C_LED_KIND_GPIO
  #define C5C_LED_PIN           (27)
  #define C5C_LED_ACTIVE_LOW    1
  #define C5C_FLASH_MB          4
  #define C5C_PSRAM_MB          0
  #define C5C_IDENT_PREFIX      "C5COMPANION"
  #define C5C_BRAND_NAME        "ESP32-C5 Companion"
  #define C5C_PRODUCT_NAME      "ESP32-C5 Companion"
  #define C5C_DEVICE_ID         "seeed-xiao-esp32c5"
  #define C5C_HARDWARE_NAME     "ESP32-C5-4MB"
  #define C5C_HW_REV            "generic"
  #define C5C_GNSS_PROFILE      "none"
  #define C5C_FLASH_URL         "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_SUPPORT_URL       "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_APP_DESC_NAME     "esp32-c5-companion"
  #define C5C_QM_BOARD_NAME     "c5"
  #define C5C_QM_CAPABILITIES   "wifi24+wifi5+compat"
  #define C5C_QM_LOCK_LED_NONE  0
  #define C5C_PONG_KEY          "fw"
  #define C5C_INFO_FW_KEY       "fwVersion"
  #define C5C_MARAUDER_HINT     "Marauder-Lite is recon-only. Flash dedicated ESP32Marauder firmware for active ops."
  #undef C5C_BRAND_SCOUT_CAP
  #define C5C_BRAND_SCOUT_CAP   0
#elif defined(C5C_TARGET_WAVESHARE_C5_WIFI6_KIT)
  #define C5C_TARGET_NAME       "waveshare-c5-wifi6-kit"
  #define C5C_BOARD_SLUG        "waveshare-c5-wifi6-kit"
  #define C5C_UART1_RX_PIN      4
  #define C5C_UART1_TX_PIN      5
  #define C5C_UART1_QUIET_HIZ   0
  #define C5C_BOOT_BTN_PIN      28
  #define C5C_LED_KIND          C5C_LED_KIND_WS2812
  #define C5C_LED_PIN           (27)
  #define C5C_LED_ACTIVE_LOW    0
  #define C5C_FLASH_MB          4
  #define C5C_PSRAM_MB          0
  #define C5C_IDENT_PREFIX      "C5COMPANION"
  #define C5C_BRAND_NAME        "ESP32-C5 Companion"
  #define C5C_PRODUCT_NAME      "ESP32-C5 Companion"
  #define C5C_DEVICE_ID         "waveshare-c5-wifi6-kit"
  #define C5C_HARDWARE_NAME     "ESP32-C5-4MB"
  #define C5C_HW_REV            "generic"
  #define C5C_GNSS_PROFILE      "none"
  #define C5C_FLASH_URL         "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_SUPPORT_URL       "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_APP_DESC_NAME     "esp32-c5-companion"
  #define C5C_QM_BOARD_NAME     "c5"
  #define C5C_QM_CAPABILITIES   "wifi24+wifi5+compat"
  #define C5C_QM_LOCK_LED_NONE  0
  #define C5C_PONG_KEY          "fw"
  #define C5C_INFO_FW_KEY       "fwVersion"
  #define C5C_MARAUDER_HINT     "Marauder-Lite is recon-only. Flash dedicated ESP32Marauder firmware for active ops."
  #undef C5C_BRAND_SCOUT_CAP
  #define C5C_BRAND_SCOUT_CAP   0
#elif defined(C5C_TARGET_VALLEYTECH_PALPACK)
  #define C5C_TARGET_NAME       "valleytech-palpack"
  #define C5C_BOARD_SLUG        "valleytech-palpack"
  #define C5C_UART1_RX_PIN      12
  #define C5C_UART1_TX_PIN      11
  #define C5C_UART1_QUIET_HIZ   1
  #define C5C_BOOT_BTN_PIN      28
  #define C5C_LED_KIND          C5C_LED_KIND_GPIO
  #define C5C_LED_PIN           (27)
  #define C5C_LED_ACTIVE_LOW    1
  #define C5C_FLASH_MB          4
  #define C5C_PSRAM_MB          0
  #define C5C_IDENT_PREFIX      "C5COMPANION"
  #define C5C_BRAND_NAME        "ValleyTech"
  #define C5C_PRODUCT_NAME      "PALPack"
  #define C5C_DEVICE_ID         "palpack"
  #define C5C_HARDWARE_NAME     "ESP32-C5-4MB"
  #define C5C_HW_REV            "generic"
  #define C5C_GNSS_PROFILE      "none"
  #define C5C_FLASH_URL         "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_SUPPORT_URL       "https://github.com/pingequalab/esp32-c5-companion"
  #define C5C_APP_DESC_NAME     "c5c-valleytech-palpack"
  #define C5C_QM_BOARD_NAME     "c5"
  #define C5C_QM_CAPABILITIES   "wifi24+wifi5+compat"
  #define C5C_QM_LOCK_LED_NONE  0
  #define C5C_PONG_KEY          "fw"
  #define C5C_INFO_FW_KEY       "fwVersion"
  #define C5C_MARAUDER_HINT     "Marauder-Lite is recon-only. Flash dedicated ESP32Marauder firmware for active ops."
  #undef C5C_BRAND_SCOUT_CAP
  #define C5C_BRAND_SCOUT_CAP   0
#else
  #error "No valid C5C_TARGET_* board configuration selected"
#endif
