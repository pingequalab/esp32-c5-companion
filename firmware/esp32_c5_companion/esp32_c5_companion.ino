/*---------------------------------------------------------------------
  ESP32-C5 Companion Firmware (MIT License)
  Multi-protocol dual-band (2.4 GHz + 5 GHz) Wi-Fi companion for ESP32-C5
  Protocols: Evil V2 + Quartermaster v1 wired + M5PORKCHOP + C5+ + Marauder-Lite
---------------------------------------------------------------------*/

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <c5_companion.h>

// Keep build option marker embedded for binary artifact verification (anchored against --gc-sections)
static const char kBuildMarker[] =
    "ESP32C5Companion|CDCOnBoot=cdc|PartitionScheme=huge_app|board=" C5C_BOARD_SLUG "|fw=" C5C_FW_VERSION;

static c5c::Esp32C5Hal g_hal;
static c5c::CompanionEngine g_engine(g_hal, g_hal, g_hal, &g_hal);

void setup() {
  asm volatile("" : : "r"(kBuildMarker));
  g_hal.begin();
  g_engine.begin();
}

void loop() {
  uint32_t rx_errs = g_hal.consumePortRxErrorCount(c5c::kPortUart1);
  for (uint32_t i = 0; i < rx_errs && i < 16U; ++i) {
    g_engine.notifyPortHardwareError(c5c::kPortUart1);
  }

  int b = -1;
  while ((b = g_hal.readPortByte(c5c::kPortUsb)) >= 0) {
    g_engine.feedByte(c5c::kPortUsb, static_cast<uint8_t>(b));
  }
  while ((b = g_hal.readPortByte(c5c::kPortUart1)) >= 0) {
    uint32_t mid_errs = g_hal.consumePortRxErrorCount(c5c::kPortUart1);
    if (mid_errs > 0U) {
      for (uint32_t i = 0; i < mid_errs && i < 16U; ++i) {
        g_engine.notifyPortHardwareError(c5c::kPortUart1);
      }
      // Drop the byte associated with this framing/parity error instead of feeding corrupt data
      continue;
    }
    g_engine.feedByte(c5c::kPortUart1, static_cast<uint8_t>(b));
  }

  g_hal.pollBootButtonReset();
  g_hal.pollLedIdent();
  g_engine.tick();
  delay(2);
}
