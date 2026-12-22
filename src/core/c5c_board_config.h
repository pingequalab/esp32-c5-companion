#pragma once

#include <stddef.h>
#include <stdint.h>

// Auto-generated board pins, hardware identity, and brand configuration
#include "c5c_board_config_gen.h"

// Compile-time protocol feature switches (default: all 5 lightweight zero-collision protocols ON)
#ifndef C5C_ENABLE_PROTO_EVIL
#define C5C_ENABLE_PROTO_EVIL 1
#endif

#ifndef C5C_ENABLE_PROTO_QM
#define C5C_ENABLE_PROTO_QM 1
#endif

#ifndef C5C_ENABLE_PROTO_PORKCHOP
#define C5C_ENABLE_PROTO_PORKCHOP 1
#endif

#ifndef C5C_ENABLE_PROTO_C5P
#define C5C_ENABLE_PROTO_C5P 1
#endif

#ifndef C5C_ENABLE_PROTO_MARAUDER
#define C5C_ENABLE_PROTO_MARAUDER 1
#endif

// Controlled non-DFS 802.11 raw TX support for C5+ v2.0 (default 1 = full-feature OSS build;
// pass -DC5C_ENABLE_RESEARCH_TX=0 to physically strip 0xE0..0xEF & esp_wifi_80211_tx()).
// DFS channels (52..144) and passive-only channels (12..14, 169..177) are ALWAYS locked out.
#ifndef C5C_ENABLE_RESEARCH_TX
#define C5C_ENABLE_RESEARCH_TX 1
#endif

// Fallback guard if a custom board config omits C5C_QM_LOCK_LED_NONE
#ifndef C5C_QM_LOCK_LED_NONE
#define C5C_QM_LOCK_LED_NONE 0
#endif

// Hard architectural limits (zero dynamic heap allocation)
static constexpr uint16_t kC5cMaxLineBytes          = 240;
static constexpr uint16_t kC5cApTableCapacity       = 256;
static constexpr uint8_t  kC5cMaxChannels           = 64;
static constexpr uint8_t  kC5cMaxPorts              = 4;
static constexpr uint8_t  kC5cMaxProtocols          = 12;
static constexpr size_t   kC5cSessionPoolBytes      = 32768U;
static constexpr size_t   kC5cQmWifiDedupSlots      = 2048U;
static constexpr size_t   kC5cQmBleDedupSlots       = 512U;
static constexpr uint32_t kC5cUartIdleQuietMs       = 30000U;
static constexpr uint32_t kC5cUartDefaultBaud       = 115200U;
static constexpr uint32_t kC5cUartMinBaud           = 9600U;
static constexpr uint32_t kC5cUartMaxBaud           = 2000000U;
static constexpr size_t   kC5cPromiscDrainBurst     = 16U;
static constexpr uint32_t kC5cRadioIdleOffMs        = 5000U;
static constexpr uint32_t kC5cQmHostTimeoutMs       = 30000U;
static constexpr uint32_t kC5cQmStatusIntervalMs    = 2000U;
static constexpr uint32_t kC5cQmHelloIdleMs         = 10000U;
static constexpr uint32_t kC5cQmHelloRunMs          = 30000U;
static constexpr uint32_t kC5cQmReReportMs          = 30000U;
static constexpr int8_t   kC5cQmWeakFloorDbm        = -92;

// C5+ v2.0 binary session & safety guard timings
static constexpr uint32_t kC5pV2BaudVerifyTimeoutMs = 250U;
static constexpr uint32_t kC5pV2HeartbeatIntervalMs = 500U;
static constexpr uint32_t kC5pV2HeartbeatTimeoutMs  = 1500U;
static constexpr uint32_t kC5pV2SpecHistIntervalMs  = 100U;
static constexpr uint8_t  kC5pV2MaxFrmErrs          = 8U;
static constexpr uint32_t kC5pV2TxMaxLeaseMs        = 3000U;
static constexpr uint8_t  kC5pV2TxMaxFps            = 20U;

// SYNC-2W v3 protocol-agnostic two-wire synchronous transport timings & static bounds
static constexpr uint8_t  kC5cSync2wProtoVer        = 3U;
static constexpr uint8_t  kC5cSync2wUplinkMagic     = 0xA5U;
static constexpr uint8_t  kC5cSync2wEmptyMagic      = 0x00U;
static constexpr uint8_t  kC5cSync2wDownlinkMagic   = 0x5AU;
static constexpr size_t   kC5cSync2wFrameBytes      = 64U;   // Max uplink physical buffer W0..W15
static constexpr size_t   kC5cSync2wMinUplinkBytes  = 7U;    // 5B header + 0B payload + 2B trailing CRC16
static constexpr size_t   kC5cSync2wMaxTxPayload    = 57U;
static constexpr size_t   kC5cSync2wMaxDlPayload    = 64U;
static constexpr size_t   kC5cSync2wMaxDlFrameBytes = 69U;   // 1(magic)+1(seq)+1(len)+64+2(crc16)
static constexpr size_t   kC5cSync2wTxRingCap       = 2048U; // Power-of-two static TX ring (0 heap)
static constexpr size_t   kC5cSync2wRxRingCap       = 512U;  // Power-of-two static RX ring (0 heap)
static constexpr uint32_t kC5cSync2wWatchdogMs      = 30000U;
static constexpr uint32_t kC5cSync2wClkMaxUs        = 55U;
static constexpr uint32_t kC5cSync2wAckMinUs        = 75U;
static constexpr uint32_t kC5cSync2wAckMaxUs        = 240U;
static constexpr uint32_t kC5cSync2wAckDataGapMinUs = 12U;
static constexpr uint32_t kC5cSync2wAckDataGapMaxUs = 250U;
static constexpr uint32_t kC5cSync2wCommitMinUs     = 160U;
static constexpr uint32_t kC5cSync2wCommitMaxUs     = 340U;
static constexpr uint32_t kC5cSync2wEnterDlMinUs    = 380U;
static constexpr uint32_t kC5cSync2wEnterDlMaxUs    = 650U;
static constexpr uint32_t kC5cSync2wNakMinUs        = 800U;
static constexpr uint32_t kC5cSync2wNakMaxUs        = 1500U;
static constexpr uint32_t kC5cSync2wExitMinUs       = 3000U;
static constexpr uint8_t  kC5cSync2wExitPulseCount  = 3U;
static constexpr uint32_t kC5cSync2wExitGapMinUs    = 40U;
static constexpr uint32_t kC5cSync2wExitGapMaxUs    = 2000U;
static constexpr uint32_t kC5cSync2wDlBit0MinUs     = 2U;
static constexpr uint32_t kC5cSync2wDlBit0MaxUs     = 22U;
static constexpr uint32_t kC5cSync2wDlBit1MinUs     = 26U;
static constexpr uint32_t kC5cSync2wDlBit1MaxUs     = 115U;
