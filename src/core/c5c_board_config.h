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

// SYNC-2W v4 hardware half-duplex (GPSPI2 Mode 1 + PCNT boundary + zero-contention static handshake)
static constexpr uint8_t  kC5cSync2wProtoVer           = 4U;
static constexpr uint8_t  kC5cSync2wUplinkMagic        = 0xA5U;
static constexpr uint8_t  kC5cSync2wDownlinkMagic      = 0x5AU;
static constexpr uint8_t  kC5cSync2wExitTokenMagicSeq  = 0x15U;
static constexpr size_t   kC5cSync2wFrameBytes         = 64U;   // Physical GPSPI2 W0..W15 buffer (B63=0x00)
static constexpr size_t   kC5cSync2wUplinkWireBytes    = 63U;   // 5B hdr + 56B payload + 2B CRC16 (504b + 1b BUSY=0 = 505 clk)
static constexpr size_t   kC5cSync2wMaxTxPayload       = 56U;
static constexpr size_t   kC5cSync2wTokenBytes         = 2U;    // 16 clocks: B0=(op<<5)|(seq&0x1F), B1=(crc7<<1)|1
static constexpr size_t   kC5cSync2wGrantBytes         = 2U;    // 17 clocks: B0=0x40|(rdy<<5)|(seq&0x1F), B1=~B0, B2.7=0
static constexpr size_t   kC5cSync2wDownlinkWireBytes  = 63U;   // 3B hdr + 57B payload + 2B CRC16 + 1B tail (W15.B63 untouched)
static constexpr size_t   kC5cSync2wMaxDlPayload       = 57U;
static constexpr int      kC5cSync2wUplinkClocks       = 505;
static constexpr int      kC5cSync2wTokenClocks        = 16;
static constexpr int      kC5cSync2wGrantClocks        = 17;
static constexpr int      kC5cSync2wDownlinkClocks     = 504;
static constexpr size_t   kC5cSync2wTxRingCap          = 2048U; // Power-of-two static TX ring (0 heap)
static constexpr size_t   kC5cSync2wRxRingCap          = 512U;  // Power-of-two static RX ring (0 heap)
static constexpr uint32_t kC5cSync2wWatchdogMs         = 30000U;
static constexpr uint32_t kC5cSync2wIntraFrameResyncMs = 250U;
static constexpr uint32_t kC5cSync2wPcntFilterCycles   = 3U;    // 3 APB cycles @ 40 MHz = 75 ns digital glitch filter
