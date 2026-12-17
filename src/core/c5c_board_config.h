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

// Hard architectural limits (zero dynamic heap allocation)
static constexpr uint16_t kC5cMaxLineBytes        = 240;
static constexpr uint16_t kC5cApTableCapacity     = 256;
static constexpr uint8_t  kC5cMaxChannels         = 64;
static constexpr uint8_t  kC5cMaxPorts            = 4;
static constexpr uint8_t  kC5cMaxProtocols        = 12;
static constexpr uint16_t kC5cSessionPoolBytes    = 4096;
static constexpr uint32_t kC5cUartIdleQuietMs     = 30000U;
static constexpr uint32_t kC5cUartDefaultBaud     = 115200U;
static constexpr uint32_t kC5cUartMinBaud         = 9600U;
static constexpr uint32_t kC5cUartMaxBaud         = 2000000U;
static constexpr size_t   kC5cPromiscDrainBurst   = 16U;
static constexpr uint32_t kC5cRadioIdleOffMs      = 5000U;
static constexpr uint32_t kC5cQmHostTimeoutMs     = 30000U;
static constexpr uint32_t kC5cQmStatusIntervalMs  = 2000U;
static constexpr uint32_t kC5cQmHelloIdleMs       = 10000U;
static constexpr uint32_t kC5cQmHelloRunMs        = 30000U;
static constexpr uint32_t kC5cQmReReportMs        = 30000U;
static constexpr int8_t   kC5cQmWeakFloorDbm      = -92;
