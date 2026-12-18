// host-test stub for main/hw_config.h: only the feature macros the firmware
// sources under test read. The real header is per-variant and pulls in the
// ESP-IDF pin/ADC/SPI headers, which the host build has no use for.
#pragma once
#include "can.h"

// The two-bus boards carry a second controller (MCP2515 on the prototype,
// MCP2518FD on the EB-FD); the v300 does not. Host builds derive the feature
// macros from the same knob CAN_BUS_COUNT uses, and a per-board test build
// can override them.
// `#ifndef` so a single-bus binary or the EB-FD test build can override them.
#ifndef HW_HAS_MCP2515
#define HW_HAS_MCP2515 (CAN_BUS_COUNT > 1)
#endif

#ifndef HW_HAS_CAR_ON_SENSE
#define HW_HAS_CAR_ON_SENSE (CAN_BUS_COUNT > 1)
#endif

#ifndef HARDWARE_VERSION
#define HARDWARE_VERSION "custom"
#endif

#ifndef FS_MOUNT_POINT
#define FS_MOUNT_POINT "/littlefs"
#endif

#ifndef LED_ON
#define LED_ON 0
#define LED_OFF 1
#endif
