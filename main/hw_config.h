 /* This file is part of the WiCAN project.
 *
 * Copyright (C) 2022  Meatpi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#ifndef GW_CONFIG_h
#define GW_CONFIG_h

#include "esp_err.h"
#include "hal/adc_types.h"
#include "hal/spi_types.h"

// This header is the only place that uses HARDWARE_VER.
// Then, in each HARDWARE_VER block, we define the pin mapping
// and feature macros (HW_HAS_*, CAN_BUS_COUNT, VBAT_*, etc)
// that are actually used by the .c files.

#define FS_MOUNT_POINT              "/littlefs"

// Bus 0 and the classic CAN defaults use the CiA 87.5% sample point.
#define CAN_SAMPLE_POINT_PERMILL    875
// Bus 1 on the EB-FD sits on the vehicle's 500 kbit/s / 2 Mbit/s CAN FD bus.
// The car uses an 80% sample point in both phases; 87.5% makes every FD frame
// a receive error on this bus. The setting is applied only while CAN-FD is
// enabled; classic CAN on bus 1 keeps the normal 87.5% sample point.
#define CAN_FD_SAMPLE_POINT_PERMILL 800

#if HARDWARE_VER == WICAN_PROTO || HARDWARE_VER == WICAN_EB_FD

// ---- Proto / EB-FD: ESP32-S3-WROOM-1 N16R8, two CAN buses, no STN chip. ---- //
// These values come essentially verbatim from the hwconfig.h/main.c
// in Ali's provided test firmwares.

#define CAN_BUS_COUNT                2

// -- Bus 0: TWAI controller on ESP -> SN65HVD233 (EB-FD U2) -- //

#define TX_GPIO_NUM                 2
#define RX_GPIO_NUM                 1

// Indicates whether the hardware has a second voltage divider
// to read a second (hot-when-car-on) power pin.
#define HW_HAS_CAR_ON_SENSE          1
// GPIO5 (ADC1 ch4) reads the voltage on harness "PWR_12V_7"
// which is MODULE5 power, i.e. hot in on or start
// V_CAR_ON sense: R1=62K, R2=6.2K divider (x11) to ADC1 ch4
// V_CAR_ON = VBAT or 0 in steady state
#define V_CAR_ON_ADC_CHANNEL        ADC_CHANNEL_4
// These are not used as they're identical to VBAT_* from here (uncomment and update usages if this changes)
// #define V_CAR_ON_ADC_ATTEN               ADC_ATTEN_DB_6
// #define V_CAR_ON_DIVIDER_R1_OHM          62000
// #define V_CAR_ON_DIVIDER_R2_OHM          6200
// // volts = pin_mV * NUM / (DEN * 1000)
// #define V_CAR_ON_SCALE_NUM               (V_CAR_ON_DIVIDER_R1_OHM + V_CAR_ON_DIVIDER_R2_OHM)
// #define V_CAR_ON_SCALE_DEN               V_CAR_ON_DIVIDER_R2_OHM
// // TODO(ejones): 0.0 is a guess. V300 uses an empirical +0.2V fudge; we should
// // calibrate this based on ground truth measurements from another device
// #define V_CAR_ON_READ_OFFSET_V           0.0f

#if HARDWARE_VER == WICAN_PROTO

// As per Ali, transceiver standby (RS, pin 8) is not working on proto.
// CAN_STDBY_GPIO_NUM remains undefined for this board.
// -- Bus 1: MCP2515 (SPI2) -> SN65HVD233 #2 -- //

#define HW_HAS_MCP2515               1
#define HW_HAS_MCP2518FD             0
#define MCP2515_SPI_HOST             SPI2_HOST
#define MCP2515_SCLK_GPIO_NUM        17
#define MCP2515_MOSI_GPIO_NUM        16
#define MCP2515_MISO_GPIO_NUM        15
#define MCP2515_CS_GPIO_NUM          18
#define MCP2515_INT_GPIO_NUM         7
#define MCP2515_RST_GPIO_NUM         8    // active-low: HIGH = run, LOW = reset
// 10 MHz is the MCP2515's rated max.
// Verified clean on this board under playback flood. If bus 1 ever fails to
// enable or reads garbage after an SPI/board change, drop this back to 5000000.
#define MCP2515_SPI_CLOCK_HZ         10000000
#define MCP2515_OSCILLATOR_HZ        8000000

#else

// STDBY_1 -> U2 RS and STDBY_2 -> U4 STB each have a 10 kOhm pull-up
// (pins and polarity checked on the bench).
// Drive low for normal operation, high for standby.
#define CAN_STDBY_GPIO_NUM          11
#define MCP2518FD_STDBY_GPIO_NUM    12

// OBD-II pins, on the WiCAN's own plug: bus 0 is 6 (H)/14 (L) and connects to 
// the rest of the M-CAN; bus 1 is 12 (H)/13 (L) connects only to the head unit. 
// The harness socket it plugs into is numbered as a mirror image (harness pin 1 
// mates with WiCAN pin 8, 9 with 16), so the harness calls these 3/11 and 13/12.
//  See README.md.

// -- Bus 1: MCP2518FD U57 (SPI2) -> TCAN3413 U4 -- //
// MCP2518FD resets over SPI; GPIO 8 is unused.
// X2 is a 40 MHz crystal; PLL and SYSCLK division remain disabled.
#define HW_HAS_MCP2515               0
#define HW_HAS_MCP2518FD             1
#define MCP2518FD_SPI_HOST           SPI2_HOST
#define MCP2518FD_SCLK_GPIO_NUM      17
#define MCP2518FD_MOSI_GPIO_NUM      16
#define MCP2518FD_MISO_GPIO_NUM      15
#define MCP2518FD_CS_GPIO_NUM        18
#define MCP2518FD_INT_GPIO_NUM       7
// 80/5 MHz. MCP2518FD allows 17 MHz at a 40 MHz SYSCLK, but its 20 ns SDO
// valid time leaves ~11 ns of MISO margin at 16 MHz through the GPIO matrix.
#define MCP2518FD_SPI_CLOCK_HZ       16000000
#define MCP2518FD_OSCILLATOR_HZ      40000000
// Largest single transfer on the bus: one RX/TX message object (8 header + 64
// payload bytes) plus its 2-byte command. Above SOC_SPI_MAXIMUM_BUFFER_SIZE
// (64), so the bus runs with DMA for these object transfers.
#define MCP2518FD_SPI_MAX_TRANSFER_BYTES 128

#endif

#define CONNECTED_LED_GPIO_NUM       41 // Green
#define ACTIVE_LED_GPIO_NUM          40 // Yellow
#define PWR_LED_GPIO_NUM             42 // Blue
#define LED_ON                       0
#define LED_OFF                      1
#define PWR_LED_ON                   0
#define PWR_LED_OFF                  1

// "storage" littlefs partition size, per wican_partitions_table_16mb.csv
#define HW_STORAGE_PARTITION_SIZE    (2 * 1024 * 1024)

// VBAT sense: R1=62K, R2=6.2K divider (x11) to ADC1 ch3 / GPIO 4
#define VBAT_ADC_CHANNEL             ADC_CHANNEL_3
#define VBAT_ADC_ATTEN               ADC_ATTEN_DB_6
#define VBAT_DIVIDER_R1_OHM          62000
#define VBAT_DIVIDER_R2_OHM          6200
// volts = pin_mV * NUM / (DEN * 1000)
#define VBAT_SCALE_NUM               (VBAT_DIVIDER_R1_OHM + VBAT_DIVIDER_R2_OHM)
#define VBAT_SCALE_DEN               VBAT_DIVIDER_R2_OHM
// TODO(ejones): 0.0 is a guess. V300 uses an empirical +0.2V fudge; we should
// calibrate this based on ground truth measurements from another device
#define VBAT_READ_OFFSET_V           0.0f

#elif HARDWARE_VER == WICAN_V300

#define TX_GPIO_NUM             	0
#define RX_GPIO_NUM             	3
#define CAN_STDBY_GPIO_NUM			6

#define HW_HAS_CAR_ON_SENSE          0

#define HW_HAS_MCP2515              0
#define HW_HAS_MCP2518FD            0
#define CAN_BUS_COUNT               1

#define CONNECTED_LED_GPIO_NUM		8
#define ACTIVE_LED_GPIO_NUM			9
#define PWR_LED_GPIO_NUM			7
// LEDs are active low, except the PWR LED, which appears
// to be active-high from its historical use in main.c.
#define LED_ON                      0
#define LED_OFF                     1
#define PWR_LED_ON                  1
#define PWR_LED_OFF                 0

// "storage" littlefs partition size, per wican_partitions_table.csv
#define HW_STORAGE_PARTITION_SIZE   (300 * 1024)

// VBAT sense (mV*116)/(16*1000) plus +0.2V fudge */
#define VBAT_ADC_CHANNEL            ADC_CHANNEL_4
#define VBAT_ADC_ATTEN              ADC_ATTEN_DB_12
#define VBAT_SCALE_NUM              116
#define VBAT_SCALE_DEN              16
#define VBAT_READ_OFFSET_V          0.2f

#else
#error "HARDWARE_VER must be WICAN_V300, WICAN_PROTO, or WICAN_EB_FD"
#endif

esp_err_t hw_config_get_device_id(char *uid);

// Log the compile-time variant, pin map and feature flags at boot. Diagnostic
// only; this is intentionally verbose for the EB-FD bring-up.
void hw_config_log(void);

#endif
