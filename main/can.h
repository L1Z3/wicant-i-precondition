/*
 * This file is part of the WiCAN project.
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


#ifndef __CAN_H__
#define __CAN_H__
#include "driver/twai.h"
#include "hw_config.h"

typedef enum {
	// OBD-II pins, on the WiCAN's own plug: bus 0 is 6 (H)/14 (L). On eb-fd,
	// bus 1 is 12 (H)/13 (L). The harness socket's numbering is mirrored; see
	// README.md.
	CAN_BUS_0 = 0,   // on-chip TWAI controller
	CAN_BUS_1 = 1,   // SPI CAN: MCP2515 on proto, MCP2518FD on eb-fd
} can_bus_t;

#define CAN_5K				0
#define CAN_10K				1
#define CAN_20K				2
#define CAN_25K				3
#define CAN_50K				4
#define CAN_100K			5
#define CAN_125K			6
#define CAN_250K			7
#define CAN_500K			8
#define CAN_800K			9
#define CAN_1000K			10
#define CAN_AUTO			11
typedef struct {
	uint8_t bus_state;
	uint8_t silent;
	uint8_t loopback;
	uint8_t auto_tx;
	uint8_t rate;
	uint32_t filter;
	uint32_t mask;
}can_cfg_t;

void can_init(void);
void can_enable(can_bus_t bus);
void can_disable(can_bus_t bus);
// MITM: brings every bus up in normal mode, accepting every frame, and keeps
// it so: can_disable() and the config setters refuse, and a bus that goes
// down is brought back. Until can_park().
void can_lock_bridge(void);
// Sleep: takes every bus down and unlocks MITM forwarding. No bus comes back
// up until the board wakes, which is a restart. With wake_on_bus (EB-FD only),
// traffic on either bus then wakes the chip from light sleep; see
// can_woke_on_traffic().
void can_park(bool wake_on_bus);
typedef enum
{
    CAN_UPLOAD_NONE = 0,
    CAN_UPLOAD_WEB,
    CAN_UPLOAD_BLE,
} can_upload_owner_t;
// OTA upload: takes every bus down, even while MITM forwarding is locked,
// and refuses can_enable() until can_resume() or a restart. can_resume()
// restores the forwarding lock or the buses that were up before. A completed
// or refused upload reboots while still held.
bool can_suspend(can_upload_owner_t owner);
void can_resume(can_upload_owner_t owner);
#if HW_HAS_MCP2518FD
// Whether a bus taken down, by recovery too, stays able to wake the board
// (the EB-FD's MCP2518FD). can_park(true) sets it; setting it early covers a
// bus that recovery has taken down when sleep comes.
void can_set_bus_wake(bool enable);
// After a GPIO wake from light sleep, or a light sleep refused because a wake
// pin was already low: whether bus traffic did it. False for bus 0's RX pin
// held low for 1 ms, a bus stuck dominant that carries no traffic: that pin
// then stops waking the board until it reads high again.
bool can_woke_on_traffic(void);
// Whether bus 0's RX pin is latched off as stuck: it's checked again, and
// re-armed once released, on each can_park(true)
bool can_wake_stuck(void);
// Frames received on every bus since boot, queued or dropped: tells a quiet
// bus from a live one
uint32_t can_rx_frame_count(void);
#else
// Only the EB-FD's buses can wake the board (Smart Sleep)
static inline void can_set_bus_wake(bool enable) { (void)enable; }
static inline bool can_woke_on_traffic(void) { return false; }
static inline bool can_wake_stuck(void) { return false; }
static inline uint32_t can_rx_frame_count(void) { return 0; }
#endif
// An OTA upload: true holds every task-side send, and the stall scan, off the
// TX slot spinlock while the flash writes park the other core; false gives TX
// back. Reception keeps working either way. Any path that abandons an upload
// must clear it.
void can_quiet_tx(bool quiet);
// So clients can tell a refused change from one that took
bool can_bridge_locked(void);
void can_set_silent(can_bus_t bus, uint8_t flag);
void can_set_loopback(can_bus_t bus, uint8_t flag);
void can_set_auto_retransmit(can_bus_t bus, uint8_t flag);
void can_set_filter(can_bus_t bus, uint32_t f);
void can_set_mask(can_bus_t bus, uint32_t m);
void can_set_bitrate(can_bus_t bus, uint8_t rate);
esp_err_t can_send(can_bus_t bus, twai_message_t *message, TickType_t ticks_to_wait);
esp_err_t can_receive(twai_message_t *message, can_bus_t *bus, TickType_t ticks_to_wait);
uint8_t can_is_silent(can_bus_t bus);
bool can_is_enabled(can_bus_t bus);
bool can_is_forwardable(can_bus_t bus);
bool can_any_enabled(void);
uint8_t can_get_bitrate(can_bus_t bus);
#endif
