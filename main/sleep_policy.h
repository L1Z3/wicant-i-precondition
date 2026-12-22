/*
 * This file is part of the WiCAN project.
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

// When sleep_mode.c's adc_task wants the board asleep or awake. Kept free of
// ESP-IDF so test/host can cover it.

#ifndef SLEEP_POLICY_H
#define SLEEP_POLICY_H

#include <stdbool.h>
#include <stdint.h>

// No frame on either bus for this long: the car's network is asleep. Its
// periodic frames come many times a second while it's awake. In Smart Sleep
// it's the whole wait: the sleep time setting doesn't apply.
#define SLEEP_BUS_IDLE_US (10 * 1000000LL)

// The sleep_status setting, as config_server_get_sleep_config() returns it
#define SLEEP_CONFIG_LOW_VOLT	1	// "enable"
#define SLEEP_CONFIG_CAR_OFF	2	// "car_off"
#define SLEEP_CONFIG_SMART		3	// "smart"

typedef struct {
	uint8_t mode;		// for sleep_policy_decide(): 0 off, 1 low-voltage, 2 car-off
	bool bus_sleep;		// sleep follows the buses, and their traffic wakes the board
} sleep_setup_t;

// Maps the sleep_status setting to a mode for sleep_policy_decide().
// can_follow_buses: the board's buses can wake it and MITM forwarding is on.
// Smart Sleep needs both; without them it runs as car-off sleep. The other
// settings never follow the buses.
static inline sleep_setup_t sleep_policy_setup(uint8_t config, bool can_follow_buses)
{
	sleep_setup_t s = { 0, false };

	if (config == SLEEP_CONFIG_LOW_VOLT || config == SLEEP_CONFIG_CAR_OFF)
	{
		s.mode = config;
	}
	else if (config == SLEEP_CONFIG_SMART)
	{
		s.mode = SLEEP_CONFIG_CAR_OFF;
		s.bus_sleep = can_follow_buses;
	}
	return s;
}

// Whether a sleep pass parks the buses and turns BLE off. In Smart Sleep
// every pass: parking re-arms the wake pins, and an AP client leaving can
// turn BLE back on. Otherwise only the first pass, as before.
static inline bool sleep_policy_park_now(bool bus_sleep, bool first_pass)
{
	return bus_sleep || first_pass;
}

// Whether the Sleep After countdown is over. Smart Sleep skips it: the buses
// are already quiet, and since each wake is a restart, an ECU sending more
// often than that wait would keep the board awake.
static inline bool sleep_policy_countdown_done(bool bus_sleep, int64_t waited_us,
											   uint64_t sleep_time_us)
{
	return bus_sleep || (waited_us > 0 && (uint64_t)waited_us > sleep_time_us);
}

typedef struct {
	bool sleep;		// start counting down to sleep
	bool wake;		// cancel the countdown, or wake up
} sleep_decision_t;

// mode: 1 = low-voltage sleep, 2 = car-off sleep, anything else = never.
// bus_sleep: Smart Sleep, as sleep_policy_setup() sets it up. car_on_pin:
// the car-on sense wire is high (false on boards without one). car_ready: the
// CAN-derived car power state, READY or above. bus_idle: no frame for
// SLEEP_BUS_IDLE_US.
// Exactly at the voltage threshold neither is wanted, which keeps the state.
static inline sleep_decision_t sleep_policy_decide(uint8_t mode, bool bus_sleep, float vbatt,
												   float sleep_volt, bool car_on_pin,
												   bool car_ready, bool bus_idle)
{
	sleep_decision_t d = { false, false };

	if (mode != 1 && mode != 2)
	{
		return d;
	}
	if (bus_sleep)
	{
		// The head unit reaches the car only through us, and must be able to
		// wake it at any time (Bluelink): follow the car's network. Sleep
		// once it's quiet, and wake on its traffic. The board is then awake
		// only while the car's network is, which bounds its draw, so the
		// battery voltage doesn't matter: sleeping on it while the network
		// is live would cut the head unit off, and its next frame would wake
		// the board again. The car power state is left out too: only a frame
		// updates it, so on quiet buses it keeps its last value, and a stale
		// READY would keep the board awake for good.
		d.sleep = bus_idle && !car_on_pin;
		d.wake = !bus_idle || car_on_pin;
	}
	else if (mode == 1)
	{
		// Low-voltage sleep: the battery alone, against the setpoint
		d.sleep = vbatt < sleep_volt;
		d.wake = vbatt > sleep_volt;
	}
	else
	{
		// Car-off sleep: same setpoint, but never sleep while the car looks
		// on, and wake up as soon as it does
		bool car_awake = car_on_pin || car_ready;
		d.sleep = (vbatt < sleep_volt) && !car_awake;
		d.wake = (vbatt > sleep_volt) || car_awake;
	}
	return d;
}

// Light sleep's timer wake. Each costs an estimated ~25 ms awake (16 voltage
// samples 1 ms apart, and a slow-clock calibration), roughly 0.5 mA on
// average every 2 s (datasheet currents, not measured). With bus sleep,
// traffic wakes the board through its pins, so the timer is only a backstop:
// the battery alert, and the car-on wire. Except while bus 0 is latched off as
// stuck, when only a timer wake notices it's been released.
#define SLEEP_TIMER_US (2 * 1000000ULL)
#define SLEEP_BUS_TIMER_US (60 * 1000000ULL)

static inline uint64_t sleep_policy_timer_us(bool bus_sleep, bool bus0_stuck)
{
	return (bus_sleep && !bus0_stuck) ? SLEEP_BUS_TIMER_US : SLEEP_TIMER_US;
}

// The 12 V battery reads above this only while the car charges it (driving,
// charging, remote climate); a resting one stays below. Fixed, not the
// configured sleep voltage, which can be set as low as 12.0 V.
#define SLEEP_CHARGING_V 13.2f

// Whether our own polling (AutoPID) may run. With bus sleep, its requests
// would wake the car's network and the replies keep the buses busy, holding
// the car and the board awake for good. So it waits for a sign that the car is
// on by itself, which our frames can't cause: the car-on wire, or the 12 V
// battery being charged. Never while the buses are parked for sleep (parked),
// where every request would fail.
static inline bool sleep_policy_polling_allowed(bool bus_sleep, float vbatt, bool car_on_pin,
												bool parked)
{
	return !bus_sleep || (!parked && (car_on_pin || vbatt > SLEEP_CHARGING_V));
}

// Interface activity holds sleep off for this long after the last request.
// An OTA upload holds it off for its whole duration, which can be longer.
#define SLEEP_ACTIVITY_TIMEOUT_MS 60000u

// Whether handler activity (web/TCP/OTA) blocks sleep. ota_busy covers an
// upload in progress; otherwise any activity in the last
// SLEEP_ACTIVITY_TIMEOUT_MS does. now_ms and last_activity_ms may wrap.
static inline bool sleep_policy_activity_busy(uint32_t now_ms, uint32_t last_activity_ms,
											  bool activity_seen, bool ota_busy)
{
	return ota_busy || (activity_seen &&
						(uint32_t)(now_ms - last_activity_ms) < SLEEP_ACTIVITY_TIMEOUT_MS);
}

#endif
