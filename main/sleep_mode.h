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


#ifndef SLEEP_MODE_h
#define SLEEP_MODE_h

#include <stdbool.h>
#include <stdint.h>

// config: the sleep_status setting (SLEEP_CONFIG_* in sleep_policy.h, 0 = off)
int8_t sleep_mode_init(uint8_t config, float sleep_volt);
int8_t sleep_mode_get_voltage(float *val);
int8_t sleep_mode_get_car_on_sense_voltage(float *val);
// Whether AutoPID may poll: false only in Smart Sleep, while the car looks off
// or the buses are parked (see sleep_policy_polling_allowed())
bool sleep_mode_polling_allowed(void);
// Interface requests that must run to completion call this (page load, config
// save, reboot, monitor connection, inbound TCP/UDP data): sleep is held off
// for 60 s after the last one.
void sleep_mode_activity(void);
// An OTA upload holds sleep off while it is in progress. Sources own separate
// bits so one upload path's abort cannot clear another's hold.
#define SLEEP_MODE_OTA_WEB 0x1u
#define SLEEP_MODE_OTA_BLE 0x2u
void sleep_mode_ota_busy(uint32_t source, bool busy);

// PWR_12V_7 on/off threshold in harness volts, after ADC divider scaling.
// Used by car-off sleep on boards with the car-on sense pin.
// todo (trh): needs testing, but should be safe
// a car with <5V on a 12V bus is dead or off
#define CAR_ON_THRESHOLD_V    5.0f

#endif
