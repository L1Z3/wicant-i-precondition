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

#ifndef __BRUTE_FORCE_H__
#define __BRUTE_FORCE_H__

#include <stdbool.h>
#include <stdint.h>

/* Shared brute-force rejection for the SoftAP and BLE interfaces. */
typedef enum {
    BRUTE_FORCE_SOURCE_WIFI_AP = 0,
    BRUTE_FORCE_SOURCE_BLE,
} brute_force_source_t;

/* Five failed authentications lock both interfaces out. */
#define BRUTE_FORCE_MAX_FAILURES      5

/* 10 min, 40 min, 160 min, 640 min, then capped at 24 h. */
#define BRUTE_FORCE_BASE_LOCKOUT_MS   (10U * 60U * 1000U)
#define BRUTE_FORCE_MAX_LOCKOUT_MS    (24U * 60U * 60U * 1000U)

/* A quiet period this long forgets the failure count and escalation. */
#define BRUTE_FORCE_QUIET_RESET_MS    (24U * 60U * 60U * 1000U)

/* Called from the guard task when the lockout state changes. The callback
 * must not block on driver teardown that calls back into this module. */
typedef void (*brute_force_lockout_cb_t)(bool locked_out);

void brute_force_init(brute_force_lockout_cb_t callback);
void brute_force_record_failure(brute_force_source_t source);
void brute_force_record_success(void);
bool brute_force_is_locked_out(void);
void brute_force_poll(void);
/* Abandon lockout state without invoking the callback. Used when another
 * path (sleep teardown) is taking the radios down for good. */
void brute_force_suspend(void);
#endif
