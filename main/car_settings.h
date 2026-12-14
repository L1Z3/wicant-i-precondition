#ifndef __CAR_SETTINGS_H__
#define __CAR_SETTINGS_H__

#include <stdbool.h>
#include <stdint.h>
#include "can.h"

#define EGMP_CHARGE_LIMIT_MIN_PERCENT 50
#define EGMP_CHARGE_LIMIT_MAX_PERCENT 100
#define EGMP_CHARGE_LIMIT_DEFAULT_PERCENT 100

// A charge-limit AC/DC pair. Fields are percents (EGMP_CHARGE_LIMIT_MIN_PERCENT ..
// EGMP_CHARGE_LIMIT_MAX_PERCENT) unless a name says *_raw.
typedef struct {
    uint8_t ac_percent;
    uint8_t dc_percent;
} egmp_charge_limit_pair_t;

// Last 0x1F9 reply from the car: raw bus bytes (percent * 2) and how long ago
// it arrived. See egmp_charge_limit_get_reply().
typedef struct {
    uint8_t ac_raw;
    uint8_t dc_raw;
    int64_t age_us;
} egmp_charge_limit_reply_t;

// 0x4C5 carries charge limit as percent * 2 (DBC factor 0.5: 50% -> 0x64,
// 100% -> 0xC8). These helpers centralize that mapping.
uint8_t egmp_charge_limit_percent_to_raw(uint8_t percent);
uint8_t egmp_charge_limit_raw_to_percent(uint8_t raw);

// egmp_car_settings_init() must run before any other entry point here (it creates
// the mutex and loads the configured target).
void egmp_car_settings_init(void);
void egmp_car_settings_tick(void);
void egmp_car_settings_bus_up(void);
// Arm a one-shot startup probe: 3 passive (all 0xFF) 0x4C5 frames, emitted
// one per tick once the bus is up. The car's 0x1F9 reply seeds the status
// display via egmp_car_settings_can_rx_hook.
void egmp_car_settings_probe_status(void);

// Configured target: what we want the car's charge limits to be. Sets the RAM
// copy only; the first 0x1F9 reply after boot replaces it with what the car
// actually has. Rejects out-of-range percents (returns false).
bool egmp_charge_limit_set_target(egmp_charge_limit_pair_t target);
egmp_charge_limit_pair_t egmp_charge_limit_get_target(void);

// Last 0x1F9 reply (raw bytes + age). Returns true while a reply has been seen
// and is still fresh; *out is filled either way.
bool egmp_charge_limit_get_reply(egmp_charge_limit_reply_t *out);

// Result of egmp_charge_limit_apply(): bad target, queued for an awake car, or
// queued behind the wake preamble because the car is asleep.
typedef enum {
    EGMP_CHARGE_LIMIT_APPLY_INVALID = 0,
    EGMP_CHARGE_LIMIT_APPLY_SENDING,
    EGMP_CHARGE_LIMIT_APPLY_WAKING,
} egmp_charge_limit_apply_result_t;

// Set the target and queue its delivery. An awake car gets the usual 0x4C5
// active burst; a sleeping (or not-yet-seen) car gets the car-side wake
// preamble first, then the same burst. Timing stays in egmp_car_settings_tick().
egmp_charge_limit_apply_result_t egmp_charge_limit_apply(egmp_charge_limit_pair_t target);

// True from egmp_charge_limit_apply() until the delivery burst (and its wake
// preamble, if any) finishes. For the status page.
bool egmp_charge_limit_apply_busy(void);

// True when egmp_charge_limit_apply() would start with the car-side wake
// preamble (car asleep, or no power state decoded yet). For the status page,
// which shows the note without re-deriving the condition.
bool egmp_charge_limit_will_wake(void);

void egmp_car_settings_can_rx_hook(twai_message_t *to_push, can_bus_t rx_bus);

#endif
