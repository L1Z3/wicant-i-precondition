#ifndef __PRECONDITION_H__
#define __PRECONDITION_H__

#include <stdbool.h>
#include <stdint.h>
#include "hsm.h"

void precondition_init(void);
void precondition_can_rx_hook(twai_message_t *to_push, can_bus_t rx_bus);
fwd_result_t precondition_fwd_hook(twai_message_t *to_send, can_bus_t fwd_bus);
void precondition_tick(void);

typedef struct {
    int8_t min_c;
    int8_t max_c;
    int64_t updated_at_us;
} egmp_temperature_t;

bool egmp_get_battery_temperature(egmp_temperature_t *out);

typedef struct {
    bool requested;
    bool active;
    bool starting;
} precondition_state_t;

void precondition_toggle_request(void);
bool precondition_get_state(precondition_state_t *out);

// SoC is transmitted in half-percent steps on the 0x2FC frame (Ioniq 5/EV6) and
// the 29-bit 0x0BC2FA02 frame (Ioniq 6).
#define BATTERY_SOC_SCALE 0.5f

typedef struct {
    // raw byte from the frame; percent is raw * BATTERY_SOC_SCALE
    uint8_t raw;
    int64_t updated_at_us;
} egmp_soc_t;

bool egmp_get_battery_soc(egmp_soc_t *out);

// AC charging power, measured: 0x3B7 (OBC_02_200ms_2) byte 3, 0.1 kW per count.
// Verified against three captures whose real draw differs by 6.9x: 0x60 = 9.6 kW,
// 0x5F = 9.5 kW and 0x0E = 1.4 kW.
//
// 0x3B7 is transmitted only while a session is running - it is absent when the
// car is plugged in and idle, and from every driving capture - so an old sample
// means charging stopped, not that a frame was missed. Callers should treat a
// sample older than CHARGING_POWER_STALE_US as invalid.
#define CHARGING_POWER_STALE_US (5 * 1000 * 1000LL)

typedef struct {
    uint16_t deci_kw;       // 0.1 kW per count; weird but nice to keep it uint
    int64_t updated_at_us;
} egmp_ac_charging_power_t;

bool egmp_get_ac_charging_power(egmp_ac_charging_power_t *out);

// DC charging power, from 0x30E (VCMS_02_100ms_4) byte 6 at 1 kW per count.
//
// The Ioniq 6 CCU-hub remap 0x0C030A04 is matched as well; that id comes 
// from the remap table.
typedef struct {
    uint8_t kw;
    int64_t updated_at_us;
} egmp_dc_charging_power_t;

bool egmp_get_dc_charging_power(egmp_dc_charging_power_t *out);

// Battery heater power, from 0x25D (Charge_Limit_DC_Status_25D) byte 2 (D3) at
// 0.1 kW per count. The Ioniq 6 CCU-hub remap 0x09425A03 carries the same
// payload. Measured 0x00 in every non-preconditioning capture and 0x32-0x35
// (5.0-5.3 kW) while 0x2AD byte 1 reads 0x15, so a zero here is a valid reading
// outside an active session rather than a missing frame.
typedef struct {
    uint16_t deci_kw;       // 0.1 kW per count
    int64_t updated_at_us;
} egmp_battery_heater_t;

bool egmp_get_battery_heater_power(egmp_battery_heater_t *out);

// Body status from 0x411: doors_unlocked is byte 2 bit 6. The four door-open
// signals are byte 3 bit 0 (driver), byte 4 bit 2 (passenger), byte 6 bit 4
// (rear left) and byte 7 bit 0 (rear right). The hood is byte 5 bit 4, per
// the EV6 bit-level DBC's Body_Status definition.
typedef struct {
    bool unlocked;
    bool driver_open;
    bool passenger_open;
    bool rear_left_open;
    bool rear_right_open;
    bool hood_open;
    int64_t updated_at_us;
} egmp_door_status_t;

bool egmp_get_door_status(egmp_door_status_t *out);

// Front defrost is DATC_FrDfgSta in 0x383 (DATC_06_200ms). Rear defrost is
// DATC_RrDfgOpSta in 0x147 (the split DATC_01_20ms frame). Both are operating
// states, not the head-unit button words.
typedef struct {
    bool on;
    int64_t updated_at_us;
} egmp_defrost_status_t;

bool egmp_get_front_defrost(egmp_defrost_status_t *out);
bool egmp_get_rear_defrost(egmp_defrost_status_t *out);

// Cabin temperature from the official DATC4 definition (0x5F8 byte 7): raw is
// 0.5 C per count with a -40 C offset. This frame is not present in the Ioniq
// 5 captures, so the getter stays false until a car actually sends it.
typedef struct {
    int16_t deci_c;
    int64_t updated_at_us;
} egmp_cabin_temperature_t;

bool egmp_get_cabin_temperature(egmp_cabin_temperature_t *out);

// Seat heating/ventilation from 0x496 (driver), 0x475 (passenger), 0x438
// (rear left) and 0x453 (rear right), byte 0. The front frame values differ
// between model years: 0x12/0x32/0x3A/0x42 (off/low/medium/high) were
// observed on this Ioniq 5; the older 0x16/0x36/0x3E/0x46 mapping is in the
// DBC. No rear 0x438/0x453 frame appears in the Ioniq 5 captures, but the
// DBC defines 0x11/0x31/0x41 for off/low/high.
typedef enum {
    EGMP_SEAT_LEVEL_UNKNOWN = 0,
    EGMP_SEAT_LEVEL_OFF,
    EGMP_SEAT_LEVEL_LOW_HEAT,
    EGMP_SEAT_LEVEL_MEDIUM_HEAT,
    EGMP_SEAT_LEVEL_HIGH_HEAT,
    EGMP_SEAT_LEVEL_LOW_VENT,
    EGMP_SEAT_LEVEL_MEDIUM_VENT,
    EGMP_SEAT_LEVEL_HIGH_VENT,
} egmp_seat_level_t;

typedef struct {
    bool valid;
    egmp_seat_level_t level;
    uint8_t raw;
    int64_t updated_at_us;
} egmp_seat_state_t;

typedef struct {
    egmp_seat_state_t driver;
    egmp_seat_state_t passenger;
    egmp_seat_state_t rear_left;
    egmp_seat_state_t rear_right;
} egmp_seat_status_t;

bool egmp_get_seat_status(egmp_seat_status_t *out);
const char *egmp_seat_level_name(egmp_seat_level_t level);

// Steering-wheel heat from 0x418 byte 3 bit 0.
typedef struct {
    bool on;
    int64_t updated_at_us;
} egmp_steering_wheel_heat_t;

bool egmp_get_steering_wheel_heat(egmp_steering_wheel_heat_t *out);

// Trunk open from 0x414 byte 3 bit 0.
typedef struct {
    bool open;
    int64_t updated_at_us;
} egmp_trunk_status_t;

bool egmp_get_trunk_status(egmp_trunk_status_t *out);

// Charge-port/cable status from 0x3AA byte 4. The DBC calls bit 1 Port_Open
// with VAL_ Cable_Connected and bit 2 Port_Closed with VAL_ No_Cable. No
// separate door-only signal was found, so `open` is also the plugged-in bit.
typedef struct {
    bool open;
    bool closed;
    int64_t updated_at_us;
} egmp_charge_port_status_t;

bool egmp_get_charge_port_status(egmp_charge_port_status_t *out);

// E-GMP model identified from the precondition status frame. The web UI's
// button filter uses it when the vehicle setting is "auto"; an Ioniq 6 also gets
// a longer start timeout and its own popup fallback media type.
typedef enum {
    EGMP_CAR_IONIQ5,
    EGMP_CAR_IONIQ6,
    EGMP_CAR_EV6,
} egmp_car_model_t;

bool egmp_get_car_model(egmp_car_model_t *out);

// Is the car currently in READY? Tracks the power-status edge (0x038, or the
// 29-bit 0x00C03503 on Ioniq 6) the same way the state machine does; false until
// such a frame is seen. The negation is the persistent state behind the
// EV_CAR_NOT_READY event.
bool car_in_ready(void);

// True when the car is in READY or a higher power state: byte 0's low nibble
// (the DBC's Power_Status_Ready signal) is >= 0x04, i.e. READY, an active
// charging session, or the remote-wake transient. A plugged-in, not-charging
// car reads 0x01 and is not included. False until a power-status frame is seen.
// Car-off sleep uses this instead of car_in_ready() so a charging or remotely
// woken car is not mistaken for a sleeping one.
bool car_in_ready_or_above(void);

// Decoded 0x038/0x00C03503 power state. 0x00/0x01/0x02/0x04/0x06 are the DBC's
// Power_Status_Ready codes. 0x06 is the remote-wake transient (the DBC calls it
// "plugged in or remotely woken up", but a plugged-in, not-charging car reads
// 0x01). A fresh AC or DC charge-power sample makes it CHARGING_SESSION; no
// sample is the synthetic REMOTE_WAKE. Any other nibble is UNDOCUMENTED.
typedef enum {
    CAR_POWER_STATE_UNKNOWN = -1,           // no power-status frame seen yet
    CAR_POWER_STATE_UNDOCUMENTED = -2,      // nibble not in the DBC VAL_ table
    CAR_POWER_STATE_OFF_ASLEEP = 0x00,      // 0 "Off_Asleep"
    CAR_POWER_STATE_OFF_AWAKE = 0x01,       // 1 "Off_Awake"
    CAR_POWER_STATE_ON_NOT_READY = 0x02,    // 2 "ON_Not_Ready"
    CAR_POWER_STATE_READY = 0x04,           // 4 "READY"
    CAR_POWER_STATE_CHARGING_SESSION = 0x06, // 6 with a live charge power (AC or DC)
    CAR_POWER_STATE_REMOTE_WAKE = -3,       // 6 without a charge sample: remote-wake transient
} egmp_car_power_state_t;

// Latest decoded power state, for display. CAR_POWER_STATE_UNKNOWN until the
// first power-status frame; never blocks.
int egmp_car_power_state(void);

// Latest power-status decode, published on every frame rather than only on
// READY edges, so a reader can tell a live value from one left behind when the
// bus went quiet.
typedef struct {
    // A charging session is active: byte 0's low nibble is 0x06 and a charge
    // power sample (AC on 0x3B7 or DC on 0x30E) is fresh
    // (charging_power_is_live() in precondition.c). 
    // It tracks the session rather than the connector, so the cable can stay
    // plugged in with this false.
    bool charging_session;
    int64_t updated_at_us;
} egmp_car_power_t;

bool egmp_get_car_power(egmp_car_power_t *out);

#endif
