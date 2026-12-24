#include <stdbool.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "can.h"
#include "climate.h"
#include "hsm.h"
#include "precondition.h"
#include "persistent_settings.h"
#include "track_popup.h"
#include "config_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define TAG __func__

// ********************* 0x4E8 distance/flag display *********************

typedef enum {
    DIST_UNIT_M = 0x0U,
    DIST_UNIT_KM = 0x1U,
    DIST_UNIT_MI = 0x2U,
    DIST_UNIT_FT = 0x3U,
    DIST_UNIT_YD = 0x4U,
} dist_unit_t;

typedef enum {
    FLAG_DESTINATION = 0x0U,
    FLAG_BLUE_1 = 0x1U,
    FLAG_BLUE_2 = 0x2U,
    FLAG_BLUE_3 = 0x3U,
    FLAG_BLUE_4 = 0x4U,
    FLAG_NONE = 0xFU,
} flag_type_t;

// Set data bytes on a 0x4E8 CANPacket_t to display a distance and flag.
//   distance_int: integer part (0-65534, or 0xFFFF to hide number/unit)
//   distance_tenths: tenths digit (0-9, only shown when unit is km or mi and integer < 100)
//   unit: distance unit (see dist_unit_t)
//   flag: flag icon (see flag_type_t)
static void set_0x4e8_distance_flag(twai_message_t *packet, uint16_t distance_int, uint8_t distance_tenths, dist_unit_t unit, flag_type_t flag) {
    packet->data[0] = (uint8_t)(((distance_tenths & 0xFU) << 4U) | (unit & 0xFU));
    packet->data[4] = (uint8_t)(distance_int & 0xFFU);
    packet->data[5] = (uint8_t)((distance_int >> 8U) & 0xFFU);
    packet->data[6] = (packet->data[6] & 0xF0U) | (flag & 0xFU);
}

// ********************* activation buttons *********************

typedef enum {
    // frame carries the current button state: pressed while (byte & mask) == value
    MSG_STATE,
    // frame is an event whose masked byte takes distinct press/release values
    MSG_EVENT,
} message_type_t;

typedef struct {
    uint32_t frame_id;
    message_type_t type;
    union {
        struct {
            uint8_t byte_index;
            uint8_t byte_mask;
            uint8_t byte_value;
        } state;
        struct {
            uint8_t byte_index;
            uint8_t byte_mask;
            // TODO(ejones): maybe use a bit set or some other
            // way of representing any number of possibilities
            uint8_t press_values[2];   // either value means pressed
            uint8_t release_values[2]; // either value means released
        } pair;
    };
} message_payload_t;

// map of the buttons that can be used to activate preconditioning.
// note: SW buttons (0x448) have a periodic idle message;
//       AVN buttons (0x651/0x652) only send on press/release.
static const message_payload_t activation_messages[NUM_PRECON_BUTTONS] = {
    [SW_STAR]         = {0x448, MSG_STATE, .state = {5, 0xF0, 0x10}},
    [AVN_STAR]        = {0x652, MSG_EVENT,  .pair  = {1, 0x0F, {0x04, 0x07}, {0x00, 0x03}}},
    [AVN_TUNER_IN]    = {0x651, MSG_EVENT,  .pair  = {3, 0xF0, {0x40, 0x70}, {0x00, 0x30}}},
    [AVN_VOL_IN]      = {0x651, MSG_EVENT,  .pair  = {1, 0xF0, {0x40, 0x70}, {0x00, 0x30}}},
    [SW_MODE]         = {0x448, MSG_STATE, .state = {2, 0xF0, 0x40}},
    [SW_SPEAK]        = {0x448, MSG_STATE, .state = {2, 0x0F, 0x01}},
    [SW_CALL]         = {0x448, MSG_STATE, .state = {2, 0x0F, 0x04}},
    [SW_VOL_IN]       = {0x448, MSG_STATE, .state = {3, 0x0F, 0x01}},
    [SW_VOL_UP]       = {0x448, MSG_STATE, .state = {4, 0x0F, 0x01}},
    [SW_VOL_DOWN]     = {0x448, MSG_STATE, .state = {3, 0xF0, 0x40}},
    [SW_SKIP_UP]      = {0x448, MSG_STATE, .state = {3, 0xF0, 0x10}},
    [SW_SKIP_DOWN]    = {0x448, MSG_STATE, .state = {3, 0x0F, 0x04}},
    [SW_OK]           = {0x448, MSG_STATE, .state = {6, 0xF0, 0x10}},
    [AVN_MAP]         = {0x652, MSG_EVENT,  .pair  = {0, 0xF0, {0x40, 0x70}, {0x00, 0x30}}},
    [AVN_NAV]         = {0x652, MSG_EVENT,  .pair  = {0, 0xF0, {0x10, 0xD0}, {0x00, 0xC0}}},
    [AVN_MEDIA]       = {0x652, MSG_EVENT,  .pair  = {0, 0x0F, {0x01, 0x0D}, {0x00, 0x0C}}},
    [AVN_TUNER_UP]    = {0x652, MSG_EVENT,  .pair  = {3, 0x0F, {0x04, 0x07}, {0x00, 0x03}}},
    [AVN_TUNER_DOWN]  = {0x652, MSG_EVENT,  .pair  = {3, 0x0F, {0x01, 0x0D}, {0x00, 0x0C}}},
    [EV6_AVN_SETUP]   = {0x652, MSG_EVENT,  .pair  = {1, 0x0F, {0x01, 0x0D}, {0x00, 0x0C}}},
};
_Static_assert(sizeof(activation_messages) / sizeof(activation_messages[0])
               == NUM_PRECON_BUTTONS, "button table size mismatch");

static bool state_matches(const message_payload_t *msg, const twai_message_t *f) {
    return (f->data[msg->state.byte_index] & msg->state.byte_mask) == msg->state.byte_value;
}

static bool pair_matches(const message_payload_t *msg, const twai_message_t *f, const uint8_t values[2]) {
    uint8_t masked = f->data[msg->pair.byte_index] & msg->pair.byte_mask;
    return masked == values[0] || masked == values[1];
}

static bool activation_is_press(const message_payload_t *msg, const twai_message_t *f) {
    if (f->identifier != msg->frame_id) {
        return false;
    }
    switch (msg->type) {
        case MSG_STATE:
            return state_matches(msg, f);
        case MSG_EVENT:
            return pair_matches(msg, f, msg->pair.press_values);
    }
    return false;
}

static bool activation_is_release(const message_payload_t *msg, const twai_message_t *f) {
    if (f->identifier != msg->frame_id) {
        return false;
    }
    switch (msg->type) {
        case MSG_STATE:
            return !state_matches(msg, f);
        case MSG_EVENT:
            return pair_matches(msg, f, msg->pair.release_values);
    }
    return false;
}

// ********************* frame ids and timing constants *********************

// 0x2AD on Ioniq 5/EV6, 0x0A82AA03 on Ioniq 6
#define IS_STATUS_FRAME(frame_id) \
    ((frame_id) == 0x2ADU || (frame_id) == 0x0A82AA03U)

#define STATUS_MASK 0b00011111U  // i.e. 0x15 and 0x55 are both valid "started" status
#define STATUS_IDLE(status_byte) \
    (((status_byte) & STATUS_MASK) == 0x01U)
#define STATUS_STARTING(status_byte) \
    (((status_byte) & STATUS_MASK) == 0x05U)
#define STATUS_STARTED(status_byte) \
    (((status_byte) & STATUS_MASK) == 0x15U)
// set on EV6 (0x41/0x45/0x55), clear on Ioniq 5 (0x01/0x05/0x15)
#define STATUS_EV6_BIT 0x40U

// 0x038 for Ioniq 5/EV6, 0x00C03503 for Ioniq 6
#define IS_POWER_STATUS_FRAME(frame_id) \
    ((frame_id) == 0x038U || (frame_id) == 0x00C03503U)

#define IS_BMU_CONTROL_FRAME(frame_id) \
    ((frame_id) == 0x0C7U)

static bool is_utility_request(const twai_message_t *frame) {
    return IS_BMU_CONTROL_FRAME(frame->identifier)
           && frame->data_length_code >= 5U
           && frame->data[2] == 0x80U
           && frame->data[3] == 0xE0U
           && frame->data[4] == 0x07U;
}

// TODO(ejones): unclear if this mask/value is necessary and sufficient
#define POWER_STATUS_MASK 0x0FU
#define POWER_STATUS_READY(power_status_byte) \
    (((power_status_byte) & POWER_STATUS_MASK) == 0x04U)
// Byte 0's low nibble 0x06 means "plugged in or remotely woken up", and byte 1
// does not cleanly separate those two cases. Dropped as a result.
#define POWER_STATUS_CHARGING_OR_WAKE(power_status_byte) \
    (((power_status_byte) & POWER_STATUS_MASK) == 0x06U)

#define PRECONDITION_DEBOUNCE_US 1000000U  // 1 second
#define PRECONDITION_LONG_PRESS_US 1000000U  // short/long press threshold: 1 second
#define PRECONDITION_START_PHASE1_TICKS 3U // 4003 message
#define PRECONDITION_START_PHASE2_TICKS 3U // E007 message
#define PRECONDITION_START_TICKS (PRECONDITION_START_PHASE1_TICKS + PRECONDITION_START_PHASE2_TICKS)
#define PRECONDITION_STOP_PHASE1_TICKS 3U  // 0000 message
#define PRECONDITION_STOP_PHASE2_TICKS 3U  // E007 message
#define PRECONDITION_STOP_TICKS (PRECONDITION_STOP_PHASE1_TICKS + PRECONDITION_STOP_PHASE2_TICKS)
#define PRECONDITION_RETRY_US 10000000U  // 10 seconds
#define PRECONDITION_MAX_RETRIES 4U
#define PRECONDITION_STARTED_TIMEOUT_US 70000000U  // 70 seconds
// the Ioniq 6 takes about 90 s from the start command to fully started
#define PRECONDITION_STARTED_TIMEOUT_IONIQ6_US 90000000U  // 90 seconds
#define PRECONDITION_CAR_START_DELAY_US 8000000U  // wait 8 seconds after READY before startup actions
#define REPEATING_MODE_COOL_WAIT_US (3LL * 60LL * 1000000LL)  // continuously below cutoff before first re-nudge
#define REPEATING_MODE_RETRY_INTERVAL_US (5LL * 60LL * 1000000LL)  // 5 minutes between re-nudges

#define BATTERY_TEMPERATURE_MIN_INDEX 0U
#define BATTERY_TEMPERATURE_MAX_INDEX 1U
#define BATTERY_TEMPERATURE_DATA_LENGTH 2U
#define PRECONDITION_BATTERY_TEMPERATURE_CUTOFF_C 21

// 0x152 for Ioniq 5/EV6, 0x05415002 for Ioniq 6
#define IS_BATTERY_TEMPERATURE_FRAME(frame_id) \
    ((frame_id) == 0x152U || (frame_id) == 0x05415002U)

// High-voltage battery state of charge. Last byte has SoC in half-percent steps.
#define BATTERY_SOC_INDEX 7U
#define BATTERY_SOC_DATA_LENGTH 8U
#define PRECONDITION_BATTERY_SOC_CUTOFF_PCT 20U
#define PRECONDITION_BATTERY_SOC_CUTOFF_RAW (PRECONDITION_BATTERY_SOC_CUTOFF_PCT * 2U)

// 0x2FC for Ioniq 5/EV6, 0x0BC2FA02 for Ioniq 6
#define IS_BATTERY_SOC_FRAME(frame_id) \
    ((frame_id) == 0x2FCU || (frame_id) == 0x0BC2FA02U)

// Battery conditioning mode is a latched vehicle setting. The car broadcasts
// it on 0x25D D6 bit 7, so the check needs no probe: 0x80 = enabled,
// 0x40 = disabled. The Ioniq 6 CCU hub re-addresses the frame to the 29-bit
// 0x09425A03 (BMS_04_100ms_1..4 family, base 0x25A, index 3); same bytes.
#define CONDITIONING_MODE_FRAME_ID 0x25DU
#define CONDITIONING_MODE_FRAME_ID_IONIQ6 0x09425A03U
#define CONDITIONING_MODE_INDEX 5U
#define CONDITIONING_MODE_DATA_LENGTH 6U
#define CONDITIONING_MODE_ENABLED_MASK 0x80U

// Enabling the mode is a 0x0C7 command pair, the same shape and cadence as the
// preconditioning start burst.
#define CONDITIONING_MODE_PHASE1_TICKS 3U // F007 message
#define CONDITIONING_MODE_PHASE2_TICKS 3U // E007 message
#define CONDITIONING_MODE_TICKS (CONDITIONING_MODE_PHASE1_TICKS + CONDITIONING_MODE_PHASE2_TICKS)
// How long the start burst waits for the car to report the mode enabled (0x25D
// is a ~200 ms broadcast). Falls back to the start command if it never does.
#define CONDITIONING_MODE_CONFIRM_TIMEOUT_US 2000000U  // 2 seconds
// The car flips the mode within a frame period of the enable burst, but it keeps
// refusing start commands for a while after that transaction. Its own processing
// is what has to finish, so the start sequence waits this long past the report.
#define CONDITIONING_MODE_SETTLE_US 3000000LL  // 3 seconds

#define IS_CONDITIONING_MODE_FRAME(frame_id) \
    ((frame_id) == CONDITIONING_MODE_FRAME_ID || (frame_id) == CONDITIONING_MODE_FRAME_ID_IONIQ6)

// Battery heater power, 0x25D D3 (and the Ioniq 6 0x09425A03 remap) at 0.1 kW
// per count: 0x00 outside preconditioning, ~0x32-0x35 while 0x2AD reads 0x15.
#define BATTERY_HEATER_POWER_INDEX 2U

// 0x411 Body_Status: door lock and open bits. Values are in the Ioniq 5 / EV6
// bit-level DBCs (ev6-2024.dbc). Keep the whole frame together so lock and
// open status have one timestamp.
#define DOOR_STATUS_FRAME_ID 0x411U
#define DOOR_STATUS_DATA_LENGTH 8U
#define DOOR_LOCK_UNLOCKED_INDEX 2U
#define DOOR_LOCK_UNLOCKED_MASK 0x40U
#define DOOR_DRIVER_OPEN_INDEX 3U
#define DOOR_DRIVER_OPEN_MASK 0x01U
#define DOOR_PASSENGER_OPEN_INDEX 4U
#define DOOR_PASSENGER_OPEN_MASK 0x04U
#define DOOR_REAR_LEFT_OPEN_INDEX 6U
#define DOOR_REAR_LEFT_OPEN_MASK 0x10U
#define DOOR_REAR_RIGHT_OPEN_INDEX 7U
#define DOOR_REAR_RIGHT_OPEN_MASK 0x01U
#define DOOR_HOOD_OPEN_INDEX 5U
#define DOOR_HOOD_OPEN_MASK 0x10U

// Seat heating/ventilation state. The front frames were seen in the WiCAN
// captures; the rear frames are DBC-only on Ioniq 5. Parse on any bus and only
// accept the byte 0 state value.
#define DRIVER_SEAT_FRAME_ID 0x496U
#define PASSENGER_SEAT_FRAME_ID 0x475U
#define REAR_LEFT_SEAT_FRAME_ID 0x438U
#define REAR_RIGHT_SEAT_FRAME_ID 0x453U
#define SEAT_STATUS_DATA_LENGTH 1U

// Body status single-bit signals.
#define STEERING_WHEEL_HEAT_FRAME_ID 0x418U
#define STEERING_WHEEL_HEAT_INDEX 3U
#define STEERING_WHEEL_HEAT_MASK 0x01U
#define TRUNK_STATUS_FRAME_ID 0x414U
#define TRUNK_OPEN_INDEX 3U
#define TRUNK_OPEN_MASK 0x01U
// 0x3AA Charge_Port_Door, byte 4. DBC Port_Open is bit 1 and Port_Closed is
// bit 2; the states are mutually exclusive. Port_Open's VAL_ says
// Cable_Connected, so this is also the plugged-in signal.
#define CHARGE_PORT_FRAME_ID 0x3AAU
#define CHARGE_PORT_DATA_LENGTH 5U
#define CHARGE_PORT_OPEN_INDEX 4U
#define CHARGE_PORT_OPEN_MASK 0x02U
#define CHARGE_PORT_CLOSED_MASK 0x04U

// Defrost state. Front is DATC_FrDfgSta (0x383, DATC_06_200ms byte 4 bits 3-4).
// Rear is DATC_RrDfgOpSta (0x147, the split DATC_01_20ms frame, byte 0 bits 6-7).
// Value 1 means on; these are operating states, not button words.
#define FRONT_DEFROST_FRAME_ID 0x383U
#define FRONT_DEFROST_DATA_LENGTH 8U
#define FRONT_DEFROST_INDEX 4U
#define FRONT_DEFROST_SHIFT 3U
#define FRONT_DEFROST_MASK 0x03U
#define REAR_DEFROST_FRAME_ID 0x147U
#define REAR_DEFROST_DATA_LENGTH 8U
#define REAR_DEFROST_INDEX 0U
#define REAR_DEFROST_SHIFT 6U
#define REAR_DEFROST_MASK 0x03U

// Official DATC4 frame (219054.dbc, 0x5F8) byte 7, 0.5 C per count, -40 C.
// Not seen in the Ioniq 5 captures, but decode it when a car broadcasts it.
#define CABIN_TEMP_FRAME_ID 0x5F8U
#define CABIN_TEMP_DATA_LENGTH 8U
#define CABIN_TEMP_INDEX 7U

// Charging power: 0x3B7 (OBC_02_200ms_2) byte 3, 0.1 kW per count. Measured, not
// a negotiated limit: 0x60 = 9.6 kW, 0x5F = 9.5 kW and 0x0E = 1.4 kW across
// three captures whose real draw differs by 6.9x, and it ramps 0 -> 95 over ~14 s
// at session start. On the Ioniq 6 CCU hub the frame is re-addressed to the
// 29-bit 0x0EC3B502 (family base 0x3B5, index 2); same payload.
#define AC_CHARGING_POWER_INDEX 3U
#define AC_CHARGING_POWER_DATA_LENGTH 4U  // index 3 + 1
#define IS_AC_CHARGING_POWER_FRAME(frame_id) \
    ((frame_id) == 0x3B7U || (frame_id) == 0x0EC3B502U)

// DC charging power: 0x30E (VCMS_02_100ms_4) byte 6, 1 kW per count. A separate
// field from the measured AC power above. The Ioniq 6 / GV60 CCU hub remaps it
// to 0x0C030A04 (family base 0x30A, index 4); same payload.
#define DC_CHARGING_POWER_INDEX 6U
#define DC_CHARGING_POWER_DATA_LENGTH 7U  // index 6 + 1
#define IS_DC_CHARGING_POWER_FRAME(frame_id) \
    ((frame_id) == 0x30EU || (frame_id) == 0x0C030A04U)
#define DC_POWER_THRESHOLD 1U  // kW; 0 is a normal awake reading

// Is a charge-power sample fresh? A clock reading older than the sample means
// the clock was reset (or the sample predates the caller's epoch), which is
// treated as stale.
static bool power_sample_is_live(int64_t updated_at_us, int64_t now_us) {
    int64_t age_us = now_us - updated_at_us;

    return age_us >= 0 && age_us <= CHARGING_POWER_STALE_US;
}

// Is either charge-power source reporting right now? A fresh AC sample is
// enough: 0x3B7 only exists while a session runs. 0x30E also reads 0 while the
// VCMS is awake, so the DC field needs at least DC_POWER_THRESHOLD kW. 
// True for AC or DC charging.
// This is a little bit of a hack to cover for our lack of understanding of `0x038`.
// It might be possible to use `0x038` or other nearby frames to disambiguate the two
// byte 0 == `0x06` meanings, but that's not done yet and this works. 
static bool charging_power_is_live(int64_t now_us) {
    egmp_ac_charging_power_t ac_power;
    egmp_dc_charging_power_t dc_power;

    if (egmp_get_ac_charging_power(&ac_power)
            && power_sample_is_live(ac_power.updated_at_us, now_us)) {
        return true;
    }

    if (egmp_get_dc_charging_power(&dc_power)
            && power_sample_is_live(dc_power.updated_at_us, now_us)
            && dc_power.kw >= DC_POWER_THRESHOLD) {
        return true;
    }

    return false;
}

// A charging session is 0x038 byte 0's 0x06 with a live charge-power sample.
// A plugged-in, not-charging car reads 0x01, not 0x06, so it never reaches
// here. 
static bool charging_session_active(uint16_t power_status, int64_t now_us) {
    return POWER_STATUS_CHARGING_OR_WAKE(power_status)
           && charging_power_is_live(now_us);
}

#define CAR_BUS CAN_BUS_0
#if CAN_BUS_COUNT > 1
#define HEAD_UNIT_BUS CAN_BUS_1
#else
#define HEAD_UNIT_BUS CAN_BUS_0
#endif

#define SECONDS_UNTIL_START(elapsed, timeout) \
    (((elapsed) >= (timeout)) ? 0U : \
     (((timeout) - (elapsed)) / 1000000U))

#define SECONDS_UNTIL_STOP_RETRY(elapsed) \
    (((elapsed) >= PRECONDITION_RETRY_US) ? 0U : \
     ((PRECONDITION_RETRY_US - (elapsed)) / 1000000U))

static int64_t ts_elapsed(int64_t now, int64_t old) {
    return now - old;
}

// How long a start may take to reach fully started. The model latches from the
// first recognised status frame, so until then (and on platforms without status
// frames) this is the default; if it latches mid-countdown the display jumps up.
static int64_t started_timeout_us(void) {
    egmp_car_model_t model;
    if (egmp_get_car_model(&model) && model == EGMP_CAR_IONIQ6) {
        return PRECONDITION_STARTED_TIMEOUT_IONIQ6_US;
    }
    return PRECONDITION_STARTED_TIMEOUT_US;
}

// ********************* state machine outline *********************
//
// IDLE                       Preconditioning is not requested.
// REQUESTED                  Owns an enabled session and prevents the car from cancelling it.
// +- CAR_START_DELAY         Waits briefly after READY before a persistent-mode relaunch.
// +- START_BURST (initial)   Enables conditioning mode if needed, then the start sequence.
// +- WAIT_CONDITIONING_MODE  Waits for the car to report conditioning mode on, then for it to settle.
// +- WAIT_STARTING           Waits for the car to begin starting.
// +- WAIT_STARTED            Waits for preconditioning to become fully active.
// +- ACTIVE                  Monitors active preconditioning in every mode.
// +- MANAGED                 Waits between attempts while a repeating mode remains enabled.
// STOPPING                   Owns an active stop request.
// +- STOP_BURST (initial)    Sends the stop command sequence.
// +- WAIT_STOPPED            Waits for the car to confirm that it stopped.
//
// Global hooks decode input and status frames independently of the active state.

enum {
    EV_TOGGLE,          // activation input fired (short press release / long press hold)
    EV_STATUS_IDLE,     // car reports preconditioning off/idle
    EV_STATUS_STARTING, // car reports preconditioning starting
    EV_STATUS_STARTED,  // car reports preconditioning fully running
    EV_CAR_READY,       // car power entered READY (power-status edge)
    EV_CAR_NOT_READY,   // car power left READY (power-status edge)
    EV_TEMPERATURE_FRAME, // valid battery temperature sample received
    EV_SOC_BECAME_LOW,  // HV battery SoC crossed below the start cutoff
    EV_UTILITY_MODE,    // car entered utility mode
};

static const sm_state_t S_IDLE, S_REQUESTED, S_CAR_START_DELAY, S_START_BURST,
                        S_WAIT_CONDITIONING_MODE, S_WAIT_STARTING, S_WAIT_STARTED, S_ACTIVE,
                        S_MANAGED, S_STOPPING, S_STOP_BURST, S_WAIT_STOPPED;

static sm_t precon_sm;

// ********************* state machine context *********************
// context is grouped by owner. the `requested`, `managed`, and `stopping`
// structs are engine-managed (.ctx on their states): they belong to those
// states and their children, and the engine zeroes them on entry so they can
// never carry stale values across episodes. `platform` and `button` belong to
// the global hooks and are machine-wide.

typedef enum {
    PRECON_STATUS_UNKNOWN = 0,
    PRECON_STATUS_IDLE,
    PRECON_STATUS_STARTING,
    PRECON_STATUS_STARTED,
} precon_status_t;

// most recent power (READY) status reported by the car via the power-status
// frame. UNKNOWN until the first such frame, which never arrives on platforms
// where that frame is unavailable
typedef enum {
    READY_STATUS_UNKNOWN = 0,
    READY_STATUS_NOT_READY,
    READY_STATUS_READY,
} ready_status_t;

// Battery conditioning mode as most recently reported by the car on 0x25D.
typedef enum {
    CONDITIONING_MODE_UNKNOWN = 0, // no 0x25D seen yet
    CONDITIONING_MODE_DISABLED,
    CONDITIONING_MODE_ENABLED,
} conditioning_mode_t;

// why the current start attempt was launched. MANUAL must be zero: it is the
// entry argument plain sm_transition supplies
typedef enum {
    ATTEMPT_MANUAL = 0,  // activation button; shows the cluster countdown
    ATTEMPT_CAR_START,   // persistent-mode relaunch on a car-ready edge; shows the countdown
    ATTEMPT_PERIODIC,    // repeating-mode re-nudge; silent and one-shot
    ATTEMPT_BMU_RESTART, // status-only BMU restart; silent and not retried directly
    ATTEMPT_RESTORE,     // restored persistent mode on WiCAN startup; silent
} attempt_kind_t;

// Reason for entering STOPPING. Controls number of stop retries
// and the message displayed to the user.
typedef enum {
    STOP_REASON_USER = 0,
    STOP_REASON_UNEXPECTED_IDLE,
    STOP_REASON_TEMPERATURE_REACHED,
    STOP_REASON_LOW_SOC,
    STOP_REASON_CONDITIONING_MODE_OFF,
    STOP_REASON_START_BLOCKED,
    STOP_REASON_RETRIES_EXHAUSTED,
    STOP_REASON_UTILITY_MODE,
} stop_reason_t;

typedef uint8_t precondition_blockers_t;

enum {
    PRECONDITION_BLOCK_NONE = 0U,
    // Higher bits have higher display and stop-reason priority.
    // The car's conditioning mode being off only ranks above nothing: the
    // firmware turns it back on itself (see PRECONDITION_BLOCK_ABORTS), so a
    // car-imposed condition is the more useful thing to report.
    PRECONDITION_BLOCK_CONDITIONING_MODE_OFF = 1U << 0,
    PRECONDITION_BLOCK_BATTERY_WARM = 1U << 1,
    PRECONDITION_BLOCK_BATTERY_LOW_SOC = 1U << 2,
    PRECONDITION_BLOCK_UTILITY_MODE = 1U << 3,
};

// Blockers that stop a start attempt outright. Conditioning mode off is absent
// on purpose: the start burst turns the mode back on before its first start
// frame, so aborting on it would make that fix unreachable and leave the mode
// off for good. It is still ranked and reported, which is what names the failure
// when the mode never comes back.
#define PRECONDITION_BLOCK_ABORTS \
    (PRECONDITION_BLOCK_BATTERY_WARM | PRECONDITION_BLOCK_BATTERY_LOW_SOC \
     | PRECONDITION_BLOCK_UTILITY_MODE)

// owned by IDLE
static struct {
    // one-shot notice carried across the off-to-ready power cycle
    // when turning the car off implicitly disables an active Continuous session
    bool continuous_disabled_by_car_off;
    int64_t continuous_disabled_ready_at_us;
} idle;

// owned by REQUESTED and its children; describes the current session and its
// most recent start attempt. Attempt fields are dormant in ACTIVE and MANAGED.
static struct {
    // why this attempt was launched; set on entry from the transition argument
    attempt_kind_t kind;
    // timestamp of the start of the most recent start burst, used for retry timing and the countdown display
    int64_t last_attempt_ts;
    // number of times we've re-sent the start burst within the current request
    uint8_t retries;
    // does this attempt have to turn battery conditioning mode on before the
    // start command? latched on entry to START_BURST so the car's own reply to
    // the enable burst cannot cut that burst short
    bool conditioning_mode_first;
    // the enable burst already went out for this start command: the
    // confirmation wait timed out, so the follow-up start burst must send the
    // start sequence instead of repeating the enable (which would loop)
    bool mode_enable_already_sent;
    // timestamp of the first report that the car latched conditioning mode on
    // (zero until it arrives); the settle countdown measures from here
    int64_t mode_confirmed_ts;
} requested;

// owned by MANAGED: scheduling for periodic start bursts while a repeating
// mode is enabled but preconditioning is inactive
static struct {
    // next nudge (i.e. start burst) deadline; zero means no nudge is scheduled
    int64_t nudge_at_us;
} managed;

// owned by STOPPING and its children
static struct {
    // why the stop began; controls its one-shot popup and retry policy
    stop_reason_t reason;
    // timestamp of the start of the most recent stop burst, used for retry timing and the retry display
    int64_t last_attempt_ts;
    // number of times we've re-sent the stop burst within the current stop
    uint8_t retries;
} stopping;

// process-lifetime platform info
static struct {
    // most recent recognized preconditioning status reported by the car
    precon_status_t precon_status;
    // latest power (READY) status from the power-status frame; stays UNKNOWN on
    // platforms where that frame is unavailable. Shared with sleep/status
    // readers; relaxed accesses suffice because this value does not signal that
    // other shared data is ready to read.
    _Atomic ready_status_t ready_status;
    // raw bytes behind ready_status, kept for egmp_car_power_state() and
    // car_in_ready_or_above(): byte 0's low nibble in the low byte, byte 1 in
    // the high byte. Packed so a reader cannot mix bytes from two frames;
    // power_status_valid latches on the first frame that has byte 0.
    _Atomic uint16_t power_status;
    _Atomic bool power_status_valid;
    bool car_in_utility;
    // most recent battery conditioning mode reported by the car
    conditioning_mode_t conditioning_mode;
} platform;

static bool precon_status_available(void) {
    return platform.precon_status != PRECON_STATUS_UNKNOWN;
}

static bool ready_status_available(void) {
    return atomic_load_explicit(&platform.ready_status, memory_order_relaxed)
           != READY_STATUS_UNKNOWN;
}

// Does a start attempt have to turn battery conditioning mode on first? Only a
// confirmed "enabled" reading skips the enable burst: with no 0x25D yet (or a
// platform that never broadcasts one) it is sent anyway, since the command is
// idempotent and preconditioning depends on the mode being on.
static bool conditioning_mode_enable_needed(void) {
    return platform.conditioning_mode != CONDITIONING_MODE_ENABLED;
}

// activation button edge tracking, owned by the global hooks
static struct {
    // is the button currently held? tracked for edge detection
    bool pressed;
    // timestamp of the press edge, for short/long press detection
    int64_t press_start_ts;
    // has the current hold already triggered? (long press mode fires once per hold)
    bool long_press_fired;
} button;

static QueueHandle_t battery_temperature_queue = NULL;
static QueueHandle_t battery_soc_queue = NULL;
static QueueHandle_t ac_charging_power_queue = NULL;
static QueueHandle_t dc_charging_power_queue = NULL;
static QueueHandle_t battery_heater_queue = NULL;
static QueueHandle_t door_status_queue = NULL;
static QueueHandle_t front_defrost_queue = NULL;
static QueueHandle_t rear_defrost_queue = NULL;
static QueueHandle_t cabin_temperature_queue = NULL;
static QueueHandle_t driver_seat_queue = NULL;
static QueueHandle_t passenger_seat_queue = NULL;
static QueueHandle_t rear_left_seat_queue = NULL;
static QueueHandle_t rear_right_seat_queue = NULL;
static QueueHandle_t steering_wheel_heat_queue = NULL;
static QueueHandle_t trunk_status_queue = NULL;
static QueueHandle_t charge_port_queue = NULL;
static QueueHandle_t car_model_queue = NULL;
static QueueHandle_t car_power_queue = NULL;
static QueueHandle_t precondition_state_queue = NULL;
static QueueHandle_t precondition_toggle_queue = NULL;

// Current reasons that a start attempt cannot proceed.
static precondition_blockers_t precon_blockers = PRECONDITION_BLOCK_NONE;

// Update one blocker and report only its inactive-to-active edge.
static bool update_precon_blocker(precondition_blockers_t blocker, bool active) {
    bool was_active = (precon_blockers & blocker) != 0U;
    if (active) {
        precon_blockers |= blocker;
    } else {
        precon_blockers &= ~blocker;
    }
    return active && !was_active;
}

// Select the highest set bit, since the blocker enum itself defines priority.
static precondition_blockers_t primary_precon_blocker(void) {
    precondition_blockers_t remaining = precon_blockers;
    precondition_blockers_t primary = PRECONDITION_BLOCK_NONE;
    unsigned int bit = 1U;

    while (remaining != PRECONDITION_BLOCK_NONE) {
        if (remaining & 1U) {
            primary = (precondition_blockers_t)bit;
        }
        remaining >>= 1U;
        bit <<= 1U;
    }
    return primary;
}

// ********************* config snapshot *********************

// Config changes restart the firmware, so capture these values before the
// state machine is published to the tick and CAN tasks.
static struct {
    int8_t button_type;
    int8_t press_type;
    int8_t mode;
} precon_config;

// ********************* repeating-mode latch *********************

static bool repeating_mode(void) {
    return precon_config.mode == CONTINUOUS || precon_config.mode == PERSISTENT;
}

// RAM-only latch for continuous mode. Persistent mode, on the other hand,
// uses persistent_settings_(get|set)_precon_enabled, which has logic to
// asynchronously mirror the value to flash.
// This bool is owned by repeating_mode_enabled and set_repeating_enabled
// and shouldn't be accessed directly.
static bool continuous_enabled = false;

// is a repeating mode enabled? i.e. are we in continuous/persistent mode,
// with preconditioning toggled on?
static bool repeating_mode_enabled(void) {
    if (precon_config.mode == PERSISTENT) {
        return persistent_settings_get_precon_enabled();
    }
    return continuous_enabled;
}

static void set_repeating_enabled(bool enabled) {
    if (precon_config.mode == PERSISTENT) {
        persistent_settings_set_precon_enabled(enabled);
    } else {
        continuous_enabled = enabled;
    }
}

// ********************* notifications *********************

static const char *precondition_mode_name(bool abbreviated) {
    switch (precon_config.mode) {
        case PERSISTENT:
            return abbreviated ? "Pers." : "Persistent";
        case CONTINUOUS:
            return abbreviated ? "Cont." : "Continuous";
        default:
            return "Once";
    }
}

static int display_temperature(int celsius) {
    if (!config_server_temperature_fahrenheit()) {
        return celsius;
    }
    // Whole Celsius degrees produce distinct nearest Fahrenheit integers.
    // Division truncates toward zero, so round negative numerators separately.
    int n = 9 * celsius + 160;
    return n >= 0 ? (n + 2) / 5 : (n - 2) / 5;
}

// Signed-byte Celsius readings need at most "-198°F" plus the NUL byte.
#define TEMPERATURE_TEXT_SIZE 8U

// Return caller-owned text so multiple temperatures can share one snprintf.
static char *format_temperature(int celsius, char text[TEMPERATURE_TEXT_SIZE]) {
    snprintf(text, TEMPERATURE_TEXT_SIZE, "%d°%c", display_temperature(celsius),
             config_server_temperature_fahrenheit() ? 'F' : 'C');
    return text;
}

static void show_once_blocker_notice(precondition_blockers_t blocker) {
    char message[48];
    if (blocker == PRECONDITION_BLOCK_UTILITY_MODE) {
        track_popup_show_error("Once: can't start in utility mode");
        return;
    }

    if (blocker == PRECONDITION_BLOCK_BATTERY_LOW_SOC) {
        egmp_soc_t soc;
        if (egmp_get_battery_soc(&soc)) {
            snprintf(message, sizeof(message),
                     "Once: SoC too low: %u%s%% < %u%%",
                     soc.raw / 2U, soc.raw % 2U ? ".5" : "",
                     PRECONDITION_BATTERY_SOC_CUTOFF_PCT);
        } else {
            snprintf(message, sizeof(message),
                     "Once: SoC too low: < %u%%",
                     PRECONDITION_BATTERY_SOC_CUTOFF_PCT);
        }
        track_popup_show_error(message);
        return;
    }

    if (blocker == PRECONDITION_BLOCK_BATTERY_WARM) {
        egmp_temperature_t temperature;
        char current[TEMPERATURE_TEXT_SIZE];
        char target[TEMPERATURE_TEXT_SIZE];
        format_temperature(PRECONDITION_BATTERY_TEMPERATURE_CUTOFF_C, target);
        if (egmp_get_battery_temperature(&temperature)) {
            snprintf(message, sizeof(message),
                     "Once: temp too high: %s ≥ %s",
                     format_temperature(temperature.min_c, current), target);
        } else {
            snprintf(message, sizeof(message),
                     "Once: temp too high: ≥ %s", target);
        }
        track_popup_show_error(message);
    }
}

static void show_repeating_soc_notice(void) {
    char message[48];
    snprintf(message, sizeof(message),
             "%s: resuming when SoC ≥ %u%%",
             precondition_mode_name(true), PRECONDITION_BATTERY_SOC_CUTOFF_PCT);
    track_popup_show_warning(message);
}

static void show_repeating_utility_notice(void) {
    char message[48];
    snprintf(message, sizeof(message),
             "%s: blocked by utility mode",
             precondition_mode_name(false));
    track_popup_show_warning(message);
}

static void show_repeating_maintaining_notice(void) {
    egmp_temperature_t temperature;
    char message[64];
    char current[TEMPERATURE_TEXT_SIZE];
    char target[TEMPERATURE_TEXT_SIZE];
    format_temperature(PRECONDITION_BATTERY_TEMPERATURE_CUTOFF_C, target);
    if (egmp_get_battery_temperature(&temperature)) {
        snprintf(message, sizeof(message),
                 "%s: maintaining %s (%s now)",
                 precondition_mode_name(true), target,
                 format_temperature(temperature.min_c, current));
    } else {
        snprintf(message, sizeof(message),
                 "%s: maintaining %s", precondition_mode_name(false), target);
    }
    track_popup_show_info(message);
}

// Manual starts and persistent car-restart resumes are user-visible. Periodic
// nudges and BMU-observed restarts are silent.
static void show_request_started_notice(void) {
    if (requested.kind != ATTEMPT_MANUAL && requested.kind != ATTEMPT_CAR_START) {
        return;
    }

    precondition_blockers_t blocker = primary_precon_blocker();
    if (precon_config.mode == ONCE) {
        if (blocker == PRECONDITION_BLOCK_NONE) {
            egmp_temperature_t temperature;
            char message[48];
            if (egmp_get_battery_temperature(&temperature)) {
                char current[TEMPERATURE_TEXT_SIZE];
                snprintf(message, sizeof(message),
                         "Once: starting (%s now)",
                         format_temperature(temperature.min_c, current));
            } else {
                snprintf(message, sizeof(message), "Once: starting");
            }
            track_popup_show_info(message);
        }
        // Blocked starts announce their error on entry to STOPPING.
        return;
    }

    if (blocker == PRECONDITION_BLOCK_BATTERY_LOW_SOC) {
        show_repeating_soc_notice();
    } else if (blocker == PRECONDITION_BLOCK_UTILITY_MODE) {
        show_repeating_utility_notice();
    } else {
        // Repeating modes announce the target temp even when the current
        // temperature has already reached it.
        show_repeating_maintaining_notice();
    }
}

static stop_reason_t once_stop_reason(void) {
    switch (primary_precon_blocker()) {
        case PRECONDITION_BLOCK_BATTERY_LOW_SOC:
            return STOP_REASON_LOW_SOC;
        case PRECONDITION_BLOCK_BATTERY_WARM:
            return STOP_REASON_TEMPERATURE_REACHED;
        case PRECONDITION_BLOCK_UTILITY_MODE:
            return STOP_REASON_UTILITY_MODE;
        case PRECONDITION_BLOCK_CONDITIONING_MODE_OFF:
            return STOP_REASON_CONDITIONING_MODE_OFF;
        default:
            return STOP_REASON_UNEXPECTED_IDLE;
    }
}

static void show_stopping_notice(stop_reason_t reason) {
    if (reason != STOP_REASON_USER && precon_config.mode != ONCE) {
        ESP_LOGE(TAG, "Stop reason %d is only valid in Once mode; current mode is %d",
                 reason, precon_config.mode);
        configASSERT(false);
        return;
    }

    char message[48];
    switch (reason) {
        case STOP_REASON_USER:
            snprintf(message, sizeof(message), "%s: stopping",
                     precondition_mode_name(false));
            track_popup_show_info(message);
            break;
        case STOP_REASON_UNEXPECTED_IDLE:
            // TODO(ejones): Consider the situation that preconditioning was stopped
            // by the BMU due to temperature or SoC. It's possible that we process
            // the BMU's precon idle signal before we process the temp/SoC reason,
            // leading to this message appearing spuriously. If we want to address this,
            // we could delay the popup for some fixed interval in this case to see if
            // we can retroactively learn the reason the BMU stopped preconditioning.
            track_popup_show_warning("Once: stopping (unknown reason)");
            break;
        case STOP_REASON_TEMPERATURE_REACHED: {
            char target[TEMPERATURE_TEXT_SIZE];
            snprintf(message, sizeof(message),
                     "Once: stopping (reached %s)",
                     format_temperature(PRECONDITION_BATTERY_TEMPERATURE_CUTOFF_C, target));
            track_popup_show_info(message);
            break;
        }
        case STOP_REASON_LOW_SOC:
            snprintf(message, sizeof(message),
                     "Once: stopping (<%u%% SoC)",
                     PRECONDITION_BATTERY_SOC_CUTOFF_PCT);
            track_popup_show_warning(message);
            break;
        case STOP_REASON_START_BLOCKED:
            show_once_blocker_notice(primary_precon_blocker());
            break;
        case STOP_REASON_CONDITIONING_MODE_OFF:
            // The session ended and the car reports the mode off: the start
            // burst's enable phase did not stick.
            track_popup_show_warning("Once: stopping (cond. mode off)");
            break;
        case STOP_REASON_RETRIES_EXHAUSTED:
            // A mode that never came back is the likelier cause than the retry
            // budget, so name it instead of blaming the retries.
            if ((precon_blockers & PRECONDITION_BLOCK_CONDITIONING_MODE_OFF) != 0U) {
                track_popup_show_error("Once: start failed (cond. mode off)");
            } else {
                track_popup_show_error("Once: start failed (out of retries)");
            }
            break;
        case STOP_REASON_UTILITY_MODE:
            track_popup_show_info("Once: utility mode stopped precon.");
            break;
    }
}

// ********************* CAN tx helpers *********************

// burst_tick counts up from 0 within the burst
static void send_conditioning_mode_enable_msg(uint32_t burst_tick) {
    twai_message_t packet = {0};
    packet.identifier = 0x0C7U;
    packet.data_length_code = 8U;
    if (burst_tick < CONDITIONING_MODE_PHASE1_TICKS) {
        // send 000000F007000000 to 0x0C7
        packet.data[3] = 0xF0U;
    } else {
        // send 000000E007000000 to 0x0C7
        packet.data[3] = 0xE0U;
    }
    packet.data[4] = 0x07U;
    can_send(CAR_BUS, &packet, 1);
}

// burst_tick counts up from 0 within the burst
static void send_precondition_start_msg(uint32_t burst_tick) {
    twai_message_t packet = {0};
    packet.identifier = 0x0C7U;
    packet.data_length_code = 8U;
    if (burst_tick < PRECONDITION_START_PHASE1_TICKS) {
        // send 0000004003000000 to 0x0C7
        packet.data[3] = 0x40U;
        packet.data[4] = 0x03U;
    } else {
        // send 000000E007000000 to 0x0C7
        packet.data[3] = 0xE0U;
        packet.data[4] = 0x07U;
    }
    // TODO(ejones): ensure that blocking for 1 tick is the right move here and elsewhere
    can_send(CAR_BUS, &packet, 1);
}

static void send_precondition_stop_msg(uint32_t burst_tick) {
    twai_message_t packet = {0};
    packet.identifier = 0x0C7U;
    packet.data_length_code = 8U;
    if (burst_tick >= PRECONDITION_STOP_PHASE1_TICKS) {
        // send 000000E007000000 to 0x0C7 (phase 1 sends all-zero data)
        packet.data[3] = 0xE0U;
        packet.data[4] = 0x07U;
    }
    can_send(CAR_BUS, &packet, 1);
}

// ********************* shared state helpers *********************

// 0x4E8/0x4CC countdown display while a start is in flight
// (shared by START_BURST, WAIT_STARTING, and WAIT_STARTED)
static fwd_result_t starting_display_fwd(sm_t *sm, twai_message_t *to_send, can_bus_t fwd_bus) {
    if (fwd_bus != CAR_BUS) {
        return FWD_PASSTHROUGH;
    }
    // periodic re-nudges and observed BMU restarts don't touch the cluster;
    // manual and car-start attempts show the countdown
    if (requested.kind == ATTEMPT_PERIODIC || requested.kind == ATTEMPT_BMU_RESTART) {
        return FWD_PASSTHROUGH;
    }
    // the countdown belongs to the start command; don't paint it while the mode
    // is still being enabled
    if (requested.conditioning_mode_first) {
        return FWD_PASSTHROUGH;
    }
    // the display only runs until the car confirms preconditioning fully
    // started, which can happen mid-burst, before we route to ACTIVE
    if (platform.precon_status == PRECON_STATUS_STARTED) {
        return FWD_PASSTHROUGH;
    }
    if (to_send->identifier == 0x4E8U) {
        int64_t time_since_last_attempt = ts_elapsed(sm_now(sm), requested.last_attempt_ts);
        int64_t started_timeout = started_timeout_us();
        set_0x4e8_distance_flag(
            to_send,
            SECONDS_UNTIL_START(time_since_last_attempt, started_timeout),
            // display retry count in tenths digit
            precon_status_available() ? (requested.retries % 10U) : 0U,
            precon_status_available() ? (requested.retries == 0U ? DIST_UNIT_YD : DIST_UNIT_KM) : DIST_UNIT_M,
            // switch to the destination flag once the car confirms it's starting
            precon_status_available() ? (platform.precon_status == PRECON_STATUS_STARTING ? FLAG_DESTINATION : FLAG_BLUE_1) : FLAG_BLUE_4
        );
        return FWD_MODIFIED;
    }
    if (to_send->identifier == 0x4CCU) {
        to_send->data[0] = 0x02U;
        return FWD_MODIFIED;
    }
    return FWD_PASSTHROUGH;
}

// 0x4E8/0x4CC retry display while a stop is in flight
// (shared by STOP_BURST and WAIT_STOPPED)
static fwd_result_t stopping_display_fwd(sm_t *sm, twai_message_t *to_send, can_bus_t fwd_bus) {
    if (fwd_bus != CAR_BUS) {
        return FWD_PASSTHROUGH;
    }
    // only display when we can actually confirm/retry the stop, and hide it
    // once retries are exhausted (including the retryless cleanup stop)
    if (!precon_status_available() || stopping.retries >= PRECONDITION_MAX_RETRIES) {
        return FWD_PASSTHROUGH;
    }
    if (to_send->identifier == 0x4E8U) {
        int64_t time_since_last_attempt = ts_elapsed(sm_now(sm), stopping.last_attempt_ts);
        set_0x4e8_distance_flag(
            to_send,
            SECONDS_UNTIL_STOP_RETRY(time_since_last_attempt),
            // display retry count in tenths digit
            stopping.retries % 10U,
            stopping.retries == 0U ? DIST_UNIT_FT : DIST_UNIT_MI,
            FLAG_NONE
        );
        return FWD_MODIFIED;
    }
    if (to_send->identifier == 0x4CCU) {
        to_send->data[0] = 0x02U;
        return FWD_MODIFIED;
    }
    return FWD_PASSTHROUGH;
}

// a start attempt timed out: retry the burst, or give up
static void start_timeout(sm_t *sm) {
    if (requested.kind == ATTEMPT_PERIODIC || requested.kind == ATTEMPT_BMU_RESTART) {
        // Periodic bursts and BMU-observed restarts are one-shot: go back to
        // waiting in MANAGED without issuing an immediate retry.
        sm_transition(sm, &S_MANAGED);
    } else if (requested.retries < PRECONDITION_MAX_RETRIES) {
        // manual or car-start attempt timed out => continue with retry logic
        requested.retries++;
        sm_transition(sm, &S_START_BURST);
    } else if (repeating_mode_enabled()) {
        // retries exhausted in a repeating mode => go back to waiting in MANAGED
        sm_transition(sm, &S_MANAGED);
    } else {
        // retries exhausted in once mode => send stop request w/o retrying (then IDLE)
        sm_transition_arg(sm, &S_STOPPING, STOP_REASON_RETRIES_EXHAUSTED);
    }
}

// ********************* IDLE *********************

static void idle_enter(sm_t *sm) {
    bool disabled_by_car_off = sm_entry_arg(sm) != 0;
    idle.continuous_disabled_by_car_off = disabled_by_car_off
                                       && precon_config.mode == CONTINUOUS;
    if (repeating_mode() && repeating_mode_enabled()) {
        // the WiCAN just booted and restored persistent mode from flash
        // => wait in MANAGED for car to boot
        sm_transition_arg(sm, &S_MANAGED, ATTEMPT_RESTORE);
    }
}

static void idle_tick(sm_t *sm) {
    if (idle.continuous_disabled_by_car_off && car_in_ready()
            && ts_elapsed(sm_now(sm), idle.continuous_disabled_ready_at_us)
                    >= PRECONDITION_CAR_START_DELAY_US) {
        idle.continuous_disabled_by_car_off = false;
        track_popup_show_info("Continuous: disabled by car restart");
    }
}

static bool idle_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_TOGGLE:
            sm_transition(sm, &S_REQUESTED);
            return true;
        case EV_CAR_READY:
            if (idle.continuous_disabled_by_car_off) {
                idle.continuous_disabled_ready_at_us = sm_now(sm);
            }
            return true;
    }
    return false;
}

// ********************* REQUESTED (superstate) *********************

static void requested_enter(sm_t *sm) {
    requested.kind = (attempt_kind_t)sm_entry_arg(sm);
    if (repeating_mode()) {
        set_repeating_enabled(true);
    }
    show_request_started_notice();
    if (requested.kind == ATTEMPT_BMU_RESTART) {
        requested.last_attempt_ts = sm_now(sm);
        // The status event already tells us how far the BMU got, so skip the
        // default start burst.
        sm_transition(sm, platform.precon_status == PRECON_STATUS_STARTED
                          ? &S_ACTIVE : &S_WAIT_STARTED);
    }
}

static bool requested_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_TOGGLE:
            // debounce between start and stop
            if (sm_time_in_us(sm, &S_REQUESTED) > PRECONDITION_DEBOUNCE_US) {
                sm_transition_arg(sm, &S_STOPPING, STOP_REASON_USER);
            }
            return true;
        case EV_CAR_NOT_READY:
            // the car turning off already ended preconditioning: abandon the
            // session silently; there is nothing left to stop on the bus
            if (precon_config.mode == PERSISTENT && repeating_mode_enabled()) {
                // wait in MANAGED for the next car_ready rising edge.
                // when MANAGED is already the leaf this is a self-transition,
                // which usefully resets its stale start-burst ctx
                sm_transition(sm, &S_MANAGED);
            } else {
                sm_transition_arg(sm, &S_IDLE, true);
            }
            return true;
        case EV_SOC_BECAME_LOW:
            // The delayed car-start attempt announces low SoC after restore.
            // Keep restore silent to avoid showing the same popup twice.
            if (repeating_mode() && requested.kind != ATTEMPT_RESTORE) {
                show_repeating_soc_notice();
            }
            return true;
        case EV_UTILITY_MODE:
            if (precon_config.mode == ONCE) {
                sm_transition_arg(sm, &S_STOPPING, STOP_REASON_UTILITY_MODE);
            } else {
                show_repeating_utility_notice();
                sm_transition(sm, &S_MANAGED);
            }
            return true;
    }
    return false;
}

// the MITM runs for every child of REQUESTED, including ACTIVE and MANAGED:
// the head unit must not be able to cancel an enabled session
static fwd_result_t requested_fwd(sm_t *sm, twai_message_t *to_send, can_bus_t fwd_bus) {
    if (fwd_bus != CAR_BUS) {
        return FWD_PASSTHROUGH;
    }
    // Block head-unit commands that could cancel preconditioning, but always
    // forward utility requests. Repeating modes stay under REQUESTED in MANAGED,
    // so also allow other control frames while utility mode is tracked by READY
    // edges. Without READY frames, the utility latch cannot be cleared.
    if (IS_BMU_CONTROL_FRAME(to_send->identifier)
            && !is_utility_request(to_send)
            && !(ready_status_available() && platform.car_in_utility)) {
        return FWD_BLOCK;
    }
    // MITM 0x4ED while preconditioning is requested
    if (to_send->identifier == 0x4EDU) {
        to_send->data[5] = 0x10U;
        to_send->data[6] = 0xA0U;
        to_send->data[7] = 0x00U;
        return FWD_MODIFIED;
    }
    return FWD_PASSTHROUGH;
}

static void requested_exit(sm_t *sm) {
    if (repeating_mode()) {
        set_repeating_enabled(false);
    }
}

// ********************* REQUESTED / CAR_START_DELAY *********************

static void car_start_delay_tick(sm_t *sm) {
    if (sm_time_in_us(sm, &S_CAR_START_DELAY) >= PRECONDITION_CAR_START_DELAY_US) {
        // Re-enter REQUESTED so the attempt context starts fresh and records
        // that this is the persistent-mode relaunch rather than a manual try.
        sm_transition_arg(sm, &S_REQUESTED, ATTEMPT_CAR_START);
    }
}

// ********************* REQUESTED / START_BURST *********************

// Abort an in-progress start attempt when precon is known to be blocked. The
// conditioning-mode blocker is deliberately not one of these: the start burst
// turns the mode back on, so aborting would make that unreachable.
static bool abort_start_if_blocked(sm_t *sm) {
    precondition_blockers_t blocker = primary_precon_blocker();
    if ((blocker & PRECONDITION_BLOCK_ABORTS) == PRECONDITION_BLOCK_NONE) {
        return false;
    }

    if (blocker == PRECONDITION_BLOCK_BATTERY_LOW_SOC) {
        egmp_soc_t soc;
        if (egmp_get_battery_soc(&soc)) {
            ESP_LOGI(TAG, "Attempt blocked: HV battery SoC is %u.%u%%",
                     soc.raw / 2U, (soc.raw % 2U) * 5U);
        }
    } else if (blocker == PRECONDITION_BLOCK_UTILITY_MODE) {
        ESP_LOGI(TAG, "Attempt blocked: car is in utility mode");
    } else {
        egmp_temperature_t temperature;
        if (egmp_get_battery_temperature(&temperature)) {
            ESP_LOGI(TAG, "Attempt blocked: battery minimum temperature is %d C", temperature.min_c);
        }
    }

    if (precon_config.mode == ONCE) {
        // Popup message handled by stopping_enter
        sm_transition_arg(sm, &S_STOPPING, STOP_REASON_START_BLOCKED);
    } else {
        sm_transition(sm, &S_MANAGED);
    }
    return true;
}

// retry timers and the countdown display measure from the moment the burst began
static void start_burst_enter(sm_t *sm) {
    // The enable burst is sent once per start command: WAIT_CONDITIONING_MODE
    // sets this when it gave up waiting, so the follow-up burst goes straight to
    // the start sequence instead of enabling the mode again.
    bool mode_enable_sent = requested.mode_enable_already_sent;
    requested.mode_enable_already_sent = false;
    // Latch the conditioning-mode check for the whole burst: the car's reply to
    // our own enable command flips 0x25D within one frame period, and that must
    // not truncate the burst still in flight.
    requested.conditioning_mode_first = !mode_enable_sent && conditioning_mode_enable_needed();
    if (requested.conditioning_mode_first) {
        // an earlier attempt's report must not shorten this attempt's settle
        requested.mode_confirmed_ts = 0;
    } else {
        // Only the start sequence itself starts the retry and countdown clocks:
        // an attempt that has to enable the mode first must not spend that time
        // out of its retry budget.
        requested.last_attempt_ts = sm_now(sm);
    }
    abort_start_if_blocked(sm);
}

static void start_burst_tick(sm_t *sm) {
    if (abort_start_if_blocked(sm)) {
        return;
    }
    uint32_t t = sm_ticks_in_state(sm);
    // turn the car's battery conditioning mode on before asking it to start
    // preconditioning; the enable burst keeps the check's pace, one frame per
    // tick
    if (requested.conditioning_mode_first) {
        send_conditioning_mode_enable_msg(t);
        // The car refuses the start command while its latched mode still reads
        // off, so the start sequence has to wait for it to confirm (it reports
        // the new state a frame period or two after the burst).
        if (t + 1U >= CONDITIONING_MODE_TICKS) {
            sm_transition(sm, &S_WAIT_CONDITIONING_MODE);
        }
        return;
    }
    send_precondition_start_msg(t);
    // Status events deliberately do not cut the burst short. After all start
    // messages are sent, route using the car's latest reported status.
    if (t + 1U >= PRECONDITION_START_TICKS) {
        switch (platform.precon_status) {
            case PRECON_STATUS_STARTED:
                sm_transition(sm, &S_ACTIVE);
                break;
            case PRECON_STATUS_STARTING:
                sm_transition(sm, &S_WAIT_STARTED);
                break;
            default:
                sm_transition(sm, &S_WAIT_STARTING);
                break;
        }
    }
}

// ********************* REQUESTED / WAIT_CONDITIONING_MODE *********************

// The enable burst asks the car to latch conditioning mode on; it reports the
// result on 0x25D, and a start command that arrives while the latch still reads
// off is refused. So the start sequence only goes out once the report agrees.
// Without this separation the start burst raced the confirmation and the
// attempt cost a full 10 s retry interval before the car accepted it.
//
// The report alone is not enough: the car still refuses a start command sent
// right after the enable transaction, so the start sequence waits a settle
// period past the report. Waiting only for the report left the first attempt
// refused and cost the full retry interval anyway.
//
// The timeout is a safety valve: if the car never reports (no 0x25D on this
// platform, or the enable was ignored), fall back to the start command anyway.
// The burst's entry flag keeps that fallback from repeating the enable, which
// would otherwise loop on the enable forever and never send a start frame.
static void wait_conditioning_mode_tick(sm_t *sm) {
    if (abort_start_if_blocked(sm)) {
        return;
    }
    if (!conditioning_mode_enable_needed()) {
        // confirmed: start the settle countdown on the first report seen here
        if (requested.mode_confirmed_ts == 0) {
            requested.mode_confirmed_ts = sm_now(sm);
        }
        if (ts_elapsed(sm_now(sm), requested.mode_confirmed_ts) < CONDITIONING_MODE_SETTLE_US) {
            return;
        }
        // settled: this entry sees the mode already on, so it sends a bare start
        // burst
        sm_transition(sm, &S_START_BURST);
    } else if (sm_time_in_us(sm, &S_WAIT_CONDITIONING_MODE) >= CONDITIONING_MODE_CONFIRM_TIMEOUT_US) {
        requested.mode_enable_already_sent = true;
        sm_transition(sm, &S_START_BURST);
    }
}

// ********************* REQUESTED / WAIT_STARTING *********************

static void wait_starting_tick(sm_t *sm) {
    if (abort_start_if_blocked(sm)) {
        return;
    }
    int64_t time_since_last_attempt = ts_elapsed(sm_now(sm), requested.last_attempt_ts);
    if (!precon_status_available()) {
        // without status frames we can't confirm or retry anything; after the
        // timeout, assume it worked so the countdown display goes away
        if (time_since_last_attempt > started_timeout_us()) {
            sm_transition(sm, &S_ACTIVE);
        }
        return;
    }
    if (time_since_last_attempt > PRECONDITION_RETRY_US) {
        start_timeout(sm);
    }
}

static bool wait_starting_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_STATUS_STARTING:
            sm_transition(sm, &S_WAIT_STARTED);
            return true;
        case EV_STATUS_STARTED:
            sm_transition(sm, &S_ACTIVE);
            return true;
        case EV_STATUS_IDLE:
            // expected; BMU usually takes a little while to register the start burst
            return true;
    }
    return false;
}

// ********************* REQUESTED / WAIT_STARTED *********************

static void wait_started_tick(sm_t *sm) {
    if (abort_start_if_blocked(sm)) {
        return;
    }
    // the car said "starting" but hasn't reached fully started
    // (i.e. we got 2AD 05 but not 15 after a long time)
    int64_t time_since_last_attempt = ts_elapsed(sm_now(sm), requested.last_attempt_ts);
    if (time_since_last_attempt > started_timeout_us()) {
        start_timeout(sm);
    }
}

static bool wait_started_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_STATUS_STARTED:
            sm_transition(sm, &S_ACTIVE);
            return true;
        case EV_STATUS_STARTING:
            // still starting; keep waiting
            return true;
        case EV_STATUS_IDLE:
            // a bit odd; we previously got "starting", but now the BMU is showing "idle".
            // perhaps the SoC/temp conditions are no longer met?
            // let's just keep retrying on the started timeout for now.
            return true;
    }
    return false;
}

// ********************* REQUESTED / ACTIVE *********************
// Preconditioning is currently enabled.

static bool active_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_STATUS_STARTED:
        case EV_STATUS_STARTING:
            // Once running, wait for an explicit idle status to end the run.
            // (EV_STATUS_STARTING here should never actually happen here afaik)
            return true;
        case EV_STATUS_IDLE:
            if (repeating_mode()) {
                // Keep repeating-mode on and wait before asking the
                // BMU to start again.
                sm_transition(sm, &S_MANAGED);
            } else {
                // Once mode actively stops. This, together with the stopping
                // MITM, prevents preconditioning from restarting after the
                // battery falls back below the target temperature. The latest
                // blocker snapshot supplies a best-effort reason for the popup.
                sm_transition_arg(sm, &S_STOPPING, once_stop_reason());
            }
            return true;
    }
    return false;
}

// ********************* REQUESTED / MANAGED *********************
// Continuous/persistent modes only. In this state, the user is
// actively requesting preconditioning, but it is not currently started
// due to restrictions on SoC/temp/etc.

static void managed_enter(sm_t *sm) {
    // Already cold (or temperature unknown): use the normal retry interval.
    // Warm: wait for a cool frame to start the 3 minute wait.
    managed.nudge_at_us = (precon_blockers & PRECONDITION_BLOCK_BATTERY_WARM)
                         ? 0 : sm_now(sm) + REPEATING_MODE_RETRY_INTERVAL_US;
}

static void managed_tick(sm_t *sm) {
    if (car_in_ready() && managed.nudge_at_us != 0
            // only car-imposed blockers hold nudges back: a nudge is how the
            // mode-off blocker gets retried
            && (precon_blockers & PRECONDITION_BLOCK_ABORTS) == PRECONDITION_BLOCK_NONE
            && sm_now(sm) >= managed.nudge_at_us) {
        // targets the parent, so REQUESTED exits and re-enters: fresh attempt
        // ctx, kind set from the entry argument, descend into START_BURST
        sm_transition_arg(sm, &S_REQUESTED, ATTEMPT_PERIODIC);
    }
}

static bool managed_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_TEMPERATURE_FRAME:
            if (precon_blockers & PRECONDITION_BLOCK_BATTERY_WARM) {
                // Battery warm => don't do any retries
                managed.nudge_at_us = 0;
            } else if (managed.nudge_at_us == 0) {
                // Battery became cool => wait 3 minutes, then do periodic retries
                managed.nudge_at_us = sm_now(sm) + REPEATING_MODE_COOL_WAIT_US;
            }
            return true;
        case EV_STATUS_IDLE:
            return true;
        case EV_STATUS_STARTING:
        case EV_STATUS_STARTED:
            // The BMU has restarted preconditioning on its own:
            // start a new silent attempt that skips the start burst.
            sm_transition_arg(sm, &S_REQUESTED, ATTEMPT_BMU_RESTART);
            return true;
        case EV_CAR_READY:
            // persistent mode relaunches after the car has had time to finish
            // coming up in READY
            if (precon_config.mode == PERSISTENT) {
                sm_transition(sm, &S_CAR_START_DELAY);
            }
            return true;
    }
    // EV_TOGGLE and EV_CAR_NOT_READY bubble to REQUESTED
    return false;
}

// ********************* STOPPING (superstate) *********************

// The entry argument states why the stop began. Blocked starts and exhausted
// start retries use one cleanup burst without retries or a stop countdown.
// Utility cancellations and stops blocked by utility mode skip the burst;
// normal stops confirm and retry.
static void stopping_enter(sm_t *sm) {
    stopping.reason = (stop_reason_t)sm_entry_arg(sm);
    show_stopping_notice(stopping.reason);
    if (stopping.reason == STOP_REASON_UTILITY_MODE
            || (precon_blockers & PRECONDITION_BLOCK_UTILITY_MODE)) {
        // Stop commands would interrupt utility mode, even for a user-requested stop.
        sm_transition(sm, &S_IDLE);
        return;
    }
    stopping.retries = (stopping.reason == STOP_REASON_START_BLOCKED
                       || stopping.reason == STOP_REASON_RETRIES_EXHAUSTED)
                     ? PRECONDITION_MAX_RETRIES : 0U;
}

static bool stopping_event(sm_t *sm, sm_event_t ev) {
    switch (ev) {
        case EV_TOGGLE:
            // activation while stopping restarts preconditioning
            sm_transition(sm, &S_REQUESTED);
            return true;
        case EV_CAR_NOT_READY:
            // the car turning off ended preconditioning anyway; abandon the stop
            sm_transition(sm, &S_IDLE);
            return true;
    }
    return false;
}

// ********************* STOPPING / STOP_BURST *********************

// retry timers and the retry display measure from the moment the burst began
static void stop_burst_enter(sm_t *sm) {
    stopping.last_attempt_ts = sm_now(sm);
}

static void stop_burst_tick(sm_t *sm) {
    uint32_t t = sm_ticks_in_state(sm);
    send_precondition_stop_msg(t);
    if (t + 1U >= PRECONDITION_STOP_TICKS) {
        // without status frames there's no confirmation or retry to wait for
        sm_transition(sm, precon_status_available() ? &S_WAIT_STOPPED : &S_IDLE);
    }
}

static bool stop_burst_event(sm_t *sm, sm_event_t ev) {
    if (ev == EV_STATUS_IDLE) {
        // deliberately not treated as confirmation: the stop only counts as
        // confirmed once the full burst has been sent
        return true;
    }
    return false;
}

// ********************* STOPPING / WAIT_STOPPED *********************

static void wait_stopped_tick(sm_t *sm) {
    int64_t time_since_last_attempt = ts_elapsed(sm_now(sm), stopping.last_attempt_ts);
    if (time_since_last_attempt > PRECONDITION_RETRY_US) {
        if (stopping.retries < PRECONDITION_MAX_RETRIES) {
            stopping.retries++;
            sm_transition(sm, &S_STOP_BURST);
        } else {
            // give up; the retry display is already hidden at max retries
            sm_transition(sm, &S_IDLE);
        }
    }
}

static bool wait_stopped_event(sm_t *sm, sm_event_t ev) {
    if (ev == EV_STATUS_IDLE) {
        sm_transition(sm, &S_IDLE);
        return true;
    }
    return false;
}

// ********************* state table *********************

static const sm_state_t S_IDLE = {
    .name = "idle",
    .ctx = &idle,
    .ctx_size = sizeof(idle),
    .enter = idle_enter,
    .tick = idle_tick,
    .event = idle_event,
};

static const sm_state_t S_REQUESTED = {
    .name = "requested",
    .initial = &S_START_BURST,
    .ctx = &requested,
    .ctx_size = sizeof(requested),
    .enter = requested_enter,
    .event = requested_event,
    .fwd = requested_fwd,
    .exit = requested_exit,
};

static const sm_state_t S_CAR_START_DELAY = {
    .name = "car-start-delay",
    .parent = &S_REQUESTED,
    .tick = car_start_delay_tick,
};

static const sm_state_t S_START_BURST = {
    .name = "start-burst",
    .parent = &S_REQUESTED,
    .enter = start_burst_enter,
    .tick = start_burst_tick,
    .fwd = starting_display_fwd,
};

static const sm_state_t S_WAIT_CONDITIONING_MODE = {
    .name = "wait-conditioning-mode",
    .parent = &S_REQUESTED,
    .tick = wait_conditioning_mode_tick,
    .fwd = starting_display_fwd,
};

static const sm_state_t S_WAIT_STARTING = {
    .name = "wait-starting",
    .parent = &S_REQUESTED,
    .tick = wait_starting_tick,
    .event = wait_starting_event,
    .fwd = starting_display_fwd,
};

static const sm_state_t S_WAIT_STARTED = {
    .name = "wait-started",
    .parent = &S_REQUESTED,
    .tick = wait_started_tick,
    .event = wait_started_event,
    .fwd = starting_display_fwd,
};

static const sm_state_t S_ACTIVE = {
    .name = "active",
    .parent = &S_REQUESTED,
    .event = active_event,
};

static const sm_state_t S_MANAGED = {
    .name = "managed",
    .parent = &S_REQUESTED,
    .ctx = &managed,
    .ctx_size = sizeof(managed),
    .enter = managed_enter,
    .tick = managed_tick,
    .event = managed_event,
};

static const sm_state_t S_STOPPING = {
    .name = "stopping",
    .initial = &S_STOP_BURST,
    .ctx = &stopping,
    .ctx_size = sizeof(stopping),
    .enter = stopping_enter,
    .event = stopping_event,
};

static const sm_state_t S_STOP_BURST = {
    .name = "stop-burst",
    .parent = &S_STOPPING,
    .enter = stop_burst_enter,
    .tick = stop_burst_tick,
    .event = stop_burst_event,
    .fwd = stopping_display_fwd,
};

static const sm_state_t S_WAIT_STOPPED = {
    .name = "wait-stopped",
    .parent = &S_STOPPING,
    .tick = wait_stopped_tick,
    .event = wait_stopped_event,
    .fwd = stopping_display_fwd,
};

// ********************* global hooks *********************

static void push_precondition_state(void);

static void precondition_global_tick(sm_t *sm) {
    track_popup_tick();

    // long press mode: trigger once when the hold crosses the threshold, without
    // waiting for the release frame. state only becomes pressed via the rx hook,
    // so this does nothing when the activation button is disabled
    if (button.pressed && !button.long_press_fired
            && precon_config.press_type == PRESS_LONG
            && ts_elapsed(sm_now(sm), button.press_start_ts) >= PRECONDITION_LONG_PRESS_US) {
        button.long_press_fired = true;
        sm_send_event(sm, EV_TOGGLE);
    }
    // web UI toggle requests are handled here, on the precondition task, so
    // the precondition state machine stays single-writer
    uint8_t toggle_cmd = 0;
    if (precondition_toggle_queue != NULL
            && xQueueReceive(precondition_toggle_queue, &toggle_cmd, 0) == pdTRUE) {
        sm_send_event(&precon_sm, EV_TOGGLE);
    }

    // replay queued remote commands (climate, locks) off the same tick
    climate_tick();

    push_precondition_state();
}

static egmp_seat_level_t seat_level_from_raw(uint8_t raw) {
    switch (raw) {
    case 0x12U:
    case 0x16U:
    case 0x11U:
        return EGMP_SEAT_LEVEL_OFF;
    case 0x32U:
    case 0x36U:
    case 0x31U:
        return EGMP_SEAT_LEVEL_LOW_HEAT;
    case 0x3AU:
    case 0x3EU:
    case 0x4EU:
        return EGMP_SEAT_LEVEL_MEDIUM_HEAT;
    case 0x42U:
    case 0x46U:
    case 0x41U:
        return EGMP_SEAT_LEVEL_HIGH_HEAT;
    case 0x1EU:
        return EGMP_SEAT_LEVEL_LOW_VENT;
    case 0x26U:
        return EGMP_SEAT_LEVEL_MEDIUM_VENT;
    case 0x2EU:
        return EGMP_SEAT_LEVEL_HIGH_VENT;
    default:
        return EGMP_SEAT_LEVEL_UNKNOWN;
    }
}

static void precondition_global_rx(sm_t *sm, const twai_message_t *to_push, can_bus_t rx_bus) {
    track_popup_rx(to_push, rx_bus);

    // 0x038/0x00C03503 power status: the low nibble of byte 0 reads 0x04 while
    // the car is in READY. only act on edges
    if (IS_POWER_STATUS_FRAME(to_push->identifier)
            && rx_bus == CAR_BUS
            && to_push->data_length_code >= 1U) {
        // Keep the raw bytes too, for egmp_car_power_state() and
        // car_in_ready_or_above(). A frame with only byte 0 still updates the
        // state; byte 1 stays zero when the frame is too short to carry it.
        uint16_t power_status = (uint16_t)(to_push->data[0] & POWER_STATUS_MASK);
        if (to_push->data_length_code >= 2U) {
            power_status |= (uint16_t)to_push->data[1] << 8U;
        }
        atomic_store_explicit(
            &platform.power_status, power_status, memory_order_relaxed
        );
        atomic_store_explicit(
            &platform.power_status_valid, true, memory_order_release
        );

        // A charging session is byte 0's 0x06 plus a live AC (0x3B7 /
        // 0x0EC3B502) or DC (0x30E / 0x0C030A04) charge-power sample.
        int64_t now_us = sm_now(sm);
        egmp_car_power_t power = {
            .charging_session = charging_session_active(power_status, now_us),
            .updated_at_us = now_us,
        };
        xQueueOverwrite(car_power_queue, &power);

        ready_status_t ready = POWER_STATUS_READY(to_push->data[0])
                               ? READY_STATUS_READY : READY_STATUS_NOT_READY;
        // UNKNOWN counts as not-ready, preserving the plain-bool edge behavior:
        // the first frame fires an event only if it reports READY
        bool was_ready = car_in_ready();
        bool is_ready = ready == READY_STATUS_READY;
        atomic_store_explicit(&platform.ready_status, ready, memory_order_relaxed);
        if (is_ready != was_ready) {
            ESP_LOGI(TAG, "car power: %s", is_ready ? "ready" : "off");
            // definitely out of utility mode if the car power changes
            // as that's the only way to leave utility mode
            // probably there's a value here corresponding to utility mode
            // let's find it later as NOT_READY is a fine catch-all that
            // should include utility mode
            platform.car_in_utility = false;
            update_precon_blocker(PRECONDITION_BLOCK_UTILITY_MODE, false);
            sm_send_event(sm, is_ready ? EV_CAR_READY : EV_CAR_NOT_READY);
        }
    }

    // Only act on the first utility request: repeat frames must not
    // revert a preconditioning request the user makes while utility mode is on
    if (rx_bus == HEAD_UNIT_BUS
            && is_utility_request(to_push)
            && !platform.car_in_utility) {
        // utility mode requested
        platform.car_in_utility = true;
        // only arm the blocker where the READY status is observable: that edge
        // is the only thing that clears it, so on platforms without the
        // power-status frame the blocker would latch forever and silently
        // forbid every later start
        update_precon_blocker(
            PRECONDITION_BLOCK_UTILITY_MODE,
            ready_status_available()
        );
        sm_send_event(sm, EV_UTILITY_MODE);
    }

    // 0x2AD/0x0A82AA03 status frame: second byte indicates precondition state
    //   Ioniq 5/6: 0x01 = off/idle, 0x05 = starting, 0x15 = fully running
    //   EV6: 0x41 = off/idle, 0x45 = starting, 0x55 = fully running
    // only trust status frames coming from the car itself; a same-ID frame on
    // the head unit bus must not drive the state machine
    if (IS_STATUS_FRAME(to_push->identifier) && rx_bus == CAR_BUS) {
        uint8_t status = to_push->data[1];
        // precon_status => last status we've seen
        // EV_STATUS_... => instantaneous triggered by getting a status frame
        if (STATUS_STARTED(status)) {
            platform.precon_status = PRECON_STATUS_STARTED;
            sm_send_event(sm, EV_STATUS_STARTED);
        } else if (STATUS_STARTING(status)) {
            platform.precon_status = PRECON_STATUS_STARTING;
            sm_send_event(sm, EV_STATUS_STARTING);
        } else if (STATUS_IDLE(status)) {
            platform.precon_status = PRECON_STATUS_IDLE;
            sm_send_event(sm, EV_STATUS_IDLE);
        }

        // identify the car for the web UI's "auto" vehicle setting. the car
        // model cannot change without a reboot, so publish it once instead of
        // on every periodic status frame. only a recognised status byte is
        // trusted to carry the model bit.
        //   Ioniq 6: 0x0A82AA03
        //   Ioniq 5: 0x2AD, STATUS_EV6_BIT clear
        //   EV6:     0x2AD, STATUS_EV6_BIT set
        static bool car_model_detected = false;
        if (!car_model_detected
                && (STATUS_IDLE(status) || STATUS_STARTING(status) || STATUS_STARTED(status))) {
            egmp_car_model_t model;
            if (to_push->identifier == 0x0A82AA03U) {
                model = EGMP_CAR_IONIQ6;
                // the cluster ignores popup text on 0x04/0x05 here, but shows
                // it on 0x02 (tested 2026-10-24, 2024 Ioniq 6)
                (void)track_popup_set_fallback_media_type(0x02U);
            } else if (status & STATUS_EV6_BIT) {
                model = EGMP_CAR_EV6;
            } else {
                model = EGMP_CAR_IONIQ5;
            }
            xQueueOverwrite(car_model_queue, &model);
            car_model_detected = true;
        }
    }

    if (IS_BATTERY_TEMPERATURE_FRAME(to_push->identifier)
            && rx_bus == CAR_BUS
            && to_push->data_length_code >= BATTERY_TEMPERATURE_DATA_LENGTH) {
        egmp_temperature_t temperature = {
            .min_c = to_push->data[BATTERY_TEMPERATURE_MIN_INDEX],
            .max_c = to_push->data[BATTERY_TEMPERATURE_MAX_INDEX],
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(battery_temperature_queue, &temperature);
        update_precon_blocker(
            PRECONDITION_BLOCK_BATTERY_WARM,
            temperature.min_c >= PRECONDITION_BATTERY_TEMPERATURE_CUTOFF_C
        );
        sm_send_event(sm, EV_TEMPERATURE_FRAME);
    }

    if (IS_BATTERY_SOC_FRAME(to_push->identifier)
            && rx_bus == CAR_BUS
            && to_push->data_length_code >= BATTERY_SOC_DATA_LENGTH) {
        egmp_soc_t soc = {
            .raw = to_push->data[BATTERY_SOC_INDEX],
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(battery_soc_queue, &soc);
        bool became_low = update_precon_blocker(
            PRECONDITION_BLOCK_BATTERY_LOW_SOC,
            soc.raw < PRECONDITION_BATTERY_SOC_CUTOFF_RAW
        );
        if (became_low) {
            sm_send_event(sm, EV_SOC_BECAME_LOW);
        }
    }

    // 0x25D D6 bit 7: the car's latched battery conditioning mode. The frame is
    // broadcast, so the check needs no probe; only the car's own copy is
    // trusted.
    if (IS_CONDITIONING_MODE_FRAME(to_push->identifier)
            && rx_bus == CAR_BUS
            && to_push->data_length_code >= CONDITIONING_MODE_DATA_LENGTH) {
        platform.conditioning_mode =
            (to_push->data[CONDITIONING_MODE_INDEX] & CONDITIONING_MODE_ENABLED_MASK) != 0U
            ? CONDITIONING_MODE_ENABLED : CONDITIONING_MODE_DISABLED;
        // Recognized but never pre-empted: a start attempt enables the mode
        // itself (PRECONDITION_BLOCK_ABORTS), so this only surfaces when the
        // mode stays off anyway.
        (void)update_precon_blocker(
            PRECONDITION_BLOCK_CONDITIONING_MODE_OFF,
            platform.conditioning_mode == CONDITIONING_MODE_DISABLED
        );

        egmp_battery_heater_t battery_heater = {
            .deci_kw = to_push->data[BATTERY_HEATER_POWER_INDEX],
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(battery_heater_queue, &battery_heater);
    }

    if (IS_AC_CHARGING_POWER_FRAME(to_push->identifier)
            && rx_bus == CAR_BUS
            && to_push->data_length_code >= AC_CHARGING_POWER_DATA_LENGTH) {
        egmp_ac_charging_power_t ac_charging_power = {
            .deci_kw = to_push->data[AC_CHARGING_POWER_INDEX],
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(ac_charging_power_queue, &ac_charging_power);
    }

    if (IS_DC_CHARGING_POWER_FRAME(to_push->identifier)
            && rx_bus == CAR_BUS
            && to_push->data_length_code >= DC_CHARGING_POWER_DATA_LENGTH) {
        egmp_dc_charging_power_t dc_charging_power = {
            .kw = to_push->data[DC_CHARGING_POWER_INDEX],
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(dc_charging_power_queue, &dc_charging_power);
    }

    if (to_push->identifier == DOOR_STATUS_FRAME_ID
            && to_push->data_length_code >= DOOR_STATUS_DATA_LENGTH) {
        egmp_door_status_t door = {
            .unlocked = (to_push->data[DOOR_LOCK_UNLOCKED_INDEX] & DOOR_LOCK_UNLOCKED_MASK) != 0U,
            .driver_open = (to_push->data[DOOR_DRIVER_OPEN_INDEX] & DOOR_DRIVER_OPEN_MASK) != 0U,
            .passenger_open = (to_push->data[DOOR_PASSENGER_OPEN_INDEX] & DOOR_PASSENGER_OPEN_MASK) != 0U,
            .rear_left_open = (to_push->data[DOOR_REAR_LEFT_OPEN_INDEX] & DOOR_REAR_LEFT_OPEN_MASK) != 0U,
            .rear_right_open = (to_push->data[DOOR_REAR_RIGHT_OPEN_INDEX] & DOOR_REAR_RIGHT_OPEN_MASK) != 0U,
            .hood_open = (to_push->data[DOOR_HOOD_OPEN_INDEX] & DOOR_HOOD_OPEN_MASK) != 0U,
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(door_status_queue, &door);
    }

    if (to_push->identifier == FRONT_DEFROST_FRAME_ID
            && to_push->data_length_code >= FRONT_DEFROST_DATA_LENGTH) {
        egmp_defrost_status_t front = {
            .on = ((to_push->data[FRONT_DEFROST_INDEX] >> FRONT_DEFROST_SHIFT)
                   & FRONT_DEFROST_MASK) == 1U,
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(front_defrost_queue, &front);
    }

    if (to_push->identifier == REAR_DEFROST_FRAME_ID
            && to_push->data_length_code >= REAR_DEFROST_DATA_LENGTH) {
        egmp_defrost_status_t rear = {
            .on = ((to_push->data[REAR_DEFROST_INDEX] >> REAR_DEFROST_SHIFT)
                   & REAR_DEFROST_MASK) == 1U,
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(rear_defrost_queue, &rear);
    }

    if (to_push->identifier == CABIN_TEMP_FRAME_ID
            && to_push->data_length_code >= CABIN_TEMP_DATA_LENGTH) {
        egmp_cabin_temperature_t cabin = {
            .deci_c = (int16_t)((int16_t)to_push->data[CABIN_TEMP_INDEX] * 5 - 400),
            .updated_at_us = sm_now(sm),
        };

        xQueueOverwrite(cabin_temperature_queue, &cabin);
    }

    if ((to_push->identifier == DRIVER_SEAT_FRAME_ID
                || to_push->identifier == PASSENGER_SEAT_FRAME_ID
                || to_push->identifier == REAR_LEFT_SEAT_FRAME_ID
                || to_push->identifier == REAR_RIGHT_SEAT_FRAME_ID)
            && to_push->data_length_code >= SEAT_STATUS_DATA_LENGTH) {
        egmp_seat_state_t seat = {
            .valid = true,
            .level = seat_level_from_raw(to_push->data[0]),
            .raw = to_push->data[0],
            .updated_at_us = sm_now(sm),
        };
        QueueHandle_t queue = driver_seat_queue;
        if (to_push->identifier == PASSENGER_SEAT_FRAME_ID) {
            queue = passenger_seat_queue;
        } else if (to_push->identifier == REAR_LEFT_SEAT_FRAME_ID) {
            queue = rear_left_seat_queue;
        } else if (to_push->identifier == REAR_RIGHT_SEAT_FRAME_ID) {
            queue = rear_right_seat_queue;
        }
        xQueueOverwrite(queue, &seat);
    }

    if (to_push->identifier == STEERING_WHEEL_HEAT_FRAME_ID
            && to_push->data_length_code > STEERING_WHEEL_HEAT_INDEX) {
        egmp_steering_wheel_heat_t steering = {
            .on = (to_push->data[STEERING_WHEEL_HEAT_INDEX]
                   & STEERING_WHEEL_HEAT_MASK) != 0U,
            .updated_at_us = sm_now(sm),
        };
        xQueueOverwrite(steering_wheel_heat_queue, &steering);
    }

    if (to_push->identifier == TRUNK_STATUS_FRAME_ID
            && to_push->data_length_code > TRUNK_OPEN_INDEX) {
        egmp_trunk_status_t trunk = {
            .open = (to_push->data[TRUNK_OPEN_INDEX] & TRUNK_OPEN_MASK) != 0U,
            .updated_at_us = sm_now(sm),
        };
        xQueueOverwrite(trunk_status_queue, &trunk);
    }

    if (to_push->identifier == CHARGE_PORT_FRAME_ID
            && to_push->data_length_code >= CHARGE_PORT_DATA_LENGTH) {
        egmp_charge_port_status_t port = {
            .open = (to_push->data[CHARGE_PORT_OPEN_INDEX]
                     & CHARGE_PORT_OPEN_MASK) != 0U,
            .closed = (to_push->data[CHARGE_PORT_OPEN_INDEX]
                       & CHARGE_PORT_CLOSED_MASK) != 0U,
            .updated_at_us = sm_now(sm),
        };
        xQueueOverwrite(charge_port_queue, &port);
    }

    int8_t precon_button_type = precon_config.button_type;
    if (precon_button_type == BUTTON_DISABLED) {
        // activation button disabled in config; don't listen for any button press
        return;
    }
    if (precon_button_type < 0 || precon_button_type >= NUM_PRECON_BUTTONS) {
        ESP_LOGE(TAG, "Invalid precondition button type: %d", precon_button_type);
        return;
    }
    // track activation button press/release edges. short press mode triggers on
    // the release edge if the hold stayed under the threshold; long press mode
    // triggers from the tick hook once the hold crosses the threshold
    const message_payload_t *activation = &activation_messages[precon_button_type];
    if (activation_is_press(activation, to_push)) {
        if (!button.pressed) {
            button.press_start_ts = sm_now(sm);
            button.long_press_fired = false;
        }
        button.pressed = true;
    } else if (activation_is_release(activation, to_push)) {
        if (button.pressed
                && precon_config.press_type == PRESS_SHORT
                && ts_elapsed(sm_now(sm), button.press_start_ts) < PRECONDITION_LONG_PRESS_US) {
            sm_send_event(sm, EV_TOGGLE);
        }
        button.pressed = false;
    }
}

static fwd_result_t precondition_global_fwd(sm_t *sm, twai_message_t *to_send,
                                            can_bus_t fwd_bus) {
    fwd_result_t climate_result = climate_fwd_hook(to_send, fwd_bus);
    if (climate_result != FWD_PASSTHROUGH) {
        return climate_result;
    }
    return track_popup_fwd(to_send, fwd_bus);
}

static const sm_hooks_t precondition_global_hooks = {
    .tick = precondition_global_tick,
    .rx = precondition_global_rx,
    .fwd = precondition_global_fwd,
};

// ********************* public API *********************

// push the current state into the queue so the web UI can read it with xQueuePeek
static void push_precondition_state(void) {
    if (precondition_state_queue == NULL) {
        return;
    }
    // derive the display state straight from the machine's current leaf:
    // requested is any state under REQUESTED (incl. MANAGED), starting is the
    // two wait states, active only once fully running in ACTIVE
    precondition_state_t state = {
        .requested = sm_in(&precon_sm, &S_REQUESTED),
        .active = sm_in(&precon_sm, &S_ACTIVE),
        .starting = sm_in(&precon_sm, &S_WAIT_STARTING) || sm_in(&precon_sm, &S_WAIT_STARTED),
    };
    xQueueOverwrite(precondition_state_queue, &state);
}

// web UI polls this with xQueuePeek to display preconditioning status
bool precondition_get_state(precondition_state_t *out) {
    if (out == NULL || precondition_state_queue == NULL) {
        return false;
    }
    return xQueuePeek(precondition_state_queue, out, 0) == pdTRUE;
}

// called from the web UI (http server task); hand off to the precondition task
// via a queue so the precondition state machine stays single-writer
void precondition_toggle_request(void) {
    if (precondition_toggle_queue == NULL) {
        return;
    }
    uint8_t cmd = 1;
    xQueueOverwrite(precondition_toggle_queue, &cmd);
}

void precondition_init(void) {
    precon_config.button_type = config_server_precon_button();
    precon_config.press_type = config_server_precon_press();
    precon_config.mode = config_server_precon_mode();
    precon_blockers = PRECONDITION_BLOCK_NONE;
    
    if (precon_config.mode == PERSISTENT) {
        // Currently our only persistent setting is whether persistent
        // mode was enabled. If that changes, we should make this init
        // unconditional.
        persistent_settings_init();
    }

    battery_temperature_queue = xQueueCreate(1, sizeof(egmp_temperature_t));
    configASSERT(battery_temperature_queue != NULL);
    battery_soc_queue = xQueueCreate(1, sizeof(egmp_soc_t));
    configASSERT(battery_soc_queue != NULL);
    ac_charging_power_queue = xQueueCreate(1, sizeof(egmp_ac_charging_power_t));
    configASSERT(ac_charging_power_queue != NULL);
    dc_charging_power_queue = xQueueCreate(1, sizeof(egmp_dc_charging_power_t));
    configASSERT(dc_charging_power_queue != NULL);
    battery_heater_queue = xQueueCreate(1, sizeof(egmp_battery_heater_t));
    configASSERT(battery_heater_queue != NULL);
    door_status_queue = xQueueCreate(1, sizeof(egmp_door_status_t));
    configASSERT(door_status_queue != NULL);
    front_defrost_queue = xQueueCreate(1, sizeof(egmp_defrost_status_t));
    configASSERT(front_defrost_queue != NULL);
    rear_defrost_queue = xQueueCreate(1, sizeof(egmp_defrost_status_t));
    configASSERT(rear_defrost_queue != NULL);
    cabin_temperature_queue = xQueueCreate(1, sizeof(egmp_cabin_temperature_t));
    configASSERT(cabin_temperature_queue != NULL);
    driver_seat_queue = xQueueCreate(1, sizeof(egmp_seat_state_t));
    configASSERT(driver_seat_queue != NULL);
    passenger_seat_queue = xQueueCreate(1, sizeof(egmp_seat_state_t));
    configASSERT(passenger_seat_queue != NULL);
    rear_left_seat_queue = xQueueCreate(1, sizeof(egmp_seat_state_t));
    configASSERT(rear_left_seat_queue != NULL);
    rear_right_seat_queue = xQueueCreate(1, sizeof(egmp_seat_state_t));
    configASSERT(rear_right_seat_queue != NULL);
    steering_wheel_heat_queue = xQueueCreate(1, sizeof(egmp_steering_wheel_heat_t));
    configASSERT(steering_wheel_heat_queue != NULL);
    trunk_status_queue = xQueueCreate(1, sizeof(egmp_trunk_status_t));
    configASSERT(trunk_status_queue != NULL);
    charge_port_queue = xQueueCreate(1, sizeof(egmp_charge_port_status_t));
    configASSERT(charge_port_queue != NULL);
    car_model_queue = xQueueCreate(1, sizeof(egmp_car_model_t));
    configASSERT(car_model_queue != NULL);
    car_power_queue = xQueueCreate(1, sizeof(egmp_car_power_t));
    configASSERT(car_power_queue != NULL);
    precondition_state_queue = xQueueCreate(1, sizeof(precondition_state_t));
    configASSERT(precondition_state_queue != NULL);
    precondition_toggle_queue = xQueueCreate(1, sizeof(uint8_t));
    configASSERT(precondition_toggle_queue != NULL);
    track_popup_init();
    sm_init(&precon_sm, "precondition", &S_IDLE, &precondition_global_hooks);
    push_precondition_state();
}

// called every 40ms
void precondition_tick(void) {
    sm_tick(&precon_sm);
}

void precondition_can_rx_hook(twai_message_t *to_push, can_bus_t rx_bus) {
    // remote commands watch the car's answers on both buses
    climate_rx_hook(to_push, rx_bus);
    sm_rx(&precon_sm, to_push, rx_bus);
}

// Decide whether to block, modify, or passthrough a message for preconditioning.
// Modifies packet data in-place when returning FWD_MODIFIED.
// On single-bus builds only FWD_MODIFIED has an effect (FWD_BLOCK can't pull a
// frame that's already on the wire); on multi-bus builds the caller bridges,
// so FWD_BLOCK and FWD_PASSTHROUGH matter too. fwd_bus is the destination bus.
fwd_result_t precondition_fwd_hook(twai_message_t *to_send, can_bus_t fwd_bus) {
    return sm_fwd(&precon_sm, to_send, fwd_bus);
}

bool egmp_get_battery_temperature(egmp_temperature_t *out) {
    if (out == NULL || battery_temperature_queue == NULL) {
        return false;
    }

    return xQueuePeek(battery_temperature_queue, out, 0) == pdTRUE;
}

bool egmp_get_battery_soc(egmp_soc_t *out) {
    if (out == NULL || battery_soc_queue == NULL) {
        return false;
    }

    return xQueuePeek(battery_soc_queue, out, 0) == pdTRUE;
}

bool egmp_get_ac_charging_power(egmp_ac_charging_power_t *out) {
    if (out == NULL || ac_charging_power_queue == NULL) {
        return false;
    }

    return xQueuePeek(ac_charging_power_queue, out, 0) == pdTRUE;
}

bool egmp_get_dc_charging_power(egmp_dc_charging_power_t *out) {
    if (out == NULL || dc_charging_power_queue == NULL) {
        return false;
    }

    return xQueuePeek(dc_charging_power_queue, out, 0) == pdTRUE;
}

bool egmp_get_battery_heater_power(egmp_battery_heater_t *out) {
    if (out == NULL || battery_heater_queue == NULL) {
        return false;
    }

    return xQueuePeek(battery_heater_queue, out, 0) == pdTRUE;
}

bool egmp_get_door_status(egmp_door_status_t *out) {
    if (out == NULL || door_status_queue == NULL) {
        return false;
    }

    return xQueuePeek(door_status_queue, out, 0) == pdTRUE;
}

bool egmp_get_front_defrost(egmp_defrost_status_t *out) {
    if (out == NULL || front_defrost_queue == NULL) {
        return false;
    }

    return xQueuePeek(front_defrost_queue, out, 0) == pdTRUE;
}

bool egmp_get_rear_defrost(egmp_defrost_status_t *out) {
    if (out == NULL || rear_defrost_queue == NULL) {
        return false;
    }

    return xQueuePeek(rear_defrost_queue, out, 0) == pdTRUE;
}

bool egmp_get_cabin_temperature(egmp_cabin_temperature_t *out) {
    if (out == NULL || cabin_temperature_queue == NULL) {
        return false;
    }

    return xQueuePeek(cabin_temperature_queue, out, 0) == pdTRUE;
}

bool egmp_get_seat_status(egmp_seat_status_t *out) {
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    bool any = false;
    if (driver_seat_queue != NULL
            && xQueuePeek(driver_seat_queue, &out->driver, 0) == pdTRUE) {
        any = true;
    }
    if (passenger_seat_queue != NULL
            && xQueuePeek(passenger_seat_queue, &out->passenger, 0) == pdTRUE) {
        any = true;
    }
    if (rear_left_seat_queue != NULL
            && xQueuePeek(rear_left_seat_queue, &out->rear_left, 0) == pdTRUE) {
        any = true;
    }
    if (rear_right_seat_queue != NULL
            && xQueuePeek(rear_right_seat_queue, &out->rear_right, 0) == pdTRUE) {
        any = true;
    }
    return any;
}

const char *egmp_seat_level_name(egmp_seat_level_t level) {
    switch (level) {
    case EGMP_SEAT_LEVEL_OFF:
        return "off";
    case EGMP_SEAT_LEVEL_LOW_HEAT:
        return "low heat";
    case EGMP_SEAT_LEVEL_MEDIUM_HEAT:
        return "medium heat";
    case EGMP_SEAT_LEVEL_HIGH_HEAT:
        return "high heat";
    case EGMP_SEAT_LEVEL_LOW_VENT:
        return "low vent";
    case EGMP_SEAT_LEVEL_MEDIUM_VENT:
        return "medium vent";
    case EGMP_SEAT_LEVEL_HIGH_VENT:
        return "high vent";
    case EGMP_SEAT_LEVEL_UNKNOWN:
    default:
        return "unknown";
    }
}

bool egmp_get_steering_wheel_heat(egmp_steering_wheel_heat_t *out) {
    if (out == NULL || steering_wheel_heat_queue == NULL) {
        return false;
    }

    return xQueuePeek(steering_wheel_heat_queue, out, 0) == pdTRUE;
}

bool egmp_get_trunk_status(egmp_trunk_status_t *out) {
    if (out == NULL || trunk_status_queue == NULL) {
        return false;
    }

    return xQueuePeek(trunk_status_queue, out, 0) == pdTRUE;
}

bool egmp_get_charge_port_status(egmp_charge_port_status_t *out) {
    if (out == NULL || charge_port_queue == NULL) {
        return false;
    }

    return xQueuePeek(charge_port_queue, out, 0) == pdTRUE;
}

bool egmp_get_car_power(egmp_car_power_t *out) {
    if (out == NULL || car_power_queue == NULL) {
        return false;
    }

    return xQueuePeek(car_power_queue, out, 0) == pdTRUE;
}

bool egmp_get_car_model(egmp_car_model_t *out) {
    if (out == NULL || car_model_queue == NULL) {
        return false;
    }

    return xQueuePeek(car_model_queue, out, 0) == pdTRUE;
}

bool car_in_ready(void) {
    return atomic_load_explicit(&platform.ready_status, memory_order_relaxed)
           == READY_STATUS_READY;
}

// Read the packed power-status bytes. The acquire pairs with the release store
// in precondition_global_rx, so a reader that sees valid also sees the bytes it
// was set with.
static bool load_power_status(uint16_t *out) {
    if (!atomic_load_explicit(&platform.power_status_valid, memory_order_acquire)) {
        return false;
    }

    *out = atomic_load_explicit(&platform.power_status, memory_order_relaxed);
    return true;
}

bool car_in_ready_or_above(void) {
    uint16_t power_status;

    if (!load_power_status(&power_status)) {
        return false;
    }

    return (power_status & POWER_STATUS_MASK) >= 0x04U;
}

int egmp_car_power_state(void) {
    uint16_t power_status;

    if (!load_power_status(&power_status)) {
        return CAR_POWER_STATE_UNKNOWN;
    }

    uint8_t state = (uint8_t)(power_status & POWER_STATUS_MASK);

    switch (state) {
    case 0x00U:
        return CAR_POWER_STATE_OFF_ASLEEP;
    case 0x01U:
        return CAR_POWER_STATE_OFF_AWAKE;
    case 0x02U:
        return CAR_POWER_STATE_ON_NOT_READY;
    case 0x04U:
        return CAR_POWER_STATE_READY;
    case 0x06U:
        // 0x06 is the remote-wake transient (a plugged-in, idle car reads
        // 0x01). The charge power separates a session from the transient.
        return charging_session_active(power_status, esp_timer_get_time())
               ? CAR_POWER_STATE_CHARGING_SESSION : CAR_POWER_STATE_REMOTE_WAKE;
    default:
        return CAR_POWER_STATE_UNDOCUMENTED;
    }
}
