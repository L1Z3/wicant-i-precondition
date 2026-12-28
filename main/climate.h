#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "can.h"
#include "hsm.h"

// Remote commands off the car's own bus, replayed by the kit.
//
// The head unit issues remote commands on M-CAN (0x4F1/0x4A2/0x0C7) and
// announces the session on its second bus, I-CAN, with the telematics frame
// 0x39B. This module replays both halves: the M-CAN burst that carries the
// command, and the I-CAN heartbeat that carries the cabin setpoint. A command
// is queued from the web UI and run by climate_tick(), after the wake preamble
// and the session envelope a sleeping car needs. Climate and lock commands end
// after their replay; a charge start stays open until a charge stop arrives.
//
// Commands:
//   0 start   climate start, with an optional setpoint and defrost/wheel bits
//   1 stop    climate stop; this one is the I-CAN telegram only
//   2 lock    door lock
//   3 unlock  door unlock
//   4 charge start  hold the remote charging session open
//   5 charge stop   close the session and stop charging
//
// The head unit can add front defrost, rear/side defrost or steering-wheel heat
// to a start. They are not separate commands: each one selects the 0x4A2 mask
// of the one start burst.
typedef enum {
    CLIMATE_CMD_START = 0,
    CLIMATE_CMD_STOP,
    CLIMATE_CMD_LOCK,
    CLIMATE_CMD_UNLOCK,
    CLIMATE_CMD_CHARGE_START,
    CLIMATE_CMD_CHARGE_STOP,
    CLIMATE_CMD_COUNT,
} climate_command_id_t;

// The car takes the cabin temperature from 0x39B byte 1 (raw = 2T - 28) and
// mirrors it to 0x2AC byte 4 and 0x380 bytes 3..6. Tenths of a degree C,
// 140..320, e.g. 225 = 22.5 C.
//
// driver_seat, passenger_seat, rear_left_seat and rear_right_seat are optional
// 0x4A2 seat levels for a start: 0 no change, 2 off, 6 low heat, 7 medium heat,
// 8 high heat. The front levels go in byte 4; the rear left/right levels go in
// byte 5. The rear seats only use off/low/high in the captured frames, so 7 is
// rejected for them. Pass 0 for a start without a seat command.
esp_err_t climate_request_start_temp(uint8_t command, int16_t setpoint_tenths,
                                     uint16_t options, uint8_t driver_seat,
                                     uint8_t passenger_seat,
                                     uint8_t rear_left_seat,
                                     uint8_t rear_right_seat,
                                     uint8_t test_flags);

// Options for a climate start. Each one was captured on its own, and each is
// a whole 8-bit 0x4A2 command mask rather than an independent bit (front 0F,
// rear/side 7F, steering DF). A start accepts at most one of them; combinations
// are refused until a real combined-mask capture exists, because OR-ing
// rear+steering produces FF (the apply mask).
#define CLIMATE_OPTION_FRONT_DEFROST 0x01U
#define CLIMATE_OPTION_REAR_DEFROST 0x02U
#define CLIMATE_OPTION_STEERING_HEAT 0x04U
#define CLIMATE_OPTION_ALL 0x07U

// Test-only replay switches (HTTP ?x=), for A/B runs on the car. They change
// the frame shape without touching the default captured behavior:
//   0x01  0x4F1 00 D0 at 1 Hz (plus the opening 3-frame burst) instead of the
//         current 25 Hz flood during an awake start.
//   0x02  carry the setpoint from the first class-1 announce on an awake start
//         (can-do's "earlier setpoint") instead of the idle class-1 lead.
//   0x04  option 0x4A2 payloads with byte 6 = 0x00, the cloud front-start shape,
//         instead of the head-unit-button 0xF0.
#define CLIMATE_TEST_WAKE_1HZ 0x01U
#define CLIMATE_TEST_EARLY_SETPOINT 0x02U
#define CLIMATE_TEST_OPTIONS_NO_EXTRA 0x04U
#define CLIMATE_TEST_ALL 0x07U

// Seat levels accepted by the local 0x4A2 command. The values match the
// Bluelink API's heat settings, so the UI can pass its selection through.
#define CLIMATE_SEAT_NO_CHANGE 0U
#define CLIMATE_SEAT_OFF 2U
#define CLIMATE_SEAT_LOW_HEAT 6U
#define CLIMATE_SEAT_MEDIUM_HEAT 7U
#define CLIMATE_SEAT_HIGH_HEAT 8U

#define CLIMATE_SETPOINT_MIN_TENTHS 140   // 14.0 C
#define CLIMATE_SETPOINT_MAX_TENTHS 320   // 32.0 C
#define CLIMATE_SETPOINT_DEFAULT_TENTHS 220

uint8_t climate_command_count(void);
const char *climate_command_label(uint8_t command);
// Command that is queued or replaying, or CLIMATE_CMD_COUNT when idle. A UI
// uses this to keep Stop available while a start can still be preempted.
uint8_t climate_get_active_command(void);

// True while a command is queued or running; the web UI disables its buttons.
bool climate_is_active(void);

// True while a remote charge start is holding the charging session open.
bool climate_charge_active(void);

// Cabin state decoded from the DATC broadcasts. `on` follows 0x380's zone
// setpoints, with 0x146 byte 5 as the early on/off edge. `fan_level` is the
// 0..15 field in 0x149 byte 3 bits 2..5. `auto_on` follows 0x42A byte 3
// bits 0..2 (DATC_MltAutoBlrTxt): 2 LOW, 3 MEDIUM and 4 HIGH are automatic
// mode running; 1 is Blank (off).
typedef struct {
    bool valid;
    bool on;
    bool setpoint_valid;
    uint16_t setpoint_tenths;
    bool fan_valid;
    uint8_t fan_level;
    bool auto_valid;
    bool auto_on;
    bool cabin_temp_valid;
    int16_t cabin_temp_tenths;
    bool cabin_temp2_valid;
    int16_t cabin_temp2_tenths;
    bool outside_temp_valid;
    int16_t outside_temp_tenths;
} climate_cabin_status_t;

bool climate_get_cabin_status(climate_cabin_status_t *out);

// True once the car's I-CAN heartbeat (0x39B) has been received since boot.
// The web page uses this to avoid offering start/stop before the car has been
// awake; the replay itself only needs the bus enabled.
bool climate_ican_heartbeat_seen(void);
// Test-only replay switches active for the current/last command (0 = normal).
uint8_t climate_get_test_flags(void);

// True once the I-CAN bus has been identified from a 0x39B frame, or the
// M-CAN bus from the head unit's 0x4F1 traffic, in Independent mode. Each role
// is detected independently; neither implies the role of the other bus.
bool climate_get_ican_bus(uint8_t *ican_bus);
bool climate_get_mcan_bus(uint8_t *mcan_bus);

// Called from the precondition tick (40 ms) and from the CAN receive path.
void climate_tick(void);
void climate_rx_hook(const twai_message_t *msg, can_bus_t rx_bus);

// Blocks the head unit's copies of the command frames while a replay runs, so
// the car sees one command and not two interleaved ones. In parallel mode the
// head unit's own keepalives are rewritten to carry our session state instead.
fwd_result_t climate_fwd_hook(twai_message_t *msg, can_bus_t fwd_bus);

// One line for the Status tab: phase plus the last frame the car answered with.
bool climate_get_status(char *out, size_t len);
