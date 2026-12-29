#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "can.h"
#include "climate.h"
#include "config_server.h"
#include "hw_config.h"

#define TAG "climate"

// A replay needs a second CAN bus. It does not matter which controller
// provides it: the prototype uses an MCP2515 and the EB-FD uses an MCP2518FD.
#if CAN_BUS_COUNT > 1
// Start and stop replay the I-CAN heartbeat as well as the M-CAN burst, so
// they need independent buses. Both can run before the first 0x39B is heard:
// the start's wake preamble brings the telematics unit up, and the stop is
// the telegram that puts an asleep car back to sleep. Lock and unlock are
// M-CAN only. The PIN is enforced by the web handler in remote_http.c,
// before a command is queued.

// ********************* what is replayed *********************
//
// A remote climate command has two halves, captured from real Bluelink presses
// with the head unit's second bus (I-CAN) recorded in parallel.
//
// M-CAN, the head unit's command bus:
//
//   t+0.00s  0x4F1  00 D0 ...      session bit, x3, then held at 1 Hz
//   t+1.04s  0x4A2  request        x3
//   t+1.16s  0x4A2  apply          x3
//            0x0C7  00 00 00 01    x3
//   t+1.28s  0x0C7  00 00 00 00    x3
//   t+8.20s  0x4F1  00 C0 ...      session closed, x3
//
// I-CAN, the telematics heartbeat, at 5 Hz:
//
//   0x39B  <state> <setpoint> 00 <counter> 00 <class> <phase> 00
//
// The 0x4A2 payload is the command:
//
//   start             00 00 0F 03 00 00 00 00 -> 00 00 FF 03 FF FF 00 00
//   + front defrost   00 00 0F C3 00 00 F0 00 -> 00 00 FF C3 FF FF F0 00
//   + rear/side       00 00 7F C3 00 00 F0 00 -> 00 00 FF C3 FF FF F0 00
//   + steering heat   00 00 DF C3 00 00 F0 00 -> 00 00 FF C3 FF FF F0 00
//   lock              00 00 F3 43 00 00 C0 00 -> 00 00 F3 C3 00 00 40 00
//   unlock            00 00 F3 43 00 00 C0 00 -> 00 00 F3 C3 00 00 D0 00
//
// A stop is different: it carries no 0x4A2 at all. The car is stopped by the
// I-CAN telegram alone, class 0x01 phase 0x10 for ~3 s, then class 0x03 phase
// 0x10 for ~1 s, then class 0x03 phase 0x14, which the car applies within
// ~90 ms. Lock and unlock have identical request bursts; only the follow-up
// 0x4A2 state nibble differs (0x40 lock, 0xD0 unlock).
//
// 0x0C7 byte 3 = 0x01 is optional: two working presses sent it, others did not
// and still started climate. It is replayed because most captures have it.
//
// No frame carries authentication, a counter, or a seed/key exchange: 0x4A2
// bytes 0-1 are 0x00 in every payload ever captured, the payloads are
// byte-identical across model years and head units, and no 0x7xx diagnostic
// traffic appears in any remote-command capture. The three-frame repetition is
// the same latch the 0x0C7 preconditioning commands use.
//
// ********************* waking the car *********************
//
// From sleep the head unit opens with a preamble before the command: 3.0 s of
// 0x4F1 00 C0 (the rest bit), then 0x4A2 00 00 F3 43 (session open), then
// 0x4F1 00 D0 with 0x4A2 00 00 F3 C3 120 ms later, and only then the request
// at 1.04 s. An awake car ignores the preamble, a sleeping car needs it. Every
// start sends the 0x4F1 preamble; only a sleeping start sends the 0x4A2
// session envelope. Lock and unlock keep the plain capture shape.
//
// The I-CAN announce shape depends on whether the head unit is talking. When it
// is (the car is awake and its own session is already open), the announce
// carries the running state "50 <setpoint>" with class 1; when it is silent the
// announce has to open the session, and only the idle form "00 00" with class 3
// does. Measured over 161 interleaved trials: 74% [65-82] for the idle form
// against 45% [33-57] for the running one, which is why the choice is made at
// sequence start from whether the head unit is talking and the car says it is
// awake. The heartbeat after the request is always class 0, phase 0,
// "50 <setpoint>": sending class 3 phase 0x10 there is the stop telegram's
// first phase, and the car then treats new starts as stops.
//
// ********************* what the car answers *********************
//
//   0x2AD  byte 0/1   BMS precondition state: 04 01 on, 00 02 off
//   0x037  byte 0     vehicle power state: 0x22/0x23 once the HV system is up
//   0x038  byte 0 LS  car power state: 0x00 asleep, 0x01 awake but off,
//                     0x02 ON not ready, 0x04 READY, 0x06 plugged/remote wake
//   0x380  bytes 3..6 DATC zone setpoints, 1.7 s after the command
//   0x4DD  byte 2     0xFE while a head-unit request is pending
//   0x4EB  byte 4     the head unit's active flag
//   0x4F1  byte 1     the session bit, on while a remote session is open
//
// ********************* bus wiring *********************
//
// The command frames are M-CAN and the heartbeat is I-CAN, so they go out on
// opposite buses. Which firmware bus carries which is a per-device setting
// ("Bus 1 / Bus 2 Assignment" in Independent mode); the defaults put I-CAN on
// bus 0 and M-CAN on bus 1. Outside Independent mode the bridge has no
// I-CAN/M-CAN roles, so keep the fixed default wiring.
static can_bus_t climate_car_bus(void)
{
    if (config_server_get_fwd_mode() != FWD_MODE_INDEPENDENT) {
        return CAN_BUS_1;
    }
    return (can_bus_t)config_server_get_mcan_bus();
}

static can_bus_t climate_tmu_bus(void)
{
    if (config_server_get_fwd_mode() != FWD_MODE_INDEPENDENT) {
        return CAN_BUS_0;
    }
    return (can_bus_t)config_server_get_ican_bus();
}

#define CLIMATE_WAKE_FRAME_ID 0x4F1U
#define CLIMATE_REQUEST_FRAME_ID 0x4A2U
#define CLIMATE_OPCODE_FRAME_ID 0x0C7U
#define CLIMATE_TMU_FRAME_ID 0x39BU
#define CLIMATE_STATE_FRAME_ID 0x4DDU
#define CLIMATE_HU_STATUS_FRAME_ID 0x4EBU
#define CLIMATE_POWER_STATUS_FRAME_ID 0x038U
#define CLIMATE_POWER_STATUS_IONIQ6_FRAME_ID 0x00C03503U
#define CLIMATE_POWER_STATUS_MASK 0x0FU
#define CLIMATE_POWER_STATUS_ASLEEP 0x00U
#define CLIMATE_POWER_STATUS_ON_NOT_READY 0x02U

// The car announces the cabin setpoint the way its own ECUs do: the telematics
// frame 0x39B carries it in byte 1, the VCU re-broadcasts it on M-CAN in 0x2AC
// byte 4, and the HVAC reports the applied value in 0x380 bytes 3..6 about
// 1.7 s later. All three use the same code, raw = 2T - 28 (0x06 = 17.0 C,
// 0x10 = 22.0 C, 0x16 = 25.0 C; DBC BO_ 923, BO_ 684, BO_ 896).
//
// Every command is repeated three times, matching the head unit and the 0x0C7
// burst helper in precondition.c.
#define CLIMATE_BURST_TICKS 3U

// The head unit holds the session bit for ~1.04 s before it sends 0x4A2.
#define CLIMATE_WAKE_LEAD_TICKS 26U

// Waking a sleeping car takes a preamble: 3.0 s of 0x4F1 00 C0, then the
// 0x4A2 F3 43 / F3 C3 envelope (captured 2026-11-04 at 4713.954 and 4716.951 s).
#define CLIMATE_PREWAKE_TICKS 75U

// The trusted awake cloud start (2026-12-25): a 12 s class-1 idle announce
// (00 00), 0.8 s of class-3 idle, one class-0 idle phase 0x10, then the C3
// request. The head unit keeps sending 1 Hz C0 while awake, so D0 has to be
// sent on every tick to keep the session window open.
#define CLIMATE_AWAKE_LEAD_TICKS 300U
// The last couple of class-3 announces before the request carry the setpoint;
// the earlier class-3 frames are the idle form that opens the session.
#define CLIMATE_AWAKE_CLASS3_SETPOINT_TICK (CLIMATE_AWAKE_LEAD_TICKS + 10U)
#define CLIMATE_CLASS3_SETPOINT_LEAD_TICKS 6U
#define CLIMATE_AWAKE_CLASS0_TICK (CLIMATE_AWAKE_LEAD_TICKS + 22U)
#define CLIMATE_AWAKE_REQUEST_TICK \
    (CLIMATE_AWAKE_LEAD_TICKS + CLIMATE_WAKE_LEAD_TICKS)
// ON (Not Ready) takes the short class-3 lead: 1 s of idle/base, 9 s of
// class-3 running, then class-0. The sequence is a little longer than the
// sleeping start so the class-0 tail is actually sent.
#define CLIMATE_ON_NOT_READY_CLASS0_TICK 230U
#define CLIMATE_ON_NOT_READY_CLEAR_TICKS \
    (CLIMATE_ON_NOT_READY_CLASS0_TICK + 40U)

// 0x39B and 0x4DD run at 5 Hz during the session, 0x4F1 at 1 Hz.
#define CLIMATE_SESSION_PERIOD_TICKS 5U
#define CLIMATE_KEEPALIVE_TICKS 25U

// The head unit keeps the session open for about 8 s in total.
#define CLIMATE_SESSION_TICKS 170U

#define CLIMATE_TRAILER_TICK \
    (CLIMATE_WAKE_LEAD_TICKS + 2U * CLIMATE_BURST_TICKS)
#define CLIMATE_SESSION_TICK (CLIMATE_TRAILER_TICK + CLIMATE_BURST_TICKS)
#define CLIMATE_SEQUENCE_TICKS (CLIMATE_SESSION_TICK + CLIMATE_SESSION_TICKS)
#define CLIMATE_CLEAR_TICKS (CLIMATE_SEQUENCE_TICKS + CLIMATE_BURST_TICKS)
// A local seat command runs after the climate apply burst: 3 request frames
// followed by 3 apply frames, each 40 ms apart (the touchscreen does 3 + 3).
#define CLIMATE_SEAT_REQUEST_TICK CLIMATE_SESSION_TICK
#define CLIMATE_SEAT_APPLY_TICK (CLIMATE_SEAT_REQUEST_TICK + CLIMATE_BURST_TICKS)

// Lock and unlock use a longer sequence than climate start. The request is
// followed by the full 0x4A2 state progression, then the head unit opens its
// remote window six seconds later: 0x4F1 00 D0 and class-1 0x39B run for five
// seconds, with the 0x0C7 opcode pair 1.15 s into that window. See the capture
// notes in climate.h.
#define CLIMATE_LOCK_REQUEST_TICK CLIMATE_WAKE_LEAD_TICKS
#define CLIMATE_LOCK_SESSION_TICK (CLIMATE_LOCK_REQUEST_TICK + 150U)
#define CLIMATE_LOCK_SESSION_TICKS 125U
#define CLIMATE_LOCK_OPCODE_TICK (CLIMATE_LOCK_SESSION_TICK + 29U)
#define CLIMATE_LOCK_CLOSE_TICK \
    (CLIMATE_LOCK_SESSION_TICK + CLIMATE_LOCK_SESSION_TICKS)
#define CLIMATE_LOCK_END_TICK (CLIMATE_LOCK_CLOSE_TICK + CLIMATE_BURST_TICKS)

// Remote charging. The Bluelink start stream opens the session with 0x4F1 00 D0,
// then repeats the base 0x39B telegrams and, from 1.1 s, the class-3 0x39B F1
// stream at 5 Hz with 0x4F1 00 D0 at 1 Hz. The session follows the stream, so a
// start never ends by itself: it stays active until charge stop is requested.
// Stop replays the class-0x43 stream and the class-3 tail, then closes the
// session with 0x4F1 00 C0. All ticks are 40 ms from the command start.
#define CLIMATE_CHARGE_OPEN_TICKS 3U
#define CLIMATE_CHARGE_BASE_TICK 3U
#define CLIMATE_CHARGE_BASE_FRAMES 5U
#define CLIMATE_CHARGE_COMMAND_TICK 28U
#define CLIMATE_CHARGE_START_STATE_TICK 29U
#define CLIMATE_CHARGE_STOP_STATE_TICK 27U
#define CLIMATE_CHARGE_STOP_CLASS_END_TICK 78U
#define CLIMATE_CHARGE_STOP_TAIL_TICK 80U
#define CLIMATE_CHARGE_STOP_TAIL_FRAMES 5U
#define CLIMATE_CHARGE_STOP_CLOSE_TICK 105U
#define CLIMATE_CHARGE_STOP_END_TICK \
    (CLIMATE_CHARGE_STOP_CLOSE_TICK + CLIMATE_BURST_TICKS)

// A command whose result the car contradicted is re-sent once. The first
// attempt after a long idle is sometimes ignored; a second telegram a few
// seconds later works (seen twice on kit-started sessions, 2026-11-06).
#define CLIMATE_RETRIES 1U

// The car's power-status frame (0x038, or its Ioniq 6 29-bit form) and the
// head unit's 0x4F1 are both checked against this 2 s window at sequence start.
// 0x4F1 keeps sending 00 F0 at 1 Hz while the car sleeps, so it only proves
// the head unit is present. 0x038 reports Off_Asleep (0x00) for about 0.5 s
// before stopping at sleep; a recent non-zero state means the car is awake.
#define CLIMATE_AWAKE_TICKS 50U

// Cabin state frames repeat at 100 ms while the car is awake; treat them as
// stale after the same 2 s window as the power-status frame.
#define CLIMATE_CABIN_STALE_TICKS 50U

// Stop telegram schedule, in 40 ms ticks from the first 0x4F1 00 D0 burst.
#define CLIMATE_STOP_ANNOUNCE_TICK 5U
#define CLIMATE_STOP_ANNOUNCE_END 80U
#define CLIMATE_STOP_CLIMATE_END 105U
#define CLIMATE_STOP_APPLY_END 116U

// ********************* the command table *********************

typedef struct {
    const char *label;
    // 0x39B byte 0 while the command is running: 0x50 climate, 0x40 closing,
    // 0x00 for lock/unlock (and unused for a stop, which has its own telegram).
    uint8_t tmu_state;
    // Tick at which tmu_state replaces 0x00 in the heartbeat.
    uint8_t state_tick;
    // 0x4A2 request and apply payloads; unused by start (built from the
    // setpoint and options) and by stop (no 0x4A2 at all).
    uint8_t request[8];
    uint8_t apply[8];
} climate_command_t;

// The table is indexed by climate_command_id_t; the command id is the index,
// so there is no duplicate id field to keep in sync.
// The full 0x4A2 sequence seen for lock and unlock: request, then five apply
// bursts (0.12, 1.00, 1.12, 1.50 and 1.62 s after the request). Lock settles on
// 0x40; unlock settles on 0xD0.
static const uint8_t lock_sequence[6][8] = {
    {0x00U, 0x00U, 0xF3U, 0x43U, 0x00U, 0x00U, 0xC0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xC0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0x40U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xC0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0x00U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xC0U, 0x00U},
};
static const uint8_t unlock_sequence[6][8] = {
    {0x00U, 0x00U, 0xF3U, 0x43U, 0x00U, 0x00U, 0xC0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xC0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xD0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xF0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xC0U, 0x00U},
    {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xF0U, 0x00U},
};
// Offsets, in 40 ms ticks, of the six bursts from the request tick.
static const uint8_t lock_sequence_ticks[6] = {0U, 3U, 25U, 28U, 37U, 40U};

static const climate_command_t climate_commands[] = {
    // A start builds its 0x4A2 payload from the setpoint and the options, and
    // always sends the wake preamble.
    [CLIMATE_CMD_START] = {"start", 0x50U,
                           (uint8_t)(CLIMATE_WAKE_LEAD_TICKS + CLIMATE_BURST_TICKS),
                           {0}, {0}},
    // A stop is the I-CAN telegram only; the 0x4A2 FF 43 / FF C3 pair that
    // older notes called the stop never stops the car when replayed.
    [CLIMATE_CMD_STOP] = {"stop", 0x00U, 0U, {0}, {0}},
    [CLIMATE_CMD_LOCK] = {"lock", 0x00U,
                          (uint8_t)(CLIMATE_WAKE_LEAD_TICKS + CLIMATE_BURST_TICKS),
                          {0x00U, 0x00U, 0xF3U, 0x43U, 0x00U, 0x00U, 0xC0U, 0x00U},
                          {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0x40U, 0x00U}},
    [CLIMATE_CMD_UNLOCK] = {"unlock", 0x00U,
                            (uint8_t)(CLIMATE_WAKE_LEAD_TICKS + CLIMATE_BURST_TICKS),
                            {0x00U, 0x00U, 0xF3U, 0x43U, 0x00U, 0x00U, 0xC0U, 0x00U},
                            {0x00U, 0x00U, 0xF3U, 0xC3U, 0x00U, 0x00U, 0xD0U, 0x00U}},
    [CLIMATE_CMD_CHARGE_START] = {"charge start", 0x00U, 0U, {0}, {0}},
    [CLIMATE_CMD_CHARGE_STOP] = {"charge stop", 0x00U, 0U, {0}, {0}},
};

_Static_assert(CLIMATE_CMD_START == 0 && CLIMATE_CMD_STOP == 1
                   && CLIMATE_CMD_LOCK == 2 && CLIMATE_CMD_UNLOCK == 3
                   && CLIMATE_CMD_CHARGE_START == 4
                   && CLIMATE_CMD_CHARGE_STOP == 5,
               "climate command IDs must match the table indexes");
_Static_assert(sizeof(climate_commands) / sizeof(climate_commands[0])
                   == CLIMATE_CMD_COUNT,
               "climate_commands must have one row per CLIMATE_CMD_*");

static uint8_t command_id(const climate_command_t *command) {
    return (uint8_t)(command - climate_commands);
}

// ********************* state *********************

typedef struct {
    // Set by the web handler, cleared by the tick when the sequence starts.
    // Blocking keys off this too, so the request takes effect immediately.
    _Atomic bool requested;
    _Atomic bool active;
    _Atomic uint8_t command;
    // Ticks since the sequence started; owned by the precondition task.
    _Atomic uint32_t tick;
    // Free-running 40 ms counter, so a received frame can be timestamped
    // against the start of the sequence whichever task sees it.
    _Atomic uint32_t now_tick;
    _Atomic uint32_t start_tick;
    _Atomic bool started;
    // Last frame that looked like the car answering, packed by pack_event().
    _Atomic uint32_t event;
    _Atomic uint32_t event_tick;
    _Atomic bool event_valid;
    // 0x39B's counter byte, advanced only by the tick.
    uint8_t session_counter;
    // Setpoint announced to the car, in the car's own raw code (2T - 28), so
    // 0x39B byte 1 and 0x2AC byte 4 agree. Written by the web handler before
    // it raises `requested`, read by the tick.
    uint8_t setpoint_raw;
    // CLIMATE_OPTION_* bits for a climate start, written with the setpoint.
    uint16_t options;
    // 0x4A2 seat levels for a climate start; 0 means no change on that seat.
    uint8_t driver_seat;
    uint8_t passenger_seat;
    uint8_t rear_left_seat;
    uint8_t rear_right_seat;
    // CLIMATE_TEST_* switches from HTTP x= for the current/last command.
    uint8_t test_flags;
    // At sequence start, 0x4F1 and a non-asleep power-status frame were both
    // inside the awake window: the car is awake, so the I-CAN announce uses
    // the running shape and no sleeping-car envelope is sent.
    bool car_awake;
    // At sequence start the car reported ON (Not Ready), which accepts the
    // short class-3 lead instead of the 12 s class-1 wake announce.
    bool on_not_ready;
    // now_tick of the last head-unit 0x4F1 frame seen, from either bus.
    _Atomic uint32_t hu_4f1_last_tick;
    _Atomic bool hu_4f1_seen;
    // now_tick and low nibble of the last car power-status frame seen on the
    // car bus. The frame is 0x038 on Ioniq 5/EV6 and 0x00C03503 on Ioniq 6.
    _Atomic uint32_t power_status_last_tick;
    _Atomic uint8_t power_status_state;
    _Atomic bool power_status_seen;
    // 0x39B was received on the I-CAN bus at least once since boot. The web
    // page uses it to avoid offering start/stop before the car has been awake.
    _Atomic bool tmu_seen;
    // Bus roles identified independently in Independent mode, stored as
    // bus + 1 (0 means unknown). The I-CAN is identified by 0x39B and the
    // M-CAN by 0x4F1; neither role is inferred from the other bus.
    _Atomic uint8_t ican_bus_plus1;
    _Atomic uint8_t mcan_bus_plus1;
    // Last climate state the car reported on 0x2AD: 0 unknown since the
    // sequence started, 1 on, 2 off. A sequence that ends with the car
    // disagreeing is retried once (see the end of climate_tick).
    _Atomic uint8_t car_climate;
    // DATC cabin state for the Status tab. 0x380 carries the zone setpoints,
    // 0x146 byte 5 is 0x05 while climate runs and 0x01 while it is off, and
    // 0x149 byte 3 bits 2..5 is the blower level.
    _Atomic bool cabin_mode_seen;
    _Atomic bool cabin_mode_on;
    _Atomic uint32_t cabin_mode_tick;
    _Atomic bool cabin_setpoints_seen;
    _Atomic uint32_t cabin_setpoints_tick;
    _Atomic uint32_t cabin_setpoints_packed;
    _Atomic bool cabin_fan_seen;
    _Atomic uint32_t cabin_fan_tick;
    _Atomic uint8_t cabin_fan_level;
    _Atomic bool cabin_auto_seen;
    _Atomic bool cabin_auto_on;
    _Atomic uint32_t cabin_auto_tick;
    // 0x1B3 bytes 4 and 5 carry the in-car and second cabin temperatures, and
    // 0x148 byte 5 the outside temperature; all use 0.5 C per count, -40 C.
    _Atomic bool cabin_temp_seen;
    _Atomic uint32_t cabin_temp_tick;
    _Atomic int16_t cabin_temp_tenths;
    _Atomic int16_t cabin_temp2_tenths;
    _Atomic bool outside_temp_seen;
    _Atomic uint32_t outside_temp_tick;
    _Atomic int16_t outside_temp_tenths;
    // Retries already spent on the running sequence.
    uint8_t retries;
    // Set by the sender when can_send() rejects a frame; tick-only.
    bool tx_failed;
} climate_state_t;

static climate_state_t climate;

// ********************* payloads *********************

static const uint8_t wake_data[8] = {0x00U, 0xD0U, 0x00U, 0x00U,
                                     0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t idle_data[8] = {0x00U, 0xC0U, 0x00U, 0x00U,
                                     0x00U, 0x00U, 0x00U, 0x00U};
// 0x4A2 D2 = 0xF3: the session-open envelope. The head unit sends D3 = 0x43 one
// burst ahead of 0x4F1 00 D0 and D3 = 0xC3 120 ms later, but only when the car
// was asleep; an awake car gets no F3 pair at all (2026-11-04, 01:57 local).
static const uint8_t session_open_data[8] = {0x00U, 0x00U, 0xF3U, 0x43U,
                                             0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t session_commit_data[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                               0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t opcode_data[8] = {0x00U, 0x00U, 0x00U, 0x01U,
                                       0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t trailer_data[8] = {0};
// 0x4DD is 5 Hz on this car and reads 08 in byte 4 while it is awake; only
// byte 2 changes when the session opens.
static const uint8_t state_data[8] = {0x00U, 0x00U, 0x00U, 0x00U,
                                      0x08U, 0x00U, 0x00U, 0x00U};
// While the head unit carries a remote request it raises byte 2 of 0x4DD to
// 0xFE ("a command is pending") and drops it back to 0x00 at the apply.
static const uint8_t state_pending_data[8] = {0x00U, 0x00U, 0xFEU, 0x00U,
                                              0x08U, 0x00U, 0x00U, 0x00U};

// 0x39B counters captured from the Bluelink charge start and stop streams.
static const uint8_t charge_base_counters[5] = {
    0x00U, 0x04U, 0x08U, 0x0CU, 0x10U,
};
static const uint8_t charge_start_counters[15] = {
    0x54U, 0x58U, 0x5CU, 0x60U, 0x64U, 0x68U, 0x6CU, 0x70U,
    0x74U, 0x78U, 0x7CU, 0x40U, 0x44U, 0x48U, 0x4CU,
};
static const uint8_t charge_stop_counters[10] = {
    0x14U, 0x18U, 0x1CU, 0x20U, 0x24U,
    0x28U, 0x2CU, 0x30U, 0x34U, 0x38U,
};
static const uint8_t charge_tail_counters[5] = {
    0x3CU, 0x00U, 0x04U, 0x08U, 0x0CU,
};

// ********************* senders *********************

static void send_frame_on(can_bus_t bus, uint32_t identifier,
                          const uint8_t data[8]) {
    twai_message_t packet = {0};
    packet.identifier = identifier;
    packet.data_length_code = 8U;
    memcpy(packet.data, data, 8U);
    const esp_err_t err = can_send(bus, &packet, 1);
    if (err != ESP_OK) {
        if (!climate.tx_failed) {
            ESP_LOGE(TAG,
                     "remote command: CAN send failed on bus %d frame 0x%03lX "
                     "result %d",
                     (int)bus, (unsigned long)identifier, (int)err);
        }
        climate.tx_failed = true;
    }
}

static void send_climate_frame(uint32_t identifier, const uint8_t data[8]) {
    send_frame_on(climate_car_bus(), identifier, data);
}

// raw = 2T - 28, expressed in tenths of a degree so the half-degree steps the
// app offers (22.5 C -> 0x11) come out exactly.
static uint8_t setpoint_raw_from_tenths(int16_t tenths) {
    if (tenths < CLIMATE_SETPOINT_MIN_TENTHS) {
        tenths = CLIMATE_SETPOINT_MIN_TENTHS;
    } else if (tenths > CLIMATE_SETPOINT_MAX_TENTHS) {
        tenths = CLIMATE_SETPOINT_MAX_TENTHS;
    }
    return (uint8_t)((tenths - CLIMATE_SETPOINT_MIN_TENTHS) / 5);
}

// 0x4A2 payload for a climate start, built from the options instead of a fixed
// array in the table. Without options this is the plain start. Every option
// turns the burst into the 0xC3 form and ORs its bits into the request mask.
// The front/rear/steering button captures all have 0xF0 in byte 6. A cloud front
// start uses 0x00 there, but that shape is not used until it can be tested on a
// car; keep the captured head-unit-button shape:
//
//   front defrost     0F C3 00 00 F0 00
//   rear/side defrost 7F C3 00 00 F0 00   mask 0x0F | 0x50 | 0x20
//   steering heat     DF C3 00 00 F0 00   mask 0x0F | 0x50 | 0x80
//
// Only one option at a time was ever captured, so combinations are an OR of the
// bits seen in those three: rear + steering together come out as mask 0xFF,
// which no capture shows and which collides with the apply mask. That
// combination has not been tested on a car.
static void build_climate_payload(uint8_t out[8], bool apply) {
    const uint16_t options = climate.options;
    uint8_t mask = 0x0FU;
    uint8_t commit = climate.car_awake ? 0xC3U : 0x03U;
    uint8_t extra = 0x00U;
    if ((options & (CLIMATE_OPTION_REAR_DEFROST | CLIMATE_OPTION_STEERING_HEAT))
            != 0U) {
        mask |= 0x40U | 0x10U;
    }
    if ((options & CLIMATE_OPTION_REAR_DEFROST) != 0U) {
        mask |= 0x20U;
    }
    if ((options & CLIMATE_OPTION_STEERING_HEAT) != 0U) {
        mask |= 0x80U;
    }
    if (options != 0U) {
        commit = 0xC3U;
        extra = (climate.test_flags & CLIMATE_TEST_OPTIONS_NO_EXTRA) != 0U
            ? 0x00U : 0xF0U;
    }
    out[0] = 0x00U;
    out[1] = 0x00U;
    out[2] = apply ? 0xFFU : mask;
    out[3] = commit;
    out[4] = apply ? 0xFFU : 0x00U;
    out[5] = apply ? 0xFFU : 0x00U;
    out[6] = extra;
    out[7] = 0x00U;
}

static void send_climate_burst(const climate_command_t *command, bool apply) {
    if (command_id(command) == CLIMATE_CMD_START) {
        uint8_t payload[8];
        build_climate_payload(payload, apply);
        send_climate_frame(CLIMATE_REQUEST_FRAME_ID, payload);
    } else {
        send_climate_frame(CLIMATE_REQUEST_FRAME_ID,
                           apply ? command->apply : command->request);
    }
}

// The touchscreen's own seat command is 0x4A2 F3 03 <front levels>
// <rear levels> 00 00 for three frames, then the same frame with 0xFF in each
// selected seat byte for three more. D5's high nibble is the driver and its
// low nibble the passenger; D6's high nibble is rear left and its low nibble
// rear right. 0xF leaves that side unchanged. A pair with no seat selected is
// sent as 0x00 so it does not disturb that pair.
static void send_seat_burst(bool apply) {
    const bool any_front = climate.driver_seat != CLIMATE_SEAT_NO_CHANGE
        || climate.passenger_seat != CLIMATE_SEAT_NO_CHANGE;
    const bool any_rear = climate.rear_left_seat != CLIMATE_SEAT_NO_CHANGE
        || climate.rear_right_seat != CLIMATE_SEAT_NO_CHANGE;
    if (!any_front && !any_rear) {
        return;
    }
    uint8_t front = 0x00U;
    uint8_t rear = 0x00U;
    if (any_front) {
        const uint8_t driver = climate.driver_seat != CLIMATE_SEAT_NO_CHANGE
            ? climate.driver_seat : 0x0FU;
        const uint8_t passenger =
            climate.passenger_seat != CLIMATE_SEAT_NO_CHANGE
                ? climate.passenger_seat : 0x0FU;
        front = (uint8_t)((driver << 4) | passenger);
    }
    if (any_rear) {
        const uint8_t rear_left = climate.rear_left_seat != CLIMATE_SEAT_NO_CHANGE
            ? climate.rear_left_seat : 0x0FU;
        const uint8_t rear_right =
            climate.rear_right_seat != CLIMATE_SEAT_NO_CHANGE
                ? climate.rear_right_seat : 0x0FU;
        rear = (uint8_t)((rear_left << 4) | rear_right);
    }
    if (apply) {
        if (any_front) {
            front = 0xFFU;
        }
        if (any_rear) {
            rear = 0xFFU;
        }
    }
    uint8_t payload[8] = {
        0x00U, 0x00U, 0xF3U, 0x03U, front, rear, 0x00U, 0x00U,
    };
    send_climate_frame(CLIMATE_REQUEST_FRAME_ID, payload);
}

static void send_wake_frame(void) {
    send_climate_frame(CLIMATE_WAKE_FRAME_ID, wake_data);
}

static void send_idle_frame(void) {
    send_climate_frame(CLIMATE_WAKE_FRAME_ID, idle_data);
}

// One I-CAN frame. The counter steps +4 and wraps at 0x40, as the telematics
// unit's does.
static void send_tmu(uint8_t state, uint8_t setpoint, uint8_t command_class,
                     uint8_t phase) {
    uint8_t data[8] = {state, setpoint, 0x00U, climate.session_counter, 0x00U,
                       command_class, phase, 0x00U};
    climate.session_counter = (uint8_t)((climate.session_counter + 4U) & 0x3FU);
    send_frame_on(climate_tmu_bus(), CLIMATE_TMU_FRAME_ID, data);
}

// The charge telegrams step through their own captured counter tables rather
// than the shared session counter used by the climate telegrams.
static void send_charge_tmu(uint8_t counter, uint8_t byte4,
                            uint8_t command_class, uint8_t phase) {
    uint8_t data[8] = {0x00U, 0x00U, 0x00U, counter, byte4, command_class,
                       phase, 0x00U};
    send_frame_on(climate_tmu_bus(), CLIMATE_TMU_FRAME_ID, data);
}

static void send_charge_base(uint32_t tick) {
    if (tick < CLIMATE_CHARGE_BASE_TICK
            || tick >= CLIMATE_CHARGE_COMMAND_TICK
            || (tick - CLIMATE_CHARGE_BASE_TICK)
                   % CLIMATE_SESSION_PERIOD_TICKS != 0U) {
        return;
    }
    const uint32_t index =
        (tick - CLIMATE_CHARGE_BASE_TICK) / CLIMATE_SESSION_PERIOD_TICKS;
    if (index < CLIMATE_CHARGE_BASE_FRAMES) {
        send_charge_tmu(charge_base_counters[index], 0x00U, 0x03U, 0x10U);
    }
}

static void send_charge_start_frame(uint32_t tick) {
    if (tick < CLIMATE_CHARGE_OPEN_TICKS) {
        send_wake_frame();
        return;
    }
    if (tick < CLIMATE_CHARGE_COMMAND_TICK) {
        if (tick % CLIMATE_KEEPALIVE_TICKS == 0U) {
            send_wake_frame();
        }
        send_charge_base(tick);
        return;
    }
    if (tick % CLIMATE_KEEPALIVE_TICKS == 0U) {
        send_wake_frame();
    }
    if (tick % CLIMATE_SESSION_PERIOD_TICKS == 3U) {
        const uint32_t index =
            ((tick - CLIMATE_CHARGE_COMMAND_TICK) / CLIMATE_SESSION_PERIOD_TICKS)
            % (sizeof(charge_start_counters) / sizeof(charge_start_counters[0]));
        send_charge_tmu(charge_start_counters[index], 0xF1U, 0x03U, 0x10U);
    }
    if (tick >= CLIMATE_CHARGE_START_STATE_TICK
            && tick % CLIMATE_SESSION_PERIOD_TICKS == 4U) {
        send_climate_frame(CLIMATE_STATE_FRAME_ID, state_data);
    }
}

static void send_charge_stop_frame(uint32_t tick) {
    if (tick >= CLIMATE_CHARGE_STOP_STATE_TICK
            && tick < CLIMATE_CHARGE_STOP_CLOSE_TICK
            && tick % CLIMATE_SESSION_PERIOD_TICKS == 2U) {
        send_climate_frame(CLIMATE_STATE_FRAME_ID, state_data);
    }
    if (tick < CLIMATE_CHARGE_OPEN_TICKS) {
        send_wake_frame();
        return;
    }
    if (tick < CLIMATE_CHARGE_COMMAND_TICK) {
        if (tick % CLIMATE_KEEPALIVE_TICKS == 0U) {
            send_wake_frame();
        }
        send_charge_base(tick);
        return;
    }
    if (tick < CLIMATE_CHARGE_STOP_CLASS_END_TICK) {
        if (tick % CLIMATE_SESSION_PERIOD_TICKS == 3U) {
            const uint32_t index = ((tick - CLIMATE_CHARGE_COMMAND_TICK)
                    / CLIMATE_SESSION_PERIOD_TICKS)
                % (sizeof(charge_stop_counters)
                        / sizeof(charge_stop_counters[0]));
            send_charge_tmu(charge_stop_counters[index], 0x00U, 0x43U, 0x10U);
        }
        return;
    }
    if (tick < CLIMATE_CHARGE_STOP_TAIL_TICK) {
        if (tick == CLIMATE_CHARGE_STOP_CLASS_END_TICK) {
            send_wake_frame();
        }
        return;
    }
    if (tick < CLIMATE_CHARGE_STOP_CLOSE_TICK) {
        if ((tick - CLIMATE_CHARGE_STOP_TAIL_TICK)
                % CLIMATE_SESSION_PERIOD_TICKS == 0U) {
            const uint32_t index = (tick - CLIMATE_CHARGE_STOP_TAIL_TICK)
                / CLIMATE_SESSION_PERIOD_TICKS;
            if (index < CLIMATE_CHARGE_STOP_TAIL_FRAMES) {
                send_charge_tmu(charge_tail_counters[index], 0x00U, 0x03U,
                                0x10U);
            }
        }
        return;
    }
    send_idle_frame();
}

// The session announce. With the head unit talking the car is already in a
// session and the running form completes it; with the head unit silent the
// announce has to open the session, which only the idle form does. See the
// header comment for the measured rates.
static void send_start_announce(uint8_t command_class) {
    send_tmu(0x00U, 0x00U, command_class, 0x10U);
}

// The running class-3 announce carries the requested setpoint. Real cloud and
// head-unit starts send this before the 0x4A2 request; without it the car
// keeps its previous setpoint.
static void send_start_setpoint(uint8_t command_class) {
    send_tmu(0x50U, climate.setpoint_raw, command_class, 0x10U);
}

// The class that opens a start: the cloud sequence uses class 1, the head-unit
// button only ever sends class 3, and the idle form needs class 3 to open the
// session.
static uint8_t start_announce_class(void) {
    return climate.car_awake ? 0x01U : 0x03U;
}

static const climate_command_t *current_command(void);

// Lock/unlock replay, including the remote window the car waits for.
static void send_lock_unlock_frame(uint32_t tick) {
    const climate_command_t *command = current_command();
    const bool lock = command_id(command) == CLIMATE_CMD_LOCK;
    const uint8_t (*sequence)[8] = lock ? lock_sequence : unlock_sequence;
    const uint32_t request = CLIMATE_LOCK_REQUEST_TICK;

    if ((tick % CLIMATE_SESSION_PERIOD_TICKS) == 4U) {
        send_climate_frame(CLIMATE_STATE_FRAME_ID, state_data);
    }
    if (tick < request) {
        if ((tick % CLIMATE_KEEPALIVE_TICKS) == 0U) {
            send_idle_frame();
        }
        return;
    }
    for (size_t i = 0U; i < 6U; i++) {
        const uint32_t start = request + lock_sequence_ticks[i];
        if (tick >= start && tick < start + CLIMATE_BURST_TICKS) {
            send_climate_frame(CLIMATE_REQUEST_FRAME_ID, sequence[i]);
        }
    }
    if (tick < CLIMATE_LOCK_SESSION_TICK) {
        if ((tick % CLIMATE_KEEPALIVE_TICKS) == 0U) {
            send_idle_frame();
        }
        return;
    }
    // The remote window: 0x4F1 00 D0 and the class-1 telematics announce.
    if (tick == CLIMATE_LOCK_SESSION_TICK
            || tick < CLIMATE_LOCK_SESSION_TICK + CLIMATE_BURST_TICKS) {
        send_wake_frame();
    } else if ((tick - CLIMATE_LOCK_SESSION_TICK)
                   % CLIMATE_KEEPALIVE_TICKS == 19U) {
        send_wake_frame();
    }
    if (tick < CLIMATE_LOCK_CLOSE_TICK
            && (tick - CLIMATE_LOCK_SESSION_TICK)
                   % CLIMATE_SESSION_PERIOD_TICKS == 0U) {
        send_tmu(0x00U, 0x00U, 0x01U, 0x10U);
    }
    if (tick >= CLIMATE_LOCK_OPCODE_TICK
            && tick < CLIMATE_LOCK_OPCODE_TICK + CLIMATE_BURST_TICKS) {
        send_climate_frame(CLIMATE_OPCODE_FRAME_ID, opcode_data);
    } else if (tick >= CLIMATE_LOCK_OPCODE_TICK + CLIMATE_BURST_TICKS
                   && tick < CLIMATE_LOCK_OPCODE_TICK
                                  + 2U * CLIMATE_BURST_TICKS) {
        send_climate_frame(CLIMATE_OPCODE_FRAME_ID, trailer_data);
    }
    if (tick >= CLIMATE_LOCK_CLOSE_TICK) {
        if (tick < CLIMATE_LOCK_END_TICK) {
            send_idle_frame();
        }
    }
}

// Keeps the session alive: 0x39B and 0x4DD at 5 Hz, 0x4F1 at 1 Hz, on their own
// offsets inside a 200 ms period.
static void send_session_frames(const climate_command_t *command, uint32_t tick) {
    const uint32_t phase = tick % CLIMATE_SESSION_PERIOD_TICKS;
    if (command_id(command) == CLIMATE_CMD_STOP) {
        // A stop is this telegram and nothing else. The car reports "not
        // running, no setpoint" while it executes, so bytes 0..1 are zero.
        if (phase == 0U) {
            if (tick >= CLIMATE_STOP_ANNOUNCE_TICK
                    && tick < CLIMATE_STOP_ANNOUNCE_END) {
                send_tmu(0x00U, 0x00U, 0x01U, 0x10U);
            } else if (tick >= CLIMATE_STOP_ANNOUNCE_END
                    && tick < CLIMATE_STOP_CLIMATE_END) {
                send_tmu(0x00U, 0x00U, 0x03U, 0x10U);
            } else if (tick >= CLIMATE_STOP_CLIMATE_END
                    && tick < CLIMATE_STOP_APPLY_END) {
                send_tmu(0x00U, 0x00U, 0x03U, 0x14U);
            } else if (tick >= CLIMATE_STOP_APPLY_END) {
                send_tmu(0x00U, 0x00U, 0x00U, 0x00U);
            }
        }
    } else if (phase == 3U) {
        if (command_id(command) == CLIMATE_CMD_LOCK
                || command_id(command) == CLIMATE_CMD_UNLOCK) {
            // Lock and unlock are M-CAN only; leave the car's I-CAN
            // heartbeat to the telematics unit so the two never interleave.
        } else if (command_id(command) == CLIMATE_CMD_START
                   && climate.on_not_ready) {
            // The ON (Not Ready) start drives 0x39B from climate_tick()
            // itself, on its own 5-tick grid.
        } else if (command_id(command) == CLIMATE_CMD_START
                   && tick < CLIMATE_TRAILER_TICK) {
            if (!climate.car_awake) {
                if (tick >= CLIMATE_WAKE_LEAD_TICKS
                        - CLIMATE_CLASS3_SETPOINT_LEAD_TICKS) {
                    send_start_setpoint(0x03U);
                } else {
                    const uint8_t cls = (tick < CLIMATE_WAKE_LEAD_TICKS)
                                            ? start_announce_class() : 0x03U;
                    send_start_announce(cls);
                }
            } else if (tick >= CLIMATE_WAKE_LEAD_TICKS) {
                // During the request window the awake start still needs a
                // class-3 running frame; the idle class-3 window above has
                // already run before this point.
                send_start_setpoint(0x03U);
            }
        } else {
            // The running heartbeat is class 0, phase 0. Only a start names a
            // setpoint; lock, unlock and the idle states announce 0x00, which
            // is how the car reports "no setpoint".
            const bool running = tick >= command->state_tick;
            const uint8_t setpoint = (command_id(command) == CLIMATE_CMD_START)
                                         ? climate.setpoint_raw : 0x00U;
            send_tmu(running ? command->tmu_state : 0x00U, setpoint, 0x00U,
                     0x00U);
        }
    } else if (phase == 4U) {
        // A start on an awake car is the case the car ignores; show it the
        // pending marker the head unit raises for its own requests, then let
        // the byte fall back to 0x00 once the apply has gone out.
        if (command_id(command) == CLIMATE_CMD_START && tick < CLIMATE_TRAILER_TICK) {
            send_climate_frame(CLIMATE_STATE_FRAME_ID, state_pending_data);
        } else {
            send_climate_frame(CLIMATE_STATE_FRAME_ID, state_data);
        }
    }
    if (command_id(command) != CLIMATE_CMD_STOP
            && (tick % CLIMATE_KEEPALIVE_TICKS) == 11U) {
        send_wake_frame();
    }
}

// ********************* response log *********************

// Only a couple of bytes per frame say anything about the command; the rest is
// a counter, a clock or a checksum. These are the ones seen moving.
typedef struct {
    uint32_t id;
    uint8_t first;
    uint8_t second;
} climate_watch_t;

static const climate_watch_t climate_watch[] = {
    {CLIMATE_WAKE_FRAME_ID, 1U, 0U},      // session bit, stay-alive byte
    {CLIMATE_REQUEST_FRAME_ID, 2U, 3U},   // request mask, command byte
    {CLIMATE_OPCODE_FRAME_ID, 3U, 4U},    // opcode, its trailer
    {CLIMATE_TMU_FRAME_ID, 0U, 3U},       // I-CAN session heartbeat
    {0x037U, 0U, 1U},                     // vehicle power state
    {0x4DDU, 2U, 4U},                     // state byte, mode
    {0x4EBU, 4U, 2U},                     // active flag, minutes
    {0x380U, 3U, 4U},                     // DATC setpoints
    {0x2ADU, 1U, 0U},                     // BMS precondition state
};

#define CLIMATE_EVENT_HU 0x8000U

static uint32_t pack_event(uint32_t id, uint8_t first, uint8_t second,
                           can_bus_t bus) {
    return id | ((uint32_t)first << 16) | ((uint32_t)second << 24)
           | (bus == climate_car_bus() ? 0U : CLIMATE_EVENT_HU);
}

static void log_event(uint32_t event) {
    // these frames repeat every few hundred milliseconds; only edges matter
    if (event == atomic_load_explicit(&climate.event, memory_order_relaxed)) {
        return;
    }
    atomic_store_explicit(&climate.event, event, memory_order_relaxed);
    atomic_store_explicit(&climate.event_tick,
                          atomic_load_explicit(&climate.now_tick,
                                               memory_order_relaxed),
                          memory_order_relaxed);
    atomic_store_explicit(&climate.event_valid, true, memory_order_relaxed);

    const char *bus = (event & CLIMATE_EVENT_HU) != 0U ? "head-unit" : "car";
    const unsigned id = (unsigned)(event & 0x7FFU);
    const unsigned first = (unsigned)((event >> 16) & 0xFFU);
    const unsigned second = (unsigned)((event >> 24) & 0xFFU);

    // say how far into the replay the response arrived, which is the only
    // thing that makes these lines useful later
    if (atomic_load_explicit(&climate.started, memory_order_relaxed)) {
        const uint32_t start =
            atomic_load_explicit(&climate.start_tick, memory_order_relaxed);
        const uint32_t now =
            atomic_load_explicit(&climate.now_tick, memory_order_relaxed);
        const int32_t delta = (int32_t)(now - start);
        const uint32_t since = delta > 0 ? (uint32_t)delta * 4U / 10U : 0U;
        ESP_LOGI(TAG, "response 0x%03X %02X %02X on the %s bus at +%u.%u s", id,
                 first, second, bus, (unsigned)(since / 10U),
                 (unsigned)(since % 10U));
    } else {
        ESP_LOGI(TAG, "response 0x%03X %02X %02X on the %s bus", id, first,
                 second, bus);
    }
}

// 0x2AD byte 0/1: 04 01 = climate on, 00 02 = off (byte 3 is a sub-state and
// must not be part of the test).
static void note_climate_state(const twai_message_t *msg) {
    if (msg->identifier != 0x2ADU || msg->data_length_code < 2U) {
        return;
    }
    uint8_t state = 0U;
    if ((msg->data[0] & 0x04U) != 0U && msg->data[1] == 0x01U) {
        state = 1U;
    } else if (msg->data[0] == 0x00U && msg->data[1] == 0x02U) {
        state = 2U;
    }
    if (state != 0U) {
        atomic_store_explicit(&climate.car_climate, state, memory_order_relaxed);
    }
}

static void note_cabin_state(const twai_message_t *msg) {
    const uint32_t now =
        atomic_load_explicit(&climate.now_tick, memory_order_relaxed);
    if (msg->identifier == 0x380U && msg->data_length_code >= 8U) {
        const uint32_t packed = (uint32_t)msg->data[3]
            | ((uint32_t)msg->data[4] << 8)
            | ((uint32_t)msg->data[5] << 16)
            | ((uint32_t)msg->data[6] << 24);
        atomic_store_explicit(&climate.cabin_setpoints_packed, packed,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_setpoints_tick, now,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_setpoints_seen, true,
                              memory_order_relaxed);
    } else if (msg->identifier == 0x146U && msg->data_length_code >= 6U) {
        atomic_store_explicit(&climate.cabin_mode_on, msg->data[5] == 0x05U,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_mode_tick, now,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_mode_seen, true,
                              memory_order_relaxed);
    } else if (msg->identifier == 0x149U && msg->data_length_code >= 4U) {
        atomic_store_explicit(&climate.cabin_fan_level,
                              (uint8_t)((msg->data[3] >> 2) & 0x0FU),
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_fan_tick, now,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_fan_seen, true,
                              memory_order_relaxed);
    } else if (msg->identifier == 0x42AU && msg->data_length_code >= 4U) {
        const uint8_t auto_level = (uint8_t)(msg->data[3] & 0x07U);
        atomic_store_explicit(&climate.cabin_auto_on,
                              auto_level >= 2U && auto_level <= 4U,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_auto_tick, now,
                              memory_order_relaxed);
        atomic_store_explicit(&climate.cabin_auto_seen, true,
                              memory_order_relaxed);
    } else if (msg->identifier == 0x1B3U && msg->data_length_code >= 8U) {
        if (msg->data[5] != 0xFFU && msg->data[4] != 0xFFU) {
            atomic_store_explicit(
                &climate.cabin_temp_tenths,
                (int16_t)((uint16_t)msg->data[5] * 5U - 400U),
                memory_order_relaxed);
            atomic_store_explicit(
                &climate.cabin_temp2_tenths,
                (int16_t)((uint16_t)msg->data[4] * 5U - 400U),
                memory_order_relaxed);
            atomic_store_explicit(&climate.cabin_temp_tick, now,
                                  memory_order_relaxed);
            atomic_store_explicit(&climate.cabin_temp_seen, true,
                                  memory_order_relaxed);
        }
    } else if (msg->identifier == 0x148U && msg->data_length_code >= 8U) {
        if (msg->data[5] != 0xFFU) {
            atomic_store_explicit(
                &climate.outside_temp_tenths,
                (int16_t)((uint16_t)msg->data[5] * 5U - 400U),
                memory_order_relaxed);
            atomic_store_explicit(&climate.outside_temp_tick, now,
                                  memory_order_relaxed);
            atomic_store_explicit(&climate.outside_temp_seen, true,
                                  memory_order_relaxed);
        }
    }
}

// ********************* sequence handling *********************

static bool climate_blocking(void) {
    return atomic_load_explicit(&climate.requested, memory_order_relaxed)
           || atomic_load_explicit(&climate.active, memory_order_relaxed);
}

static const climate_command_t *current_command(void) {
    const uint8_t index =
        atomic_load_explicit(&climate.command, memory_order_acquire);
    return &climate_commands[index];
}

static bool car_power_status_awake(uint32_t now) {
    if (!atomic_load_explicit(&climate.power_status_seen,
                              memory_order_acquire)) {
        return false;
    }
    const uint32_t last =
        atomic_load_explicit(&climate.power_status_last_tick,
                             memory_order_relaxed);
    const uint8_t state =
        atomic_load_explicit(&climate.power_status_state, memory_order_relaxed);
    return state != CLIMATE_POWER_STATUS_ASLEEP
           && (now - last) < CLIMATE_AWAKE_TICKS;
}

static bool car_power_status_on_not_ready(uint32_t now) {
    if (!atomic_load_explicit(&climate.power_status_seen,
                              memory_order_acquire)) {
        return false;
    }
    const uint32_t last =
        atomic_load_explicit(&climate.power_status_last_tick,
                             memory_order_relaxed);
    const uint8_t state =
        atomic_load_explicit(&climate.power_status_state, memory_order_relaxed);
    return state == CLIMATE_POWER_STATUS_ON_NOT_READY
           && (now - last) < CLIMATE_AWAKE_TICKS;
}

// Start a fresh attempt at the queued command. `retry` keeps the retry budget;
// a new command resets it.
static void begin_command(uint32_t now, bool retry) {
    const uint32_t hu_last =
        atomic_load_explicit(&climate.hu_4f1_last_tick, memory_order_relaxed);
    atomic_store_explicit(&climate.active, true, memory_order_relaxed);
    atomic_store_explicit(&climate.tick, 0U, memory_order_relaxed);
    atomic_store_explicit(&climate.start_tick, now, memory_order_relaxed);
    atomic_store_explicit(&climate.started, true, memory_order_relaxed);
    atomic_store_explicit(&climate.car_climate, 0U, memory_order_relaxed);
    atomic_store_explicit(&climate.event_valid, false, memory_order_relaxed);
    climate.tx_failed = false;
    climate.session_counter = 0U;
    climate.car_awake =
        atomic_load_explicit(&climate.hu_4f1_seen, memory_order_relaxed)
        && (now - hu_last) < CLIMATE_AWAKE_TICKS
        && car_power_status_awake(now);
    climate.on_not_ready =
        climate.car_awake && car_power_status_on_not_ready(now);
    if (!retry) {
        climate.retries = 0U;
        ESP_LOGI(TAG, "remote command: replaying %s flags 0x%02X",
                 current_command()->label, (unsigned)climate.test_flags);
    }
}

void climate_tick(void) {
    const uint32_t now = atomic_fetch_add_explicit(
        &climate.now_tick, 1U, memory_order_relaxed);

    if (!atomic_load_explicit(&climate.active, memory_order_relaxed)) {
        if (!atomic_exchange_explicit(&climate.requested, false,
                                      memory_order_acq_rel)) {
            return;
        }
        begin_command(now, false);
    }

    if (climate.tx_failed) {
        climate.tx_failed = false;
        atomic_store_explicit(&climate.active, false, memory_order_relaxed);
        ESP_LOGW(TAG, "remote command: CAN send failed, aborting %s",
                 current_command()->label);
        return;
    }

    const climate_command_t *command = current_command();
    uint32_t t = atomic_fetch_add_explicit(
        &climate.tick, 1U, memory_order_relaxed);
    const uint32_t sequence_ticks =
        climate.on_not_ready ? CLIMATE_ON_NOT_READY_CLASS0_TICK
                             : CLIMATE_SEQUENCE_TICKS;
    const uint32_t clear_ticks =
        climate.on_not_ready ? CLIMATE_ON_NOT_READY_CLEAR_TICKS
                             : CLIMATE_CLEAR_TICKS;

    if (command_id(command) == CLIMATE_CMD_CHARGE_START) {
        send_charge_start_frame(t);
        return;
    }
    if (command_id(command) == CLIMATE_CMD_CHARGE_STOP) {
        send_charge_stop_frame(t);
        if (t + 1U >= CLIMATE_CHARGE_STOP_END_TICK) {
            atomic_store_explicit(&climate.active, false,
                                  memory_order_relaxed);
            ESP_LOGI(TAG, "remote command: %s sequence finished",
                     command->label);
        }
        return;
    }

    // An awake start must keep 0x4F1 D0 dominant over the head unit's 1 Hz
    // C0, then announce class-1 idle for the cloud latency window, class-3
    // idle for 0.8 s, and one class-0 phase-0x10 before the request.
    if (command_id(command) == CLIMATE_CMD_START && climate.car_awake) {
        const uint8_t flags = climate.test_flags;
        if ((flags & CLIMATE_TEST_WAKE_1HZ) == 0U
                || t < CLIMATE_BURST_TICKS
                || (t % CLIMATE_KEEPALIVE_TICKS) == 11U) {
            send_wake_frame();
        }
        if (climate.on_not_ready) {
            if (t < CLIMATE_WAKE_LEAD_TICKS) {
                if (t == CLIMATE_WAKE_LEAD_TICKS - 1U) {
                    send_tmu(0x50U, climate.setpoint_raw, 0x03U, 0x10U);
                } else if ((t % CLIMATE_SESSION_PERIOD_TICKS) == 0U) {
                    send_tmu(0x00U, 0x00U, 0x03U, 0x10U);
                }
                return;
            }
            if ((t % CLIMATE_SESSION_PERIOD_TICKS) == 0U) {
                if (t < 230U) {
                    send_tmu(0x50U, climate.setpoint_raw, 0x03U, 0x10U);
                } else {
                    send_tmu(0x50U, climate.setpoint_raw, 0x00U, 0x00U);
                }
            }
        } else if (t < CLIMATE_AWAKE_REQUEST_TICK) {
            if (t < CLIMATE_AWAKE_LEAD_TICKS) {
                if (t >= 3U
                        && (t % CLIMATE_SESSION_PERIOD_TICKS) == 3U) {
                    if ((flags & CLIMATE_TEST_EARLY_SETPOINT) != 0U) {
                        send_start_setpoint(0x01U);
                    } else {
                        send_start_announce(0x01U);
                    }
                }
                if (t == 25U) {
                    send_climate_frame(CLIMATE_STATE_FRAME_ID,
                                       state_pending_data);
                }
                if (t >= 25U && t < 28U) {
                    send_climate_frame(CLIMATE_OPCODE_FRAME_ID, opcode_data);
                } else if (t >= 29U && t < 32U) {
                    send_climate_frame(CLIMATE_OPCODE_FRAME_ID, trailer_data);
                }
            } else if (t < CLIMATE_AWAKE_CLASS0_TICK) {
                if ((t % CLIMATE_SESSION_PERIOD_TICKS) == 3U) {
                    if (t < CLIMATE_AWAKE_CLASS3_SETPOINT_TICK) {
                        send_start_announce(0x03U);
                    } else {
                        send_start_setpoint(0x03U);
                    }
                }
            } else if (t == CLIMATE_AWAKE_CLASS0_TICK) {
                send_tmu(0x00U, 0x00U, 0x00U, 0x10U);
            }
            return;
        } else {
            t -= CLIMATE_AWAKE_LEAD_TICKS;
        }
    } else if (command_id(command) == CLIMATE_CMD_START) {
        if (t < CLIMATE_PREWAKE_TICKS) {
            if (t < CLIMATE_BURST_TICKS
                    || (t % CLIMATE_KEEPALIVE_TICKS) == 0U) {
                send_idle_frame();
            }
            return;
        }
        uint32_t since = t - CLIMATE_PREWAKE_TICKS;
        if (!climate.car_awake) {
            if (since < CLIMATE_BURST_TICKS) {
                if (since == 0U) {
                    // the I-CAN announce opens with the session envelope, ~1 s
                    // before the climate request
                    send_start_announce(start_announce_class());
                }
                send_climate_frame(CLIMATE_REQUEST_FRAME_ID,
                                   session_open_data);
                return;
            }
            if (since < 2U * CLIMATE_BURST_TICKS) {
                send_wake_frame();
                send_climate_frame(CLIMATE_REQUEST_FRAME_ID,
                                   session_commit_data);
                return;
            }
            // Past the wake edge: same schedule as an awake start, with t = 0
            // at the 0x4F1 00 D0 burst.
            since -= CLIMATE_BURST_TICKS;
        }
        t = since;
    }

    if (command_id(command) == CLIMATE_CMD_LOCK
            || command_id(command) == CLIMATE_CMD_UNLOCK) {
        send_lock_unlock_frame(t);
        if (t >= CLIMATE_LOCK_END_TICK) {
            atomic_store_explicit(&climate.active, false,
                                  memory_order_relaxed);
        }
        return;
    }

    if (t < CLIMATE_BURST_TICKS) {
        if (command_id(command) != CLIMATE_CMD_STOP) {
            send_wake_frame();
        }
    } else if (t < CLIMATE_WAKE_LEAD_TICKS) {
        send_session_frames(command, t);
    } else if (t < CLIMATE_TRAILER_TICK - CLIMATE_BURST_TICKS) {
        if (command_id(command) != CLIMATE_CMD_STOP) {
            send_climate_burst(command, false);
        }
        send_session_frames(command, t);
    } else if (t < CLIMATE_TRAILER_TICK) {
        if (command_id(command) != CLIMATE_CMD_STOP) {
            send_climate_burst(command, true);
            send_climate_frame(CLIMATE_OPCODE_FRAME_ID, opcode_data);
        }
        send_session_frames(command, t);
    } else if (t < CLIMATE_SESSION_TICK) {
        // The opcode trailer closes the 0x0C7 pair; a stop sends no 0x0C7.
        if (command_id(command) != CLIMATE_CMD_STOP) {
            send_climate_frame(CLIMATE_OPCODE_FRAME_ID, trailer_data);
        }
        send_session_frames(command, t);
    } else if (t < sequence_ticks) {
        if (command_id(command) == CLIMATE_CMD_START) {
            if (t >= CLIMATE_SEAT_REQUEST_TICK
                    && t < CLIMATE_SEAT_APPLY_TICK) {
                send_seat_burst(false);
            } else if (t >= CLIMATE_SEAT_APPLY_TICK
                       && t < CLIMATE_SEAT_APPLY_TICK + CLIMATE_BURST_TICKS) {
                send_seat_burst(true);
            }
        }
        send_session_frames(command, t);
    } else if (t < clear_ticks) {
        // close the session the way the head unit does, so the car does not
        // think a remote request is still open; a stop is I-CAN only
        // The short ON (Not Ready) start runs its own class-0 tail and keeps
        // D0 alive; sending C0 here at the same time would close that session.
        if (command_id(command) != CLIMATE_CMD_STOP
                && !(command_id(command) == CLIMATE_CMD_START
                     && climate.on_not_ready)) {
            send_idle_frame();
        }
    } else {
        // Grade the attempt from the car's own 0x2AD: a start that left the
        // climate off or a stop that left it on is retried once. If no 0x2AD
        // was seen at all, the car is silent and is left alone.
        const uint8_t reported = atomic_load_explicit(
            &climate.car_climate, memory_order_relaxed);
        const uint8_t want = command_id(command) == CLIMATE_CMD_START ? 1U
                             : command_id(command) == CLIMATE_CMD_STOP ? 2U : 0U;
        if (want != 0U && reported != 0U && reported != want
                && climate.retries < CLIMATE_RETRIES) {
            climate.retries++;
            ESP_LOGW(TAG, "remote command: %s not applied, retrying (%u)",
                     command->label, (unsigned)climate.retries);
            begin_command(now, true);
            return;
        }
        atomic_store_explicit(&climate.active, false, memory_order_relaxed);
        ESP_LOGI(TAG, "remote command: %s sequence finished", command->label);
    }
}

// ********************* receive and forward hooks *********************

void climate_rx_hook(const twai_message_t *msg, can_bus_t rx_bus) {
    if (msg == NULL) {
        return;
    }
    if (msg->identifier == CLIMATE_WAKE_FRAME_ID) {
        // The head unit talks at 1 Hz while the car is awake. Tracking it on
        // receive, rather than only on the forwarding path, keeps the awake
        // check working in independent bus mode, where nothing is forwarded.
        atomic_store_explicit(&climate.hu_4f1_last_tick,
                              atomic_load_explicit(&climate.now_tick,
                                                   memory_order_relaxed),
                              memory_order_relaxed);
        atomic_store_explicit(&climate.hu_4f1_seen, true, memory_order_relaxed);
        // Remember which independent bus carries the head unit. The bridge
        // modes see the same frames on both sides, so only record when the
        // ports are wired as separate buses.
        if (config_server_get_fwd_mode() == FWD_MODE_INDEPENDENT
                && (rx_bus == CAN_BUS_0 || rx_bus == CAN_BUS_1)
                && atomic_load_explicit(&climate.mcan_bus_plus1,
                                        memory_order_relaxed) == 0U) {
            atomic_store_explicit(&climate.mcan_bus_plus1,
                                  (uint8_t)(rx_bus + 1), memory_order_relaxed);
        }
    }
    if (msg->identifier == CLIMATE_TMU_FRAME_ID) {
        // Identify the I-CAN independently from its own 0x39B traffic. In
        // Independent mode the two ports are separate buses, so this is the
        // bus carrying the telematics heartbeat.
        if (config_server_get_fwd_mode() == FWD_MODE_INDEPENDENT
                && (rx_bus == CAN_BUS_0 || rx_bus == CAN_BUS_1)
                && atomic_load_explicit(&climate.ican_bus_plus1,
                                        memory_order_relaxed) == 0U) {
            atomic_store_explicit(&climate.ican_bus_plus1,
                                  (uint8_t)(rx_bus + 1U),
                                  memory_order_relaxed);
        }
        // The I-CAN heartbeat. In independent bus mode this is the only proof
        // that the second bus is wired and awake, so remember the first one.
        if (rx_bus == climate_tmu_bus()) {
            atomic_store_explicit(&climate.tmu_seen, true, memory_order_relaxed);
        }
    }
    if ((msg->identifier == CLIMATE_POWER_STATUS_FRAME_ID
                || msg->identifier == CLIMATE_POWER_STATUS_IONIQ6_FRAME_ID)
            && rx_bus == climate_car_bus()
            && msg->data_length_code >= 1U) {
        // The car's own power state is the awake signal: 0x4F1 stays at 1 Hz
        // 00 F0 while the car sleeps, and 0x038 goes to 0x00 and then stops.
        atomic_store_explicit(&climate.power_status_last_tick,
                              atomic_load_explicit(&climate.now_tick,
                                                   memory_order_relaxed),
                              memory_order_relaxed);
        atomic_store_explicit(&climate.power_status_state,
                              (uint8_t)(msg->data[0] & CLIMATE_POWER_STATUS_MASK),
                              memory_order_relaxed);
        atomic_store_explicit(&climate.power_status_seen, true,
                              memory_order_release);
    }
    if (msg->data_length_code < 8U) {
        return;
    }
    note_cabin_state(msg);
    note_climate_state(msg);
    for (size_t i = 0; i < sizeof(climate_watch) / sizeof(climate_watch[0]); i++) {
        if (msg->identifier != climate_watch[i].id) {
            continue;
        }
        const uint8_t first = msg->data[climate_watch[i].first];
        const uint8_t second = msg->data[climate_watch[i].second];
        // skip the idle states of the two frames that also carry a trailer
        if (msg->identifier == CLIMATE_OPCODE_FRAME_ID && first == 0U
                && second == 0U) {
            return;
        }
        if (msg->identifier == CLIMATE_WAKE_FRAME_ID && (first & 0x10U) == 0U) {
            return;
        }
        log_event(pack_event(msg->identifier, first, second, rx_bus));
        return;
    }
}

fwd_result_t climate_fwd_hook(twai_message_t *msg, can_bus_t fwd_bus) {
    if (fwd_bus != climate_car_bus()) {
        return FWD_PASSTHROUGH;
    }
    if (!climate_blocking()) {
        return FWD_PASSTHROUGH;
    }
    if (msg->identifier == CLIMATE_REQUEST_FRAME_ID
            && msg->data_length_code >= 1U) {
        // The head unit starts the same remote command on its own as soon as
        // the request reaches it; suppress its copy so the car sees one.
        return FWD_BLOCK;
    }
    if (command_id(current_command()) == CLIMATE_CMD_STOP) {
        // A stop is this telegram and nothing else. Rewriting the head unit's
        // 0x4F1/0x4DD/0x4EB heartbeats to the start-session markers here would
        // reopen the session the stop is trying to close.
        return FWD_PASSTHROUGH;
    }
    if (msg->identifier == CLIMATE_WAKE_FRAME_ID
            && msg->data_length_code >= 2U) {
        // Parallel mode: the head unit's own 00 F0/C0 keepalive arrives here.
        // Rewrite byte 1 to our 00 D0 window and re-inject it behind the
        // original -- but only when the byte is not already 0xD0. Rewriting an
        // unchanged frame would just inject a duplicate.
        if (msg->data[1] != 0xD0U) {
            msg->data[1] = 0xD0U;
            return FWD_MODIFIED;
        }
        return FWD_PASSTHROUGH;
    }
    // The head unit itself raises the request markers on 0x4DD (byte 2) and
    // 0x4EB (byte 4) when it sees our request. Injecting them from the first
    // tick made them overlap the whole session; the real captures have 0x4DD
    // 0xFE for one frame and 0x4EB 0x80 only after the request, so leave both
    // frames untouched and let the head unit's own timing through.
    if (msg->identifier == CLIMATE_REQUEST_FRAME_ID
            || msg->identifier == CLIMATE_WAKE_FRAME_ID) {
        // too short to rewrite safely; block rather than pass the HU's copy on
        return FWD_BLOCK;
    }
    return FWD_PASSTHROUGH;
}

// ********************* public API *********************

static bool climate_seat_level_valid(uint8_t level) {
    return level == CLIMATE_SEAT_NO_CHANGE
        || level == CLIMATE_SEAT_OFF
        || level == CLIMATE_SEAT_LOW_HEAT
        || level == CLIMATE_SEAT_MEDIUM_HEAT
        || level == CLIMATE_SEAT_HIGH_HEAT;
}

static bool climate_rear_seat_level_valid(uint8_t level) {
    return level == CLIMATE_SEAT_NO_CHANGE
        || level == CLIMATE_SEAT_OFF
        || level == CLIMATE_SEAT_LOW_HEAT
        || level == CLIMATE_SEAT_HIGH_HEAT;
}

esp_err_t climate_request_start_temp(uint8_t command, int16_t setpoint_tenths,
                                     uint16_t options, uint8_t driver_seat,
                                     uint8_t passenger_seat,
                                     uint8_t rear_left_seat,
                                     uint8_t rear_right_seat,
                                     uint8_t test_flags) {
    if (command >= CLIMATE_CMD_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!climate_seat_level_valid(driver_seat)
            || !climate_seat_level_valid(passenger_seat)
            || !climate_rear_seat_level_valid(rear_left_seat)
            || !climate_rear_seat_level_valid(rear_right_seat)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((test_flags & (uint8_t)~CLIMATE_TEST_ALL) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    // Option masks are whole 8-bit 0x4A2 masks, not independent bits; refuse
    // combinations instead of OR-ing them into a mask the car ignores.
    if ((options & (uint16_t)~CLIMATE_OPTION_ALL) != 0U
            || (command == CLIMATE_CMD_START && options != 0U
                && (options & (options - 1U)) != 0U)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (command != CLIMATE_CMD_START
            && (driver_seat != CLIMATE_SEAT_NO_CHANGE
                || passenger_seat != CLIMATE_SEAT_NO_CHANGE
                || rear_left_seat != CLIMATE_SEAT_NO_CHANGE
                || rear_right_seat != CLIMATE_SEAT_NO_CHANGE)) {
        return ESP_ERR_INVALID_ARG;
    }
    // Start and stop replay the I-CAN heartbeat as well as the M-CAN burst, so
    // they only work when both buses are wired as independent channels; lock
    // and unlock are M-CAN only and run in any mode. All of them need their
    // M-CAN bus enabled. A start can run before the first heartbeat so its
    // wake preamble brings the telematics unit up, and a stop can run while
    // the car is asleep.
    const bool needs_tmu = command == CLIMATE_CMD_START
        || command == CLIMATE_CMD_STOP
        || command == CLIMATE_CMD_CHARGE_START
        || command == CLIMATE_CMD_CHARGE_STOP;
    if (needs_tmu && config_server_get_fwd_mode() != FWD_MODE_INDEPENDENT) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (!can_is_enabled(climate_car_bus())) {
        return ESP_ERR_INVALID_STATE;
    }
    if (needs_tmu && !can_is_enabled(climate_tmu_bus())) {
        return ESP_ERR_INVALID_STATE;
    }
    // A request that is still waiting for the tick to pick it up counts as
    // busy too: the UI disables its buttons on climate_is_active(), which is
    // exactly this condition.
    if (climate_blocking()) {
        // A start may take over the tail of a previous non-start command once
        // that command's bus work is done (lock, then start a few seconds
        // later; start after our own stop). Everything past the done point is
        // just heartbeat, and the start replays from scratch. Starts never
        // take over other starts (the retry logic owns those).
        const uint8_t cur = atomic_load_explicit(&climate.command,
                                                 memory_order_relaxed);
        const uint32_t t = atomic_load_explicit(&climate.tick,
                                                memory_order_relaxed);
        const bool picking_up =
            !atomic_load_explicit(&climate.active, memory_order_relaxed);
        // A stop is still sending its class telegrams until its apply end;
        // the other commands finish at the first heartbeat tick.
        const uint32_t done_tick = cur == CLIMATE_CMD_STOP
            ? (uint32_t)CLIMATE_STOP_APPLY_END + 1U
            : (uint32_t)CLIMATE_SESSION_TICK;
        if (command == CLIMATE_CMD_CHARGE_STOP
                && cur == CLIMATE_CMD_CHARGE_START) {
            // The charging session follows the 0x39B/0x4F1 stream, so a stop
            // must interrupt the start and begin its closing sequence now.
            atomic_store_explicit(&climate.requested, false,
                                  memory_order_relaxed);
            atomic_store_explicit(&climate.active, false,
                                  memory_order_relaxed);
        } else if (command == CLIMATE_CMD_STOP && cur == CLIMATE_CMD_START) {
            // A stop pressed while the start is still announcing must abort
            // it, not fail with 409 until the whole 10-20 s replay has run.
            // The stop sequence restarts from its own first telegram.
            atomic_store_explicit(&climate.requested, false,
                                  memory_order_relaxed);
            atomic_store_explicit(&climate.active, false,
                                  memory_order_relaxed);
        } else if (command == CLIMATE_CMD_START
                && cur != CLIMATE_CMD_START
                && cur != CLIMATE_CMD_CHARGE_START
                && cur != CLIMATE_CMD_CHARGE_STOP
                && (picking_up || t >= done_tick)) {
            atomic_store_explicit(&climate.requested, false,
                                  memory_order_relaxed);
            atomic_store_explicit(&climate.active, false,
                                  memory_order_relaxed);
        } else {
            return ESP_ERR_INVALID_STATE;
        }
    }
    // The setpoint and the options have to be in place before the tick sees
    // the command.
    climate.setpoint_raw = setpoint_raw_from_tenths(setpoint_tenths);
    climate.options = (uint16_t)(options & CLIMATE_OPTION_ALL);
    climate.driver_seat = driver_seat;
    climate.passenger_seat = passenger_seat;
    climate.rear_left_seat = rear_left_seat;
    climate.rear_right_seat = rear_right_seat;
    climate.test_flags = test_flags;
    // Block the head unit's copies from here, before the precondition task
    // gets a chance to start the sequence.
    atomic_store_explicit(&climate.command, command, memory_order_release);
    atomic_store_explicit(&climate.requested, true, memory_order_release);
    return ESP_OK;
}

uint8_t climate_command_count(void) {
    return (uint8_t)CLIMATE_CMD_COUNT;
}

const char *climate_command_label(uint8_t command) {
    if (command >= CLIMATE_CMD_COUNT) {
        return "unknown";
    }
    return climate_commands[command].label;
}

uint8_t climate_get_active_command(void) {
    if (!climate_blocking()) {
        return (uint8_t)CLIMATE_CMD_COUNT;
    }
    return atomic_load_explicit(&climate.command, memory_order_relaxed);
}

bool climate_is_active(void) {
    return climate_blocking();
}

uint8_t climate_get_test_flags(void) {
    return climate.test_flags;
}

bool climate_charge_active(void) {
    return climate_blocking()
        && atomic_load_explicit(&climate.command, memory_order_relaxed)
            == CLIMATE_CMD_CHARGE_START;
}

bool climate_ican_heartbeat_seen(void) {
    return atomic_load_explicit(&climate.tmu_seen, memory_order_relaxed);
}

bool climate_get_ican_bus(uint8_t *ican_bus) {
    if (ican_bus == NULL) {
        return false;
    }
    const uint8_t stored = atomic_load_explicit(&climate.ican_bus_plus1,
                                                memory_order_relaxed);
    if (stored == 0U) {
        return false;
    }
    *ican_bus = (uint8_t)(stored - 1U);
    return true;
}

bool climate_get_mcan_bus(uint8_t *mcan_bus) {
    if (mcan_bus == NULL) {
        return false;
    }
    const uint8_t stored = atomic_load_explicit(&climate.mcan_bus_plus1,
                                                memory_order_relaxed);
    if (stored == 0U) {
        return false;
    }
    *mcan_bus = (uint8_t)(stored - 1U);
    return true;
}

bool climate_get_cabin_status(climate_cabin_status_t *out) {
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    const uint32_t now =
        atomic_load_explicit(&climate.now_tick, memory_order_relaxed);
    const bool mode_seen =
        atomic_load_explicit(&climate.cabin_mode_seen, memory_order_relaxed);
    const uint32_t mode_tick =
        atomic_load_explicit(&climate.cabin_mode_tick, memory_order_relaxed);
    const bool sp_seen =
        atomic_load_explicit(&climate.cabin_setpoints_seen,
                             memory_order_relaxed);
    const uint32_t sp_tick =
        atomic_load_explicit(&climate.cabin_setpoints_tick,
                             memory_order_relaxed);
    const bool fan_seen =
        atomic_load_explicit(&climate.cabin_fan_seen, memory_order_relaxed);
    const uint32_t fan_tick =
        atomic_load_explicit(&climate.cabin_fan_tick, memory_order_relaxed);
    const bool auto_seen =
        atomic_load_explicit(&climate.cabin_auto_seen, memory_order_relaxed);
    const uint32_t auto_tick =
        atomic_load_explicit(&climate.cabin_auto_tick, memory_order_relaxed);
    const bool mode_fresh =
        mode_seen && (now - mode_tick) < CLIMATE_CABIN_STALE_TICKS;
    const bool sp_fresh =
        sp_seen && (now - sp_tick) < CLIMATE_CABIN_STALE_TICKS;
    const bool fan_fresh =
        fan_seen && (now - fan_tick) < CLIMATE_CABIN_STALE_TICKS;
    const bool auto_fresh =
        auto_seen && (now - auto_tick) < CLIMATE_CABIN_STALE_TICKS;
    const bool temp_seen =
        atomic_load_explicit(&climate.cabin_temp_seen, memory_order_relaxed);
    const uint32_t temp_tick =
        atomic_load_explicit(&climate.cabin_temp_tick, memory_order_relaxed);
    const bool temp_fresh =
        temp_seen && (now - temp_tick) < CLIMATE_CABIN_STALE_TICKS;
    const bool outside_seen =
        atomic_load_explicit(&climate.outside_temp_seen, memory_order_relaxed);
    const uint32_t outside_tick =
        atomic_load_explicit(&climate.outside_temp_tick,
                             memory_order_relaxed);
    const bool outside_fresh =
        outside_seen && (now - outside_tick) < CLIMATE_CABIN_STALE_TICKS;

    if (sp_fresh) {
        const uint32_t packed =
            atomic_load_explicit(&climate.cabin_setpoints_packed,
                                 memory_order_relaxed);
        bool on = false;
        uint8_t raw = 0U;
        for (unsigned i = 0U; i < 4U; i++) {
            const uint8_t value = (uint8_t)((packed >> (i * 8U)) & 0xFFU);
            if (value != 0U) {
                on = true;
                if (raw == 0U) {
                    raw = value;
                }
            }
        }
        out->on = on;
        out->setpoint_valid = on;
        if (on) {
            // 0x380 uses the same raw code as 0x39B: raw = 2T - 28.
            out->setpoint_tenths = (uint16_t)((uint32_t)raw * 5U + 140U);
        }
    } else if (mode_fresh) {
        out->on = atomic_load_explicit(&climate.cabin_mode_on,
                                       memory_order_relaxed);
    }
    if (fan_fresh) {
        out->fan_valid = true;
        out->fan_level = atomic_load_explicit(&climate.cabin_fan_level,
                                              memory_order_relaxed);
    }
    if (auto_fresh) {
        out->auto_valid = true;
        out->auto_on = atomic_load_explicit(&climate.cabin_auto_on,
                                            memory_order_relaxed);
    }
    if (temp_fresh) {
        out->cabin_temp_valid = true;
        out->cabin_temp_tenths = atomic_load_explicit(
            &climate.cabin_temp_tenths, memory_order_relaxed);
        out->cabin_temp2_valid = true;
        out->cabin_temp2_tenths = atomic_load_explicit(
            &climate.cabin_temp2_tenths, memory_order_relaxed);
    }
    if (outside_fresh) {
        out->outside_temp_valid = true;
        out->outside_temp_tenths = atomic_load_explicit(
            &climate.outside_temp_tenths, memory_order_relaxed);
    }
    out->valid = mode_fresh || sp_fresh || fan_fresh || auto_fresh;
    return out->valid;
}

bool climate_get_status(char *out, size_t len) {
    if (out == NULL || len == 0U) {
        return false;
    }

    const bool active = atomic_load_explicit(&climate.active, memory_order_relaxed);
    const bool queued = !active
        && atomic_load_explicit(&climate.requested, memory_order_relaxed);
    const uint32_t tick = atomic_load_explicit(&climate.tick, memory_order_relaxed);
    const char *label = current_command()->label;

    // one tick is 40 ms, so tick * 4 / 10 is tenths of a second
    char phase[64];
    if (active) {
        const uint32_t elapsed = tick * 4U / 10U;
        const uint8_t current = command_id(current_command());
        if (current == CLIMATE_CMD_CHARGE_START) {
            snprintf(phase, sizeof(phase), "replaying %s %u.%u s (open)",
                     label, (unsigned)(elapsed / 10U),
                     (unsigned)(elapsed % 10U));
        } else {
            uint32_t total_ticks = (uint32_t)CLIMATE_CLEAR_TICKS;
            if (current == CLIMATE_CMD_START) {
                if (climate.on_not_ready) {
                    total_ticks = CLIMATE_ON_NOT_READY_CLEAR_TICKS;
                } else {
                    total_ticks += climate.car_awake
                                       ? CLIMATE_AWAKE_LEAD_TICKS
                                       : CLIMATE_PREWAKE_TICKS;
                    if (!climate.car_awake) {
                        total_ticks += CLIMATE_BURST_TICKS;
                    }
                }
            } else if (current == CLIMATE_CMD_CHARGE_STOP) {
                total_ticks = CLIMATE_CHARGE_STOP_END_TICK;
            } else if (current == CLIMATE_CMD_LOCK
                    || current == CLIMATE_CMD_UNLOCK) {
                total_ticks = CLIMATE_LOCK_END_TICK;
            }
            const uint32_t total = total_ticks * 4U / 10U;
            snprintf(phase, sizeof(phase), "replaying %s %u.%u/%u.%u s%s",
                     label, (unsigned)(elapsed / 10U),
                     (unsigned)(elapsed % 10U), (unsigned)(total / 10U),
                     (unsigned)(total % 10U),
                     climate.car_awake ? " (awake)" : "");
        }
    } else if (queued) {
        snprintf(phase, sizeof(phase), "queued %s", label);
    } else {
        snprintf(phase, sizeof(phase), "idle");
    }

    // Last logged edge, so the Status tab shows what the car answered.
    char event[80] = {0};
    if (atomic_load_explicit(&climate.event_valid, memory_order_relaxed)) {
        const uint32_t ev =
            atomic_load_explicit(&climate.event, memory_order_relaxed);
        const uint32_t ev_tick =
            atomic_load_explicit(&climate.event_tick, memory_order_relaxed);
        const uint32_t start_tick =
            atomic_load_explicit(&climate.start_tick, memory_order_relaxed);
        const unsigned id = (unsigned)(ev & 0x7FFU);
        const unsigned first = (unsigned)((ev >> 16) & 0xFFU);
        const unsigned second = (unsigned)((ev >> 24) & 0xFFU);
        const char *bus = (ev & CLIMATE_EVENT_HU) != 0U ? "hu" : "car";
        if (atomic_load_explicit(&climate.started, memory_order_relaxed)) {
            const int32_t delta = (int32_t)(ev_tick - start_tick);
            const uint32_t since = delta > 0 ? (uint32_t)delta * 4U / 10U : 0U;
            snprintf(event, sizeof(event), "; last 0x%03X %02X %02X %s +%u.%u s",
                     id, first, second, bus, (unsigned)(since / 10U),
                     (unsigned)(since % 10U));
        } else {
            snprintf(event, sizeof(event), "; last 0x%03X %02X %02X %s", id,
                     first, second, bus);
        }
    }

    snprintf(out, len, "%s%s", phase, event);
    return true;
}

#else

void climate_tick(void) {}

fwd_result_t climate_fwd_hook(twai_message_t *msg, can_bus_t fwd_bus) {
    (void)msg;
    (void)fwd_bus;
    return FWD_PASSTHROUGH;
}

void climate_rx_hook(const twai_message_t *msg, can_bus_t rx_bus) {
    (void)msg;
    (void)rx_bus;
}

bool climate_ican_heartbeat_seen(void) {
    return false;
}

bool climate_get_ican_bus(uint8_t *ican_bus) {
    (void)ican_bus;
    return false;
}

bool climate_get_mcan_bus(uint8_t *mcan_bus) {
    (void)mcan_bus;
    return false;
}

esp_err_t climate_request_start_temp(uint8_t command, int16_t setpoint_tenths,
                                     uint16_t options, uint8_t driver_seat,
                                     uint8_t passenger_seat,
                                     uint8_t rear_left_seat,
                                     uint8_t rear_right_seat,
                                     uint8_t test_flags) {
    (void)command;
    (void)setpoint_tenths;
    (void)options;
    (void)driver_seat;
    (void)passenger_seat;
    (void)rear_left_seat;
    (void)rear_right_seat;
    (void)test_flags;
    return ESP_ERR_NOT_SUPPORTED;
}

uint8_t climate_get_test_flags(void) {
    return 0U;
}

uint8_t climate_command_count(void) {
    return 0U;
}

const char *climate_command_label(uint8_t command) {
    (void)command;
    return "unknown";
}

uint8_t climate_get_active_command(void) {
    return (uint8_t)CLIMATE_CMD_COUNT;
}

bool climate_is_active(void) {
    return false;
}

bool climate_charge_active(void) {
    return false;
}

bool climate_get_status(char *out, size_t len) {
    (void)out;
    (void)len;
    return false;
}

#endif
