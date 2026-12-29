// Remote command replays (climate.c): frame order, burst timing, the heartbeat
// contents per command, and the forward-blocking window, against the fake clock
// and a recording can_send.

#include <string.h>
#include "can.h"
#include "climate.h"
#include "config_server.h"
#include "support/test_support.h"

// ********************* recording can_send *********************

#define MAX_SENT 8192U

typedef struct {
    uint32_t id;
    uint8_t data[8];
    can_bus_t bus;
} sent_t;

static sent_t sent[MAX_SENT];
static size_t sent_count;
static int wrong_bus;
static bool fail_send;
static bool buses_enabled = true;

bool can_is_enabled(can_bus_t bus) {
    (void)bus;
    return buses_enabled;
}

esp_err_t can_send(can_bus_t bus, twai_message_t *message, TickType_t ticks_to_wait) {
    (void)ticks_to_wait;
    if (fail_send) {
        return ESP_FAIL;
    }
    // the 0x39B heartbeat is I-CAN (bus 0 here), every command is M-CAN (bus 1)
    if (bus != (message->identifier == 0x39BU ? CAN_BUS_0 : CAN_BUS_1)) {
        wrong_bus++;
    }
    if (sent_count < MAX_SENT) {
        sent[sent_count].id = message->identifier;
        sent[sent_count].bus = bus;
        memcpy(sent[sent_count].data, message->data, 8U);
        sent_count++;
    }
    return ESP_OK;
}

// can_fwd_mode, as config_server.c reports it; the climate gate reads it
static int8_t stub_fwd_mode = FWD_MODE_MITM;

int8_t config_server_get_fwd_mode(void) { return stub_fwd_mode; }

// Bus roles: the rig's defaults, I-CAN on bus 0 and M-CAN on bus 1. The same
// mapping the device uses unless the user swaps the two ports.
uint8_t config_server_get_ican_bus(void) { return 0; }
uint8_t config_server_get_mcan_bus(void) { return 1; }

// ********************* expected payloads *********************

// 0x4F1 byte 1 bit 4: the head unit's session bit, which is what brings the
// car's climate ECUs up before the command arrives
static const uint8_t wake_payload[8] = {0x00U, 0xD0U, 0x00U, 0x00U,
                                        0x00U, 0x00U, 0x00U, 0x00U};
// 0x4A2 D2 = 0x0F (climate only), D3 = 0x03
static const uint8_t request_payload[8] = {0x00U, 0x00U, 0x0FU, 0x03U,
                                           0x00U, 0x00U, 0x00U, 0x00U};
// 0x4A2 apply phase: D2 = 0xFF, D4/D5 = 0xFF 0xFF
static const uint8_t apply_payload[8] = {0x00U, 0x00U, 0xFFU, 0x03U,
                                         0xFFU, 0xFFU, 0x00U, 0x00U};
// awake writes carry the C3 commit bit in D3
static const uint8_t request_payload_c3[8] = {0x00U, 0x00U, 0x0FU, 0xC3U,
                                              0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t apply_payload_c3[8] = {0x00U, 0x00U, 0xFFU, 0xC3U,
                                            0xFFU, 0xFFU, 0x00U, 0x00U};
static const uint8_t session_open_payload[8] = {0x00U, 0x00U, 0xF3U, 0x43U,
                                                0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t session_commit_payload[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                                  0x00U, 0x00U, 0x00U, 0x00U};
// 0x0C7 D4 = 0x01: the head unit's remote opcode
static const uint8_t opcode_payload[8] = {0x00U, 0x00U, 0x00U, 0x01U,
                                          0x00U, 0x00U, 0x00U, 0x00U};
static const uint8_t trailer_payload[8] = {0};
// 0x4DD is 5 Hz on this car and only byte 2 moves when the session opens
static const uint8_t state_payload[8] = {0x00U, 0x00U, 0x00U, 0x00U,
                                         0x08U, 0x00U, 0x00U, 0x00U};
// pending marker the head unit raises in byte 2 while its own request is in
// flight, which a start mirrors
static const uint8_t state_pending_payload[8] = {0x00U, 0x00U, 0xFEU, 0x00U,
                                                 0x08U, 0x00U, 0x00U, 0x00U};
// lock: request/apply differ only in the follow-up state nibble (D6 0x40)
static const uint8_t lock_request_payload[8] = {0x00U, 0x00U, 0xF3U, 0x43U,
                                                0x00U, 0x00U, 0xC0U, 0x00U};
static const uint8_t lock_apply_c0_payload[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                                 0x00U, 0x00U, 0xC0U, 0x00U};
static const uint8_t lock_apply_payload[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                              0x00U, 0x00U, 0x40U, 0x00U};
static const uint8_t lock_apply_zero_payload[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                                   0x00U, 0x00U, 0x00U, 0x00U};
// unlock has the same request and only D6 0xD0/F0 in the apply
static const uint8_t unlock_apply_payload[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                                0x00U, 0x00U, 0xD0U, 0x00U};
static const uint8_t unlock_apply_f0_payload[8] = {0x00U, 0x00U, 0xF3U, 0xC3U,
                                                   0x00U, 0x00U, 0xF0U, 0x00U};

static bool payload_is(size_t index, uint32_t id, const uint8_t expected[8]) {
    return index < sent_count
           && sent[index].id == id
           && memcmp(sent[index].data, expected, 8U) == 0;
}

static void feed_head_unit(void) {
    twai_message_t frame = {0};
    frame.identifier = 0x4F1U;
    frame.data_length_code = 8U;
    memcpy(frame.data, wake_payload, 8U);
    climate_rx_hook(&frame, CAN_BUS_0);
}

static void feed_power_status(uint32_t identifier, uint8_t state,
                              can_bus_t bus) {
    twai_message_t frame = {0};
    frame.identifier = identifier;
    frame.data_length_code = 8U;
    frame.data[0] = state;
    climate_rx_hook(&frame, bus);
}

// a 0x39B frame is an announce while it is opening the session and the running
// heartbeat once the request has gone out; the two shapes differ in state and
// setpoint, not just class
static bool tmu_is_announce(const sent_t *frame) {
    return frame->id == 0x39BU && (frame->data[5] | frame->data[6]) != 0U;
}

// long enough for the whole replay plus the release checks
#define CLIMATE_TEST_TICKS 520U

// ticks until the running command finishes, for suites that start later
static void run_current_sequence(void) {
    for (size_t tick = 0; tick < CLIMATE_TEST_TICKS && climate_is_active(); tick++) {
        climate_tick();
    }
    CHECK(!climate_is_active());
}

static esp_err_t request_command(uint8_t command) {
    return climate_request_start_temp(command, CLIMATE_SETPOINT_DEFAULT_TENTHS, 0U,
                                      0U, 0U, 0U, 0U, 0U);
}

static bool run_start_for_awake_check(void) {
    char status[96];

    CHECK(request_command(0) == ESP_OK);
    climate_tick();
    CHECK(climate_get_status(status, sizeof(status)));
    const bool awake = strstr(status, "(awake)") != NULL;
    const bool short_lead = strstr(status, "/10.8 s") != NULL;
    CHECK_MSG(strstr(status,
                     awake ? (short_lead ? "/10.8 s" : "/20.3 s")
                           : "/11.4 s") != NULL,
              "unexpected status: %s", status);
    run_current_sequence();
    return awake;
}

static void age_out_awake_window(void) {
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
}

// ********************* suites *********************

// Start and stop replay the car's I-CAN heartbeat, so they need independent
// buses. Neither needs a 0x39B heartbeat since boot: a start runs its wake
// preamble, and a stop is what puts an asleep car back to sleep. Lock and
// unlock are M-CAN only. This suite runs right after suite_bus_roles(), while
// the heartbeat is still unseen.
static void suite_ican_refusals(void) {
    const size_t before = sent_count;

    // age out the 0x4F1 the logging suite fed, so the next start is a cold one
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }

    // mitm mode: start and stop never queue, nothing is sent
    CHECK(!climate_ican_heartbeat_seen());
    CHECK(request_command(0) == ESP_ERR_NOT_SUPPORTED);
    CHECK(request_command(1) == ESP_ERR_NOT_SUPPORTED);
    CHECK(request_command(4) == ESP_ERR_NOT_SUPPORTED);
    CHECK(request_command(5) == ESP_ERR_NOT_SUPPORTED);
    CHECK(!climate_is_active());
    CHECK(sent_count == before);

    // independent mode, no heartbeat yet: both start and stop run
    stub_fwd_mode = FWD_MODE_INDEPENDENT;
    CHECK(request_command(1) == ESP_OK);
    CHECK(climate_is_active());
    run_current_sequence();
    CHECK(sent_count > before);
    CHECK(request_command(0) == ESP_OK);
    run_current_sequence();

    // a 0x39B on the M-CAN bus is not the car's heartbeat
    twai_message_t heartbeat = {0};
    heartbeat.identifier = 0x39BU;
    heartbeat.data_length_code = 8U;
    heartbeat.data[1] = 0x28U;
    climate_rx_hook(&heartbeat, CAN_BUS_1);
    CHECK(!climate_ican_heartbeat_seen());

    // on the I-CAN bus it is
    climate_rx_hook(&heartbeat, CAN_BUS_0);
    CHECK(climate_ican_heartbeat_seen());
}

// The I-CAN is identified from 0x39B and the M-CAN from 0x4F1 in Independent
// mode. Each role latches independently; seeing one bus does not decide the
// other role, and later frames do not move an already detected bus.
static void suite_bus_roles(void) {
    uint8_t ican = 99, mcan = 99;
    twai_message_t frame = {0};

    stub_fwd_mode = FWD_MODE_INDEPENDENT;
    CHECK(!climate_get_ican_bus(&ican));
    CHECK(!climate_get_mcan_bus(&mcan));

    // The I-CAN is detected from its own 0x39B traffic. This bus 1 placement
    // is deliberately not the default bus 0.
    frame.identifier = 0x39BU;
    frame.data_length_code = 8U;
    climate_rx_hook(&frame, CAN_BUS_1);
    CHECK(climate_get_ican_bus(&ican));
    CHECK(ican == CAN_BUS_1);
    CHECK(!climate_get_mcan_bus(&mcan));

    // The M-CAN is detected separately from 0x4F1, on its own bus.
    frame.identifier = 0x4F1U;
    frame.data_length_code = 8U;
    memcpy(frame.data, wake_payload, 8U);
    climate_rx_hook(&frame, CAN_BUS_0);
    CHECK(climate_get_mcan_bus(&mcan));
    CHECK(mcan == CAN_BUS_0);
    CHECK(climate_get_ican_bus(&ican));
    CHECK(ican == CAN_BUS_1);

    // A later 0x4F1 on the other bus does not move the M-CAN role.
    climate_rx_hook(&frame, CAN_BUS_1);
    CHECK(climate_get_mcan_bus(&mcan));
    CHECK(mcan == CAN_BUS_0);
    CHECK(climate_get_ican_bus(&ican));
    CHECK(ican == CAN_BUS_1);

    stub_fwd_mode = FWD_MODE_MITM;
}

// The car's answers are only interesting as edges, and they are reported as one
// short line the Status tab can show.
static void suite_logging(void) {
    char status[64];
    twai_message_t frame = {0};
    frame.data_length_code = 8U;

    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle") == 0);

    // idle session frames (bit 4 clear) are not a state change
    frame.identifier = 0x4F1U;
    frame.data[1] = 0xC0U;
    climate_rx_hook(&frame, CAN_BUS_0);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle") == 0);

    // the session bit, as the head unit sends it
    memcpy(frame.data, wake_payload, 8U);
    climate_rx_hook(&frame, CAN_BUS_0);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle; last 0x4F1 D0 00 hu") == 0);

    // the car answers on its own bus with its own 0x4A2 payload
    frame.identifier = 0x4A2U;
    frame.data[2] = 0x01U;
    climate_rx_hook(&frame, CAN_BUS_1);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle; last 0x4A2 01 00 car") == 0);

    // the head unit's active flag
    frame.identifier = 0x4EBU;
    memcpy(frame.data, "\x20\xA0\x16\x01\x80\x00\x00\x00", 8U);
    climate_rx_hook(&frame, CAN_BUS_0);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle; last 0x4EB 80 16 hu") == 0);

    // the vehicle power state is the clearest "it worked" edge
    frame.identifier = 0x037U;
    memcpy(frame.data, "\x22\x00\x00\x10\x00\x40\x00\x00", 8U);
    climate_rx_hook(&frame, CAN_BUS_1);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle; last 0x037 22 00 car") == 0);

    // repeating the same frame must not move the reported edge
    climate_rx_hook(&frame, CAN_BUS_1);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strcmp(status, "idle; last 0x037 22 00 car") == 0);
}

// A fresh request is invisible until it is queued, then blocks both frames on
// the way to the car (and only to the car) before the tick picks it up.
static void suite_blocking_window(void) {
    twai_message_t frame = {0};
    const size_t before = sent_count;

    for (int i = 0; i < 10; i++) {
        climate_tick();
    }
    // idle ticks send nothing (relative: the gating suite ran a replay before)
    CHECK(sent_count == before);
    CHECK(!climate_is_active());
    frame.identifier = 0x4A2U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_PASSTHROUGH);
    frame.identifier = 0x4F1U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_PASSTHROUGH);

    CHECK(request_command(0) == ESP_OK);
    CHECK(climate_is_active());
    CHECK(strcmp(climate_command_label(0), "start") == 0);
    CHECK(climate_command_count() == 6U);
    CHECK(strcmp(climate_command_label(1), "stop") == 0);
    CHECK(strcmp(climate_command_label(4), "charge start") == 0);
    CHECK(strcmp(climate_command_label(5), "charge stop") == 0);
    frame.identifier = 0x4A2U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_BLOCK);
    frame.identifier = 0x4F1U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_BLOCK);
    // A full head-unit keepalive is rewritten to the remote session window,
    // and a frame that already carries D0 is not duplicated.
    frame.data_length_code = 2U;
    frame.data[1] = 0xF0U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_MODIFIED);
    CHECK(frame.data[1] == 0xD0U);
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_PASSTHROUGH);
    frame.data_length_code = 0U;
    // the head unit side is untouched, and so is every other frame
    frame.identifier = 0x4A2U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_0) == FWD_PASSTHROUGH);
    frame.identifier = 0x4EBU;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_PASSTHROUGH);

    // a second request while this one is queued is refused, and off the end of
    // the table is an argument error rather than a run
    CHECK(request_command(0) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(6) == ESP_ERR_INVALID_ARG);
}

// A start from sleep: the 3 s wake preamble, the F3 envelope, a 1.04 s lead
// with the I-CAN announce opening the session in its idle form, the two-phase
// 0x4A2 and the 0x0C7 opcode/trailer, the running heartbeat, then release.
static void suite_start_sleeping(void) {
    run_current_sequence();
    // let the head unit's last frame age out of the 2 s awake window
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
    sent_count = 0;
    CHECK(request_command(0) == ESP_OK);
    CHECK(climate_is_active());

    size_t c0 = 0, open = 0, d0 = 0, commit = 0, request = 0;
    size_t apply = 0, opcode = 0, trailer = 0, state = 0, tmu_count = 0;
    size_t open_index = 0, d0_index = 0, request_tick = 0, last_send_tick = 0;
    uint8_t counter = 0U;
    for (size_t tick = 0; tick < CLIMATE_TEST_TICKS; tick++) {
        size_t previous = sent_count;
        climate_tick();
        for (size_t k = previous; k < sent_count; k++) {
            last_send_tick = tick;
            if (sent[k].id == 0x4F1U && sent[k].data[1] == 0xC0U) {
                c0++;
            }
            if (sent[k].id == 0x4F1U && sent[k].data[1] == 0xD0U) {
                if (d0 == 0U) {
                    d0_index = k;
                }
                d0++;
            }
            if (sent[k].id == 0x4A2U) {
                if (memcmp(sent[k].data, session_open_payload, 8U) == 0) {
                    if (open == 0U) {
                        open_index = k;
                    }
                    open++;
                } else if (memcmp(sent[k].data, session_commit_payload, 8U) == 0) {
                    commit++;
                } else if (payload_is(k, 0x4A2U, request_payload)) {
                    if (request == 0U) {
                        request_tick = tick;
                    }
                    request++;
                } else if (payload_is(k, 0x4A2U, apply_payload)) {
                    apply++;
                }
            }
            if (sent[k].id == 0x0C7U) {
                if (payload_is(k, 0x0C7U, opcode_payload)) {
                    opcode++;
                } else if (payload_is(k, 0x0C7U, trailer_payload)) {
                    trailer++;
                }
            }
            if (sent[k].id == 0x4DDU) {
                // a start raises the pending marker until the apply, exactly as
                // the head unit does for its own requests
                CHECK(memcmp(sent[k].data, state_pending_payload, 8U) == 0
                      || memcmp(sent[k].data, state_payload, 8U) == 0);
                state++;
            }
            if (sent[k].id == 0x39BU) {
                CHECK_MSG(sent[k].data[3] == counter, "0x39B counter %02X at %u",
                          (unsigned)sent[k].data[3], (unsigned)k);
                if (sent[k].data[5] == 0x03U) {
                    // Class 3 opens the sleeping session in its idle form,
                    // then carries the setpoint before the 0x4A2 request.
                    CHECK(sent[k].data[6] == 0x10U);
                    if (sent[k].data[1] == 0x00U) {
                        CHECK(sent[k].data[0] == 0x00U);
                    } else {
                        CHECK(sent[k].data[0] == 0x50U);
                        CHECK(sent[k].data[1] == 0x10U);
                    }
                } else {
                    // running heartbeat: class 0, phase 0, setpoint announced
                    CHECK(sent[k].data[0] == 0x50U);
                    CHECK(sent[k].data[1] == 0x10U);
                    CHECK(sent[k].data[5] == 0x00U);
                    CHECK(sent[k].data[6] == 0x00U);
                }
                counter = (uint8_t)((counter + 4U) & 0x3FU);
                tmu_count++;
            }
        }
    }

    // rest bit: three in the preamble burst, 1 Hz at 25 and 50 ticks, then
    // the closing burst of three
    CHECK(c0 == 8U);
    // the envelope, then the request 26 ticks (1.04 s) after the D0 burst
    CHECK(open == 3U);
    CHECK(commit == 3U);
    CHECK_MSG(d0 >= 3U, "d0 %u", (unsigned)d0);
    CHECK(open_index < d0_index);
    CHECK(request == 3U);
    CHECK_MSG(request_tick == 104U, "request_tick %u", (unsigned)request_tick);
    CHECK(apply == 3U);
    CHECK(opcode == 3U);
    CHECK(trailer == 3U);
    CHECK(state > 0U && tmu_count > 0U);
    // nothing is sent after the closing burst
    CHECK(last_send_tick < CLIMATE_TEST_TICKS - 1U);

    // the sequence releases the block when it finishes, and can run again
    CHECK(!climate_is_active());
    twai_message_t frame = {0};
    frame.identifier = 0x4A2U;
    CHECK(climate_fwd_hook(&frame, CAN_BUS_1) == FWD_PASSTHROUGH);
}

// An awake car: the head unit has been on 0x4F1 and a non-asleep power-status
// frame has been seen within the last 2 s. The verified awake cloud shape is
// 12 s of class-1 idle, then class-3 idle followed by class-3 with the
// setpoint, one class-0 phase 0x10, and the C3 request. The head unit's 1 Hz
// C0 is beaten by D0 sent every tick.
static void suite_start_awake(void) {
    feed_head_unit();
    feed_power_status(0x038U, 0x01U, CAN_BUS_1);

    run_current_sequence();
    const size_t before = sent_count;
    CHECK(request_command(0) == ESP_OK);
    for (size_t tick = 0; tick < CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }

    size_t announce = 0, running = 0, class1 = 0, envelope = 0, requests = 0;
    size_t applies = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U) {
            if (memcmp(sent[i].data, session_open_payload, 8U) == 0
                    || memcmp(sent[i].data, session_commit_payload, 8U) == 0) {
                envelope++;
            } else if (payload_is(i, 0x4A2U, request_payload_c3)) {
                requests++;
            } else if (payload_is(i, 0x4A2U, apply_payload_c3)) {
                applies++;
            }
        }
        if (sent[i].id != 0x39BU) {
            continue;
        }
        if (sent[i].data[5] == 0x01U) {
            CHECK(sent[i].data[1] == 0x00U);
            CHECK(sent[i].data[6] == 0x10U);
            announce++;
            class1++;
        } else if (sent[i].data[5] == 0x03U) {
            CHECK(sent[i].data[6] == 0x10U);
            if (sent[i].data[1] == 0x00U) {
                CHECK(sent[i].data[0] == 0x00U);
                announce++;
            } else {
                CHECK(sent[i].data[0] == 0x50U);
                CHECK(sent[i].data[1] == 0x10U);
                running++;
            }
        } else if (sent[i].data[6] == 0x10U) {
            // class-0 phase-0x10 idle frame before the request
            CHECK(sent[i].data[0] == 0x00U);
            CHECK(sent[i].data[1] == 0x00U);
            announce++;
        } else {
            CHECK(sent[i].data[0] == 0x50U);
            CHECK(sent[i].data[1] == 0x10U);
            CHECK(sent[i].data[5] == 0x00U);
            running++;
        }
    }
    CHECK(announce > 0U && running > 0U);
    CHECK(class1 > 0U);
    CHECK(envelope == 0U);
    CHECK(requests == 3U);
    CHECK(applies == 3U);
    CHECK(!climate_is_active());
}

// 0x4F1 alone does not mean the car is awake: the head unit still sends 00 F0
// at 1 Hz while asleep. The car's power-status frame must also be fresh,
// non-asleep, and received on the car bus before a start uses the awake shape.
static void suite_awake_gate(void) {
    run_current_sequence();
    sent_count = 0U;

    // 0x4F1 alone: the car is asleep.
    age_out_awake_window();
    feed_head_unit();
    CHECK(!run_start_for_awake_check());

    // A recent Off_Asleep state is still asleep.
    age_out_awake_window();
    feed_head_unit();
    feed_power_status(0x038U, 0x00U, CAN_BUS_1);
    CHECK(!run_start_for_awake_check());

    // The power state must come from the car bus, not the head-unit bus.
    age_out_awake_window();
    feed_head_unit();
    feed_power_status(0x038U, 0x01U, CAN_BUS_0);
    CHECK(!run_start_for_awake_check());

    // A fresh power status without a recent 0x4F1 is not awake either.
    age_out_awake_window();
    feed_head_unit();
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
    feed_power_status(0x038U, 0x01U, CAN_BUS_1);
    CHECK(!run_start_for_awake_check());

    // A fresh 0x4F1 with an aged-out power status is asleep.
    age_out_awake_window();
    feed_power_status(0x038U, 0x01U, CAN_BUS_1);
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
    feed_head_unit();
    CHECK(!run_start_for_awake_check());

    // Both fresh and the power state non-zero: awake.
    age_out_awake_window();
    feed_head_unit();
    feed_power_status(0x038U, 0x01U, CAN_BUS_1);
    CHECK(run_start_for_awake_check());

    // The latest power state wins: a later Off_Asleep overrides an awake one.
    age_out_awake_window();
    feed_head_unit();
    feed_power_status(0x038U, 0x01U, CAN_BUS_1);
    feed_power_status(0x038U, 0x00U, CAN_BUS_1);
    CHECK(!run_start_for_awake_check());

    // Ioniq 6 uses the 29-bit power-status frame id.
    age_out_awake_window();
    feed_head_unit();
    feed_power_status(0x00C03503U, 0x02U, CAN_BUS_1);
    CHECK(run_start_for_awake_check());

    age_out_awake_window();
    sent_count = 0U;
}

// ON (Not Ready) accepts the short class-3 lead instead of the 12 s class-1
// wake announce: five base frames at 5 Hz, class-3 running from 1 s through
// 9 s, and class-0 after that.
static void suite_start_on_not_ready(void) {
    age_out_awake_window();
    const size_t before = sent_count;
    feed_head_unit();
    feed_power_status(0x038U, 0x02U, CAN_BUS_1);
    CHECK(request_command(0) == ESP_OK);
    for (size_t tick = 0; tick < CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }

    size_t base = 0, class3_running = 0, class0_running = 0, class1 = 0;
    size_t requests = 0, applies = 0, envelope = 0, idle_wake = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U) {
            if (payload_is(i, 0x4A2U, request_payload_c3)) {
                requests++;
            } else if (payload_is(i, 0x4A2U, apply_payload_c3)) {
                applies++;
            } else if (memcmp(sent[i].data, session_open_payload, 8U) == 0
                    || memcmp(sent[i].data, session_commit_payload, 8U) == 0) {
                envelope++;
            }
        } else if (sent[i].id == 0x39BU) {
            if (sent[i].data[5] == 0x01U) {
                class1++;
            } else if (sent[i].data[0] == 0x00U
                    && sent[i].data[5] == 0x03U
                    && sent[i].data[6] == 0x10U) {
                base++;
            } else if (sent[i].data[0] == 0x50U
                    && sent[i].data[5] == 0x03U
                    && sent[i].data[6] == 0x10U) {
                class3_running++;
            } else if (sent[i].data[0] == 0x50U
                    && sent[i].data[5] == 0x00U
                    && sent[i].data[6] == 0x00U) {
                class0_running++;
            }
        } else if (sent[i].id == 0x4F1U && sent[i].data[1] == 0xC0U) {
            idle_wake++;
        }
    }
    CHECK(class1 == 0U);
    CHECK(base == 5U);
    CHECK(class3_running > 0U);
    CHECK(class0_running > 0U);
    CHECK(envelope == 0U);
    CHECK(requests == 3U);
    CHECK(applies == 3U);
    CHECK(idle_wake == 0U);
    CHECK(!climate_is_active());
    sent_count = 0U;
}

// A stop is the telematics telegram on the I-CAN and nothing else: no 0x4A2,
// no 0x0C7, no 0x4DD. 0x39B runs class 0x01 phase 0x10 for three seconds, then
// class 0x03 phase 0x10 for one, then class 0x03 phase 0x14, and the car is off
// ~90 ms later (captured 2026-11-04 while a real stop went through).
static void suite_stop(void) {
    const size_t before = sent_count;
    CHECK(request_command(1) == ESP_OK);
    twai_message_t hu_keepalive = {0};
    hu_keepalive.identifier = 0x4F1U;
    hu_keepalive.data_length_code = 8U;
    hu_keepalive.data[1] = 0xC0U;
    CHECK(climate_fwd_hook(&hu_keepalive, CAN_BUS_1) == FWD_PASSTHROUGH);
    CHECK(hu_keepalive.data[1] == 0xC0U);
    twai_message_t hu_request = {0};
    hu_request.identifier = 0x4A2U;
    hu_request.data_length_code = 8U;
    CHECK(climate_fwd_hook(&hu_request, CAN_BUS_1) == FWD_BLOCK);
    for (size_t tick = 0; tick < CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }

    size_t a2 = 0, c7 = 0, state = 0, tmu_count = 0;
    size_t preamble = 0, climate = 0, applied = 0, idle = 0, wake = 0;
    uint8_t counter = 0U;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U) {
            a2++;
        } else if (sent[i].id == 0x0C7U) {
            c7++;
        } else if (sent[i].id == 0x4DDU) {
            state++;
        } else if (sent[i].id == 0x4F1U) {
            wake++;
        } else if (sent[i].id == 0x39BU) {
            CHECK_MSG(sent[i].data[3] == counter, "0x39B counter %02X at %u",
                      (unsigned)sent[i].data[3], (unsigned)i);
            CHECK(sent[i].data[0] == 0x00U);
            CHECK(sent[i].data[1] == 0x00U);
            CHECK(sent[i].data[7] == 0x00U);
            if (sent[i].data[5] == 0x01U) {
                CHECK(sent[i].data[6] == 0x10U);
                preamble++;
            } else if (sent[i].data[5] == 0x03U && sent[i].data[6] == 0x10U) {
                climate++;
            } else if (sent[i].data[5] == 0x03U && sent[i].data[6] == 0x14U) {
                applied++;
            } else {
                CHECK(sent[i].data[5] == 0x00U && sent[i].data[6] == 0x00U);
                idle++;
            }
            counter = (uint8_t)((counter + 4U) & 0x3FU);
            tmu_count++;
        }
    }
    CHECK(a2 == 0U);
    CHECK(c7 == 0U);
    CHECK(state == 0U);
    CHECK(preamble == 15U);
    CHECK(climate == 5U);
    CHECK(applied == 3U);
    CHECK(idle == 17U);
    CHECK(tmu_count == 40U);
    CHECK(wake == 0U);
    // 40 telegrams and nothing else
    CHECK(sent_count - before == 40U);
    CHECK(!climate_is_active());
}

// A stop requested while the start is still announcing takes over at once:
// the partial start burst ends and a fresh stop sequence runs from tick zero.
static void suite_stop_preempts_start(void) {
    CHECK(request_command(0) == ESP_OK);
    for (int tick = 0; tick < 10; tick++) {
        climate_tick();
    }
    CHECK(climate_is_active());
    CHECK(request_command(0) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(1) == ESP_OK);
    const size_t before = sent_count;
    for (size_t tick = 0; tick < CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }

    size_t a2 = 0, c7 = 0, state = 0, wake = 0, tmu_count = 0;
    size_t preamble = 0, climate = 0, applied = 0, idle = 0;
    uint8_t counter = 0U;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U) {
            a2++;
        } else if (sent[i].id == 0x0C7U) {
            c7++;
        } else if (sent[i].id == 0x4DDU) {
            state++;
        } else if (sent[i].id == 0x4F1U) {
            wake++;
        } else if (sent[i].id == 0x39BU) {
            CHECK(sent[i].data[3] == counter);
            CHECK(sent[i].data[0] == 0x00U);
            CHECK(sent[i].data[1] == 0x00U);
            CHECK(sent[i].data[7] == 0x00U);
            if (sent[i].data[5] == 0x01U) {
                preamble++;
            } else if (sent[i].data[5] == 0x03U && sent[i].data[6] == 0x10U) {
                climate++;
            } else if (sent[i].data[5] == 0x03U && sent[i].data[6] == 0x14U) {
                applied++;
            } else {
                CHECK(sent[i].data[5] == 0x00U && sent[i].data[6] == 0x00U);
                idle++;
            }
            counter = (uint8_t)((counter + 4U) & 0x3FU);
            tmu_count++;
        }
    }
    CHECK(a2 == 0U);
    CHECK(c7 == 0U);
    CHECK(state == 0U);
    CHECK(wake == 0U);
    CHECK(preamble == 15U);
    CHECK(climate == 5U);
    CHECK(applied == 3U);
    CHECK(idle == 17U);
    CHECK(tmu_count == 40U);
    CHECK(sent_count - before == 40U);
    CHECK(!climate_is_active());
}

// A charge start holds the telematics session open indefinitely. Its base,
// F1, 1 Hz 0x4F1 D0 and 0x4DD schedule mirrors the Bluelink capture; the head
// unit's own 0x4F1 is rewritten to D0 by the forwarding hook. A charge stop
// preempts it and closes the session with the class-0x43 and class-3 tail.
static void suite_charge(void) {
    const size_t charge_stop_ticks = 108U; // 4.3 s at 40 ms
    static const uint8_t base_counters[] = {0x00U, 0x04U, 0x08U, 0x0CU, 0x10U};
    static const uint8_t start_counters[] = {
        0x54U, 0x58U, 0x5CU, 0x60U, 0x64U, 0x68U, 0x6CU, 0x70U,
        0x74U, 0x78U, 0x7CU, 0x40U, 0x44U, 0x48U, 0x4CU,
    };
    static const uint8_t stop_counters[] = {
        0x14U, 0x18U, 0x1CU, 0x20U, 0x24U,
        0x28U, 0x2CU, 0x30U, 0x34U, 0x38U,
    };
    static const uint8_t stop_class3_counters[] = {
        0x00U, 0x04U, 0x08U, 0x0CU, 0x10U,
        0x3CU, 0x00U, 0x04U, 0x08U, 0x0CU,
    };

    run_current_sequence();
    sent_count = 0;
    CHECK(request_command(4) == ESP_OK);
    CHECK(climate_is_active());
    CHECK(climate_charge_active());
    CHECK(request_command(4) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(0) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(2) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(5) == ESP_OK);
    CHECK(climate_is_active());
    CHECK(!climate_charge_active());
    sent_count = 0;
    for (size_t tick = 0; tick < charge_stop_ticks; tick++) {
        climate_tick();
    }
    CHECK(!climate_is_active());

    // No completion after 320 ticks: charge start stays open until stopped.
    sent_count = 0;
    CHECK(request_command(4) == ESP_OK);
    size_t d0 = 0, base = 0, f1 = 0, state = 0;
    uint8_t base_index = 0, f1_index = 0;
    for (size_t tick = 0; tick < 60; tick++) {
        size_t previous = sent_count;
        climate_tick();
        for (size_t k = previous; k < sent_count; k++) {
            if (sent[k].id == 0x4F1U && sent[k].data[1] == 0xD0U) {
                d0++;
            } else if (sent[k].id == 0x4DDU) {
                state++;
            } else if (sent[k].id == 0x39BU && sent[k].data[4] == 0xF1U) {
                CHECK(sent[k].data[3] == start_counters[f1_index]);
                f1_index = (uint8_t)((f1_index + 1U)
                                     % (sizeof(start_counters)
                                        / sizeof(start_counters[0])));
                f1++;
            } else if (sent[k].id == 0x39BU && sent[k].data[4] == 0x00U
                    && sent[k].data[5] == 0x03U) {
                CHECK(base_index < sizeof(base_counters));
                CHECK(sent[k].data[3] == base_counters[base_index]);
                base_index++;
                base++;
            }
        }
    }
    CHECK(d0 == 5U);
    CHECK(base == 5U);
    CHECK(f1 == 7U);
    CHECK(state == 7U);
    CHECK(climate_is_active());
    CHECK(climate_charge_active());
    char status[96];
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strstr(status, "charge start") != NULL);
    CHECK(strstr(status, "(open)") != NULL);

    // Charge stop preempts the open start and closes in 108 ticks.
    CHECK(request_command(5) == ESP_OK);
    CHECK(climate_is_active());
    CHECK(!climate_charge_active());
    sent_count = 0;
    size_t stop_d0 = 0, stop_base = 0, stop_f1 = 0, stop_state = 0;
    size_t stop_class = 0, stop_tail = 0, stop_idle = 0;
    uint8_t stop_class_index = 0, stop_tail_index = 0;
    for (size_t tick = 0; tick < charge_stop_ticks; tick++) {
        size_t previous = sent_count;
        climate_tick();
        for (size_t k = previous; k < sent_count; k++) {
            if (sent[k].id == 0x4F1U && sent[k].data[1] == 0xD0U) {
                stop_d0++;
            } else if (sent[k].id == 0x4F1U && sent[k].data[1] == 0xC0U) {
                stop_idle++;
            } else if (sent[k].id == 0x4DDU) {
                stop_state++;
            } else if (sent[k].id == 0x39BU && sent[k].data[5] == 0x43U) {
                CHECK(stop_class_index < sizeof(stop_counters));
                CHECK(sent[k].data[3] == stop_counters[stop_class_index]);
                stop_class_index++;
                stop_class++;
            } else if (sent[k].id == 0x39BU && sent[k].data[4] == 0x00U
                    && sent[k].data[5] == 0x03U) {
                CHECK(stop_tail_index < sizeof(stop_class3_counters));
                CHECK(sent[k].data[3]
                      == stop_class3_counters[stop_tail_index]);
                stop_tail_index++;
                if (stop_tail_index <= sizeof(base_counters)) {
                    stop_base++;
                } else {
                    stop_tail++;
                }
            }
        }
    }
    CHECK(stop_d0 == 5U);
    CHECK(stop_base == 5U);
    CHECK(stop_f1 == 0U);
    CHECK(stop_state == 16U);
    CHECK(stop_class == 10U);
    CHECK(stop_tail == 5U);
    CHECK(stop_idle == 3U);
    CHECK(!climate_is_active());
    CHECK(!climate_charge_active());
}

// Lock and unlock replay the full 0x4A2 state progression, then open the
// six-second remote window seen in the car captures: 0x4F1 00 D0 and class-1
// 0x39B for five seconds, with the 0x0C7 opcode pair 1.15 s into the window.
// Lock and unlock differ only in the apply states (40/C0/00/C0 vs D0/F0/C0/F0).
static void suite_lock_unlock(void) {
    size_t before = sent_count;
    CHECK(request_command(2) == ESP_OK);
    char status[128];
    climate_tick();
    climate_get_status(status, sizeof(status));
    CHECK(strstr(status, "/12.1 s") != NULL);
    for (size_t tick = 1; tick < CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }
    CHECK(sent_count - before == 129U);

    size_t request = 0, apply_c0 = 0, apply_40 = 0, apply_zero = 0;
    size_t tmu = 0, wrong_class = 0, wake_d0 = 0, idle_c0 = 0;
    size_t opcode = 0, trailer = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U) {
            if (payload_is(i, 0x4A2U, lock_request_payload)) {
                request++;
            } else if (payload_is(i, 0x4A2U, lock_apply_c0_payload)) {
                apply_c0++;
            } else if (payload_is(i, 0x4A2U, lock_apply_payload)) {
                apply_40++;
            } else if (payload_is(i, 0x4A2U, lock_apply_zero_payload)) {
                apply_zero++;
            }
        } else if (sent[i].id == 0x39BU) {
            tmu++;
            if (sent[i].data[0] != 0x00U || sent[i].data[1] != 0x00U
                    || sent[i].data[5] != 0x01U
                    || sent[i].data[6] != 0x10U) {
                wrong_class++;
            }
        } else if (sent[i].id == 0x4F1U) {
            if (sent[i].data[1] == 0xD0U) {
                wake_d0++;
            } else if (sent[i].data[1] == 0xC0U) {
                idle_c0++;
            }
        } else if (sent[i].id == 0x0C7U) {
            if (sent[i].data[3] == 0x01U) {
                opcode++;
            } else if (sent[i].data[3] == 0x00U) {
                trailer++;
            }
        }
    }
    CHECK(request == 3U);
    CHECK(apply_c0 == 9U);
    CHECK(apply_40 == 3U);
    CHECK(apply_zero == 3U);
    CHECK(tmu == 25U);
    CHECK(wrong_class == 0U);
    CHECK(wake_d0 == 8U);
    CHECK(idle_c0 == 11U);
    CHECK(opcode == 3U);
    CHECK(trailer == 3U);

    before = sent_count;
    CHECK(request_command(3) == ESP_OK);
    climate_tick();
    climate_get_status(status, sizeof(status));
    CHECK(strstr(status, "/12.1 s") != NULL);
    for (size_t tick = 1; tick < CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }
    CHECK(sent_count - before == 129U);
    size_t unlock_request = 0, unlock_apply = 0, unlock_f0 = 0;
    size_t unlock_c0 = 0, lock_nibble = 0, unlock_tmu = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x39BU) {
            unlock_tmu++;
        }
        if (sent[i].id != 0x4A2U) {
            continue;
        }
        if (payload_is(i, 0x4A2U, lock_request_payload)) {
            unlock_request++;
        } else if (payload_is(i, 0x4A2U, unlock_apply_payload)) {
            unlock_apply++;
        } else if (payload_is(i, 0x4A2U, unlock_apply_f0_payload)) {
            unlock_f0++;
        } else if (payload_is(i, 0x4A2U, lock_apply_c0_payload)) {
            unlock_c0++;
        } else if (payload_is(i, 0x4A2U, lock_apply_payload)) {
            lock_nibble++;
        }
    }
    CHECK(unlock_request == 3U);
    CHECK(unlock_apply == 3U);
    CHECK(unlock_f0 == 6U);
    CHECK(unlock_c0 == 6U);
    CHECK(lock_nibble == 0U);
    CHECK(unlock_tmu == 25U);
    CHECK(!climate_is_active());
}

// The option checkboxes select the 0x4A2 command mask in the one start burst:
// each of the three captures shows the same envelope with a different mask, so
// a single option has to reproduce them byte for byte. Each mask is a whole
// byte, so combinations are refused rather than OR-ed into the wrong command.
static void suite_options(void) {
    static const struct {
        uint8_t options;
        uint8_t request[8];
        uint8_t apply[8];
    } cases[] = {
        {CLIMATE_OPTION_FRONT_DEFROST,
         {0x00U, 0x00U, 0x0FU, 0xC3U, 0x00U, 0x00U, 0xF0U, 0x00U},
         {0x00U, 0x00U, 0xFFU, 0xC3U, 0xFFU, 0xFFU, 0xF0U, 0x00U}},
        {CLIMATE_OPTION_REAR_DEFROST,
         {0x00U, 0x00U, 0x7FU, 0xC3U, 0x00U, 0x00U, 0xF0U, 0x00U},
         {0x00U, 0x00U, 0xFFU, 0xC3U, 0xFFU, 0xFFU, 0xF0U, 0x00U}},
        {CLIMATE_OPTION_STEERING_HEAT,
         {0x00U, 0x00U, 0xDFU, 0xC3U, 0x00U, 0x00U, 0xF0U, 0x00U},
         {0x00U, 0x00U, 0xFFU, 0xC3U, 0xFFU, 0xFFU, 0xF0U, 0x00U}},
    };
    run_current_sequence();
    CHECK(climate_request_start_temp(0, 220, 3U, 0U, 0U, 0U, 0U, 0U)
          == ESP_ERR_INVALID_ARG);
    CHECK(climate_request_start_temp(0, 220, 6U, 0U, 0U, 0U, 0U, 0U)
          == ESP_ERR_INVALID_ARG);
    CHECK(climate_request_start_temp(0, 220, 8U, 0U, 0U, 0U, 0U, 0U)
          == ESP_ERR_INVALID_ARG);
    CHECK(!climate_is_active());
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        run_current_sequence();
        const size_t before = sent_count;
        CHECK(climate_request_start_temp(0, 220, cases[c].options, 0U, 0U, 0U, 0U, 0U)
              == ESP_OK);
        for (size_t tick = 0; tick < 130U; tick++) {
            climate_tick();
        }
        size_t requests = 0, applies = 0;
        for (size_t i = before; i < sent_count; i++) {
            if (payload_is(i, 0x4A2U, cases[c].request)) {
                requests++;
            }
            if (payload_is(i, 0x4A2U, cases[c].apply)) {
                applies++;
            }
        }
        CHECK(requests == 3U);
        CHECK(applies == 3U);
    }
}

// A seat selection adds the touchscreen's 0x4A2 F3 03 frames after the
// climate apply burst: three request frames, then three all-FF apply frames.
static void suite_seat_heat(void) {
    static const uint8_t seat_request[8] = {0x00U, 0x00U, 0xF3U, 0x03U,
                                            0x78U, 0x00U, 0x00U, 0x00U};
    static const uint8_t seat_apply[8] = {0x00U, 0x00U, 0xF3U, 0x03U,
                                          0xFFU, 0x00U, 0x00U, 0x00U};
    static const uint8_t driver_low_request[8] = {0x00U, 0x00U, 0xF3U, 0x03U,
                                                  0x6FU, 0x00U, 0x00U, 0x00U};

    run_current_sequence();
    CHECK(climate_request_start_temp(0, 220, 0U, 3U, 0U, 0U, 0U, 0U) == ESP_ERR_INVALID_ARG);
    CHECK(climate_request_start_temp(0, 220, 0U, 0U, 0U, 7U, 0U, 0U) == ESP_ERR_INVALID_ARG);
    CHECK(climate_request_start_temp(1, 220, 0U, 6U, 0U, 0U, 0U, 0U) == ESP_ERR_INVALID_ARG);
    CHECK(!climate_is_active());

    run_current_sequence();
    size_t before = sent_count;
    CHECK(climate_request_start_temp(0, 220, 0U, 0U, 0U, 0U, 0U, 0U) == ESP_OK);
    for (size_t tick = 0; tick < 130U; tick++) {
        climate_tick();
    }
    for (size_t i = before; i < sent_count; i++) {
        if (payload_is(i, 0x4A2U, seat_request)
                || payload_is(i, 0x4A2U, seat_apply)) {
            CHECK(false);
        }
    }

    run_current_sequence();
    before = sent_count;
    CHECK(climate_request_start_temp(0, 220, 0U, 7U, 8U, 0U, 0U, 0U) == ESP_OK);
    for (size_t tick = 0; tick < 130U; tick++) {
        climate_tick();
    }
    size_t requests = 0, applies = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (payload_is(i, 0x4A2U, seat_request)) {
            requests++;
        }
        if (payload_is(i, 0x4A2U, seat_apply)) {
            applies++;
        }
    }
    CHECK(requests == 3U);
    CHECK(applies == 3U);

    run_current_sequence();
    before = sent_count;
    CHECK(climate_request_start_temp(0, 220, 0U, 6U, 0U, 0U, 0U, 0U) == ESP_OK);
    for (size_t tick = 0; tick < 130U; tick++) {
        climate_tick();
    }
    size_t driver_only = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (payload_is(i, 0x4A2U, driver_low_request)) {
            driver_only++;
        }
    }
    CHECK(driver_only == 3U);

    // Rear-left high uses the D6 high nibble, as captured on the car, and
    // leaves D5 zero because no front seat was requested.
    static const uint8_t rear_left_high_request[8] = {0x00U, 0x00U, 0xF3U, 0x03U,
                                                      0x00U, 0x8FU, 0x00U, 0x00U};
    static const uint8_t rear_left_high_apply[8] = {0x00U, 0x00U, 0xF3U, 0x03U,
                                                    0x00U, 0xFFU, 0x00U, 0x00U};
    run_current_sequence();
    before = sent_count;
    CHECK(climate_request_start_temp(0, 220, 0U, 0U, 0U, 8U, 0U, 0U) == ESP_OK);
    for (size_t tick = 0; tick < 130U; tick++) {
        climate_tick();
    }
    size_t rear_requests = 0, rear_applies = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (payload_is(i, 0x4A2U, rear_left_high_request)) {
            rear_requests++;
        }
        if (payload_is(i, 0x4A2U, rear_left_high_apply)) {
            rear_applies++;
        }
    }
    CHECK(rear_requests == 3U);
    CHECK(rear_applies == 3U);
}

// The car takes the cabin temperature from 0x39B byte 1, raw = 2T - 28, so a
// request for 22.5 C has to come out as 0x11 on every running heartbeat. The
// announce that opens a sleeping car's session carries no setpoint, as the
// telematics unit's does not.
static void suite_setpoint(void) {
    run_current_sequence();
    size_t before = sent_count;
    CHECK(climate_request_start_temp(0, 225, 0U, 0U, 0U, 0U, 0U, 0U) == ESP_OK);
    for (size_t tick = 0; tick < 130U; tick++) {
        climate_tick();
    }

    size_t announced = 0, class3_setpoint = 0, running = 0;
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id != 0x39BU) {
            continue;
        }
        if (sent[i].data[5] == 0x03U) {
            CHECK(sent[i].data[6] == 0x10U);
            if (sent[i].data[1] == 0x00U) {
                CHECK(sent[i].data[0] == 0x00U);
                announced++;
            } else {
                CHECK(sent[i].data[0] == 0x50U);
                CHECK(sent[i].data[1] == 0x11U);
                class3_setpoint++;
            }
        } else {
            CHECK(sent[i].data[0] == 0x50U);
            CHECK(sent[i].data[1] == 0x11U);
            running++;
        }
        CHECK(sent[i].bus == CAN_BUS_0);
    }
    CHECK(announced > 0U && class3_setpoint > 0U && running > 0U);

    // off the ends of the table: 10 C clamps to 14.0 C (raw 0), 40 C to 32 C
    run_current_sequence();
    before = sent_count;
    CHECK(climate_request_start_temp(0, 100, 0U, 0U, 0U, 0U, 0U, 0U) == ESP_OK);
    for (size_t tick = 0; tick < 130U; tick++) {
        climate_tick();
    }
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x39BU) {
            CHECK(sent[i].data[1] == 0x00U);
        }
    }
}

// A start the car contradicted is replayed once; a silent car is left alone.
// The whole schedule repeats, wake preamble and all.
static void suite_retry(void) {
    run_current_sequence();
    const size_t before = sent_count;
    CHECK(request_command(0) == ESP_OK);
    size_t requests = 0, envelopes = 0, idle = 0;
    twai_message_t frame = {0};
    frame.identifier = 0x2ADU;
    frame.data_length_code = 8U;
    for (size_t tick = 0; tick < 2U * CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
        if (tick == 120U) {
            // the car reports "climate off" while our start is running, which
            // is the answer that triggers the one retry
            frame.data[0] = 0x00U;
            frame.data[1] = 0x02U;
            climate_rx_hook(&frame, CAN_BUS_1);
        }
    }
    for (size_t i = before; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U && sent[i].data[2] == 0x0FU) {
            requests++;
        }
        if (sent[i].id == 0x4A2U && sent[i].data[2] == 0xF3U
                && sent[i].data[3] == 0x43U) {
            envelopes++;
        }
        if (sent[i].id == 0x4F1U && sent[i].data[1] == 0xC0U) {
            idle++;
        }
    }
    CHECK_MSG(requests == 6U, "requests %u", (unsigned)requests);
    CHECK_MSG(envelopes == 6U, "envelopes %u", (unsigned)envelopes);
    CHECK_MSG(idle == 16U, "idle %u", (unsigned)idle);
    CHECK(!climate_is_active());

    // a silent car is not retried: the sequence runs once
    run_current_sequence();
    const size_t silent = sent_count;
    CHECK(request_command(0) == ESP_OK);
    for (size_t tick = 0; tick < 2U * CLIMATE_TEST_TICKS; tick++) {
        climate_tick();
    }
    requests = 0;
    for (size_t i = silent; i < sent_count; i++) {
        if (sent[i].id == 0x4A2U && sent[i].data[2] == 0x0FU) {
            requests++;
        }
    }
    CHECK_MSG(requests == 3U, "silent requests %u", (unsigned)requests);
    CHECK(!climate_is_active());
}

// The Status line reports how much of the whole replay is left, including
// the wake preamble and, for a sleeping car, the F3 envelope.
static void suite_status_totals(void) {
    char status[96];
    twai_message_t frame = {0};
    frame.identifier = 0x4F1U;
    frame.data_length_code = 8U;
    memcpy(frame.data, wake_payload, 8U);

    run_current_sequence();
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
    CHECK(request_command(0) == ESP_OK);
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strstr(status, "queued start") != NULL);
    climate_tick();
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strstr(status, "/11.4 s") != NULL);
    run_current_sequence();

    // an awake start skips the envelope and its total is 3 ticks shorter
    climate_rx_hook(&frame, CAN_BUS_0);
    feed_power_status(0x038U, 0x01U, CAN_BUS_1);
    CHECK(request_command(0) == ESP_OK);
    climate_tick();
    CHECK(climate_get_status(status, sizeof(status)));
    CHECK(strstr(status, "/20.3 s") != NULL);
    CHECK(strstr(status, "(awake)") != NULL);
    run_current_sequence();

    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
}

// A failed CAN transmit aborts the replay on the next tick instead of running
// the rest of the sequence against a dead bus.
static void suite_send_failure(void) {
    run_current_sequence();
    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
    fail_send = true;
    CHECK(request_command(0) == ESP_OK);
    climate_tick();
    CHECK(climate_is_active());
    climate_tick();
    CHECK(!climate_is_active());
    fail_send = false;
}

// A command that needs a disabled CAN bus is refused before it is queued.
static void suite_bus_disabled(void) {
    run_current_sequence();
    buses_enabled = false;
    CHECK(request_command(0) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(1) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(2) == ESP_ERR_INVALID_STATE);
    CHECK(request_command(3) == ESP_ERR_INVALID_STATE);
    CHECK(!climate_is_active());
    buses_enabled = true;
}

static void feed_cabin_state(uint32_t identifier, const uint8_t *data) {
    twai_message_t frame = {0};
    frame.identifier = identifier;
    frame.data_length_code = 8U;
    memcpy(frame.data, data, 8U);
    climate_rx_hook(&frame, CAN_BUS_0);
}

static void suite_cabin_state(void) {
    const uint8_t setpoints[8] = {0x00U, 0x00U, 0x00U, 0x10U,
                                  0x10U, 0x10U, 0x10U, 0x01U};
    const uint8_t mode_on[8] = {0x00U, 0x00U, 0x00U, 0x00U,
                                0x00U, 0x05U, 0x00U, 0x00U};
    const uint8_t fan_high[8] = {0x00U, 0x53U, 0x00U, 0xD0U,
                                 0x00U, 0x00U, 0x00U, 0x00U};
    uint8_t auto_frame[8] = {0x1CU, 0x33U, 0x00U, 0x04U,
                             0x00U, 0x10U, 0x00U, 0x00U};
    climate_cabin_status_t status;

    feed_cabin_state(0x380U, setpoints);
    feed_cabin_state(0x146U, mode_on);
    feed_cabin_state(0x149U, fan_high);
    for (uint8_t auto_level = 2U; auto_level <= 4U; auto_level++) {
        auto_frame[3] = auto_level;
        feed_cabin_state(0x42AU, auto_frame);
        CHECK(climate_get_cabin_status(&status));
        CHECK(status.valid);
        CHECK(status.on);
        CHECK(status.setpoint_valid);
        CHECK(status.setpoint_tenths == 220U);
        CHECK(status.fan_valid);
        CHECK(status.fan_level == 4U);
        CHECK(status.auto_valid);
        CHECK(status.auto_on);
    }

    auto_frame[3] = 0x01U;
    feed_cabin_state(0x42AU, auto_frame);
    CHECK(climate_get_cabin_status(&status));
    CHECK(status.auto_valid);
    CHECK(!status.auto_on);

    const uint8_t off[8] = {0};
    feed_cabin_state(0x380U, off);
    feed_cabin_state(0x146U, off);
    CHECK(climate_get_cabin_status(&status));
    CHECK(!status.on);
    CHECK(!status.setpoint_valid);

    const uint8_t temps[8] = {0x1CU, 0x33U, 0x00U, 0x04U,
                              0x60U, 0x5AU, 0x55U, 0x55U};
    const uint8_t outside[8] = {0x00U, 0x00U, 0x00U, 0x00U,
                                0x00U, 0x5CU, 0x00U, 0x00U};
    feed_cabin_state(0x1B3U, temps);
    feed_cabin_state(0x148U, outside);
    CHECK(climate_get_cabin_status(&status));
    CHECK(status.cabin_temp_valid);
    CHECK(status.cabin_temp_tenths == 50);
    CHECK(status.cabin_temp2_valid);
    CHECK(status.cabin_temp2_tenths == 80);
    CHECK(status.outside_temp_valid);
    CHECK(status.outside_temp_tenths == 60);

    for (int i = 0; i < 60; i++) {
        climate_tick();
    }
    CHECK(!climate_get_cabin_status(&status));
    CHECK(!status.valid);
    CHECK(!status.fan_valid);
    CHECK(!status.auto_valid);
    CHECK(!status.cabin_temp_valid);
    CHECK(!status.outside_temp_valid);
}

int main(void) {
    suite_logging();
    suite_bus_roles();
    suite_ican_refusals();
    suite_blocking_window();
    suite_start_sleeping();
    suite_start_awake();
    suite_start_on_not_ready();
    suite_awake_gate();
    suite_stop();
    suite_stop_preempts_start();
    suite_charge();
    suite_lock_unlock();
    suite_options();
    suite_seat_heat();
    suite_setpoint();
    suite_status_totals();
    suite_send_failure();
    suite_bus_disabled();
    suite_retry();
    suite_cabin_state();

    CHECK(wrong_bus == 0);
    return test_report("test_climate");
}
