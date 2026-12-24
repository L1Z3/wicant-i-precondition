// host-side behavioral test: drives the precondition state machine with a
// fake clock and a recording can_send
//
// The firmware modules are #included (not linked) so the test can inspect
// state-machine and persistence internals directly.
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <sys/wait.h>
#include <unistd.h>
#include "test_support.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "can.h"
#include "config_server.h"
#include "track_popup.h"

// ---- stubs ----
typedef struct { can_bus_t bus; twai_message_t msg; } sent_t;
static sent_t sent[4096];
static int sent_count = 0;
bool can_is_enabled(can_bus_t bus) { (void)bus; return true; }
esp_err_t can_send(can_bus_t bus, twai_message_t *message, TickType_t ticks_to_wait) {
    (void)ticks_to_wait;
    if (sent_count < (int)(sizeof(sent) / sizeof(sent[0]))) {
        sent[sent_count].bus = bus;
        sent[sent_count].msg = *message;
    }
    sent_count++;
    return 0;
}

typedef struct { unsigned char data[64]; int has; UBaseType_t size; } fake_queue_t;
QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item_size) {
    (void)len;
    fake_queue_t *q = calloc(1, sizeof(*q));
    q->size = item_size;
    return q;
}
BaseType_t xQueueOverwrite(QueueHandle_t qh, const void *item) {
    fake_queue_t *q = qh;
    memcpy(q->data, item, q->size);
    q->has = 1;
    return 1;
}
BaseType_t xQueuePeek(QueueHandle_t qh, void *item, TickType_t w) {
    (void)w;
    fake_queue_t *q = qh;
    if (!q->has) return 0;
    memcpy(item, q->data, q->size);
    return 1;
}
BaseType_t xQueueReceive(QueueHandle_t qh, void *item, TickType_t w) {
    (void)w;
    fake_queue_t *q = qh;
    if (!q->has) return 0;
    memcpy(item, q->data, q->size);
    q->has = 0;
    return 1;
}

static bool cfg_fahrenheit = false;
bool config_server_temperature_fahrenheit(void) { return cfg_fahrenheit; }

static int8_t cfg_button = SW_STAR;
static int8_t cfg_mode = ONCE;
static int8_t cfg_press = PRESS_SHORT;
int8_t config_server_precon_button(void) { return cfg_button; }
int8_t config_server_precon_mode(void) { return cfg_mode; }
int8_t config_server_precon_press(void) { return cfg_press; }
int8_t config_server_get_fwd_mode(void) { return FWD_MODE_MITM; }
// climate.c asks for the bus roles even when the suite never arms it; the
// rig's defaults keep the calls harmless.
uint8_t config_server_get_ican_bus(void) { return 0; }
uint8_t config_server_get_mcan_bus(void) { return 1; }

// Track popup behavior has its own suite. These stubs keep this test focused
// on precondition behavior while still exercising the global-hook delegation.
static int popup_show_count = 0;
static char popup_text[128];
void track_popup_init(void) {}
static uint8_t popup_fallback_media_type;
bool track_popup_set_fallback_media_type(uint8_t media_type) {
    popup_fallback_media_type = media_type;
    return true;
}
void track_popup_tick(void) {}
void track_popup_rx(const twai_message_t *msg, can_bus_t rx_bus) {
    (void)msg;
    (void)rx_bus;
}
fwd_result_t track_popup_fwd(twai_message_t *msg, can_bus_t fwd_bus) {
    (void)msg;
    (void)fwd_bus;
    return FWD_PASSTHROUGH;
}
bool track_popup_show(const char *utf8_text) {
    popup_show_count++;
    snprintf(popup_text, sizeof(popup_text), "%s", utf8_text);
    return true;
}
static bool track_popup_show_prefixed(const char *prefix,
                                      const char *utf8_text) {
    char message[sizeof(popup_text)];
    snprintf(message, sizeof(message), "%s%s", prefix, utf8_text);
    return track_popup_show(message);
}
bool track_popup_show_info(const char *utf8_text) {
    return track_popup_show_prefixed("ⓘ ", utf8_text);
}
bool track_popup_show_warning(const char *utf8_text) {
    return track_popup_show_prefixed("⚠ ", utf8_text);
}
bool track_popup_show_error(const char *utf8_text) {
    return track_popup_show_prefixed("‼ ", utf8_text);
}

#include "persistent_settings.c"
#include "precondition.c"

// ---- harness ----
static void expect_state(const char *name) {
    CHECK_MSG(strcmp(precon_sm.current->name, name) == 0,
              "expected state %s, got %s", name, precon_sm.current->name);
}

static void rx_frame_len(uint32_t id, const uint8_t *d, uint8_t len, can_bus_t bus) {
    twai_message_t f = {0};
    f.identifier = id;
    f.data_length_code = len;
    memcpy(f.data, d, 8);
    precondition_can_rx_hook(&f, bus);
}

static void rx_frame(uint32_t id, const uint8_t d[8], can_bus_t bus) {
    rx_frame_len(id, d, 8, bus);
}

static void press(void)   { uint8_t d[8] = {0}; d[5] = 0x10; rx_frame(0x448, d, CAN_BUS_0); }
static void release(void) { uint8_t d[8] = {0}; rx_frame(0x448, d, CAN_BUS_0); }
static void toggle(void)  { press(); fake_now += 100000; release(); }
static void car_status(uint8_t b, can_bus_t bus) { uint8_t d[8] = {0}; d[1] = b; rx_frame(0x2AD, d, bus); }
// Ioniq 6 carries the same status payload on the 29-bit 0x0A82AA03 (the CCU-hub
// remap of the 11-bit 0x2AD).
static void ioniq6_status(uint8_t b, can_bus_t bus) { uint8_t d[8] = {0}; d[1] = b; rx_frame(0x0A82AA03, d, bus); }
static void car_power(bool ready) { uint8_t d[8] = {0}; d[0] = ready ? 0x04 : 0x00; rx_frame(0x038, d, CAN_BUS_0); }
// Ioniq 6 carries the power status on the 29-bit 0x00C03503 (the CCU-hub remap
// of the 11-bit 0x038). Byte 0's low nibble reads 0x04 in READY and 0x01 awake
// but off; byte 1 (0x8D / 0xAB) is carried through to prove the decode does not
// depend on it, so this takes both raw bytes rather than a bool.
static void ioniq6_power(uint8_t byte0, uint8_t byte1, can_bus_t bus) {
    uint8_t d[8] = {0};
    d[0] = byte0;
    d[1] = byte1;
    rx_frame(0x00C03503, d, bus);
}
// Ioniq 5/EV6 broadcast battery temperature on 0x152 and SoC on 0x2FC; Ioniq 6
// uses 29-bit extended IDs for the same payloads, and the firmware's
// IS_BATTERY_TEMPERATURE_FRAME / IS_BATTERY_SOC_FRAME accept either ID. The
// *_frame helpers take the identifier so a suite can drive both (see the
// "Ioniq 6 battery frames" suite); the two below pin the Ioniq 5/EV6 IDs.
static void battery_temperature_frame(uint32_t frame_id, int8_t min_c, int8_t max_c, can_bus_t bus) {
    uint8_t d[8] = {(uint8_t)min_c, (uint8_t)max_c};
    rx_frame(frame_id, d, bus);
}
static void battery_temperature(int8_t min_c, int8_t max_c) {
    battery_temperature_frame(0x152, min_c, max_c, CAN_BUS_0);
}
static void battery_soc_frame(uint32_t frame_id, uint8_t raw, can_bus_t bus) {
    uint8_t d[8] = {[7] = raw};
    rx_frame(frame_id, d, bus);
}
// AC charging power is 0x3B7 byte 3 (0.1 kW per count) on the Ioniq 5, plus its
// Ioniq 6 CCU-hub remap 0x0EC3B502.
static void ac_charging_power_frame(uint32_t frame_id, uint8_t deci_kw, can_bus_t bus) {
    uint8_t d[8] = {[3] = deci_kw};
    rx_frame(frame_id, d, bus);
}
// DC charging power is 0x30E byte 6 (1 kW per count), plus its Ioniq 6 CCU-hub
// remap 0x0C030A04.
static void dc_charging_power_frame(uint32_t frame_id, uint8_t kw, can_bus_t bus) {
    uint8_t d[8] = {[6] = kw};
    rx_frame(frame_id, d, bus);
}
static void battery_soc(uint8_t raw) {
    battery_soc_frame(0x2FC, raw, CAN_BUS_0);
}
// the car's latched battery conditioning mode, as its 200 ms 0x25D broadcast
// reports it (0x80 = enabled, 0x40 = disabled)
static void conditioning_mode_d6(uint8_t d6, can_bus_t bus) {
    uint8_t d[8] = {[5] = d6};
    rx_frame(0x25D, d, bus);
}
static void conditioning_mode(uint8_t d6) { conditioning_mode_d6(d6, CAN_BUS_0); }

// Model the two firmware workers in deterministic order: the timing task runs
// the state machine, then the lower-priority persistence task gets CPU time.
static void tick1(void) {
    fake_now += 40000;
    precondition_tick();
    if (cfg_mode == PERSISTENT) {
        (void)flush_pending_settings();
    }
}
static void advance_us(int64_t us) {
    int64_t end = fake_now + us;
    while (fake_now < end) tick1();
}

static void advance_until_state(const char *name, int64_t max_us) {
    int64_t end = fake_now + max_us;
    while (fake_now < end && strcmp(precon_sm.current->name, name) != 0) tick1();
    expect_state(name);
}

static fwd_result_t fwd(uint32_t id, can_bus_t bus, twai_message_t *out) {
    twai_message_t f = {0};
    f.identifier = id;
    f.data_length_code = 8;
    fwd_result_t r = precondition_fwd_hook(&f, bus);
    if (out) *out = f;
    return r;
}

static void check_start_burst_msgs(int base) {
    bool recorded = base >= 0
                    && base + 6 <= sent_count
                    && base + 6 <= (int)(sizeof(sent) / sizeof(sent[0]));
    CHECK(recorded);
    if (!recorded) {
        return;
    }
    for (int i = 0; i < 6; i++) {
        uint8_t expected[8] = {0};
        if (i < 3) {
            expected[3] = 0x40;
            expected[4] = 0x03;
        } else {
            expected[3] = 0xE0;
            expected[4] = 0x07;
        }
        CHECK(sent[base + i].bus == CAR_BUS);
        CHECK(sent[base + i].msg.identifier == 0x0C7);
        CHECK(sent[base + i].msg.data_length_code == 8);
        CHECK(memcmp(sent[base + i].msg.data, expected, sizeof(expected)) == 0);
    }
}

static void check_conditioning_mode_burst_msgs(int base) {
    bool recorded = base >= 0
                    && base + (int)CONDITIONING_MODE_TICKS <= sent_count
                    && base + (int)CONDITIONING_MODE_TICKS <= (int)(sizeof(sent) / sizeof(sent[0]));
    CHECK(recorded);
    if (!recorded) {
        return;
    }
    for (int i = 0; i < (int)CONDITIONING_MODE_TICKS; i++) {
        uint8_t expected[8] = {0};
        expected[3] = (i < (int)CONDITIONING_MODE_PHASE1_TICKS) ? 0xF0 : 0xE0;
        expected[4] = 0x07;
        CHECK(sent[base + i].bus == CAR_BUS);
        CHECK(sent[base + i].msg.identifier == 0x0C7);
        CHECK(sent[base + i].msg.data_length_code == 8);
        CHECK(memcmp(sent[base + i].msg.data, expected, sizeof(expected)) == 0);
    }
}

static void check_stop_burst_msgs(int base) {
    bool recorded = base >= 0
                    && base + 6 <= sent_count
                    && base + 6 <= (int)(sizeof(sent) / sizeof(sent[0]));
    CHECK(recorded);
    if (!recorded) {
        return;
    }
    for (int i = 0; i < 6; i++) {
        uint8_t expected[8] = {0};
        if (i >= 3) {
            expected[3] = 0xE0;
            expected[4] = 0x07;
        }
        CHECK(sent[base + i].bus == CAR_BUS);
        CHECK(sent[base + i].msg.identifier == 0x0C7);
        CHECK(sent[base + i].msg.data_length_code == 8);
        CHECK(memcmp(sent[base + i].msg.data, expected, sizeof(expected)) == 0);
    }
}

// snapshot the web UI display state: push_precondition_state() derives it from
// the machine's current leaf, so call it directly (the test includes the
// source) rather than waiting for a tick, then read the queue like the UI does
static precondition_state_t precondition_display(void) {
    precondition_state_t s;
    push_precondition_state();
    if (!precondition_get_state(&s)) {
        s = (precondition_state_t){0};
    }
    return s;
}

static void run_short_press(void) {
    precondition_init();
    expect_state("idle");
    CHECK(!precondition_display().starting);
    CHECK(!precondition_display().active);

    // --- platform without status frames: no retries, fake-active at 70s ---
    sent_count = 0;
    toggle();
    expect_state("start-burst");
    CHECK(popup_show_count == 1);
    CHECK(strcmp(popup_text, "ⓘ Once: starting") == 0);
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_start_burst_msgs(0);
    expect_state("wait-starting");
    // display: BLUE_4 flag, no retry digit (unknown platform)
    twai_message_t m;
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK((m.data[6] & 0x0F) == 0x4);         // FLAG_BLUE_4
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_BLOCK);
    CHECK(fwd(0x4ED, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK(m.data[5] == 0x10 && m.data[6] == 0xA0 && m.data[7] == 0x00);
    CHECK(fwd(0x0C7, CAN_BUS_1, NULL) == FWD_PASSTHROUGH);  // head unit bus untouched
    CHECK(fwd(0x4E8, CAN_BUS_1, NULL) == FWD_PASSTHROUGH);
    CHECK(fwd(0x4CC, CAN_BUS_1, NULL) == FWD_PASSTHROUGH);
    sent_count = 0;
    advance_us(71000000);
    expect_state("active");
    CHECK(sent_count == 0);                    // no retries without status frames
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);  // display off in active
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_BLOCK);        // still blocking
    // stop without status frames: burst then straight to idle, no display
    fake_now += 2000000;
    toggle();
    expect_state("stop-burst");
    CHECK(popup_show_count == 2);
    CHECK(strcmp(popup_text, "ⓘ Once: stopping") == 0);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    sent_count = 0;
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_stop_burst_msgs(0);
    expect_state("idle");
    CHECK(!precondition_display().active);
    CHECK(!precondition_display().starting);

    // --- happy path with status frames ---
    toggle();
    expect_state("start-burst");
    car_status(0x01, CAN_BUS_1);               // head unit bus: must be ignored
    CHECK(platform.precon_status == PRECON_STATUS_UNKNOWN);
    car_status(0x00, CAN_BUS_0);               // unrecognized status remains unknown
    CHECK(platform.precon_status == PRECON_STATUS_UNKNOWN);
    car_status(0x01, CAN_BUS_0);               // idle is now the latest car status
    CHECK(platform.precon_status == PRECON_STATUS_IDLE);
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-starting");
    CHECK(precondition_display().starting);
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK((m.data[6] & 0x0F) == 0x1);          // FLAG_BLUE_1 before starting confirm
    car_status(0x45, CAN_BUS_0);               // EV6-style "starting"
    expect_state("wait-started");
    CHECK(precondition_display().starting);
    CHECK(!precondition_display().active);
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK((m.data[6] & 0x0F) == 0x0);          // FLAG_DESTINATION after starting confirm
    car_status(0x55, CAN_BUS_0);               // EV6-style "started"
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    // A later "starting" report does not reopen startup or its retry timer.
    int sent_before_starting = sent_count;
    int popups_before_starting = popup_show_count;
    car_status(0x05, CAN_BUS_0);
    expect_state("active");
    CHECK(!precondition_display().starting);
    CHECK(precondition_display().active);
    advance_us(PRECONDITION_STARTED_TIMEOUT_US + 80000);
    expect_state("active");
    CHECK(sent_count == sent_before_starting);
    CHECK(popup_show_count == popups_before_starting);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    // "complete" in ONCE mode -> real stop
    car_status(0x01, CAN_BUS_0);
    expect_state("stop-burst");
    CHECK(strcmp(popup_text, "⚠ Once: stopping (unknown reason)") == 0);
    CHECK(!precondition_display().active);
    CHECK(!precondition_display().starting);
    car_status(0x01, CAN_BUS_0);               // stop confirm ignored during burst
    expect_state("stop-burst");
    CHECK(fwd(0x4E8, CAN_BUS_1, NULL) == FWD_PASSTHROUGH);
    CHECK(fwd(0x4CC, CAN_BUS_1, NULL) == FWD_PASSTHROUGH);
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);  // stop retry display (retries=0)
    CHECK((m.data[0] & 0x0F) == 0x3);          // DIST_UNIT_FT on first stop attempt
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");
    CHECK(!precondition_display().active);
    CHECK(!precondition_display().starting);

    // --- debounce ---
    toggle();
    expect_state("start-burst");
    toggle();                                   // within 1s: debounced away
    CHECK(sm_in(&precon_sm, &S_REQUESTED));
    advance_us(1200000);
    expect_state("wait-starting");
    CHECK(precondition_display().starting);
    toggle();                                   // past debounce: stop
    expect_state("stop-burst");
    CHECK(!precondition_display().starting);
    toggle();                                   // toggle during stopping restarts
    expect_state("start-burst");
    advance_us(1200000);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");

    // --- start retries, then report failure and send a retryless cleanup stop ---
    toggle();
    sent_count = 0;
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-starting");
    CHECK(requested.retries == 0);
    CHECK(precondition_display().starting);
    for (int r = 1; r <= 4; r++) {
        advance_until_state("start-burst", 11000000);   // >10s: retry
        CHECK(requested.retries == r);
        for (int i = 0; i < 6; i++) tick1();
        expect_state("wait-starting");
        CHECK(precondition_display().starting);
    }
    CHECK(sent_count == 5 * 6);
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK((m.data[0] >> 4) == 4);               // retry count in tenths digit
    // retries exhausted: report the error and give up with one cleanup burst
    int base = sent_count;
    int popup_count_before_give_up = popup_show_count;
    advance_until_state("stop-burst", 11000000);
    CHECK(stopping.reason == STOP_REASON_RETRIES_EXHAUSTED);
    CHECK(stopping.retries == 4);
    CHECK(popup_show_count == popup_count_before_give_up + 1);
    CHECK(strcmp(popup_text, "‼ Once: start failed (out of retries)") == 0);
    CHECK(!precondition_display().starting);
    CHECK(!precondition_display().active);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);  // no stop countdown
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-stopped");
    CHECK(sent_count == base + 6);
    check_stop_burst_msgs(base);
    advance_us(10100000);                       // no stop retries in the give-up case
    expect_state("idle");
    CHECK(sent_count == base + 6);
    CHECK(!precondition_display().starting);

    // --- wait-started timeout retries at 70s, confirm mid-burst ---
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    CHECK(precondition_display().starting);
    advance_us(10100000);
    expect_state("wait-started");               // 10s retry does NOT apply here
    advance_until_state("start-burst", 61000000);  // ...but 70s does
    CHECK(requested.retries == 1);
    sent_count = 0;
    for (int i = 0; i < 3; i++) tick1();        // mid-burst
    expect_state("start-burst");
    CHECK(!precondition_display().starting);  // timeout cleared the wait flag
    car_status(0x15, CAN_BUS_0);                // started confirm mid-burst
    expect_state("start-burst");                // burst still runs to completion
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);  // but display is off
    for (int i = 0; i < 3; i++) tick1();
    CHECK(sent_count == 6);                     // full burst sent despite confirm
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    // stop retries
    fake_now += 2000000;
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-stopped");
    CHECK(stopping.retries == 0);
    advance_until_state("stop-burst", 11000000);
    CHECK(stopping.retries == 1);
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");
    CHECK(!precondition_display().active);

    // --- the car turning off silently abandons an attempt (all modes) ---
    car_power(true);
    expect_state("idle");                      // ready edge does nothing in once mode
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-starting");
    CHECK(precondition_display().starting);
    sent_count = 0;
    car_power(false);
    expect_state("idle");
    CHECK(!precondition_display().starting);
    CHECK(!idle.continuous_disabled_by_car_off);
    CHECK(sent_count == 0);                    // no stop burst: nothing left to stop
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);

    // --- car off during an active stop abandons the stop ---
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-starting");
    fake_now += 2000000;
    toggle();
    expect_state("stop-burst");
    sent_count = 0;
    car_power(false);
    expect_state("idle");
    advance_us(15000000);
    CHECK(sent_count == 0);                    // no burst continuation, no retries

    // an Ioniq 5 (0x2AD, EV6 bit clear) keeps the default popup fallback
    egmp_car_model_t model;
    CHECK(egmp_get_car_model(&model) && model == EGMP_CAR_IONIQ5);
    CHECK(popup_fallback_media_type == 0U);
}

static void run_long_press(void) {
    precondition_init();
    expect_state("idle");
    // quick press+release in long mode: nothing happens
    toggle();
    advance_us(2000000);
    expect_state("idle");
    // hold crossing the threshold fires once, without release
    press();
    advance_us(500000);
    expect_state("idle");
    sent_count = 0;
    advance_us(600000);                         // crosses 1s: fires exactly once
    CHECK(sm_in(&precon_sm, &S_REQUESTED));
    CHECK(sent_count > 0);                      // burst began on the fire tick
    advance_us(2000000);                        // keep holding: no second fire
    CHECK(sm_in(&precon_sm, &S_REQUESTED));     // (a re-fire would stop it)
    release();
    CHECK(sm_in(&precon_sm, &S_REQUESTED));     // release in long mode is a no-op
}

static void run_battery_temperature_cutoff(void) {
    precondition_init();
    expect_state("idle");
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // The cutoff is inclusive. A manual attempt displays an error and takes
    // the stop path without emitting any start frames.
    battery_temperature(21, 24);
    CHECK(precon_blockers == PRECONDITION_BLOCK_BATTERY_WARM);
    sent_count = 0;
    toggle();
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_START_BLOCKED);
    CHECK(stopping.retries == PRECONDITION_MAX_RETRIES);
    CHECK(popup_show_count == 1);
    CHECK(strcmp(popup_text, cfg_fahrenheit ? "‼ Once: temp too high: 70°F ≥ 70°F" : "‼ Once: temp too high: 21°C ≥ 21°C") == 0);
    CHECK(sent_count == 0);
    for (int i = 0; i < 6; i++) tick1();
    expect_state("idle");
    CHECK(sent_count == 6);
    check_stop_burst_msgs(0);

    // A reading just below the cutoff still allows the normal start sequence.
    battery_temperature(20, 24);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);
    sent_count = 0;
    toggle();
    expect_state("start-burst");
    tick1();
    CHECK(sent_count == 1);
    CHECK(sent[0].msg.data[3] == 0x40 && sent[0].msg.data[4] == 0x03);
    CHECK(popup_show_count == 2);
    CHECK(strcmp(popup_text, cfg_fahrenheit ? "ⓘ Once: starting (68°F now)" : "ⓘ Once: starting (20°C now)") == 0);

    // A newly hot reading also aborts an in-flight manual attempt before a
    // status confirmation can move it into ACTIVE.
    for (int i = 0; i < 5; i++) tick1();
    expect_state("wait-starting");
    battery_temperature(21, 24);
    CHECK(precon_blockers == PRECONDITION_BLOCK_BATTERY_WARM);
    tick1();
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_START_BLOCKED);
    CHECK(popup_show_count == 3);
    CHECK(strcmp(popup_text, cfg_fahrenheit ? "‼ Once: temp too high: 70°F ≥ 70°F" : "‼ Once: temp too high: 21°C ≥ 21°C") == 0);
}

static void run_battery_soc(void) {
    precondition_init();
    egmp_soc_t soc;
    // Raw frame, not battery_soc(), because the checks below shorten
    // data_length_code. The firmware matches the identifier inline.
    twai_message_t frame = {
        .identifier = 0x2FCU,
        .data_length_code = BATTERY_SOC_DATA_LENGTH,
        .data = {[BATTERY_SOC_INDEX] = 127},
    };

    CHECK(!egmp_get_battery_soc(&soc));
    precondition_can_rx_hook(&frame, CAN_BUS_1);
    CHECK(!egmp_get_battery_soc(&soc));
    frame.data_length_code--;
    precondition_can_rx_hook(&frame, CAN_BUS_0);
    CHECK(!egmp_get_battery_soc(&soc));

    frame.data_length_code++;
    fake_now = 123456;
    precondition_can_rx_hook(&frame, CAN_BUS_0);
    CHECK(egmp_get_battery_soc(&soc));
    CHECK(soc.raw == 127);
    CHECK(soc.raw * BATTERY_SOC_SCALE == 63.5f);
    CHECK(soc.updated_at_us == fake_now);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // The low-SoC cutoff is exclusive. It takes display priority over a warm
    // battery and sends the attempt down the stop path without start frames.
    battery_temperature(21, 24);
    battery_soc(39);
    CHECK(precon_blockers
          == (PRECONDITION_BLOCK_BATTERY_WARM | PRECONDITION_BLOCK_BATTERY_LOW_SOC));
    sent_count = 0;
    toggle();
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_START_BLOCKED);
    CHECK(stopping.retries == PRECONDITION_MAX_RETRIES);
    CHECK(popup_show_count == 1);
    CHECK(strcmp(popup_text, "‼ Once: SoC too low: 19.5% < 20%") == 0);
    CHECK(sent_count == 0);
    for (int i = 0; i < 6; i++) tick1();
    expect_state("idle");
    CHECK(sent_count == 6);
    check_stop_burst_msgs(0);

    // Exactly 20% clears the blocker and permits the normal start sequence.
    battery_temperature(20, 24);
    battery_soc(40);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);
    sent_count = 0;
    toggle();
    expect_state("start-burst");
    tick1();
    CHECK(sent_count == 1);
    CHECK(sent[0].msg.data[3] == 0x40 && sent[0].msg.data[4] == 0x03);
    CHECK(popup_show_count == 2);
    CHECK(strcmp(popup_text, "ⓘ Once: starting (20°C now)") == 0);

    // A newly low reading aborts an in-flight attempt too. Even with status
    // available, the cleanup stop has no countdown or retries.
    for (int i = 0; i < 5; i++) tick1();
    expect_state("wait-starting");
    car_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    battery_soc(39);
    CHECK(precon_blockers == PRECONDITION_BLOCK_BATTERY_LOW_SOC);
    tick1();
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_START_BLOCKED);
    CHECK(popup_show_count == 3);
    CHECK(strcmp(popup_text, "‼ Once: SoC too low: 19.5% < 20%") == 0);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    CHECK(fwd(0x4CC, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    int base = sent_count;
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-stopped");
    CHECK(sent_count == base + 6);
    check_stop_burst_msgs(base);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    CHECK(fwd(0x4CC, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    advance_us(PRECONDITION_RETRY_US + 80000);
    expect_state("idle");
    CHECK(sent_count == base + 6);
    CHECK(popup_show_count == 3);
}

// The Ioniq 6 identifiers for the two battery frames. Both IS_*_FRAME macros in
// precondition.c are an either/or, so each decoder has to be driven through
// both IDs: dropping the extended half leaves every other suite green.
static void run_ioniq6_battery_frames(void) {
    precondition_init();
    egmp_temperature_t temperature;
    egmp_soc_t soc;
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // Wrong-bus samples stay ignored, exactly as for the Ioniq 5 identifiers:
    // these frames are car-side only. Hot/low values so a missing bus filter
    // would move the blockers (and fail the checks below).
    battery_temperature_frame(0x05415002, 25, 28, CAN_BUS_1);
    battery_soc_frame(0x0BC2FA02, 10, CAN_BUS_1);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);
    CHECK(!egmp_get_battery_temperature(&temperature));
    CHECK(!egmp_get_battery_soc(&soc));

    // 0x05415002 carries the same min/max pair as 0x152; cutoff inclusive.
    battery_temperature_frame(0x05415002, 21, 24, CAN_BUS_0);
    CHECK(precon_blockers == PRECONDITION_BLOCK_BATTERY_WARM);
    CHECK(egmp_get_battery_temperature(&temperature));
    CHECK(temperature.min_c == 21 && temperature.max_c == 24);
    battery_temperature_frame(0x05415002, 20, 24, CAN_BUS_0);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // 0x0BC2FA02 carries the half-percent SoC in D8; cutoff exclusive.
    battery_soc_frame(0x0BC2FA02, 39, CAN_BUS_0);
    CHECK(precon_blockers == PRECONDITION_BLOCK_BATTERY_LOW_SOC);
    CHECK(egmp_get_battery_soc(&soc));
    CHECK(soc.raw == 39);
    CHECK(soc.raw * BATTERY_SOC_SCALE == 19.5f);
    battery_soc_frame(0x0BC2FA02, 40, CAN_BUS_0);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // Both Ioniq 5/EV6 identifiers still decode in the same process: the
    // predicate accepts either ID rather than having switched over.
    battery_temperature_frame(0x152, 21, 24, CAN_BUS_0);
    battery_soc_frame(0x2FC, 39, CAN_BUS_0);
    CHECK(precon_blockers
          == (PRECONDITION_BLOCK_BATTERY_WARM | PRECONDITION_BLOCK_BATTERY_LOW_SOC));
}

// The power-status frame is published on every car-side frame from either
// identifier. 0x06 is the remote-wake transient (a plugged-in, not-charging car
// reads 0x01), split into a charging session by a fresh AC (0x3B7) or DC (0x30E,
// at least DC_POWER_THRESHOLD) charge-power sample; no sample is a remote wake.
// Byte 1 is ignored: 0x8D is the plugged-in idle state (0x01), and 0xAB is both
// the boot/wake transient and what a 120 V Level 1 charge reports. The same
// latched bytes back egmp_car_power_state() (the DBC VAL_ codes, with 0x06 split
// as above and every other nibble undocumented) and car_in_ready_or_above()
// (byte 0 >= 0x04), which car-off sleep uses.
static void run_car_power_state(void) {
    precondition_init();
    egmp_car_power_t power;
    uint8_t d[8] = {0x06, 0x8D};

    CHECK(!egmp_get_car_power(&power));
    // No frame yet: the state is unknown rather than a guessed "off".
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_UNKNOWN);
    CHECK(!car_in_ready_or_above());
    // car-side only, like the READY tracking
    rx_frame(0x038, d, CAN_BUS_1);
    CHECK(!egmp_get_car_power(&power));
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_UNKNOWN);
    CHECK(!car_in_ready_or_above());

    // 0x06 with no charge-power sample is a remote wake, whatever byte 1 holds.
    fake_now = 123456;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(power.updated_at_us == fake_now);
    CHECK(!car_in_ready());
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);
    CHECK(car_in_ready_or_above());

    // 0xAB is the VCU boot/wake transient (1-6 frames), and 0x00/0x8D change
    // nothing: byte 1 is not part of the decode.
    d[1] = 0xAB;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);
    d[1] = 0x00;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);

    // ON but not READY, unplugged
    d[0] = 0x02;
    d[1] = 0x00;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_ON_NOT_READY);
    CHECK(!car_in_ready_or_above());

    // READY reads 0x04, and a repeated frame still refreshes the age
    car_power(true);
    fake_now += 1000;
    car_power(true);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(power.updated_at_us == fake_now);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_READY);
    CHECK(car_in_ready_or_above());

    // A READY (0x04) frame is READY even when byte 1 carries the charging
    // session's 0x8D.
    d[0] = 0x04;
    d[1] = 0x8D;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_READY);

    // the Ioniq 6 identifier decodes the same way
    ioniq6_power(0x06, 0x8D, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);
    ioniq6_power(0x06, 0xAB, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);

    // 0x06 still reads as READY-or-above (so sleep stays off) with an
    // unevidenced byte 1, and it is still a remote wake without a sample.
    d[0] = 0x06;
    d[1] = 0x00;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);
    CHECK(car_in_ready_or_above());
    CHECK(!car_in_ready());

    // The remaining documented low codes, including the asleep/awake pair.
    d[0] = 0x00;
    d[1] = 0x00;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_OFF_ASLEEP);
    CHECK(!car_in_ready_or_above());
    d[0] = 0x01;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_OFF_AWAKE);
    CHECK(!car_in_ready_or_above());

    // Any other nibble is undocumented. 0x07 is not a DBC code even though the
    // >= 0x04 test accepts it, and 0x05/0x03/0x0F are outside the VAL_ table.
    d[1] = 0x8D;
    d[0] = 0x07;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_UNDOCUMENTED);
    CHECK(car_in_ready_or_above());
    d[0] = 0x05;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_UNDOCUMENTED);
    d[0] = 0x03;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_UNDOCUMENTED);
    CHECK(!car_in_ready_or_above());
    d[0] = 0x0F;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_UNDOCUMENTED);
    CHECK(car_in_ready_or_above());

    // Only byte 0's low nibble is the signal; the high nibble is not part of
    // Power_Status_Ready and must be masked off.
    d[0] = 0xF4;
    d[1] = 0x00;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_READY);
    CHECK(car_in_ready_or_above());

    // A frame with only byte 0 still decodes the state; the missing byte 1 does
    // not matter because byte 1 is not consulted.
    d[0] = 0x01;
    d[1] = 0x8D;
    rx_frame_len(0x038, d, 1, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_OFF_AWAKE);
    CHECK(!car_in_ready_or_above());
    d[0] = 0x06;
    rx_frame_len(0x038, d, 1, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);
    CHECK(car_in_ready_or_above());

    // The OBC's charge power is what turns 0x06 into a session. A 0x3B7 sample
    // on the head-unit bus is not a car-side sample.
    uint8_t p[8] = {0};
    p[3] = 0x0D;                       // 1.3 kW
    fake_now += 1000;
    rx_frame(0x3B7, p, CAN_BUS_1);
    d[1] = 0xAB;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);

    // A 0 kW DC sample is not a session: 0x30E reads 0 while the VCMS is awake,
    // so the DC field has to clear DC_POWER_THRESHOLD.
    uint8_t dc[8] = {0};
    rx_frame(0x30E, dc, CAN_BUS_0);
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);

    // Byte 1 0xAB is both the boot/wake transient and what a 120 V Level 1
    // session reports (1.3-1.4 kW), so it cannot decide; the sample does.
    rx_frame(0x3B7, p, CAN_BUS_0);
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_CHARGING_SESSION);
    CHECK(car_in_ready_or_above());

    // 0x8D, the 240 V code, changes nothing: byte 1 is not part of the decode.
    d[1] = 0x8D;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_CHARGING_SESSION);

    // 0x3B7 runs only while charging, so the session ends on its own once the
    // last sample is older than CHARGING_POWER_STALE_US.
    fake_now += CHARGING_POWER_STALE_US + 1;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);

    // A live sample does not turn a non-0x06 frame into a session.
    p[3] = 0x60;
    rx_frame(0x3B7, p, CAN_BUS_0);
    d[0] = 0x04;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_READY);

    // A DC sample (0x30E byte 6) is power too: the AC sample above has already
    // aged out, so this one alone has to keep 0x06 a charging session.
    advance_us(CHARGING_POWER_STALE_US + 1);
    dc[6] = 0x2F;                      // 47 kW
    tick1();                           // let the state machine's clock catch up
    rx_frame(0x30E, dc, CAN_BUS_0);
    d[0] = 0x06;
    d[1] = 0x8D;
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_CHARGING_SESSION);

    // ...and it expires on its own, exactly like the AC sample.
    advance_us(CHARGING_POWER_STALE_US + 1000000);
    rx_frame(0x038, d, CAN_BUS_0);
    CHECK(egmp_get_car_power(&power));
    CHECK(!power.charging_session);
    CHECK(egmp_car_power_state() == CAR_POWER_STATE_REMOTE_WAKE);
}

// AC charging power is published from 0x3B7 byte 3 (0.1 kW per count),
// car-side only, and a frame too short for byte 3 is not decoded.
static void run_ac_charging_power(void) {
    precondition_init();
    egmp_ac_charging_power_t power;

    CHECK(!egmp_get_ac_charging_power(&power));

    // car-side only
    ac_charging_power_frame(0x3B7, 120, CAN_BUS_1);
    CHECK(!egmp_get_ac_charging_power(&power));

    fake_now = 654321;
    ac_charging_power_frame(0x3B7, 96, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 96);   // 9.6 kW
    CHECK(power.updated_at_us == fake_now);

    // 0 is a real reading (session ramping up), not a missing value
    fake_now += 1000;
    ac_charging_power_frame(0x3B7, 0, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 0);
    CHECK(power.updated_at_us == fake_now);

    // 0x30E byte 6 feeds the DC queue (below), not this one; its CCU-hub remap
    // does not either, so the AC reading stays at 0.
    ac_charging_power_frame(0x30E, 235, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 0);
    ac_charging_power_frame(0x0C030A04, 235, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 0);

    // The Ioniq 6 CCU-hub remap carries the same byte 3 field, car-side only.
    fake_now += 1000;
    ac_charging_power_frame(0x0EC3B502, 73, CAN_BUS_1);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 0);
    ac_charging_power_frame(0x0EC3B502, 73, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 73);
    CHECK(power.updated_at_us == fake_now);

    // A frame too short for byte 3 leaves the last reading alone.
    twai_message_t short_frame = {0};
    short_frame.identifier = 0x3B7;
    short_frame.data_length_code = 3;
    short_frame.data[3] = 99;
    precondition_can_rx_hook(&short_frame, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&power));
    CHECK(power.deci_kw == 73);
}

// 0x30E byte 6 is DC charging power (1 kW per count) in a field of its own: it
// must not disturb egmp_get_ac_charging_power() (0x3B7 byte 3, the measured
// AC power), and vice versa. Byte 6 is 0x00 in every AC capture on disk, so the
// value is unverified but the plumbing has to be exact.
static void run_dc_charging_power(void) {
    precondition_init();
    egmp_dc_charging_power_t dc;
    egmp_ac_charging_power_t ac;

    CHECK(!egmp_get_dc_charging_power(&dc));

    // car-side only
    dc_charging_power_frame(0x30E, 120, CAN_BUS_1);
    CHECK(!egmp_get_dc_charging_power(&dc));

    fake_now = 765432;
    dc_charging_power_frame(0x30E, 120, CAN_BUS_0);
    CHECK(egmp_get_dc_charging_power(&dc));
    CHECK(dc.kw == 120);            // 120 kW
    CHECK(dc.updated_at_us == fake_now);

    // The Ioniq 6 CCU-hub remap carries the same field.
    fake_now += 1000;
    dc_charging_power_frame(0x0C030A04, 47, CAN_BUS_0);
    CHECK(egmp_get_dc_charging_power(&dc));
    CHECK(dc.kw == 47);

    // Separate queues: 0x30E must not publish an AC reading...
    CHECK(!egmp_get_ac_charging_power(&ac));
    // ...and an AC reading must not overwrite the DC one, including the
    // Ioniq 6 CCU-hub remap of the AC frame.
    ac_charging_power_frame(0x3B7, 96, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&ac));
    CHECK(ac.deci_kw == 96);
    CHECK(egmp_get_dc_charging_power(&dc));
    CHECK(dc.kw == 47);
    ac_charging_power_frame(0x0EC3B502, 5, CAN_BUS_0);
    CHECK(egmp_get_ac_charging_power(&ac));
    CHECK(ac.deci_kw == 5);
    CHECK(egmp_get_dc_charging_power(&dc));
    CHECK(dc.kw == 47);

    // A frame too short for byte 6 leaves the last reading alone.
    twai_message_t short_frame = {0};
    short_frame.identifier = 0x30E;
    short_frame.data_length_code = 6;
    short_frame.data[6] = 99;
    precondition_can_rx_hook(&short_frame, CAN_BUS_0);
    CHECK(egmp_get_dc_charging_power(&dc));
    CHECK(dc.kw == 47);
}

// The Ioniq 6 form of the precondition status frame, 0x0A82AA03. It must drive
// the state machine exactly like 0x2AD, and it is the only thing that identifies
// an Ioniq 6 for the web UI's "auto" vehicle setting: a recognised status byte on
// this ID -- and nothing else -- publishes EGMP_CAR_IONIQ6.
static void run_ioniq6_status_frame(void) {
    precondition_init();
    expect_state("idle");
    egmp_car_model_t model;

    // No status frame yet, so nothing has decided the model.
    CHECK(!egmp_get_car_model(&model));
    CHECK(popup_fallback_media_type == 0U);      // popups keep their default

    sent_count = 0;
    toggle();
    expect_state("start-burst");

    // Same ID on the head unit bus: drives neither the status nor the model.
    ioniq6_status(0x01, CAN_BUS_1);
    CHECK(platform.precon_status == PRECON_STATUS_UNKNOWN);
    CHECK(!egmp_get_car_model(&model));

    // An unrecognised status byte is not trusted to carry the model bit.
    ioniq6_status(0x00, CAN_BUS_0);
    CHECK(platform.precon_status == PRECON_STATUS_UNKNOWN);
    CHECK(!egmp_get_car_model(&model));

    // Idle is recognised: the status decodes and the model latches from this ID.
    ioniq6_status(0x01, CAN_BUS_0);
    CHECK(platform.precon_status == PRECON_STATUS_IDLE);
    CHECK(egmp_get_car_model(&model));
    CHECK(model == EGMP_CAR_IONIQ6);
    CHECK(popup_fallback_media_type == 0x02U);   // popups switch with the model

    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_start_burst_msgs(0);
    expect_state("wait-starting");

    // The model is published once per boot, so a later EV6 0x2AD still drives
    // the status but must not overwrite the latched Ioniq 6.
    car_status(0x45, CAN_BUS_0);
    CHECK(platform.precon_status == PRECON_STATUS_STARTING);
    CHECK(egmp_get_car_model(&model));
    CHECK(model == EGMP_CAR_IONIQ6);
    expect_state("wait-started");

    // ... and the Ioniq 6 ID carries the rest of the sequence to ACTIVE.
    ioniq6_status(0x15, CAN_BUS_0);
    CHECK(platform.precon_status == PRECON_STATUS_STARTED);
    expect_state("active");
}

// The Ioniq 6 takes about 90 s from the start command to fully started. Once its
// status frame has identified it, the countdown starts from 90 and WAIT_STARTED
// waits 90 s before retrying; other cars keep 70 s (run_short_press).
static void run_ioniq6_start_timeout(void) {
    precondition_init();
    expect_state("idle");
    egmp_car_model_t model;
    ioniq6_status(0x01, CAN_BUS_0);
    CHECK(egmp_get_car_model(&model) && model == EGMP_CAR_IONIQ6);

    toggle();
    expect_state("start-burst");
    twai_message_t m;
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK(fake_now == requested.last_attempt_ts);  // short press starts on release
    CHECK((m.data[4] | (m.data[5] << 8)) == 90);
    for (int i = 0; i < 6; i++) tick1();
    ioniq6_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    int64_t attempt_ts = requested.last_attempt_ts;

    advance_us(71000000);                          // past the 70 s other cars get
    expect_state("wait-started");
    CHECK(requested.retries == 0);
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK((m.data[4] | (m.data[5] << 8)) == 90 - (fake_now - attempt_ts + 999999) / 1000000);

    advance_until_state("start-burst", 20000000);
    CHECK(requested.retries == 1);
    CHECK(fake_now - attempt_ts > PRECONDITION_STARTED_TIMEOUT_IONIQ6_US);
    CHECK(fake_now - attempt_ts <= PRECONDITION_STARTED_TIMEOUT_IONIQ6_US + 40000);
}

// The Ioniq 6 form of the power-status frame, 0x00C03503: the 11-bit 0x038 never
// appears on that car's bus, so this is the only READY source. READY is what
// gates a repeating mode's relaunch (managed_tick) and arms the utility-mode
// blocker, so a missed READY edge silently stops continuous/persistent retries.
static void run_ioniq6_power_status(void) {
    precondition_init();
    expect_state("idle");
    CHECK(platform.ready_status == READY_STATUS_UNKNOWN);
    CHECK(!car_in_ready());

    // Wrong bus: a head-unit copy of the Ioniq 6 id is not the car's READY.
    ioniq6_power(0x04, 0x00, CAN_BUS_1);
    CHECK(platform.ready_status == READY_STATUS_UNKNOWN);
    CHECK(!car_in_ready());

    // The 11-bit form still decodes (either ID is accepted)...
    car_power(true);
    CHECK(platform.ready_status == READY_STATUS_READY);
    car_power(false);
    CHECK(platform.ready_status == READY_STATUS_NOT_READY);

    // ...and the Ioniq 6 id sets READY from byte 0's low nibble, then drops it
    // again for the 0x01 an awake-but-off car reports.
    ioniq6_power(0x04, 0x00, CAN_BUS_0);
    CHECK(platform.ready_status == READY_STATUS_READY);
    CHECK(car_in_ready());
    ioniq6_power(0x01, 0x00, CAN_BUS_0);
    CHECK(platform.ready_status == READY_STATUS_NOT_READY);
    CHECK(!car_in_ready());
    ioniq6_power(0x04, 0x00, CAN_BUS_0);           // READY again for the relaunch
    CHECK(car_in_ready());

    // READY on this ID is what relaunches a persistent session: start one, take
    // the car off, then let the Ioniq 6 READY edge drive CAR_START_DELAY.
    battery_temperature(7, 10);
    toggle();
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");

    ioniq6_power(0x01, 0x00, CAN_BUS_0);           // car off
    expect_state("managed");
    CHECK(!car_in_ready());
    sent_count = 0;
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US + 10000000LL);
    CHECK(sent_count == 0);                        // no nudge while not READY
    expect_state("managed");

    ioniq6_power(0x04, 0x00, CAN_BUS_0);           // READY edge
    expect_state("car-start-delay");
    advance_us(PRECONDITION_CAR_START_DELAY_US - 40000);
    expect_state("car-start-delay");
    tick1();
    expect_state("start-burst");
    CHECK(requested.kind == ATTEMPT_CAR_START);
}

static void run_conditioning_mode_check(void) {
    precondition_init();
    platform.conditioning_mode = CONDITIONING_MODE_UNKNOWN;  // no 0x25D yet
    expect_state("idle");

    // Neither the head unit's copy nor a truncated frame is the car's report.
    conditioning_mode_d6(0x80, CAN_BUS_1);
    CHECK(platform.conditioning_mode == CONDITIONING_MODE_UNKNOWN);
    uint8_t short_frame[8] = {0};
    short_frame[5] = 0x80;
    rx_frame_len(0x25D, short_frame, CONDITIONING_MODE_DATA_LENGTH - 1, CAN_BUS_0);
    CHECK(platform.conditioning_mode == CONDITIONING_MODE_UNKNOWN);

    // The Ioniq 6 CCU hub re-addresses the frame to 0x09425A03. Both ids are
    // decoded, and the payload layout is unchanged, so the same bit decides.
    uint8_t ioniq6_frame[8] = {0};
    ioniq6_frame[5] = 0x80;
    rx_frame(0x09425A03U, ioniq6_frame, CAN_BUS_0);
    CHECK(platform.conditioning_mode == CONDITIONING_MODE_ENABLED);
    ioniq6_frame[5] = 0x40;
    rx_frame(0x09425A03U, ioniq6_frame, CAN_BUS_0);
    CHECK(platform.conditioning_mode == CONDITIONING_MODE_DISABLED);
    // D3 of the same frame is the battery heater power, 0.1 kW per count; the
    // Ioniq 6 remap carries it too.
    uint8_t heater_frame[8] = {0};
    heater_frame[2] = 0x35;
    heater_frame[5] = 0x80;
    rx_frame(0x25D, heater_frame, CAN_BUS_0);
    egmp_battery_heater_t heater;
    CHECK(egmp_get_battery_heater_power(&heater));
    CHECK(heater.deci_kw == 0x35);
    rx_frame(0x09425A03U, heater_frame, CAN_BUS_0);
    CHECK(egmp_get_battery_heater_power(&heater));
    CHECK(heater.deci_kw == 0x35);
    platform.conditioning_mode = CONDITIONING_MODE_UNKNOWN;  // back to the unknown case

    // Unknown means "not confirmed enabled": the enable burst goes out first,
    // and the start command waits for the car's report before leaving.
    sent_count = 0;
    toggle();
    expect_state("start-burst");
    for (int i = 0; i < (int)CONDITIONING_MODE_TICKS; i++) tick1();
    CHECK(sent_count == (int)CONDITIONING_MODE_TICKS);
    check_conditioning_mode_burst_msgs(0);
    expect_state("wait-conditioning-mode");
    conditioning_mode(0x80);                    // car confirms the enable
    advance_us(2900000);                        // ...but it has to settle (~3 s)
    CHECK(sent_count == (int)CONDITIONING_MODE_TICKS);
    expect_state("wait-conditioning-mode");
    advance_until_state("start-burst", 300000);  // settle over: routes to the start burst
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    CHECK(sent_count == (int)(CONDITIONING_MODE_TICKS + PRECONDITION_START_TICKS));
    check_start_burst_msgs((int)CONDITIONING_MODE_TICKS);
    expect_state("wait-starting");

    // A disabled report gets the same treatment. The car's own reply lands
    // mid-burst and must not truncate it.
    fake_now += 2000000;                        // clear the start/stop debounce
    toggle();
    for (int i = 0; i < (int)PRECONDITION_STOP_TICKS; i++) tick1();
    expect_state("idle");                       // no status frames: no stop retries
    conditioning_mode(0x40);
    CHECK(platform.conditioning_mode == CONDITIONING_MODE_DISABLED);
    sent_count = 0;
    toggle();
    expect_state("start-burst");
    for (int i = 0; i < (int)CONDITIONING_MODE_PHASE1_TICKS; i++) tick1();
    CHECK(sent_count == (int)CONDITIONING_MODE_PHASE1_TICKS);
    conditioning_mode(0x80);                    // car confirms the enable mid-burst
    CHECK(platform.conditioning_mode == CONDITIONING_MODE_ENABLED);
    for (int i = 0; i < (int)CONDITIONING_MODE_PHASE2_TICKS; i++) tick1();
    CHECK(sent_count == (int)CONDITIONING_MODE_TICKS);
    check_conditioning_mode_burst_msgs(0);
    expect_state("wait-conditioning-mode");
    // the confirmation was already reported: only the settle is left
    advance_until_state("start-burst", CONDITIONING_MODE_SETTLE_US + 80000);
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    CHECK(sent_count == (int)(CONDITIONING_MODE_TICKS + PRECONDITION_START_TICKS));
    check_start_burst_msgs((int)CONDITIONING_MODE_TICKS);
    expect_state("wait-starting");

    // An enabled report needs no enable burst, and the 10 s start retry
    // re-checks the mode: the retry burst is bare.
    car_status(0x01, CAN_BUS_0);                // status frames arm the retry path
    sent_count = 0;
    advance_until_state("start-burst", 11000000);
    CHECK(requested.retries == 1);
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    CHECK(sent_count == (int)PRECONDITION_START_TICKS);
    check_start_burst_msgs(0);
    expect_state("wait-starting");

    // A blocked attempt never turns the mode on: no frames at all.
    car_power(true);
    car_power(false);
    expect_state("idle");
    battery_soc(39);
    conditioning_mode(0x40);
    // The SoC blocker is car-imposed and outranks the mode-off one, so it is
    // what the stop reports.
    CHECK(precon_blockers
          == (PRECONDITION_BLOCK_BATTERY_LOW_SOC | PRECONDITION_BLOCK_CONDITIONING_MODE_OFF));
    sent_count = 0;
    toggle();
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_START_BLOCKED);
    CHECK(sent_count == 0);
    for (int i = 0; i < (int)PRECONDITION_STOP_TICKS; i++) tick1();
    CHECK(sent_count == (int)PRECONDITION_STOP_TICKS);
    check_stop_burst_msgs(0);
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");
}

// Conditioning mode off is a blocker the firmware fixes itself: a start attempt
// enables the mode before its first start frame, so the blocker must never stop
// an attempt. It only names the failure once the mode stays off anyway.
static void run_conditioning_mode_blocker(void) {
    precondition_init();
    platform.conditioning_mode = CONDITIONING_MODE_UNKNOWN;
    expect_state("idle");
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // Only the car's own copy of 0x25D drives it.
    conditioning_mode_d6(0x40, CAN_BUS_1);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);
    uint8_t short_frame[8];
    memset(short_frame, 0x40, sizeof(short_frame));
    rx_frame_len(0x25D, short_frame, CONDITIONING_MODE_DATA_LENGTH - 1, CAN_BUS_0);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);
    conditioning_mode(0x40);
    CHECK(precon_blockers == PRECONDITION_BLOCK_CONDITIONING_MODE_OFF);
    conditioning_mode(0x80);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);

    // A start attempt with the mode off still runs, enable phase first: the
    // blocker must not make its own fix unreachable. The start command then
    // waits for the car to report the mode on.
    conditioning_mode(0x40);
    CHECK(precon_blockers == PRECONDITION_BLOCK_CONDITIONING_MODE_OFF);
    sent_count = 0;
    toggle();
    expect_state("start-burst");
    for (int i = 0; i < (int)CONDITIONING_MODE_TICKS; i++) tick1();
    CHECK(sent_count == (int)CONDITIONING_MODE_TICKS);
    check_conditioning_mode_burst_msgs(0);
    expect_state("wait-conditioning-mode");
    conditioning_mode(0x80);                    // car confirms the enable
    advance_until_state("start-burst", CONDITIONING_MODE_SETTLE_US + 80000);
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    CHECK(sent_count == (int)(CONDITIONING_MODE_TICKS + PRECONDITION_START_TICKS));
    check_start_burst_msgs((int)CONDITIONING_MODE_TICKS);
    expect_state("wait-starting");

    // Nor does it stop the retries, which are how the enable gets retried. A car
    // that never reports the mode cannot hold the start command back for good:
    // after the confirmation timeout the burst sends the start sequence instead
    // of looping on the enable. When the retries run out the mode is what gets
    // named, not the retry budget.
    car_status(0x01, CAN_BUS_0);                // status frames arm the retry path
    conditioning_mode(0x40);                    // the enable never takes
    for (int r = 1; r <= 4; r++) {
        advance_until_state("start-burst", 11000000);
        CHECK(requested.retries == r);
        sent_count = 0;
        for (int i = 0; i < (int)CONDITIONING_MODE_TICKS; i++) tick1();
        CHECK(sent_count == (int)CONDITIONING_MODE_TICKS);
        check_conditioning_mode_burst_msgs(0);
        expect_state("wait-conditioning-mode");
        advance_until_state("start-burst", (int64_t)CONDITIONING_MODE_CONFIRM_TIMEOUT_US + 80000);
        for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
        CHECK(sent_count == (int)(CONDITIONING_MODE_TICKS + PRECONDITION_START_TICKS));
        check_start_burst_msgs((int)CONDITIONING_MODE_TICKS);
        expect_state("wait-starting");
    }
    advance_until_state("stop-burst", 11000000);
    CHECK(stopping.reason == STOP_REASON_RETRIES_EXHAUSTED);
    CHECK(strcmp(popup_text, "‼ Once: start failed (cond. mode off)") == 0);
    for (int i = 0; i < (int)PRECONDITION_STOP_TICKS; i++) tick1();
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");

    // A running session whose mode disappears stops with that reason named.
    conditioning_mode(0x80);
    CHECK(precon_blockers == PRECONDITION_BLOCK_NONE);
    toggle();
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    int popups_before = popup_show_count;
    conditioning_mode(0x40);                    // car reports the mode off...
    car_status(0x01, CAN_BUS_0);                // ...and the session idle
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_CONDITIONING_MODE_OFF);
    CHECK(popup_show_count == popups_before + 1);
    CHECK(strcmp(popup_text, "⚠ Once: stopping (cond. mode off)") == 0);
}

// In a repeating mode the mode-off blocker must not hold back the periodic
// nudge: the nudge is what retries the enable.
static void run_conditioning_mode_blocker_repeating(void) {
    precondition_init();
    platform.conditioning_mode = CONDITIONING_MODE_UNKNOWN;
    car_power(true);
    toggle();
    for (int i = 0; i < (int)CONDITIONING_MODE_TICKS; i++) tick1();
    expect_state("wait-conditioning-mode");
    conditioning_mode(0x80);                    // car confirms the enable
    advance_until_state("start-burst", CONDITIONING_MODE_SETTLE_US + 80000);
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");

    conditioning_mode(0x40);
    CHECK(precon_blockers == PRECONDITION_BLOCK_CONDITIONING_MODE_OFF);
    sent_count = 0;
    advance_until_state("start-burst", 302000000LL);
    CHECK(requested.kind == ATTEMPT_PERIODIC);
    for (int i = 0; i < (int)CONDITIONING_MODE_TICKS; i++) tick1();
    check_conditioning_mode_burst_msgs(0);
    expect_state("wait-conditioning-mode");
    advance_until_state("start-burst", (int64_t)CONDITIONING_MODE_CONFIRM_TIMEOUT_US + 80000);
    for (int i = 0; i < (int)PRECONDITION_START_TICKS; i++) tick1();
    CHECK(sent_count == (int)(CONDITIONING_MODE_TICKS + PRECONDITION_START_TICKS));
    check_start_burst_msgs((int)CONDITIONING_MODE_TICKS);
}

static void run_automatic_temperature_cutoff(void) {
    precondition_init();
    battery_temperature(20, 24);
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");

    // No periodic attempt is scheduled at the cutoff; the repeating-mode
    // latch stays enabled.
    int popup_count_before_periodic = popup_show_count;
    battery_temperature(21, 24);
    car_status(0x01, CAN_BUS_0);
    sent_count = 0;
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US + 80000);
    expect_state("managed");
    CHECK(sent_count == 0);
    CHECK(popup_show_count == popup_count_before_periodic);
    CHECK(repeating_mode_enabled());
}

// Check the tick immediately before and at a deadline without rounding the
// fake clock up to the regular 40 ms tick interval.
static void expect_managed_until(int64_t deadline) {
    CHECK(fake_now < deadline);
    int before = sent_count;
    fake_now = deadline - 1;
    precondition_tick();
    expect_state("managed");
    CHECK(sent_count == before);
    fake_now = deadline;
    precondition_tick();
}

static void run_managed_cool_wait(void) {
    precondition_init();
    battery_temperature(20, 24);
    battery_soc(40);
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    battery_temperature(21, 24);
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    int popups = popup_show_count;
    sent_count = 0;

    // Cooling starts well away from the old five-minute schedule.
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US + 60000000LL);
    expect_state("managed");
    CHECK(sent_count == 0);
    battery_temperature(20, 24);
    int64_t cooled_at = fake_now;
    advance_us(REPEATING_MODE_COOL_WAIT_US / 2);
    battery_temperature(19, 24); // repeated cold samples do not postpone it
    car_status(0x01, CAN_BUS_0); // repeated idle reports do not postpone it
    expect_managed_until(cooled_at + REPEATING_MODE_COOL_WAIT_US);
    expect_state("start-burst");
    CHECK(requested.kind == ATTEMPT_PERIODIC);
    for (int i = 0; i < 6; i++) tick1();
    check_start_burst_msgs(0);
    CHECK(sent_count == 6);
    advance_until_state("managed", PRECONDITION_RETRY_US + 80000);

    // Returning to MANAGED already cold starts the normal five-minute wait.
    int64_t managed_at = fake_now;
    battery_temperature(20, 24);
    expect_managed_until(managed_at + REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    check_start_burst_msgs(6);
    CHECK(sent_count == 12);
    car_status(0x05, CAN_BUS_0);
    advance_until_state("managed", PRECONDITION_STARTED_TIMEOUT_US + 80000);
    managed_at = fake_now;
    expect_managed_until(managed_at + REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 18);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");

    // Entering MANAGED already cold also uses five minutes after a successful
    // session, regardless of how the session started or how long it ran.
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US);
    car_status(0x01, CAN_BUS_0);
    managed_at = fake_now;
    expect_managed_until(managed_at + REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("start-burst");
    CHECK(popup_show_count == popups);
}

static void run_managed_cool_wait_reset(void) {
    precondition_init();
    car_status(0x01, CAN_BUS_0);
    battery_temperature(21, 24);
    battery_soc(40);
    car_power(true);
    toggle();
    expect_state("managed");
    sent_count = 0;
    battery_temperature(20, 24);
    advance_us(REPEATING_MODE_COOL_WAIT_US - 40000);

    // Even a warm sample and recooling between consecutive ticks must reset
    // the full wait. Exactly 21 C counts as warm.
    battery_temperature(21, 24);
    battery_temperature(20, 24);
    int64_t cooled_at = fake_now;
    expect_managed_until(cooled_at + REPEATING_MODE_COOL_WAIT_US);
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    advance_until_state("managed", PRECONDITION_RETRY_US + 80000);

    // Warming during the retry interval returns to waiting for a new cool
    // episode, with the initial three-minute delay instead of five minutes.
    battery_temperature(21, 24);
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("managed");
    CHECK(sent_count == 6);
    battery_temperature(20, 24);
    battery_soc(39);
    advance_us(REPEATING_MODE_COOL_WAIT_US + 40000);
    expect_state("managed");
    CHECK(sent_count == 6); // a completed cool wait cannot bypass low SoC
    battery_soc(40);
    tick1();
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    advance_until_state("managed", PRECONDITION_RETRY_US + 80000);

    // A BMU restart during the cool wait cancels the pending manual attempt.
    battery_temperature(21, 24);
    battery_temperature(20, 24);
    advance_us(REPEATING_MODE_COOL_WAIT_US / 2);
    int before = sent_count;
    car_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US);
    CHECK(sent_count == before);
    car_status(0x01, CAN_BUS_0);
    int64_t managed_at = fake_now;
    expect_managed_until(managed_at + REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("start-burst");
}

static void run_managed_unknown_temperature(void) {
    precondition_init();
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    car_status(0x01, CAN_BUS_0);
    int64_t idle_at = fake_now;
    sent_count = 0;
    expect_managed_until(idle_at + REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("start-burst"); // original fallback without temperature data
    for (int i = 0; i < 6; i++) tick1();
    advance_until_state("managed", PRECONDITION_RETRY_US + 80000);
    int64_t managed_at = fake_now;
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US - 60000000LL);
    // A first cold sample is not a warm-to-cold crossing: keep the timer.
    battery_temperature(20, 24);
    expect_managed_until(managed_at + REPEATING_MODE_RETRY_INTERVAL_US);
    expect_state("start-burst");
}

static void run_automatic_soc_cutoff(void) {
    precondition_init();
    battery_soc(40);
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");

    // The falling edge is announced immediately, even if the active context
    // came from a silent BMU restart. Repeated low frames and periodic attempts
    // remain silent.
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    CHECK(requested.kind == ATTEMPT_BMU_RESTART);
    int popup_count_before_low_soc = popup_show_count;
    battery_soc(39);
    CHECK(popup_show_count == popup_count_before_low_soc + 1);
    CHECK(strcmp(popup_text, "⚠ Cont.: resuming when SoC ≥ 20%") == 0);
    battery_soc(39);
    CHECK(popup_show_count == popup_count_before_low_soc + 1);
    car_status(0x01, CAN_BUS_0);
    sent_count = 0;
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US + 80000);
    expect_state("managed");
    CHECK(sent_count == 0);
    CHECK(popup_show_count == popup_count_before_low_soc + 1);
    CHECK(repeating_mode_enabled());

    // Recovery rearms the edge notice, including while already MANAGED.
    battery_soc(40);
    battery_soc(39);
    CHECK(popup_show_count == popup_count_before_low_soc + 2);
    CHECK(strcmp(popup_text, "⚠ Cont.: resuming when SoC ≥ 20%") == 0);
}

static void run_repeating_soc_cutoff_message(void) {
    precondition_init();
    battery_temperature(21, 24);
    battery_soc(39);
    CHECK(precon_blockers
          == (PRECONDITION_BLOCK_BATTERY_WARM | PRECONDITION_BLOCK_BATTERY_LOW_SOC));

    sent_count = 0;
    toggle();
    expect_state("managed");
    CHECK(sent_count == 0);
    CHECK(repeating_mode_enabled());
    CHECK(popup_show_count == 1);

    const char *expected = cfg_mode == PERSISTENT
                         ? "⚠ Pers.: resuming when SoC ≥ 20%"
                         : "⚠ Cont.: resuming when SoC ≥ 20%";
    CHECK(strcmp(popup_text, expected) == 0);

    if (cfg_mode == PERSISTENT) {
        // A later car restart is another user-visible resume attempt.
        car_power(true);
        expect_state("car-start-delay");
        advance_us(PRECONDITION_CAR_START_DELAY_US - 40000);
        tick1();
        expect_state("managed");
        CHECK(requested.kind == ATTEMPT_CAR_START);
        CHECK(sent_count == 0);
        CHECK(popup_show_count == 2);
        CHECK(strcmp(popup_text, expected) == 0);
    }
}

static void run_repeating_temperature_notice(void) {
    precondition_init();
    battery_temperature(23, 24);
    battery_soc(40);

    sent_count = 0;
    toggle();
    expect_state("managed");
    CHECK(sent_count == 0);
    CHECK(repeating_mode_enabled());
    CHECK(popup_show_count == 1);

    const char *expected = cfg_mode == PERSISTENT
                         ? "ⓘ Pers.: maintaining 21°C (23°C now)"
                         : "ⓘ Cont.: maintaining 21°C (23°C now)";
    CHECK(strcmp(popup_text, expected) == 0);

    if (cfg_mode == PERSISTENT) {
        car_power(true);
        expect_state("car-start-delay");
        advance_us(PRECONDITION_CAR_START_DELAY_US - 40000);
        tick1();
        expect_state("managed");
        CHECK(requested.kind == ATTEMPT_CAR_START);
        CHECK(sent_count == 0);
        CHECK(popup_show_count == 2);
        CHECK(strcmp(popup_text, expected) == 0);
    }
}

static void run_once_stopping_notices(void) {
    precondition_init();
    battery_temperature(20, 24);
    battery_soc(40);

    // A temperature reading received before the idle status gives the
    // best-effort reached-target reason.
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    int popup_count_before_limit = popup_show_count;
    battery_temperature(21, 24);
    car_status(0x05, CAN_BUS_0);
    tick1();
    expect_state("active");
    CHECK(popup_show_count == popup_count_before_limit);
    car_status(0x01, CAN_BUS_0);
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_TEMPERATURE_REACHED);
    CHECK(popup_show_count == popup_count_before_limit + 1);
    CHECK(strcmp(popup_text, "ⓘ Once: stopping (reached 21°C)") == 0);
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");

    // SoC wins when both known limits are active after the session was active.
    battery_temperature(20, 24);
    battery_soc(40);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    popup_count_before_limit = popup_show_count;
    battery_temperature(21, 24);
    battery_soc(39);
    CHECK(popup_show_count == popup_count_before_limit);
    car_status(0x01, CAN_BUS_0);
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_LOW_SOC);
    CHECK(popup_show_count == popup_count_before_limit + 1);
    CHECK(strcmp(popup_text, "⚠ Once: stopping (<20% SoC)") == 0);
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");

    // If idle arrives before the measurement that explains it, fall back to
    // the generic notice and do not replace it with a late temperature frame.
    battery_temperature(20, 24);
    battery_soc(40);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    int popup_count_before_idle = popup_show_count;
    car_status(0x01, CAN_BUS_0);
    expect_state("stop-burst");
    CHECK(stopping.reason == STOP_REASON_UNEXPECTED_IDLE);
    CHECK(popup_show_count == popup_count_before_idle + 1);
    CHECK(strcmp(popup_text, "⚠ Once: stopping (unknown reason)") == 0);
    battery_temperature(21, 24);
    CHECK(popup_show_count == popup_count_before_idle + 1);
    CHECK(strcmp(popup_text, "⚠ Once: stopping (unknown reason)") == 0);
}

typedef enum {
    PRECON_CONCURRENT_TICK,
    PRECON_CONCURRENT_RX,
    PRECON_CONCURRENT_FWD,
} precon_concurrent_op_t;

typedef struct {
    precon_concurrent_op_t op;
    pthread_barrier_t *start;
    unsigned int iterations;
} precon_concurrent_worker_t;

static void *precon_concurrent_worker(void *arg) {
    precon_concurrent_worker_t *worker = arg;
    pthread_barrier_wait(worker->start);
    for (unsigned int i = 0; i < worker->iterations; i++) {
        twai_message_t frame = { .data_length_code = 8 };
        switch (worker->op) {
            case PRECON_CONCURRENT_TICK:
                precondition_tick();
                break;
            case PRECON_CONCURRENT_RX:
                frame.identifier = 0x448;
                frame.data[5] = (i & 1U) ? 0x00 : 0x10;
                precondition_can_rx_hook(&frame, CAN_BUS_0);
                break;
            case PRECON_CONCURRENT_FWD:
                frame.identifier = 0x4E8;
                precondition_fwd_hook(&frame, CAN_BUS_0);
                break;
        }
    }
    return NULL;
}

static void run_concurrent_dispatch(void) {
    enum { WORKER_COUNT = 3, ITERATIONS = 1000 };
    precondition_init();
    fake_now = 1000000;

    pthread_barrier_t start;
    CHECK(pthread_barrier_init(&start, NULL, WORKER_COUNT) == 0);
    pthread_t threads[WORKER_COUNT];
    precon_concurrent_worker_t workers[WORKER_COUNT];
    for (int i = 0; i < WORKER_COUNT; i++) {
        workers[i] = (precon_concurrent_worker_t){
            .op = (precon_concurrent_op_t)i,
            .start = &start,
            .iterations = ITERATIONS,
        };
        CHECK(pthread_create(&threads[i], NULL, precon_concurrent_worker, &workers[i]) == 0);
    }
    for (int i = 0; i < WORKER_COUNT; i++) {
        CHECK(pthread_join(threads[i], NULL) == 0);
    }
    CHECK(pthread_barrier_destroy(&start) == 0);
    expect_state("idle");
    CHECK(sent_count == 0);
}

static void run_continuous(void) {
    precondition_init();
    expect_state("idle");
    battery_temperature(-5, 2);
    car_power(true);
    expect_state("idle");                       // ready edge alone starts nothing

    // manual start shows the countdown and becomes ACTIVE once confirmed
    toggle();
    expect_state("start-burst");
    CHECK(strcmp(popup_text,
                 "ⓘ Cont.: maintaining 21°C (-5°C now)") == 0);
    twai_message_t m;
    CHECK(fwd(0x4E8, CAN_BUS_0, &m) == FWD_MODIFIED);
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-starting");
    CHECK(precondition_display().starting);
    car_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    CHECK(precondition_display().starting);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    // MITM stays on while preconditioning is active; the display does not
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_BLOCK);
    CHECK(fwd(0x4ED, CAN_BUS_0, &m) == FWD_MODIFIED);
    CHECK(m.data[5] == 0x10 && m.data[6] == 0xA0 && m.data[7] == 0x00);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);

    // A later "starting" report leaves the running session and display alone.
    int popups_before_starting = popup_show_count;
    car_status(0x05, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);

    // Neither a lingering "starting" nor "started" report triggers retries.
    sent_count = 0;
    advance_us(310000000LL);
    expect_state("active");
    car_status(0x15, CAN_BUS_0);
    advance_us(310000000LL);
    CHECK(sent_count == 0);
    CHECK(popup_show_count == popups_before_starting);
    expect_state("active");

    // BMU stops while cold: enter MANAGED and start the five-minute retry wait
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    CHECK(managed.nudge_at_us == fake_now + REPEATING_MODE_RETRY_INTERVAL_US);
    CHECK(!precondition_display().active);             // idle while waiting to re-nudge
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US - 5000000LL);
    CHECK(sent_count == 0);
    expect_state("managed");
    advance_until_state("start-burst", 10000000LL);
    CHECK(requested.kind == ATTEMPT_PERIODIC);
    CHECK(!precondition_display().starting);  // start-burst is not a wait state
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);  // periodic attempts are silent
    sent_count = 0;
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_start_burst_msgs(0);
    expect_state("wait-starting");
    CHECK(precondition_display().starting);

    // periodic attempts are one-shot: a 10s timeout goes back to MANAGED
    sent_count = 0;
    advance_until_state("managed", 11000000LL);
    CHECK(sent_count == 0);                     // no retry bursts, no stop burst
    CHECK(managed.nudge_at_us == fake_now + REPEATING_MODE_RETRY_INTERVAL_US);
    CHECK(!precondition_display().starting);
    CHECK(!precondition_display().active);             // never confirmed started

    // A late start after the periodic timeout re-enters REQUESTED with fresh,
    // silent BMU-restart context. If it stalls, no burst is sent and a fresh
    // MANAGED interval begins.
    requested.retries = 3;                     // stale prior-attempt context
    car_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    CHECK(requested.kind == ATTEMPT_BMU_RESTART);
    CHECK(requested.retries == 0);
    CHECK(requested.last_attempt_ts == fake_now);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    sent_count = 0;
    advance_until_state("managed", 71000000LL);
    CHECK(sent_count == 0);
    CHECK(managed.nudge_at_us == fake_now + REPEATING_MODE_RETRY_INTERVAL_US);

    // An observed restart that falls back to idle keeps the same 70-second
    // confirmation window, then returns to MANAGED without sending a burst.
    car_status(0x05, CAN_BUS_0);
    expect_state("wait-started");
    car_status(0x01, CAN_BUS_0);
    expect_state("wait-started");
    sent_count = 0;
    advance_until_state("managed", 71000000LL);
    CHECK(sent_count == 0);
    CHECK(managed.nudge_at_us == fake_now + REPEATING_MODE_RETRY_INTERVAL_US);

    // A fully-started report in MANAGED takes the same clean re-entry path,
    // then routes directly to ACTIVE without sending a start burst.
    requested.retries = 3;
    sent_count = 0;
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(requested.kind == ATTEMPT_BMU_RESTART);
    CHECK(requested.retries == 0);
    CHECK(sent_count == 0);
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");

    // next interval: the latest status at the end of the burst determines
    // routing rather than the highest status observed during it
    advance_until_state("start-burst", 302000000LL);
    car_status(0x15, CAN_BUS_0);
    car_status(0x01, CAN_BUS_0);
    for (int i = 0; i < 6; i++) tick1();        // burst still runs to completion
    expect_state("wait-starting");
    car_status(0x15, CAN_BUS_0);
    expect_state("active");

    // another completed session returns to the repeating-mode resting state
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    CHECK(!precondition_display().active);       // managed is not ACTIVE

    // toggle while managed: latch off, active stop
    fake_now += 2000000;                        // clear the start/stop debounce
    sent_count = 0;
    toggle();
    expect_state("stop-burst");
    CHECK(!precondition_display().active);
    CHECK(strcmp(popup_text, "ⓘ Continuous: stopping") == 0);
    for (int i = 0; i < 6; i++) tick1();
    check_stop_burst_msgs(0);
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");
    CHECK(!precondition_display().active);
    // latch is off: idle status + 5 minutes produce nothing
    sent_count = 0;
    advance_us(310000000LL);
    CHECK(sent_count == 0);
    expect_state("idle");
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);

    // car-off while active drops the latch entirely (continuous)
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    int popup_count_before_car_off = popup_show_count;
    car_power(false);
    expect_state("idle");
    CHECK(!precondition_display().active);
    CHECK(idle.continuous_disabled_by_car_off);
    CHECK(popup_show_count == popup_count_before_car_off);
    sent_count = 0;
    car_power(true);                            // arm notice, but do not restart
    expect_state("idle");
    CHECK(idle.continuous_disabled_by_car_off);
    CHECK(popup_show_count == popup_count_before_car_off);

    advance_us(PRECONDITION_CAR_START_DELAY_US - 40000);
    expect_state("idle");
    CHECK(idle.continuous_disabled_by_car_off);
    CHECK(popup_show_count == popup_count_before_car_off);

    tick1();
    expect_state("idle");
    CHECK(!idle.continuous_disabled_by_car_off);
    CHECK(popup_show_count == popup_count_before_car_off + 1);
    CHECK(strcmp(popup_text,
                 "ⓘ Continuous: disabled by car restart") == 0);
    car_status(0x01, CAN_BUS_0);
    advance_us(310000000LL);
    CHECK(sent_count == 0);

    // give-up with the latch on parks in MANAGED (no silent stop burst)
    toggle();
    expect_state("start-burst");
    for (int i = 0; i < 6; i++) tick1();
    expect_state("wait-starting");
    for (int r = 1; r <= 4; r++) {
        advance_until_state("start-burst", 11000000LL);
        CHECK(requested.retries == r);
        for (int i = 0; i < 6; i++) tick1();
        expect_state("wait-starting");
        CHECK(precondition_display().starting);
    }
    sent_count = 0;
    advance_until_state("managed", 11000000LL);
    CHECK(sent_count == 0);                     // no stop burst on repeating give-up
    CHECK(!precondition_display().active);             // start never confirmed: no "active"
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_BLOCK);  // MITM stays latched
}

static void run_persistent(void) {
    precondition_init();
    expect_state("idle");
    battery_temperature(7, 10);
    car_power(true);
    expect_state("idle");                       // nothing stored in flash yet

    // manual start mirrors the latch to flash
    toggle();
    expect_state("start-burst");
    CHECK(strcmp(popup_text,
                 "ⓘ Pers.: maintaining 21°C (7°C now)") == 0);
    CHECK(!fake_nvs_exists);
    fake_now += 40000;
    precondition_tick();
    CHECK(!fake_nvs_exists);                    // state-machine task never writes flash
    (void)flush_pending_settings();              // lower-priority worker mirrors the latch
    CHECK(fake_nvs_exists && fake_nvs_value == 1);
    for (int i = 0; i < 5; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);

    // car off: the enabled session rests in MANAGED, latch stays in flash
    unsigned int commits_before = fake_nvs_commit_count;
    car_power(false);
    expect_state("managed");
    CHECK(!precondition_display().active);             // parked: no active session shown
    CHECK(fake_nvs_value == 1);
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_BLOCK);   // MITM still latched
    // no nudges while the car is off
    sent_count = 0;
    car_status(0x01, CAN_BUS_0);                // arms idle, but car not ready
    advance_us(310000000LL);
    CHECK(sent_count == 0);
    expect_state("managed");

    // car back to READY: leave time for the car to finish coming up before the
    // relaunch, then show the countdown as a reminder
    sent_count = 0;
    int popup_count_before_restart = popup_show_count;
    car_power(true);
    expect_state("car-start-delay");
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);
    advance_us(PRECONDITION_CAR_START_DELAY_US - 40000);
    expect_state("car-start-delay");
    CHECK(sent_count == 0);
    tick1();
    expect_state("start-burst");
    CHECK(requested.kind == ATTEMPT_CAR_START);
    CHECK(popup_show_count == popup_count_before_restart + 1);
    CHECK(strcmp(popup_text,
                 "ⓘ Pers.: maintaining 21°C (7°C now)") == 0);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_MODIFIED);
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_start_burst_msgs(0);
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);

    // BMU stops while cold: the five-minute re-nudge re-enters REQUESTED; neither it nor the
    // relaunch above changes the mirrored latch, so neither writes flash
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    advance_until_state("start-burst", 302000000LL);
    CHECK(requested.kind == ATTEMPT_PERIODIC);
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    CHECK(fake_nvs_commit_count == commits_before);

    // toggle off from managed clears the flash latch and stops actively
    fake_now += 2000000;
    toggle();
    expect_state("stop-burst");
    CHECK(!precondition_display().active);
    CHECK(!repeating_mode_enabled());
    CHECK(strcmp(popup_text, "ⓘ Persistent: stopping") == 0);
    tick1();
    CHECK(fake_nvs_value == 0);                 // lower-priority worker flushed the clear
    for (int i = 0; i < 5; i++) tick1();
    expect_state("wait-stopped");
    car_status(0x01, CAN_BUS_0);
    expect_state("idle");
    // next car power cycle: nothing relaunches
    car_power(false);
    car_power(true);
    expect_state("idle");
}

// fresh process with the flash latch already set: a WiCAN power cycle while
// persistent preconditioning was enabled
static void run_persistent_restore(void) {
    fake_nvs_exists = true;
    fake_nvs_value = 1;
    precondition_init();
    expect_state("managed");                    // restored latch parks in MANAGED
    CHECK(requested.kind == ATTEMPT_RESTORE);
    CHECK(popup_show_count == 0);                // parked restore is not an attempt yet
    CHECK(!precondition_display().active);             // car not ready at boot: no session
    CHECK(fwd(0x0C7, CAN_BUS_0, NULL) == FWD_BLOCK);  // MITM guards the latch from boot
    // A late status report moves a restored session into ACTIVE, then its
    // idle edge returns to MANAGED without clearing the persistent latch.
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(requested.kind == ATTEMPT_BMU_RESTART);
    CHECK(requested.retries == 0);
    car_status(0x01, CAN_BUS_0);
    expect_state("managed");
    // no nudges before the car is ready
    sent_count = 0;
    advance_us(310000000LL);
    CHECK(sent_count == 0);
    expect_state("managed");
    int popup_count_before_restart = popup_show_count;
    car_power(true);
    expect_state("car-start-delay");            // first ready edge starts the delay
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_PASSTHROUGH);  // no countdown before the try
    advance_us(PRECONDITION_CAR_START_DELAY_US - 40000);
    expect_state("car-start-delay");
    CHECK(sent_count == 0);
    tick1();
    expect_state("start-burst");
    CHECK(requested.kind == ATTEMPT_CAR_START);
    CHECK(popup_show_count == popup_count_before_restart + 1);
    CHECK(strcmp(popup_text, "ⓘ Persistent: maintaining 21°C") == 0);
    CHECK(fwd(0x4E8, CAN_BUS_0, NULL) == FWD_MODIFIED);  // countdown shown
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");
    CHECK(precondition_display().active);
    CHECK(!precondition_display().starting);
    CHECK(fake_nvs_commit_count == 0);          // the restore itself never rewrites flash
}

static void run_persistent_disable_before_ready(void) {
    fake_nvs_exists = true;
    fake_nvs_value = 1;
    precondition_init();
    expect_state("managed");

    // within the debounce window after boot the toggle is swallowed
    toggle();
    expect_state("managed");
    CHECK(repeating_mode_enabled());

    fake_now += 2000000;
    toggle();
    expect_state("stop-burst");                 // disable = active stop, even before ready
    CHECK(!repeating_mode_enabled());
    tick1();
    CHECK(fake_nvs_value == 0);                 // latch clear flushed to flash
    for (int i = 0; i < 5; i++) tick1();
    expect_state("idle");                       // no status frame ever seen: no wait

    car_power(true);
    expect_state("idle");                       // disabled: ready must not relaunch
}

static void run_persistent_write_retry(void) {
    precondition_init();
    expect_state("idle");

    toggle();
    expect_state("start-burst");
    tick1();
    CHECK(fake_nvs_value == 1);

    fake_now += 2000000;
    fake_nvs_commit_failures = 1;
    toggle();
    expect_state("stop-burst");
    CHECK(!repeating_mode_enabled());
    tick1();                                    // first flush attempt fails
    CHECK(fake_nvs_commit_failures == 0);
    CHECK(fake_nvs_value == 1);                 // failed commit left flash stale

    advance_us(PERSISTENT_SETTINGS_RETRY_US - 80000);
    CHECK(fake_nvs_value == 1);                 // still inside the backoff
    advance_us(160000);
    CHECK(fake_nvs_value == 0);                 // retry landed

    car_power(true);
    expect_state("idle");                      // the stale enable cannot relaunch
}

static void run_persistent_write_retry_limit(void) {
    precondition_init();
    toggle();
    tick1();
    CHECK(fake_nvs_value == 1);

    fake_now += 2000000;
    fake_nvs_commit_failures = PERSISTENT_SETTINGS_MAX_RETRIES + 2U;
    toggle();

    // initial attempt + MAX_RETRIES retries, then the budget is spent
    advance_us((PERSISTENT_SETTINGS_MAX_RETRIES + 1U) * PERSISTENT_SETTINGS_RETRY_US);
    CHECK(mirrored_u8_settings[MIRRORED_U8_PRECONDITIONING_ENABLED].save_failures
          == PERSISTENT_SETTINGS_MAX_RETRIES + 1U);
    CHECK(fake_nvs_value == 1);                 // flash left stale
    unsigned int failures_left = fake_nvs_commit_failures;
    CHECK(failures_left == 1U);

    advance_us(2 * PERSISTENT_SETTINGS_RETRY_US);
    CHECK(fake_nvs_commit_failures == failures_left);  // no writes after the cap
    CHECK(fake_nvs_value == 1);
}

// a stored persistent latch must not leak into other modes
static void run_once_ignores_stored_latch(void) {
    fake_nvs_exists = true;
    fake_nvs_value = 1;
    precondition_init();
    car_power(true);
    expect_state("idle");                       // no relaunch in once mode
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x05, CAN_BUS_0);
    car_status(0x15, CAN_BUS_0);
    expect_state("active");                     // not managed
    CHECK(precondition_display().active);
}

// Expected strings also catch truncation in each production snprintf buffer.
static void expect_temperature_popup(const char *expected) {
    CHECK(strcmp(popup_text, expected) == 0);
    size_t code_units = 0;
    for (const unsigned char *p = (const unsigned char *)popup_text; *p; p++) {
        // These messages contain only BMP characters, one UTF-16 unit each.
        if ((*p & 0xc0) != 0x80) code_units++;
    }
    CHECK(code_units <= TRACK_POPUP_MAX_TEXT_CODE_UNITS);
}

static void run_temperature_display(void) {
    precondition_init();
    int previous = -1000;
    for (int c = INT8_MIN; c <= INT8_MAX; c++) {
        cfg_fahrenheit = false;
        CHECK(display_temperature(c) == c);
        char text[TEMPERATURE_TEXT_SIZE];
        char expected[32];
        snprintf(expected, sizeof(expected), "%d°C", c);
        CHECK(format_temperature(c, text) == text);
        CHECK(strcmp(text, expected) == 0);
        cfg_fahrenheit = true;
        int f = display_temperature(c);
        // Compare in fifths of a degree against the exact conversion.
        CHECK(abs(5 * f - (9 * c + 160)) <= 2);
        if (c != INT8_MIN) CHECK(f - previous == 1 || f - previous == 2);
        previous = f;
        snprintf(expected, sizeof(expected), "%d°F", f);
        CHECK(strcmp(format_temperature(c, text), expected) == 0);
    }
    CHECK(display_temperature(-40) == -40);
    CHECK(display_temperature(-18) == 0);
    CHECK(display_temperature(0) == 32);
    CHECK(display_temperature(21) == 70);
    CHECK(display_temperature(37) == 99);
    CHECK(display_temperature(38) == 100);

    // Exercise every formatter across the full input range in both units,
    // independently finding the nearest integer for the expected message.
    char expected[128];
    for (int fahrenheit = 0; fahrenheit <= 1; fahrenheit++) {
        cfg_fahrenheit = fahrenheit;
        const char *unit = fahrenheit ? "°F" : "°C";
        int target = fahrenheit ? 70 : 21;
        show_once_blocker_notice(PRECONDITION_BLOCK_BATTERY_WARM);
        snprintf(expected, sizeof(expected), "‼ Once: temp too high: ≥ %d%s", target, unit);
        expect_temperature_popup(expected);
        show_stopping_notice(STOP_REASON_TEMPERATURE_REACHED);
        snprintf(expected, sizeof(expected), "ⓘ Once: stopping (reached %d%s)", target, unit);
        expect_temperature_popup(expected);
        requested.kind = ATTEMPT_MANUAL;
        show_request_started_notice();
        expect_temperature_popup("ⓘ Once: starting");

        for (int mode = CONTINUOUS; mode <= PERSISTENT; mode++) {
            precon_config.mode = mode;
            show_repeating_maintaining_notice();
            snprintf(expected, sizeof(expected), "ⓘ %s: maintaining %d%s",
                     mode == PERSISTENT ? "Persistent" : "Continuous", target, unit);
            expect_temperature_popup(expected);
        }
        for (int c = INT8_MIN; c <= INT8_MAX; c++) {
            int value = c;
            if (fahrenheit) {
                value = -200;
                for (int candidate = -199; candidate <= 261; candidate++) {
                    if (abs(candidate * 5 - (9 * c + 160)) < abs(value * 5 - (9 * c + 160))) {
                        value = candidate;
                    }
                }
            }
            egmp_temperature_t sample = {.min_c = c, .max_c = c};
            xQueueOverwrite(battery_temperature_queue, &sample);
            precon_config.mode = ONCE;
            show_once_blocker_notice(PRECONDITION_BLOCK_BATTERY_WARM);
            snprintf(expected, sizeof(expected), "‼ Once: temp too high: %d%s ≥ %d%s", value, unit, target, unit);
            expect_temperature_popup(expected);
            show_request_started_notice();
            snprintf(expected, sizeof(expected), "ⓘ Once: starting (%d%s now)", value, unit);
            expect_temperature_popup(expected);
            for (int mode = CONTINUOUS; mode <= PERSISTENT; mode++) {
                precon_config.mode = mode;
                show_repeating_maintaining_notice();
                snprintf(expected, sizeof(expected), "ⓘ %s: maintaining %d%s (%d%s now)",
                         mode == PERSISTENT ? "Pers." : "Cont.", target, unit, value, unit);
                expect_temperature_popup(expected);
            }
        }
        precon_config.mode = ONCE;
        egmp_temperature_t discarded;
        xQueueReceive(battery_temperature_queue, &discarded, 0);
    }
}

static void run_fahrenheit_cutoff(void) {
    cfg_fahrenheit = true;
    run_battery_temperature_cutoff();
}

static void run_fahrenheit_automatic_cutoff(void) {
    cfg_fahrenheit = true;
    run_automatic_temperature_cutoff();
}

static void run_utility_mode(void) {
    precondition_init();
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAR_BUS);
    expect_state("active");
    sent_count = 0;
    int notices = popup_show_count;

    twai_message_t utility = {
        .identifier = 0x0C7,
        .data_length_code = 8,
        .data = {[2] = 0x80, [3] = 0xE0, [4] = 0x07},
    };

    // Only a complete utility request from the head unit can cancel a session.
    // On a two-bus board a copy on the car bus is not the head unit's command.
    // With CAN_BUS_COUNT == 1 the head unit shares the car bus, so there is no
    // wrong bus to probe and the check is skipped.
#if CAN_BUS_COUNT > 1
    precondition_can_rx_hook(&utility, CAR_BUS);
    expect_state("active");
#endif
    twai_message_t invalid = utility;
    invalid.data_length_code = 4;
    precondition_can_rx_hook(&invalid, HEAD_UNIT_BUS);
    expect_state("active");
    invalid = utility;
    invalid.data[2] = 0;
    precondition_can_rx_hook(&invalid, HEAD_UNIT_BUS);
    expect_state("active");
    CHECK(!platform.car_in_utility);
    CHECK(popup_show_count == notices);

    precondition_can_rx_hook(&utility, HEAD_UNIT_BUS);
    expect_state(cfg_mode == ONCE ? "idle" : "managed");
    CHECK(platform.car_in_utility);
    CHECK(precon_blockers & PRECONDITION_BLOCK_UTILITY_MODE);
    CHECK(precondition_display().requested == repeating_mode());
    if (cfg_mode == ONCE) {
        CHECK(popup_show_count == notices + 1);
        CHECK(strcmp(popup_text, "ⓘ Once: utility mode stopped precon.") == 0);
    } else {
        CHECK(repeating_mode_enabled());
        CHECK(popup_show_count == notices + 1);
        const char *expected = cfg_mode == PERSISTENT
                             ? "⚠ Persistent: blocked by utility mode"
                             : "⚠ Continuous: blocked by utility mode";
        CHECK(strcmp(popup_text, expected) == 0);
    }
    twai_message_t forwarded = utility;
    CHECK(precondition_fwd_hook(&forwarded, CAR_BUS) == FWD_PASSTHROUGH);
    CHECK(memcmp(forwarded.data, utility.data, sizeof(utility.data)) == 0);

    // Repeated requests are silent, and utility mode sends no start/stop bursts.
    notices = popup_show_count;
    precondition_can_rx_hook(&utility, HEAD_UNIT_BUS);
    CHECK(popup_show_count == notices);
    advance_us(REPEATING_MODE_RETRY_INTERVAL_US + 1000000);
    expect_state(cfg_mode == ONCE ? "idle" : "managed");
    CHECK(sent_count == 0);
    CHECK(popup_show_count == notices);

    if (cfg_mode == ONCE) {
        // A blocked manual start keeps its own notice and skips cleanup traffic.
        toggle();
        expect_state("idle");
        CHECK(popup_show_count == notices + 1);
        CHECK(strcmp(popup_text, "‼ Once: can't start in utility mode") == 0);
        advance_us(PRECONDITION_RETRY_US + 1000000);
        CHECK(sent_count == 0);
    }

    // After a power cycle, ordinary starts and user-requested stops still burst.
    car_power(false);
    CHECK(!platform.car_in_utility);
    CHECK(!(precon_blockers & PRECONDITION_BLOCK_UTILITY_MODE));
    car_power(true);
    if (cfg_mode == PERSISTENT) {
        advance_until_state("start-burst", PRECONDITION_CAR_START_DELAY_US + 1000000);
    } else {
        toggle();
    }
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_start_burst_msgs(0);
    fake_now += 2000000;
    toggle();
    expect_state("stop-burst");
    sent_count = 0;
    for (int i = 0; i < 6; i++) tick1();
    CHECK(sent_count == 6);
    check_stop_burst_msgs(0);
}

static void run_utility_mode_disable(void) {
    precondition_init();
    car_power(true);
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAR_BUS);
    expect_state("active");

    uint8_t utility[8] = {[2] = 0x80, [3] = 0xE0, [4] = 0x07};
    rx_frame(0x0C7, utility, HEAD_UNIT_BUS);
    expect_state("managed");
    fake_now += 2000000;
    sent_count = 0;
    int notices = popup_show_count;

    // Disabling the session must leave utility mode alone, including on retries.
    toggle();
    expect_state("idle");
    CHECK(!repeating_mode_enabled());
    CHECK(!precondition_display().requested);
    CHECK(popup_show_count == notices + 1);
    CHECK(precon_blockers & PRECONDITION_BLOCK_UTILITY_MODE);
    advance_us(PRECONDITION_RETRY_US + 1000000);
    CHECK(sent_count == 0);
}

static void run_utility_mode_without_ready(void) {
    precondition_init();
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAR_BUS);
    expect_state("active");
    fake_now += 2000000;
    sent_count = 0;

    twai_message_t utility = {
        .identifier = 0x0C7,
        .data_length_code = 8,
        .data = {[2] = 0x80, [3] = 0xE0, [4] = 0x07},
    };
    precondition_can_rx_hook(&utility, HEAD_UNIT_BUS);
    expect_state(cfg_mode == ONCE ? "idle" : "managed");
    CHECK(!ready_status_available());
    CHECK(platform.car_in_utility);
    CHECK(!(precon_blockers & PRECONDITION_BLOCK_UTILITY_MODE));
    twai_message_t forwarded = utility;
    CHECK(precondition_fwd_hook(&forwarded, CAR_BUS) == FWD_PASSTHROUGH);
    CHECK(memcmp(forwarded.data, utility.data, sizeof(utility.data)) == 0);
    advance_us(PRECONDITION_RETRY_US + 1000000);
    CHECK(sent_count == 0);

    if (repeating_mode()) {
        toggle();
        for (int i = 0; i < 6; i++) tick1();
        car_status(0x01, CAR_BUS);
        expect_state("idle");
    }

    // A fresh manual session still blocks ordinary head-unit stop commands,
    // even though no READY edge has arrived to clear the utility latch.
    sent_count = 0;
    toggle();
    for (int i = 0; i < 6; i++) tick1();
    car_status(0x15, CAR_BUS);
    expect_state("active");
    CHECK(sent_count == 6);
    check_start_burst_msgs(0);
    CHECK(fwd(0x0C7, CAR_BUS, NULL) == FWD_BLOCK);

    // Repeated utility requests stay passable without cancelling the new session.
    precondition_can_rx_hook(&utility, HEAD_UNIT_BUS);
    expect_state("active");
    forwarded = utility;
    CHECK(precondition_fwd_hook(&forwarded, CAR_BUS) == FWD_PASSTHROUGH);
}

// Seat and body indicators from the new parser branches. Seats and the
// single-bit body frames are accepted on either bus; the frames are observed
// on I-CAN in the Ioniq 5, and the parser itself does not hard-code a bus.
static void run_status_indicators(void) {
    precondition_init();

    egmp_door_status_t door;
    CHECK(!egmp_get_door_status(&door));
    egmp_seat_status_t seats;
    CHECK(!egmp_get_seat_status(&seats));
    egmp_steering_wheel_heat_t steering;
    CHECK(!egmp_get_steering_wheel_heat(&steering));
    egmp_trunk_status_t trunk;
    CHECK(!egmp_get_trunk_status(&trunk));
    egmp_charge_port_status_t port;
    CHECK(!egmp_get_charge_port_status(&port));

    const uint8_t body[8] = {
        0x00U, 0x00U, 0x40U, 0x01U, 0x04U, 0x10U, 0x10U, 0x01U,
    };
    rx_frame(0x411U, body, CAN_BUS_0);
    CHECK(egmp_get_door_status(&door));
    CHECK(door.unlocked);
    CHECK(door.driver_open);
    CHECK(door.passenger_open);
    CHECK(door.rear_left_open);
    CHECK(door.rear_right_open);
    CHECK(door.hood_open);

    const uint8_t driver_high[1] = {0x42U};
    const uint8_t passenger_low[1] = {0x32U};
    const uint8_t rear_left_off[1] = {0x11U};
    const uint8_t rear_right_high[1] = {0x41U};
    rx_frame_len(0x496U, driver_high, 1U, CAN_BUS_0);
    rx_frame_len(0x475U, passenger_low, 1U, CAN_BUS_1);
    rx_frame_len(0x438U, rear_left_off, 1U, CAN_BUS_0);
    rx_frame_len(0x453U, rear_right_high, 1U, CAN_BUS_1);
    CHECK(egmp_get_seat_status(&seats));
    CHECK(seats.driver.valid && seats.driver.raw == 0x42U);
    CHECK(seats.driver.level == EGMP_SEAT_LEVEL_HIGH_HEAT);
    CHECK(seats.passenger.valid && seats.passenger.raw == 0x32U);
    CHECK(seats.passenger.level == EGMP_SEAT_LEVEL_LOW_HEAT);
    CHECK(seats.rear_left.valid && seats.rear_left.raw == 0x11U);
    CHECK(seats.rear_left.level == EGMP_SEAT_LEVEL_OFF);
    CHECK(seats.rear_right.valid && seats.rear_right.raw == 0x41U);
    CHECK(seats.rear_right.level == EGMP_SEAT_LEVEL_HIGH_HEAT);
    CHECK(strcmp(egmp_seat_level_name(seats.driver.level), "high heat") == 0);

    const uint8_t driver_medium[1] = {0x4EU};
    rx_frame_len(0x496U, driver_medium, 1U, CAN_BUS_0);
    CHECK(egmp_get_seat_status(&seats));
    CHECK(seats.driver.valid && seats.driver.raw == 0x4EU);
    CHECK(seats.driver.level == EGMP_SEAT_LEVEL_MEDIUM_HEAT);

    const uint8_t unknown[1] = {0x99U};
    rx_frame_len(0x496U, unknown, 1U, CAN_BUS_0);
    CHECK(egmp_get_seat_status(&seats));
    CHECK(seats.driver.valid && seats.driver.raw == 0x99U);
    CHECK(seats.driver.level == EGMP_SEAT_LEVEL_UNKNOWN);

    const uint8_t steering_on[4] = {0x00U, 0x00U, 0x00U, 0x01U};
    rx_frame_len(0x418U, steering_on, 4U, CAN_BUS_0);
    CHECK(egmp_get_steering_wheel_heat(&steering));
    CHECK(steering.on);

    const uint8_t trunk_open[4] = {0x00U, 0x00U, 0x00U, 0x01U};
    rx_frame_len(0x414U, trunk_open, 4U, CAN_BUS_0);
    CHECK(egmp_get_trunk_status(&trunk));
    CHECK(trunk.open);

    const uint8_t port_connected[8] = {
        0xFFU, 0x00U, 0x20U, 0x00U, 0x52U, 0x00U, 0x00U, 0x00U,
    };
    rx_frame(0x3AAU, port_connected, CAN_BUS_0);
    CHECK(egmp_get_charge_port_status(&port));
    CHECK(port.open);
    CHECK(!port.closed);
    const uint8_t port_unplugged[8] = {
        0xFFU, 0x00U, 0x00U, 0x00U, 0x54U, 0x00U, 0x00U, 0x00U,
    };
    rx_frame(0x3AAU, port_unplugged, CAN_BUS_0);
    CHECK(egmp_get_charge_port_status(&port));
    CHECK(!port.open);
    CHECK(port.closed);
}

// ---- suite table ----
// each suite runs in its own forked process: the config snapshot, repeating
// latch, fake NVS, and platform discovery flags all live in process statics
typedef struct {
    const char *name;
    int8_t mode;
    int8_t press;
    void (*fn)(void);
} suite_t;

static const suite_t suites[] = {
    {"temperature display rounding and popup bounds", ONCE, PRESS_SHORT, run_temperature_display},
    {"fahrenheit once cutoff", ONCE, PRESS_SHORT, run_fahrenheit_cutoff},
    {"fahrenheit continuous cutoff", CONTINUOUS, PRESS_SHORT, run_fahrenheit_automatic_cutoff},
    {"fahrenheit persistent cutoff", PERSISTENT, PRESS_SHORT, run_fahrenheit_automatic_cutoff},
    {"precondition short-press once", ONCE, PRESS_SHORT, run_short_press},
    {"precondition long-press once", ONCE, PRESS_LONG, run_long_press},
    {"precondition battery temperature cutoff", ONCE, PRESS_SHORT, run_battery_temperature_cutoff},
    {"precondition battery state of charge", ONCE, PRESS_SHORT, run_battery_soc},
    {"precondition Ioniq 6 battery frames", ONCE, PRESS_SHORT, run_ioniq6_battery_frames},
    {"precondition Ioniq 6 status frame", ONCE, PRESS_SHORT, run_ioniq6_status_frame},
    {"precondition Ioniq 6 start timeout", ONCE, PRESS_SHORT, run_ioniq6_start_timeout},
    {"precondition Ioniq 6 power status", PERSISTENT, PRESS_SHORT, run_ioniq6_power_status},
    {"precondition conditioning mode check", ONCE, PRESS_SHORT, run_conditioning_mode_check},
    {"precondition conditioning mode blocker", ONCE, PRESS_SHORT, run_conditioning_mode_blocker},
    {"precondition conditioning mode blocker repeating", CONTINUOUS, PRESS_SHORT, run_conditioning_mode_blocker_repeating},
    {"precondition car power state", ONCE, PRESS_SHORT, run_car_power_state},
    {"precondition ac charging power", ONCE, PRESS_SHORT, run_ac_charging_power},
    {"precondition dc charging power", ONCE, PRESS_SHORT, run_dc_charging_power},
    {"precondition automatic temperature cutoff", CONTINUOUS, PRESS_SHORT, run_automatic_temperature_cutoff},
    {"precondition persistent temperature cutoff", PERSISTENT, PRESS_SHORT, run_automatic_temperature_cutoff},
    {"precondition continuous cool wait", CONTINUOUS, PRESS_SHORT, run_managed_cool_wait},
    {"precondition persistent cool wait", PERSISTENT, PRESS_SHORT, run_managed_cool_wait},
    {"precondition continuous cool wait reset", CONTINUOUS, PRESS_SHORT, run_managed_cool_wait_reset},
    {"precondition persistent cool wait reset", PERSISTENT, PRESS_SHORT, run_managed_cool_wait_reset},
    {"precondition unknown temperature retries", CONTINUOUS, PRESS_SHORT, run_managed_unknown_temperature},
    {"precondition automatic SoC cutoff", CONTINUOUS, PRESS_SHORT, run_automatic_soc_cutoff},
    {"precondition continuous SoC cutoff message", CONTINUOUS, PRESS_SHORT, run_repeating_soc_cutoff_message},
    {"precondition persistent SoC cutoff message", PERSISTENT, PRESS_SHORT, run_repeating_soc_cutoff_message},
    {"precondition continuous temperature notice", CONTINUOUS, PRESS_SHORT, run_repeating_temperature_notice},
    {"precondition persistent temperature notice", PERSISTENT, PRESS_SHORT, run_repeating_temperature_notice},
    {"precondition once stopping notices", ONCE, PRESS_SHORT, run_once_stopping_notices},
    {"precondition concurrent dispatch", ONCE, PRESS_LONG, run_concurrent_dispatch},
    {"precondition continuous", CONTINUOUS, PRESS_SHORT, run_continuous},
    {"precondition persistent", PERSISTENT, PRESS_SHORT, run_persistent},
    {"precondition persistent restore", PERSISTENT, PRESS_SHORT, run_persistent_restore},
    {"precondition persistent disable before ready", PERSISTENT, PRESS_SHORT, run_persistent_disable_before_ready},
    {"precondition persistent write retry", PERSISTENT, PRESS_SHORT, run_persistent_write_retry},
    {"precondition persistent write retry limit", PERSISTENT, PRESS_SHORT, run_persistent_write_retry_limit},
    {"precondition once ignores stored latch", ONCE, PRESS_SHORT, run_once_ignores_stored_latch},
    {"precondition once utility mode", ONCE, PRESS_SHORT, run_utility_mode},
    {"precondition continuous utility mode", CONTINUOUS, PRESS_SHORT, run_utility_mode},
    {"precondition persistent utility mode", PERSISTENT, PRESS_SHORT, run_utility_mode},
    {"precondition continuous utility disable", CONTINUOUS, PRESS_SHORT, run_utility_mode_disable},
    {"precondition persistent utility disable", PERSISTENT, PRESS_SHORT, run_utility_mode_disable},
    {"precondition once utility without READY", ONCE, PRESS_SHORT, run_utility_mode_without_ready},
    {"precondition continuous utility without READY", CONTINUOUS, PRESS_SHORT, run_utility_mode_without_ready},
    {"precondition persistent utility without READY", PERSISTENT, PRESS_SHORT, run_utility_mode_without_ready},
    {"precondition seat and body status indicators", ONCE, PRESS_SHORT, run_status_indicators},
};
#define NUM_SUITES (sizeof(suites) / sizeof(suites[0]))

static int run_suite(const suite_t *s) {
    // The Makefile builds this suite for both bus counts and states which one
    // each binary is. Without this, the suite is self-consistent under either
    // value, so a stub or -D regression could quietly run the two-bus
    // configuration twice and leave the single-bus branches uncovered.
#ifdef EXPECT_CAN_BUS_COUNT
    CHECK(CAN_BUS_COUNT == EXPECT_CAN_BUS_COUNT);
#endif
    cfg_mode = s->mode;
    cfg_press = s->press;
    // Steady-state model: the car broadcasts 0x25D every 200 ms, so by the time
    // a button is pressed the battery conditioning mode is always known. Default
    // to "enabled" so the other suites exercise the plain start burst; the
    // conditioning-mode suite seeds its own reading instead.
    platform.conditioning_mode = CONDITIONING_MODE_ENABLED;
    s->fn();
    return test_report(s->name);
}

int main(int argc, char **argv) {
    // single-suite run, handy for debugging: test_precondition <substring>
    if (argc > 1) {
        for (size_t i = 0; i < NUM_SUITES; i++) {
            if (strstr(suites[i].name, argv[1]) != NULL) {
                return run_suite(&suites[i]);
            }
        }
        fprintf(stderr, "no suite matching '%s'\n", argv[1]);
        return 1;
    }
    int rc = 0;
    for (size_t i = 0; i < NUM_SUITES; i++) {
        pid_t child = fork();
        if (child < 0) {
            perror("fork");
            return 1;
        }
        if (child == 0) {
            exit(run_suite(&suites[i]));
        }
        int status = 0;
        waitpid(child, &status, 0);
        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
            rc = 1;
        }
    }
    return rc;
}
