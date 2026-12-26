// sleep_policy_setup(): which settings follow the buses (Smart Sleep only).
// sleep_policy_decide(): when sleep_mode.c wants the board asleep or awake.
// Every combination of mode, bus sleep, battery, car-on pin, READY and bus
// activity is checked against the rules written out below. Also
// sleep_policy_polling_allowed(), which gates AutoPID, and sleep_policy_timer_us().
#include <stdbool.h>
#include <stdint.h>
#include "test_support.h"
#include "sleep_policy.h"

#define SLEEP_VOLT 13.1f

static const float volts[] = { 12.5f, SLEEP_VOLT, 14.2f };

// the rules, restated
static sleep_decision_t expected(uint8_t mode, bool bus_sleep, float vbatt, bool pin, bool ready,
                                 bool idle)
{
    sleep_decision_t d = { false, false };
    if (mode != 1 && mode != 2) {
        return d;
    }
    if (bus_sleep) {
        // buses only: voltage and READY ignored
        d.sleep = idle && !pin;
        d.wake = !idle || pin;
    } else if (mode == 1) {
        d.sleep = vbatt < SLEEP_VOLT;
        d.wake = vbatt > SLEEP_VOLT;
    } else {
        d.sleep = vbatt < SLEEP_VOLT && !pin && !ready;
        d.wake = vbatt > SLEEP_VOLT || pin || ready;
    }
    return d;
}

int main(void) {
    for (uint8_t mode = 0; mode <= 3; mode++) {
        for (int bs = 0; bs < 2; bs++) {
            for (size_t v = 0; v < sizeof(volts) / sizeof(volts[0]); v++) {
                for (int pin = 0; pin < 2; pin++) {
                    for (int ready = 0; ready < 2; ready++) {
                        for (int idle = 0; idle < 2; idle++) {
                            sleep_decision_t got = sleep_policy_decide(
                                mode, bs, volts[v], SLEEP_VOLT, pin, ready, idle);
                            sleep_decision_t want = expected(mode, bs, volts[v], pin, ready,
                                                             idle);
                            CHECK_MSG(got.sleep == want.sleep && got.wake == want.wake,
                                      "mode %u bus_sleep %d vbatt %.1f pin %d ready %d idle %d:"
                                      " got sleep %d wake %d",
                                      mode, bs, volts[v], pin, ready, idle, got.sleep,
                                      got.wake);
                            // never both
                            CHECK(!(got.sleep && got.wake));
                        }
                    }
                }
            }
        }
    }

    // Only Smart Sleep follows the buses, and only where they can wake the
    // board; elsewhere it's car-off sleep. The other settings never do.
    for (uint8_t config = 0; config <= 4; config++) {
        for (int follow = 0; follow < 2; follow++) {
            sleep_setup_t s = sleep_policy_setup(config, follow);
            uint8_t want_mode = (config == SLEEP_CONFIG_LOW_VOLT || config == SLEEP_CONFIG_CAR_OFF)
                                    ? config
                                    : (config == SLEEP_CONFIG_SMART ? SLEEP_CONFIG_CAR_OFF : 0);
            bool want_bus = config == SLEEP_CONFIG_SMART && follow;
            CHECK_MSG(s.mode == want_mode && s.bus_sleep == want_bus,
                      "config %u can_follow_buses %d: got mode %u bus_sleep %d", config, follow,
                      s.mode, s.bus_sleep);
        }
    }
    // Smart Sleep parks and turns BLE off on every pass, the others once
    CHECK(sleep_policy_park_now(false, true));
    CHECK(!sleep_policy_park_now(false, false));
    CHECK(sleep_policy_park_now(true, false));
    CHECK(sleep_policy_park_now(true, true));

    // The Sleep After countdown: Smart Sleep doesn't wait for it
    CHECK(sleep_policy_countdown_done(true, 0, 120000000ULL));
    CHECK(!sleep_policy_countdown_done(false, 60000000LL, 120000000ULL));
    CHECK(sleep_policy_countdown_done(false, 120000001LL, 120000000ULL));

    // the cases this exists for, spelled out
    // Bluelink: car off, battery low, the head unit wakes the network
    sleep_decision_t d = sleep_policy_decide(2, true, 12.4f, SLEEP_VOLT, false, false, false);
    CHECK(!d.sleep && d.wake);
    // car's network asleep: sleep, whatever the battery reads
    d = sleep_policy_decide(2, true, 14.4f, SLEEP_VOLT, false, false, true);
    CHECK(d.sleep && !d.wake);
    // a READY that went stale on quiet buses doesn't hold the board awake
    d = sleep_policy_decide(2, true, 12.4f, SLEEP_VOLT, false, true, true);
    CHECK(d.sleep);
    // the car-on wire still does
    d = sleep_policy_decide(1, true, 12.4f, SLEEP_VOLT, true, false, true);
    CHECK(!d.sleep && d.wake);
    // without bus sleep, car-off sleep is unchanged: READY holds it awake
    d = sleep_policy_decide(2, false, 12.4f, SLEEP_VOLT, false, true, true);
    CHECK(!d.sleep && d.wake);
    // exactly at the threshold, neither (keeps the state)
    d = sleep_policy_decide(1, false, SLEEP_VOLT, SLEEP_VOLT, false, false, true);
    CHECK(!d.sleep && !d.wake);
    // sleep off
    d = sleep_policy_decide(0, true, 12.4f, SLEEP_VOLT, false, false, true);
    CHECK(!d.sleep && !d.wake);

    // AutoPID: free unless bus sleep, then only with the car-on wire or a
    // battery being charged, and never while the buses are parked
    static const float poll_volts[] = { 12.0f, 12.6f, SLEEP_CHARGING_V, 13.3f, 14.2f };
    for (int bs = 0; bs < 2; bs++) {
        for (size_t v = 0; v < sizeof(poll_volts) / sizeof(poll_volts[0]); v++) {
            for (int pin = 0; pin < 2; pin++) {
                for (int parked = 0; parked < 2; parked++) {
                    bool want = !bs || (!parked && (pin || poll_volts[v] > SLEEP_CHARGING_V));
                    CHECK_MSG(sleep_policy_polling_allowed(bs, poll_volts[v], pin, parked) == want,
                              "bus_sleep %d vbatt %.1f pin %d parked %d", bs, poll_volts[v], pin,
                              parked);
                }
            }
        }
    }
    // car off, battery resting: paused, even with a low sleep voltage set
    CHECK(!sleep_policy_polling_allowed(true, 12.6f, false, false));
    // charging: polls
    CHECK(sleep_policy_polling_allowed(true, 14.3f, false, false));
    // charging, but parked: paused
    CHECK(!sleep_policy_polling_allowed(true, 14.3f, false, true));
    // other modes: as before, parked or not
    CHECK(sleep_policy_polling_allowed(false, 12.6f, false, true));

    // In bus sleep only the buses and the car-on wire count: sweep the battery,
    // the sleep voltage and READY, and the decision must never move
    for (int pin = 0; pin < 2; pin++) {
        for (int idle = 0; idle < 2; idle++) {
            sleep_decision_t ref = sleep_policy_decide(2, true, 12.0f, 13.1f, pin, false, idle);
            for (float sv = 12.0f; sv <= 15.0f; sv += 0.5f) {
                for (float vb = 10.0f; vb <= 15.5f; vb += 0.25f) {
                    for (int ready = 0; ready < 2; ready++) {
                        sleep_decision_t got = sleep_policy_decide(2, true, vb, sv, pin, ready,
                                                                   idle);
                        CHECK_MSG(got.sleep == ref.sleep && got.wake == ref.wake,
                                  "pin %d idle %d: vbatt %.2f sleep_volt %.1f ready %d moved it",
                                  pin, idle, vb, sv, ready);
                    }
                }
            }
        }
    }

    // Timer wake: long only in bus sleep with bus 0 able to wake the board.
    // Never the long one while bus 0 is stuck, or its release goes unseen.
    for (int bs = 0; bs < 2; bs++) {
        CHECK(sleep_policy_timer_us(bs, true) == SLEEP_TIMER_US);
    }
    CHECK(sleep_policy_timer_us(true, false) == SLEEP_BUS_TIMER_US);
    CHECK(sleep_policy_timer_us(true, true) == SLEEP_TIMER_US);
    CHECK(sleep_policy_timer_us(false, false) == SLEEP_TIMER_US);
    CHECK(sleep_policy_timer_us(false, true) == SLEEP_TIMER_US);
    CHECK(SLEEP_TIMER_US == 2000000ULL);
    CHECK(SLEEP_BUS_TIMER_US == 60000000ULL);

    // Web/TCP/UDP activity holds sleep off for 60 s, and an OTA upload holds
    // it off regardless. Ticks may wrap.
    CHECK(!sleep_policy_activity_busy(1000, 0, false, false));
    CHECK(sleep_policy_activity_busy(1000, 0, false, true));
    CHECK(sleep_policy_activity_busy(1000, 1000, true, false));
    CHECK(sleep_policy_activity_busy(1000 + SLEEP_ACTIVITY_TIMEOUT_MS - 1, 1000, true, false));
    CHECK(!sleep_policy_activity_busy(1000 + SLEEP_ACTIVITY_TIMEOUT_MS, 1000, true, false));
    CHECK(sleep_policy_activity_busy(1000, 0xFFFFFFFFu - 1000, true, false));
    CHECK(!sleep_policy_activity_busy(0xFFFFFFFFu - 1000 + SLEEP_ACTIVITY_TIMEOUT_MS,
                                      0xFFFFFFFFu - 1000, true, false));
    CHECK(SLEEP_ACTIVITY_TIMEOUT_MS == 60000u);

    return test_report("sleep policy");
}
