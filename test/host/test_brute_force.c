// Host tests for the shared AP/BLE brute-force rejection module.

#include "support/test_support.h"
#include "brute_force.c"

#define SEC_US 1000000LL
#define MIN_US (60LL * SEC_US)
#define HOUR_US (60LL * MIN_US)

static int cb_calls = 0;
static bool cb_last = false;

static void lockout_cb(bool locked)
{
    cb_calls++;
    cb_last = locked;
}

static void reset_test(void)
{
    fake_now = 1000LL * SEC_US;
    cb_calls = 0;
    cb_last = false;
    brute_force_init(lockout_cb);
}

static void fail_n(brute_force_source_t source, int n)
{
    for (int i = 0; i < n; i++) {
        brute_force_record_failure(source);
    }
}

static void check_lockout_duration(int64_t minutes)
{
    CHECK(brute_force_is_locked_out());
    brute_force_poll();
    CHECK(cb_calls == 1);
    CHECK(cb_last == true);

    fake_now += minutes * MIN_US - 1;
    brute_force_poll();
    CHECK(brute_force_is_locked_out());
    CHECK(cb_calls == 1);

    fake_now += 1;
    brute_force_poll();
    CHECK(!brute_force_is_locked_out());
    CHECK(cb_calls == 2);
    CHECK(cb_last == false);

    cb_calls = 0;
    cb_last = false;
}

static void test_lockout_trigger_and_escalation(void)
{
    reset_test();

    fail_n(BRUTE_FORCE_SOURCE_WIFI_AP, 4);
    CHECK(!brute_force_is_locked_out());
    CHECK(cb_calls == 0);

    brute_force_record_failure(BRUTE_FORCE_SOURCE_WIFI_AP);
    CHECK(brute_force_is_locked_out());
    CHECK(cb_calls == 0); /* callback waits for the guard poll */

    const int64_t expected_minutes[] = {10, 40, 160, 640, 1440};
    for (unsigned i = 0; i < sizeof(expected_minutes) / sizeof(expected_minutes[0]); i++) {
        fake_now += 0; /* failures already queued for the first cycle */
        if (i > 0) {
            fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
        }
        check_lockout_duration(expected_minutes[i]);
    }
}

static void test_shared_counter(void)
{
    reset_test();

    fail_n(BRUTE_FORCE_SOURCE_WIFI_AP, 2);
    CHECK(!brute_force_is_locked_out());
    fail_n(BRUTE_FORCE_SOURCE_BLE, 3);
    CHECK(brute_force_is_locked_out());
}

static void test_success_resets_count_and_level(void)
{
    reset_test();

    fail_n(BRUTE_FORCE_SOURCE_BLE, 4);
    brute_force_record_success();
    fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
    check_lockout_duration(10);

    /* Level 1 now. A success returns escalation to the 10 min base. */
    brute_force_record_success();
    fail_n(BRUTE_FORCE_SOURCE_WIFI_AP, 5);
    check_lockout_duration(10);
}

static void test_quiet_period_resets_escalation(void)
{
    reset_test();

    fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
    check_lockout_duration(10);

    /* Wait out a full quiet day after the last failure. */
    fake_now += HOUR_US * 24;
    brute_force_poll();

    fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
    check_lockout_duration(10);
}

static void test_failures_ignored_while_locked(void)
{
    reset_test();

    fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
    CHECK(brute_force_is_locked_out());

    /* Neither more failures nor a success change an active lockout. */
    fail_n(BRUTE_FORCE_SOURCE_BLE, 10);
    brute_force_record_success();

    brute_force_poll();
    CHECK(cb_calls == 1 && cb_last);

    fake_now += 10 * MIN_US;
    brute_force_poll();
    CHECK(!brute_force_is_locked_out());
    CHECK(cb_calls == 2 && !cb_last);

    cb_calls = 0;
    cb_last = false;
    /* The success during lockout was ignored, so escalation stays at 40 min. */
    fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
    check_lockout_duration(40);
}

static void test_suspend_abandons_state(void)
{
    reset_test();

    fail_n(BRUTE_FORCE_SOURCE_BLE, 4);
    brute_force_suspend();
    fail_n(BRUTE_FORCE_SOURCE_BLE, 5);
    brute_force_poll();

    CHECK(!brute_force_is_locked_out());
    CHECK(cb_calls == 0);
}

int main(void)
{
    test_lockout_trigger_and_escalation();
    test_shared_counter();
    test_success_resets_count_and_level();
    test_quiet_period_resets_escalation();
    test_failures_ignored_while_locked();
    test_suspend_abandons_state();
    return test_report("test_brute_force");
}
