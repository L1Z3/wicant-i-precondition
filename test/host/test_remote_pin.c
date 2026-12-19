// Remote command PIN: default state, storage failure ordering, persistence,
// matching, and the three-attempt lockout.
#include <stdio.h>
#include <string.h>

#include "support/test_support.h"
#include "remote_pin.h"

#include "remote_pin.c"

static void clear_strings(void) {
    memset(fake_nvs_string_key, 0, sizeof(fake_nvs_string_key));
    memset(fake_nvs_string_value, 0, sizeof(fake_nvs_string_value));
}

static unsigned random_counter;
void esp_fill_random(void *buf, size_t len) {
    for (size_t i = 0; i < len; i++) {
        ((unsigned char *)buf)[i] = (unsigned char)(random_counter++);
    }
}

int main(void) {
    char message[96];

    clear_strings();
    remote_pin_init();
    CHECK(remote_pin_is_default());
    CHECK(!remote_pin_matches(REMOTE_PIN_DEFAULT));
    CHECK(!remote_pin_matches(NULL));
    CHECK(remote_pin_locked_out(message, sizeof(message)) == false);
    CHECK(remote_pin_authorize(NULL) == REMOTE_PIN_AUTH_DEFAULT);
    CHECK(remote_pin_authorize("anything") == REMOTE_PIN_AUTH_DEFAULT);
    CHECK(remote_pin_change(REMOTE_PIN_DEFAULT, "12345") == REMOTE_PIN_CHANGE_BAD_NEW);
    CHECK(remote_pin_change("wrong", "123456") == REMOTE_PIN_CHANGE_WRONG_OLD);
    remote_pin_note_success();

    CHECK(!remote_pin_well_formed(NULL));
    CHECK(!remote_pin_well_formed("12345"));
    CHECK(remote_pin_well_formed("123456"));
    CHECK(remote_pin_well_formed("12345678901234567890123456789012"));
    CHECK(!remote_pin_well_formed("123456789012345678901234567890123"));
    CHECK(!remote_pin_well_formed("abc def"));
    CHECK(!remote_pin_well_formed("abc\ndef"));
    CHECK(remote_pin_set("12345") == ESP_ERR_INVALID_ARG);

    // A failed NVS write must leave the default active, not half-set a PIN.
    fake_nvs_set_str_failures = 1;
    CHECK(remote_pin_set("abcdef") != ESP_OK);
    CHECK(remote_pin_is_default());
    CHECK(!remote_pin_matches("abcdef"));

    CHECK(remote_pin_set("abcdef") == ESP_OK);
    CHECK(!remote_pin_is_default());
    CHECK(remote_pin_matches("abcdef"));
    CHECK(!remote_pin_matches("abcdeg"));
    CHECK(!remote_pin_matches(REMOTE_PIN_DEFAULT));
    CHECK(remote_pin_authorize("abcdef") == REMOTE_PIN_AUTH_OK);
    CHECK(remote_pin_authorize(NULL) == REMOTE_PIN_AUTH_MISSING);
    CHECK(remote_pin_authorize("") == REMOTE_PIN_AUTH_MISSING);
    CHECK(remote_pin_authorize("abcdeg") == REMOTE_PIN_AUTH_WRONG);
    CHECK(remote_pin_matches("abcdef"));
    remote_pin_note_success();

    // The salt and hash reload from NVS on the next boot.
    remote_pin_init();
    CHECK(!remote_pin_is_default());
    CHECK(remote_pin_matches("abcdef"));

    // A failed commit must not switch the in-memory PIN either.
    fake_nvs_commit_failures = 1;
    CHECK(remote_pin_set("ghijkl") != ESP_OK);
    CHECK(remote_pin_matches("abcdef"));
    CHECK(!remote_pin_matches("ghijkl"));

    CHECK(remote_pin_set("ghijkl") == ESP_OK);
    CHECK(remote_pin_matches("ghijkl"));
    CHECK(!remote_pin_matches("abcdef"));

    // Three wrong guesses lock everyone out for a minute.
    remote_pin_note_success();
    for (int i = 0; i < 3; i++) {
        CHECK(!remote_pin_locked_out(message, sizeof(message)));
        remote_pin_note_failure();
    }
    CHECK(remote_pin_locked_out(message, sizeof(message)));
    CHECK(strstr(message, "try again") != NULL);
    fake_now += 61LL * 1000 * 1000;
    CHECK(!remote_pin_locked_out(message, sizeof(message)));

    // A success clears the counter.
    remote_pin_note_failure();
    remote_pin_note_success();
    for (int i = 0; i < 2; i++) {
        remote_pin_note_failure();
    }
    CHECK(!remote_pin_locked_out(message, sizeof(message)));

    remote_pin_note_success();
    CHECK(remote_pin_authorize("ghijkl") == REMOTE_PIN_AUTH_OK);
    CHECK(remote_pin_authorize("wrong") == REMOTE_PIN_AUTH_WRONG);
    CHECK(remote_pin_authorize(NULL) == REMOTE_PIN_AUTH_MISSING);
    CHECK(remote_pin_matches("ghijkl"));
    remote_pin_note_success();

    // A PIN change validates the new value, checks the active PIN, and only
    // switches to the new one after it is stored.
    CHECK(remote_pin_change("ghijkl", "12345") == REMOTE_PIN_CHANGE_BAD_NEW);
    fake_nvs_set_str_failures = 1;
    CHECK(remote_pin_change("ghijkl", "mnopqr") == REMOTE_PIN_CHANGE_STORE_FAILED);
    CHECK(remote_pin_matches("ghijkl"));
    CHECK(remote_pin_change("wrong", "mnopqr") == REMOTE_PIN_CHANGE_WRONG_OLD);
    CHECK(remote_pin_matches("ghijkl"));
    CHECK(remote_pin_change("ghijkl", "mnopqr") == REMOTE_PIN_CHANGE_OK);
    CHECK(remote_pin_matches("mnopqr"));
    CHECK(!remote_pin_matches("ghijkl"));

    return test_report("test_remote_pin");
}
