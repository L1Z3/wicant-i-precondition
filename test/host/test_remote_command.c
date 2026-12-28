// Remote command query parser: required command, strict numeric fields, setpoint
// clamping, and the error the web handler turns into a 400.
#include <string.h>
#include "remote_command.h"
#include "support/test_support.h"

#include "remote_command.c"

static void expect_error(const char *query, remote_command_error_t expected) {
    remote_command_t command = {0};
    CHECK_MSG(remote_command_parse(query, &command) == expected,
              "query '%s' returned %d, wanted %d", query,
              (int)remote_command_parse(query, &command), (int)expected);
}

static void expect_ok_seats(const char *query, uint8_t id, int16_t setpoint,
                            uint16_t options, uint8_t driver, uint8_t passenger,
                            uint8_t rear_left, uint8_t rear_right) {
    remote_command_t command = {0};
    CHECK_MSG(remote_command_parse(query, &command) == REMOTE_COMMAND_OK,
              "query '%s' failed", query);
    CHECK(command.command == id);
    CHECK(command.setpoint_tenths == setpoint);
    CHECK(command.options == options);
    CHECK(command.driver_seat == driver);
    CHECK(command.passenger_seat == passenger);
    CHECK(command.rear_left_seat == rear_left);
    CHECK(command.rear_right_seat == rear_right);
}

static void expect_ok(const char *query, uint8_t id, int16_t setpoint,
                      uint16_t options) {
    expect_ok_seats(query, id, setpoint, options, 0, 0, 0, 0);
}

int main(void) {
    remote_command_t command = {0};
    CHECK(remote_command_parse(NULL, &command) == REMOTE_COMMAND_NO_QUERY);
    CHECK(remote_command_parse("", &command) == REMOTE_COMMAND_NO_QUERY);

    expect_error("t=22&o=0", REMOTE_COMMAND_MISSING_COMMAND);
    expect_error("t=22", REMOTE_COMMAND_MISSING_COMMAND);
    expect_error("c=", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=6", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=start", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=-1", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=0&o=8", REMOTE_COMMAND_BAD_OPTIONS);
    expect_error("c=0&o=3", REMOTE_COMMAND_BAD_OPTIONS);
    expect_error("c=0&o=5", REMOTE_COMMAND_BAD_OPTIONS);
    expect_error("c=0&o=7", REMOTE_COMMAND_BAD_OPTIONS);
    expect_error("c=0&t=22.55", REMOTE_COMMAND_BAD_SETPOINT);
    expect_error("c=0&t=abc", REMOTE_COMMAND_BAD_SETPOINT);
    expect_error("c=0&t=123456789012", REMOTE_COMMAND_BAD_SETPOINT);
    expect_error("c=0&s=6", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=0&s=3,0", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=0&s=6,10", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=0&s=6,8,9", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=0&s=6,8,7,0", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=0&s=6,8,6", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=0&s=", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=1&s=6,0", REMOTE_COMMAND_BAD_SEATS);
    expect_error("c=1&s=0,0,6,0", REMOTE_COMMAND_BAD_SEATS);

    expect_ok("c=0", 0, 220, 0);
    expect_ok("c=1&t=22.5&o=5", 1, 225, 5);
    expect_ok("c=2&t=21,5", 2, 215, 0);
    expect_ok("c=3&o=7", 3, 220, 7);
    expect_ok("c=4", 4, 220, 0);
    expect_ok("c=5&t=22.5&o=5", 5, 225, 5);
    expect_ok("c=1&t=13", 1, 140, 0);
    expect_ok("c=1&t=33", 1, 320, 0);
    expect_ok("x=1&c=0&t=24&o=1", 0, 240, 1);
    expect_ok("c=0&t=22.9&o=0", 0, 229, 0);
    expect_ok("c=0&o=2", 0, 220, 2);
    expect_ok("c=0&o=4", 0, 220, 4);
    expect_ok_seats("c=0&s=6,8", 0, 220, 0, 6, 8, 0, 0);
    expect_ok_seats("c=0&s=2,0&t=23.5", 0, 235, 0, 2, 0, 0, 0);
    expect_ok_seats("c=0&s=6,8,6,8", 0, 220, 0, 6, 8, 6, 8);
    expect_ok_seats("c=0&s=0,0,2,8&o=1", 0, 220, 1, 0, 0, 2, 8);

    return test_report("test_remote_command");
}
