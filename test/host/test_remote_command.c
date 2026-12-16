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

static void expect_ok(const char *query, uint8_t id, int16_t setpoint,
                      uint16_t options) {
    remote_command_t command = {0};
    CHECK_MSG(remote_command_parse(query, &command) == REMOTE_COMMAND_OK,
              "query '%s' failed", query);
    CHECK(command.command == id);
    CHECK(command.setpoint_tenths == setpoint);
    CHECK(command.options == options);
}

int main(void) {
    remote_command_t command = {0};
    CHECK(remote_command_parse(NULL, &command) == REMOTE_COMMAND_NO_QUERY);
    CHECK(remote_command_parse("", &command) == REMOTE_COMMAND_NO_QUERY);

    expect_error("t=22&o=0", REMOTE_COMMAND_MISSING_COMMAND);
    expect_error("t=22", REMOTE_COMMAND_MISSING_COMMAND);
    expect_error("c=", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=4", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=start", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=-1", REMOTE_COMMAND_BAD_COMMAND);
    expect_error("c=0&o=8", REMOTE_COMMAND_BAD_OPTIONS);
    expect_error("c=0&t=22.55", REMOTE_COMMAND_BAD_SETPOINT);
    expect_error("c=0&t=abc", REMOTE_COMMAND_BAD_SETPOINT);
    expect_error("c=0&t=123456789012", REMOTE_COMMAND_BAD_SETPOINT);

    expect_ok("c=0", 0, 220, 0);
    expect_ok("c=1&t=22.5&o=5", 1, 225, 5);
    expect_ok("c=2&t=21,5", 2, 215, 0);
    expect_ok("c=3&o=7", 3, 220, 7);
    expect_ok("c=1&t=13", 1, 140, 0);
    expect_ok("c=1&t=33", 1, 320, 0);
    expect_ok("x=1&c=0&t=24&o=1", 0, 240, 1);
    expect_ok("c=0&t=22.9&o=0", 0, 229, 0);

    return test_report("test_remote_command");
}
