#pragma once

#include <stdbool.h>
#include <stdint.h>

// Parsed remote command request, from the ?c=&t=&o=&s= query string.
typedef struct {
    uint8_t command;
    // Clamped to CLIMATE_SETPOINT_MIN_TENTHS..CLIMATE_SETPOINT_MAX_TENTHS.
    int16_t setpoint_tenths;
    uint16_t options;
    // 0x4A2 seat levels; 0 means no change. Front and rear pairs each occupy
    // one nibble in D5/D6, with the rear pair only supporting off/low/high.
    uint8_t driver_seat;
    uint8_t passenger_seat;
    uint8_t rear_left_seat;
    uint8_t rear_right_seat;
    // Test-only replay switches from x= (CLIMATE_TEST_* in climate.h).
    uint8_t test_flags;
} remote_command_t;

typedef enum {
    REMOTE_COMMAND_OK = 0,
    REMOTE_COMMAND_NO_QUERY,
    REMOTE_COMMAND_MISSING_COMMAND,
    REMOTE_COMMAND_BAD_COMMAND,
    REMOTE_COMMAND_BAD_SETPOINT,
    REMOTE_COMMAND_BAD_OPTIONS,
    REMOTE_COMMAND_BAD_SEATS,
    REMOTE_COMMAND_BAD_TEST_FLAGS,
} remote_command_error_t;

// Parse a URL query string (without the leading '?') into a remote command.
// The command is required; the setpoint and options default when absent.
remote_command_error_t remote_command_parse(const char *query,
                                            remote_command_t *out);
