#include "remote_command.h"

#include <string.h>

#include "climate.h"

// "22", "22.5" or "21,5" -> tenths of a degree, without pulling in strtod.
static bool parse_tenths(const char *text, int16_t *out) {
    if (text == NULL || text[0] < '0' || text[0] > '9') {
        return false;
    }
    int32_t whole = 0;
    int32_t frac = 0;
    bool seen_dot = false;
    bool frac_seen = false;
    for (const char *p = text; *p != '\0'; p++) {
        if (*p == '.' || *p == ',') {
            if (seen_dot) {
                return false;
            }
            seen_dot = true;
        } else if (*p >= '0' && *p <= '9') {
            if (!seen_dot) {
                whole = whole * 10 + (*p - '0');
                if (whole > 99) {
                    return false;
                }
            } else if (!frac_seen) {
                frac = *p - '0';
                frac_seen = true;
            } else {
                return false;
            }
        } else {
            return false;
        }
    }
    *out = (int16_t)(whole * 10 + frac);
    return true;
}

static bool parse_unsigned(const char *text, unsigned max, unsigned *out) {
    if (text == NULL || text[0] == '\0') {
        return false;
    }
    unsigned value = 0;
    for (const char *p = text; *p != '\0'; p++) {
        if (*p < '0' || *p > '9') {
            return false;
        }
        value = value * 10U + (unsigned)(*p - '0');
        if (value > max) {
            return false;
        }
    }
    *out = value;
    return true;
}

static bool parse_seat_level(const char *text, uint8_t *out) {
    unsigned value = 0;
    if (!parse_unsigned(text, CLIMATE_SEAT_HIGH_HEAT, &value)) {
        return false;
    }
    if (value != CLIMATE_SEAT_NO_CHANGE
            && value != CLIMATE_SEAT_OFF
            && value != CLIMATE_SEAT_LOW_HEAT
            && value != CLIMATE_SEAT_MEDIUM_HEAT
            && value != CLIMATE_SEAT_HIGH_HEAT) {
        return false;
    }
    *out = (uint8_t)value;
    return true;
}

// "s=6,8" carries the driver and passenger seat levels. Both sides are
// required when the key is present; the UI always sends both.
static bool parse_seats(const char *text, uint8_t *driver, uint8_t *passenger) {
    const char *comma = strchr(text, ',');
    if (comma == NULL) {
        return false;
    }
    char left[4];
    char right[4];
    const size_t left_len = (size_t)(comma - text);
    const size_t right_len = strlen(comma + 1);
    if (left_len == 0U || left_len >= sizeof(left)
            || right_len == 0U || right_len >= sizeof(right)) {
        return false;
    }
    memcpy(left, text, left_len);
    left[left_len] = '\0';
    memcpy(right, comma + 1, right_len + 1U);
    return parse_seat_level(left, driver)
        && parse_seat_level(right, passenger);
}

typedef enum {
    QUERY_MISSING = 0,
    QUERY_FOUND,
    QUERY_TOO_LONG,
} query_result_t;

// Return the first value for key in a query string, without URL-decoding:
// the remote command only accepts digits, '.', ',' and single characters, so
// the query the UI sends never needs decoding.
static query_result_t query_value(const char *query, const char *key,
                                  const char *end, char *out, size_t out_len) {
    const size_t key_len = strlen(key);
    const char *p = query;
    while (p < end) {
        const char *amp = memchr(p, '&', (size_t)(end - p));
        const char *item_end = amp != NULL ? amp : end;
        if ((size_t)(item_end - p) > key_len
                && strncmp(p, key, key_len) == 0 && p[key_len] == '=') {
            size_t value_len = (size_t)(item_end - (p + key_len + 1U));
            if (value_len >= out_len) {
                return QUERY_TOO_LONG;
            }
            memcpy(out, p + key_len + 1U, value_len);
            out[value_len] = '\0';
            return QUERY_FOUND;
        }
        p = item_end + (amp != NULL ? 1U : 0U);
    }
    return QUERY_MISSING;
}

remote_command_error_t remote_command_parse(const char *query,
                                            remote_command_t *out) {
    char value[12];
    unsigned command = 0;
    int16_t setpoint = (int16_t)CLIMATE_SETPOINT_DEFAULT_TENTHS;
    unsigned options = 0;
    uint8_t driver_seat = CLIMATE_SEAT_NO_CHANGE;
    uint8_t passenger_seat = CLIMATE_SEAT_NO_CHANGE;
    bool have_command = false;

    if (out == NULL) {
        return REMOTE_COMMAND_NO_QUERY;
    }
    if (query == NULL || query[0] == '\0') {
        return REMOTE_COMMAND_NO_QUERY;
    }
    const char *end = query + strlen(query);
    query_result_t result = query_value(query, "c", end, value, sizeof(value));
    if (result == QUERY_TOO_LONG) {
        return REMOTE_COMMAND_BAD_COMMAND;
    }
    if (result == QUERY_FOUND) {
        if (!parse_unsigned(value, (unsigned)CLIMATE_CMD_COUNT - 1U,
                            &command)) {
            return REMOTE_COMMAND_BAD_COMMAND;
        }
        have_command = true;
    }
    result = query_value(query, "t", end, value, sizeof(value));
    if (result == QUERY_TOO_LONG
            || (result == QUERY_FOUND && !parse_tenths(value, &setpoint))) {
        return REMOTE_COMMAND_BAD_SETPOINT;
    }
    result = query_value(query, "o", end, value, sizeof(value));
    if (result == QUERY_TOO_LONG
            || (result == QUERY_FOUND
                && !parse_unsigned(value, CLIMATE_OPTION_ALL, &options))) {
        return REMOTE_COMMAND_BAD_OPTIONS;
    }
    result = query_value(query, "s", end, value, sizeof(value));
    if (result == QUERY_TOO_LONG
            || (result == QUERY_FOUND
                && !parse_seats(value, &driver_seat, &passenger_seat))) {
        return REMOTE_COMMAND_BAD_SEATS;
    }
    if (!have_command) {
        return REMOTE_COMMAND_MISSING_COMMAND;
    }
    if ((uint8_t)command != CLIMATE_CMD_START
            && (driver_seat != CLIMATE_SEAT_NO_CHANGE
                || passenger_seat != CLIMATE_SEAT_NO_CHANGE)) {
        return REMOTE_COMMAND_BAD_SEATS;
    }

    if (setpoint < CLIMATE_SETPOINT_MIN_TENTHS) {
        setpoint = CLIMATE_SETPOINT_MIN_TENTHS;
    } else if (setpoint > CLIMATE_SETPOINT_MAX_TENTHS) {
        setpoint = CLIMATE_SETPOINT_MAX_TENTHS;
    }
    out->command = (uint8_t)command;
    out->setpoint_tenths = setpoint;
    out->options = (uint16_t)options;
    out->driver_seat = driver_seat;
    out->passenger_seat = passenger_seat;
    return REMOTE_COMMAND_OK;
}
