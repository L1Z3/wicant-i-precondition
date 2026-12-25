// Remote command PIN: storage, hashing and the attempt counter. The web
// handler in config_server.c supplies the HTTP side; everything that decides
// whether a PIN is valid lives here so the host tests can exercise it.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define REMOTE_PIN_DEFAULT "letmeatem"
#define REMOTE_PIN_MIN_LEN 6
#define REMOTE_PIN_MAX_LEN 32

// Loads the stored salt and hash from NVS, if there is one yet.
void remote_pin_init(void);

// True until a PIN has been stored; the device refuses remote commands and
// PIN changes until then.
bool remote_pin_is_default(void);

bool remote_pin_well_formed(const char *pin);
bool remote_pin_matches(const char *pin);
esp_err_t remote_pin_set(const char *pin);

// The web handler owns the request-side messages; these are the state half.
bool remote_pin_locked_out(char *message, size_t message_len);
void remote_pin_note_failure(void);
void remote_pin_note_success(void);

// Request-side decisions with the HTTP lookup removed. The handler fetches
// X-Remote-Pin and maps these results to a status; a missing header and a
// wrong PIN are separate so only a guess counts towards the lockout.
typedef enum {
	REMOTE_PIN_AUTH_OK = 0,
	REMOTE_PIN_AUTH_DEFAULT,
	REMOTE_PIN_AUTH_MISSING,
	REMOTE_PIN_AUTH_WRONG,
} remote_pin_auth_t;

remote_pin_auth_t remote_pin_authorize(const char *header);

// A PIN change decides whether the new PIN is well formed, whether old_pin is
// the active PIN (the compiled-in default while none is stored), and whether
// the new one could be stored. The handler owns the JSON and the responses.
typedef enum {
	REMOTE_PIN_CHANGE_OK = 0,
	REMOTE_PIN_CHANGE_BAD_NEW,
	REMOTE_PIN_CHANGE_WRONG_OLD,
	REMOTE_PIN_CHANGE_STORE_FAILED,
} remote_pin_change_t;

remote_pin_change_t remote_pin_change(const char *old_pin, const char *new_pin);
