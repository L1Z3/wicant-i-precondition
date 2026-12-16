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
