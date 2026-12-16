#include "remote_pin.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"
#include "nvs.h"

#define PIN_SALT_BYTES 8
#define PIN_SALT_HEX (PIN_SALT_BYTES * 2 + 1)
#define PIN_HASH_HEX (32 * 2 + 1)
#define PIN_MAX_FAILURES 3
#define PIN_LOCKOUT_US (60LL * 1000 * 1000)

#define PIN_NS "remote_pin"
#define PIN_KEY_SALT "salt"
#define PIN_KEY_HASH "hash"

static const char *TAG = "remote_pin";

static uint32_t pin_failures;
static int64_t pin_locked_until_us;

// Read once at boot; only the settings handler writes it.
static struct {
    char salt[PIN_SALT_HEX];
    char hash[PIN_HASH_HEX];
} remote_pin_state;
static portMUX_TYPE remote_pin_lock = portMUX_INITIALIZER_UNLOCKED;

static void pin_load(void) {
    nvs_handle_t handle;

    if (nvs_open(PIN_NS, NVS_READONLY, &handle) != ESP_OK) {
        return; // nothing stored yet, so the default is active
    }
    size_t len = sizeof(remote_pin_state.salt);
    (void)nvs_get_str(handle, PIN_KEY_SALT, remote_pin_state.salt, &len);
    len = sizeof(remote_pin_state.hash);
    (void)nvs_get_str(handle, PIN_KEY_HASH, remote_pin_state.hash, &len);
    nvs_close(handle);
}

static esp_err_t pin_store(const char *salt, const char *hash) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(PIN_NS, NVS_READWRITE, &handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Remote command PIN not saved: %s", esp_err_to_name(err));
        return err;
    }
    err = nvs_set_str(handle, PIN_KEY_SALT, salt);
    if (err == ESP_OK) {
        err = nvs_set_str(handle, PIN_KEY_HASH, hash);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Remote command PIN not saved: %s", esp_err_to_name(err));
    }
    nvs_close(handle);
    return err;
}

static void sha256_hex(const char *in, char out[PIN_HASH_HEX]) {
    unsigned char digest[32];
    mbedtls_sha256_context ctx;

    mbedtls_sha256_init(&ctx);
    (void)mbedtls_sha256_starts(&ctx, 0);
    (void)mbedtls_sha256_update(&ctx, (const unsigned char *)in, strlen(in));
    (void)mbedtls_sha256_finish(&ctx, digest);
    mbedtls_sha256_free(&ctx);

    for (int i = 0; i < 32; i++) {
        snprintf(out + (i * 2), 3, "%02x", digest[i]);
    }
    out[PIN_HASH_HEX - 1] = 0;
}

void remote_pin_init(void) {
    memset(&remote_pin_state, 0, sizeof(remote_pin_state));
    pin_failures = 0;
    pin_locked_until_us = 0;
    pin_load();
}

bool remote_pin_is_default(void) {
    return remote_pin_state.hash[0] == 0 || remote_pin_state.salt[0] == 0;
}

bool remote_pin_well_formed(const char *pin) {
    if (pin == NULL) {
        return false;
    }
    size_t len = strlen(pin);

    if (len < REMOTE_PIN_MIN_LEN || len > REMOTE_PIN_MAX_LEN) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        if (pin[i] < 33 || pin[i] > 126) {
            return false;
        }
    }
    return true;
}

// Both sides are a fixed 64 characters, so the compare does not leak how much
// of the hash matched.
bool remote_pin_matches(const char *pin) {
    char salt[PIN_SALT_HEX];
    char hash[PIN_HASH_HEX];
    char want[PIN_HASH_HEX];
    char buf[PIN_SALT_HEX + REMOTE_PIN_MAX_LEN];
    uint8_t diff = 0;

    if (pin == NULL) {
        return false;
    }
    taskENTER_CRITICAL(&remote_pin_lock);
    memcpy(salt, remote_pin_state.salt, sizeof(salt));
    memcpy(hash, remote_pin_state.hash, sizeof(hash));
    taskEXIT_CRITICAL(&remote_pin_lock);
    if (salt[0] == 0 || hash[0] == 0) {
        return false;
    }
    int n = snprintf(buf, sizeof(buf), "%s%s", salt, pin);
    if (n <= 0 || (size_t)n >= sizeof(buf)) {
        return false;
    }
    sha256_hex(buf, want);
    for (size_t i = 0; i < PIN_HASH_HEX - 1; i++) {
        diff |= (uint8_t)(want[i] ^ hash[i]);
    }
    return diff == 0;
}

esp_err_t remote_pin_set(const char *pin) {
    if (!remote_pin_well_formed(pin)) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t raw[PIN_SALT_BYTES];
    char salt[PIN_SALT_HEX];
    char hash[PIN_HASH_HEX];
    char buf[PIN_SALT_HEX + REMOTE_PIN_MAX_LEN];

    esp_fill_random(raw, sizeof(raw));
    for (size_t i = 0; i < PIN_SALT_BYTES; i++) {
        snprintf(salt + (i * 2), 3, "%02x", raw[i]);
    }
    salt[PIN_SALT_HEX - 1] = 0;
    snprintf(buf, sizeof(buf), "%s%s", salt, pin);
    sha256_hex(buf, hash);
    esp_err_t err = pin_store(salt, hash);
    if (err != ESP_OK) {
        return err;
    }
    taskENTER_CRITICAL(&remote_pin_lock);
    memcpy(remote_pin_state.salt, salt, sizeof(salt));
    memcpy(remote_pin_state.hash, hash, sizeof(hash));
    taskEXIT_CRITICAL(&remote_pin_lock);
    return ESP_OK;
}

bool remote_pin_locked_out(char *message, size_t message_len) {
    int64_t now = esp_timer_get_time();

    if (pin_locked_until_us > now) {
        int seconds = (int)((pin_locked_until_us - now + 999999) / 1000000);
        snprintf(message, message_len, "Too many attempts; try again in %d s", seconds);
        return true;
    }
    pin_locked_until_us = 0;
    return false;
}

void remote_pin_note_failure(void) {
    if (++pin_failures >= PIN_MAX_FAILURES) {
        pin_failures = 0;
        pin_locked_until_us = esp_timer_get_time() + PIN_LOCKOUT_US;
        ESP_LOGW(TAG, "Too many wrong remote PINs; locked out for %d s",
                 (int)(PIN_LOCKOUT_US / 1000000));
    }
}

void remote_pin_note_success(void) {
    pin_failures = 0;
    pin_locked_until_us = 0;
}

remote_pin_auth_t remote_pin_authorize(const char *header) {
    if (remote_pin_is_default()) {
        return REMOTE_PIN_AUTH_DEFAULT;
    }
    if (header == NULL || header[0] == 0) {
        return REMOTE_PIN_AUTH_MISSING;
    }
    if (!remote_pin_matches(header)) {
        remote_pin_note_failure();
        return REMOTE_PIN_AUTH_WRONG;
    }
    remote_pin_note_success();
    return REMOTE_PIN_AUTH_OK;
}

remote_pin_change_t remote_pin_change(const char *old_pin, const char *new_pin) {
    if (!remote_pin_well_formed(new_pin)) {
        return REMOTE_PIN_CHANGE_BAD_NEW;
    }
    bool old_ok = remote_pin_is_default()
        ? (old_pin != NULL && strcmp(old_pin, REMOTE_PIN_DEFAULT) == 0)
        : remote_pin_matches(old_pin);
    if (!old_ok) {
        remote_pin_note_failure();
        return REMOTE_PIN_CHANGE_WRONG_OLD;
    }
    if (remote_pin_set(new_pin) != ESP_OK) {
        return REMOTE_PIN_CHANGE_STORE_FAILED;
    }
    remote_pin_note_success();
    return REMOTE_PIN_CHANGE_OK;
}
