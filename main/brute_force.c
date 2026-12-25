/*
 * This file is part of the WiCAN project.
 *
 * Copyright (C) 2022  Meatpi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "brute_force.h"

#define BRUTE_FORCE_TAG "brute_force"
#define BRUTE_FORCE_POLL_MS 1000

static bool s_locked;
static int64_t s_locked_until_us;
static int64_t s_last_failure_us;
static uint8_t s_failures;
static uint8_t s_escalation_level;
static bool s_applied_locked;
static bool s_suspended;
static uint32_t s_generation;
static SemaphoreHandle_t s_lock;
static TaskHandle_t s_guard_task;
static brute_force_lockout_cb_t s_callback;

static const char *source_name(brute_force_source_t source)
{
    switch (source) {
    case BRUTE_FORCE_SOURCE_WIFI_AP:
        return "Wi-Fi AP";
    case BRUTE_FORCE_SOURCE_BLE:
        return "BLE";
    default:
        return "unknown";
    }
}

static uint32_t lockout_duration_ms(uint8_t level)
{
    int64_t duration = BRUTE_FORCE_BASE_LOCKOUT_MS;

    for (uint8_t i = 0; i < level && duration < BRUTE_FORCE_MAX_LOCKOUT_MS; i++) {
        duration *= 4;
    }
    if (duration > BRUTE_FORCE_MAX_LOCKOUT_MS) {
        duration = BRUTE_FORCE_MAX_LOCKOUT_MS;
    }
    return (uint32_t)duration;
}

/* A quiet period resets the failure count and escalation level. */
static void apply_quiet_decay(int64_t now)
{
    if (s_suspended || s_locked || s_last_failure_us == 0) {
        return;
    }
    if (now - s_last_failure_us >= (int64_t)BRUTE_FORCE_QUIET_RESET_MS * 1000) {
        s_failures = 0;
        s_escalation_level = 0;
        s_last_failure_us = 0;
    }
}

static void expire_lockout_if_needed(int64_t now)
{
    if (s_locked && now >= s_locked_until_us) {
        s_locked = false;
        s_locked_until_us = 0;
        ESP_LOGW(BRUTE_FORCE_TAG, "lockout expired");
    }
}

static void guard_task(void *arg)
{
    (void)arg;

    while (1) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(BRUTE_FORCE_POLL_MS));
        brute_force_poll();
    }
}

void brute_force_init(brute_force_lockout_cb_t callback)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_callback = callback;
    s_locked = false;
    s_locked_until_us = 0;
    s_last_failure_us = 0;
    s_failures = 0;
    s_escalation_level = 0;
    s_applied_locked = false;
    s_suspended = false;
    s_generation++;
    xSemaphoreGive(s_lock);

    if (s_guard_task == NULL) {
        xTaskCreate(guard_task, "brute_force", 3072, NULL, 5, &s_guard_task);
    }
}

void brute_force_record_failure(brute_force_source_t source)
{
    bool notify = false;

    if (s_lock == NULL) {
        return;
    }

    int64_t now = esp_timer_get_time();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_suspended) {
        expire_lockout_if_needed(now);
        apply_quiet_decay(now);

        if (!s_locked) {
            s_failures++;
            s_last_failure_us = now;
            if (s_failures >= BRUTE_FORCE_MAX_FAILURES) {
                uint32_t duration = lockout_duration_ms(s_escalation_level);
                s_failures = 0;
                s_locked = true;
                s_locked_until_us = now + (int64_t)duration * 1000;
                if (s_escalation_level < 15) {
                    s_escalation_level++;
                }
                ESP_LOGW(BRUTE_FORCE_TAG,
                         "%s failed auth, locking AP and BLE for %lu s (level %u)",
                         source_name(source), (unsigned long)(duration / 1000),
                         (unsigned)s_escalation_level);
                notify = true;
            } else {
                ESP_LOGW(BRUTE_FORCE_TAG, "%s failed auth %u/%u",
                         source_name(source), (unsigned)s_failures,
                         (unsigned)BRUTE_FORCE_MAX_FAILURES);
            }
        }
    }
    TaskHandle_t guard = s_guard_task;
    xSemaphoreGive(s_lock);

    if (notify && guard != NULL) {
        xTaskNotifyGive(guard);
    }
}

void brute_force_record_success(void)
{
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_suspended && !s_locked) {
        s_failures = 0;
        s_escalation_level = 0;
        s_last_failure_us = 0;
    }
    xSemaphoreGive(s_lock);
}

bool brute_force_is_locked_out(void)
{
    bool locked = false;

    if (s_lock == NULL) {
        return false;
    }

    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_suspended) {
        expire_lockout_if_needed(now);
        apply_quiet_decay(now);
        locked = s_locked;
    }
    xSemaphoreGive(s_lock);

    return locked;
}

void brute_force_poll(void)
{
    if (s_lock == NULL) {
        return;
    }

    int64_t now = esp_timer_get_time();
    bool changed;
    bool desired;
    bool suspended;
    uint32_t generation;
    brute_force_lockout_cb_t callback;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_suspended) {
        expire_lockout_if_needed(now);
        apply_quiet_decay(now);
    }
    desired = s_locked;
    changed = desired != s_applied_locked;
    if (changed) {
        s_applied_locked = desired;
    }
    suspended = s_suspended;
    generation = s_generation;
    callback = s_callback;
    xSemaphoreGive(s_lock);

    if (!changed || suspended || callback == NULL) {
        return;
    }

    /* Drop the callback if a suspend/init raced with us. */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool still_valid = !s_suspended && s_generation == generation;
    xSemaphoreGive(s_lock);

    if (still_valid) {
        callback(desired);
    }
}

void brute_force_suspend(void)
{
    if (s_lock == NULL) {
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_suspended = true;
    s_locked = false;
    s_locked_until_us = 0;
    s_last_failure_us = 0;
    s_failures = 0;
    s_escalation_level = 0;
    s_applied_locked = false;
    s_generation++;
    xSemaphoreGive(s_lock);
}
