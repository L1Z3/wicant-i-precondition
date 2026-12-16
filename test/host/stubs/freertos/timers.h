// host-test stub for freertos/timers.h: config_server's restart timer is not
// exercised in the host tests; these declarations let the handlers compile.
#pragma once

#include "freertos/FreeRTOS.h"

typedef void *TimerHandle_t;
typedef void (*TimerCallbackFunction_t)(TimerHandle_t);

TimerHandle_t xTimerCreate(const char *name, TickType_t period, UBaseType_t auto_reload,
                           void *id, TimerCallbackFunction_t callback);
BaseType_t xTimerStart(TimerHandle_t handle, TickType_t wait);
BaseType_t xTimerStop(TimerHandle_t handle, TickType_t wait);
BaseType_t xTimerDelete(TimerHandle_t handle, TickType_t wait);
