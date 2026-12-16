// host-test stub for freertos/FreeRTOS.h: basic types only
#pragma once
#include <stdint.h>
#include <assert.h>

typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
typedef uint32_t EventBits_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portTICK_PERIOD_MS 1
// 1 tick == 1 ms, so slcan_get_time()'s pdTICKS_TO_MS() is the identity
#define pdTICKS_TO_MS(t) ((uint32_t)(t))
#define configASSERT(x) assert(x)
#ifndef BIT0
#define BIT0 (1U << 0)
#endif
#ifndef BIT1
#define BIT1 (1U << 1)
#endif

// critical sections are no-ops in the single-threaded host tests
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define taskENTER_CRITICAL(lock) ((void)(lock))
#define taskEXIT_CRITICAL(lock) ((void)(lock))
