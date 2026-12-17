#ifndef __BLE_SCAN_H__
#define __BLE_SCAN_H__

#include <stdbool.h>
#include <stdint.h>

/*
 * Runs a blocking BLE GAP scan for `ms` milliseconds. On success, stores a
 * malloc'd JSON string in `*out` (caller frees). `name` and `uuid` are optional
 * filters; either one (or both) restricts the returned devices.
 *
 * The module owns the Bluetooth controller + Bluedroid stack. It refuses to
 * start when the WiCAN GATT server is enabled (`ble_status=enable`) and the
 * button listener is not the owner (`ble_peripherals != enable`), because
 * main/ble.c owns the single GAP callback in that mode.
 */
typedef enum {
    BLE_SCAN_JSON_OK = 0,
    BLE_SCAN_JSON_BUSY,
    BLE_SCAN_JSON_ERROR,
} ble_scan_json_result_t;

ble_scan_json_result_t ble_scan_json(uint32_t ms, const char *name,
                                     const char *uuid, char **out);

bool ble_scan_stack_ready(void);

/* Bring up the controller + Bluedroid and the GAP scan callback once. */
bool ble_scan_ensure_stack(void);

/* Mark the stack down after ble_disable() tears it down (e.g. before sleep). */
void ble_scan_stack_down(void);

typedef struct {
    uint8_t bda[6];
    uint8_t addr_type;
    uint8_t evt_type;
    int rssi;
    const uint8_t *adv;
    uint8_t adv_len;
    const uint8_t *rsp;
    uint8_t rsp_len;
    const char *name;
    const char *uuid;
} ble_scan_report_t;

typedef void (*ble_scan_report_cb_t)(const ble_scan_report_t *rpt, void *ctx);

/*
 * Start an asynchronous scan (duration in seconds) and deliver every report to
 * `cb` from the Bluetooth callback context.  The observer must be quick and
 * must not call ble_scan_stop(); the owner stops the scan after its window.
 * Returns false if the stack is unavailable or another scan is already active.
 */
bool ble_scan_start(uint32_t seconds, ble_scan_report_cb_t cb, void *ctx);
void ble_scan_stop(void);

#endif
