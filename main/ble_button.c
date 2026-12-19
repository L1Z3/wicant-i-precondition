#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gattc_api.h"
#include "esp_gatt_defs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "cJSON.h"

#include "ble_button.h"
#include "ble_scan.h"
#include "config_server.h"
#include "precondition.h"

#define TAG "BLE_BUTTON"

#define BUTTON_APP_ID 0
#define BUTTON_SVC_UUID 0xFFE0
#define BUTTON_SVC_UUID_ALT 0xFFE3
#define BUTTON_SVC_UUID_FULL "0000ffe0-0000-1000-8000-00805f9b34fb"
#define BUTTON_SVC_UUID_ALT_FULL "0000ffe3-0000-1000-8000-00805f9b34fb"
#define SCAN_SECONDS 6
#define MAX_NOTIFY_CHARS 8
#define NOTIFY_DEBOUNCE_US (1500 * 1000)
#define NOTIFY_SETTLE_US (2500 * 1000)
#define PAIR_TIMEOUT_US (30 * 1000 * 1000)
#define RECONNECT_DELAY_MS 3000
#define GATTC_QUEUE_DEPTH 64
#define NOTIFY_DATA_MAX 20
/* The iTAG advertises continuously even when untouched, and the advertisement
 * is byte-identical for idle and pressed.  A press is only visible as a GATT
 * notification on 0xFFE1 (value 0x01).  Keep a connection open and trigger on
 * that notification; reconnect on the periodic disconnects. */
#define NVS_NAMESPACE "ble_btn"
#define NVS_KEY_BDA "bda"
#define NVS_KEY_TYPE "bda_type"

typedef struct {
    uint8_t bda[6];
    uint8_t addr_type;
    char name[32];
    char uuid[160];
} found_dev_t;

typedef struct {
    uint16_t handle;
    bool indicate;
} notify_char_t;

/* GATTC callbacks run in the Bluetooth task.  Copy each event into this
 * message and let button_task apply it; no state is changed in the callback.
 * The same queue carries the HTTP control actions, so they are applied by the
 * task in order with the link events instead of racing the task from HTTP. */
enum {
    BUTTON_MSG_GATTC = 0,
    BUTTON_MSG_LEARN,
    BUTTON_MSG_CANCEL,
    BUTTON_MSG_FORGET,
};

typedef struct {
    uint8_t kind;
    esp_gattc_cb_event_t event;
    esp_gatt_if_t gattc_if;
    esp_ble_gattc_cb_param_t param;
    uint8_t notify_data[NOTIFY_DATA_MAX];
    uint16_t notify_len;
} gattc_msg_t;

static TaskHandle_t s_task;
static SemaphoreHandle_t s_stopped;
static SemaphoreHandle_t s_cmd_done;
static SemaphoreHandle_t s_cmd_lock;
static QueueHandle_t s_gattc_queue;
static bool s_started;
static volatile bool s_stop_req;
static volatile bool s_disconnect_req;
static volatile bool s_learning;
static bool s_registered;
static bool s_connected;
static bool s_connecting;
/* A peer disconnect generates DISCONNECT_EVT then CLOSE_EVT.  Wait for the
 * close before opening a new connection, or the late close would clear the
 * state of the connection that replaced it. */
static bool s_wait_close;
static volatile bool s_closing;
static volatile bool s_cancel_open;
static bool s_subscribed;
static bool s_scanning;
static uint16_t s_gattc_if;
static uint16_t s_conn_id;
static int64_t s_learn_deadline_us;
static int64_t s_scan_started_us;
static int64_t s_last_connect_attempt_us;

static found_dev_t s_found;
static volatile bool s_found_flag;

static uint8_t s_bound_bda[6];
static uint8_t s_bound_type;
static bool s_have_bound;
static uint32_t s_connect_fails;

static uint16_t s_svc_start;
static uint16_t s_svc_end;
static bool s_svc_found;

static notify_char_t s_notify[MAX_NOTIFY_CHARS];
static uint8_t s_notify_count;
static int64_t s_subscribed_us;
static int64_t s_last_notify_us;
static int64_t s_last_trigger_us;
static int64_t s_last_seen_us;
static uint32_t s_press_count;
static uint32_t s_pair_seq;
static uint8_t s_last_value[20];
static uint16_t s_last_len;
static char s_last_addr[18];

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* Status is built from a snapshot published by the button task.  This keeps
 * the HTTP status handler from reading task-owned connection state (or an
 * NVS update) while the task is in the middle of changing it. */
typedef struct {
    bool started;
    bool learning;
    bool scanning;
    bool registered;
    bool connecting;
    bool connected;
    bool subscribed;
    uint16_t conn_id;
    bool paired;
    uint8_t bound_bda[6];
    uint32_t pair_seq;
    uint8_t notify_chars;
    uint32_t press_count;
    uint32_t connect_fails;
    int64_t last_trigger_us;
    int64_t last_seen_us;
    int64_t last_notify_us;
    char last_addr[18];
    uint8_t last_value[NOTIFY_DATA_MAX];
    uint16_t last_len;
} ble_button_status_snapshot_t;

static ble_button_status_snapshot_t s_status;
static portMUX_TYPE s_status_mux = portMUX_INITIALIZER_UNLOCKED;

static void addr_to_str(const uint8_t bda[6], char out[18])
{
    snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

static void publish_status(void)
{
    ble_button_status_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));

    snap.started = s_started;
    snap.learning = s_learning;
    snap.scanning = s_scanning;
    snap.registered = s_registered;
    snap.connecting = s_connecting;
    snap.connected = s_connected;
    snap.subscribed = s_subscribed;
    snap.conn_id = s_conn_id;
    snap.paired = s_have_bound;
    if (s_have_bound) {
        memcpy(snap.bound_bda, s_bound_bda, sizeof(snap.bound_bda));
    }
    snap.pair_seq = s_pair_seq;
    snap.notify_chars = s_notify_count;
    snap.press_count = s_press_count;
    snap.connect_fails = s_connect_fails;
    snap.last_trigger_us = s_last_trigger_us;
    snap.last_notify_us = s_last_notify_us;
    memcpy(snap.last_addr, s_last_addr, sizeof(snap.last_addr));
    snap.last_len = s_last_len;
    if (snap.last_len > sizeof(snap.last_value)) {
        snap.last_len = sizeof(snap.last_value);
    }
    if (snap.last_len > 0) {
        memcpy(snap.last_value, s_last_value, snap.last_len);
    }

    portENTER_CRITICAL(&s_mux);
    snap.last_seen_us = s_last_seen_us;
    portEXIT_CRITICAL(&s_mux);

    portENTER_CRITICAL(&s_status_mux);
    s_status = snap;
    portEXIT_CRITICAL(&s_status_mux);
}

static bool uuid_is_button_service(const esp_bt_uuid_t *u)
{
    if (u->len == ESP_UUID_LEN_16) {
        return u->uuid.uuid16 == BUTTON_SVC_UUID ||
               u->uuid.uuid16 == BUTTON_SVC_UUID_ALT;
    }
    if (u->len == ESP_UUID_LEN_32) {
        return u->uuid.uuid32 == BUTTON_SVC_UUID ||
               u->uuid.uuid32 == BUTTON_SVC_UUID_ALT;
    }
    if (u->len == ESP_UUID_LEN_128) {
        /* Bluedroid stores uuid128 little-endian (LSB first), so the 16-bit
         * part of 0000ffe0/ffe3-... sits at bytes 12-13. */
        return (u->uuid.uuid128[12] == 0xe0 || u->uuid.uuid128[12] == 0xe3) &&
               u->uuid.uuid128[13] == 0xff &&
               u->uuid.uuid128[14] == 0x00 && u->uuid.uuid128[15] == 0x00;
    }
    return false;
}

static bool uuid_token_is_button(const char *s, size_t len)
{
    while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t')) {
        len--;
    }
    while (len > 0 && (*s == ' ' || *s == '\t')) {
        s++;
        len--;
    }
    return len == 36 &&
           (strncasecmp(s, BUTTON_SVC_UUID_FULL, 36) == 0 ||
            strncasecmp(s, BUTTON_SVC_UUID_ALT_FULL, 36) == 0);
}

/* The scan report joins multiple service UUIDs with commas.  Match whole
 * canonical UUID strings so a 128-bit UUID that happens to contain "ffe0"
 * cannot be mistaken for the button service. */
static bool uuid_text_has_button_service(const char *uuid)
{
    if (uuid == NULL) {
        return false;
    }
    const char *p = uuid;
    while (*p != '\0') {
        while (*p == ',' || *p == ' ' || *p == '\t') {
            p++;
        }
        const char *start = p;
        while (*p != '\0' && *p != ',') {
            p++;
        }
        if (uuid_token_is_button(start, (size_t)(p - start))) {
            return true;
        }
    }
    return false;
}

static void load_bound(void)
{
    nvs_handle_t h;
    s_have_bound = false;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = sizeof(s_bound_bda);
    if (nvs_get_blob(h, NVS_KEY_BDA, s_bound_bda, &len) == ESP_OK && len == sizeof(s_bound_bda)) {
        s_have_bound = true;
        uint8_t type = 0;
        if (nvs_get_u8(h, NVS_KEY_TYPE, &type) == ESP_OK) {
            s_bound_type = type;
        }
    }
    nvs_close(h);
}

static bool save_bound(const uint8_t bda[6], uint8_t addr_type)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "nvs open failed; association not saved");
        return false;
    }
    esp_err_t err = nvs_set_blob(h, NVS_KEY_BDA, bda, 6);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_TYPE, addr_type);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs write failed (%s); association not saved",
                 esp_err_to_name(err));
        return false;
    }
    memcpy(s_bound_bda, bda, 6);
    s_bound_type = addr_type;
    s_have_bound = true;
    return true;
}

static void clear_bound(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t err = nvs_erase_key(h, NVS_KEY_BDA);
        if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) {
            err = nvs_erase_key(h, NVS_KEY_TYPE);
        }
        if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) {
            err = nvs_commit(h);
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "nvs erase failed (%s); pairing may return after reboot",
                     esp_err_to_name(err));
        }
        nvs_close(h);
    } else {
        ESP_LOGW(TAG, "nvs open failed; pairing may return after reboot");
    }
    s_have_bound = false;
}

static void scan_cb(const ble_scan_report_t *r, void *ctx)
{
    (void)ctx;
    bool addr_match = s_have_bound && memcmp(r->bda, s_bound_bda, 6) == 0;
    bool uuid_match = uuid_text_has_button_service(r->uuid);

    /* Scanning is only a Pair operation.  Accept the first device that either
     * is the existing pairing or advertises the button service; the old
     * pairing stays valid until button_task finishes the association.
     *
     * NOTE for testing multiple buttons: the currently paired address is
     * accepted here before the service UUID is checked.  Since the old button
     * advertises periodically, pressing Re-pair can immediately select the
     * old button instead of the new one.  Unpair (forget) first when switching
     * between buttons. */
    if (!s_learning) {
        return;
    }
    if (!uuid_match && !addr_match) {
        return;
    }

    int64_t now = esp_timer_get_time();
    char astr[18];
    addr_to_str(r->bda, astr);

    portENTER_CRITICAL(&s_mux);
    s_last_seen_us = now;
    if (!s_found_flag) {
        memcpy(s_found.bda, r->bda, 6);
        s_found.addr_type = r->addr_type;
        strlcpy(s_found.name, r->name, sizeof(s_found.name));
        strlcpy(s_found.uuid, r->uuid, sizeof(s_found.uuid));
        /* Set the discovery flag only after this report has been accepted as
         * the device being paired. */
        s_found_flag = true;
    }
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "ad %s type %u rssi %d uuid '%s'", astr, r->addr_type, r->rssi, r->uuid);
}

static void disconnect_now(void)
{
    if (s_connected && !s_closing) {
        s_closing = true;
        esp_err_t err = esp_ble_gattc_close(s_gattc_if, s_conn_id);
        if (err != ESP_OK) {
            s_closing = false;
            ESP_LOGW(TAG, "close failed: %s", esp_err_to_name(err));
        }
    } else if (s_connecting) {
        /* No conn_id exists until OPEN_EVT; cannot close a pending open. */
        s_cancel_open = true;
    }
}

static void enable_cccd(uint16_t char_handle)
{
    bool indicate = false;
    for (uint8_t i = 0; i < s_notify_count; i++) {
        if (s_notify[i].handle == char_handle) {
            indicate = s_notify[i].indicate;
            break;
        }
    }

    esp_bt_uuid_t descr_uuid;
    memset(&descr_uuid, 0, sizeof(descr_uuid));
    descr_uuid.len = ESP_UUID_LEN_16;
    descr_uuid.uuid.uuid16 = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;

    esp_gattc_descr_elem_t descr;
    uint16_t count = 1;
    esp_gatt_status_t st = esp_ble_gattc_get_descr_by_char_handle(
        s_gattc_if, s_conn_id, char_handle, descr_uuid, &descr, &count);
    if (st != ESP_GATT_OK || count == 0) {
        ESP_LOGW(TAG, "CCCD not found for char handle %u (status %d)", char_handle, st);
        return;
    }

    uint8_t val[2] = {(uint8_t)(indicate ? 2 : 1), 0};
    esp_err_t ret = esp_ble_gattc_write_char_descr(
        s_gattc_if, s_conn_id, descr.handle, sizeof(val), val,
        ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "CCCD write failed: %s", esp_err_to_name(ret));
    }
}

static void discover_chars(void)
{
    uint16_t offset = 0;
    bool any = false;

    while (offset <= s_svc_end) {
        esp_gattc_char_elem_t chars[16];
        uint16_t count = 16;
        esp_gatt_status_t st = esp_ble_gattc_get_all_char(
            s_gattc_if, s_conn_id, s_svc_start, s_svc_end, chars, &count, offset);
        if (st != ESP_GATT_OK) {
            ESP_LOGW(TAG, "get_all_char failed at offset %u (status %d)", offset, st);
            break;
        }

        for (uint16_t i = 0; i < count; i++) {
            esp_gatt_char_prop_t props = chars[i].properties;
            if ((props & (ESP_GATT_CHAR_PROP_BIT_NOTIFY | ESP_GATT_CHAR_PROP_BIT_INDICATE)) == 0) {
                continue;
            }
            if (s_notify_count >= MAX_NOTIFY_CHARS) {
                break;
            }
            s_notify[s_notify_count].handle = chars[i].char_handle;
            s_notify[s_notify_count].indicate =
                (props & ESP_GATT_CHAR_PROP_BIT_INDICATE) &&
                !(props & ESP_GATT_CHAR_PROP_BIT_NOTIFY);
            s_notify_count++;
            any = true;

            esp_err_t ret = esp_ble_gattc_register_for_notify(
                s_gattc_if, s_bound_bda, chars[i].char_handle);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "register_for_notify(0x%04x) failed: %s",
                         chars[i].char_handle, esp_err_to_name(ret));
            }
        }

        if (count < 16) {
            break;
        }
        offset += count;
    }

    if (!any) {
        ESP_LOGW(TAG, "button service 0xFFE0/0xFFE3 has no notify/indicate characteristic");
        disconnect_now();
    }
}

static void handle_notify(const gattc_msg_t *m)
{
    if (!s_subscribed || m->notify_len == 0 || s_learning || !s_have_bound) {
        return;
    }
    int64_t now = esp_timer_get_time();
    if (s_subscribed_us != 0 && now - s_subscribed_us < NOTIFY_SETTLE_US) {
        return; /* initial value pushed right after CCCD write */
    }
    if (now - s_last_notify_us < NOTIFY_DEBOUNCE_US) {
        return;
    }

    uint8_t value = m->notify_data[0];
    s_last_notify_us = now;
    s_last_len = m->notify_len > sizeof(s_last_value)
                     ? sizeof(s_last_value)
                     : m->notify_len;
    memcpy(s_last_value, m->notify_data, s_last_len);
    addr_to_str(m->param.notify.remote_bda, s_last_addr);

    if (value != 0x01) {
        ESP_LOGI(TAG, "notification 0x%02x ignored (not a press)", value);
        return;
    }

    s_last_trigger_us = now;
    s_press_count++;
    ESP_LOGI(TAG, "button press from %s (handle 0x%04x, count %u)",
             s_last_addr, m->param.notify.handle, (unsigned)s_press_count);
    precondition_toggle_request();
}

static void handle_gattc_event(const gattc_msg_t *m)
{
    switch (m->event) {
    case ESP_GATTC_REG_EVT:
        if (m->param.reg.status == ESP_GATT_OK) {
            s_gattc_if = m->gattc_if;
            s_registered = true;
            ESP_LOGI(TAG, "GATTC registered, interface %u", m->gattc_if);
        } else {
            ESP_LOGE(TAG, "GATTC registration failed: %d", m->param.reg.status);
        }
        break;

    case ESP_GATTC_OPEN_EVT:
        s_connecting = false;
        s_closing = false;
        s_wait_close = false;
        if (m->param.open.status == ESP_GATT_OK) {
            s_conn_id = m->param.open.conn_id;
            s_connected = true;
            s_connect_fails = 0;
            if (s_cancel_open) {
                s_cancel_open = false;
                ESP_LOGI(TAG, "cancelled pending connect, conn_id %u", s_conn_id);
                disconnect_now();
                break;
            }
            s_svc_found = false;
            s_notify_count = 0;
            ESP_LOGI(TAG, "connected, conn_id %u", s_conn_id);
            esp_ble_gattc_search_service(m->gattc_if, s_conn_id, NULL);
        } else {
            s_connected = false;
            s_cancel_open = false;
            s_connect_fails++;
            ESP_LOGW(TAG, "connect failed: %d (attempt %u)", m->param.open.status,
                     s_connect_fails);
        }
        break;

    case ESP_GATTC_SEARCH_RES_EVT:
        if (uuid_is_button_service(&m->param.search_res.srvc_id.uuid)) {
            s_svc_start = m->param.search_res.start_handle;
            s_svc_end = m->param.search_res.end_handle;
            s_svc_found = true;
            ESP_LOGI(TAG, "button service handles 0x%04x-0x%04x",
                     s_svc_start, s_svc_end);
        }
        break;

    case ESP_GATTC_SEARCH_CMPL_EVT:
        if (m->param.search_cmpl.status == ESP_GATT_OK && s_svc_found) {
            discover_chars();
        } else {
            ESP_LOGW(TAG, "service discovery incomplete (status %d, found %d)",
                     m->param.search_cmpl.status, s_svc_found);
            disconnect_now();
        }
        break;

    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
        if (m->param.reg_for_notify.status == ESP_GATT_OK) {
            enable_cccd(m->param.reg_for_notify.handle);
        } else {
            ESP_LOGW(TAG, "register_for_notify failed: %d",
                     m->param.reg_for_notify.status);
        }
        break;

    case ESP_GATTC_WRITE_DESCR_EVT:
        if (m->param.write.status == ESP_GATT_OK) {
            s_subscribed = true;
            s_subscribed_us = esp_timer_get_time();
            ESP_LOGI(TAG, "notifications enabled");
        } else {
            ESP_LOGW(TAG, "CCCD write status %d", m->param.write.status);
        }
        break;

    case ESP_GATTC_NOTIFY_EVT:
        handle_notify(m);
        break;

    case ESP_GATTC_CLOSE_EVT:
        ESP_LOGW(TAG, "connection closed (reason %d, conn_id %u)",
                 (int)m->param.close.reason, m->param.close.conn_id);
        s_connected = false;
        s_connecting = false;
        s_wait_close = false;
        s_closing = false;
        s_subscribed = false;
        s_svc_found = false;
        s_notify_count = 0;
        s_subscribed_us = 0;
        break;

    case ESP_GATTC_DISCONNECT_EVT:
        ESP_LOGW(TAG, "disconnected (reason %d, conn_id %u)",
                 (int)m->param.disconnect.reason, m->param.disconnect.conn_id);
        s_connected = false;
        s_connecting = false;
        s_wait_close = true;
        s_closing = false;
        s_subscribed = false;
        s_svc_found = false;
        s_notify_count = 0;
        s_subscribed_us = 0;
        break;

    default:
        break;
    }
}

/* The callback only copies the event and wakes button_task.  In particular the
 * notification value is copied because p->notify.value points at a Bluedroid
 * buffer that is not valid after the callback returns. */
static void gattc_cb(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                     esp_ble_gattc_cb_param_t *p)
{
    if (s_gattc_queue == NULL) {
        return;
    }
    gattc_msg_t m;
    memset(&m, 0, sizeof(m));
    m.kind = BUTTON_MSG_GATTC;
    m.event = event;
    m.gattc_if = gattc_if;
    if (p != NULL) {
        m.param = *p;
        if (event == ESP_GATTC_NOTIFY_EVT) {
            uint16_t len = p->notify.value_len;
            if (p->notify.value != NULL && len > 0) {
                if (len > sizeof(m.notify_data)) {
                    len = sizeof(m.notify_data);
                }
                memcpy(m.notify_data, p->notify.value, len);
                m.notify_len = len;
            }
            /* Be explicit: this pointer is not valid in the task context. */
            m.param.notify.value = NULL;
        }
    }
    if (xQueueSend(s_gattc_queue, &m, 0) != pdTRUE) {
        ESP_LOGW(TAG, "GATTC event queue full; dropped event %d", (int)event);
    }
}

static void connect_to(const found_dev_t *f)
{
    char astr[18];
    addr_to_str(f->bda, astr);
    ESP_LOGI(TAG, "connecting %s (addr_type %u, name '%s')", astr, f->addr_type, f->name);

    s_cancel_open = false;
    s_connecting = true;
    s_closing = false;
    s_last_connect_attempt_us = esp_timer_get_time();

    uint8_t bda[6];
    memcpy(bda, f->bda, sizeof(bda));
    esp_err_t ret = esp_ble_gattc_open(s_gattc_if, bda,
                                       (esp_ble_addr_type_t)f->addr_type, true);
    if (ret != ESP_OK) {
        s_connecting = false;
        s_cancel_open = false;
        s_connect_fails++;
        ESP_LOGW(TAG, "open failed: %s (attempt %u)", esp_err_to_name(ret), s_connect_fails);
    }
}

/* Applied by button_task, never by the HTTP task. */
static void apply_command(uint8_t kind)
{
    if (s_scanning) {
        ble_scan_stop();
        s_scanning = false;
    }
    if (kind == BUTTON_MSG_LEARN) {
        /* Keep an existing pairing until a new button is actually found. */
        s_learning = true;
        s_learn_deadline_us = esp_timer_get_time() + PAIR_TIMEOUT_US;
        s_last_trigger_us = 0;
        s_press_count = 0;
        s_connect_fails = 0;
        portENTER_CRITICAL(&s_mux);
        s_found_flag = false;
        s_last_seen_us = 0;
        portEXIT_CRITICAL(&s_mux);
        s_disconnect_req = true;
    } else if (kind == BUTTON_MSG_CANCEL) {
        s_learning = false;
        s_learn_deadline_us = 0;
        portENTER_CRITICAL(&s_mux);
        s_found_flag = false;
        portEXIT_CRITICAL(&s_mux);
        s_disconnect_req = true;
    } else if (kind == BUTTON_MSG_FORGET) {
        s_learning = false;
        s_learn_deadline_us = 0;
        portENTER_CRITICAL(&s_mux);
        s_found_flag = false;
        portEXIT_CRITICAL(&s_mux);
        clear_bound();
        s_disconnect_req = true;
    }
}

static void button_task(void *arg)
{
    (void)arg;
    bool logged_disabled = false;
    while (!s_stop_req) {
        if (ble_scan_ensure_stack()) {
            break;
        }
        if (!logged_disabled) {
            ESP_LOGW(TAG, "BLE stack unavailable (ble_peripherals=enable?); listener idle");
            logged_disabled = true;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (s_stop_req) {
        goto done;
    }

    esp_err_t ret = esp_ble_gattc_register_callback(gattc_cb);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GATTC callback registration failed: %s", esp_err_to_name(ret));
    }
    ret = esp_ble_gattc_app_register(BUTTON_APP_ID);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GATTC app registration failed: %s", esp_err_to_name(ret));
    }

    while (!s_stop_req) {
        publish_status();
        if (s_disconnect_req) {
            s_disconnect_req = false;
            disconnect_now();
        }

        gattc_msg_t m;
        if (xQueueReceive(s_gattc_queue, &m, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (m.kind == BUTTON_MSG_GATTC) {
                handle_gattc_event(&m);
            } else {
                apply_command(m.kind);
                publish_status();
                if (s_cmd_done != NULL) {
                    xSemaphoreGive(s_cmd_done);
                }
            }
            continue;
        }
        if (s_stop_req) {
            break;
        }
        if (!s_registered) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int64_t now = esp_timer_get_time();
        if (s_learning) {
            if (s_connected || s_connecting || s_wait_close) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            if (s_learn_deadline_us != 0 && now > s_learn_deadline_us) {
                if (s_scanning) {
                    ble_scan_stop();
                    s_scanning = false;
                }
                s_found_flag = false;
                s_learning = false;
                s_learn_deadline_us = 0;
                ESP_LOGW(TAG, "pairing window expired");
                continue;
            }
            if (s_scanning) {
                bool found = false;
                found_dev_t f;
                portENTER_CRITICAL(&s_mux);
                if (s_found_flag) {
                    f = s_found;
                    s_found_flag = false;
                    found = true;
                }
                portEXIT_CRITICAL(&s_mux);

                if (found) {
                    ble_scan_stop();
                    s_scanning = false;
                    char astr[18];
                    addr_to_str(f.bda, astr);
                    if (!save_bound(f.bda, f.addr_type)) {
                        /* Do not advertise a pairing that will disappear on
                         * reboot.  The previous pairing, if any, is intact. */
                        s_learning = false;
                        s_learn_deadline_us = 0;
                        publish_status();
                        continue;
                    }
                    s_pair_seq++;
                    s_learning = false;
                    s_learn_deadline_us = 0;
                    ESP_LOGI(TAG, "associated %s (addr_type %u)", astr, f.addr_type);
                    connect_to(&f);
                } else if (now - s_scan_started_us >= (int64_t)SCAN_SECONDS * 1000000) {
                    ble_scan_stop();
                    s_scanning = false;
                }
                continue;
            }

            s_found_flag = false;
            if (ble_scan_start(SCAN_SECONDS, scan_cb, NULL)) {
                s_scanning = true;
                s_scan_started_us = now;
            } else {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            continue;
        }

        if (s_scanning) {
            ble_scan_stop();
            s_scanning = false;
        }
        if (s_connected || s_connecting || s_wait_close) {
            continue;
        }
        if (s_have_bound &&
            (s_last_connect_attempt_us == 0 ||
             now - s_last_connect_attempt_us >= (int64_t)RECONNECT_DELAY_MS * 1000)) {
            found_dev_t f;
            memset(&f, 0, sizeof(f));
            memcpy(f.bda, s_bound_bda, sizeof(f.bda));
            f.addr_type = s_bound_type;
            connect_to(&f);
        }
    }

done:
    if (s_scanning) {
        ble_scan_stop();
        s_scanning = false;
    }
    if (s_connected || s_connecting) {
        disconnect_now();
    }
    s_learning = false;
    s_learn_deadline_us = 0;
    s_started = false;
    publish_status();
    if (s_stopped != NULL) {
        xSemaphoreGive(s_stopped);
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

static void reset_runtime_state(void)
{
    s_registered = false;
    s_connected = false;
    s_connecting = false;
    s_wait_close = false;
    s_closing = false;
    s_cancel_open = false;
    s_subscribed = false;
    s_scanning = false;
    s_learning = false;
    s_found_flag = false;
    s_gattc_if = 0;
    s_conn_id = 0;
    s_notify_count = 0;
    s_learn_deadline_us = 0;
    s_scan_started_us = 0;
    s_last_connect_attempt_us = 0;
}

bool ble_button_init(void)
{
    if (s_started) {
        return true;
    }
    if (s_task != NULL) {
        ESP_LOGW(TAG, "previous button task is still stopping");
        return false;
    }
    if (config_server_get_ble_config() != 1) {
        ESP_LOGW(TAG, "ble_status is not enabled; BLE button listener disabled");
        return false;
    }
    if (config_server_get_ble_peripherals() != 1) {
        ESP_LOGW(TAG, "ble_peripherals is disabled; BLE button listener disabled");
        return false;
    }
    s_gattc_queue = xQueueCreate(GATTC_QUEUE_DEPTH, sizeof(gattc_msg_t));
    s_stopped = xSemaphoreCreateBinary();
    s_cmd_done = xSemaphoreCreateBinary();
    if (s_cmd_lock == NULL) {
        s_cmd_lock = xSemaphoreCreateMutex();
    }
    if (s_gattc_queue == NULL || s_stopped == NULL ||
        s_cmd_done == NULL || s_cmd_lock == NULL) {
        ESP_LOGE(TAG, "queue/semaphore create failed");
        if (s_gattc_queue != NULL) {
            vQueueDelete(s_gattc_queue);
            s_gattc_queue = NULL;
        }
        if (s_stopped != NULL) {
            vSemaphoreDelete(s_stopped);
            s_stopped = NULL;
        }
        if (s_cmd_done != NULL) {
            vSemaphoreDelete(s_cmd_done);
            s_cmd_done = NULL;
        }
        if (s_cmd_lock != NULL) {
            vSemaphoreDelete(s_cmd_lock);
            s_cmd_lock = NULL;
        }
        return false;
    }

    load_bound();
    reset_runtime_state();
    s_stop_req = false;
    s_disconnect_req = false;
    BaseType_t ok = xTaskCreate(button_task, "ble_button", 4096, NULL, 4, &s_task);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "task create failed");
        vQueueDelete(s_gattc_queue);
        vSemaphoreDelete(s_stopped);
        if (s_cmd_done != NULL) {
            vSemaphoreDelete(s_cmd_done);
        }
        if (s_cmd_lock != NULL) {
            vSemaphoreDelete(s_cmd_lock);
        }
        s_gattc_queue = NULL;
        s_stopped = NULL;
        s_cmd_done = NULL;
        s_cmd_lock = NULL;
        return false;
    }
    s_started = true;
    publish_status();
    ESP_LOGI(TAG, "listener started; service UUID 0xFFE0/0xFFE3");
    return true;
}

static bool post_command(uint8_t kind)
{
    if (s_cmd_lock == NULL || s_cmd_done == NULL) {
        return false;
    }
    if (xSemaphoreTake(s_cmd_lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
        return false;
    }
    bool ok = false;
    if (s_started && !s_stop_req && s_gattc_queue != NULL) {
        xSemaphoreTake(s_cmd_done, 0);
        gattc_msg_t m;
        memset(&m, 0, sizeof(m));
        m.kind = kind;
        if (xQueueSend(s_gattc_queue, &m, pdMS_TO_TICKS(100)) == pdTRUE) {
            /* Wait for button_task to apply it so the HTTP response reflects
             * the new state and two actions cannot overtake each other. */
            ok = xSemaphoreTake(s_cmd_done, pdMS_TO_TICKS(2000)) == pdTRUE;
        }
    }
    xSemaphoreGive(s_cmd_lock);
    return ok;
}

void ble_button_stop(void)
{
    if (s_cmd_lock != NULL) {
        if (xSemaphoreTake(s_cmd_lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
            ESP_LOGW(TAG, "could not serialize button stop with commands");
        }
    }
    if (s_task == NULL) {
        if (s_gattc_queue != NULL) {
            vQueueDelete(s_gattc_queue);
            s_gattc_queue = NULL;
        }
        if (s_stopped != NULL) {
            vSemaphoreDelete(s_stopped);
            s_stopped = NULL;
        }
        if (s_cmd_done != NULL) {
            vSemaphoreDelete(s_cmd_done);
            s_cmd_done = NULL;
        }
        s_started = false;
        publish_status();
        if (s_cmd_lock != NULL) {
            xSemaphoreGive(s_cmd_lock);
        }
        return;
    }
    s_stop_req = true;
    s_disconnect_req = true;
    s_learning = false;
    bool stopped = false;
    if (s_stopped != NULL) {
        if (xSemaphoreTake(s_stopped, pdMS_TO_TICKS(10000)) == pdTRUE) {
            stopped = true;
        } else {
            ESP_LOGW(TAG, "button task did not stop");
        }
    }
    s_started = false;
    if (stopped) {
        reset_runtime_state();
        if (s_gattc_queue != NULL) {
            vQueueDelete(s_gattc_queue);
            s_gattc_queue = NULL;
        }
        if (s_stopped != NULL) {
            vSemaphoreDelete(s_stopped);
            s_stopped = NULL;
        }
        if (s_cmd_done != NULL) {
            vSemaphoreDelete(s_cmd_done);
            s_cmd_done = NULL;
        }
    }
    publish_status();
    if (s_cmd_lock != NULL) {
        xSemaphoreGive(s_cmd_lock);
    }
}

bool ble_button_learn(void)
{
    return post_command(BUTTON_MSG_LEARN);
}

bool ble_button_cancel_learn(void)
{
    return post_command(BUTTON_MSG_CANCEL);
}

bool ble_button_forget(void)
{
    return post_command(BUTTON_MSG_FORGET);
}

char *ble_button_status_json(void)
{
    ble_button_status_snapshot_t st;
    portENTER_CRITICAL(&s_status_mux);
    st = s_status;
    portEXIT_CRITICAL(&s_status_mux);

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

    char bound[18] = "";
    if (st.paired) {
        addr_to_str(st.bound_bda, bound);
    }

    cJSON_AddBoolToObject(root, "started", st.started);
    cJSON_AddBoolToObject(root, "enabled",
                         config_server_get_ble_config() == 1 &&
                         config_server_get_ble_peripherals() == 1);
    cJSON_AddBoolToObject(root, "learning", st.learning);
    cJSON_AddBoolToObject(root, "scanning", st.scanning);
    cJSON_AddBoolToObject(root, "registered", st.registered);
    cJSON_AddBoolToObject(root, "connecting", st.connecting);
    cJSON_AddBoolToObject(root, "connected", st.connected);
    cJSON_AddBoolToObject(root, "subscribed", st.subscribed);
    cJSON_AddNumberToObject(root, "conn_id", st.conn_id);
    cJSON_AddStringToObject(root, "service_uuid", "0000ffe0-0000-1000-8000-00805f9b34fb");
    cJSON_AddStringToObject(root, "service_uuid_alt", "0000ffe3-0000-1000-8000-00805f9b34fb");
    cJSON_AddStringToObject(root, "bound_addr", bound);
    cJSON_AddBoolToObject(root, "paired", st.paired);
    cJSON_AddNumberToObject(root, "pair_seq", st.pair_seq);
    cJSON_AddNumberToObject(root, "notify_chars", st.notify_chars);
    cJSON_AddStringToObject(root, "trigger", "notification");
    cJSON_AddNumberToObject(root, "press_count", st.press_count);
    cJSON_AddNumberToObject(root, "connect_fails", st.connect_fails);
    if (st.last_trigger_us != 0) {
        cJSON_AddNumberToObject(root, "last_press_age_ms",
                                (double)(esp_timer_get_time() - st.last_trigger_us) / 1000.0);
    }
    if (st.last_seen_us != 0) {
        cJSON_AddNumberToObject(root, "last_seen_age_ms",
                                (double)(esp_timer_get_time() - st.last_seen_us) / 1000.0);
    }

    char hex[20 * 2 + 1] = "";
    size_t pos = 0;
    for (uint16_t i = 0; i < st.last_len && pos + 2 < sizeof(hex); i++) {
        pos += (size_t)snprintf(hex + pos, sizeof(hex) - pos, "%02x", st.last_value[i]);
    }
    cJSON_AddStringToObject(root, "last_addr", st.last_addr);
    cJSON_AddStringToObject(root, "last_value", hex);
    if (st.last_notify_us != 0) {
        cJSON_AddNumberToObject(root, "last_notify_age_ms",
                                (double)(esp_timer_get_time() - st.last_notify_us) / 1000.0);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return out;
}
