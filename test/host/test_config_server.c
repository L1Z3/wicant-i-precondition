// Host tests for the parts of config_server.c the web server cannot reach
// directly here: the password-reveal gate and the mode/bus helpers. The test
// includes the firmware source so it can call its static handler, and links
// only the sections those tests need (see the Makefile recipe).

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"
#include "esp_http_server.h"
#include "support/test_support.h"

#include "build/config_server/config_server.c"

static char resp_status[64];
static char resp_type[64];
static char resp_body[512];
static char resp_header_name[64];
static char resp_header_value[64];

static int pin_calls;
static const char *pin_action;
static esp_err_t fake_pin_result = ESP_OK;
static int ican_available;
static int mcan_available;
static uint8_t fake_ican_bus = 0;
static uint8_t fake_mcan_bus = 1;

bool climate_get_ican_bus(uint8_t *ican_bus)
{
	if (!ican_available) {
		return false;
	}
	*ican_bus = fake_ican_bus;
	return true;
}

bool climate_get_mcan_bus(uint8_t *mcan_bus)
{
	if (!mcan_available) {
		return false;
	}
	*mcan_bus = fake_mcan_bus;
	return true;
}

esp_err_t remote_http_require_pin(httpd_req_t *req, const char *action)
{
	(void)req;
	pin_calls++;
	pin_action = action;
	return fake_pin_result;
}

esp_err_t httpd_resp_set_type(httpd_req_t *req, const char *type)
{
	(void)req;
	snprintf(resp_type, sizeof(resp_type), "%s", type);
	return ESP_OK;
}

esp_err_t httpd_resp_set_hdr(httpd_req_t *req, const char *field,
                             const char *value)
{
	(void)req;
	snprintf(resp_header_name, sizeof(resp_header_name), "%s", field);
	snprintf(resp_header_value, sizeof(resp_header_value), "%s", value);
	return ESP_OK;
}

esp_err_t httpd_resp_send(httpd_req_t *req, const char *buf, ssize_t buf_len)
{
	(void)req;
	size_t len = buf_len == HTTPD_RESP_USE_STRLEN ? strlen(buf) : (size_t)buf_len;
	if (len >= sizeof(resp_body)) {
		len = sizeof(resp_body) - 1U;
	}
	memcpy(resp_body, buf, len);
	resp_body[len] = 0;
	return ESP_OK;
}

esp_err_t httpd_resp_send_err(httpd_req_t *req, httpd_err_code_t err,
                              const char *msg)
{
	(void)req;
	snprintf(resp_status, sizeof(resp_status), "%d Error", (int)err);
	snprintf(resp_body, sizeof(resp_body), "%s", msg);
	return ESP_OK;
}

// Minimal cJSON functions used by config_json(false): reveal never redacts.
static cJSON fake_root;

cJSON *cJSON_CreateObject(void)
{
	return calloc(1, sizeof(cJSON));
}

void cJSON_AddStringToObject(cJSON *item, const char *name, const char *value)
{
	(void)item;
	(void)name;
	(void)value;
}

void cJSON_AddNumberToObject(cJSON *item, const char *name, double number)
{
	(void)item;
	(void)name;
	(void)number;
}

void cJSON_AddBoolToObject(cJSON *item, const char *name, int boolean)
{
	(void)item;
	(void)name;
	(void)boolean;
}

cJSON *cJSON_CreateString(const char *string)
{
	cJSON *item = calloc(1, sizeof(cJSON));
	if (item != NULL) {
		item->valuestring = strdup(string);
	}
	return item;
}

cJSON *cJSON_Parse(const char *value)
{
	(void)value;
	return &fake_root;
}

cJSON *cJSON_ParseWithLength(const char *value, size_t length)
{
	(void)length;
	return cJSON_Parse(value);
}

cJSON *cJSON_GetObjectItem(const cJSON *object, const char *string)
{
	(void)object;
	(void)string;
	return NULL;
}

int cJSON_ReplaceItemInObject(cJSON *object, const char *string, cJSON *newitem)
{
	(void)object;
	(void)string;
	cJSON_Delete(newitem);
	return 1;
}

char *cJSON_PrintUnformatted(const cJSON *item)
{
	(void)item;
	return strdup("{\"ok\":true}");
}

char *cJSON_Print(const cJSON *item)
{
	return cJSON_PrintUnformatted(item);
}

void cJSON_Delete(cJSON *item)
{
	if (item == NULL || item == &fake_root) {
		return;
	}
	free(item->valuestring);
	free(item);
}

int cJSON_IsString(const cJSON *item)
{
	(void)item;
	return 0;
}

int cJSON_IsBool(const cJSON *item)
{
	(void)item;
	return 0;
}

int cJSON_IsTrue(const cJSON *item)
{
	(void)item;
	return 0;
}

int cJSON_SetValuestring(cJSON *object, const char *valuestring)
{
	(void)object;
	(void)valuestring;
	return 0;
}

static void setup(void)
{
	pin_calls = 0;
	pin_action = NULL;
	fake_pin_result = ESP_OK;
	resp_status[0] = 0;
	resp_type[0] = 0;
	resp_body[0] = 0;
	resp_header_name[0] = 0;
	resp_header_value[0] = 0;
	fake_now = 1000;
	reveal_until_us = 0;
	device_config_file = NULL;
	ican_available = 0;
	mcan_available = 0;
	fake_ican_bus = 0;
	fake_mcan_bus = 1;
}

static void test_pin_refusal(void)
{
	setup();
	fake_pin_result = ESP_ERR_INVALID_STATE;
	device_config_file = "{}";

	httpd_req_t req = {0};
	CHECK(reveal_config_handler(&req) == ESP_ERR_INVALID_STATE);
	CHECK(pin_calls == 1);
	CHECK(pin_action != NULL && strcmp(pin_action, "Show passwords") == 0);
	CHECK(resp_body[0] == 0);
	CHECK(reveal_until_us == 0);
}

static void test_reveal_unavailable(void)
{
	setup();
	device_config_file = NULL;

	httpd_req_t req = {0};
	CHECK(reveal_config_handler(&req) == ESP_FAIL);
	CHECK(pin_calls == 1);
	CHECK(strcmp(resp_type, "application/json") == 0);
	CHECK(strcmp(resp_header_name, "Cache-Control") == 0);
	CHECK(strcmp(resp_header_value, "no-store") == 0);
	CHECK(strcmp(resp_body, "config unavailable") == 0);
	CHECK(reveal_until_us == 0);
}

static void test_reveal_success(void)
{
	setup();
	device_config_file = "{}";

	httpd_req_t req = {0};
	CHECK(reveal_config_handler(&req) == ESP_OK);
	CHECK(pin_calls == 1);
	CHECK(strcmp(resp_body, "{\"ok\":true}") == 0);
	CHECK(reveal_until_us == fake_now + REVEAL_WINDOW_US);
	CHECK(config_reveal_active());

	fake_now += REVEAL_WINDOW_US;
	CHECK(!config_reveal_active());
}

static void test_fwd_mode_and_bus_roles(void)
{
	setup();
	memset(&device_config, 0, sizeof(device_config));

	snprintf(device_config.can_fwd_mode, sizeof(device_config.can_fwd_mode), "parallel");
	CHECK(config_server_get_fwd_mode() == FWD_MODE_PARALLEL);
	CHECK(config_server_get_fwd_en() == 0);

	snprintf(device_config.can_fwd_mode, sizeof(device_config.can_fwd_mode), "independent");
	CHECK(config_server_get_fwd_mode() == FWD_MODE_INDEPENDENT);
	CHECK(config_server_get_fwd_en() == 0);

	snprintf(device_config.can_fwd_mode, sizeof(device_config.can_fwd_mode), "mitm");
	CHECK(config_server_get_fwd_mode() == FWD_MODE_MITM);
	CHECK(config_server_get_fwd_en() == 1);

	snprintf(device_config.can_fwd_mode, sizeof(device_config.can_fwd_mode), "unknown");
	CHECK(config_server_get_fwd_mode() == FWD_MODE_MITM);

	snprintf(device_config.can_role_bus0, sizeof(device_config.can_role_bus0), "mcan");
	CHECK(config_server_get_ican_bus() == 1);
	CHECK(config_server_get_mcan_bus() == 0);

	snprintf(device_config.can_role_bus0, sizeof(device_config.can_role_bus0), "ican");
	CHECK(config_server_get_ican_bus() == 0);
	CHECK(config_server_get_mcan_bus() == 1);

	// auto uses each role's own detected bus, and falls back separately until
	// that role is known. One detected role never implies the other.
	snprintf(device_config.can_role_bus0, sizeof(device_config.can_role_bus0), "auto");
	CHECK(config_server_get_ican_bus() == 0);
	CHECK(config_server_get_mcan_bus() == 1);
	ican_available = 1;
	fake_ican_bus = 1;
	CHECK(config_server_get_ican_bus() == 1);
	CHECK(config_server_get_mcan_bus() == 1);
	mcan_available = 1;
	fake_mcan_bus = 0;
	CHECK(config_server_get_ican_bus() == 1);
	CHECK(config_server_get_mcan_bus() == 0);
}

int main(void)
{
	test_pin_refusal();
	test_reveal_unavailable();
	test_reveal_success();
	test_fwd_mode_and_bus_roles();
	return test_report("test_config_server");
}
