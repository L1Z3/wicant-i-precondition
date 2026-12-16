// Host tests for the remote-command HTTP handler. The handler's dependencies
// (httpd, cJSON, the PIN and climate layers) are stubbed here so the
// validation, authorization and response mapping run without a web server.

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_err.h"
#include "esp_http_server.h"
#include "support/test_support.h"

#include "remote_command.c"
#include "remote_http.c"

static const char *fake_query = "";
static const char *fake_pin;
static bool fake_locked;
static const char *fake_lock_message = "";
static remote_pin_auth_t fake_auth = REMOTE_PIN_AUTH_OK;
static esp_err_t fake_climate_err = ESP_OK;
static int auth_calls;
static int climate_calls;
static uint8_t last_command;
static int16_t last_setpoint;
static uint16_t last_options;

static char resp_status[64];
static char resp_type[64];
static char resp_body[512];
static char resp_header_name[64];
static char resp_header_value[64];

size_t httpd_req_get_url_query_len(httpd_req_t *req)
{
	(void)req;
	return strlen(fake_query);
}

esp_err_t httpd_req_get_url_query_str(httpd_req_t *req, char *buf, size_t buf_len)
{
	(void)req;
	size_t len = strlen(fake_query);
	if (buf_len < len + 1U) {
		return ESP_ERR_INVALID_SIZE;
	}
	memcpy(buf, fake_query, len + 1U);
	return ESP_OK;
}

esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *req, const char *field,
                                      char *val, size_t val_len)
{
	(void)req;
	if (strcmp(field, "X-Remote-Pin") != 0 || fake_pin == NULL) {
		return ESP_ERR_NOT_FOUND;
	}
	if (val_len < strlen(fake_pin) + 1U) {
		return ESP_ERR_INVALID_SIZE;
	}
	strcpy(val, fake_pin);
	return ESP_OK;
}

int httpd_req_to_sockfd(httpd_req_t *req)
{
	(void)req;
	return -1;
}

esp_err_t httpd_resp_set_status(httpd_req_t *req, const char *status)
{
	(void)req;
	snprintf(resp_status, sizeof(resp_status), "%s", status);
	return ESP_OK;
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

esp_err_t httpd_resp_sendstr(httpd_req_t *req, const char *str)
{
	return httpd_resp_send(req, str, HTTPD_RESP_USE_STRLEN);
}

esp_err_t httpd_resp_send_err(httpd_req_t *req, httpd_err_code_t err,
                              const char *msg)
{
	(void)req;
	(void)err;
	snprintf(resp_status, sizeof(resp_status), "500 Internal Server Error");
	snprintf(resp_body, sizeof(resp_body), "%s", msg);
	return ESP_OK;
}

// Minimal cJSON implementation: the refusal path only makes one error object.
cJSON *cJSON_CreateObject(void)
{
	return calloc(1, sizeof(cJSON));
}

void cJSON_AddStringToObject(cJSON *item, const char *name, const char *value)
{
	(void)name;
	if (item == NULL) {
		return;
	}
	free(item->valuestring);
	item->valuestring = strdup(value);
}

char *cJSON_PrintUnformatted(const cJSON *item)
{
	if (item == NULL || item->valuestring == NULL) {
		return NULL;
	}
	size_t len = strlen(item->valuestring) + 32U;
	char *out = malloc(len);
	if (out != NULL) {
		snprintf(out, len, "{\"error\":\"%s\"}", item->valuestring);
	}
	return out;
}

void cJSON_Delete(cJSON *item)
{
	if (item == NULL) {
		return;
	}
	free(item->valuestring);
	free(item);
}

bool remote_pin_locked_out(char *message, size_t message_len)
{
	if (fake_locked) {
		snprintf(message, message_len, "%s", fake_lock_message);
		return true;
	}
	return false;
}

remote_pin_auth_t remote_pin_authorize(const char *header)
{
	(void)header;
	auth_calls++;
	return fake_auth;
}

esp_err_t climate_request_start_temp(uint8_t command, int16_t setpoint_tenths,
                                     uint16_t options)
{
	climate_calls++;
	last_command = command;
	last_setpoint = setpoint_tenths;
	last_options = options;
	return fake_climate_err;
}

const char *climate_command_label(uint8_t command)
{
	switch (command) {
	case CLIMATE_CMD_START:
		return "start";
	case CLIMATE_CMD_STOP:
		return "stop";
	case CLIMATE_CMD_LOCK:
		return "lock";
	case CLIMATE_CMD_UNLOCK:
		return "unlock";
	default:
		return "?";
	}
}

static void setup(void)
{
	fake_query = "";
	fake_pin = NULL;
	fake_locked = false;
	fake_lock_message = "";
	fake_auth = REMOTE_PIN_AUTH_OK;
	fake_climate_err = ESP_OK;
	auth_calls = 0;
	climate_calls = 0;
	last_command = 0xff;
	last_setpoint = -1;
	last_options = 0xffff;
	resp_status[0] = 0;
	resp_type[0] = 0;
	resp_body[0] = 0;
	resp_header_name[0] = 0;
	resp_header_value[0] = 0;
}

static esp_err_t run(const char *query)
{
	httpd_req_t req = {0};
	fake_query = query;
	return remote_http_command_handler(&req);
}

static void expect_status(const char *status)
{
	CHECK(strcmp(resp_status, status) == 0);
}

static void expect_error_status(const char *status)
{
	expect_status(status);
	CHECK(strstr(resp_body, "{\"error\":\"") != NULL);
}

static void test_missing_query(void)
{
	setup();
	CHECK(run("") == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Missing remote command (?c=)") == 0);
	CHECK(auth_calls == 0);
	CHECK(climate_calls == 0);
}

static void test_query_too_long(void)
{
	char query[80];
	setup();
	memset(query, 'a', sizeof(query) - 1U);
	query[sizeof(query) - 1U] = 0;
	CHECK(run(query) == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Remote command request is too long") == 0);
	CHECK(auth_calls == 0);
}

static void test_parse_errors(void)
{
	setup();
	CHECK(run("t=22.5") == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Missing remote command (?c=)") == 0);

	setup();
	CHECK(run("c=9") == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Unknown remote command") == 0);

	setup();
	CHECK(run("c=0&t=abc") == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Invalid temperature setpoint") == 0);

	setup();
	CHECK(run("c=0&o=8") == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Invalid climate option") == 0);
	CHECK(auth_calls == 0);
	CHECK(climate_calls == 0);
}

static void test_start_success(void)
{
	setup();
	CHECK(run("c=0&t=22.5&o=5") == ESP_OK);
	expect_status("");
	CHECK(strcmp(resp_body,
		"Remote command requested: start at 22.5 C, front defrost, wheel heat") == 0);
	CHECK(auth_calls == 1);
	CHECK(climate_calls == 1);
	CHECK(last_command == CLIMATE_CMD_START);
	CHECK(last_setpoint == 225);
	CHECK(last_options == 0x05);
}

static void test_setpoint_defaults_and_clamp(void)
{
	setup();
	CHECK(run("c=0") == ESP_OK);
	CHECK(climate_calls == 1);
	CHECK(last_setpoint == CLIMATE_SETPOINT_DEFAULT_TENTHS);
	CHECK(last_options == 0);

	setup();
	CHECK(run("c=0&t=35") == ESP_OK);
	CHECK(climate_calls == 1);
	CHECK(last_setpoint == CLIMATE_SETPOINT_MAX_TENTHS);
	CHECK(strstr(resp_body, "start at 32.0 C") != NULL);

	setup();
	CHECK(run("c=0&t=10") == ESP_OK);
	CHECK(climate_calls == 1);
	CHECK(last_setpoint == CLIMATE_SETPOINT_MIN_TENTHS);
	CHECK(strstr(resp_body, "start at 14.0 C") != NULL);
}

static void test_stop_success(void)
{
	setup();
	CHECK(run("c=1") == ESP_OK);
	expect_status("");
	CHECK(strcmp(resp_body, "Remote command requested: stop") == 0);
	CHECK(last_command == CLIMATE_CMD_STOP);
}

static void test_pin_refusals(void)
{
	setup();
	fake_auth = REMOTE_PIN_AUTH_DEFAULT;
	CHECK(run("c=0") == ESP_FAIL);
	expect_error_status("409 Conflict");
	CHECK(strstr(resp_body, "Set a remote-command PIN") != NULL);
	CHECK(auth_calls == 1);
	CHECK(climate_calls == 0);

	setup();
	fake_auth = REMOTE_PIN_AUTH_MISSING;
	CHECK(run("c=0") == ESP_FAIL);
	expect_error_status("401 Unauthorized");
	CHECK(strstr(resp_body, "Remote command PIN required") != NULL);

	setup();
	fake_auth = REMOTE_PIN_AUTH_WRONG;
	CHECK(run("c=0") == ESP_FAIL);
	expect_error_status("401 Unauthorized");
	CHECK(strstr(resp_body, "Incorrect PIN") != NULL);

	setup();
	fake_locked = true;
	fake_lock_message = "Too many attempts";
	CHECK(run("c=0") == ESP_FAIL);
	expect_error_status("429 Too Many Requests");
	CHECK(strcmp(resp_header_name, "Retry-After") == 0);
	CHECK(strcmp(resp_header_value, "60") == 0);
	CHECK(strstr(resp_body, "Too many attempts") != NULL);
	CHECK(auth_calls == 0);
	CHECK(climate_calls == 0);
}

static void test_climate_errors(void)
{
	setup();
	fake_climate_err = ESP_ERR_NOT_SUPPORTED;
	CHECK(run("c=0") == ESP_OK);
	expect_status("409 Conflict");
	CHECK(strstr(resp_body, "Independent Bus Mode") != NULL);

	setup();
	fake_climate_err = ESP_ERR_NOT_FOUND;
	CHECK(run("c=0") == ESP_OK);
	expect_status("409 Conflict");
	CHECK(strstr(resp_body, "No I-CAN heartbeat") != NULL);

	setup();
	fake_climate_err = ESP_ERR_INVALID_ARG;
	CHECK(run("c=0") == ESP_OK);
	expect_status("400 Bad Request");
	CHECK(strcmp(resp_body, "Unknown remote command 0") == 0);

	setup();
	fake_climate_err = ESP_ERR_INVALID_STATE;
	CHECK(run("c=0") == ESP_OK);
	expect_status("409 Conflict");
	CHECK(strstr(resp_body, "already running or a CAN bus is disabled") != NULL);

	setup();
	fake_climate_err = ESP_FAIL;
	CHECK(run("c=0") == ESP_OK);
	expect_status("500 Internal Server Error");
	CHECK(strcmp(resp_body, "Remote command failed") == 0);
}

int main(void)
{
	test_missing_query();
	test_query_too_long();
	test_parse_errors();
	test_start_success();
	test_setpoint_defaults_and_clamp();
	test_stop_success();
	test_pin_refusals();
	test_climate_errors();

	return test_report("test_remote_http");
}
