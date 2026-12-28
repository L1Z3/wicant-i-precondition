#include "remote_http.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"
#include "lwip/sockets.h"

#include "climate.h"
#include "remote_command.h"
#include "remote_pin.h"

static const char *TAG = "remote_http";

void remote_http_client_ip(httpd_req_t *req, char *out, size_t out_len)
{
	struct sockaddr_storage ss;
	socklen_t ss_len = sizeof(ss);
	int fd = httpd_req_to_sockfd(req);

	out[0] = 0;
	if (fd >= 0 && getpeername(fd, (struct sockaddr *)&ss, &ss_len) == 0
			&& ss.ss_family == AF_INET)
	{
		struct sockaddr_in *sin = (struct sockaddr_in *)&ss;
		snprintf(out, out_len, "%s", inet_ntoa(sin->sin_addr));
	}
	if (out[0] == 0)
	{
		snprintf(out, out_len, "unknown");
	}
}

esp_err_t remote_http_send_refusal(httpd_req_t *req, const char *status,
                                   const char *message)
{
	cJSON *root = cJSON_CreateObject();
	if (root == NULL)
	{
		return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
	}
	cJSON_AddStringToObject(root, "error", message);
	char *body = cJSON_PrintUnformatted(root);
	cJSON_Delete(root);
	if (body == NULL)
	{
		return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
	}
	httpd_resp_set_status(req, status);
	httpd_resp_set_type(req, "application/json");
	esp_err_t err = httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
	free(body);
	return err;
}

esp_err_t remote_http_refuse_and_stop(httpd_req_t *req, const char *status,
                                      const char *message)
{
	esp_err_t err = remote_http_send_refusal(req, status, message);
	return err == ESP_OK ? ESP_FAIL : err;
}

// Returns ESP_OK when the request carries a valid PIN; otherwise sends the
// refusal and returns non-OK.
esp_err_t remote_http_require_pin(httpd_req_t *req, const char *action)
{
	char ip[32];
	char message[96];
	char header[REMOTE_PIN_MAX_LEN + 1];

	remote_http_client_ip(req, ip, sizeof(ip));

	if (remote_pin_locked_out(message, sizeof(message)))
	{
		ESP_LOGW(TAG, "%s from %s refused: locked out", action, ip);
		httpd_resp_set_hdr(req, "Retry-After", "60");
		return remote_http_refuse_and_stop(req, "429 Too Many Requests", message);
	}
	header[0] = 0;
	bool have_header = httpd_req_get_hdr_value_str(req, "X-Remote-Pin", header,
		sizeof(header)) == ESP_OK && header[0] != 0;

	switch (remote_pin_authorize(have_header ? header : NULL))
	{
		case REMOTE_PIN_AUTH_OK:
			ESP_LOGW(TAG, "%s from %s accepted", action, ip);
			return ESP_OK;
		case REMOTE_PIN_AUTH_DEFAULT:
			ESP_LOGW(TAG, "%s from %s refused: PIN is still the default", action, ip);
			return remote_http_refuse_and_stop(req, "409 Conflict",
				"Set a remote-command PIN in Settings before continuing");
		case REMOTE_PIN_AUTH_MISSING:
			// A missing header is a broken client, not a guess: it does not
			// count towards the lockout, which would otherwise let anyone
			// silence commands with three empty requests.
			ESP_LOGW(TAG, "%s from %s refused: no PIN", action, ip);
			return remote_http_refuse_and_stop(req, "401 Unauthorized", "Remote command PIN required");
		case REMOTE_PIN_AUTH_WRONG:
			ESP_LOGW(TAG, "%s from %s refused: wrong PIN", action, ip);
			return remote_http_refuse_and_stop(req, "401 Unauthorized", "Incorrect PIN");
	}
	return remote_http_refuse_and_stop(req, "500 Internal Server Error", "Remote command decision failed");
}

#define PIN_BODY_MAX 256

// Settings -> "Set PIN". Changing the PIN needs the current one, and while the
// default is still active it needs exactly that default, so nobody on the
// network can claim the car before the owner does.
esp_err_t remote_http_pin_handler(httpd_req_t *req)
{
	char body[PIN_BODY_MAX + 1];
	char ip[32];
	char message[96];

	remote_http_client_ip(req, ip, sizeof(ip));
	if (remote_pin_locked_out(message, sizeof(message)))
	{
		httpd_resp_set_hdr(req, "Retry-After", "60");
		return remote_http_refuse_and_stop(req, "429 Too Many Requests", message);
	}
	if (req->content_len == 0 || req->content_len > PIN_BODY_MAX)
	{
		return remote_http_send_refusal(req, "400 Bad Request", "PIN change body too large");
	}
	// The body can arrive in several pieces; read all of it before parsing.
	size_t received = 0;
	int timeouts = 0;
	while (received < (size_t)req->content_len)
	{
		int ret = httpd_req_recv(req, body + received, (size_t)req->content_len - received);
		if (ret == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5)
		{
			continue;
		}
		if (ret <= 0)
		{
			return remote_http_send_refusal(req, "400 Bad Request", "PIN change body missing");
		}
		timeouts = 0;
		received += (size_t)ret;
	}
	body[received] = 0;

	cJSON *root = cJSON_Parse(body);
	if (root == NULL)
	{
		return remote_http_send_refusal(req, "400 Bad Request", "Invalid JSON");
	}
	cJSON *old_item = cJSON_GetObjectItem(root, "old");
	cJSON *new_item = cJSON_GetObjectItem(root, "new");
	const char *old_pin = cJSON_IsString(old_item) ? old_item->valuestring : "";
	const char *new_pin = cJSON_IsString(new_item) ? new_item->valuestring : "";

	remote_pin_change_t change = remote_pin_change(old_pin, new_pin);
	cJSON_Delete(root);
	if (change == REMOTE_PIN_CHANGE_BAD_NEW)
	{
		return remote_http_send_refusal(req, "400 Bad Request",
			"The new PIN must be 6 to 32 printable characters");
	}
	if (change == REMOTE_PIN_CHANGE_WRONG_OLD)
	{
		ESP_LOGW(TAG, "Remote PIN change from %s refused: wrong current PIN", ip);
		return remote_http_send_refusal(req, "401 Unauthorized", "Current PIN is incorrect");
	}
	if (change == REMOTE_PIN_CHANGE_STORE_FAILED)
	{
		ESP_LOGE(TAG, "Failed to store the remote PIN");
		return remote_http_send_refusal(req, "500 Internal Server Error", "Could not store the PIN");
	}

	ESP_LOGW(TAG, "Remote command PIN changed from %s", ip);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_sendstr(req, "{\"ok\":true}");
	return ESP_OK;
}

// Remote command: replays one of the head unit's own sequences. The command
// index comes in as ?c=N, see climate.h for the list. The body says what
// happened; a queued command is always 200, while a malformed request is 400.
esp_err_t remote_http_command_handler(httpd_req_t *req)
{
	char query[64];
	remote_command_t command;
	remote_command_error_t parse_err;
	size_t query_len = httpd_req_get_url_query_len(req);

	if (query_len >= sizeof(query)) {
		httpd_resp_set_status(req, "400 Bad Request");
		httpd_resp_send(req, "Remote command request is too long",
						HTTPD_RESP_USE_STRLEN);
		return ESP_OK;
	}
	if (query_len == 0
			|| httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
		httpd_resp_set_status(req, "400 Bad Request");
		httpd_resp_send(req, "Missing remote command (?c=)",
						HTTPD_RESP_USE_STRLEN);
		return ESP_OK;
	}
	parse_err = remote_command_parse(query, &command);
	if (parse_err != REMOTE_COMMAND_OK) {
		const char *message = "Invalid remote command";
		switch (parse_err) {
		case REMOTE_COMMAND_MISSING_COMMAND:
			message = "Missing remote command (?c=)";
			break;
		case REMOTE_COMMAND_BAD_COMMAND:
			message = "Unknown remote command";
			break;
		case REMOTE_COMMAND_BAD_SETPOINT:
			message = "Invalid temperature setpoint";
			break;
		case REMOTE_COMMAND_BAD_OPTIONS:
			message = "Invalid climate option";
			break;
		case REMOTE_COMMAND_BAD_SEATS:
			message = "Invalid seat selection";
			break;
		case REMOTE_COMMAND_BAD_TEST_FLAGS:
			message = "Invalid test flags";
			break;
		default:
			break;
		}
		httpd_resp_set_status(req, "400 Bad Request");
		httpd_resp_send(req, message, HTTPD_RESP_USE_STRLEN);
		return ESP_OK;
	}

	esp_err_t pin_err = remote_http_require_pin(req, "Remote command");
	if (pin_err != ESP_OK) {
		return pin_err;
	}

	char resp_str[128];
	esp_err_t err = climate_request_start_temp(command.command,
											   command.setpoint_tenths,
											   command.options,
											   command.driver_seat,
											   command.passenger_seat,
											   command.rear_left_seat,
											   command.rear_right_seat,
							   command.test_flags);
	if (err == ESP_ERR_NOT_SUPPORTED) {
		// single-bus build, or can_fwd_mode is not independent: climate and
		// charge start/stop replay the car's I-CAN heartbeat and need both
		// buses as separate channels instead of the bridge
		httpd_resp_set_status(req, "409 Conflict");
		snprintf(resp_str, sizeof(resp_str),
				 "Climate and charge commands need Independent Bus Mode (Settings: CAN Connection Mode)");
	} else if (err == ESP_ERR_INVALID_ARG) {
		httpd_resp_set_status(req, "400 Bad Request");
		snprintf(resp_str, sizeof(resp_str), "Unknown remote command %u",
				 (unsigned)command.command);
	} else if (err == ESP_ERR_INVALID_STATE) {
		httpd_resp_set_status(req, "409 Conflict");
		snprintf(resp_str, sizeof(resp_str),
				 "Remote command already running or a CAN bus is disabled");
	} else if (err != ESP_OK) {
		httpd_resp_set_status(req, "500 Internal Server Error");
		snprintf(resp_str, sizeof(resp_str), "Remote command failed");
	} else if (command.command == CLIMATE_CMD_START) {
		snprintf(resp_str, sizeof(resp_str),
				 "Remote command requested: start at %u.%u C%s%s%s",
				 (unsigned)(command.setpoint_tenths / 10),
				 (unsigned)(command.setpoint_tenths % 10),
				 (command.options & CLIMATE_OPTION_FRONT_DEFROST) ? ", front defrost" : "",
				 (command.options & CLIMATE_OPTION_REAR_DEFROST) ? ", rear defrost" : "",
				 (command.options & CLIMATE_OPTION_STEERING_HEAT) ? ", wheel heat" : "");
	} else {
		snprintf(resp_str, sizeof(resp_str),
				 "Remote command requested: %s",
				 climate_command_label(command.command));
	}
	httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);
	return ESP_OK;
}
