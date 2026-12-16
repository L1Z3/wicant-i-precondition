// Remote-command HTTP handlers: request validation, PIN refusal and the
// /precondition_climate_start endpoint. The heavy lifting lives in climate.c,
// remote_command.c and remote_pin.c; this layer is kept host-testable.
#pragma once

#include <stddef.h>

#include "esp_err.h"
#include "esp_http_server.h"

// Format the request peer's IPv4 address, or "unknown" when it is not
// available. Shared with the PIN-change handler in config_server.c.
void remote_http_client_ip(httpd_req_t *req, char *out, size_t out_len);

// Send a JSON {"error": ...} response. Returns the HTTP-layer send result.
esp_err_t remote_http_send_refusal(httpd_req_t *req, const char *status,
                                   const char *message);

// Send a refusal and return an error so a handler stops. The HTTP send result
// is not a permission result: ESP_OK means the refusal was delivered.
esp_err_t remote_http_refuse_and_stop(httpd_req_t *req, const char *status,
                                      const char *message);

// Authorize a request against X-Remote-Pin. Sends the refusal and returns
// non-OK when denied. Used for remote commands and the password reveal.
esp_err_t remote_http_require_pin(httpd_req_t *req, const char *action);

// Handler for /precondition_climate_start?c=&t=&o=.
esp_err_t remote_http_command_handler(httpd_req_t *req);

// Handler for /remote_pin, the Settings -> "Set PIN" endpoint.
esp_err_t remote_http_pin_handler(httpd_req_t *req);
