// host-test stub for esp_http_server.h: the small part of the server API used
// by the config and remote-command handlers. tests provide the implementations.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>

#include "esp_err.h"

typedef void *httpd_handle_t;

typedef struct httpd_req {
	int unused;
	size_t content_len;
	httpd_handle_t handle;
	int method;
	const char *uri;
	void *user_ctx;
} httpd_req_t;

typedef enum {
	HTTP_GET = 0,
	HTTP_POST = 1,
} httpd_method_t;

typedef esp_err_t (*httpd_uri_handler_t)(httpd_req_t *r);

typedef struct httpd_uri {
	const char *uri;
	httpd_method_t method;
	httpd_uri_handler_t handler;
	void *user_ctx;
	bool is_websocket;
} httpd_uri_t;

typedef struct {
	bool lru_purge_enable;
	uint16_t max_uri_handlers;
	uint32_t stack_size;
	uint16_t server_port;
} httpd_config_t;

#define HTTPD_DEFAULT_CONFIG() \
	{ .lru_purge_enable = false, .max_uri_handlers = 0, .stack_size = 0, .server_port = 80 }

typedef enum {
	HTTPD_500_INTERNAL_SERVER_ERROR = 500,
	HTTPD_400_BAD_REQUEST = 400,
	HTTPD_408_REQ_TIMEOUT = 408,
	HTTPD_413_CONTENT_TOO_LARGE = 413,
} httpd_err_code_t;

typedef enum {
	HTTPD_WS_TYPE_TEXT = 1,
} httpd_ws_type_t;

typedef struct {
	uint8_t *payload;
	size_t len;
	httpd_ws_type_t type;
} httpd_ws_frame_t;

#define HTTPD_RESP_USE_STRLEN (-1)
#define HTTPD_SOCK_ERR_TIMEOUT (-3)
#define HTTPD_CONN_CLOSE_HEADER "Connection"

size_t httpd_req_get_url_query_len(httpd_req_t *req);
esp_err_t httpd_req_get_url_query_str(httpd_req_t *req, char *buf, size_t buf_len);
esp_err_t httpd_query_key_value(const char *qry, const char *key, char *val, size_t val_size);
esp_err_t httpd_req_get_hdr_value_str(httpd_req_t *req, const char *field,
                                      char *val, size_t val_len);
int httpd_req_to_sockfd(httpd_req_t *req);
esp_err_t httpd_resp_set_status(httpd_req_t *req, const char *status);
esp_err_t httpd_resp_set_type(httpd_req_t *req, const char *type);
esp_err_t httpd_resp_set_hdr(httpd_req_t *req, const char *field,
                             const char *value);
esp_err_t httpd_resp_send(httpd_req_t *req, const char *buf, ssize_t buf_len);
esp_err_t httpd_resp_sendstr(httpd_req_t *req, const char *str);
esp_err_t httpd_resp_send_err(httpd_req_t *req, httpd_err_code_t err,
                              const char *msg);
esp_err_t httpd_resp_send_500(httpd_req_t *req);
int httpd_req_recv(httpd_req_t *req, char *buf, size_t buf_len);

esp_err_t httpd_start(httpd_handle_t *handle, const httpd_config_t *config);
esp_err_t httpd_stop(httpd_handle_t handle);
esp_err_t httpd_register_uri_handler(httpd_handle_t handle, const httpd_uri_t *uri_handler);
esp_err_t httpd_register_basic_auth(httpd_handle_t handle);
esp_err_t httpd_queue_work(httpd_handle_t handle, void (*work_fn)(void *), void *arg);
esp_err_t httpd_ws_recv_frame(httpd_req_t *req, httpd_ws_frame_t *frame, size_t max_len);
esp_err_t httpd_ws_send_frame(httpd_req_t *req, httpd_ws_frame_t *frame);
esp_err_t httpd_ws_send_frame_async(httpd_handle_t hd, int fd, httpd_ws_frame_t *frame);
