// host-test stub for esp_http_server.h: the small part of the server API used
// by the remote-command handlers. tests provide the implementations.
#pragma once

#include <stddef.h>
#include <sys/types.h>

#include "esp_err.h"

typedef struct httpd_req {
	int unused;
	size_t content_len;
} httpd_req_t;

typedef enum {
	HTTPD_500_INTERNAL_SERVER_ERROR = 500,
} httpd_err_code_t;

#define HTTPD_RESP_USE_STRLEN (-1)
#define HTTPD_SOCK_ERR_TIMEOUT (-3)

size_t httpd_req_get_url_query_len(httpd_req_t *req);
esp_err_t httpd_req_get_url_query_str(httpd_req_t *req, char *buf, size_t buf_len);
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
int httpd_req_recv(httpd_req_t *req, char *buf, size_t buf_len);
