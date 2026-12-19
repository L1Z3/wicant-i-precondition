// host-test stub for components/ha_webhooks/ha_webhooks.h: config_server only
// initializes and registers the handlers at startup, which host tests do not
// run.
#pragma once

#include "esp_err.h"
#include "esp_http_server.h"

typedef struct ha_webhook_config {
	char url[192];
	bool enabled;
	int interval;
} ha_webhook_config_t;

esp_err_t ha_webhook_load_config(ha_webhook_config_t *cfg);
esp_err_t ha_webhook_save_config(const ha_webhook_config_t *cfg);
esp_err_t ha_webhooks_register_handlers(httpd_handle_t server);
esp_err_t ha_webhooks_init(void);
esp_err_t ha_webhooks_get_config(ha_webhook_config_t *out);
