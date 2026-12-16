// host-test stub for esp_ota_ops.h: enough types for config_server.c to
// compile. the OTA handlers are dropped by the linker in the host test.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_system.h"

#define OTA_SIZE_UNKNOWN ((size_t)-1)

typedef struct {
	uint32_t address;
	uint32_t size;
	uint8_t type;
	uint8_t subtype;
} esp_partition_t;

typedef struct {
	char version[32];
	char project_name[32];
} esp_app_desc_t;

typedef void *esp_ota_handle_t;

const esp_partition_t *esp_ota_get_boot_partition(void);
const esp_partition_t *esp_ota_get_running_partition(void);
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *start_from);
esp_err_t esp_ota_get_partition_description(const esp_partition_t *partition,
                                            esp_app_desc_t *app_desc);
esp_err_t esp_ota_begin(const esp_partition_t *partition, size_t image_size,
                        esp_ota_handle_t *out_handle);
esp_err_t esp_ota_write(esp_ota_handle_t handle, const void *data, size_t size);
esp_err_t esp_ota_abort(esp_ota_handle_t handle);
esp_err_t esp_ota_end(esp_ota_handle_t handle);
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *partition);
esp_err_t esp_partition_erase_range(const esp_partition_t *partition,
                                    size_t offset, size_t size);
const esp_app_desc_t *esp_app_get_description(void);
const char *esp_err_to_name(esp_err_t err);
