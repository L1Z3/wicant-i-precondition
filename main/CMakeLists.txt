# See the build system documentation in IDF programming guide
# for more information about component CMakeLists.txt files.
set(srcs "main.c" "comm_server.c" "config_server.c" "realdash.c" "slcan.c" "can.c" "ble.c" "wifi_network.c" "gvret.c" "elm327.c" "mqtt.c" "sleep_mode.c" "autopid.c" "expression_parser.c" "wc_mdns.c" "wc_timer.c" "dev_status.c" "utf8_utf16_converter.c" "hsm.c" "isotp_tx.c" "beep.c" "track_popup.c" "precondition.c" "climate.c" "remote_command.c" "remote_pin.c" "remote_http.c" "persistent_settings.c" "ble_ota.c")
set(requires   esp_driver_twai esp_twai_mcp2515 esp_twai_mcp251xfd esp_timer esp_wifi nvs_flash fatfs vfs driver esp-tls esp_adc esp_eth log app_update esp_http_server bt spiffs freertos mqtt json debug_logs ha_webhooks filesystem esp_driver_tsens mbedtls)
idf_component_register(
    SRCS "hw_config.c" "wc_timer.c" "autopid.c" "ftp.c" "" "${srcs}"        # list the source files of this component
    INCLUDE_DIRS "."    # optional, add here public include directories
    PRIV_INCLUDE_DIRS   # optional, add here private include directories
    REQUIRES   "${requires}"         # optional, list the public requirements (component names)
    PRIV_REQUIRES       # optional, list the private requirements
    EMBED_FILES "homepage_full.html"
)

# ESP-IDF's TWAI driver drops bus 0's RX FIFO overruns without a count; can.c
# counts them by wrapping the HAL read the driver's interrupt calls.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=twai_hal_read_rx_fifo")
