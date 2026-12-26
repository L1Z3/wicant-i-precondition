# See the build system documentation in IDF programming guide
# for more information about component CMakeLists.txt files.
set(srcs "main.c" "comm_server.c" "config_server.c" "realdash.c" "slcan.c" "can.c" "ble.c" "wifi_network.c" "gvret.c" "elm327.c" "mqtt.c" "sleep_mode.c" "autopid.c" "expression_parser.c" "wc_mdns.c" "wc_timer.c" "dev_status.c" "utf8_utf16_converter.c" "hsm.c" "isotp_tx.c" "beep.c" "track_popup.c" "precondition.c" "persistent_settings.c" "ble_ota.c")
set(requires   esp_driver_twai esp_twai_mcp2515 esp_twai_mcp251xfd esp_timer esp_wifi nvs_flash fatfs vfs driver esp-tls esp_adc esp_eth log app_update esp_http_server bt spiffs freertos mqtt json debug_logs ha_webhooks filesystem esp_driver_tsens)

# The readable source is homepage_full.html. Generate the minified copy in the
# build directory and embed that, so the source tree stays clean and each
# variant build gets its own output when the page grows #if blocks.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# CMAKE_SOURCE_DIR is not this project during IDF's component-requirements pass;
# CMAKE_CURRENT_LIST_DIR always points at main/.
get_filename_component(MAIN_DIR "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
get_filename_component(MINIFY_SCRIPT "${MAIN_DIR}/../tools/minify_html.py" ABSOLUTE)
set(HOMEPAGE_SOURCE   "${MAIN_DIR}/homepage_full.html")
set(HOMEPAGE_MINIFIED "${CMAKE_CURRENT_BINARY_DIR}/homepage_full.html")
set(HOMEPAGE_GZIP     "${HOMEPAGE_MINIFIED}.gz")

# IDF runs this file in script mode to collect component requirements; custom
# commands and targets are not scriptable there.
if(NOT CMAKE_SCRIPT_MODE_FILE)
    # Keep these in sync with main/hw_config.h. The HTML uses them to omit
    # controls the selected board cannot use.
    if(HARDWARE_VER_NAME STREQUAL "v300")
        set(WEB_UI_DEFINES -DCAN_BUS_COUNT=1 -DHW_HAS_CAR_ON_SENSE=0
                           -DHW_HAS_MCP2515=0 -DHW_HAS_MCP2518FD=0 -Deb-fd=0)
    elseif(HARDWARE_VER_NAME STREQUAL "proto")
        set(WEB_UI_DEFINES -DCAN_BUS_COUNT=2 -DHW_HAS_CAR_ON_SENSE=1
                           -DHW_HAS_MCP2515=1 -DHW_HAS_MCP2518FD=0 -Deb-fd=0)
    elseif(HARDWARE_VER_NAME STREQUAL "eb-fd")
        set(WEB_UI_DEFINES -DCAN_BUS_COUNT=2 -DHW_HAS_CAR_ON_SENSE=1
                           -DHW_HAS_MCP2515=0 -DHW_HAS_MCP2518FD=1 -Deb-fd=1)
    else()
        message(FATAL_ERROR "Unknown HARDWARE_VER_NAME '${HARDWARE_VER_NAME}'")
    endif()

    # Generate once at configure time so EMBED_FILES always has a concrete file.
    execute_process(
        COMMAND "${Python3_EXECUTABLE}" "${MINIFY_SCRIPT}" ${WEB_UI_DEFINES}
                "${HOMEPAGE_SOURCE}" "${HOMEPAGE_MINIFIED}"
        RESULT_VARIABLE minify_result
        OUTPUT_VARIABLE minify_output
        ERROR_VARIABLE  minify_error
    )
    if(NOT minify_result EQUAL 0)
        message(FATAL_ERROR "Web UI minification failed:\n${minify_output}${minify_error}")
    endif()
    message(STATUS "${minify_output}")

    # Regenerate during the build when the source or the minifier changes.
    add_custom_command(
        OUTPUT "${HOMEPAGE_MINIFIED}" "${HOMEPAGE_GZIP}"
        COMMAND "${Python3_EXECUTABLE}" "${MINIFY_SCRIPT}" ${WEB_UI_DEFINES}
                "${HOMEPAGE_SOURCE}" "${HOMEPAGE_MINIFIED}"
        DEPENDS "${HOMEPAGE_SOURCE}" "${MINIFY_SCRIPT}"
        COMMENT "Minifying homepage_full.html"
        VERBATIM
    )
    add_custom_target(minify_homepage DEPENDS "${HOMEPAGE_MINIFIED}" "${HOMEPAGE_GZIP}")
endif()

idf_component_register(
    SRCS "hw_config.c" "wc_timer.c" "autopid.c" "ftp.c" "" "${srcs}"        # list the source files of this component
    INCLUDE_DIRS "."    # optional, add here public include directories
    PRIV_INCLUDE_DIRS   # optional, add here private include directories
    REQUIRES   "${requires}"         # optional, list the public requirements (component names)
    PRIV_REQUIRES       # optional, list the private requirements
    EMBED_FILES "${HOMEPAGE_GZIP}"
)
if(NOT CMAKE_SCRIPT_MODE_FILE)
    add_dependencies(${COMPONENT_LIB} minify_homepage)
endif()

# ESP-IDF's TWAI driver drops bus 0's RX FIFO overruns without a count; can.c
# counts them by wrapping the HAL read the driver's interrupt calls.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=twai_hal_read_rx_fifo")
