/*
 * This file is part of the WiCAN project.
 *
 * Copyright (C) 2022  Meatpi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include  "freertos/queue.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include <string.h>
#include "esp_timer.h"
#include "comm_server.h"
#include "lwip/sockets.h"
#include "driver/twai.h"
#include "driver/temperature_sensor.h"
#include "types.h"
#include "config_server.h"
#include "realdash.h"
#include "slcan.h"
#include "can.h"
#include "ble.h"
#include "ble_ota.h"
#include "wifi_network.h"
#include "esp_mac.h"
#include "esp_ota_ops.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "gvret.h"
#include "sleep_mode.h"
#include "elm327.h"
#include "mqtt.h"
#include "esp_mac.h"
#include "ftp.h"
#include "autopid.h"
#include "wc_mdns.h"
#include "hw_config.h"
#include "dev_status.h"
#include "precondition.h"
#include "beep.h"
#include "debug_logs.h"
#include "debug_logs_config.h"
#include "log_stream.h"

#define TAG 		__func__

// Compile-time timestamp source, logged at boot so a capture can be checked
// against the build that produced it. RTOS ticks pause in light sleep, so
// CONFIG_LOG_TIMESTAMP_SOURCE_SYSTEM is what makes sleep time visible.
#if CONFIG_LOG_TIMESTAMP_SOURCE_SYSTEM
#define LOG_TS_NAME "system"
#elif CONFIG_LOG_TIMESTAMP_SOURCE_SYSTEM_FULL
#define LOG_TS_NAME "system_full"
#elif CONFIG_LOG_TIMESTAMP_SOURCE_UNIX
#define LOG_TS_NAME "unix"
#elif CONFIG_LOG_TIMESTAMP_SOURCE_RTOS
#define LOG_TS_NAME "rtos"
#else
#define LOG_TS_NAME "none"
#endif

// The ESP32-S3 temperature sensor is a die/package proxy, not ambient. Log it
// slowly so it can be correlated with resets or CAN faults without adding load.
#define TEMP_PROXY_TAG 		"temp_proxy"
#define TEMP_PROXY_PERIOD_MS	60000

#define GPIO_OUTPUT_PIN_SEL  ((1ULL<<CONNECTED_LED_GPIO_NUM) | (1ULL<<ACTIVE_LED_GPIO_NUM) | (1ULL<<PWR_LED_GPIO_NUM))

static QueueHandle_t xMsg_Tx_Queue, xMsg_Rx_Queue, xmsg_ws_tx_queue, xmsg_ble_tx_queue, xmsg_obd_rx_queue, xmsg_mqtt_rx_queue;
static xdev_buffer ucTCP_RX_Buffer;
static xdev_buffer ucTCP_TX_Buffer;

static uint8_t protocol = SLCAN;

int FTP_TASK_FINISH_BIT = BIT2;
EventGroupHandle_t xEventTask;
static uint8_t mqtt_elm327_log_en = 0;
static uint8_t derived_mac_addr[6] = {0};
static uint8_t uid[16];
static uint8_t ble_uid[33];
static char hardware_version[16];
static char firmware_version[10];
// Wrapper so we can provide a function pointer for network readiness
static bool dbg_net_ready(void) { return wifi_network_is_connected(); }

static void log_can_to_mqtt(twai_message_t *frame, uint8_t type)
{
	static mqtt_can_message_t mqtt_msg;

	mqtt_msg.frame.extd = frame->extd;
	mqtt_msg.frame.rtr = frame->rtr;
	mqtt_msg.frame.ss = frame->ss;
	mqtt_msg.frame.self = frame->self;
	mqtt_msg.frame.dlc_non_comp = frame->dlc_non_comp;
	mqtt_msg.frame.identifier = frame->identifier;
	mqtt_msg.frame.data_length_code = frame->data_length_code;

	mqtt_msg.frame.data[0] = frame->data[0];
	mqtt_msg.frame.data[1] = frame->data[1];
	mqtt_msg.frame.data[2] = frame->data[2];
	mqtt_msg.frame.data[3] = frame->data[3];
	mqtt_msg.frame.data[4] = frame->data[4];
	mqtt_msg.frame.data[5] = frame->data[5];
	mqtt_msg.frame.data[6] = frame->data[6];
	mqtt_msg.frame.data[7] = frame->data[7];

	mqtt_msg.type = type;
	xQueueSend( xmsg_mqtt_rx_queue, ( void * ) &mqtt_msg, pdMS_TO_TICKS(0) );
}
static void process_led(bool state)
{
	static bool current_state;
	static int64_t last_change;

	if(!can_any_enabled())
	{
		gpio_set_level(ACTIVE_LED_GPIO_NUM, LED_OFF);
		current_state = 0;
		last_change = esp_timer_get_time();
	}

	if(esp_timer_get_time() - last_change < 20*1000)
	{
		return;
	}
	if(current_state != state)
	{
		last_change = esp_timer_get_time();
		current_state = state;
	}
	else
	{
		return;
	}
	if(state == 1)
	{
		gpio_set_level(ACTIVE_LED_GPIO_NUM, LED_ON);
	}
	else
	{
		gpio_set_level(ACTIVE_LED_GPIO_NUM, LED_OFF);
	}
}

//TODO: make this pretty?
void send_to_host(char* str, uint32_t len, QueueHandle_t *q)
{
	static xdev_buffer xsend_buffer;

	if(len == 0)
	{
		xsend_buffer.usLen = strlen(str);
	}
	else
	{
		xsend_buffer.usLen = len;
	}
	memcpy(xsend_buffer.ucElement, str, xsend_buffer.usLen);

	// Wait at most 100 ms rather than forever, so a stalled TCP session can
	// never wedge can_tx_task. The tcp tx task discards frames while
	// disconnected, so a full queue clears quickly and 100 ms is enough.
	if( xQueueSend( *q, ( void * ) &xsend_buffer, pdMS_TO_TICKS(100) ) != pdTRUE )
	{
		ESP_LOGW(TAG, "host TX queue full, response dropped");
	}

//	ESP_LOG_BUFFER_HEX(TAG, ucTCP_TX_Buffer.ucElement, xsend_buffer.usLen);
	memset(xsend_buffer.ucElement, 0, sizeof(xsend_buffer.ucElement));
	xsend_buffer.usLen = 0;
//	ESP_LOGI(TAG, "%s", str);
}

static void can_tx_task(void *pvParameters)
{
	while(1)
	{
		twai_message_t tx_msg;

		memset(ucTCP_RX_Buffer.ucElement,0, DEV_BUFFER_LENGTH);
		xQueueReceive(xMsg_Rx_Queue, &ucTCP_RX_Buffer, portMAX_DELAY);

		dev_status_wait_for_bits(DEV_AWAKE_BIT, portMAX_DELAY);

		ESP_LOGI(TAG, "----------");
		ESP_LOG_BUFFER_HEXDUMP(TAG, ucTCP_RX_Buffer.ucElement, ucTCP_RX_Buffer.usLen, ESP_LOG_INFO);
		ESP_LOGI(TAG, "----------");
		uint8_t* msg_ptr = ucTCP_RX_Buffer.ucElement;
		int temp_len = ucTCP_RX_Buffer.usLen;

		if(config_server_ws_connected())
		{
			if(ucTCP_RX_Buffer.dev_channel == DEV_WIFI_WS)
			{
				slcan_parse_str(msg_ptr, temp_len, &tx_msg, &xmsg_ws_tx_queue);
			}
		}
		if(protocol == SLCAN)
		{
			if(ucTCP_RX_Buffer.dev_channel == DEV_WIFI)
			{
				slcan_parse_str(msg_ptr, temp_len, &tx_msg, &xMsg_Tx_Queue);
			}
			else if(ucTCP_RX_Buffer.dev_channel == DEV_BLE)
			{
				slcan_parse_str(msg_ptr, temp_len, &tx_msg, &xmsg_ble_tx_queue);
			}
		}
		else if(protocol == REALDASH)
		{
			ESP_LOG_BUFFER_HEX(TAG, ucTCP_RX_Buffer.ucElement, ucTCP_RX_Buffer.usLen);

			if(real_dash_parse_66(&tx_msg, ucTCP_RX_Buffer.ucElement) == 0)
			{
				real_dash_parse_44(&tx_msg, ucTCP_RX_Buffer.ucElement, ucTCP_RX_Buffer.usLen);
			}

			tx_msg.self = 0;
			can_send(CAN_BUS_0, &tx_msg, portMAX_DELAY);
		}
		else if(protocol == SAVVYCAN)
		{
			gvret_parse(msg_ptr, temp_len, &tx_msg, &xMsg_Tx_Queue);
		}
		else if(protocol == OBD_ELM327)
		{
			if(ucTCP_RX_Buffer.dev_channel == DEV_WIFI)
			{
				elm327_process_cmd(msg_ptr, temp_len, &tx_msg, &xMsg_Tx_Queue);
			}
			else if(ucTCP_RX_Buffer.dev_channel == DEV_BLE)
			{
				elm327_process_cmd(msg_ptr, temp_len, &tx_msg, &xmsg_ble_tx_queue);
			}
		}
	}
}
#define HEAP_CAPS   (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#define PRECONDITION_TICK_PERIOD_US 40000
#define PRECONDITION_TASK_STACK_SIZE (3 * 1024)
#define PRECONDITION_TASK_PRIORITY 8

static TaskHandle_t precondition_task_handle = NULL;
static esp_timer_handle_t precondition_timer = NULL;

// The esp_timer task is shared and high priority, so its callback only wakes
// the dedicated worker. State-machine dispatch and CAN TX run from the worker;
// NVS-mirrored setting logic has its own lower-priority task.
static void precondition_timer_callback(void *arg)
{
	(void)arg;
	if(precondition_task_handle != NULL)
	{
		xTaskNotifyGive(precondition_task_handle);
	}
}

static void precondition_task(void *arg)
{
	(void)arg;
	while(1)
	{
		// The one-shot timer produces at most one notification before rearming.
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		if(dev_status_is_bit_set(DEV_AWAKE_BIT))
		{
			precondition_tick();
		}
		// Doing it this way (rather than a periodic 40ms timer) has the advantage
		// of ensuring at least 40ms elapse between each tick, even if the task
		// is scheduled late.
		ESP_ERROR_CHECK(esp_timer_start_once(precondition_timer,
				PRECONDITION_TICK_PERIOD_US));
	}
}

static void precondition_task_start(void)
{
	const esp_timer_create_args_t timer_args = {
		.callback = precondition_timer_callback,
		.name = "precondition",
	};
	ESP_ERROR_CHECK(esp_timer_create(&timer_args, &precondition_timer));

	BaseType_t created = xTaskCreate(precondition_task, "precondition_task",
			PRECONDITION_TASK_STACK_SIZE, NULL, PRECONDITION_TASK_PRIORITY,
			&precondition_task_handle);
	ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
	ESP_ERROR_CHECK(esp_timer_start_once(precondition_timer, PRECONDITION_TICK_PERIOD_US));
}

// ---------------------------------------------------------------------------
// Forward queue.
//
// The RX task feeds this queue and a separate task performs the actual
// can_send(). A dead or slow target bus (MCP2518FD error-passive at startup,
// 14 ms SPI transfers) must not block the RX task: dropping a forwarded frame
// is preferable to dropping bus-0 traffic and the GVRET stream.
//
// Only two-bus (MITM) builds need any of this. A single-bus build has no second
// bus to forward to, so it injects a modified duplicate straight from the RX
// task. The queue and its task cost 6 KB of queue plus a 3 KB stack, and on the
// 4 MB single-bus board (OBD-C3) those 9 KB were the difference between the
// config page loading and the WiFi driver running out of packet buffers
// mid-page.
// ---------------------------------------------------------------------------
#define CAN_FWD_DROP_LOG_INTERVAL_US (60LL * 1000 * 1000)
#define HOST_DROP_LOG_INTERVAL_US     (60LL * 1000 * 1000)

#if CAN_BUS_COUNT > 1
#define CAN_FWD_QUEUE_LEN 256
typedef struct {
	twai_message_t message;
	can_bus_t bus;
} can_fwd_item_t;

static QueueHandle_t can_fwd_queue = NULL;
#endif

static uint32_t can_fwd_dropped = 0;
static int64_t can_fwd_drop_log_us = 0;

// Dropping a forwarded frame is expected when the target bus is down or the
// queue is full; log the total at most once a minute so a saturated bus does
// not turn the drop path into a log flood.
static void can_fwd_count_drop(const char *why)
{
	can_fwd_dropped++;
	int64_t now = esp_timer_get_time();
	if (now - can_fwd_drop_log_us > CAN_FWD_DROP_LOG_INTERVAL_US)
	{
		can_fwd_drop_log_us = now;
		ESP_LOGW(TAG, "precondition fwd: %lu frames dropped (%s)",
				 (unsigned long)can_fwd_dropped, why);
	}
}

#if CAN_BUS_COUNT > 1
static void can_fwd_task(void *pvParameters)
{
	(void)pvParameters;
	can_fwd_item_t item;
	while (1)
	{
		if (xQueueReceive(can_fwd_queue, &item, portMAX_DELAY) != pdTRUE)
		{
			continue;
		}
		if (!can_is_forwardable(item.bus))
		{
			can_fwd_count_drop("target bus not forwardable");
			continue;
		}
		esp_err_t err = can_send(item.bus, &item.message, pdMS_TO_TICKS(2));
		if (err != ESP_OK)
		{
			can_fwd_count_drop("send failed");
		}
	}
}
#endif /* CAN_BUS_COUNT > 1 */

static void can_rx_task(void *pvParameters)
{
//	static uint32_t num_msg = 0;
	static int64_t time_old = 0;
	// MITM (bridge) vs parallel mode. Read once: a config change restarts
	// the firmware, and the task is created after the config is loaded.
	// Single-bus builds have nothing to bridge, so hardcode parallel there.
#if CAN_BUS_COUNT > 1
	const bool fwd_bridge_en = (config_server_get_fwd_en() != 0);
#else
	const bool fwd_bridge_en = false;
#endif
//	float bvoltage = 0;
//	time_old = esp_timer_get_time();
	while(1)
	{
        static twai_message_t rx_msg;
        static can_bus_t rx_bus;
//        esp_err_t ret = 0xFF;


//    	time_old = esp_timer_get_time();
//    	if((esp_timer_get_time() - time_old) > 1000000)
//    	{
//    		sleep_mode_get_voltage(&bvoltage);
//    		time_old = esp_timer_get_time();
//
//    		ESP_LOGI(TAG, "bvoltage: %f", bvoltage);
//    	}
        process_led(0);
        // static uint32_t min_heap = UINT32_MAX;
        // static uint32_t max_heap = 0;
        // uint32_t free_heap = heap_caps_get_free_size(HEAP_CAPS);
        
        // // Track min/max on every loop iteration
        // min_heap = (free_heap < min_heap) ? free_heap : min_heap;
        // max_heap = (free_heap > max_heap) ? free_heap : max_heap;

        // // Print only every second
        // if(esp_timer_get_time() - time_old > 1000*1000)
        // {
        //     time_old = esp_timer_get_time();
        //     ESP_LOGI(TAG, "heap current: %lu min: %lu max: %lu", free_heap, min_heap, max_heap);
        // }
		
		dev_status_wait_for_bits(DEV_AWAKE_BIT, portMAX_DELAY);

		// Block up to 10 ms for the first frame (keeps LED housekeeping above
		// running when idle), then drain the backlog without waiting. This
		// blocking is what makes prio 7 safe: the task only outranks the TCP
		// tasks while there is frame work to do.
        if (can_receive(&rx_msg, &rx_bus, pdMS_TO_TICKS(10)) != ESP_OK)
        {
            continue;
        }
        do
        {
            // Only GVRET/SavvyCAN and the precondition code are bus-aware;
            // the single-bus protocols (slcan/realdash/elm327/mqtt) see
            // CAN_BUS_0 traffic only.
            precondition_can_rx_hook(&rx_msg, rx_bus);
            {
                twai_message_t fwd_msg = rx_msg;
                can_bus_t fwd_bus;
                fwd_result_t fwd_result;
                bool fwd_wanted;
                if (fwd_bridge_en)
                {
                    // MITM bridge: forward all traffic to the other bus. The
                    // send is queued, never performed here, so a dead bus 1
                    // cannot throttle RX servicing or bus-0 GVRET streaming.
                    fwd_bus = (rx_bus == CAN_BUS_0) ? CAN_BUS_1 : CAN_BUS_0;
                    fwd_result = precondition_fwd_hook(&fwd_msg, fwd_bus);
                    fwd_wanted = (fwd_result != FWD_BLOCK);
                }
                else
                {
                    // Parallel mode and single-bus builds: no bridging; inject a
                    // modified duplicate alongside the original, on the bus it
                    // arrived on.
                    // precondition_fwd_hook only modifies CAR_BUS-bound frames,
                    // so bus 1 traffic is left alone.
                    fwd_bus = rx_bus;
                    fwd_result = precondition_fwd_hook(&fwd_msg, fwd_bus);
                    fwd_wanted = (fwd_result == FWD_MODIFIED);
                }
                if (fwd_wanted)
                {
                    if (!can_is_forwardable(fwd_bus))
                    {
                        can_fwd_count_drop("target bus not forwardable");
                    }
#if CAN_BUS_COUNT > 1
                    else
                    {
                        can_fwd_item_t fwd_item = {
                            .message = fwd_msg,
                            .bus = fwd_bus,
                        };
                        if (can_fwd_queue == NULL ||
                            xQueueSend(can_fwd_queue, &fwd_item, 0) != pdTRUE)
                        {
                            can_fwd_count_drop("forward queue full");
                        }
                    }
#else
                    else if (can_send(fwd_bus, &fwd_msg, pdMS_TO_TICKS(2)) != ESP_OK)
                    {
                        // Single-bus: no forwarding task, so the modified
                        // duplicate goes out from here. can_send() fails fast
                        // (2 ms) rather than blocking the RX task on a stalled
                        // bus.
                        can_fwd_count_drop("send failed");
                    }
#endif
                }
            }
//        	num_msg++;

        	process_led(1);

        	if(config_server_ws_connected() && rx_bus == CAN_BUS_0)
        	{
        		ucTCP_TX_Buffer.usLen = slcan_parse_frame(ucTCP_TX_Buffer.ucElement, &rx_msg);
				if(config_server_ws_connected())
				{
					xQueueSend( xmsg_ws_tx_queue, ( void * ) &ucTCP_TX_Buffer, pdMS_TO_TICKS(0) );
				}
        	}
        	//TODO: optimize, useless ifs
			if(tcp_port_open() || ble_connected() || mqtt_connected() || protocol == AUTO_PID )
			{
				memset(ucTCP_TX_Buffer.ucElement, 0, sizeof(ucTCP_TX_Buffer.ucElement));
				ucTCP_TX_Buffer.usLen = 0;

				if(protocol == SLCAN)
				{
					if(rx_bus == CAN_BUS_0)
					{
						ucTCP_TX_Buffer.usLen = slcan_parse_frame(ucTCP_TX_Buffer.ucElement, &rx_msg);
					}
				}
				else if(protocol == REALDASH)
				{
					if(rx_bus == CAN_BUS_0)
					{
						ucTCP_TX_Buffer.usLen = real_dash_set_66(&rx_msg, ucTCP_TX_Buffer.ucElement);
					}
				}
				else if(protocol == SAVVYCAN)
				{
					ucTCP_TX_Buffer.usLen = gvret_parse_can_frame(ucTCP_TX_Buffer.ucElement, &rx_msg, rx_bus);
				}
				else if(protocol == OBD_ELM327 || protocol == AUTO_PID)
				{
					// Let elm327.c decide which messages to process
					if(rx_bus == CAN_BUS_0 && elm327_ready_to_receive())
					{
						xQueueSend( xmsg_obd_rx_queue, ( void * ) &rx_msg, pdMS_TO_TICKS(0) );
					}
				}

				if(ucTCP_TX_Buffer.usLen != 0)
				{
					if(tcp_port_open())
					{
						// Zero timeout: never let a stalled TCP session block CAN rx.
						if(xQueueSend( xMsg_Tx_Queue, ( void * ) &ucTCP_TX_Buffer, pdMS_TO_TICKS(0) ) != pdTRUE)
						{
							// Count what never blocking for enqueue costs in terms of drops.
							static uint32_t host_drop_cnt = 0;
							static int64_t host_drop_log_us = 0;
							++host_drop_cnt;
							int64_t now = esp_timer_get_time();
							if (now - host_drop_log_us > HOST_DROP_LOG_INTERVAL_US)
							{
								host_drop_log_us = now;
								ESP_LOGW(TAG, "host stream: %lu frames dropped (TX queue full)",
								         (unsigned long)host_drop_cnt);
							}
						}
					}
					if(ble_connected())
					{
						xQueueSend( xmsg_ble_tx_queue, ( void * ) &ucTCP_TX_Buffer, pdMS_TO_TICKS(0) );
					}
				}
			}
			if(mqtt_connected() && rx_bus == CAN_BUS_0)
			{
				static mqtt_can_message_t mqtt_rx_msg;
				if(mqtt_elm327_log_en == 0)
				{
					mqtt_rx_msg.frame.extd = rx_msg.extd;
					mqtt_rx_msg.frame.rtr = rx_msg.rtr;
					mqtt_rx_msg.frame.ss = rx_msg.ss;
					mqtt_rx_msg.frame.self = rx_msg.self;
					mqtt_rx_msg.frame.dlc_non_comp = rx_msg.dlc_non_comp;
					mqtt_rx_msg.frame.identifier = rx_msg.identifier;
					mqtt_rx_msg.frame.data_length_code = rx_msg.data_length_code;

					mqtt_rx_msg.frame.data[0] = rx_msg.data[0];
					mqtt_rx_msg.frame.data[1] = rx_msg.data[1];
					mqtt_rx_msg.frame.data[2] = rx_msg.data[2];
					mqtt_rx_msg.frame.data[3] = rx_msg.data[3];
					mqtt_rx_msg.frame.data[4] = rx_msg.data[4];
					mqtt_rx_msg.frame.data[5] = rx_msg.data[5];
					mqtt_rx_msg.frame.data[6] = rx_msg.data[6];
					mqtt_rx_msg.frame.data[7] = rx_msg.data[7];

					mqtt_rx_msg.type = MQTT_CAN;
					xQueueSend( xmsg_mqtt_rx_queue, ( void * ) &mqtt_rx_msg, pdMS_TO_TICKS(0) );
				}
			}
        } while (can_receive(&rx_msg, &rx_bus, 0) == ESP_OK);
	}
}

static void can_fd_rx_task(void *pvParameters)
{
	while (1)
	{
		can_fd_message_t rx_msg;
		can_bus_t rx_bus;

		dev_status_wait_for_bits(DEV_AWAKE_BIT, portMAX_DELAY);
		if (can_receive_fd(&rx_msg, &rx_bus, portMAX_DELAY) != ESP_OK)
		{
			continue;
		}
		if (protocol != SAVVYCAN || !tcp_port_open())
		{
			continue;
		}
		xdev_buffer tx_buffer = {0};
		tx_buffer.usLen = gvret_parse_can_frame_fd(tx_buffer.ucElement, &rx_msg, rx_bus);
		if (tx_buffer.usLen != 0 &&
		    xQueueSend(xMsg_Tx_Queue, &tx_buffer, pdMS_TO_TICKS(0)) != pdTRUE)
		{
			static uint32_t fd_host_drop_cnt = 0;
			static int64_t fd_host_drop_log_us = 0;
			++fd_host_drop_cnt;
			int64_t now = esp_timer_get_time();
			if (now - fd_host_drop_log_us > HOST_DROP_LOG_INTERVAL_US)
			{
				fd_host_drop_log_us = now;
				ESP_LOGW(TAG, "host stream: %lu FD frames dropped (TX queue full)",
					 (unsigned long)fd_host_drop_cnt);
			}
		}
	}
}

static const char *reset_reason_name(esp_reset_reason_t reason)
{
	switch (reason) {
	case ESP_RST_UNKNOWN: return "unknown";
	case ESP_RST_POWERON: return "power-on";
	case ESP_RST_EXT: return "external";
	case ESP_RST_SW: return "software/esp_restart";
	case ESP_RST_PANIC: return "panic";
	case ESP_RST_INT_WDT: return "interrupt watchdog";
	case ESP_RST_TASK_WDT: return "task watchdog";
	case ESP_RST_WDT: return "other watchdog";
	case ESP_RST_DEEPSLEEP: return "deep sleep";
	case ESP_RST_BROWNOUT: return "brownout";
	case ESP_RST_SDIO: return "sdio";
	case ESP_RST_USB: return "usb";
	case ESP_RST_JTAG: return "jtag";
	case ESP_RST_EFUSE: return "efuse";
	case ESP_RST_PWR_GLITCH: return "power glitch";
	case ESP_RST_CPU_LOCKUP: return "cpu lockup";
	default: return "?";
	}
}

static void temperature_proxy_task(void *arg)
{
	temperature_sensor_handle_t sensor = (temperature_sensor_handle_t)arg;

	while (1)
	{
		// Re-enable per sample: the sensor is not retained across light sleep
		// unless the driver is configured with allow_pd, and one sample a
		// minute does not justify keeping it powered.
		esp_err_t err = temperature_sensor_enable(sensor);
		if (err == ESP_OK || err == ESP_ERR_INVALID_STATE)
		{
			float celsius = 0;
			err = temperature_sensor_get_celsius(sensor, &celsius);
			if (err == ESP_OK)
			{
				ESP_LOGI(TEMP_PROXY_TAG, "die %.1f C", celsius);
			}
			else
			{
				ESP_LOGW(TEMP_PROXY_TAG, "read failed: %s", esp_err_to_name(err));
			}
			temperature_sensor_disable(sensor);
		}
		else
		{
			ESP_LOGW(TEMP_PROXY_TAG, "enable failed: %s", esp_err_to_name(err));
		}

		vTaskDelay(pdMS_TO_TICKS(TEMP_PROXY_PERIOD_MS));
	}
}

void app_main(void)
{
	// Hook esp_log before anything else logs: from here on the device keeps a
	// RAM ring that /logs streams; nothing is written to flash.
	log_stream_init();

	esp_chip_info_t chip_info;

	esp_chip_info(&chip_info);
	ESP_LOGI(TAG, "===== boot: hw=%s git=%s idf=%s =====",
			 HARDWARE_VERSION, GIT_SHA, IDF_VER);
	ESP_LOGI(TAG, "boot: chip=%d rev=%d cores=%d | flash cfg=%s | psram total=%lu bytes "
			 "(SPIRAM=%d mode=%s) | partition table %s",
			 chip_info.model, chip_info.revision, (int)chip_info.cores,
			 CONFIG_ESPTOOLPY_FLASHSIZE,
			 (unsigned long)heap_caps_get_total_size(MALLOC_CAP_SPIRAM),
#if CONFIG_SPIRAM
			 1,
#else
			 0,
#endif
#if CONFIG_SPIRAM_MODE_OCT
			 "octal",
#else
			 "quad",
#endif
			 CONFIG_PARTITION_TABLE_CUSTOM_FILENAME);
	ESP_LOGI(TAG, "boot: reset reason=%d (%s), heap free=%lu internal=%lu largest=%lu",
			 esp_reset_reason(), reset_reason_name(esp_reset_reason()),
			 (unsigned long)esp_get_free_heap_size(),
			 (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			 (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));

	hw_config_log();

	dev_status_init();
	dev_status_set_bits(DEV_AWAKE_BIT);
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    gpio_config_t io_conf = {};
    //disable interrupt
    io_conf.intr_type = GPIO_INTR_DISABLE;
    //set as output mode
    io_conf.mode = GPIO_MODE_OUTPUT;
    //bit mask of the pins that you want to set,e.g.GPIO18/19
    io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
    //disable pull-down mode
    io_conf.pull_down_en = 0;
    //disable pull-up mode
    io_conf.pull_up_en = 0;
    //configure GPIO with the given settings
    gpio_config(&io_conf);

	gpio_set_level(CONNECTED_LED_GPIO_NUM, LED_OFF);
	gpio_set_level(ACTIVE_LED_GPIO_NUM, LED_OFF);

#ifdef CAN_STDBY_GPIO_NUM
    gpio_reset_pin(CAN_STDBY_GPIO_NUM);
    gpio_set_direction(CAN_STDBY_GPIO_NUM, GPIO_MODE_OUTPUT);
    gpio_set_level(CAN_STDBY_GPIO_NUM, 1);
    ESP_LOGI(TAG, "CAN transceiver STDBY GPIO%d -> 1 (standby) at boot", CAN_STDBY_GPIO_NUM);
#endif
#ifdef MCP2518FD_STDBY_GPIO_NUM
    gpio_reset_pin(MCP2518FD_STDBY_GPIO_NUM);
    gpio_set_direction(MCP2518FD_STDBY_GPIO_NUM, GPIO_MODE_OUTPUT);
    gpio_set_level(MCP2518FD_STDBY_GPIO_NUM, 1);
    ESP_LOGI(TAG, "TCAN3413 STB GPIO%d -> 1 (standby) at boot; the MCP2518FD "
             "controller is not asleep until bus 1 is enabled and disabled once",
             MCP2518FD_STDBY_GPIO_NUM);
#endif

    xMsg_Rx_Queue = xQueueCreate(16, sizeof( xdev_buffer) );
    // 512 slots (~33 KB): bigger than upstream 16; host streaming can burst
	// well ahead of Wi-Fi, and 128 slots filled during a single send() stall.
	xMsg_Tx_Queue = xQueueCreate(512, sizeof( xdev_buffer) );
    xmsg_ws_tx_queue = xQueueCreate(8, sizeof( xdev_buffer) );

	esp_ota_mark_app_valid_cancel_rollback();
//    xmsg_obd_rx_queue = xQueueCreate(100, sizeof( twai_message_t) );

    ESP_ERROR_CHECK(esp_read_mac(derived_mac_addr, ESP_MAC_WIFI_SOFTAP));
    sprintf((char *)ble_uid,"WiC_%02x%02x%02x%02x%02x%02x",
            derived_mac_addr[0], derived_mac_addr[1], derived_mac_addr[2],
            derived_mac_addr[3], derived_mac_addr[4], derived_mac_addr[5]);
    sprintf((char *)uid,"%02x%02x%02x%02x%02x%02x",
            derived_mac_addr[0], derived_mac_addr[1], derived_mac_addr[2],
            derived_mac_addr[3], derived_mac_addr[4], derived_mac_addr[5]);
	
	config_server_start(&xmsg_ws_tx_queue, &xMsg_Rx_Queue, CONNECTED_LED_GPIO_NUM, (char*)&uid[0]);
	// config_server_start loaded the config, so the configured log level takes
	// effect from here. The ring itself was allocated in log_stream_init().
	// One line that pins down exactly how this capture is configured; the
	// timestamp source is compile-time and easy to get wrong when only the
	// web UI setting is changed.
	ESP_LOGW(TAG, "logging: level=%d ring=%lu KB timestamp=%s",
			 (int)config_server_get_log_level(),
			 (unsigned long)(log_stream_size() / 1024), LOG_TS_NAME);
#if CONFIG_LOG_TIMESTAMP_SOURCE_RTOS
	ESP_LOGW(TAG, "logging: RTOS timestamps pause in light sleep; rebuild with "
			 "CONFIG_LOG_TIMESTAMP_SOURCE_SYSTEM to see real sleep time");
#endif

	// These services read wiring and preconditioning settings during initialization.
	beep_init();
	precondition_init();
	slcan_init(&send_to_host);

	int8_t can_datarate = config_server_get_can_rate();
	can_init();

	// Start the consumers before the first can_enable() below. The
	// 256-entry RX queue filled during boot in the can_re log (255 bus-0
	// and 38 bus-1 frames dropped) because can_rx_task was created after
	// the transports and Wi-Fi started.
#if CAN_BUS_COUNT > 1
	can_fwd_queue = xQueueCreate(CAN_FWD_QUEUE_LEN, sizeof(can_fwd_item_t));
	if (can_fwd_queue != NULL)
	{
		xTaskCreate(can_fwd_task, "can_fwd_task", 1024*3, NULL, 6, NULL);
	}
	else
	{
		ESP_LOGE(TAG, "can_fwd_queue create failed; forwarding disabled");
	}
#endif /* CAN_BUS_COUNT > 1 */

	// Prio 7: the CAN datapath must preempt the TCP streaming tasks (prio 5)
	// instead of timeslicing with them. Safe only because can_rx_task blocks
	// in can_receive() when idle (see the receive loop).
	xTaskCreate(can_rx_task, "can_rx_task", 1024*3, (void*)AF_INET, 7, NULL);
#if HW_HAS_MCP2518FD
	xTaskCreate(can_fd_rx_task, "can_fd_rx", 1024*4, NULL, 5, NULL);
#endif

	ESP_LOGI(TAG, "CAN config: protocol=%d fwd_en=%d | can0 rate_idx=%d mode=%d | can1 en=%d",
			 config_server_protocol(), config_server_get_fwd_en(), can_datarate,
			 config_server_get_can_mode(), config_server_get_can1_en());
#if CAN_BUS_COUNT > 1
	ESP_LOGI(TAG, "CAN config: can1 rate_idx=%d mode=%d", config_server_get_can1_rate(),
			 config_server_get_can1_mode());
#else
	ESP_LOGI(TAG, "CAN config: single-bus variant, bus 1 not present");
#endif

	if(can_datarate != -1)
	{
		can_set_bitrate(CAN_BUS_0, can_datarate);
	}
	else
	{
		ESP_LOGE(TAG, "error going to default CAN_500K");
		can_set_bitrate(CAN_BUS_0, CAN_500K);
	}

	if(config_server_get_can_mode() == CAN_NORMAL)
	{
		can_set_silent(CAN_BUS_0, 0);
	}
	else
	{
		can_set_silent(CAN_BUS_0, 1);
	}

#if CAN_BUS_COUNT > 1
	int8_t can1_datarate = config_server_get_can1_rate();

	if(can1_datarate != -1)
	{
		can_set_bitrate(CAN_BUS_1, can1_datarate);
	}
	else
	{
		ESP_LOGE(TAG, "error going to default CAN_500K on bus 1");
		can_set_bitrate(CAN_BUS_1, CAN_500K);
	}

	if(config_server_get_can1_mode() == CAN_NORMAL)
	{
		can_set_silent(CAN_BUS_1, 0);
	}
	else
	{
		can_set_silent(CAN_BUS_1, 1);
	}

	can_set_fd(CAN_BUS_1, config_server_get_can1_fd_enable(),
		   config_server_get_can1_fd_bitrate());

	if(config_server_get_can1_en())
	{
		ESP_LOGI(TAG, "can1: enabled by config, bringing bus 1 up");
		can_enable(CAN_BUS_1);
	}
	else
	{
		ESP_LOGW(TAG, "can1: disabled by config; bus 1 will not be initialised");
#if HW_HAS_MCP2518FD
		ESP_LOGW(TAG, "can1: disabled means the MCP2518FD is never created or put in "
				 "Low Power Mode; expect it to draw its normal operating current "
				 "while the rest of the device sleeps");
#endif
	}

	// MITM: the head unit reaches the rest of the bus only through us, so
	// both buses come up now, before any protocol is set up, and stay up
	if(config_server_get_fwd_en())
	{
		can_lock_bridge();
	}
#endif

	protocol = config_server_protocol();
//	protocol = OBD_ELM327;

	if(protocol == REALDASH)
	{
//		int can_datarate = config_server_get_can_rate();
		if(can_datarate != -1)
		{
			can_set_bitrate(CAN_BUS_0, can_datarate);
		}
		else
		{
			ESP_LOGE(TAG, "error going to default CAN_500K");
			can_set_bitrate(CAN_BUS_0, CAN_500K);
		}

		can_enable(CAN_BUS_0);
	}
	else if(protocol == SAVVYCAN)
	{
		gvret_init(&send_to_host);
		can_enable(CAN_BUS_0);
	}
	else if(protocol == OBD_ELM327)
	{
//		can_init(CAN_500K);
		can_set_bitrate(CAN_BUS_0, can_datarate);
		can_enable(CAN_BUS_0);
		xmsg_obd_rx_queue = xQueueCreate(32, sizeof( twai_message_t) );
		
		if(config_server_mqtt_en_config() && config_server_mqtt_elm327_log())
		{
			mqtt_elm327_log_en = config_server_mqtt_elm327_log();
			elm327_init(&send_to_host, &xmsg_obd_rx_queue, log_can_to_mqtt);
		}
		else
		{
			elm327_init(&send_to_host, &xmsg_obd_rx_queue, NULL);
		}
	}
	else if(protocol == AUTO_PID)
	{
		can_set_bitrate(CAN_BUS_0, can_datarate);
		can_enable(CAN_BUS_0);
		xmsg_obd_rx_queue = xQueueCreate(32, sizeof( twai_message_t) );
		
		elm327_init(&autopid_parser, &xmsg_obd_rx_queue, NULL);
		autopid_init((char*)&uid[0]);
	}

	if(config_server_mqtt_en_config())
	{
		can_set_bitrate(CAN_BUS_0, can_datarate);
		xmsg_mqtt_rx_queue = xQueueCreate(32, sizeof(mqtt_can_message_t) );
		can_enable(CAN_BUS_0);
		mqtt_init((char*)&uid[0], CONNECTED_LED_GPIO_NUM, &xmsg_mqtt_rx_queue);
	}
//	else if(protocol == MQTT)
//	{
//		xmsg_mqtt_rx_queue = xQueueCreate(100, sizeof( twai_message_t) );
//		can_init(CAN_500K);
//		can_enable(CAN_BUS_0);
//
//		mqtt_init((char*)&uid[0], CONNECTED_LED_GPIO_NUM, &xmsg_mqtt_rx_queue);
//	}


	ESP_LOGI(TAG, "boot CAN setup complete: protocol=%d, can0=%d, bus1_present=%d",
			 protocol, (int)can_is_enabled(CAN_BUS_0),
#if CAN_BUS_COUNT > 1
			 (int)can_is_enabled(CAN_BUS_1)
#else
			 0
#endif
			 );
	can_dump_diagnostics("boot");

	wifi_network_init(NULL, NULL);
	int32_t port = config_server_get_port();

	if(port == -1)
	{
		port = 3333;
	}

	if(protocol != AUTO_PID)
	{
		if(config_server_get_port_type() == UDP_PORT)
		{
			tcp_server_init(port, &xMsg_Tx_Queue, &xMsg_Rx_Queue, CONNECTED_LED_GPIO_NUM, 1);
		}
		else
		{
			tcp_server_init(port, &xMsg_Tx_Queue, &xMsg_Rx_Queue, CONNECTED_LED_GPIO_NUM, 0);
		}
	}
	
    if(config_server_get_ble_config())
    {
    	int pass = config_server_ble_pass();
    	xmsg_ble_tx_queue = xQueueCreate(100, sizeof( xdev_buffer) );
    	ble_init(&xmsg_ble_tx_queue, &xMsg_Rx_Queue, CONNECTED_LED_GPIO_NUM, pass, &ble_uid[0]);
    ble_ota_set_tx_queue(&xmsg_ble_tx_queue);
    }



    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_app_desc_t running_app_info;
	uint32_t firmware_ver_minor, firmware_ver_major;
    ESP_LOGI(TAG, "Running partition type %d subtype %d (offset 0x%08lx)",
             running->type, running->subtype, running->address);
    if (esp_ota_get_partition_description(running, &running_app_info) == ESP_OK)
    {
        ESP_LOGI(TAG, "Running firmware version: %s", running_app_info.version);
        ESP_LOGI(TAG, "Project Name: %s", running_app_info.project_name);

		if (sscanf(running_app_info.version, "v%ld.%ld", &firmware_ver_major, &firmware_ver_minor) == 2) 
		{
			sprintf(firmware_version, "%ld.%ld", firmware_ver_major, firmware_ver_minor);
			ESP_LOGI(TAG, "Firmware version: %s", firmware_version);
		} 
		else 
		{
			ESP_LOGI(TAG, "Failed to extract firmware version");
		}
		sprintf(hardware_version, "WiCAN-%s", HARDWARE_VERSION);
		ESP_LOGI(TAG, "Hardware version: %s", hardware_version);
    }
	wc_mdns_init((char*)uid, hardware_version, firmware_version);
	precondition_task_start();
    // Host commands such as SETUP_CANBUS and SETUP_FD can enable or reconfigure
    // a bus from this task. That path runs the MCP2518FD reset/configure code,
    // including the register dump, so 3 KB is not enough: enabling bus 1 from
    // the GVRET stream overflowed this stack and panicked the device.
    xTaskCreate(can_tx_task, "can_tx_task", 1024*8, (void*)AF_INET, 5, NULL);

    // sleep_config: 1 = low-voltage sleep, 2 = car-off sleep. Both run the
    // same state machine in sleep_mode.c and use sleep_voltage as the battery
    // sleep threshold; car-off sleep additionally refuses to sleep while the
    // car is awake (CAR_ON_THRESHOLD_V on the sense pin, or the CAN-derived
    // car_in_ready()). 
    uint8_t sleep_config = config_server_get_sleep_config();
	if(sleep_config == 1 || sleep_config == 2) // "enable" or "car_off"
	{
		float sleep_voltage = 0;

		if(config_server_get_sleep_volt(&sleep_voltage) != -1)
		{
			sleep_mode_init(sleep_config, sleep_voltage);
		}
		else
		{
			sleep_mode_init(0, 13.1f);
		}
	}
	else
	{
		sleep_mode_init(0, 13.1f);
	}

    gpio_set_level(PWR_LED_GPIO_NUM, PWR_LED_ON);
    

	// xEventTask = xEventGroupCreate();
	// xTaskCreate(ftp_task, "FTP", 1024*6, NULL, 2, NULL);
	// xEventGroupWaitBits( xEventTask,
	// FTP_TASK_FINISH_BIT, /* The bits within the event group to wait for. */
	// pdTRUE, /* BIT_0 should be cleared before returning. */
	// pdFALSE, /* Don't wait for both bits, either bit will do. */
	// portMAX_DELAY);/* Wait forever. */  
	// Boot always logs at the compiled-in default level; from here on the
	// configured post-boot level applies (default warn). CAN/ADC diagnostics
	// stay at Info even at the default Warn so a capture does not silently
	// omit the 60 s dump, ADC summaries or bus state recovery; Error/None
	// still means fully quiet.
	esp_log_level_t post_level = config_server_get_log_level();
	esp_log_level_set("*", post_level);
	if (post_level == ESP_LOG_WARN || post_level == ESP_LOG_INFO)
	{
		static const char *const diag_tags[] = {
			"can_dump_diagnostics",
			"read_ss_adc_voltage",
			"adc_task",
			"mcp251xfd",
			"can_mcp251xfd",
			"mcp251xfd_spi",
			"log_stream",
			"temp_proxy",
			"can_recovery_task",
			"can_enable",
			"can_disable",
			"can_bus1_create_node",
			"can_mcp2518fd_bus_init",
			"can_transceiver_standby",
		};
		for (size_t i = 0; i < sizeof(diag_tags) / sizeof(diag_tags[0]); i++)
		{
			esp_log_level_set(diag_tags[i], ESP_LOG_INFO);
		}
	}

	// A die-temperature trace is useful when chasing resets under load, but it
	// is not an ambient measurement. The task reads once a minute and does not
	// touch the CAN paths. The temp_proxy tag is included in diag_tags above,
	// so it follows the configured post-boot log level.
	temperature_sensor_config_t temp_cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
	temperature_sensor_handle_t temp_sensor = NULL;
	esp_err_t temp_err = temperature_sensor_install(&temp_cfg, &temp_sensor);
	if (temp_err == ESP_OK)
	{
		if (xTaskCreate(temperature_proxy_task, "temp_proxy", 4096, temp_sensor, 1, NULL) != pdPASS)
		{
			ESP_LOGE(TAG, "temperature proxy task create failed");
			temperature_sensor_uninstall(temp_sensor);
		}
	}
	else
	{
		ESP_LOGW(TAG, "temperature sensor unavailable: %s", esp_err_to_name(temp_err));
	}
	// esp_log_level_set("autopid_parser", ESP_LOG_ERROR);
	// esp_log_level_set("autopid_task", ESP_LOG_ERROR);
	// esp_log_level_set("elm327_process_cmd", ESP_LOG_ERROR);
	// esp_log_level_set("can_rx_task", ESP_LOG_INFO);
	// esp_log_level_set("read_ss_adc_voltage", ESP_LOG_NONE);

//     esp_log_level_set("MQTT_CLIENT", ESP_LOG_VERBOSE);
//     esp_log_level_set("transport_base", ESP_LOG_VERBOSE);
//     esp_log_level_set("esp-tls", ESP_LOG_VERBOSE);
//     esp_log_level_set("transport", ESP_LOG_VERBOSE);
//     esp_log_level_set("outbox", ESP_LOG_VERBOSE);

	// debug_logs_init(dbg_net_ready);
	// DEBUG_LOGI("INIT", "debug_logs initialized (UDP %s:%d) waiting for WiFi", DEBUG_LOGS_UDP_DEST_IP, DEBUG_LOGS_UDP_PORT);`
}
