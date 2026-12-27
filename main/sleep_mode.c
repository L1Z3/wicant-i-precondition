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
#include <string.h>
#include "comm_server.h"
#include "lwip/sockets.h"
#include "driver/twai.h"
#include "types.h"
#include "esp_timer.h"
#include "config_server.h"
#include "realdash.h"
#include "slcan.h"
#include "can.h"
#include "ble.h"
#include "wifi_network.h"
#include "esp_mac.h"
#include "esp_ota_ops.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "sleep_mode.h"
#include "ble.h"
#include "esp_sleep.h"
#include "lwip/sockets.h"
#include "lwip/dns.h"
#include "lwip/netdb.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "hw_config.h"
#include "math.h"
#include "dev_status.h"
#include "precondition.h"
#include "sleep_policy.h"

#define TAG 			  __func__

#define ADC_UNIT          ADC_UNIT_1
#define ADC_CONV_MODE     ADC_CONV_SINGLE_UNIT_1
#define ADC_ATTEN         VBAT_ADC_ATTEN
#define ADC_BIT_WIDTH     SOC_ADC_DIGI_MAX_BITWIDTH
#define ADC_READ_LEN      256

#define TIMES              256
#define WAKEUP_TIME_DELAY		(200*1000)
#define MQTT_CONNECTED_BIT 			BIT0
#define PUB_SUCCESS_BIT     		BIT1

static adc_channel_t voltage_adc_ch = VBAT_ADC_CHANNEL;
#if HW_HAS_CAR_ON_SENSE
static adc_channel_t car_on_sense_adc_ch = V_CAR_ON_ADC_CHANNEL;
#endif
static EventGroupHandle_t s_mqtt_event_group = NULL;
static float sleep_voltage = 13.1f;
static uint8_t enable_sleep = 0;
// Smart Sleep is running: sleep follows the buses, not the battery, and their
// traffic wakes the board (see sleep_policy_setup()). Constant false without
// an MCP2518FD, so that code drops out.
#if HW_HAS_MCP2518FD
static bool bus_sleep = false;
#else
static const bool bus_sleep = false;
#endif
// sleep_policy_polling_allowed(), as of the last pass of adc_task. True until
// sleep_mode_init(), which starts it false in Smart Sleep.
static volatile bool polling_allowed = true;
// Interface activity (sleep_mode_activity()) and OTA uploads keep the board
// awake: a handler that is talking to us must not be cut off by sleep.
static volatile uint32_t last_activity_ms = 0;
static volatile bool activity_seen = false;
static volatile uint32_t ota_busy = 0;
static QueueHandle_t voltage_queue = NULL;
static QueueHandle_t car_on_sense_voltage_queue = NULL;
adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t adc1_cali_chan0_handle = NULL;
#if HW_HAS_CAR_ON_SENSE
static adc_cali_handle_t adc1_cali_chan1_handle = NULL;
#endif

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    ESP_LOGD(TAG, "Event dispatched from event loop base=%s, event_id=%ld", base, event_id);
    esp_mqtt_event_handle_t event = event_data;
//    esp_mqtt_client_handle_t client = event->client;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT_EVENT_CONNECTED");
        xEventGroupSetBits(s_mqtt_event_group, MQTT_CONNECTED_BIT);
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "MQTT_EVENT_DISCONNECTED");
        xEventGroupClearBits(s_mqtt_event_group, MQTT_CONNECTED_BIT);
//        esp_mqtt_client_stop(client);
        break;

    case MQTT_EVENT_SUBSCRIBED:
        ESP_LOGI(TAG, "MQTT_EVENT_SUBSCRIBED, msg_id=%d", event->msg_id);
        break;
    case MQTT_EVENT_UNSUBSCRIBED:
        ESP_LOGI(TAG, "MQTT_EVENT_UNSUBSCRIBED, msg_id=%d", event->msg_id);
        break;
    case MQTT_EVENT_PUBLISHED:
        ESP_LOGI(TAG, "MQTT_EVENT_PUBLISHED, msg_id=%d", event->msg_id);
        xEventGroupSetBits(s_mqtt_event_group, PUB_SUCCESS_BIT);
        break;
    case MQTT_EVENT_DATA:
        ESP_LOGI(TAG, "MQTT_EVENT_DATA");
        printf("TOPIC=%.*s\r\n", event->topic_len, event->topic);
        printf("DATA=%.*s\r\n", event->data_len, event->data);
        break;
    case MQTT_EVENT_ERROR:
        ESP_LOGI(TAG, "MQTT_EVENT_ERROR");
//        if (event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
//            log_error_if_nonzero("reported from esp-tls", event->error_handle->esp_tls_last_esp_err);
//            log_error_if_nonzero("reported from tls stack", event->error_handle->esp_tls_stack_err);
//            log_error_if_nonzero("captured as transport's socket errno",  event->error_handle->esp_transport_sock_errno);
//            ESP_LOGI(TAG, "Last errno string (%s)", strerror(event->error_handle->esp_transport_sock_errno));
//
//        }
        break;
    default:
        ESP_LOGI(TAG, "Other event id:%d", event->event_id);
        break;
    }
}
static esp_mqtt_client_handle_t client = NULL;
static void mqtt_init(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
		.broker.address.uri = config_server_get_alert_url(),
		.broker.address.port = config_server_get_alert_port(),
		.credentials.username = config_server_get_alert_mqtt_user(),
		.credentials.authentication.password = config_server_get_alert_mqtt_pass(),
		.network.disable_auto_reconnect = true,
		.network.reconnect_timeout_ms = 4000,
//         .uri = config_server_get_alert_url(),
// 		.port = config_server_get_alert_port(),
// 		.username = config_server_get_alert_mqtt_user(),
// 		.password = config_server_get_alert_mqtt_pass(),
// //		.disable_auto_reconnect = 1,
// 		.reconnect_timeout_ms = 4000
    };
    ESP_LOGI(TAG, "mqtt_cfg.uri: %s", mqtt_cfg.broker.address.uri);
    if(client == NULL)
    {
    	client = esp_mqtt_client_init(&mqtt_cfg);
        /* The last argument may be used to pass data to the event handler, in this example mqtt_event_handler */
        esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
        esp_mqtt_client_start(client);
    }
    else
    {
    	esp_mqtt_client_reconnect(client);
    }

    EventBits_t bits = xEventGroupWaitBits(s_mqtt_event_group,
						MQTT_CONNECTED_BIT,
						pdFALSE,
						pdFALSE,
						pdMS_TO_TICKS(10000));
    if (bits & MQTT_CONNECTED_BIT)
    {
    	static char pub_data[128];
    	float batt_voltage = 0;
    	sleep_mode_get_voltage(&batt_voltage);
    	sprintf(pub_data, "{\"alert\": \"low_battery\", \"battery_voltage\": %f}", batt_voltage);
        int msg_id = esp_mqtt_client_publish(client, config_server_get_alert_topic(), pub_data, 0, 1, 0);
        ESP_LOGI(TAG, "publish, msg_id=%d", msg_id);

    }
    else
    {
    	ESP_LOGE(TAG, "unable to connect to broker...");
    }
}

static void calibration_init(adc_cali_handle_t *cali_handle, adc_channel_t adc_ch)
{
    esp_err_t ret = ESP_FAIL;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT,
		.chan = adc_ch,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BIT_WIDTH,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_config, cali_handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Calibration Success");
    } else {
        ESP_LOGW(TAG, "Calibration Failed");
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (ret != ESP_OK) 
	{
        ESP_LOGI(TAG, "calibration scheme version is %s", "Line Fitting");
        adc_cali_line_fitting_config_t cali_config = 
		{
            .unit_id = ADC_UNIT,
            .atten = ADC_ATTEN,
            .bitwidth = ADC_BIT_WIDTH,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, cali_handle);
        if (ret == ESP_OK) 
		{
            ESP_LOGI(TAG, "Calibration Success");
        } else {
            ESP_LOGW(TAG, "Calibration Failed");
        }
    }
#endif
}

void oneshot_adc_init(void)
{
    // Initialize ADC
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    // Configure ADC channels
    adc_oneshot_chan_cfg_t config = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BIT_WIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, voltage_adc_ch, &config));

    ESP_LOGI(TAG, "ADC channel: %d, Attenuation: %d", voltage_adc_ch, ADC_ATTEN);

    calibration_init(&adc1_cali_chan0_handle, voltage_adc_ch);

#if HW_HAS_CAR_ON_SENSE
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, car_on_sense_adc_ch, &config));

    ESP_LOGI(TAG, "ADC channel: %d, Attenuation: %d", car_on_sense_adc_ch, ADC_ATTEN);

    calibration_init(&adc1_cali_chan1_handle, car_on_sense_adc_ch);
#endif
}

esp_err_t read_ss_adc_voltage(float *voltage_out, adc_channel_t adc_ch)
{
    if (voltage_out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const int NUM_SAMPLES = 8; // Similar to conv_frame_size in continuous version
    uint32_t sum_raw = 0;
    uint32_t valid_samples = 0;
    uint32_t min_raw = UINT32_MAX;
    uint32_t max_raw = 0;
    int sum_voltage = 0;

    adc_cali_handle_t cali_handle = adc1_cali_chan0_handle;
#if HW_HAS_CAR_ON_SENSE
    if (adc_ch == car_on_sense_adc_ch)
    {
        cali_handle = adc1_cali_chan1_handle;
    }
#endif

    // Take multiple readings
    for (int i = 0; i < NUM_SAMPLES; i++)
	{
        int raw_value;
        esp_err_t ret = adc_oneshot_read(adc_handle, adc_ch, &raw_value);
        
        if (ret == ESP_OK && raw_value < 4096) {
            int voltage = 0;
            
            // Convert raw to voltage using calibration
            if (cali_handle != NULL)
			{
                ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw_value, &voltage));
            }
			else
			{
                voltage = (raw_value * 3300) / 4095;
            }
            
            sum_raw += raw_value;
            sum_voltage += voltage;
            valid_samples++;
            
            if (raw_value < min_raw) min_raw = raw_value;
            if (raw_value > max_raw) max_raw = raw_value;
            
            // Print first few samples for debugging
            if (valid_samples <= 5)
			{
                ESP_LOGI(TAG, "Sample[%d]: Chan=%d, Raw=%d, Voltage=%dmV", 
                        (int)valid_samples, adc_ch, raw_value, voltage);
            }
            
            // Small delay between readings
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    // Calculate averages
    if (valid_samples > 0)
	{
        int avg_raw = sum_raw / valid_samples;
        int avg_voltage = sum_voltage / valid_samples;
        float volt_rounded = (avg_voltage * (float)VBAT_SCALE_NUM) / (VBAT_SCALE_DEN * 1000.0f);

        volt_rounded = roundf(volt_rounded * 10.0f) / 10.0f;
        *voltage_out = volt_rounded;
        
        ESP_LOGI(TAG, "Summary: Raw=%d (min=%lu, max=%lu, avg of %lu), Voltage=%.2f V [%s]", 
                 avg_raw, min_raw, max_raw, valid_samples, *voltage_out,
                 cali_handle != NULL ? "CALIBRATED" : "UNCALIBRATED");
                 
        return ESP_OK;
    }
    
    return ESP_ERR_INVALID_STATE;  // No valid samples
}

#define RUN_STATE			0
#define	SLEEP_DETECTED		1
#define SLEEP_STATE			2
#define WAKEUP_STATE		3

// Without this, light sleep keeps the CPU powered: IDF only sets up the CPU's
// retention memory from esp_pm_configure(), which we don't use. ~650 uA on
// the S3 (esp_pm Kconfig), for ~13 KB of internal RAM with the cache tags.
// Taken at the first sleep, not at boot, and never freed: waking is a
// restart. If it fails, sleep goes on with the CPU powered.
static void sleep_cpu_power_down_once(void)
{
#if ESP_SLEEP_POWER_DOWN_CPU
	static bool tried = false;

	if(!tried)
	{
		tried = true;
		esp_err_t err = esp_sleep_cpu_retention_init();
		if(err != ESP_OK)
		{
			ESP_LOGE(TAG, "the CPU stays powered in sleep: %s", esp_err_to_name(err));
		}
	}
#endif
}

static void adc_task(void *pvParameters)
{
    esp_err_t ret;
    static uint8_t sleep_state = 0;
    static int64_t sleep_detect_time = 0;
    static int64_t wakeup_detect_time = 0;
    static int64_t pub_time = 0;
    static float alert_voltage = 0;
    static uint64_t alert_time;
    // Wi-Fi is torn down once per sleep entry, not on every timer wake. The
    // flag survives transitions into and out of WAKEUP_STATE.
    static bool sleep_teardown_done = false;
	uint64_t sleep_time = 0;
    alert_time = config_server_get_alert_time();
    alert_time *= (3600000000);
    ESP_LOGW(TAG, "%" PRIu64 "\n", alert_time);

    if(config_server_get_alert_volt(&alert_voltage) == -1)
    {
    	alert_voltage = 16.0f;
    }

    oneshot_adc_init();

	if(config_server_get_sleep_time((uint32_t*)&sleep_time) == -1)
	{
		sleep_time = 3;
	}
	sleep_time *= (60*1000000); //convert to microseconds

	// When a frame was last received, for bus sleep: polled once a loop
	uint32_t rx_frames = can_rx_frame_count();
	int64_t rx_seen_us = esp_timer_get_time();

    while(1)
    {
		float battery_voltage;
#if HW_HAS_CAR_ON_SENSE
        float car_on_sense_voltage;
#endif
        // Should the sleep detector start counting down, and is it time to come
        // back up? Both are false exactly at a threshold, which leaves the
        // current state alone (the pre-existing behaviour).
        bool sleep_wanted = false;
        bool awake_wanted = false;

    	ret = read_ss_adc_voltage(&battery_voltage, voltage_adc_ch);
		if(ret != ESP_OK)
		{
			ESP_LOGE(TAG, "read_ss_adc_voltage error");
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}
    	
#if HW_HAS_CAR_ON_SENSE
		ret = read_ss_adc_voltage(&car_on_sense_voltage, car_on_sense_adc_ch);
		if(ret != ESP_OK)
		{
			ESP_LOGE(TAG, "read_ss_adc_voltage error");
			vTaskDelay(pdMS_TO_TICKS(1000));
			continue;
		}
		xQueueOverwrite( car_on_sense_voltage_queue, &car_on_sense_voltage );
#endif
    	
    	battery_voltage += VBAT_READ_OFFSET_V;

    	xQueueOverwrite( voltage_queue, &battery_voltage );

        int64_t now = esp_timer_get_time();
        uint32_t frames = can_rx_frame_count();
        if(frames != rx_frames)
        {
            rx_frames = frames;
            rx_seen_us = now;
        }
        bool bus_idle = (now - rx_seen_us) > SLEEP_BUS_IDLE_US;

        // Smart Sleep (bus_sleep) follows the buses instead: see
        // sleep_policy_decide(). Otherwise:
        //
        // Car-off sleep (mode 2) uses the same setpoint as low-voltage sleep,
        // but a car that looks "on" inhibits sleeping and forces a wake. The
        // car looks on if either the hot-when-on sense pin is above the fixed
        // CAR_ON_THRESHOLD_V (pin-equipped boards only), or the CAN-derived
        // power state (0x038, or the 29-bit 0x00C03503 on Ioniq 6) is READY or
        // above: a charging session or the remote-wake transient. A plugged-in,
        // idle car reads 0x01 and stays sleepable.
        //
        // NOTE: neither signal is guaranteed to be reachable today, so this
        // condition may never fire on some setups. Without the sense pin the
        // first term is constant false; car_in_ready_or_above() stays false
        // until a power-status frame is seen, which the bus may never carry;
        // and once asleep the CAN buses are disabled, so it can no longer
        // change and the wake path falls back to the battery voltage crossing
        // the setpoint. Keep the condition anyway: it is the correct one
        // wherever those signals do exist.
        //
        // The two signals are not completely equivalent. The car-on sense pin
        // uses MODULE5 voltage, which is `HOT IN ON OR START`, so it also
        // asserts in the lower ON/not-READY state, whereas
        // car_in_ready_or_above() starts at READY (byte 0 >= 0x04).
#if HW_HAS_CAR_ON_SENSE
        bool car_on_pin = car_on_sense_voltage > CAR_ON_THRESHOLD_V;
#else
        bool car_on_pin = false;
#endif

        sleep_decision_t decision = sleep_policy_decide(enable_sleep, bus_sleep, battery_voltage,
                                                        sleep_voltage, car_on_pin, car_in_ready_or_above(),
                                                        bus_idle);
        // Web, TCP and OTA handlers are non-CAN activity: a request in the
        // last 60 s, or an OTA upload in progress, holds sleep off.
        if(sleep_policy_activity_busy((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS),
                                      last_activity_ms, activity_seen, ota_busy != 0))
        {
            decision.sleep = false;
            decision.wake = true;
        }
        sleep_wanted = decision.sleep;
        awake_wanted = decision.wake;
    	if(enable_sleep == 1 || enable_sleep == 2)
    	{
			switch(sleep_state)
			{
				case RUN_STATE:
				{
					if(sleep_wanted)
					{
						if(bus_sleep)
						{
							ESP_LOGI(TAG, "sleep condition met: buses quiet");
						}
						else
						{
#if HW_HAS_CAR_ON_SENSE
							ESP_LOGI(TAG, "sleep condition met: vbatt=%.2f car_on_sense=%.2f", battery_voltage, car_on_sense_voltage);
#else
							ESP_LOGI(TAG, "sleep condition met: vbatt=%.2f", battery_voltage);
#endif
						}
						sleep_detect_time = esp_timer_get_time();
						sleep_state++;
					}
					break;
				}
				case SLEEP_DETECTED:
				{
					if(awake_wanted)
					{
						if(bus_sleep)
						{
							ESP_LOGI(TAG, "sleep condition cleared: bus traffic or car on");
						}
						else
						{
							ESP_LOGI(TAG, "sleep condition cleared: vbatt=%.2f", battery_voltage);
						}
						sleep_state = RUN_STATE;
					}
					else if(sleep_policy_countdown_done(bus_sleep,
														esp_timer_get_time() - sleep_detect_time,
														sleep_time))
					{
						sleep_teardown_done = false;
						sleep_state = SLEEP_STATE;
					}

					break;
				}
				case SLEEP_STATE:
				{
					ESP_LOGI(TAG, "Go to sleep");
					if(awake_wanted)
					{
						wakeup_detect_time = esp_timer_get_time();
						ESP_LOGI(TAG, "wake up: vbatt=%.2f", battery_voltage);
						sleep_state = WAKEUP_STATE;
					}

					if(config_server_get_battery_alert_config())
					{
						// Always alert on the actual battery voltage; in car-off
						// mode the hot-when-on pin sits at 0V whenever the car
						// is off, which would false-alert.
						if(battery_voltage < alert_voltage)
						{
							ESP_LOGW(TAG, "battery alert!");
							if(((esp_timer_get_time() - pub_time) > alert_time) || (pub_time == 0))
							{
								pub_time = esp_timer_get_time();
								wifi_network_init(config_server_get_alert_ssid(), config_server_get_alert_pass());
								vTaskDelay(1000 / portTICK_PERIOD_MS);
								uint8_t count = 0;
								while(!wifi_network_is_connected())
								{
									vTaskDelay(1000 / portTICK_PERIOD_MS);
									if(count++ > 10)
									{
										break;
									}
								}
								if(wifi_network_is_connected())
								{
									ESP_LOGI(TAG, " wifi connectred try to publish");
									mqtt_init();
									EventBits_t bits = xEventGroupWaitBits(s_mqtt_event_group,
																			PUB_SUCCESS_BIT,
																			pdFALSE,
																			pdFALSE,
																			pdMS_TO_TICKS(10000));
									if (bits & PUB_SUCCESS_BIT)
									{
										ESP_LOGI(TAG, "publish ok");
										xEventGroupClearBits(s_mqtt_event_group, PUB_SUCCESS_BIT);
									}
									else
									{
										ESP_LOGE(TAG, "publish error");
									}
									esp_mqtt_client_disconnect(client);
									vTaskDelay(1000 / portTICK_PERIOD_MS);
								}
								// The alert brought Wi-Fi back up after the
								// sleep teardown, whether or not the connection
								// succeeded. Take it down again here; the
								// once-per-sleep teardown guard will not.
								wifi_network_deinit();
							}
						}
					}
					break;
				}
				case WAKEUP_STATE:
				{
					if(awake_wanted)
					{
						if((esp_timer_get_time() - wakeup_detect_time) > WAKEUP_TIME_DELAY)
						{
							ESP_LOGI(TAG, "Wake up now...");
							esp_restart();

						}
					}
					else
					{
						// back at or below the threshold before the delay
						// elapsed, so go back to sleep
						dev_status_clear_bits(DEV_AWAKE_BIT);
						dev_status_set_bits(DEV_SLEEP_BIT);
						sleep_state = SLEEP_STATE;
					}
					break;
				}
			}

			// After the state machine, so AutoPID is paused before can_park()
			// below takes the buses down
			bool parked = (sleep_state == SLEEP_STATE || sleep_state == WAKEUP_STATE);
			bool allowed = sleep_policy_polling_allowed(bus_sleep, battery_voltage, car_on_pin, parked);
			if(allowed != polling_allowed)
			{
				ESP_LOGI(TAG, "AutoPID polling %s", allowed ? "resumed" : "paused");
				polling_allowed = allowed;
			}

	//    	ESP_LOGI(TAG, "value: %u",adc_val);
			if(sleep_state == SLEEP_STATE)
			{
				// todo (trh): add config option to leave
				// can busses up in sleep.
				// Sleep is the one thing allowed to take MITM forwarding
				// down; waking is a restart, which locks it again
				bool park_now = sleep_policy_park_now(bus_sleep, !sleep_teardown_done);
				if(park_now)
				{
					can_park(bus_sleep);
				}
				// A timer wake re-enters this block; Wi-Fi is torn down on
				// the first pass only, or it would be deinitialized again on
				// every wake for the whole time the car is parked.
				if(!sleep_teardown_done)
				{
					sleep_teardown_done = true;
					ESP_LOGW(TAG, "sleeping");
					wifi_network_deinit();
				}
				if(park_now)
				{
					ble_disable();
				}
				if(bus_sleep)
				{
					sleep_cpu_power_down_once();
				}
				esp_sleep_enable_timer_wakeup(sleep_policy_timer_us(bus_sleep, can_wake_stuck()));
				esp_err_t slept = esp_light_sleep_start();
				// Bus traffic wakes the board at once: the head unit needs
				// the car now (Bluelink), and with nobody acknowledging its
				// frames it keeps repeating them until we're up. Light sleep
				// is refused if a wake pin is already low. The bitmap, since
				// the single wake cause reports the timer over GPIO.
				if(bus_sleep && (slept != ESP_OK
						|| (esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_GPIO))))
				{
					if(can_woke_on_traffic())
					{
						ESP_LOGI(TAG, "bus traffic, waking up");
						esp_restart();
					}
					// A stuck bus 0, whose wake is off now: back to sleep
					vTaskDelay(pdMS_TO_TICKS(100));
				}
			}
			else vTaskDelay(pdMS_TO_TICKS(1000));
    	}
    	else
    	{
    		vTaskDelay(pdMS_TO_TICKS(1000));
    	}
    }
}

int8_t sleep_mode_get_voltage(float *val)
{
	if(voltage_queue != NULL)
	{
		if(xQueuePeek( voltage_queue, val, 0 ))
		{
			return 1;
		}
		else return -1;
	}
	return -1;
}

bool sleep_mode_polling_allowed(void)
{
	return polling_allowed;
}

void sleep_mode_activity(void)
{
	last_activity_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
	activity_seen = true;
}

void sleep_mode_ota_busy(uint32_t source, bool busy)
{
	if (source == 0)
	{
		return;
	}
	if (busy)
	{
		__atomic_fetch_or(&ota_busy, source, __ATOMIC_SEQ_CST);
	}
	else
	{
		__atomic_fetch_and(&ota_busy, ~source, __ATOMIC_SEQ_CST);
	}
}

int8_t sleep_mode_get_car_on_sense_voltage(float *val)
{
	if(car_on_sense_voltage_queue != NULL)
	{
		if(xQueuePeek( car_on_sense_voltage_queue, val, 0 ))
		{
			return 1;
		}
		else return -1;
	}
	return -1;
}

int8_t sleep_mode_init(uint8_t config, float sleep_volt)
{
	sleep_setup_t setup = sleep_policy_setup(config, HW_HAS_MCP2518FD && config_server_get_fwd_en());
	enable_sleep = setup.mode;
#if HW_HAS_MCP2518FD
	bus_sleep = setup.bus_sleep;
#endif
	// The configured setpoint is the battery sleep threshold in every mode.
	// Car-off sleep additionally consults the fixed CAR_ON_THRESHOLD_V, but
	// only to decide whether the car looks on (see adc_task); the threshold is
	// never a setpoint. Note the setpoint is also the wake threshold: while
	// asleep the CAN buses are disabled, so on boards without the sense pin
	// battery voltage is the only wake signal, and a setpoint above the
	// running car's charging voltage (~14V) would keep the device asleep
	// indefinitely.
	sleep_voltage = sleep_volt;
	ESP_LOGW(TAG, "sleep_volt: %2.2f", sleep_voltage);
	polling_allowed = !bus_sleep;
	if(config == SLEEP_CONFIG_SMART && !bus_sleep)
	{
		ESP_LOGW(TAG, "Smart Sleep needs MITM forwarding on an EB-FD: car-off sleep instead");
	}
	if(bus_sleep)
	{
		ESP_LOGW(TAG, "Smart Sleep: sleep follows the buses, and their traffic wakes the board");
		// Now, so a bus that recovery has taken down when sleep comes can
		// still wake it
		can_set_bus_wake(true);
	}
	s_mqtt_event_group = xEventGroupCreate();
	voltage_queue = xQueueCreate(1, sizeof( float) );
	car_on_sense_voltage_queue = xQueueCreate(1, sizeof( float) );
	xTaskCreate(adc_task, "adc_task", 4096, (void*)AF_INET, 5, NULL);

	return 1;
}
