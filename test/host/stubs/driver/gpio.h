// host-test stub for driver/gpio.h: the websocket LED is not exercised here.
#pragma once
#include <stdint.h>

void gpio_set_level(int gpio_num, uint32_t level);
