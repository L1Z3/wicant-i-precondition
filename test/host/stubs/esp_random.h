// host-test stub for esp_random.h: the test supplies esp_fill_random() so the
// generated salt is deterministic.
#pragma once
#include <stddef.h>

void esp_fill_random(void *buf, size_t len);
