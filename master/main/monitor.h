#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "esp_err.h"

typedef esp_err_t (*monitor_publish_fn)(uint32_t id, const uint8_t data[8]);
void monitor_init(monitor_publish_fn publish);
void monitor_receive(uint32_t id, const uint8_t data[8], TickType_t received);
void monitor_bms_pack(TickType_t received);
void monitor_tick(TickType_t now);
