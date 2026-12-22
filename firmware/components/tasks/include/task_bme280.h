#pragma once
#include "freertos/FreeRTOS.h"

// Task function signature — passed to xTaskCreatePinnedToCore
void task_bme280(void *pvParameters);