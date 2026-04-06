#pragma once
#include "freertos/FreeRTOS.h"

// Task function signature — passed to xTaskCreatePinnedToCore
void task_ssd1306(void *pvParameters);