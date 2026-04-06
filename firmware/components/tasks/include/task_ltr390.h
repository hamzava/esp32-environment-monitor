#pragma once
#include "freertos/FreeRTOS.h"

// Task function signature — passed to xTaskCreatePinnedToCore
void task_ltr390(void *pvParameters);