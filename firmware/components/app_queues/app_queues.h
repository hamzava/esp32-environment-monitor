#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "bme280_defs.h"
#include "ltr390uv.h"

extern QueueHandle_t bme280_queue;
extern QueueHandle_t ltr390_queue;

void app_queues_init(void);