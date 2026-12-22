#include "app_queues.h"
#include "esp_log.h"
#include "bme280_wrapper.h"
#include "ltr390_wrapper.h"

static const char *TAG_QUEUE = "QUEUES";

QueueHandle_t bme280_queue = NULL;
QueueHandle_t ltr390_queue = NULL;

void app_queues_init(void){

        bme280_queue = xQueueCreate(1, sizeof(bme280_values_t));
        ltr390_queue = xQueueCreate(1, sizeof(ltr390_values_t));

        configASSERT(bme280_queue != NULL);
        configASSERT(ltr390_queue != NULL);
        
        ESP_LOGI(TAG_QUEUE, "Queues Initialised");

}