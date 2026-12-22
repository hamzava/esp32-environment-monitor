#include "task_ltr390.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ltr390_wrapper.h"
#include "freertos/semphr.h"
#include "app_queues.h"
#include "i2c.h"

static const char *TAG_LTR390 = "LTR390_TASK";

void task_ltr390(void *pvParameters){

    ltr390_values_t values;
    ESP_LOGI(TAG_LTR390, "Task Started, stack HWM: %d bytes", uxTaskGetStackHighWaterMark(NULL));

    for (;;)
    {
            ltr390_data(&values);

            xQueueOverwrite(ltr390_queue, &values);

            if(values.valid){
                ESP_LOGI(TAG_LTR390, "ALS: %.2f  UVI: %.2f | HWM: %d",
                         values.ambient_light,
                         values.ultraviolet_index,
                         uxTaskGetStackHighWaterMark(NULL));
            }

            vTaskDelay(pdMS_TO_TICKS(1000));

    }

    vTaskDelete(NULL); // Never Reaches this Point

}
