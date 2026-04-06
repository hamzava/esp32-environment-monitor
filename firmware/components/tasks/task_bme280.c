#include "task_bme280.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bme280_wrapper.h"
#include "freertos/semphr.h"
#include "app_queues.h"
#include "i2c.h"

static const char *TAG_BME280TASK = "BME280_TASK";

void task_bme280(void *pvParameters){

    bme280_values_t values;

    ESP_LOGI(TAG_BME280TASK, "Task started, stack HWM: %d bytes", uxTaskGetStackHighWaterMark(NULL));

    for(;;)
    {

        // Take I2C Bus Mutex before any operation
        if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(3000)) == pdTRUE){

            bme280_read_values(&values);

            // Release the mutex after I2C is done

            xSemaphoreGive(i2c_mutex);

            // Send data to queue
            // use xOverwrite. Replaces old data with new, if queue is full

            xQueueOverwrite(bme280_queue, &values);

            ESP_LOGI(TAG_BME280TASK, "Temp: %.1fC  Hum: %.1f%%  Pres: %.1fhPa | HWM: %d",
                     values.temperature_c,
                     values.humidity_pct,
                     values.pressure_hpa,
                     uxTaskGetStackHighWaterMark(NULL));
        }
        else{

            ESP_LOGW(TAG_BME280TASK, "I2C Timeout - skipping read");

            }

            vTaskDelay(pdMS_TO_TICKS(2000));
    }

    vTaskDelete(NULL); // Never Reaches this Point

}

