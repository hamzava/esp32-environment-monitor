#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "app_queues.h"
#include "i2c.h"
#include "bme280_wrapper.h"
#include "ltr390_wrapper.h"
#include "ssd1306_wrapper.h"

static const char *TAG_SSD1306 = "SSD1306";

void task_ssd1306(void *pdParameters){

    bme280_values_t bme_values;
    ltr390_values_t ltr390_values;

    bool have_bme = false;
    bool have_ltr390 = false;
    bool flag = true;


    ESP_LOGI(TAG_SSD1306, "Display Task Started, stack HWM: %d bytes", uxTaskGetStackHighWaterMark(NULL));

    for(;;){

        if(xQueueReceive(bme280_queue, &bme_values, 0) == pdTRUE){
            have_bme = true;
        }

        if(xQueueReceive(ltr390_queue, &ltr390_values, 0) == pdTRUE){
            have_ltr390 = true;
        }

        // Display BME280 Data

        if(flag == true){

            if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(3000)) == pdTRUE){
            
                ESP_LOGI(TAG_SSD1306, "Display BME280 via Mutex");

            if(have_bme){
        
                    if(bme_values.valid){
                        display_weather_data(bme_values.temperature_c, bme_values.humidity_pct, bme_values.pressure_hpa);
                    }
                    else{
                        display_sensor_error("  BME280 Error");
                    }
            
                }

                xSemaphoreGive(i2c_mutex);
                flag = false;
            }

            vTaskDelay(pdMS_TO_TICKS(2000));

        }
        else{
                // Display LTR390 Data

            if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(3000)) == pdTRUE){

                ESP_LOGI(TAG_SSD1306, "Display LTR390 via Mutex");

                if(have_ltr390){
                
                    if(ltr390_values.valid){
                        display_ltr390_data(ltr390_values.ambient_light, ltr390_values.ultraviolet_index);
                    }
                    else{
                        display_sensor_error("  LTR390 Error");
                    }
                
                }
            
                xSemaphoreGive(i2c_mutex);
                
                flag = true;
            }
            
            vTaskDelay(pdMS_TO_TICKS(2000));
        
        }        
        

        static uint16_t cycle = 0;
        if (++cycle % 20 == 0) {
            ESP_LOGI(TAG_SSD1306, "Stack HWM: %d bytes", uxTaskGetStackHighWaterMark(NULL));
        }
        
        // Display refreshes at 4Hz (every 250ms)
        vTaskDelay(pdMS_TO_TICKS(250));
    }

    vTaskDelete(NULL);

}