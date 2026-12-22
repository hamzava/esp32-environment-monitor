#include <stdio.h>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "bme280_defs.h"
#include "bme280_wrapper.h"
#include "ssd1306.h"
#include "ssd1306_wrapper.h"
#include "i2c.h"
#include "ltr390_wrapper.h"
#include "ltr390uv.h"
#include "driver/gpio.h"
#include "app_queues.h"
#include "task_bme280.h"
#include "task_ltr390.h"
#include "task_ssd1306.h"

#define I2C_SDA         21
#define I2C_SCL         22

static const char *TAG_APP = "APP";

void app_main(void)
{    

    i2c_init(); 

    i2c_scan();

    ESP_LOGI(TAG_APP, "Starting Application");

    if(bme280_start(BME280_POWERMODE_NORMAL) == false){
        ESP_LOGE(TAG_APP, "BME280 not started, task will retry");
    }

    ltr390_cfg_and_init();

    app_queues_init();

    ssd1306_cfg_and_init();

    test_display();


    xTaskCreatePinnedToCore(task_bme280, "bme280", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(task_ltr390, "ltr390", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(task_ssd1306, "ssd1306", 4096, NULL, 2, NULL, 0);
    
    ESP_LOGI(TAG_APP, "BME280 and LTR390 task created — watching serial output");

    // while (1)
    // {      
    //     // bme280_read_values(&bme_values);

    //     // ESP_LOGI(TAG_APP, "Temp: %.1fC, Hum: %.1f%%, Pres: %.1fhPa",
    //     // bme_values.temperature_c,
    //     // bme_values.humidity_pct,
    //     // bme_values.pressure_hpa);

    //          display_weather_data(bme_values.temperature_c, bme_values.humidity_pct, bme_values.pressure_hpa);
       
    //     ltr390_data(&ltr390_values);

    //     ESP_LOGI(TAG_APP, "Ambient Light:%.2f, UV Index:%.2f",
    //     ltr390_values.ambient_light,
    //     ltr390_values.ultraviolet_index);
    //     display_ltr390_data(ltr390_values.ambient_light, ltr390_values.ultraviolet_index);
                
    // }

}
    


          
    
 


