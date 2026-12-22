#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "i2c.h"
#include "include/ltr390uv.h"
#include "include/ltr390_wrapper.h"


#define I2C_SDA         21
#define I2C_SCL         22
#define I2C_FREQ_HZ     100000
#define LTR390_ADDR     0x53
#include "freertos/semphr.h"

static const char *TAG_LTR390 = "LTR390";

ltr390uv_config_t ltr390_dev_cfg;
static ltr390uv_handle_t ltr390_dev_handle;

static uint8_t flag = 0;

static float lux = 0.0f;

static float uvi_temp = 0.0f;


void ltr390_cfg_and_init(void){

    ltr390_dev_cfg = (ltr390uv_config_t){                      
    .i2c_address               = LTR390_ADDR,
    .i2c_clock_speed           = I2C_FREQ_HZ,  
    .window_factor             = 1, 
    .operation_mode             =0,               
    .als_sensor_resolution     = LTR390UV_SR_16BIT,         
    .als_measurement_rate      = LTR390UV_MR_500MS,         
    .als_measurement_gain      = LTR390UV_MG_X3,            
    .uvs_sensor_resolution     = LTR390UV_SR_16BIT,         
    .uvs_measurement_rate      = LTR390UV_MR_500MS,         
    .uvs_measurement_gain      = LTR390UV_MG_X3,
    };

    ESP_LOGI(TAG_LTR390, "LTR390 Configuration Successful!");
    
    i2c_master_bus_handle_t bus = i2c_manager_get_bus();

    for(uint8_t i=0; i<10; i++){

        esp_err_t ret = i2c_master_probe(bus, LTR390_ADDR, 100);
        ESP_LOGI(TAG_LTR390, "Connecting to LTR390... Try #:%d\n", i );
        
        if (ret == ESP_OK)
        {   
            if(ltr390uv_init(bus, &ltr390_dev_cfg, &ltr390_dev_handle) == ESP_OK){
                ESP_LOGI(TAG_LTR390, "LTR390 Initialization Successful!");
                vTaskDelay(pdMS_TO_TICKS(100));
                break;
            }
            ESP_LOGE(TAG_LTR390, "LTR390 Initialization Failed!");
        }
        else{
            ESP_LOGI(TAG_LTR390, "LTR390 Initialization Failed!");
        }

    }

    esp_err_t ret = ltr390uv_enable(ltr390_dev_handle);
    if(ret != ESP_OK){
        ESP_LOGI(TAG_LTR390, "Unable to measure data from LTR390!");
    }
    else{
     
        ESP_LOGI(TAG_LTR390, "LTR390 Enabled Successfully!");

    }


}

bool ltr390_data(ltr390_values_t *out){

    esp_err_t ret = ESP_ERR_TIMEOUT;   // stays like this if we never get the mutex

    // Sensor was not found at boot, try again
    if(ltr390_dev_handle == NULL){

        if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
        {
            ltr390_cfg_and_init();
            xSemaphoreGive(i2c_mutex);
        }

        if(ltr390_dev_handle == NULL){
            out->valid = false;
            return false;
        }
    }

    if(flag == 0){
        
        // --- SET ALS MODE ---
        if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
        {
            ret = ltr390uv_set_mode(ltr390_dev_handle, 0);

            // After a power dip the sensor is in standby, so turn it on again
            if(ret == ESP_OK){
                ret = ltr390uv_enable(ltr390_dev_handle);
            }

            xSemaphoreGive(i2c_mutex);
        }

        if(ret == ESP_OK){

            ESP_LOGI(TAG_LTR390, "Mode Set to ALS");

            vTaskDelay(pdMS_TO_TICKS(500));  // outside mutex

            // --- READ ALS ---
            ret = ESP_ERR_TIMEOUT;

            if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
            {
                ESP_LOGI(TAG_LTR390, "Reading ALS");
                ret = ltr390uv_get_ambient_light(ltr390_dev_handle, &lux);
                xSemaphoreGive(i2c_mutex);
            }
        }

    }
    else{

        // --- SET UV MODE ---
        if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
        {
            ret = ltr390uv_set_mode(ltr390_dev_handle, 1);

            // After a power dip the sensor is in standby, so turn it on again
            if(ret == ESP_OK){
                ret = ltr390uv_enable(ltr390_dev_handle);
            }

            xSemaphoreGive(i2c_mutex);
        }

        if(ret == ESP_OK){

            ESP_LOGI(TAG_LTR390, "Mode Set to UV");

            vTaskDelay(pdMS_TO_TICKS(500));  // outside mutex

            // --- READ UV ---
            ret = ESP_ERR_TIMEOUT;

            if(xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(1000)) == pdTRUE)
            {
                ESP_LOGI(TAG_LTR390, "Reading UV");
                ret = ltr390uv_get_ultraviolet_index(ltr390_dev_handle, &uvi_temp);
                xSemaphoreGive(i2c_mutex);
            }
        }

    }

    out->ambient_light = lux;
    out->ultraviolet_index = uvi_temp;
    out->valid = (ret == ESP_OK);

    if(ret != ESP_OK){
        ESP_LOGE(TAG_LTR390, "LTR390 read failed: %s", esp_err_to_name(ret));
        return false;   // flag not changed, so same mode is tried again
    }

    // Switch between ALS and UV
    flag = !flag;

    return true;

}
