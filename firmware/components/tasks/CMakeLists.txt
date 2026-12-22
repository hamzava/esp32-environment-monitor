idf_component_register(
    SRCS 
    "task_bme280.c"
    "task_ltr390.c"
    "task_ssd1306.c"
    
    INCLUDE_DIRS "include" "."
    
    REQUIRES freertos bme_280 esp_ltr390 esp_ssd1306 app_queues i2c_driver)
