idf_component_register(SRCS 
                        "main.c"
                        INCLUDE_DIRS "."                            
                    REQUIRES bme_280 i2c_driver esp_ssd1306 esp_ltr390 app_queues tasks)