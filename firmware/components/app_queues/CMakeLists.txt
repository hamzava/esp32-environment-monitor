idf_component_register(
    SRCS "app_queues.c"
    INCLUDE_DIRS "."
    REQUIRES freertos bme_280 esp_ltr390)
