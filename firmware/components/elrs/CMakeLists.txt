idf_component_register(
    SRCS "elrs.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_timer motor nvs_flash
)
