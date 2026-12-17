idf_component_register(
    SRCS "passthru.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_ledc elrs nvs_flash
)
