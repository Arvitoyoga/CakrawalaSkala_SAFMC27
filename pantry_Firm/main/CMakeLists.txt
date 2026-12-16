idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES elrs_rx esp_timer esp_driver_gpio esp_driver_ledc esp_rom
)
