idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES msp_reader esp_timer esp_driver_gpio esp_driver_ledc
)