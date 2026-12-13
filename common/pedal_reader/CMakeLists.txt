idf_component_register(
    SRCS "pedal_reader.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_timer
)
