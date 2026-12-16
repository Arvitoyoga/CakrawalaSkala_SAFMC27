idf_component_register(
    SRCS "msp_reader.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_timer freertos
)