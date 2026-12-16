idf_component_register(
    SRCS "elrs_rx.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_uart esp_timer freertos
)
