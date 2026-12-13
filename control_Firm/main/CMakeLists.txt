idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES elrs_rx msp_reader ppm_out pedal_reader oled
)
