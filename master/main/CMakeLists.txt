idf_component_register(
    SRCS "main.c" "monitor.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_driver_twai
        esp_driver_gpio
)
