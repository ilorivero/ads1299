idf_component_register(
    SRCS "main.c" "ads1299.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_timer freertos esp_rom esp_driver_gpio esp_driver_spi
)
