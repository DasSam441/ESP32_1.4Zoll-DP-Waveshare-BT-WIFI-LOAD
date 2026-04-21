idf_component_register(
    SRCS "bsp_display.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd esp_lcd_jd9853 esp_driver_ledc esp_driver_gpio esp_driver_spi
)
