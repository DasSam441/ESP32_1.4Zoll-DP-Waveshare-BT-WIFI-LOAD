idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_bsp esp_event esp_netif esp_timer esp_wifi bt nvs_flash esp_driver_i2c
)
