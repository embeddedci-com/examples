idf_component_register(SRCS "main.c" "gatt.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES bt nvs_flash esp_timer esp_driver_gpio esp_driver_uart esp_system)
