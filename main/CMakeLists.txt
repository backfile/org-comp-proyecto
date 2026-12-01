idf_component_register(SRCS "hello_world_main.c"
                       PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_timer
                       INCLUDE_DIRS "")
