idf_component_register(SRCS "main.cpp" "session.cpp" "network.cpp" "bluetooth.cpp"
                       INCLUDE_DIRS "." "../include"
                       REQUIRES esp_driver_gpio esp_app_format bootloader_support bt nvs_flash esp_wifi esp_netif esp_event esp_timer mbedtls)
