idf_component_register(SRCS "main.cpp" "session.cpp" "network.cpp" "bluetooth.cpp"
                       INCLUDE_DIRS "." "../include"
                       REQUIRES bootloader_support bt nvs_flash esp_wifi esp_netif esp_event esp_timer mbedtls)
