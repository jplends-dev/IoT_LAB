idf_component_register(
    SRCS "hello_world_main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_event
        esp_http_server
        esp_netif
        esp_system
        esp_wifi
        freertos
        nvs_flash
        esp_driver_ledc
        esp_driver_gpio
        
)