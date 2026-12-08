idf_component_register(
    SRCS
        "cloud.c"
        "main.c"
        "provisioning.c"
        "wifi_auth.c"
        "receive.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_http_client
        esp_wifi
        wpa_supplicant
        nvs_flash
        mbedtls
        esp_event
        esp_netif
        esp_system
        esp_driver_uart
        esp_driver_gpio
        esp_timer

    PRIV_REQUIRES
        network_provisioning
)
