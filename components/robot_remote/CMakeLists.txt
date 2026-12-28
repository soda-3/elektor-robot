idf_component_register(
    SRCS "robot_remote.cpp" "wifi_store.cpp" "https_identity.cpp"
    INCLUDE_DIRS "include"
    EMBED_TXTFILES "robot_dashboard.html"
    REQUIRES esp_common
    PRIV_REQUIRES robot_ota esp_app_format esp_wifi esp_netif esp_event esp_hw_support bootloader_support
                  nvs_flash log esp_http_server esp_https_server esp_timer freertos mbedtls
)
