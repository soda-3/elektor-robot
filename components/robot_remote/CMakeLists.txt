idf_component_register(
    SRCS "robot_remote.cpp" "wifi_store.cpp"
    INCLUDE_DIRS "include"
    EMBED_TXTFILES "robot_dashboard.html"
    REQUIRES esp_common
    PRIV_REQUIRES robot_ota esp_app_format esp_wifi esp_netif esp_event esp_hw_support bootloader_support
                  nvs_flash log esp_http_server esp_https_server esp_timer freertos mbedtls
)

# Each local build tree gets its own certificate. Never ship a shared private key.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(ROBOT_OTA_RELEASE)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE ROBOT_RELEASE=1)
        return()
    endif()
    set(cert "${CMAKE_CURRENT_BINARY_DIR}/robot_cert.pem")
    set(key "${CMAKE_CURRENT_BINARY_DIR}/robot_key.pem")
    if(NOT EXISTS "${cert}" OR NOT EXISTS "${key}")
        execute_process(
            COMMAND openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1
                    -nodes -days 3650 -subj /CN=Elektor-Robot
                    -keyout "${key}" -out "${cert}"
            COMMAND_ERROR_IS_FATAL ANY)
    endif()
    target_add_binary_data(${COMPONENT_LIB} "${cert}" TEXT)
    target_add_binary_data(${COMPONENT_LIB} "${key}" TEXT)
endif()
