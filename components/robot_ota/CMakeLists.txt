idf_component_register(SRCS "robot_ota.cpp" INCLUDE_DIRS "include"
    EMBED_TXTFILES "release_public.pem"
    REQUIRES esp_http_server
    PRIV_REQUIRES app_update esp_app_format esp_http_client esp_partition
                  esp_timer mbedtls nvs_flash lwip esp_hw_support esp_system log)
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    if(NOT CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE OR NOT CONFIG_PARTITION_TABLE_CUSTOM
       OR NOT CONFIG_PARTITION_TABLE_CUSTOM_FILENAME STREQUAL "partitions_ota.csv")
        message(FATAL_ERROR "Run python3 tools/setup_ota.py before building")
    endif()
endif()
