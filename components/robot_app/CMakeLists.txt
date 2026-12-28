idf_component_register(
    SRCS "robot_app.cpp" "robot_motor_calibration.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        log
        nvs_flash
        robot_hardware
        robot_control
        robot_ota
        robot_remote
        robot_telemetry
        esp_app_format
        esp_timer
        freertos
)
