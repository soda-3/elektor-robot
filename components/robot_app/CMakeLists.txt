idf_component_register(
    SRCS "robot_app.cpp" "robot_motor_calibration.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        log
        nvs_flash
        robot_hardware
        robot_control
        esp_app_format
        esp_timer
        freertos
)
