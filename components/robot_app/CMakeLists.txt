idf_component_register(
    SRCS "robot_app.cpp"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        log
        robot_hardware
        robot_control
        esp_app_format
        esp_timer
        freertos
)
