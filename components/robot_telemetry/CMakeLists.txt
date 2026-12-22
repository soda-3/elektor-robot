idf_component_register(
    SRCS "robot_telemetry.cpp"
    INCLUDE_DIRS "include"
    REQUIRES robot_control
    PRIV_REQUIRES
        robot_hardware
        robot_remote
        esp_timer
        freertos
        lwip
        log
)
