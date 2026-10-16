idf_component_register(
    SRCS
        "robot_i2c.cpp"
        "robot_imu.cpp"
        "robot_voltage_monitor.cpp"
        "robot_motors.cpp"
        "robot_display.cpp"
        "robot_ultrasonic.cpp"
        "robot_encoders.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_common esp_driver_i2c
    PRIV_REQUIRES
        log
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_pcnt
        esp_driver_spi
        esp_lcd
        esp_lvgl_port
        lvgl
        esp_driver_rmt
        esp_rom
        nvs_flash
)
