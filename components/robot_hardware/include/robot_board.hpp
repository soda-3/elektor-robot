#pragma once

namespace robot_board
{
    constexpr int i2c_sda_pin = 5;
    constexpr int i2c_scl_pin = 4;

    constexpr int motor_a_enable_pin = 46;
    constexpr int motor_b_enable_pin = 45;

    constexpr int display_cs_pin = 15;
    constexpr int display_mosi_pin = 13;
    constexpr int display_clock_pin = 14;
    constexpr int display_dc_pin = 21;
    constexpr int display_backlight_pin = 48;

    constexpr int display_reset_pin = -1;

    constexpr int display_width = 320;
    constexpr int display_height = 240;

    constexpr int ultrasonic_trigger_pin = 3;
    constexpr int ultrasonic_echo_pin = 8;
}