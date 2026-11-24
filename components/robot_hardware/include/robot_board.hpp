#pragma once

namespace robot_board
{
    constexpr int i2c_sda_pin = 5;
    constexpr int i2c_scl_pin = 4;
    constexpr int imu_interrupt_pin = 6;

    constexpr int motor_a_enable_pin = 46;
    constexpr int motor_a_input_1_pin = 7;
    constexpr int motor_a_input_2_pin = 18;
    constexpr int motor_a_encoder_1_pin = 16;
    constexpr int motor_a_encoder_2_pin = 17;

    constexpr int motor_b_enable_pin = 45;
    constexpr int motor_b_input_1_pin = 10;
    constexpr int motor_b_input_2_pin = 11;
    constexpr int motor_b_encoder_1_pin = 9;
    constexpr int motor_b_encoder_2_pin = 47;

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
