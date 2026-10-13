#include "robot_motors.hpp"
#include "robot_board.hpp"
#include "driver/gpio.h"

namespace robot_hardware
{
    esp_err_t init_motors()
    {
        esp_err_t result = gpio_set_level(
            static_cast<gpio_num_t>(robot_board::motor_a_enable_pin),
            0
        );

        if (result != ESP_OK)
        {
            return result;
        }

        result = gpio_set_level(
            static_cast<gpio_num_t>(robot_board::motor_b_enable_pin),
            0
        );

        if (result != ESP_OK)
        {
            return result;
        }

        gpio_config_t config = {};

        config.pin_bit_mask =
            (1ULL << robot_board::motor_a_enable_pin) |
            (1ULL << robot_board::motor_b_enable_pin);

        config.mode = GPIO_MODE_OUTPUT;
        config.pull_up_en = GPIO_PULLUP_DISABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;

        return gpio_config(&config);
    }
}