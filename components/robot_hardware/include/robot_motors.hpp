#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    esp_err_t init_motors();

    esp_err_t set_motor_pwm(int motor_a, int motor_b);
}
