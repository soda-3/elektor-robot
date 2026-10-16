#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    esp_err_t init_motors();

    esp_err_t set_motor_duty(float motor_a, float motor_b);

    esp_err_t stop_motors();
}
