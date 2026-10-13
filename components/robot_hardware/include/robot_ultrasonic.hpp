#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    esp_err_t init_ultrasonic();
    esp_err_t read_distance_cm(float& distance_cm);
}