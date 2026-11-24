#pragma once

#include "robot_balance.hpp"
#include "esp_err.h"

namespace robot_app
{
    esp_err_t load_motor_calibration(robot_control::MotorCalibration& calibration);
    void run_motor_calibration();
}
