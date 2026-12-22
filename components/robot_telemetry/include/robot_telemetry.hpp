#pragma once

#include "robot_balance.hpp"

namespace robot_telemetry
{
    void start();
    void voltage(float volts);
    void sample(double pitch, double target, int left_pwm, int right_pwm,
                robot_control::DriveDirection direction, const robot_control::PidTerms& pid);
}
