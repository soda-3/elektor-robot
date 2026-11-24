#include "robot_balance.hpp"
#include <algorithm>
#include <cstdlib>

namespace robot_control
{
    namespace
    {
        constexpr int maximum_pwm = 255;
    }

    double BalancePid::update(double pitch_deg, double target_deg)
    {
        constexpr double kp = 22.0;
        constexpr double ki = 40.0 * 0.01;
        constexpr double kd = 2.0 / 0.01;
        constexpr double limit = maximum_pwm;

        // PID_v1 scales I and D by its configured 10 ms period.
        const double error = target_deg - pitch_deg;
        integral_ = std::clamp(integral_ + ki * error, -limit, limit);
        const double input_change = pitch_deg - previous_pitch_deg_;
        previous_pitch_deg_ = pitch_deg;
        return std::clamp(kp * error + integral_ - kd * input_change, -limit, limit);
    }

    double drive_target(DriveDirection direction, double previous_target_deg)
    {
        switch (direction)
        {
            case DriveDirection::Neutral: return 178.0;     // changed from default 180.0
            case DriveDirection::Forward: return 179.0;     // changed from default 182.0
            case DriveDirection::Reverse: return 177.0;     // changed from default 178.0
            case DriveDirection::Left:
            case DriveDirection::Right: return previous_target_deg;
        }
        return 178.0;                                       // changed from default 180.0
    }

    BalancePwm balance_motor_pwm(double pid_output, DriveDirection direction,
                                 const MotorCalibration& calibration)
    {
        constexpr double turn_pwm = 40.0;
        const double turn_adjustment = pid_output < 0.0f ? -turn_pwm : turn_pwm;
        const auto apply_minimum = [&calibration](double value) {
            const int pwm = static_cast<int>(std::clamp(
                value, -static_cast<double>(maximum_pwm), static_cast<double>(maximum_pwm)));
            const int magnitude = std::max(std::abs(pwm), calibration.minimum_pwm);
            return pwm < 0 ? magnitude : -magnitude;
        };
        const int right = apply_minimum(
            pid_output + (direction == DriveDirection::Right ? turn_adjustment : 0.0f));
        const int left = apply_minimum(
            pid_output + (direction == DriveDirection::Left ? turn_adjustment : 0.0f));
        return {static_cast<int>(right * calibration.right_multiplier),
                static_cast<int>(left * calibration.left_multiplier)};
    }
}
