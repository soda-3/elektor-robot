#include "robot_speed_control.hpp"
#include <algorithm>
#include <cmath>

namespace robot_control
{
    bool SpeedController::update(float measured_speed_rpm,
                                 float dt_s,
                                 float target_speed_rpm)
    {
        constexpr float kp = 0.02f;
        constexpr float ki = 0.01f;
        constexpr float maximum_tilt_deg = 2.0f;
        constexpr float maximum_integral = 100.0f;

        if (!std::isfinite(measured_speed_rpm) ||
            !std::isfinite(target_speed_rpm) ||
            !std::isfinite(dt_s) ||
            dt_s <= 0.0f || dt_s > 0.2f)
        {
            reset();
            return false;
        }

        float error = target_speed_rpm - measured_speed_rpm;

        if (!std::isfinite(error))
        {
            reset();
            return false;
        }

        float candidate_integral = std::clamp(
            integral_ + error * dt_s,
            -maximum_integral,
            maximum_integral);

        float candidate_output =
            kp * error + ki * candidate_integral;

        bool pushing_above_limit =
            candidate_output > maximum_tilt_deg && error > 0.0f;

        bool pushing_below_limit =
            candidate_output < -maximum_tilt_deg && error < 0.0f;

        if (!pushing_above_limit && !pushing_below_limit)
        {
            integral_ = candidate_integral;
        }

        target_tilt_deg_ = std::clamp(
            kp * error + ki * integral_,
            -maximum_tilt_deg,
            maximum_tilt_deg);

        return true;
    }

    void SpeedController::reset()
    {
        integral_ = 0.0f;
        target_tilt_deg_ = 0.0f;
    }
}
