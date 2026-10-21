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
        constexpr float filter_time_s = 0.5f;
        constexpr float maximum_tilt_deg = 0.5f;
        constexpr float maximum_tilt_rate_deg_s = 0.25f;
        constexpr float maximum_integral_tilt_deg = 0.25f;
        constexpr float maximum_integral = maximum_integral_tilt_deg / ki;

        if (!std::isfinite(measured_speed_rpm) ||
            !std::isfinite(target_speed_rpm) ||
            !std::isfinite(dt_s) ||
            dt_s <= 0.0f || dt_s > 0.2f)
        {
            reset();
            return false;
        }

        if (!speed_initialized_)
        {
            filtered_speed_rpm_ = measured_speed_rpm;
            speed_initialized_ = true;
        }
        else
        {
            float alpha = dt_s / (filter_time_s + dt_s);
            filtered_speed_rpm_ =
                (1.0f - alpha) * filtered_speed_rpm_ +
                alpha * measured_speed_rpm;
        }

        float error = target_speed_rpm - filtered_speed_rpm_;
        if (!std::isfinite(error))
        {
            reset();
            return false;
        }

        float candidate_integral = std::clamp(
            integral_ + error * dt_s,
            -maximum_integral, maximum_integral);
        float candidate_output = kp * error + ki * candidate_integral;

        // Bound both the target angle and its change since the last update.
        float maximum_step = maximum_tilt_rate_deg_s * dt_s;
        float lower_limit = std::max(
            -maximum_tilt_deg, target_tilt_deg_ - maximum_step);
        float upper_limit = std::min(
            maximum_tilt_deg, target_tilt_deg_ + maximum_step);

        // Do not accumulate error that pushes further into either limit.
        bool pushing_above_limit =
            candidate_output > upper_limit && error > 0.0f;
        bool pushing_below_limit =
            candidate_output < lower_limit && error < 0.0f;

        if (!pushing_above_limit && !pushing_below_limit)
        {
            integral_ = candidate_integral;
        }

        float output = kp * error + ki * integral_;
        if (!std::isfinite(output))
        {
            reset();
            return false;
        }

        target_tilt_deg_ = std::clamp(output, lower_limit, upper_limit);
        return true;
    }

    void SpeedController::reset()
    {
        integral_ = 0.0f;
        target_tilt_deg_ = 0.0f;
        filtered_speed_rpm_ = 0.0f;
        speed_initialized_ = false;
    }
}
