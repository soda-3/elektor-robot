#include "robot_tilt.hpp"
#include <cmath>

namespace robot_control
{
    bool TiltEstimator::update(float accel_x_m_s2, float accel_z_m_s2,
                               float gyro_y_deg_s, float elapsed_seconds)
    {
        // Reject invalid data or a long sampling gap instead of returning a stale angle.
        if (!std::isfinite(accel_x_m_s2) || !std::isfinite(accel_z_m_s2) ||
            !std::isfinite(gyro_y_deg_s) || !std::isfinite(elapsed_seconds) ||
            elapsed_seconds <= 0.0f || elapsed_seconds > 0.1f)
            return false;
        float projection = std::hypot(accel_x_m_s2, accel_z_m_s2);
        if (!std::isfinite(projection) || projection < 1.0f) return false;

        constexpr float radians_to_degrees = 57.2957795f;
        float accel_angle = std::atan2(accel_x_m_s2, accel_z_m_s2) * radians_to_degrees;
        float next_angle = accel_angle;
        if (initialized_)
        {
            // Our observed X/Z tilt increases when gyro Y is negative.
            float predicted = angle_deg_ - gyro_y_deg_s * elapsed_seconds;
            if (!std::isfinite(predicted)) return false;

            // Complementary filter: gyro follows motion; gravity corrects slow drift.
            // Compute the weight from actual elapsed time, not a fixed sample rate.
            constexpr float time_constant_seconds = 0.5f;
            float alpha = time_constant_seconds / (time_constant_seconds + elapsed_seconds);
            float difference = std::remainder(accel_angle - predicted, 360.0f);
            next_angle = std::remainder(predicted + (1.0f - alpha) * difference, 360.0f);
        }
        angle_deg_ = next_angle;
        accel_angle_deg_ = accel_angle;
        initialized_ = true;
        return true;
    }
}

