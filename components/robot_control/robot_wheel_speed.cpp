#include "robot_wheel_speed.hpp"
#include <cmath>
#include <cstdint>

namespace robot_control
{
    bool WheelSpeedEstimator::update(int right_count, int left_count,
                                     float elapsed_seconds)
    {
        constexpr float counts_per_revolution = 1320.0f;
        constexpr float seconds_per_minute = 60.0f;

        if (!std::isfinite(elapsed_seconds) || elapsed_seconds <= 0.0f)
            return false;

        if (!initialized_)
        {
            previous_right_count_ = right_count;
            previous_left_count_ = left_count;
            initialized_ = true;
            return true;
        }

        int64_t right_change =
            static_cast<int64_t>(right_count) - previous_right_count_;
        int64_t left_change =
            static_cast<int64_t>(left_count) - previous_left_count_;

        float right_speed =
            static_cast<float>(right_change) / elapsed_seconds;
        float left_speed =
            static_cast<float>(left_change) / elapsed_seconds;

        float right_rpm =
            right_speed * (seconds_per_minute / counts_per_revolution);
        float left_rpm =
            left_speed * (seconds_per_minute / counts_per_revolution);

        if (!std::isfinite(right_speed) || !std::isfinite(left_speed) ||
            !std::isfinite(right_rpm) || !std::isfinite(left_rpm))
            return false;

        speeds_.right_counts_per_second = right_speed;
        speeds_.left_counts_per_second = left_speed;
        speeds_.right_rpm = right_rpm;
        speeds_.left_rpm = left_rpm;

        previous_right_count_ = right_count;
        previous_left_count_ = left_count;
        return true;
    }
}
