#pragma once

namespace robot_control
{
    struct WheelSpeeds
    {
        float right_counts_per_second = 0.0f;
        float left_counts_per_second = 0.0f;
        float right_rpm = 0.0f;
        float left_rpm = 0.0f;
    };

    class WheelSpeedEstimator
    {
    public:
        bool update(int right_count, int left_count,
                    float elapsed_seconds);

        const WheelSpeeds& speeds() const
        {
            return speeds_;
        }

    private:
        bool initialized_ = false;
        int previous_right_count_ = 0;
        int previous_left_count_ = 0;
        WheelSpeeds speeds_;
    };
}
