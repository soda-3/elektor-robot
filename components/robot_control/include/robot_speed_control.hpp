#pragma once

namespace robot_control
{
    class SpeedController
    {
    public:
        bool update(float measured_speed_rpm,
                    float dt_s,
                    float target_speed_rpm = 0.0f);

        void reset();

        float target_tilt_deg() const
        {
            return target_tilt_deg_;
        }

    private:
        float integral_ = 0.0f;
        float target_tilt_deg_ = 0.0f;
        float filtered_speed_rpm_ = 0.0f;
        bool speed_initialized_ = false;
    };
}
