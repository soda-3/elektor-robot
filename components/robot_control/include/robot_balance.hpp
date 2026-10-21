#pragma once

namespace robot_control
{
    class BalanceController
    {
    public:
        bool update(float tilt_deg,
                    float tilt_rate_deg_s,
                    float target_tilt_deg = 0.0f);

        float command() const
        {
            return command_;
        }

    private:
        float command_ = 0.0f;
    };
}
