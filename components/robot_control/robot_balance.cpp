#include "robot_balance.hpp"
#include <algorithm>
#include <cmath>

namespace robot_control
{
    bool BalanceController::update(float tilt_deg,
                                   float tilt_rate_deg_s,
                                   float target_tilt_deg)
    {
        constexpr float kp = 0.06f;
        constexpr float kd = 0.004f;
        constexpr float maximum_command = 0.5f;

        if (!std::isfinite(tilt_deg) ||
            !std::isfinite(tilt_rate_deg_s) ||
            !std::isfinite(target_tilt_deg))
        {
            command_ = 0.0f;
            return false;
        }

        float tilt_error = tilt_deg - target_tilt_deg;

        float output =
            kp * tilt_error + kd * tilt_rate_deg_s;

        if (!std::isfinite(output))
        {
            command_ = 0.0f;
            return false;
        }

        command_ = std::clamp(
            output, -maximum_command, maximum_command);

        return true;
    }
}
