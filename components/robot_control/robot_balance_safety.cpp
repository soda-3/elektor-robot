#include "robot_balance_safety.hpp"
#include <cmath>

namespace robot_control
{
    namespace
    {
        constexpr float minimum_voltage = 10.5f;
        constexpr float maximum_arm_tilt = 5.0f;
        constexpr float fall_tilt = 30.0f;
    }

    bool BalanceSafety::request_arm(float tilt_deg,
                                    float supply_voltage)
    {
        if (state_ != BalanceState::Disarmed)
            return false;

        if (!std::isfinite(tilt_deg) ||
            !std::isfinite(supply_voltage))
            return false;

        if (supply_voltage < minimum_voltage ||
            std::fabs(tilt_deg) > maximum_arm_tilt)
            return false;

        state_ = BalanceState::Armed;
        return true;
    }

    void BalanceSafety::update(float tilt_deg,
                               float supply_voltage,
                               bool sensors_ok)
    {
        if (state_ != BalanceState::Armed)
            return;

        if (!sensors_ok ||
            !std::isfinite(tilt_deg) ||
            !std::isfinite(supply_voltage) ||
            supply_voltage < minimum_voltage ||
            std::fabs(tilt_deg) >= fall_tilt)
        {
            state_ = BalanceState::Fault;
        }
    }

    void BalanceSafety::disarm()
    {
        if (state_ == BalanceState::Armed)
            state_ = BalanceState::Disarmed;
    }
}
