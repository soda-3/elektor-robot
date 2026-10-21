#pragma once

namespace robot_control
{
    enum class BalanceState
    {
        Disarmed,
        Armed,
        Fault
    };

    class BalanceSafety
    {
    public:
        bool request_arm(float tilt_deg, float supply_voltage);

        void update(float tilt_deg,
                    float supply_voltage,
                    bool sensors_ok);

        void disarm();

        BalanceState state() const
        {
            return state_;
        }

        bool motors_allowed() const
        {
            return state_ == BalanceState::Armed;
        }

    private:
        BalanceState state_ = BalanceState::Disarmed;
    };
}
