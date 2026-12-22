#pragma once

namespace robot_control
{
    enum class DriveDirection { Neutral, Forward, Reverse, Left, Right };

    struct BalancePwm
    {
        int right;
        int left;
    };

    struct MotorCalibration
    {
        int minimum_pwm = 43;
        double left_multiplier = 1.0;
        double right_multiplier = 1.01;
    };

    struct PidTerms
    {
        double p, i, d, output;
    };

    class BalancePid
    {
    public:
        explicit BalancePid(double initial_pitch_deg)
            : previous_pitch_deg_(initial_pitch_deg) {}

        double update(double pitch_deg, double target_deg);
        const PidTerms& terms() const { return terms_; }

    private:
        PidTerms terms_{};
        double integral_ = 0.0;
        double previous_pitch_deg_;
    };

    double drive_target(DriveDirection direction, double previous_target_deg);
    BalancePwm balance_motor_pwm(double pid_output, DriveDirection direction,
                                 const MotorCalibration& calibration = {});
}
