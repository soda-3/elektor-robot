#pragma once

namespace robot_control
{
    class TiltEstimator
    {
    public:
        // Positive tilt means positive accelerometer X when Z points upward.
        // gyro_y_deg_s is the calibrated sensor reading, before sign reversal.
        bool update(float accel_x_m_s2, float accel_z_m_s2,
                    float gyro_y_deg_s, float elapsed_seconds);
        float angle_deg() const { return angle_deg_; }
        float accel_angle_deg() const { return accel_angle_deg_; }

    private:
        bool initialized_ = false;
        float angle_deg_ = 0.0f;
        float accel_angle_deg_ = 0.0f;
    };
}
