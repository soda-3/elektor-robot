#pragma once

#include "esp_err.h"

namespace robot_hardware
{
    struct ImuReadings
    {
        float accel_x_m_s2 = 0.0f;
        float accel_y_m_s2 = 0.0f;
        float accel_z_m_s2 = 0.0f;
        float gyro_x_deg_s = 0.0f;
        float gyro_y_deg_s = 0.0f;
        float gyro_z_deg_s = 0.0f;
    };

    struct AccelCalibrationSamples
    {
        ImuReadings x_up, x_down, y_up, y_down, z_up, z_down;
    };

    esp_err_t init_imu();
    esp_err_t calibrate_gyro();
    esp_err_t read_imu(ImuReadings& readings);
    // Physical units, without saved accelerometer or gyroscope corrections.
    esp_err_t read_uncalibrated_imu(ImuReadings& readings);
    bool has_accel_calibration();
    esp_err_t capture_accel_pose(ImuReadings& average);
    esp_err_t calibrate_accel(const AccelCalibrationSamples& samples);
}