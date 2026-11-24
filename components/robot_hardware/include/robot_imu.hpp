#pragma once

#include "esp_err.h"
#include <array>
#include <cstdint>

namespace robot_hardware
{
    using ImuOffsets = std::array<int16_t, 6>;

    esp_err_t init_imu();
    bool has_imu_offset_calibration();
    esp_err_t calibrate_imu_offsets();
    esp_err_t save_imu_offsets(const ImuOffsets& offsets);
    esp_err_t start_imu_dmp();
    bool imu_dmp_interrupt_pending();
    esp_err_t reset_imu_dmp_fifo();
    // Reads the oldest complete packet. NOT_FOUND means empty and INVALID_SIZE means overflow.
    // The pitch coordinate uses Elektor's 180-degree upright reference.
    esp_err_t read_imu_dmp_pitch(double& pitch_deg, bool& more_packets);
}
