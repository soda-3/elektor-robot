#include "robot_imu.hpp"
#include "robot_i2c.hpp"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace robot_hardware
{
    namespace
    {
        constexpr char tag[] = "robot_imu";
        constexpr float gravity = 9.80665f;
        i2c_master_dev_handle_t imu_handle = nullptr;
        bool ready = false;
        float gyro_bias[3] = {};

        struct AccelCalibration
        {
            float offset[3] = {};
            float matrix[3][3] = {{1.0f, 0.0f, 0.0f},
                                  {0.0f, 1.0f, 0.0f},
                                  {0.0f, 0.0f, 1.0f}};
        };
        AccelCalibration accel_calibration;
        bool accel_calibration_loaded = false;

        esp_err_t write_register(uint8_t address, uint8_t value)
        {
            const uint8_t message[2] = {address, value};
            return i2c_master_transmit(imu_handle, message, sizeof(message), 100);
        }

        int16_t decode_signed(uint8_t high, uint8_t low)
        {
            uint16_t combined = (static_cast<uint16_t>(high) << 8) | low;
            return static_cast<int16_t>(combined);
        }

        esp_err_t read_raw_imu(ImuReadings& readings)
        {
            if (!ready) return ESP_ERR_INVALID_STATE;
            uint8_t first_register = 0x3B;
            uint8_t data[14] = {};
            esp_err_t result = i2c_master_transmit_receive(
                imu_handle, &first_register, 1, data, sizeof(data), 100);
            if (result != ESP_OK) return result;

            constexpr float accel_scale = gravity / 16384.0f;
            constexpr float gyro_scale = 1.0f / 131.0f;
            readings.accel_x_m_s2 = decode_signed(data[0], data[1]) * accel_scale;
            readings.accel_y_m_s2 = decode_signed(data[2], data[3]) * accel_scale;
            readings.accel_z_m_s2 = decode_signed(data[4], data[5]) * accel_scale;
            // Bytes 6 and 7 contain temperature.
            readings.gyro_x_deg_s = decode_signed(data[8], data[9]) * gyro_scale;
            readings.gyro_y_deg_s = decode_signed(data[10], data[11]) * gyro_scale;
            readings.gyro_z_deg_s = decode_signed(data[12], data[13]) * gyro_scale;
            return ESP_OK;
        }

        esp_err_t stationary_average(ImuReadings& average)
        {
            if (!ready) return ESP_ERR_INVALID_STATE;
            constexpr unsigned sample_count = 500;
            double sums[6] = {};
            float minimum[6] = {};
            float maximum[6] = {};
            TickType_t period = pdMS_TO_TICKS(10);
            if (period == 0) period = 1;
            TickType_t next_wake = xTaskGetTickCount();

            for (unsigned sample = 0; sample < sample_count; ++sample)
            {
                ImuReadings reading = {};
                esp_err_t result = read_raw_imu(reading);
                if (result != ESP_OK) return result;
                const float values[6] = {
                    reading.accel_x_m_s2, reading.accel_y_m_s2, reading.accel_z_m_s2,
                    reading.gyro_x_deg_s, reading.gyro_y_deg_s, reading.gyro_z_deg_s
                };
                for (unsigned axis = 0; axis < 6; ++axis)
                {
                    sums[axis] += values[axis];
                    if (sample == 0)
                    {
                        minimum[axis] = values[axis];
                        maximum[axis] = values[axis];
                    }
                    else
                    {
                        minimum[axis] = std::min(minimum[axis], values[axis]);
                        maximum[axis] = std::max(maximum[axis], values[axis]);
                    }
                }
                vTaskDelayUntil(&next_wake, period);
            }

            // Variation checks help detect movement; they cannot prove immobility.
            for (unsigned axis = 0; axis < 6; ++axis)
            {
                float limit = axis < 3 ? 0.5f : 1.0f;
                if (maximum[axis] - minimum[axis] > limit)
                {
                    ESP_LOGW(tag, "Calibration capture rejected: keep robot still");
                    return ESP_ERR_INVALID_RESPONSE;
                }
            }
            average.accel_x_m_s2 = static_cast<float>(sums[0] / sample_count);
            average.accel_y_m_s2 = static_cast<float>(sums[1] / sample_count);
            average.accel_z_m_s2 = static_cast<float>(sums[2] / sample_count);
            average.gyro_x_deg_s = static_cast<float>(sums[3] / sample_count);
            average.gyro_y_deg_s = static_cast<float>(sums[4] / sample_count);
            average.gyro_z_deg_s = static_cast<float>(sums[5] / sample_count);
            return ESP_OK;
        }

        float determinant(const float m[3][3])
        {
            return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                 - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                 + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        }

        bool valid_calibration(const AccelCalibration& value)
        {
            // Engineering sanity bounds, not manufacturer accuracy specifications.
            for (unsigned row = 0; row < 3; ++row)
            {
                if (!std::isfinite(value.offset[row]) || std::fabs(value.offset[row]) > 1.5f)
                    return false;
                for (unsigned column = 0; column < 3; ++column)
                {
                    float entry = value.matrix[row][column];
                    if (!std::isfinite(entry)) return false;
                    if (row == column && (entry < 0.8f || entry > 1.2f)) return false;
                    if (row != column && std::fabs(entry) > 0.2f) return false;
                }
            }
            float det = determinant(value.matrix);
            return std::isfinite(det) && det > 0.5f && det < 1.5f;
        }

        bool invert_matrix(const float input[3][3], float output[3][3])
        {
            float det = determinant(input);
            if (!std::isfinite(det) || std::fabs(det) < 0.1f) return false;
            for (unsigned row = 0; row < 3; ++row)
            {
                for (unsigned column = 0; column < 3; ++column)
                {
                    unsigned r1 = (column + 1) % 3, r2 = (column + 2) % 3;
                    unsigned c1 = (row + 1) % 3, c2 = (row + 2) % 3;
                    output[row][column] =
                        (input[r1][c1] * input[r2][c2] - input[r1][c2] * input[r2][c1]) / det;
                }
            }
            return true;
        }

        void correct_acceleration(const AccelCalibration& calibration, ImuReadings& reading)
        {
            const float input[3] = {
                reading.accel_x_m_s2 - calibration.offset[0],
                reading.accel_y_m_s2 - calibration.offset[1],
                reading.accel_z_m_s2 - calibration.offset[2]
            };
            float output[3] = {};
            for (unsigned row = 0; row < 3; ++row)
                for (unsigned column = 0; column < 3; ++column)
                    output[row] += calibration.matrix[row][column] * input[column];
            reading.accel_x_m_s2 = output[0];
            reading.accel_y_m_s2 = output[1];
            reading.accel_z_m_s2 = output[2];
        }

        esp_err_t load_accel_calibration()
        {
            esp_err_t result = nvs_flash_init();
            if (result != ESP_OK) return result; // Do not erase existing NVS data.
            nvs_handle_t handle = 0;
            result = nvs_open("robot_imu", NVS_READONLY, &handle);
            if (result == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
            if (result != ESP_OK) return result;

            AccelCalibration saved;
            std::size_t size = sizeof(saved);
            result = nvs_get_blob(handle, "accel_v2", &saved, &size);
            nvs_close(handle);
            if (result == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
            if (result == ESP_ERR_NVS_INVALID_LENGTH ||
                result == ESP_ERR_NVS_TYPE_MISMATCH ||
                (result == ESP_OK && (size != sizeof(saved) || !valid_calibration(saved))))
            {
                ESP_LOGW(tag, "Saved accelerometer calibration invalid; recalibration needed");
                return ESP_OK;
            }
            if (result != ESP_OK) return result;
            accel_calibration = saved;
            accel_calibration_loaded = true;
            return ESP_OK;
        }

        esp_err_t save_accel_calibration(const AccelCalibration& value)
        {
            nvs_handle_t handle = 0;
            esp_err_t result = nvs_open("robot_imu", NVS_READWRITE, &handle);
            if (result != ESP_OK) return result;
            result = nvs_set_blob(handle, "accel_v2", &value, sizeof(value));
            if (result == ESP_OK) result = nvs_commit(handle);
            nvs_close(handle);
            return result;
        }

        bool valid_pose(const ImuReadings& reading, unsigned vertical_axis, bool up)
        {
            const float values[3] = {
                reading.accel_x_m_s2, reading.accel_y_m_s2, reading.accel_z_m_s2
            };
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                if (!std::isfinite(values[axis])) return false;
                if (axis != vertical_axis && std::fabs(values[axis]) > 1.5f)
                    return false;
            }
            float vertical = up ? values[vertical_axis] : -values[vertical_axis];
            return vertical >= 8.0f && vertical <= 12.0f;
        }
    }

    esp_err_t init_imu()
    {
        i2c_master_bus_handle_t bus = get_i2c_bus();
        if (bus == nullptr || imu_handle != nullptr) return ESP_ERR_INVALID_STATE;
        i2c_device_config_t config = {};
        config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        config.device_address = 0x68;
        config.scl_speed_hz = 100000;
        ESP_RETURN_ON_ERROR(
            i2c_master_bus_add_device(bus, &config, &imu_handle),
            tag, "IMU connection setup failed");

        uint8_t identity_register = 0x75;
        uint8_t identity = 0;
        ESP_RETURN_ON_ERROR(
            i2c_master_transmit_receive(
                imu_handle, &identity_register, 1, &identity, 1, 100),
            tag, "IMU identity read failed");
        ESP_LOGD(tag, "Sensor identity: 0x%02X", static_cast<unsigned int>(identity));
        if (identity != 0x68) return ESP_ERR_INVALID_RESPONSE;

        ESP_RETURN_ON_ERROR(write_register(0x6B, 0x80), tag, "IMU reset failed");
        vTaskDelay(pdMS_TO_TICKS(100) + 1);
        ESP_RETURN_ON_ERROR(write_register(0x6B, 0x01), tag, "IMU wake failed");
        ESP_RETURN_ON_ERROR(write_register(0x6C, 0x00), tag, "IMU axis setup failed");
        // Filtering and a 100 Hz sensor sample rate.
        ESP_RETURN_ON_ERROR(write_register(0x1A, 0x03), tag, "IMU filter setup failed");
        ESP_RETURN_ON_ERROR(write_register(0x19, 0x09), tag, "IMU sample-rate setup failed");
        // Gyroscope +/-250 degrees/s, accelerometer +/-2 g.
        ESP_RETURN_ON_ERROR(write_register(0x1B, 0x00), tag, "Gyroscope range setup failed");
        ESP_RETURN_ON_ERROR(write_register(0x1C, 0x00), tag, "Accelerometer range setup failed");
        vTaskDelay(pdMS_TO_TICKS(100) + 1);
        ESP_RETURN_ON_ERROR(load_accel_calibration(), tag, "Calibration storage setup failed");
        ready = true;
        return ESP_OK;
    }

    esp_err_t calibrate_gyro()
    {
        ImuReadings average = {};
        esp_err_t result = stationary_average(average);
        if (result != ESP_OK) return result;
        gyro_bias[0] = average.gyro_x_deg_s;
        gyro_bias[1] = average.gyro_y_deg_s;
        gyro_bias[2] = average.gyro_z_deg_s;
        ESP_LOGD(tag, "Gyroscope offsets deg/s: X=%.3f Y=%.3f Z=%.3f",
                 gyro_bias[0], gyro_bias[1], gyro_bias[2]);
        return ESP_OK;
    }

    bool has_accel_calibration()
    {
        return ready && accel_calibration_loaded;
    }

    esp_err_t capture_accel_pose(ImuReadings& average)
    {
        // Always capture uncorrected data, even when replacing a saved calibration.
        return stationary_average(average);
    }

    esp_err_t calibrate_accel(const AccelCalibrationSamples& samples)
    {
        if (!ready) return ESP_ERR_INVALID_STATE;
        const ImuReadings* poses[6] = {
            &samples.x_up, &samples.x_down, &samples.y_up,
            &samples.y_down, &samples.z_up, &samples.z_down
        };
        for (unsigned pose = 0; pose < 6; ++pose)
        {
            if (!valid_pose(*poses[pose], pose / 2, pose % 2 == 0))
            {
                ESP_LOGW(tag, "Accelerometer calibration rejected: pose %u has wrong orientation", pose + 1);
                return ESP_ERR_INVALID_RESPONSE;
            }
        }

        // Assume each pair is a known +/-g pose in the board reference frame.
        // The six-pose linear fit uses every measured axis, not just the vertical one.
        float measurements[6][3] = {};
        AccelCalibration candidate;
        for (unsigned pose = 0; pose < 6; ++pose)
        {
            measurements[pose][0] = poses[pose]->accel_x_m_s2;
            measurements[pose][1] = poses[pose]->accel_y_m_s2;
            measurements[pose][2] = poses[pose]->accel_z_m_s2;
            for (unsigned axis = 0; axis < 3; ++axis)
                candidate.offset[axis] += measurements[pose][axis] / 6.0f;
        }
        float response[3][3] = {};
        for (unsigned row = 0; row < 3; ++row)
            for (unsigned column = 0; column < 3; ++column)
                response[row][column] =
                    (measurements[2 * column][row] - measurements[2 * column + 1][row]) / (2.0f * gravity);

        if (!invert_matrix(response, candidate.matrix) || !valid_calibration(candidate))
            return ESP_ERR_INVALID_RESPONSE;

        // Reject captures inconsistent with this linear model before writing flash.
        // This checks the fit to the captures; it is not an independent accuracy test.
        float maximum_error = 0.0f;
        for (unsigned pose = 0; pose < 6; ++pose)
        {
            ImuReadings corrected = *poses[pose];
            correct_acceleration(candidate, corrected);
            const float values[] = {corrected.accel_x_m_s2, corrected.accel_y_m_s2, corrected.accel_z_m_s2};
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                float expected = axis == pose / 2 ? (pose % 2 == 0 ? gravity : -gravity) : 0.0f;
                maximum_error = std::max(maximum_error, std::fabs(values[axis] - expected));
            }
        }
        if (maximum_error > 0.3f)
        {
            ESP_LOGW(tag, "Calibration captures inconsistent: maximum fit error %.3f m/s^2", maximum_error);
            return ESP_ERR_INVALID_RESPONSE;
        }
        esp_err_t result = save_accel_calibration(candidate);
        if (result != ESP_OK) return result;
        accel_calibration = candidate;
        accel_calibration_loaded = true;
        ESP_LOGI(tag, "Matrix calibration saved; capture fit error %.3f m/s^2", maximum_error);
        return ESP_OK;
    }

    esp_err_t read_uncalibrated_imu(ImuReadings& readings)
    {
        return read_raw_imu(readings);
    }

    esp_err_t read_imu(ImuReadings& readings)
    {
        ImuReadings sample = {};
        esp_err_t result = read_raw_imu(sample);
        if (result != ESP_OK) return result;
        correct_acceleration(accel_calibration, sample);
        sample.gyro_x_deg_s -= gyro_bias[0];
        sample.gyro_y_deg_s -= gyro_bias[1];
        sample.gyro_z_deg_s -= gyro_bias[2];
        readings = sample;
        return ESP_OK;
    }
}