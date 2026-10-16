#include "robot_app.hpp"
#include "robot_tilt.hpp"
#include "robot_wheel_speed.hpp"
#include "esp_timer.h"
#include <cstdint>
#include "robot_i2c.hpp"
#include "robot_imu.hpp"
#include "robot_voltage_monitor.hpp"
#include "robot_motors.hpp"
#include "robot_encoders.hpp"
#include "robot_display.hpp"
#include "robot_ultrasonic.hpp"
#include "esp_log.h"
#include "esp_app_desc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>

namespace robot_app
{
    namespace
    {
        esp_err_t wait_for_enter(const char* label, bool uncalibrated = true)
        {
            // Nonblocking stdin is configured by guided_accel_calibration().
            // Discard old input, including the LF left after a previous CRLF Enter.
            char key;
            while (true)
            {
                ssize_t count = ::read(STDIN_FILENO, &key, 1);
                if (count == 1) continue;
                if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
                    return ESP_FAIL;
                break;
            }
            ESP_LOGI("robot_app", "%s: press Enter when ready", label);
            TickType_t last_preview = xTaskGetTickCount() - pdMS_TO_TICKS(500);
            while (true)
            {
                ssize_t count = ::read(STDIN_FILENO, &key, 1);
                if (count == 1 && (key == '\r' || key == '\n')) return ESP_OK;
                if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
                    return ESP_FAIL;

                TickType_t now = xTaskGetTickCount();
                if (now - last_preview >= pdMS_TO_TICKS(500))
                {
                    robot_hardware::ImuReadings reading = {};
                    // Match the raw data used by capture_accel_pose().
                    esp_err_t result = uncalibrated
                        ? robot_hardware::read_uncalibrated_imu(reading)
                        : robot_hardware::read_imu(reading);
                    if (result != ESP_OK) return result;
                    ESP_LOGI("robot_app", "%s accel: X=%+.2f Y=%+.2f Z=%+.2f",
                             label, reading.accel_x_m_s2,
                             reading.accel_y_m_s2, reading.accel_z_m_s2);
                    last_preview = now;
                }
                vTaskDelay(pdMS_TO_TICKS(20) + 1);
            }
        }

        esp_err_t capture_accel_samples()
        {
            robot_hardware::AccelCalibrationSamples samples;
            struct Pose
            {
                const char* name;
                unsigned axis;
                float expected;
                robot_hardware::ImuReadings* destination;
            };
            const Pose poses[] = {
                {"Z up",   2, +9.80665f, &samples.z_up},
                {"Z down", 2, -9.80665f, &samples.z_down},
                {"X up",   0, +9.80665f, &samples.x_up},
                {"X down", 0, -9.80665f, &samples.x_down},
                {"Y up",   1, +9.80665f, &samples.y_up},
                {"Y down", 1, -9.80665f, &samples.y_down}
            };
            ESP_LOGI("robot_app", "Accelerometer calibration: six poses; motors remain disabled");
            ESP_LOGI("robot_app", "Preview and captures use raw readings; target axis near +/-9.81 m/s^2");

            for (const Pose& pose : poses)
            {
                while (true)
                {
                    esp_err_t result = wait_for_enter(pose.name);
                    if (result != ESP_OK) return result;
                    ESP_LOGI("robot_app", "Capturing %s: keep still for six seconds", pose.name);
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    result = robot_hardware::capture_accel_pose(*pose.destination);
                    if (result == ESP_ERR_INVALID_RESPONSE)
                    {
                        ESP_LOGW("robot_app", "Capture unstable; retry %s", pose.name);
                        continue;
                    }
                    if (result != ESP_OK) return result;

                    const float values[] = {
                        pose.destination->accel_x_m_s2,
                        pose.destination->accel_y_m_s2,
                        pose.destination->accel_z_m_s2
                    };
                    // A simple UI check catches a wrong pose before proceeding.
                    // The hardware component separately validates the complete calibration.
                    bool aligned = true;
                    for (unsigned axis = 0; axis < 3; ++axis)
                    {
                        float target = axis == pose.axis ? pose.expected : 0.0f;
                        // These are raw readings, so allow some sensor offset.
                        float tolerance = 1.5f;
                        if (!std::isfinite(values[axis]) || std::fabs(values[axis] - target) > tolerance)
                            aligned = false;
                    }
                    if (!aligned)
                    {
                        ESP_LOGW("robot_app", "Wrong pose %s: X=%+.2f Y=%+.2f Z=%+.2f; retry",
                                 pose.name, values[0], values[1], values[2]);
                        continue;
                    }
                    ESP_LOGI("robot_app", "Captured %s: X=%+.2f Y=%+.2f Z=%+.2f",
                             pose.name, values[0], values[1], values[2]);
                    break;
                }
            }
            esp_err_t result = robot_hardware::calibrate_accel(samples);
            if (result != ESP_OK) return result;
            ESP_LOGI("robot_app", "Accelerometer calibration: SAVED");
            return wait_for_enter("Return robot upright and stationary", false);
        }

        esp_err_t ask_repeat_calibration(bool& repeat)
        {
            repeat = false;
            int original_flags = ::fcntl(STDIN_FILENO, F_GETFL);
            if (original_flags < 0 ||
                ::fcntl(STDIN_FILENO, F_SETFL, original_flags | O_NONBLOCK) < 0)
                return ESP_FAIL;

            ESP_LOGI("robot_app", "Saved calibration found: press R within ten seconds to repeat");
            TickType_t started = xTaskGetTickCount();
            esp_err_t result = ESP_OK;
            while (xTaskGetTickCount() - started < pdMS_TO_TICKS(10000))
            {
                char key;
                ssize_t count = ::read(STDIN_FILENO, &key, 1);
                if (count == 1 && (key == 'r' || key == 'R'))
                {
                    repeat = true;
                    break;
                }
                if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
                {
                    result = ESP_FAIL;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(20) + 1);
            }
            int restore_result = ::fcntl(STDIN_FILENO, F_SETFL, original_flags);
            if (result != ESP_OK) return result;
            return restore_result < 0 ? ESP_FAIL : ESP_OK;
        }

        esp_err_t guided_accel_calibration()
        {
            int original_flags = ::fcntl(STDIN_FILENO, F_GETFL);
            if (original_flags < 0 ||
                ::fcntl(STDIN_FILENO, F_SETFL, original_flags | O_NONBLOCK) < 0)
                return ESP_FAIL;

            esp_err_t result = capture_accel_samples();
            int restore_result = ::fcntl(STDIN_FILENO, F_SETFL, original_flags);
            if (result != ESP_OK) return result;
            return restore_result < 0 ? ESP_FAIL : ESP_OK;
        }
    }

    void start()
    {
        constexpr float minimum_drive_voltage = 10.5f;

        esp_err_t result = robot_hardware::init_motors();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: motor disable configuration (%s)",
                     esp_err_to_name(result));
            return;
        }

        result = robot_hardware::init_display();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: display setup (%s)",
                     esp_err_to_name(result));
            return;
        }

        result = robot_hardware::enable_display_logging();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: display logging setup (%s)",
                     esp_err_to_name(result));
            return;
        }

        ESP_LOGI("robot_app", "Firmware version: %s",
                 esp_app_get_description()->version);
        ESP_LOGI("robot_app", "POST started");
        ESP_LOGI("robot_app", "Motor disable configuration: PASS");
        ESP_LOGI("robot_app", "Display setup: PASS");

        result = robot_hardware::init_encoders();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: encoder counter setup (%s)",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "Encoder counter setup: PASS");

        result = robot_hardware::init_i2c();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: I2C setup (%s)",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "I2C setup: PASS");

        result = robot_hardware::init_imu();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: IMU setup (%s)",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "IMU setup: PASS");

        result = robot_hardware::init_ultrasonic();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: ultrasonic setup (%s)",
                     esp_err_to_name(result));
            return;
        }

        float distance_cm = 0.0f;
        result = robot_hardware::read_distance_cm(distance_cm);
        if (result != ESP_OK)
        {
            ESP_LOGW("robot_app",
                     "POST not ready: ultrasonic measurement unavailable (%s); motors remain disabled",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "Ultrasonic response: PASS (%.1f cm)",
                 distance_cm);

        result = robot_hardware::init_voltage_monitor();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: voltage monitor setup (%s)",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "Voltage monitor connection: PASS");

        float supply_voltage = 0.0f;
        result = robot_hardware::read_supply_voltage(supply_voltage);
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: supply voltage read (%s)",
                     esp_err_to_name(result));
            return;
        }

        if (supply_voltage < minimum_drive_voltage)
        {
            ESP_LOGW("robot_app",
                     "POST not ready: motor supply %.2f V below %.2f V; motors remain disabled",
                     supply_voltage, minimum_drive_voltage);
        }
        else
        {
            ESP_LOGI("robot_app",
                     "Motor supply voltage: PASS (%.2f V; minimum %.2f V)",
                     supply_voltage, minimum_drive_voltage);
            ESP_LOGI("robot_app", "POST passed; motors remain disabled");
        }

        // Diagnostic mode only: never enable the motors here.
        bool saved_calibration = robot_hardware::has_accel_calibration();
        bool repeat_calibration = false;
        if (saved_calibration)
        {
            result = ask_repeat_calibration(repeat_calibration);
            if (result != ESP_OK)
            {
                ESP_LOGE("robot_app", "Calibration input failed (%s); motors remain disabled",
                         esp_err_to_name(result));
                return;
            }
        }
        if (!saved_calibration || repeat_calibration)
        {
            // Previous saved corrections are replaced only after a successful capture and save.
            result = guided_accel_calibration();
            if (result != ESP_OK)
            {
                ESP_LOGE("robot_app", "Accelerometer calibration stopped (%s); motors remain disabled",
                         esp_err_to_name(result));
                return;
            }
        }
        else
        {
            ESP_LOGI("robot_app", "Accelerometer calibration: LOADED");
        }

        ESP_LOGI("robot_app", "Gyroscope calibration: keep the robot still");
        vTaskDelay(pdMS_TO_TICKS(2000));
        result = robot_hardware::calibrate_gyro();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "Gyroscope calibration failed (%s); motors remain disabled",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "Gyroscope calibration: PASS");
        ESP_LOGI("robot_app", "Tilt, encoder and speed monitoring started; motors remain disabled");
        robot_control::TiltEstimator tilt;
        robot_control::WheelSpeedEstimator wheel_speed;
        robot_hardware::EncoderCounts counts;
        int64_t previous_encoder_sample_us = 0;
        int64_t next_encoder_sample_us = 0;
        TickType_t period = pdMS_TO_TICKS(10);
        if (period == 0) period = 1;
        TickType_t next_wake = xTaskGetTickCount();
        int64_t previous_sample_us = 0;
        int64_t next_log_us = 0;

        while (true)
        {
            robot_hardware::ImuReadings readings = {};
            result = robot_hardware::read_imu(readings);
            if (result != ESP_OK)
            {
                ESP_LOGE("robot_app", "Tilt monitoring stopped: IMU read failed (%s)",
                         esp_err_to_name(result));
                return;
            }
            int64_t now_us = esp_timer_get_time();
            float elapsed_seconds = previous_sample_us == 0
                ? 0.01f : static_cast<float>(now_us - previous_sample_us) / 1000000.0f;
            previous_sample_us = now_us;

            if (!tilt.update(readings.accel_x_m_s2, readings.accel_z_m_s2,
                             readings.gyro_y_deg_s, elapsed_seconds))
            {
                ESP_LOGE("robot_app", "Tilt monitoring stopped: invalid reading or sampling gap");
                return;
            }

            if (now_us >= next_encoder_sample_us)
            {
                result = robot_hardware::read_encoder_counts(counts);
                if (result != ESP_OK)
                {
                    ESP_LOGE("robot_app", "Encoder monitoring stopped: read failed (%s)",
                             esp_err_to_name(result));
                    return;
                }
                int64_t encoder_sample_us = esp_timer_get_time();
                float encoder_elapsed_seconds = previous_encoder_sample_us == 0
                    ? 0.05f
                    : static_cast<float>(encoder_sample_us - previous_encoder_sample_us) / 1000000.0f;
                if (!wheel_speed.update(counts.motor_a, counts.motor_b, encoder_elapsed_seconds))
                {
                    ESP_LOGE("robot_app", "Wheel speed monitoring stopped: invalid calculation");
                    return;
                }
                previous_encoder_sample_us = encoder_sample_us;
                next_encoder_sample_us = encoder_sample_us + 50000;
            }

            if (now_us >= next_log_us)
            {
                ESP_LOGI("robot_app", "Tilt: %+.2f deg; accel: %+.2f deg; rate: %+.2f deg/s",
                         tilt.angle_deg(), tilt.accel_angle_deg(), -readings.gyro_y_deg_s);
                ESP_LOGI("robot_app", "Encoder counts: right=%d left=%d",
                         counts.motor_a, counts.motor_b);
                const robot_control::WheelSpeeds& speeds = wheel_speed.speeds();
                ESP_LOGI("robot_app", "Wheel speed RPM: right=%+.1f left=%+.1f",
                         speeds.right_rpm, speeds.left_rpm);
                next_log_us = now_us + 500000;
            }
            vTaskDelayUntil(&next_wake, period);
        }
    }
}
