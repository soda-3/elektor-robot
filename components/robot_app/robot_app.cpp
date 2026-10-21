#include "robot_app.hpp"
#include "robot_tilt.hpp"
#include "robot_wheel_speed.hpp"
#include "robot_speed_control.hpp"
#include "esp_timer.h"
#include <cstdint>
#include "robot_i2c.hpp"
#include "robot_imu.hpp"
#include "robot_voltage_monitor.hpp"
#include "robot_motors.hpp"
#include "robot_encoders.hpp"
#include "robot_display.hpp"
#include "robot_ultrasonic.hpp"
#include "robot_balance.hpp"
#include "robot_balance_safety.hpp"
#include "esp_log.h"
#include "esp_app_desc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cerrno>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <cstddef>
#include <fcntl.h>
#include <unistd.h>

namespace robot_app
{
    namespace
    {
        struct TraceSample
        {
            int64_t time_us = 0;
            float dt_ms = 0.0f;
            float tilt_deg = 0.0f;
            float accel_deg = 0.0f;
            float rate_deg_s = 0.0f;
            float pd_command = 0.0f;
            float target_tilt_deg = 0.0f;
            float pwm_percent = 0.0f;
            float voltage = 0.0f;
            float right_rpm = 0.0f;
            float left_rpm = 0.0f;
            float speed_age_ms = 0.0f;
            float accel_x = 0.0f;
            float accel_z = 0.0f;
            int right_count = 0;
            int left_count = 0;
            int valid = 0;
        };

        constexpr std::size_t trace_capacity = 512;
        static TraceSample trace_samples[trace_capacity];
        static std::size_t trace_count = 0;
        static std::size_t trace_next = 0;

        void dump_trace()
        {
            std::printf("TRACE_HEADER,t_ms,dt_ms,tilt_deg,accel_deg,rate_deg_s,pd,last_pwm_pct,supply_v,right_rpm,left_rpm,speed_age_ms,right_count,left_count,valid,ax,az,target_tilt_deg\n");
            for (std::size_t i = 0; i < trace_count; ++i)
            {
                std::size_t oldest = trace_count == trace_capacity ? trace_next : 0;
                const TraceSample& s = trace_samples[(oldest + i) % trace_capacity];
                std::printf("TRACE,%.3f,%.3f,%+.3f,%+.3f,%+.3f,%+.4f,%+.2f,%.3f,%+.2f,%+.2f,%.3f,%d,%d,%d,%+.3f,%+.3f,%+.3f\n",
                            static_cast<double>(s.time_us) / 1000.0,
                            s.dt_ms, s.tilt_deg, s.accel_deg, s.rate_deg_s,
                            s.pd_command, s.pwm_percent, s.voltage,
                            s.right_rpm, s.left_rpm, s.speed_age_ms,
                            s.right_count, s.left_count, s.valid,
                            s.accel_x, s.accel_z, s.target_tilt_deg);
                if ((i + 1) % 16 == 0) vTaskDelay(1);
            }
        }

        float compensate_motor_friction(float command)
        {
            // Trial offset, not a measured breakaway threshold.
            constexpr float friction_offset = 0.20f;
            constexpr float command_neutral_zone = 0.01f;
            constexpr float maximum_drive_duty = 0.50f;

            if (std::fabs(command) <= command_neutral_zone)
                return 0.0f;

            float compensated = command + std::copysign(friction_offset, command);
            return std::clamp(compensated, -maximum_drive_duty, maximum_drive_duty);
        }

        class MotorStopGuard
        {
        public:
            ~MotorStopGuard()
            {
                esp_err_t result = robot_hardware::stop_motors();
                if (result != ESP_OK)
                {
                    ESP_LOGE("robot_app", "Motor stop failed (%s)",
                             esp_err_to_name(result));
                }
            }
        };

        class NonblockingInput
        {
        public:
            bool init()
            {
                original_flags_ = ::fcntl(STDIN_FILENO, F_GETFL);
                if (original_flags_ < 0) return false;
                return ::fcntl(STDIN_FILENO, F_SETFL,
                               original_flags_ | O_NONBLOCK) >= 0;
            }

            ~NonblockingInput()
            {
                if (original_flags_ >= 0)
                    ::fcntl(STDIN_FILENO, F_SETFL, original_flags_);
            }

        private:
            int original_flags_ = -1;
        };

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
        constexpr bool enable_speed_feedback = true;
        constexpr int64_t test_duration_us = 60000000;

        esp_err_t result = robot_hardware::init_motors();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: motor disable configuration (%s)",
                     esp_err_to_name(result));
            return;
        }

        MotorStopGuard motor_stop_guard;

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

        // Motor actuation is limited to an explicit, timed PD test; keep the robot supported.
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
        ESP_LOGI("robot_app", "FILTERED SPEED TEST: target 0 RPM; A arms, T starts sixty seconds, S stops");
        ESP_LOGI("robot_app", "No movement commands; filtered speed correction limited to +/-0.5 degrees and 0.25 degrees/s");
        ESP_LOGI("robot_app", "Rolling trace retains the last 512 samples; CSV prints after motor stop; reset for another run");

        robot_control::TiltEstimator tilt;
        robot_control::WheelSpeedEstimator wheel_speed;
        robot_control::BalanceController balance;
        robot_control::SpeedController speed_control;
        robot_control::BalanceSafety safety;
        NonblockingInput input;
        if (!input.init())
        {
            ESP_LOGE("robot_app", "Safety command input setup failed");
            return;
        }
        char discarded[32];
        while (::read(STDIN_FILENO, discarded, sizeof(discarded)) > 0) {}

        robot_hardware::EncoderCounts counts;
        robot_hardware::ImuReadings readings;
        robot_hardware::EncoderCounts test_start_counts;
        TraceSample sample = {};
        trace_count = 0;
        trace_next = 0;
        unsigned total_trace_samples = 0;
        float minimum_trace_tilt = 0.0f;
        float maximum_trace_tilt = 0.0f;
        float minimum_trace_voltage = 0.0f;
        float maximum_trace_pwm = 0.0f;
        int64_t trace_start_us = 0;
        int64_t next_trace_us = 0;
        int64_t previous_sample_us = 0;
        int64_t previous_encoder_sample_us = 0;
        int64_t next_encoder_sample_us = 0;
        int64_t next_voltage_sample_us = 0;
        int64_t next_log_us = 0;
        int64_t test_end_us = 0;
        bool test_active = false;
        float applied_forward_duty = 0.0f;
        float maximum_loop_dt_ms = 0.0f;
        TickType_t period = pdMS_TO_TICKS(10);
        if (period == 0) period = 1;
        TickType_t next_wake = xTaskGetTickCount();

        auto record_sample = [&]()
        {
            sample.time_us = esp_timer_get_time() - trace_start_us;
            sample.pwm_percent = applied_forward_duty * 100.0f;
            sample.voltage = supply_voltage;
            const auto& speed = wheel_speed.speeds();
            sample.right_rpm = speed.right_rpm;
            sample.left_rpm = speed.left_rpm;
            sample.right_count = counts.motor_a;
            sample.left_count = counts.motor_b;
            sample.speed_age_ms = previous_encoder_sample_us == 0 ? -1.0f
                : static_cast<float>(esp_timer_get_time() - previous_encoder_sample_us) / 1000.0f;
            if (total_trace_samples == 0)
            {
                minimum_trace_tilt = maximum_trace_tilt = sample.tilt_deg;
                minimum_trace_voltage = sample.voltage;
            }
            minimum_trace_tilt = std::min(minimum_trace_tilt, sample.tilt_deg);
            maximum_trace_tilt = std::max(maximum_trace_tilt, sample.tilt_deg);
            minimum_trace_voltage = std::min(minimum_trace_voltage, sample.voltage);
            maximum_trace_pwm = std::max(maximum_trace_pwm, std::fabs(sample.pwm_percent));
            ++total_trace_samples;
            trace_samples[trace_next] = sample;
            trace_next = (trace_next + 1) % trace_capacity;
            if (trace_count < trace_capacity) ++trace_count;
        };

        auto end_run = [&](const char* reason, esp_err_t error = ESP_OK)
        {
            // Always remove motor power before any summary or CSV printing.
            esp_err_t stop_result = robot_hardware::stop_motors();
            int64_t stopped_us = esp_timer_get_time();
            test_active = false;
            safety.disarm();
            if (stop_result != ESP_OK)
            {
                ESP_LOGE("robot_app", "MOTOR STOP FAILED (%s); switch battery off; trace retained in RAM",
                         esp_err_to_name(stop_result));
                return;
            }
            // Final row contains the last issued PWM; the STOP event follows it.
            if (trace_start_us != 0) record_sample();
            applied_forward_duty = 0.0f;
            speed_control.reset();
            ESP_LOGI("robot_app", "Motors disabled; stop reason: %s; error: %s",
                     reason, esp_err_to_name(error));
            ESP_LOGI("robot_app", "Stop snapshot: tilt=%+.3f deg, rate=%+.3f deg/s, supply=%.3f V, dt=%.3f ms, ax=%+.3f, az=%+.3f, valid=%d",
                     sample.tilt_deg, sample.rate_deg_s, supply_voltage,
                     sample.dt_ms, sample.accel_x, sample.accel_z, sample.valid);
            if (trace_start_us == 0) return;
            ESP_LOGI("robot_app", "Trace: %u total samples, %u retained, duration %.3f s, maximum loop dt %.3f ms",
                     total_trace_samples, static_cast<unsigned>(trace_count),
                     static_cast<double>(stopped_us - trace_start_us) / 1000000.0,
                     maximum_loop_dt_ms);
            ESP_LOGI("robot_app", "Full-run sampled summary: tilt min=%+.3f max=%+.3f deg; minimum supply=%.3f V; peak absolute PWM=%.2f%%",
                     minimum_trace_tilt, maximum_trace_tilt,
                     minimum_trace_voltage, maximum_trace_pwm);
            dump_trace();
            std::printf("TRACE_STOP,%.3f,%s\n",
                        static_cast<double>(stopped_us - trace_start_us) / 1000.0, reason);
            ESP_LOGI("robot_app", "Trace complete; reset ESP32 before another test");
        };

        while (true)
        {
            if (test_active && esp_timer_get_time() >= test_end_us)
            {
                end_run("sixty-second timeout");
                return;
            }

            sample.valid = 0;
            result = robot_hardware::read_imu(readings);
            if (result != ESP_OK)
            {
                end_run("IMU read failed", result);
                return;
            }
            int64_t now_us = esp_timer_get_time();
            float elapsed_seconds = previous_sample_us == 0 ? 0.01f
                : static_cast<float>(now_us - previous_sample_us) / 1000000.0f;
            previous_sample_us = now_us;
            sample.dt_ms = elapsed_seconds * 1000.0f;
            sample.accel_x = readings.accel_x_m_s2;
            sample.accel_z = readings.accel_z_m_s2;
            sample.rate_deg_s = -readings.gyro_y_deg_s;
            if (test_active && std::isfinite(sample.dt_ms))
                maximum_loop_dt_ms = std::max(maximum_loop_dt_ms, sample.dt_ms);

            if (!std::isfinite(elapsed_seconds) || elapsed_seconds <= 0.0f ||
                elapsed_seconds > 0.1f)
            {
                end_run("control sampling interval invalid or above 100 ms");
                return;
            }
            if (!tilt.update(readings.accel_x_m_s2, readings.accel_z_m_s2,
                             readings.gyro_y_deg_s, elapsed_seconds))
            {
                end_run("tilt estimator rejected IMU values");
                return;
            }
            sample.tilt_deg = tilt.angle_deg();
            sample.accel_deg = tilt.accel_angle_deg();
            if (now_us >= next_encoder_sample_us)
            {
                result = robot_hardware::read_encoder_counts(counts);
                if (result != ESP_OK)
                {
                    end_run("encoder read failed", result);
                    return;
                }
                int64_t encoder_sample_us = esp_timer_get_time();
                float encoder_elapsed_seconds = previous_encoder_sample_us == 0 ? 0.05f
                    : static_cast<float>(encoder_sample_us - previous_encoder_sample_us) / 1000000.0f;
                if (!wheel_speed.update(counts.motor_a, counts.motor_b, encoder_elapsed_seconds))
                {
                    end_run("wheel speed calculation failed");
                    return;
                }
                if (test_active && enable_speed_feedback)
                {
                    const auto& speed = wheel_speed.speeds();
                    float average_rpm = 0.5f * speed.right_rpm + 0.5f * speed.left_rpm;
                    if (!speed_control.update(average_rpm, encoder_elapsed_seconds))
                    {
                        end_run("speed controller rejected its inputs");
                        return;
                    }
                }
                previous_encoder_sample_us = encoder_sample_us;
                next_encoder_sample_us = encoder_sample_us + 50000;
            }

            if (!test_active || !enable_speed_feedback) speed_control.reset();
            sample.target_tilt_deg = speed_control.target_tilt_deg();
            if (!balance.update(sample.tilt_deg, sample.rate_deg_s,
                                sample.target_tilt_deg))
            {
                end_run("PD calculation rejected its inputs");
                return;
            }
            sample.pd_command = balance.command();
            sample.valid = 1;

            char keys[16];
            ssize_t key_count = ::read(STDIN_FILENO, keys, sizeof(keys));
            if (key_count < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            {
                end_run("terminal input failed");
                return;
            }
            bool arm_requested = false;
            bool disarm_requested = false;
            bool test_requested = false;
            for (ssize_t i = 0; i < key_count; ++i)
            {
                if (keys[i] == 'a' || keys[i] == 'A') arm_requested = true;
                if (keys[i] == 's' || keys[i] == 'S') disarm_requested = true;
                if (keys[i] == 't' || keys[i] == 'T') test_requested = true;
            }
            if (test_active && disarm_requested)
            {
                end_run("operator S stop");
                return;
            }

            if (now_us >= next_voltage_sample_us || arm_requested || test_requested)
            {
                result = robot_hardware::read_supply_voltage(supply_voltage);
                if (result != ESP_OK)
                {
                    end_run("supply voltage read failed", result);
                    return;
                }
                if (!std::isfinite(supply_voltage))
                {
                    end_run("non-finite supply voltage");
                    return;
                }
                next_voltage_sample_us = esp_timer_get_time() + 250000;
            }
            if (esp_timer_get_time() - now_us > 100000)
            {
                end_run("sensor processing took more than 100 ms");
                return;
            }

            robot_control::BalanceState previous_state = safety.state();
            safety.update(sample.tilt_deg, supply_voltage, true);
            if (safety.state() == robot_control::BalanceState::Fault)
            {
                const char* reason = supply_voltage < minimum_drive_voltage
                    ? "supply below 10.50 V"
                    : std::fabs(sample.tilt_deg) >= 30.0f
                    ? "fall angle reached 30 degrees" : "safety gate fault";
                end_run(reason);
                return;
            }
            if (disarm_requested)
                safety.disarm();
            else if (arm_requested)
            {
                bool accepted = safety.request_arm(sample.tilt_deg, supply_voltage);
                if (!accepted && !test_active)
                    ESP_LOGW("robot_app", "Arming rejected: state, tilt or supply voltage unsuitable");
            }
            if (!test_active && safety.state() != previous_state)
                ESP_LOGI("robot_app", "Safety permission: %s",
                         safety.motors_allowed() ? "ARMED" : "DISARMED");

            if (!disarm_requested && !test_active && test_requested)
            {
                if (!safety.motors_allowed() || std::fabs(sample.tilt_deg) > 5.0f)
                    ESP_LOGW("robot_app", "Test rejected: arm near upright before T");
                else
                {
                    result = robot_hardware::read_encoder_counts(test_start_counts);
                    if (result != ESP_OK)
                    {
                        end_run("initial encoder read failed", result);
                        return;
                    }
                    counts = test_start_counts;
                    speed_control.reset();
                    sample.target_tilt_deg = 0.0f;
                    // Start speed measurement from the current counts, excluding handling before T.
                    wheel_speed = robot_control::WheelSpeedEstimator{};
                    if (!wheel_speed.update(counts.motor_a, counts.motor_b, 0.05f))
                    {
                        end_run("initial wheel speed setup failed");
                        return;
                    }
                    previous_encoder_sample_us = esp_timer_get_time();
                    next_encoder_sample_us = previous_encoder_sample_us + 50000;
                    ESP_LOGI("robot_app", "Starting sixty-second filtered-speed test; target 0 RPM; routine logs paused; S stops");
                    trace_start_us = esp_timer_get_time();
                    test_end_us = trace_start_us + test_duration_us;
                    next_trace_us = trace_start_us;
                    maximum_loop_dt_ms = 0.0f;
                    trace_count = 0;
                    trace_next = 0;
                    total_trace_samples = 0;
                    maximum_trace_pwm = 0.0f;
                    test_active = true;
                }
            }

            if (test_active)
            {
                if (!safety.motors_allowed())
                {
                    end_run("motor permission lost");
                    return;
                }
                if (esp_timer_get_time() >= test_end_us)
                {
                    end_run("sixty-second timeout");
                    return;
                }
                applied_forward_duty = compensate_motor_friction(balance.command());
                result = robot_hardware::set_motor_duty(-applied_forward_duty, applied_forward_duty);
                if (result != ESP_OK)
                {
                    end_run("motor driver command failed", result);
                    return;
                }
            }

            if (test_active && esp_timer_get_time() >= next_trace_us)
            {
                record_sample();
                next_trace_us = esp_timer_get_time() + 20000;
            }
            if (!test_active && now_us >= next_log_us)
            {
                ESP_LOGI("robot_app", "Tilt: %+.2f deg; target: %+.2f deg; supply %.2f V; motor test OFF",
                         sample.tilt_deg, sample.target_tilt_deg, supply_voltage);
                next_log_us = now_us + 500000;
            }
            vTaskDelayUntil(&next_wake, period);
        }
    }
}
