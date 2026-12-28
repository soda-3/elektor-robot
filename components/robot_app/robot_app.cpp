#include "robot_app.hpp"
#include "robot_ota.hpp"
#include <cstdio>
#include "robot_telemetry.hpp"
#include "robot_balance.hpp"
#include "robot_motor_calibration.hpp"
#include "robot_remote.hpp"
#include "robot_wheel_speed.hpp"
#include "nvs.h"
#include "esp_timer.h"
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <limits>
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
#include <fcntl.h>
#include <unistd.h>

namespace robot_app
{
    namespace
    {
        // Set to true to restore automatic forward blocking.
        constexpr bool obstacle_protection_enabled = false;
        std::atomic<bool> forward_blocked{true};

        bool forward_drive_blocked()
        {
            return obstacle_protection_enabled && forward_blocked.load();
        }

        std::atomic<char> drive_trace{'N'};

        void monitor_forward_distance(void*)
        {
            constexpr float stop_distance_cm = 50.0f;
            constexpr float clear_distance_cm = 60.0f;

            const esp_err_t result = robot_hardware::init_ultrasonic();
            if (result != ESP_OK)
            {
                forward_blocked.store(true);
                ESP_LOGW("robot_app", "Ultrasonic setup failed (%s)",
                         esp_err_to_name(result));
                vTaskDelete(nullptr);
                return;
            }

            bool blocked = false;
            char previous_mode = 'N';
            forward_blocked.store(blocked);
            while (true)
            {
                // Log only changes, on the sensor core instead of in the balance loop.
                const char mode = drive_trace.load(std::memory_order_relaxed);
                if (mode != previous_mode)
                {
                    if (mode == 'N') ESP_LOGI("robot_app", "Drive trace: neutral");
                    else if (mode == 'S') ESP_LOGI("robot_app", "Drive trace: motors off");
                    else if (mode >= 'a' && mode <= 'z')
                        ESP_LOGI("robot_app", "Drive trace: serial %c", std::toupper(mode));
                    else
                        ESP_LOGI("robot_app", "Drive trace: phone %c", mode);
                    previous_mode = mode;
                }

                float distance_cm = 0.0f;
                if (robot_hardware::read_distance_cm(distance_cm) != ESP_OK)
                {
                    robot_remote::update_front_distance(0.0f);
                    vTaskDelay(1);
                    continue;
                }

                robot_remote::update_front_distance(distance_cm);
                const bool obstacle = blocked ? distance_cm < clear_distance_cm
                                              : distance_cm <= stop_distance_cm;
                if (obstacle != blocked)
                {
                    blocked = obstacle;
                    forward_blocked.store(blocked);
                    ESP_LOGI("robot_app", "Front obstacle %s at %.1f cm",
                             blocked ? "detected" : "clear", distance_cm);
                }
            }
        }

        char read_control_key()
        {
            char key = 0;
            const ssize_t count = ::read(STDIN_FILENO, &key, 1);
            return count == 1 ? key : 0;
        }

        bool parse_imu_offsets(const char* line, robot_hardware::ImuOffsets& offsets)
        {
            for (auto& offset : offsets)
            {
                char* end = nullptr;
                const long value = std::strtol(line, &end, 10);
                if (end == line || value < std::numeric_limits<int16_t>::min() ||
                    value > std::numeric_limits<int16_t>::max() ||
                    (*end != '\0' && !std::isspace(static_cast<unsigned char>(*end))))
                    return false;
                offset = static_cast<int16_t>(value);
                line = end;
            }

            while (std::isspace(static_cast<unsigned char>(*line))) ++line;
            return *line == '\0';
        }

        robot_hardware::ImuOffsets read_imu_offset_selection()
        {
            ESP_LOGI("robot_app", "Paste the six numbers from the Quick offsets or Search offsets line, then press Enter.");
            char line[64] = {};
            std::size_t length = 0;
            bool overflow = false;

            while (true)
            {
                const char key = read_control_key();
                if (key == '\r' || key == '\n')
                {
                    if (length == 0 && !overflow) continue;
                    robot_hardware::ImuOffsets offsets{};
                    line[length] = '\0';
                    if (!overflow && parse_imu_offsets(line, offsets)) return offsets;
                    ESP_LOGW("robot_app", "Enter six signed offset values separated by spaces");
                    length = 0;
                    overflow = false;
                }
                else if (key == '\b' || key == '\x7f')
                {
                    if (length > 0) --length;
                }
                else if (key == 0)
                {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                else if (length < sizeof(line) - 1)
                {
                    line[length++] = key;
                }
                else
                {
                    overflow = true;
                }
            }
        }

        char startup_selection(bool motor_calibration_available, bool imu_offsets_saved)
        {
            if (!motor_calibration_available && !imu_offsets_saved) return 0;
            if (motor_calibration_available)
                ESP_LOGI("robot_app", "Press M within ten seconds for the raised-wheel motor calibration.");
            if (imu_offsets_saved)
                ESP_LOGI("robot_app", "Press R within ten seconds to recalibrate the IMU offsets");

            const TickType_t started = xTaskGetTickCount();
            while (xTaskGetTickCount() - started < pdMS_TO_TICKS(10000))
            {
                const char key = read_control_key();
                if (motor_calibration_available && (key == 'M' || key == 'm')) return 'M';
                if (imu_offsets_saved && (key == 'R' || key == 'r')) return 'R';
                vTaskDelay(pdMS_TO_TICKS(20) + 1);
            }
            return 0;
        }

        esp_err_t prepare_imu_calibration(bool repeat)
        {
            if (!repeat && robot_hardware::has_imu_offset_calibration())
            {
                ESP_LOGI("robot_app", "IMU offset calibration: LOADED");
                return ESP_OK;
            }

            ESP_LOGI("robot_app", "Place the IMU horizontal with Z up. Keep it still, then press C to start.");
            while (true)
            {
                const char key = read_control_key();
                if (key == 'C' || key == 'c') break;
                vTaskDelay(pdMS_TO_TICKS(20) + 1);
            }

            esp_err_t result = robot_hardware::calibrate_imu_offsets();
            if (result != ESP_OK) return result;

            result = robot_hardware::save_imu_offsets(read_imu_offset_selection());
            if (result == ESP_OK) ESP_LOGI("robot_app", "Selected IMU offsets: SAVED");
            return result;
        }

        bool select_drive_direction(char key, robot_control::DriveDirection& direction)
        {
            using robot_control::DriveDirection;
            switch (std::toupper(static_cast<unsigned char>(key)))
            {
                case 'F': direction = DriveDirection::Forward; return true;
                case 'B': direction = DriveDirection::Reverse; return true;
                case 'L': direction = DriveDirection::Left; return true;
                case 'R': direction = DriveDirection::Right; return true;
                case 'N': direction = DriveDirection::Neutral; return true;
                default: return false;
            }
        }

        struct MonitorConfig
        {
            bool voltage_ready;
            bool network_started;
        };

        void monitor_status(void* context)
        {
            const auto config = *static_cast<const MonitorConfig*>(context);
            float volts = 0.0f;
            int64_t next_read_us = 0;
            while (true)
            {
                const int64_t now = esp_timer_get_time();
                if (config.voltage_ready && now >= next_read_us)
                {
                    // Keep this optional transaction short on the shared IMU bus.
                    if (robot_hardware::read_supply_voltage(volts, 5) != ESP_OK)
                        volts = 0.0f;
                    robot_remote::update_supply_voltage(volts);
                    robot_telemetry::voltage(volts);
                    next_read_us = now + 1000000;
                }

                robot_remote::Status status{};
                const bool fresh = robot_remote::read_status(status);
                const char* state = "Waiting for IMU";
                if (status.fault) state = "Stop failed - cut power";
                else if (status.stopped) state = "Motors off - reset to resume";
                else if (fresh && status.running)
                {
                    switch (std::toupper(static_cast<unsigned char>(drive_trace.load())))
                    {
                        case 'F': state = "Driving forward"; break;
                        case 'B': state = "Reversing"; break;
                        case 'L': state = "Turning left"; break;
                        case 'R': state = "Turning right"; break;
                        default: state = status.forward_blocked ? "Balancing - forward blocked" : "Balancing";
                    }
                }
                char approval[32]{};
                const unsigned code = robot_ota::code();
                if (status.stopped && code) {
                    std::snprintf(approval, sizeof approval, "Update code %06u", code);
                    state = approval;
                }
                const auto network = robot_remote::network_status();
                using robot_remote::NetworkMode;
                const char* wifi = "Unavailable";
                if (config.network_started)
                {
                    switch (network.mode)
                    {
                        case NetworkMode::Starting: wifi = "Starting"; break;
                        case NetworkMode::Connecting: wifi = "Joining home Wi-Fi"; break;
                        case NetworkMode::Home: wifi = network.name; break;
                        case NetworkMode::AccessPoint:
                            wifi = robot_remote::client_connected() ? "AP connected" : "Elektor-Robot";
                            if (network.join_failed) wifi = "Join failed - AP";
                            if (network.save_failed) wifi = "Save failed - AP";
                            break;
                        case NetworkMode::Failed: break;
                    }
                }
                robot_hardware::show_status(state, wifi, volts, network.address, network.ap_password,
                    network.mode == NetworkMode::AccessPoint);
                vTaskDelay(pdMS_TO_TICKS(200));
            }
        }

        void run_balance(const robot_control::MotorCalibration& calibration, bool dashboard_ready)
        {
            using robot_control::DriveDirection;
            constexpr int64_t pid_period_ms = 10;
            constexpr int64_t speed_period_ms = 50;
            constexpr int64_t maximum_speed_sample_gap_ms = 150;
            constexpr double speed_gain_deg_per_rpm = 0.02;
            constexpr double maximum_speed_correction_deg = 1.0;
            robot_control::WheelSpeedEstimator wheel_speed;
            int64_t last_speed_ms = 0;
            double speed_correction_deg = 0.0;
            constexpr double first_input_deg = 0.0;
            ESP_LOGI("robot_app", "Starting Elektor balance baseline");
            ESP_LOGI("robot_app", "Drive trace active (hold-to-drive)");
            int64_t last_pid_ms = esp_timer_get_time() / 1000 - pid_period_ms;
            double latest_pitch = first_input_deg;
            robot_control::BalancePid pid(first_input_deg);
            DriveDirection direction = DriveDirection::Neutral;
            double target = 180.0;
            double output = 0.0;
            bool more_packets = false;
            constexpr int64_t dashboard_status_period_ms = 100;
            constexpr int64_t maximum_status_pitch_age_ms = 200;
            bool phone_driving = false;
            int64_t last_status_ms = 0;
            int64_t last_pitch_ms = -1;

            while (true)
            {
                const char serial_key = read_control_key();
                if (select_drive_direction(serial_key, direction))
                {
                    phone_driving = false;
                    drive_trace.store(direction == DriveDirection::Neutral ? 'N' :
                        static_cast<char>(std::tolower(static_cast<unsigned char>(serial_key))),
                        std::memory_order_relaxed);
                }

                // Match the Arduino loop: compute while waiting, and read the FIFO on a data-ready edge.
                while (!more_packets && !robot_hardware::imu_dmp_interrupt_pending())
                {
                    if (direction == DriveDirection::Forward && forward_drive_blocked())
                    {
                        if (phone_driving) robot_remote::block_phone_forward();
                        direction = DriveDirection::Neutral;
                        phone_driving = false;
                        drive_trace.store('N', std::memory_order_relaxed);
                    }

                    const int64_t now_ms = esp_timer_get_time() / 1000;
                    const bool pid_due = now_ms - last_pid_ms >= pid_period_ms;
                    double used_target = target;
                    if (pid_due)
                    {
                        if (dashboard_ready)
                        {
                            const char command = robot_remote::read_command();
                            if (command == 'S')
                            {
                                const esp_err_t stop = robot_hardware::set_motor_pwm(0, 0);
                                robot_remote::Status status{};
                                status.stopped = true;
                                status.fault = stop != ESP_OK;
                                if (stop == ESP_OK) drive_trace.store('S', std::memory_order_relaxed);
                                robot_remote::update_status(status);
                                ESP_LOGI("robot_app", "Dashboard motor stop (%s); reset to resume",
                                         esp_err_to_name(stop));
                                return;
                            }

                            if (command == 'D' && phone_driving)
                            {
                                direction = DriveDirection::Neutral;
                                phone_driving = false;
                                drive_trace.store('N', std::memory_order_relaxed);
                            }
                            else if (command == 'F' && forward_drive_blocked())
                            {
                                robot_remote::block_phone_forward();
                            }
                            else if (select_drive_direction(command, direction))
                            {
                                phone_driving = true;
                                drive_trace.store(command, std::memory_order_relaxed);
                                // Turning starts at the upright target, even after a forward or reverse move.
                                if (direction == DriveDirection::Left || direction == DriveDirection::Right)
                                    target = robot_control::drive_target(DriveDirection::Neutral, target);
                            }
                        }
                        if (last_pitch_ms >= 0 && now_ms - last_pitch_ms <= maximum_status_pitch_age_ms &&
                            now_ms - last_status_ms >= dashboard_status_period_ms)
                        {
                            robot_remote::Status status{};
                            status.running = true;
                            status.forward_blocked = forward_drive_blocked();
                            status.tilt_deg = static_cast<float>(
                                latest_pitch - robot_control::drive_target(DriveDirection::Neutral, target));
                            robot_remote::update_status(status);
                            last_status_ms = now_ms;
                        }
                        // Keep the same speed estimate through Forward, Reverse and Neutral.
                        const bool turning = direction == DriveDirection::Left ||
                                             direction == DriveDirection::Right;
                        if (turning)
                        {
                            last_speed_ms = 0;
                            speed_correction_deg = 0.0;
                        }
                        else if (last_speed_ms == 0 || now_ms - last_speed_ms >= speed_period_ms)
                        {
                            const int64_t elapsed_ms = last_speed_ms == 0
                                ? speed_period_ms : now_ms - last_speed_ms;
                            if (last_speed_ms == 0 || elapsed_ms > maximum_speed_sample_gap_ms)
                                wheel_speed = {};
                            last_speed_ms = now_ms;

                            robot_hardware::EncoderCounts counts;
                            if (robot_hardware::read_encoder_counts(counts) == ESP_OK &&
                                wheel_speed.update(counts.motor_a, counts.motor_b, elapsed_ms * 0.001f))
                            {
                                const auto& speeds = wheel_speed.speeds();
                                const double forward_rpm = 0.5 * (speeds.right_rpm + speeds.left_rpm);
                                // Lower the pitch target to lean back when rolling forward.
                                speed_correction_deg = std::clamp(
                                    -speed_gain_deg_per_rpm * forward_rpm,
                                    -maximum_speed_correction_deg, maximum_speed_correction_deg);
                            }
                            else
                            {
                                wheel_speed = {};
                                speed_correction_deg = 0.0;
                            }
                        }

                        const double pid_target = !turning
                            ? robot_control::drive_target(direction, target) + speed_correction_deg
                            : target;
                        used_target = pid_target;
                        output = pid.update(latest_pitch, pid_target);
                        last_pid_ms = now_ms;
                    }
                    target = robot_control::drive_target(direction, target);
                    const auto pwm = robot_control::balance_motor_pwm(output, direction, calibration);
                    robot_hardware::set_motor_pwm(-pwm.right, pwm.left);
                    if (pid_due && last_pitch_ms >= 0 && now_ms - last_pitch_ms <= maximum_status_pitch_age_ms)
                        robot_telemetry::sample(latest_pitch, used_target, pwm.left, pwm.right, direction, pid.terms());
                }

                // A failed transfer leaves the last pitch in use. Overflow triggers a FIFO reset.
                const esp_err_t imu_result = robot_hardware::read_imu_dmp_pitch(latest_pitch, more_packets);
                if (imu_result == ESP_ERR_INVALID_SIZE)
                    robot_hardware::reset_imu_dmp_fifo();
                else if (imu_result == ESP_OK)
                    last_pitch_ms = esp_timer_get_time() / 1000;
            }
        }
    }

    void start()
    {
        esp_err_t result = robot_hardware::init_motors();
        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app", "POST failed: motor disable configuration (%s)",
                     esp_err_to_name(result));
            return;
        }

        robot_ota::Boot boot;
        if (!boot.begin()) {
            ESP_LOGE("robot_app", "Update storage unavailable. Motors disabled");
            return;
        }
        result = robot_hardware::init_display();
        if (result != ESP_OK)
            ESP_LOGW("robot_app", "Display unavailable (%s)", esp_err_to_name(result));

        ESP_LOGI("robot_app", "Firmware version: %s",
                 esp_app_get_description()->version);
        ESP_LOGI("robot_app", "POST started");
        ESP_LOGI("robot_app", "Motor disable configuration: PASS");

        result = robot_hardware::init_encoders();
        const bool encoders_ready = result == ESP_OK;
        if (!encoders_ready)
            ESP_LOGW("robot_app", "Encoder counter unavailable (%s)", esp_err_to_name(result));

        result = robot_hardware::init_i2c();
        if (result != ESP_OK)
        {
            robot_hardware::show_status("I2C setup failed", "Offline", 0.0f);
            ESP_LOGE("robot_app", "POST failed: I2C setup (%s)",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "I2C setup: PASS");

        result = robot_hardware::init_imu();
        if (result != ESP_OK)
        {
            robot_hardware::show_status("IMU setup failed", "Offline", 0.0f);
            ESP_LOGE("robot_app", "POST failed: IMU setup (%s)",
                     esp_err_to_name(result));
            return;
        }
        ESP_LOGI("robot_app", "IMU setup: PASS");

        float supply_voltage = 0.0f;
        result = robot_hardware::init_voltage_monitor();
        const bool voltage_ready = result == ESP_OK;
        if (result == ESP_OK)
        {
            result = robot_hardware::read_supply_voltage(supply_voltage);
            if (result == ESP_OK)
                ESP_LOGI("robot_app", "Motor supply voltage: %.2f V", supply_voltage);
        }
        if (result != ESP_OK)
            ESP_LOGW("robot_app", "Voltage monitor unavailable (%s)", esp_err_to_name(result));

        robot_hardware::show_status("Startup - motors off", "Starting", supply_voltage);
        const int serial_flags = ::fcntl(STDIN_FILENO, F_GETFL);
        if (serial_flags < 0 ||
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags | O_NONBLOCK) < 0)
        {
            robot_hardware::show_status("Serial input setup failed", "Offline", 0.0f);
            ESP_LOGE("robot_app", "Serial input setup failed; motors remain disabled");
            return;
        }

        if (boot.hold && (!encoders_ready || !robot_hardware::has_imu_offset_calibration())) return;
        const char mode = boot.hold ? 0 : startup_selection(encoders_ready, robot_hardware::has_imu_offset_calibration());
        if (mode == 'M')
        {
            robot_hardware::show_status("Motor calibration", "Offline", 0.0f);
            run_motor_calibration();
            robot_hardware::show_status("Calibration ended - reset", "Offline", 0.0f);
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
            return;
        }

        if (mode == 'R' || !robot_hardware::has_imu_offset_calibration())
            robot_hardware::show_status("IMU calibration - see USB", "Offline", 0.0f);
        result = prepare_imu_calibration(mode == 'R');
        if (result != ESP_OK)
        {
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
            robot_hardware::show_status("IMU calibration failed", "Offline", 0.0f);
            ESP_LOGE("robot_app", "IMU calibration stopped (%s); motors remain disabled",
                     esp_err_to_name(result));
            return;
        }

        robot_hardware::show_status("Motors off", "Starting Wi-Fi", supply_voltage);
        const esp_err_t remote_result = robot_remote::start_network_manager();
        if (remote_result != ESP_OK)
        {
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
            robot_hardware::show_status("Motors off - reset", "Wi-Fi failed", supply_voltage);
            ESP_LOGE("robot_app", "Wi-Fi unavailable (%s); motors remain off", esp_err_to_name(remote_result));
            return;
        }

        result = robot_hardware::start_imu_dmp();
        if (result != ESP_OK)
        {
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
            robot_hardware::show_status("DMP startup failed", "Offline", 0.0f);
            ESP_LOGE("robot_app", "DMP startup failed (%s); motors remain disabled", esp_err_to_name(result));
            return;
        }
        robot_control::MotorCalibration calibration;
        const esp_err_t motor_calibration = load_motor_calibration(calibration);
        if (motor_calibration == ESP_OK)
            ESP_LOGI("robot_app", "Motor calibration loaded: minimum PWM=%d, left factor=%.3f, right factor=%.3f",
                     calibration.minimum_pwm, calibration.left_multiplier, calibration.right_multiplier);
        else if (motor_calibration != ESP_ERR_NVS_NOT_FOUND)
            ESP_LOGW("robot_app", "Motor calibration unavailable (%s). Using Elektor defaults.",
                     esp_err_to_name(motor_calibration));
        if (boot.hold) {
            if (motor_calibration != ESP_OK && motor_calibration != ESP_ERR_NVS_NOT_FOUND) return;
            robot_remote::Status off{};
            off.stopped = true;
            if (!boot.confirm()) return;
            robot_remote::update_status(off);
            static MonitorConfig stopped_monitor{voltage_ready, true};
            robot_hardware::show_status("Update boot - reset", "Motors off", supply_voltage);
            xTaskCreatePinnedToCore(monitor_status, "robot_status", 4096,
                                    &stopped_monitor, tskIDLE_PRIORITY+1, nullptr, 0);
            ESP_LOGI("robot_app", "Update boot checked. Motors off until reset");
            return;
        }
        if (!obstacle_protection_enabled)
            ESP_LOGW("robot_app", "TEST MODE: automatic forward blocking disabled");
        // The balance loop runs on CPU 1 in this firmware configuration.
        if (xTaskCreatePinnedToCore(monitor_forward_distance, "wall_sensor", 4096,
                                    nullptr, tskIDLE_PRIORITY + 1, nullptr, 0) != pdPASS)
        {
            forward_blocked.store(true);
            ESP_LOGW("robot_app", "Ultrasonic task unavailable");
        }

        // This task outlives app_main after a dashboard stop.
        static MonitorConfig monitor{voltage_ready, remote_result == ESP_OK};
        if (xTaskCreatePinnedToCore(monitor_status, "robot_status", 4096,
                                    &monitor, tskIDLE_PRIORITY + 1,
                                    nullptr, 0) != pdPASS)
        {
            robot_hardware::show_status("Status unavailable", "Unknown", 0.0f);
            ESP_LOGW("robot_app", "Live status task unavailable");
        }
        if (encoders_ready) robot_telemetry::start();
        run_balance(calibration, remote_result == ESP_OK);
    }
}
