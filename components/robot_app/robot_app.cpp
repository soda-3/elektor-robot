#include "robot_app.hpp"
#include "robot_balance.hpp"
#include "robot_motor_calibration.hpp"
#include "nvs.h"
#include "esp_timer.h"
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

        void run_balance(const robot_control::MotorCalibration& calibration)
        {
            using robot_control::DriveDirection;
            constexpr int64_t pid_period_ms = 10;
            constexpr double first_input_deg = 0.0;
            ESP_LOGI("robot_app", "Starting Elektor balance baseline");
            int64_t last_pid_ms = esp_timer_get_time() / 1000 - pid_period_ms;
            double latest_pitch = first_input_deg;
            robot_control::BalancePid pid(first_input_deg);
            DriveDirection direction = DriveDirection::Neutral;
            double target = 180.0;
            double output = 0.0;
            bool more_packets = false;

            while (true)
            {
                const char key = read_control_key();
                switch (key)
                {
                    case 'F': case 'f': direction = DriveDirection::Forward; break;
                    case 'B': case 'b': direction = DriveDirection::Reverse; break;
                    case 'L': case 'l': direction = DriveDirection::Left; break;
                    case 'R': case 'r': direction = DriveDirection::Right; break;
                    case 'N': case 'n': direction = DriveDirection::Neutral; break;
                }

                // Match the Arduino loop: compute while waiting, and read the FIFO on a data-ready edge.
                while (!more_packets && !robot_hardware::imu_dmp_interrupt_pending())
                {
                    const int64_t now_ms = esp_timer_get_time() / 1000;
                    if (now_ms - last_pid_ms >= pid_period_ms)
                    {
                        output = pid.update(latest_pitch, target);
                        last_pid_ms = now_ms;
                    }
                    target = robot_control::drive_target(direction, target);
                    const auto pwm = robot_control::balance_motor_pwm(output, direction, calibration);
                    robot_hardware::set_motor_pwm(-pwm.right, pwm.left);
                }

                // A failed transfer leaves the last pitch in use. Overflow triggers a FIFO reset.
                if (robot_hardware::read_imu_dmp_pitch(latest_pitch, more_packets) == ESP_ERR_INVALID_SIZE)
                    robot_hardware::reset_imu_dmp_fifo();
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
            ESP_LOGW("robot_app", "Ultrasonic setup unavailable (%s)", esp_err_to_name(result));

        result = robot_hardware::init_voltage_monitor();
        if (result == ESP_OK)
        {
            float supply_voltage = 0.0f;
            result = robot_hardware::read_supply_voltage(supply_voltage);
            if (result == ESP_OK)
                ESP_LOGI("robot_app", "Motor supply voltage: %.2f V", supply_voltage);
        }
        if (result != ESP_OK)
            ESP_LOGW("robot_app", "Voltage monitor unavailable (%s)", esp_err_to_name(result));

        const int serial_flags = ::fcntl(STDIN_FILENO, F_GETFL);
        if (serial_flags < 0 ||
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags | O_NONBLOCK) < 0)
        {
            ESP_LOGE("robot_app", "Serial input setup failed; motors remain disabled");
            return;
        }

        const char mode = startup_selection(encoders_ready, robot_hardware::has_imu_offset_calibration());
        if (mode == 'M')
        {
            run_motor_calibration();
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
            return;
        }

        result = prepare_imu_calibration(mode == 'R');
        if (result != ESP_OK)
        {
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
            ESP_LOGE("robot_app", "IMU calibration stopped (%s); motors remain disabled",
                     esp_err_to_name(result));
            return;
        }

        result = robot_hardware::start_imu_dmp();
        if (result != ESP_OK)
        {
            ::fcntl(STDIN_FILENO, F_SETFL, serial_flags);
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
        run_balance(calibration);
    }
}
