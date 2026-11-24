#include "robot_motor_calibration.hpp"
#include "robot_encoders.hpp"
#include "robot_motors.hpp"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <unistd.h>

namespace robot_app
{
    namespace
    {
        constexpr char tag[] = "motor_calibration";
        constexpr char storage_namespace[] = "robot_motor";
        constexpr char storage_key[] = "calibration_v1";
        constexpr int maximum_pwm = 255;

        struct StoredCalibration
        {
            int16_t minimum;
            int16_t left_match;
            int16_t right_match;
        };

        char next_byte()
        {
            char value = 0;
            return ::read(STDIN_FILENO, &value, 1) == 1 ? value : 0;
        }

        bool valid_calibration(const StoredCalibration& data)
        {
            return data.minimum > 0 && data.minimum <= maximum_pwm &&
                   data.left_match > 0 && data.left_match <= maximum_pwm &&
                   data.right_match > 0 && data.right_match <= maximum_pwm;
        }

        robot_control::MotorCalibration settings_from(const StoredCalibration& data)
        {
            const double faster_pwm = std::max(data.left_match, data.right_match);
            return {data.minimum, data.left_match / faster_pwm, data.right_match / faster_pwm};
        }

        esp_err_t save(const StoredCalibration& data)
        {
            nvs_handle_t handle;
            esp_err_t result = nvs_open(storage_namespace, NVS_READWRITE, &handle);
            if (result != ESP_OK) return result;
            result = nvs_set_blob(handle, storage_key, &data, sizeof(data));
            if (result == ESP_OK) result = nvs_commit(handle);
            nvs_close(handle);
            return result;
        }

        bool read_line(char (&line)[40])
        {
            std::size_t size = 0;
            bool overflow = false;
            for (;;)
            {
                const char key = next_byte();
                if (size == 0 && (key == 'S' || key == 's'))
                {
                    line[0] = 'S';
                    line[1] = '\0';
                    return true;
                }
                if (key == '\r' || key == '\n')
                {
                    if (size == 0 && !overflow) continue;
                    line[size] = '\0';
                    return !overflow;
                }
                if (key == 0) vTaskDelay(pdMS_TO_TICKS(10));
                else if (key == '\b' || key == '\x7f')
                {
                    if (size > 0) --size;
                }
                else if (size + 1 < sizeof(line)) line[size++] = key;
                else overflow = true;
            }
        }

        int parse_pwm_arguments(const char* cursor, int (&values)[3])
        {
            int count = 0;
            for (;;)
            {
                while (std::isspace(static_cast<unsigned char>(*cursor))) ++cursor;
                if (*cursor == '\0') return count;
                if (count == 3) return -1;
                char* end = nullptr;
                const long value = std::strtol(cursor, &end, 10);
                if (end == cursor || value < -maximum_pwm || value > maximum_pwm ||
                    (*end && !std::isspace(static_cast<unsigned char>(*end))))
                    return -1;
                values[count++] = static_cast<int>(value);
                cursor = end;
            }
        }

        struct WheelMotion
        {
            int64_t left;
            int64_t right;
            double seconds;
        };

        esp_err_t measure(int left, int right, int64_t duration_us, WheelMotion& motion)
        {
            using namespace robot_hardware;
            EncoderCounts before, after;
            esp_err_t result = read_encoder_counts(before);
            if (result != ESP_OK) return result;
            result = set_motor_pwm(-right, left);
            if (result != ESP_OK) return result;

            const int64_t start_us = esp_timer_get_time();
            for (;;)
            {
                const char key = next_byte();
                if (key == 'S' || key == 's') return ESP_ERR_INVALID_STATE;
                if (esp_timer_get_time() - start_us >= duration_us) break;
                vTaskDelay(pdMS_TO_TICKS(5));
            }

            result = read_encoder_counts(after);
            if (result != ESP_OK) return result;
            motion = {static_cast<int64_t>(after.motor_b) - before.motor_b,
                      static_cast<int64_t>(after.motor_a) - before.motor_a,
                      (esp_timer_get_time() - start_us) / 1000000.0};
            return ESP_OK;
        }

        bool run_measurement(char command, const int (&values)[3], int count)
        {
            const bool compare = command == 'C';
            const int left = command == 'R' ? 0 : values[0];
            const int right = compare ? values[1] : command == 'R' ? values[0] : 0;
            const bool second_stage = compare || count == 2;
            WheelMotion first{}, second{};

            // Allow the wheels to come to rest before testing a starting setting.
            const int64_t stopped_since = esp_timer_get_time();
            while (esp_timer_get_time() - stopped_since < 750000)
            {
                const char key = next_byte();
                if (key == 'S' || key == 's')
                {
                    ESP_LOGI(tag, "Measurement cancelled. Outputs off.");
                    return true;
                }
                vTaskDelay(pdMS_TO_TICKS(5));
            }
            esp_err_t result = measure(left, right, 1000000, first);
            if (result == ESP_OK && second_stage)
            {
                const int second_left = compare ? left : command == 'L' ? values[1] : 0;
                const int second_right = compare ? right : command == 'R' ? values[1] : 0;
                result = measure(second_left, second_right, 1000000, second);
            }

            const esp_err_t stopped = robot_hardware::set_motor_pwm(0, 0);
            if (stopped != ESP_OK)
            {
                ESP_LOGE(tag, "Output disable failed. Switch off the motor battery.");
                return false;
            }
            if (result == ESP_ERR_INVALID_STATE)
                ESP_LOGI(tag, "Measurement cancelled. Outputs off.");
            else if (result != ESP_OK)
                ESP_LOGE(tag, "Measurement failed (%s). Outputs off.", esp_err_to_name(result));
            else
            {
                ESP_LOGI(tag, "Start PWM L=%+d R=%+d. Encoder counts L=%+lld R=%+lld",
                         left, right, static_cast<long long>(first.left), static_cast<long long>(first.right));
                if (compare)
                {
                    const double left_rate = std::abs(second.left / second.seconds);
                    const double right_rate = std::abs(second.right / second.seconds);
                    ESP_LOGI(tag, "Steady speed L=%.1f R=%.1f counts/s at PWM L=%d R=%d",
                             left_rate, right_rate, left, right);
                    if (left_rate > 0.0 && right_rate > 0.0)
                        ESP_LOGI(tag, "Speed ratio R/L=%.3f. Reduce the faster wheel and compare again.",
                                 right_rate / left_rate);
                }
                else if (second_stage)
                {
                    ESP_LOGI(tag, "Holding at PWM %+d. Encoder counts L=%+lld R=%+lld",
                             values[1], static_cast<long long>(second.left), static_cast<long long>(second.right));
                }
            }
            return true;
        }
    }

    esp_err_t load_motor_calibration(robot_control::MotorCalibration& calibration)
    {
        nvs_handle_t handle;
        esp_err_t result = nvs_open(storage_namespace, NVS_READONLY, &handle);
        if (result != ESP_OK) return result;
        StoredCalibration data{};
        std::size_t size = sizeof(data);
        result = nvs_get_blob(handle, storage_key, &data, &size);
        nvs_close(handle);
        if (result != ESP_OK) return result;
        if (size != sizeof(data) || !valid_calibration(data)) return ESP_ERR_INVALID_RESPONSE;
        calibration = settings_from(data);
        return ESP_OK;
    }

    void run_motor_calibration()
    {
        ESP_LOGW(tag, "Secure the robot with both wheels off the floor before powering the motors.");
        ESP_LOGI(tag, "L <PWM> or R <PWM> tests a start. Negative PWM reverses direction.");
        ESP_LOGI(tag, "Add a second PWM to see if the same wheel keeps turning at that value.");
        ESP_LOGI(tag, "C <left> <right> compares steady speeds. Start with C 255 255.");
        ESP_LOGI(tag, "W <minimum> <left> <right> saves matched settings. S cancels a run. Q exits.");

        for (;;)
        {
            char line[40];
            if (!read_line(line)) continue;
            const char command = static_cast<char>(std::toupper(static_cast<unsigned char>(line[0])));
            if (command == 'Q') break;
            if (command == 'S')
            {
                if (robot_hardware::set_motor_pwm(0, 0) != ESP_OK) break;
                continue;
            }
            int values[3]{};
            const int count = parse_pwm_arguments(line + 1, values);
            if (((command == 'L' || command == 'R') &&
                 (count == 1 || (count == 2 && values[0] * values[1] >= 0))) ||
                (command == 'C' && count == 2 && values[0] > 0 && values[1] > 0))
            {
                if (!run_measurement(command, values, count)) break;
                continue;
            }
            if (command == 'W' && count == 3)
            {
                const StoredCalibration data{static_cast<int16_t>(values[0]),
                                             static_cast<int16_t>(values[1]),
                                             static_cast<int16_t>(values[2])};
                if (valid_calibration(data))
                {
                    const esp_err_t result = save(data);
                    if (result == ESP_OK)
                    {
                        const auto calibration = settings_from(data);
                        ESP_LOGI(tag, "Saved minimum PWM=%d, left factor=%.3f, right factor=%.3f",
                                 calibration.minimum_pwm, calibration.left_multiplier, calibration.right_multiplier);
                    }
                    else ESP_LOGE(tag, "Could not save motor calibration (%s)", esp_err_to_name(result));
                    continue;
                }
            }
            ESP_LOGW(tag, "Invalid command or PWM. Enter L, R, C, or W with the required values.");
        }

        if (robot_hardware::set_motor_pwm(0, 0) == ESP_OK)
            ESP_LOGI(tag, "Outputs off. Switch off the battery. Reset to return to balance mode.");
        else
            ESP_LOGE(tag, "Output disable failed. Switch off the motor battery.");
    }
}
