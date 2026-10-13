#include "robot_app.hpp"
#include "robot_i2c.hpp"
#include "robot_imu.hpp"
#include "robot_voltage_monitor.hpp"
#include "robot_motors.hpp"
#include "robot_display.hpp"
#include "robot_ultrasonic.hpp"
#include "esp_log.h"
#include "esp_app_desc.h"

namespace robot_app
{
    void start()
    {
        constexpr float minimum_drive_voltage = 10.5f;

        esp_err_t result = robot_hardware::init_motors();

        if (result != ESP_OK)
        {
            ESP_LOGE("robot_app",
                     "POST failed: motor disable configuration (%s)",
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
            ESP_LOGE("robot_app",
                     "POST failed: display logging setup (%s)",
                     esp_err_to_name(result));
            return;
        }

        ESP_LOGI("robot_app", "Firmware version: %s", esp_app_get_description()->version);
        ESP_LOGI("robot_app", "POST started");
        ESP_LOGI("robot_app", "Motor disable configuration: PASS");
        ESP_LOGI("robot_app", "Display setup: PASS");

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
            ESP_LOGE("robot_app", "POST failed: IMU identity check (%s)",
                     esp_err_to_name(result));
            return;
        }

        ESP_LOGI("robot_app", "IMU identity: PASS");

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
            ESP_LOGE("robot_app",
                     "POST failed: voltage monitor setup (%s)",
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
            return;
        }

        ESP_LOGI("robot_app",
                 "Motor supply voltage: PASS (%.2f V; minimum %.2f V)",
                 supply_voltage, minimum_drive_voltage);
        ESP_LOGI("robot_app", "POST passed; motors remain disabled");
    }
}