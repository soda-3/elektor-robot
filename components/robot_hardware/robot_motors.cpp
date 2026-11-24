#include "robot_motors.hpp"
#include "robot_board.hpp"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include <cstdlib>
#include <cstdint>

namespace robot_hardware
{
    namespace
    {
        constexpr char tag[] = "robot_motors";
        constexpr ledc_mode_t mode = LEDC_LOW_SPEED_MODE;
        constexpr ledc_timer_t timer = LEDC_TIMER_0;
        constexpr uint32_t full_scale_command = 255;
        constexpr uint32_t full_on_duty = 256;
        constexpr int maximum_reference_pwm = 257;
        constexpr int unknown_pwm = maximum_reference_pwm + 1;

        struct Motor
        {
            int enable_pin;
            int input_1_pin;
            int input_2_pin;
            ledc_channel_t channel;
        };
        // Verified on this robot: A is the right wheel, B is the left wheel.
        // Positive duty turns A backward and B forward (opposite mounting).
        constexpr Motor motors[] = {
            {robot_board::motor_a_enable_pin, robot_board::motor_a_input_1_pin,
             robot_board::motor_a_input_2_pin, LEDC_CHANNEL_0},
            {robot_board::motor_b_enable_pin, robot_board::motor_b_input_1_pin,
             robot_board::motor_b_input_2_pin, LEDC_CHANNEL_1}
        };
        bool pwm_configured[2] = {};
        int applied_pwm[2] = {};
        bool init_attempted = false;
        bool ready = false;

        esp_err_t disable_outputs()
        {
            esp_err_t first_error = ESP_OK;
            for (unsigned i = 0; i < 2; ++i)
            {
                esp_err_t result = pwm_configured[i]
                    ? ledc_stop(mode, motors[i].channel, 0)
                    : gpio_set_level(static_cast<gpio_num_t>(motors[i].enable_pin), 0);
                // Always attempt both motors, even when the first call fails.
                if (result == ESP_OK) applied_pwm[i] = 0;
                if (first_error == ESP_OK) first_error = result;
            }
            return first_error;
        }

        esp_err_t fail_motor_setup(esp_err_t error)
        {
            ready = false;
            esp_err_t stop_result = disable_outputs();
            ESP_LOGE(tag, "Motor setup failed (%s); reset required", esp_err_to_name(error));
            if (stop_result != ESP_OK)
                ESP_LOGE(tag, "Output disable also failed (%s)", esp_err_to_name(stop_result));
            return error;
        }

        esp_err_t apply_motor_pwm(const Motor& motor, int previous, int pwm)
        {
            if (pwm == previous) return ESP_OK;
            if (pwm == 0) return ledc_stop(mode, motor.channel, 0);

            if (previous == unknown_pwm || previous == 0 || (pwm > 0) != (previous > 0))
            {
                esp_err_t result = gpio_set_level(static_cast<gpio_num_t>(motor.input_1_pin), pwm > 0);
                if (result != ESP_OK) return result;
                result = gpio_set_level(static_cast<gpio_num_t>(motor.input_2_pin), pwm < 0);
                if (result != ESP_OK) return result;
            }

            const auto magnitude = static_cast<uint32_t>(std::abs(pwm));
            // Arduino analogWrite maps exactly 255 to full-on and passes 256/257 through.
            const uint32_t duty = magnitude == full_scale_command ? full_on_duty : magnitude;
            const esp_err_t result = ledc_set_duty(mode, motor.channel, duty);
            if (result != ESP_OK) return result;
            return ledc_update_duty(mode, motor.channel);
        }
    }

    esp_err_t init_motors()
    {
        // Reserve LEDC timer 0 and channels 0/1. Call motor functions from one task.
        // One setup attempt per boot; partial setup requires reset.
        if (init_attempted) return ESP_ERR_INVALID_STATE;
        init_attempted = true;
        gpio_config_t config = {};
        config.mode = GPIO_MODE_OUTPUT;
        for (const Motor& motor : motors)
        {
            const int pins[] = {motor.enable_pin, motor.input_1_pin, motor.input_2_pin};
            for (int pin : pins)
            {
                esp_err_t result = gpio_set_level(static_cast<gpio_num_t>(pin), 0);
                if (result != ESP_OK) return fail_motor_setup(result);
                config.pin_bit_mask |= 1ULL << pin;
            }
        }
        esp_err_t result = gpio_config(&config);
        if (result != ESP_OK) return fail_motor_setup(result);

        ledc_timer_config_t timer_config = {};
        timer_config.speed_mode = mode;
        timer_config.timer_num = timer;
        timer_config.duty_resolution = LEDC_TIMER_8_BIT;
        timer_config.freq_hz = 1000;
        timer_config.clk_cfg = LEDC_USE_XTAL_CLK;
        result = ledc_timer_config(&timer_config);
        if (result != ESP_OK) return fail_motor_setup(result);

        for (unsigned i = 0; i < 2; ++i)
        {
            ledc_channel_config_t channel = {};
            channel.gpio_num = motors[i].enable_pin;
            channel.speed_mode = mode;
            channel.channel = motors[i].channel;
            channel.intr_type = LEDC_INTR_DISABLE;
            channel.timer_sel = timer;
            channel.duty = 0;
            channel.hpoint = 0;
            result = ledc_channel_config(&channel);
            if (result != ESP_OK) return fail_motor_setup(result);
            pwm_configured[i] = true;
        }
        result = disable_outputs();
        if (result != ESP_OK) return fail_motor_setup(result);
        ready = true;
        return ESP_OK;
    }

    esp_err_t set_motor_pwm(int motor_a, int motor_b)
    {
        if (!ready) return ESP_ERR_INVALID_STATE;
        const int commands[] = {motor_a, motor_b};
        for (int command : commands)
            if (command < -maximum_reference_pwm || command > maximum_reference_pwm)
                return ESP_ERR_INVALID_ARG;

        esp_err_t first_error = ESP_OK;
        for (unsigned i = 0; i < 2; ++i)
        {
            const esp_err_t result = apply_motor_pwm(motors[i], applied_pwm[i], commands[i]);
            applied_pwm[i] = result == ESP_OK ? commands[i] : unknown_pwm;
            if (first_error == ESP_OK) first_error = result;
        }
        return first_error;
    }
}
