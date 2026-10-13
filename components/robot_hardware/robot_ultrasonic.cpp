#include "robot_ultrasonic.hpp"
#include "robot_board.hpp"
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <cstddef>
#include <cstdint>

namespace robot_hardware
{
    namespace
    {
        constexpr char tag[] = "robot_ultrasonic";
        constexpr gpio_num_t trigger_pin =
            static_cast<gpio_num_t>(robot_board::ultrasonic_trigger_pin);
        constexpr gpio_num_t echo_pin =
            static_cast<gpio_num_t>(robot_board::ultrasonic_echo_pin);

        rmt_channel_handle_t receiver = nullptr;
        QueueHandle_t echo_queue = nullptr;
        rmt_symbol_word_t symbols[64] = {};
        bool init_attempted = false;
        bool ready = false;

        bool echo_received(rmt_channel_handle_t,
                           const rmt_rx_done_event_data_t* event,
                           void* user_data)
        {
            uint32_t duration_us = 0;
            unsigned pulses = 0;
            for (std::size_t i = 0; i < event->num_symbols; ++i)
            {
                const rmt_symbol_word_t& symbol = event->received_symbols[i];
                if (symbol.level0 && symbol.duration0)
                {
                    duration_us += symbol.duration0;
                    ++pulses;
                }
                if (symbol.level1 && symbol.duration1)
                {
                    duration_us += symbol.duration1;
                    ++pulses;
                }
            }
            if (pulses != 1 || event->num_symbols >= 64) duration_us = 0;
            BaseType_t task_woken = pdFALSE;
            xQueueSendFromISR(static_cast<QueueHandle_t>(user_data),
                             &duration_us, &task_woken);
            return task_woken == pdTRUE;
        }
    }

    esp_err_t init_ultrasonic()
    {
        // As with the display, reset before retrying a failed setup.
        if (init_attempted) return ESP_ERR_INVALID_STATE;
        init_attempted = true;

        ESP_RETURN_ON_ERROR(gpio_set_level(trigger_pin, 0), tag, "Trigger preparation failed");
        gpio_config_t gpio = {};
        gpio.pin_bit_mask = 1ULL << robot_board::ultrasonic_trigger_pin;
        gpio.mode = GPIO_MODE_OUTPUT;
        ESP_RETURN_ON_ERROR(gpio_config(&gpio), tag, "Trigger setup failed");
        gpio.pin_bit_mask = 1ULL << robot_board::ultrasonic_echo_pin;
        gpio.mode = GPIO_MODE_INPUT;
        ESP_RETURN_ON_ERROR(gpio_config(&gpio), tag, "Echo setup failed");

        echo_queue = xQueueCreate(1, sizeof(uint32_t));
        ESP_RETURN_ON_FALSE(echo_queue, ESP_ERR_NO_MEM, tag, "Echo queue allocation failed");

        rmt_rx_channel_config_t config = {};
        config.gpio_num = echo_pin;
        config.clk_src = RMT_CLK_SRC_DEFAULT;
        config.resolution_hz = 1000000; // One hardware tick = one microsecond.
        config.mem_block_symbols = 64;
        ESP_RETURN_ON_ERROR(rmt_new_rx_channel(&config, &receiver), tag, "RMT setup failed");

        rmt_rx_event_callbacks_t callbacks = {};
        callbacks.on_recv_done = echo_received;
        ESP_RETURN_ON_ERROR(
            rmt_rx_register_event_callbacks(receiver, &callbacks, echo_queue),
            tag, "Echo callback setup failed");

        ready = true;
        return ESP_OK;
    }

    // Call from one task; later this will be separate from balancing.
    esp_err_t read_distance_cm(float& distance_cm)
    {
        if (!ready) return ESP_ERR_INVALID_STATE;

        // Leave time between pings; other tasks can run during this wait.
        vTaskDelay(pdMS_TO_TICKS(60) + 1);
        if (gpio_get_level(echo_pin)) return ESP_ERR_INVALID_STATE;
        xQueueReset(echo_queue);
        ESP_RETURN_ON_ERROR(rmt_enable(receiver), tag, "RMT enable failed");

        rmt_receive_config_t config = {};
        config.signal_range_min_ns = 1000;
        config.signal_range_max_ns = 25000000;
        esp_err_t result = rmt_receive(receiver, symbols, sizeof(symbols), &config);

        if (result == ESP_OK)
        {
            esp_rom_delay_us(2);
            result = gpio_set_level(trigger_pin, 1);
            if (result == ESP_OK)
            {
                esp_rom_delay_us(10);
                result = gpio_set_level(trigger_pin, 0);
            }
        }

        uint32_t duration_us = 0;
        if (result == ESP_OK &&
            xQueueReceive(echo_queue, &duration_us, pdMS_TO_TICKS(60)) != pdTRUE)
        {
            result = ESP_ERR_TIMEOUT;
        }

        // Stop reception even if the sensor did not reply.
        esp_err_t stop_result = rmt_disable(receiver);
        if (stop_result != ESP_OK)
        {
            ready = false;
            return stop_result;
        }
        if (result != ESP_OK) return result;
        if (duration_us == 0) return ESP_ERR_TIMEOUT;

        // Sound travels out and back: duration * speed / 2.
        float measured_cm = static_cast<float>(duration_us) * 0.01715f;
        if (measured_cm < 2.0f || measured_cm > 400.0f)
            return ESP_ERR_INVALID_RESPONSE;

        distance_cm = measured_cm;
        return ESP_OK;
    }
}