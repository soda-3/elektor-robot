#include "robot_encoders.hpp"
#include "robot_board.hpp"
#include "driver/pulse_cnt.h"
#include "esp_check.h"

namespace robot_hardware
{
    namespace
    {
        constexpr char tag[] = "robot_encoders";
        constexpr int count_limit = 30000;

        struct Encoder
        {
            pcnt_unit_handle_t unit = nullptr;
            pcnt_channel_handle_t channels[2] = {};
        };

        Encoder encoders[2];
        bool init_attempted = false;
        bool ready = false;

        esp_err_t configure_encoder(Encoder& encoder, int pin_1, int pin_2, bool reverse)
        {
            pcnt_unit_config_t unit_config = {};
            unit_config.low_limit = -count_limit;
            unit_config.high_limit = count_limit;
            unit_config.flags.accum_count = true;
            ESP_RETURN_ON_ERROR(
                pcnt_new_unit(&unit_config, &encoder.unit),
                tag, "Counter allocation failed");

            pcnt_glitch_filter_config_t filter = {};
            filter.max_glitch_ns = 1000;
            ESP_RETURN_ON_ERROR(
                pcnt_unit_set_glitch_filter(encoder.unit, &filter),
                tag, "Counter filter setup failed");

            for (unsigned i = 0; i < 2; ++i)
            {
                pcnt_chan_config_t channel_config = {};
                channel_config.edge_gpio_num = i == 0 ? pin_1 : pin_2;
                channel_config.level_gpio_num = i == 0 ? pin_2 : pin_1;
                ESP_RETURN_ON_ERROR(
                    pcnt_new_channel(encoder.unit, &channel_config, &encoder.channels[i]),
                    tag, "Encoder channel allocation failed");

                bool decrease_on_rising = (i == 0) != reverse;
                ESP_RETURN_ON_ERROR(
                    pcnt_channel_set_edge_action(
                        encoder.channels[i],
                        decrease_on_rising ? PCNT_CHANNEL_EDGE_ACTION_DECREASE : PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                        decrease_on_rising ? PCNT_CHANNEL_EDGE_ACTION_INCREASE : PCNT_CHANNEL_EDGE_ACTION_DECREASE),
                    tag, "Encoder edge setup failed");
                ESP_RETURN_ON_ERROR(
                    pcnt_channel_set_level_action(
                        encoder.channels[i],
                        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                    tag, "Encoder direction setup failed");
            }

            ESP_RETURN_ON_ERROR(
                pcnt_unit_add_watch_point(encoder.unit, -count_limit),
                tag, "Lower count limit setup failed");
            ESP_RETURN_ON_ERROR(
                pcnt_unit_add_watch_point(encoder.unit, count_limit),
                tag, "Upper count limit setup failed");
            ESP_RETURN_ON_ERROR(pcnt_unit_enable(encoder.unit), tag, "Counter enable failed");
            ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(encoder.unit), tag, "Counter reset failed");
            return pcnt_unit_start(encoder.unit);
        }
    }

    esp_err_t init_encoders()
    {
        if (init_attempted) return ESP_ERR_INVALID_STATE;
        init_attempted = true;

        ESP_RETURN_ON_ERROR(
            configure_encoder(encoders[0], robot_board::motor_a_encoder_1_pin,
                              robot_board::motor_a_encoder_2_pin, false),
            tag, "Motor A encoder setup failed");
        ESP_RETURN_ON_ERROR(
            configure_encoder(encoders[1], robot_board::motor_b_encoder_1_pin,
                              robot_board::motor_b_encoder_2_pin, true),
            tag, "Motor B encoder setup failed");
        ready = true;
        return ESP_OK;
    }

    esp_err_t read_encoder_counts(EncoderCounts& counts)
    {
        if (!ready) return ESP_ERR_INVALID_STATE;

        EncoderCounts latest;
        ESP_RETURN_ON_ERROR(
            pcnt_unit_get_count(encoders[0].unit, &latest.motor_a),
            tag, "Motor A encoder read failed");
        ESP_RETURN_ON_ERROR(
            pcnt_unit_get_count(encoders[1].unit, &latest.motor_b),
            tag, "Motor B encoder read failed");
        counts = latest;
        return ESP_OK;
    }
}
