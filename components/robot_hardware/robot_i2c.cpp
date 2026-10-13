#include "robot_i2c.hpp"
#include "robot_board.hpp"
#include "driver/i2c_master.h"

namespace robot_hardware
{
    static i2c_master_bus_handle_t bus_handle = nullptr;

    esp_err_t init_i2c()
    {
        i2c_master_bus_config_t config = {};

        config.i2c_port = 0;
        config.sda_io_num =
            static_cast<gpio_num_t>(robot_board::i2c_sda_pin);
        config.scl_io_num =
            static_cast<gpio_num_t>(robot_board::i2c_scl_pin);
        config.clk_source = I2C_CLK_SRC_DEFAULT;
        config.glitch_ignore_cnt = 7;
        config.flags.enable_internal_pullup = true;

        return i2c_new_master_bus(&config, &bus_handle);
    }

    i2c_master_bus_handle_t get_i2c_bus()
    {
        return bus_handle;
    }
}