#include "robot_display.hpp"
#include "robot_board.hpp"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>

// USB logs stay plain; LCD text colour is set separately below.
#if defined(CONFIG_LOG_COLORS) && CONFIG_LOG_COLORS
#error "Disable LOG_COLORS in menuconfig for this plain-text LCD log view."
#endif

namespace robot_hardware
{
    namespace
    {
        constexpr char tag[] = "robot_display";
        constexpr unsigned queue_depth = 32;
        struct LogEntry { char text[256]; };

        lv_display_t* display = nullptr;
        lv_obj_t* dashboard = nullptr;
        lv_obj_t* state_label = nullptr;
        lv_obj_t* wifi_label = nullptr;
        lv_obj_t* voltage_label = nullptr;
        lv_obj_t* address_label = nullptr;
        lv_obj_t* hint_label = nullptr;
        lv_obj_t* qr = nullptr;
        bool dashboard_ready = false;

        lv_obj_t* make_label(lv_obj_t* screen, int x, int y, uint32_t colour, const char* text)
        {
            lv_obj_t* label = lv_label_create(screen);
            if (label)
            {
                lv_obj_set_pos(label, x, y);
                lv_obj_set_style_text_color(label, lv_color_hex(colour), 0);
                lv_label_set_text(label, text);
            }
            return label;
        }

        lv_obj_t* log_label = nullptr;
        QueueHandle_t log_queue = nullptr;
        bool init_attempted = false;
        char history[4096] = {};
        std::atomic<TaskHandle_t> render_task{nullptr};
        std::atomic<vprintf_like_t> serial_output{std::vprintf};
        std::atomic<unsigned> dropped_logs{0};

        int copy_log(const char* format, va_list arguments)
        {
            if (xTaskGetCurrentTaskHandle() != render_task.load())
            {
                LogEntry entry = {};
                va_list copy;
                va_copy(copy, arguments);
                int length = std::vsnprintf(entry.text, sizeof(entry.text), format, copy);
                va_end(copy);

                if (length >= static_cast<int>(sizeof(entry.text)))
                {
                    constexpr char ending[] = " [truncated]\n";
                    std::memcpy(entry.text + sizeof(entry.text) - sizeof(ending), ending, sizeof(ending));
                }
                if (length > 0 && xQueueSend(log_queue, &entry, 0) != pdTRUE)
                    ++dropped_logs;
            }
            return serial_output.load()(format, arguments);
        }

        void append_text(const char* text)
        {
            std::size_t length = std::strlen(history);
            std::size_t incoming = std::strlen(text);
            const char* first = history;
            // Each incoming message is smaller than history.
            while (length + incoming >= sizeof(history))
            {
                const char* newline = std::strchr(first, '\n');
                std::size_t removed = newline ? newline - first + 1 : length;
                first += removed;
                length -= removed;
            }
            std::memmove(history, first, length);
            std::memcpy(history + length, text, incoming + 1);
        }

        void update_logs(lv_timer_t*)
        {
            // LVGL already holds its lock while running this callback.
            render_task.store(xTaskGetCurrentTaskHandle());
            LogEntry entry = {};
            unsigned skipped = dropped_logs.exchange(0);
            bool changed = skipped != 0;
            if (skipped)
            {
                std::size_t length = std::strlen(history);
                std::snprintf(entry.text, sizeof(entry.text),
                              "%s[screen skipped %u log messages]\n",
                              length && history[length - 1] != '\n' ? "\n" : "", skipped);
                append_text(entry.text);
            }
            for (unsigned i = 0; i < queue_depth && xQueueReceive(log_queue, &entry, 0) == pdTRUE; ++i)
            {
                append_text(entry.text);
                changed = true;
            }
            if (!changed) return;

            std::size_t length = std::strlen(history);
            bool newline = length && history[length - 1] == '\n';
            if (newline) history[length - 1] = '\0';
            lv_label_set_text(log_label, history);
            if (newline) history[length - 1] = '\n';
            lv_obj_update_layout(log_label);
            int32_t bottom = lv_obj_get_height(log_label) - robot_board::display_height;
            lv_obj_scroll_to_y(lv_display_get_screen_active(display), bottom > 0 ? bottom : 0, LV_ANIM_OFF);
        }

    }

    esp_err_t init_display()
    {
        // One setup attempt per boot; a failed setup requires a reset.
        if (init_attempted) return ESP_ERR_INVALID_STATE;
        init_attempted = true;
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        gpio_num_t backlight = static_cast<gpio_num_t>(robot_board::display_backlight_pin);
        gpio_config_t gpio = {};
        spi_bus_config_t bus = {};
        esp_lcd_panel_io_spi_config_t io = {};
        esp_lcd_panel_dev_config_t device = {};
        lvgl_port_cfg_t port = ESP_LVGL_PORT_INIT_CONFIG();
        lvgl_port_display_cfg_t cfg = {};

        gpio.pin_bit_mask = 1ULL << robot_board::display_backlight_pin;
        gpio.mode = GPIO_MODE_OUTPUT;
        ESP_RETURN_ON_ERROR(gpio_set_level(backlight, 0), tag, "Backlight preparation failed");
        ESP_RETURN_ON_ERROR(gpio_config(&gpio), tag, "Backlight setup failed");

        bus.mosi_io_num = robot_board::display_mosi_pin;
        bus.miso_io_num = -1;
        bus.sclk_io_num = robot_board::display_clock_pin;
        bus.quadwp_io_num = -1;
        bus.quadhd_io_num = -1;
        bus.max_transfer_sz = robot_board::display_width * 20 * 2;
        ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO), tag, "SPI setup failed");

        io.cs_gpio_num = robot_board::display_cs_pin;
        io.dc_gpio_num = robot_board::display_dc_pin;
        io.pclk_hz = 10000000;
        io.trans_queue_depth = 4;
        io.lcd_cmd_bits = 8;
        io.lcd_param_bits = 8;
        ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(SPI2_HOST, &io, &panel_io), tag, "LCD communication failed");

        device.reset_gpio_num = robot_board::display_reset_pin;
        device.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        device.bits_per_pixel = 16;
        device.data_endian = LCD_RGB_DATA_ENDIAN_LITTLE;
        ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(panel_io, &device, &panel), tag, "LCD driver creation failed");
        ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(panel), tag, "LCD reset failed");
        ESP_RETURN_ON_ERROR(esp_lcd_panel_init(panel), tag, "LCD initialisation failed");
        ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(panel, true), tag, "LCD colour setup failed");

        // Finish LCD commands before LVGL starts drawing over SPI.
        ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(panel, true), tag, "LCD activation failed");

        port.task_priority = 1;
        port.task_affinity = 0;
        port.task_max_sleep_ms = 50;
        ESP_RETURN_ON_ERROR(lvgl_port_init(&port), tag, "LVGL setup failed");
        cfg.io_handle = panel_io;
        cfg.panel_handle = panel;
        cfg.hres = robot_board::display_width;
        cfg.vres = robot_board::display_height;
        cfg.buffer_size = robot_board::display_width * 20;
        cfg.double_buffer = true;
        cfg.color_format = LV_COLOR_FORMAT_RGB565;
        cfg.rotation.swap_xy = true;
        cfg.rotation.mirror_x = true;
        cfg.flags.buff_dma = true;
        display = lvgl_port_add_disp(&cfg);
        ESP_RETURN_ON_FALSE(display, ESP_ERR_NO_MEM, tag, "Display allocation failed");

        ESP_RETURN_ON_FALSE(lvgl_port_lock(1000), ESP_ERR_TIMEOUT, tag, "Display lock failed");
        lv_obj_t* screen = lv_display_get_screen_active(display);
        lv_obj_set_style_bg_color(screen, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
        lv_obj_set_style_pad_all(screen, 0, 0);
        lv_obj_set_scrollbar_mode(screen, LV_SCROLLBAR_MODE_OFF);
        log_label = lv_label_create(screen);
        if (log_label)
        {
            lv_obj_set_width(log_label, robot_board::display_width);
            lv_obj_set_style_text_color(log_label, lv_palette_lighten(LV_PALETTE_BLUE, 2), 0);
            lv_obj_set_style_text_font(log_label, &lv_font_montserrat_10, 0);
            lv_obj_set_style_text_line_space(log_label, 0, 0);
            lv_obj_set_style_text_letter_space(log_label, 0, 0);
            lv_label_set_long_mode(log_label, LV_LABEL_LONG_WRAP);
            lv_label_set_text(log_label, "");
        }
        dashboard = lv_obj_create(screen);
        if (dashboard)
        {
            lv_obj_remove_style_all(dashboard);
            lv_obj_set_size(dashboard, robot_board::display_width, robot_board::display_height);
            lv_obj_remove_flag(dashboard, LV_OBJ_FLAG_SCROLLABLE);
            make_label(dashboard, 10, 10, 0x8ab4ff, "ELEKTOR ROBOT");
            make_label(dashboard, 10, 43, 0xaabaca, "Motor supply");
            voltage_label = make_label(dashboard, 10, 63, 0xffffff, "--");
            make_label(dashboard, 10, 95, 0xaabaca, "Wi-Fi");
            wifi_label = make_label(dashboard, 10, 115, 0xffffff, "Starting");
            address_label = make_label(dashboard, 10, 167, 0x8ab4ff, "");
            hint_label = make_label(dashboard, 10, 142, 0xffda82, "");
            state_label = make_label(dashboard, 10, 207, 0x70e4b0, "Starting");
            qr = lv_qrcode_create(dashboard);
            if (qr)
            {
                lv_obj_add_flag(qr, LV_OBJ_FLAG_HIDDEN);
                lv_qrcode_set_size(qr, 132);
                lv_qrcode_set_dark_color(qr, lv_color_black());
                lv_qrcode_set_light_color(qr, lv_color_white());
                lv_obj_set_style_outline_width(qr, 16, 0);
                lv_obj_set_style_outline_color(qr, lv_color_white(), 0);
                lv_obj_set_style_outline_opa(qr, LV_OPA_COVER, 0);
                lv_obj_set_style_outline_pad(qr, 0, 0);
                lv_obj_set_pos(qr, 168, 22);
            }
        }
        lvgl_port_unlock();
        ESP_RETURN_ON_FALSE(state_label && wifi_label && voltage_label && address_label && hint_label, ESP_ERR_NO_MEM, tag, "Dashboard allocation failed");
        ESP_RETURN_ON_FALSE(log_label, ESP_ERR_NO_MEM, tag, "Text allocation failed");
        ESP_RETURN_ON_ERROR(gpio_set_level(backlight, 1), tag, "Backlight activation failed");
        dashboard_ready = true;
        return ESP_OK;
    }

    void show_status(const char* state, const char* wifi, float supply_voltage,
                     const char* address, const char* code, bool ap)
    {
        if (!dashboard_ready || !lvgl_port_lock(20)) return;
        static char rendered_code[17] = {};
        static bool qr_visible = false;
        if (qr && ap && std::strcmp(code, rendered_code) != 0)
        {
            char payload[96];
            const int length = std::snprintf(payload, sizeof(payload),
                "WIFI:T:WPA;S:Elektor-Robot;P:%s;;", code);
            qr_visible = lv_qrcode_update(qr, payload, length) == LV_RESULT_OK;
            std::snprintf(rendered_code, sizeof(rendered_code), "%s", code);
            if (qr_visible) lv_obj_remove_flag(qr, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(qr, LV_OBJ_FLAG_HIDDEN);
        }
        if (!ap && rendered_code[0])
        {
            lv_obj_add_flag(qr, LV_OBJ_FLAG_HIDDEN);
            rendered_code[0] = 0;
            qr_visible = false;
        }
        char url[40] = {};
        if (*address)
            std::snprintf(url, sizeof(url), "https://%s", address);
        char hint[40] = {};
        if (ap && qr_visible) std::snprintf(hint, sizeof(hint), "Scan to join");
        else if (ap && *code) std::snprintf(hint, sizeof(hint), "Key %s", code);
        if (std::strcmp(lv_label_get_text(address_label), url)) lv_label_set_text(address_label, url);
        if (std::strcmp(lv_label_get_text(hint_label), hint)) lv_label_set_text(hint_label, hint);
        if (std::strcmp(lv_label_get_text(wifi_label), wifi))
        {
            lv_obj_set_width(wifi_label, ap ? 140 : 300);
            lv_label_set_long_mode(wifi_label, LV_LABEL_LONG_MODE_CLIP);
            lv_obj_set_height(wifi_label, 20);
        }
        char volts[24] = "--";
        if (supply_voltage > 0.0f)
            std::snprintf(volts, sizeof(volts), "%.2f V", supply_voltage);
        if (std::strcmp(lv_label_get_text(voltage_label), volts))
            lv_label_set_text(voltage_label, volts);
        if (std::strcmp(lv_label_get_text(wifi_label), wifi))
            lv_label_set_text(wifi_label, wifi);
        if (std::strcmp(lv_label_get_text(state_label), state))
            lv_label_set_text(state_label, state);
        lvgl_port_unlock();
    }

    esp_err_t enable_display_logging()
    {
        if (!log_label || log_queue) return ESP_ERR_INVALID_STATE;
        ESP_RETURN_ON_FALSE(lvgl_port_lock(1000), ESP_ERR_TIMEOUT, tag, "Log setup lock failed");
        log_queue = xQueueCreate(queue_depth, sizeof(LogEntry));
        lv_timer_t* timer = log_queue ? lv_timer_create(update_logs, 50, nullptr) : nullptr;
        if (timer)
        {
            if (dashboard) lv_obj_add_flag(dashboard, LV_OBJ_FLAG_HIDDEN);
            dashboard_ready = false;
        }
        lvgl_port_unlock();
        if (!timer)
        {
            if (log_queue) vQueueDelete(log_queue);
            log_queue = nullptr;
            return ESP_ERR_NO_MEM;
        }
        serial_output.store(esp_log_set_vprintf(copy_log));
        return ESP_OK;
    }
}
