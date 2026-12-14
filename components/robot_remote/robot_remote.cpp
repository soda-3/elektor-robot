#include "robot_remote.hpp"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "bootloader_random.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <cstdint>
#include <cstring>

extern const char dashboard_html[] asm("_binary_robot_dashboard_html_start");

namespace robot_remote
{
    namespace
    {
        constexpr char tag[] = "robot_remote";
        constexpr char network_name[] = "Elektor-Robot";
        constexpr std::size_t password_length = 16;
        bool init_attempted = false;
        bool ap_ready = false;
        httpd_handle_t server = nullptr;
        char ap_host[32] = {};
        char ap_origin[40] = {};
        char session_token[33] = {};

        constexpr int64_t motion_timeout_us = 450000;
        constexpr int64_t status_timeout_us = 1000000;
        char held_direction = '\0';
        char pending_direction = '\0';
        bool neutral_pending = false;
        bool release_required = false;
        bool stop_requested = false;
        bool stop_pending = false;
        uint32_t last_sequence = 0;
        int64_t motion_us = 0;
        bool wifi_connected = false;
        constexpr int64_t distance_timeout_us = 500000;
        float front_distance_cm = 0.0f;
        int64_t distance_us = 0;
        float supply_voltage = 0.0f;
        int64_t voltage_us = 0;
        Status latest_status = {};
        int64_t status_us = 0;
        bool status_valid = false;
        portMUX_TYPE shared_lock = portMUX_INITIALIZER_UNLOCKED;

        // These helpers are called only while shared_lock is held.
        void end_motion(bool require_release)
        {
            if (held_direction) neutral_pending = true;
            held_direction = pending_direction = '\0';
            release_required = require_release;
        }

        bool status_fresh(int64_t now)
        {
            return status_valid && (latest_status.stopped || now - status_us < status_timeout_us);
        }

        void expire_motion(int64_t now)
        {
            if (held_direction && (now - motion_us >= motion_timeout_us || !status_fresh(now)))
                end_motion(true);
        }

        bool read_sequence(httpd_req_t* request, uint32_t& sequence)
        {
            char value[12] = {};
            if (httpd_req_get_hdr_value_str(request, "X-Robot-Sequence", value, sizeof(value)) != ESP_OK)
                return false;
            const char* end = value + std::strlen(value);
            const auto result = std::from_chars(value, end, sequence);
            return result.ec == std::errc{} && result.ptr == end && sequence != 0;
        }

        bool correct_host(httpd_req_t* request)
        {
            char host[32] = {};
            return httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) == ESP_OK &&
                   std::strcmp(host, ap_host) == 0;
        }

        bool authorised(httpd_req_t* request)
        {
            char origin[40] = {}, token[33] = {};
            return correct_host(request) && session_token[0] &&
                httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) == ESP_OK &&
                std::strcmp(origin, ap_origin) == 0 &&
                httpd_req_get_hdr_value_str(request, "X-Robot-Token", token, sizeof(token)) == ESP_OK &&
                std::strcmp(token, session_token) == 0;
        }

        esp_err_t reply(httpd_req_t* request, const char* status, const char* body)
        {
            httpd_resp_set_status(request, status);
            httpd_resp_set_hdr(request, "Cache-Control", "no-store");
            httpd_resp_set_hdr(request, "X-Content-Type-Options", "nosniff");
            return httpd_resp_sendstr(request, body);
        }

        esp_err_t page_handler(httpd_req_t* request)
        {
            if (!correct_host(request)) return reply(request, "403 Forbidden", "Use the AP IP address");
            httpd_resp_set_type(request, "text/html");
            httpd_resp_set_hdr(request, "Content-Security-Policy",
                "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'");
            return reply(request, "200 OK", dashboard_html);
        }

        esp_err_t session_handler(httpd_req_t* request)
        {
            char page_header[4] = {};
            if (!correct_host(request) ||
                httpd_req_get_hdr_value_str(request, "X-Robot-Page", page_header, sizeof(page_header)) != ESP_OK ||
                std::strcmp(page_header, "1") != 0)
                return reply(request, "403 Forbidden", "Open the dashboard first");
            // A newly opened page takes over; an earlier page cannot retain control.
            portENTER_CRITICAL(&shared_lock);
            end_motion(false);
            last_sequence = 0;
            portEXIT_CRITICAL(&shared_lock);
            uint8_t random_bytes[16];
            esp_fill_random(random_bytes, sizeof(random_bytes));
            constexpr char hex[] = "0123456789abcdef";
            for (unsigned i = 0; i < sizeof(random_bytes); ++i)
            {
                session_token[2 * i] = hex[random_bytes[i] >> 4];
                session_token[2 * i + 1] = hex[random_bytes[i] & 15];
            }
            session_token[32] = '\0';
            return reply(request, "200 OK", session_token);
        }

        esp_err_t poll_handler(httpd_req_t* request)
        {
            if (!authorised(request)) return reply(request, "403 Forbidden", "Reload the dashboard");
            if (request->content_len != 0) return reply(request, "400 Bad Request", "Empty body required");
            const int64_t now = esp_timer_get_time();
            portENTER_CRITICAL(&shared_lock);
            expire_motion(now);
            const bool fresh = status_fresh(now);
            const bool release = release_required;
            const Status snapshot = latest_status;
            const float distance_cm = now - distance_us < distance_timeout_us ? front_distance_cm : 0.0f;
            const float volts = now - voltage_us < 2500000 ? supply_voltage : 0.0f;
            portEXIT_CRITICAL(&shared_lock);
            char body[256];
            std::snprintf(body, sizeof(body),
                "{\"fresh\":%s,\"release_required\":%s,\"running\":%s,\"stopped\":%s,"
                "\"fault\":%s,\"forward_blocked\":%s,\"tilt\":%.2f,\"supply_voltage\":%.2f,"
                "\"distance_cm\":%.1f}",
                fresh ? "true" : "false", release ? "true" : "false",
                snapshot.running ? "true" : "false", snapshot.stopped ? "true" : "false",
                snapshot.fault ? "true" : "false", snapshot.forward_blocked ? "true" : "false",
                snapshot.tilt_deg, volts, distance_cm);
            httpd_resp_set_type(request, "application/json");
            return reply(request, "200 OK", body);
        }

        esp_err_t command_handler(httpd_req_t* request)
        {
            if (!authorised(request)) return reply(request, "403 Forbidden", "Reload the dashboard");
            if (request->content_len != 1) return reply(request, "400 Bad Request", "One command required");
            char value = 0;
            if (httpd_req_recv(request, &value, 1) != 1) return ESP_FAIL;
            if (!value || !std::strchr("FBLRNS", value))
                return reply(request, "400 Bad Request", "Unknown command");

            uint32_t sequence = 0;
            if (value != 'S' && !read_sequence(request, sequence))
                return reply(request, "400 Bad Request", "Command sequence required");

            const int64_t now = esp_timer_get_time();
            bool accepted = false;
            portENTER_CRITICAL(&shared_lock);
            expire_motion(now);
            if (value == 'S')
            {
                stop_requested = stop_pending = true;
                end_motion(true);
                accepted = true;
            }
            else if (!stop_requested && sequence > last_sequence)
            {
                // A newer release must win even if an older HTTP request arrives later.
                last_sequence = sequence;
                if (value == 'N')
                {
                    end_motion(false);
                    accepted = true;
                }
                else if (!release_required && status_fresh(now) && latest_status.running &&
                         !latest_status.fault && (value != 'F' || !latest_status.forward_blocked))
                {
                    held_direction = pending_direction = value;
                    motion_us = now;
                    accepted = true;
                }
            }
            portEXIT_CRITICAL(&shared_lock);
            return reply(request, accepted ? "202 Accepted" : "409 Conflict",
                         accepted ? "Command accepted" : "Movement unavailable; release and press again");
        }

        esp_err_t load_or_create_password(char (&password)[password_length + 1])
        {
            // Never erase NVS: it also contains the IMU calibration.
            ESP_RETURN_ON_ERROR(nvs_flash_init(), tag, "NVS initialisation failed");
            nvs_handle_t storage = 0;
            ESP_RETURN_ON_ERROR(
                nvs_open("robot_remote", NVS_READWRITE, &storage),
                tag, "Wi-Fi password storage failed");

            std::size_t size = sizeof(password);
            esp_err_t result = nvs_get_str(storage, "ap_password", password, &size);
            const bool generated = result == ESP_ERR_NVS_NOT_FOUND;
            if (generated)
            {
                constexpr char alphabet[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
                static_assert(sizeof(alphabet) - 1 == 32);
                uint8_t random_bytes[password_length];
                // Called before Wi-Fi/BT starts; no ADC is used by this project.
                bootloader_random_enable();
                esp_fill_random(random_bytes, sizeof(random_bytes));
                bootloader_random_disable();
                for (std::size_t i = 0; i < password_length; ++i)
                    password[i] = alphabet[random_bytes[i] & 31];
                password[password_length] = '\0';
                result = nvs_set_str(storage, "ap_password", password);
                if (result == ESP_OK) result = nvs_commit(storage);
            }
            nvs_close(storage);
            if (result != ESP_OK) return result;

            for (std::size_t i = 0; i < password_length; ++i)
            {
                bool valid_character =
                    (password[i] >= 'A' && password[i] <= 'Z') ||
                    (password[i] >= '2' && password[i] <= '9');
                if (!valid_character) return ESP_ERR_INVALID_STATE;
            }
            if (password[password_length] != '\0') return ESP_ERR_INVALID_STATE;
            ESP_LOGI(tag, "%s Wi-Fi AP password in NVS", generated ? "Saved new" : "Loaded existing");
            return ESP_OK;
        }

        void wifi_event(void*, esp_event_base_t, int32_t event_id, void*)
        {
            if (event_id == WIFI_EVENT_AP_STACONNECTED)
            {
                portENTER_CRITICAL(&shared_lock);
                wifi_connected = true;
                portEXIT_CRITICAL(&shared_lock);
                ESP_LOGI(tag, "Wi-Fi client connected");
            }
            else if (event_id == WIFI_EVENT_AP_STADISCONNECTED)
            {
                portENTER_CRITICAL(&shared_lock);
                wifi_connected = false;
                if (held_direction) end_motion(true);
                portEXIT_CRITICAL(&shared_lock);
                ESP_LOGI(tag, "Wi-Fi client disconnected");
            }
        }
    }

    esp_err_t init_wifi_ap()
    {
        // One setup attempt per boot; call before any other Wi-Fi/BT/ADC setup.
        if (init_attempted) return ESP_ERR_INVALID_STATE;
        init_attempted = true;

        char password[password_length + 1] = {};
        ESP_RETURN_ON_ERROR(
            load_or_create_password(password), tag, "AP password setup failed");
        ESP_RETURN_ON_ERROR(esp_netif_init(), tag, "Network setup failed");
        esp_err_t result = esp_event_loop_create_default();
        if (result != ESP_OK && result != ESP_ERR_INVALID_STATE)
        {
            ESP_LOGE(tag, "Event loop setup failed (%s)", esp_err_to_name(result));
            return result;
        }

        esp_netif_t* network = esp_netif_create_default_wifi_ap();
        ESP_RETURN_ON_FALSE(network, ESP_ERR_NO_MEM, tag, "AP interface allocation failed");

        wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
        ESP_RETURN_ON_ERROR(esp_wifi_init(&init), tag, "Wi-Fi driver setup failed");
        ESP_RETURN_ON_ERROR(
            esp_wifi_set_storage(WIFI_STORAGE_RAM), tag, "Wi-Fi storage setup failed");
        ESP_RETURN_ON_ERROR(
            esp_event_handler_instance_register(
                WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr, nullptr),
            tag, "Wi-Fi event setup failed");

        wifi_config_t config = {};
        std::memcpy(config.ap.ssid, network_name, sizeof(network_name));
        config.ap.ssid_len = sizeof(network_name) - 1;
        std::memcpy(config.ap.password, password, sizeof(password));
        config.ap.channel = 6;
        config.ap.max_connection = 1;
        config.ap.authmode = WIFI_AUTH_WPA2_PSK;

        ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), tag, "AP mode setup failed");
        ESP_RETURN_ON_ERROR(
            esp_wifi_set_config(WIFI_IF_AP, &config), tag, "AP configuration failed");
        ESP_RETURN_ON_ERROR(esp_wifi_start(), tag, "AP start failed");

        esp_netif_ip_info_t address = {};
        ESP_RETURN_ON_ERROR(
            esp_netif_get_ip_info(network, &address), tag, "AP address read failed");
        ESP_LOGI(tag, "Wi-Fi AP: %s", network_name);
        ESP_LOGI(tag, "AP password: %s", password);
        ESP_LOGI(tag, "AP address: " IPSTR, IP2STR(&address.ip));
        std::snprintf(ap_host, sizeof(ap_host), IPSTR, IP2STR(&address.ip));
        std::snprintf(ap_origin, sizeof(ap_origin), "http://%s", ap_host);
        ap_ready = true;
        return ESP_OK;
    }

    esp_err_t start_dashboard()
    {
        if (!ap_ready || server) return ESP_ERR_INVALID_STATE;
        httpd_config_t config = HTTPD_DEFAULT_CONFIG();
        config.task_priority = 1;
        config.core_id = 0;
        config.stack_size = 6144;
        config.max_open_sockets = 4;
        config.lru_purge_enable = true;
        config.recv_wait_timeout = 1;
        config.send_wait_timeout = 1;
        ESP_RETURN_ON_ERROR(httpd_start(&server, &config), tag, "Dashboard start failed");
        const httpd_uri_t routes[] = {
            {.uri = "/", .method = HTTP_GET, .handler = page_handler, .user_ctx = nullptr},
            {.uri = "/session", .method = HTTP_GET, .handler = session_handler, .user_ctx = nullptr},
            {.uri = "/poll", .method = HTTP_POST, .handler = poll_handler, .user_ctx = nullptr},
            {.uri = "/command", .method = HTTP_POST, .handler = command_handler, .user_ctx = nullptr}
        };
        for (const httpd_uri_t& route : routes)
        {
            esp_err_t result = httpd_register_uri_handler(server, &route);
            if (result != ESP_OK)
            {
                httpd_stop(server);
                server = nullptr;
                return result;
            }
        }
        ESP_LOGI(tag, "Dashboard: %s", ap_origin);
        return ESP_OK;
    }

    char read_command()
    {
        const int64_t now = esp_timer_get_time();
        char value = '\0';
        portENTER_CRITICAL(&shared_lock);
        expire_motion(now);
        if (stop_pending)
        {
            stop_pending = false;
            neutral_pending = false;
            value = 'S';
        }
        else if (neutral_pending)
        {
            neutral_pending = false;
            value = 'D';
        }
        else
        {
            value = pending_direction;
            pending_direction = '\0';
        }
        portEXIT_CRITICAL(&shared_lock);
        return value;
    }

    void block_phone_forward()
    {
        portENTER_CRITICAL(&shared_lock);
        if (held_direction == 'F') end_motion(true);
        portEXIT_CRITICAL(&shared_lock);
    }

    bool client_connected()
    {
        portENTER_CRITICAL(&shared_lock);
        const bool connected = wifi_connected;
        portEXIT_CRITICAL(&shared_lock);
        return connected;
    }

    void update_front_distance(float distance_cm)
    {
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&shared_lock);
        front_distance_cm = distance_cm;
        distance_us = now;
        portEXIT_CRITICAL(&shared_lock);
    }

    void update_supply_voltage(float volts)
    {
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&shared_lock);
        supply_voltage = volts;
        voltage_us = now;
        portEXIT_CRITICAL(&shared_lock);
    }

    bool read_status(Status& status)
    {
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&shared_lock);
        status = latest_status;
        const bool fresh = status_fresh(now);
        portEXIT_CRITICAL(&shared_lock);
        return fresh;
    }

    void update_status(const Status& status)
    {
        const bool valid = std::isfinite(status.tilt_deg);
        const int64_t now = esp_timer_get_time();
        portENTER_CRITICAL(&shared_lock);
        latest_status = valid ? status : Status{};
        status_us = now;
        status_valid = valid;
        portEXIT_CRITICAL(&shared_lock);
    }
}
