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
#include "wifi_store.hpp"
#include "esp_https_server.h"
#include "mbedtls/platform_util.h"
#include <atomic>
#include <new>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <cstdint>
#include <cstring>

extern const char dashboard_html[] asm("_binary_robot_dashboard_html_start");

#include "robot_ota.hpp"
#include "esp_app_desc.h"
#include "nvs.h"
#ifndef ROBOT_RELEASE
extern const uint8_t cert_start[] asm("_binary_robot_cert_pem_start");
extern const uint8_t cert_end[] asm("_binary_robot_cert_pem_end");
extern const uint8_t key_start[] asm("_binary_robot_key_pem_start");
extern const uint8_t key_end[] asm("_binary_robot_key_pem_end");

#endif
namespace robot_remote
{
    namespace
    {
        constexpr char tag[] = "robot_remote";
        constexpr char network_name[] = "Elektor-Robot";
        struct NetworkChange
        {
            char action = 0;
            char ssid[33] = {};
            char passphrase[64] = {};
        };
        QueueHandle_t changes = nullptr;
        EventGroupHandle_t events = nullptr;
        constexpr int home_connect_ms = 20000;
        constexpr int network_startup_ms = home_connect_ms + 8000; // Allow time for AP fallback and HTTPS.
        constexpr EventBits_t got_ip = BIT0;
        constexpr EventBits_t associated = BIT4;
        constexpr unsigned home_retries = 3;
        std::atomic<bool> home_enabled{false};
        constexpr EventBits_t ap_started = BIT1;
        constexpr EventBits_t dashboard_ready = BIT2;
        constexpr EventBits_t startup_failed = BIT3;
        esp_netif_t* station = nullptr;
        esp_netif_t* access_point = nullptr;
        NetworkInfo network_info{};
        std::atomic<bool> station_active{false};
        bool home_mode = false;
        Credentials saved{};
        std::atomic<bool> changing{false};
        httpd_handle_t server = nullptr;
        char ap_host[16] = {};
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
        // Only the HTTPS server task owns these session pointers.
        struct DriveSession { bool authenticated = false; };
        DriveSession* active_drive = nullptr;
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

        bool correct_host(httpd_req_t* request)
        {
            char host[32] = {};
            return httpd_req_get_hdr_value_str(request, "Host", host, sizeof(host)) == ESP_OK &&
                   std::strcmp(host, ap_host) == 0;
        }

        bool authorised(httpd_req_t* request)
        {
            char origin[40] = {}, token[33] = {};
            return (!home_mode || station_active.load()) && correct_host(request) && session_token[0] &&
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
            if (!correct_host(request)) return reply(request, "403 Forbidden", "Use the address on the LCD");
            httpd_resp_set_type(request, "text/html");
            char policy[256];
            std::snprintf(policy, sizeof(policy),
                "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                "connect-src 'self' wss://%s; frame-ancestors 'none'; base-uri 'none'; form-action 'none'", ap_host);
            httpd_resp_set_hdr(request, "Content-Security-Policy", policy);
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
            active_drive = nullptr;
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
            httpd_resp_set_hdr(request, "X-Robot-Network", home_mode ? "home" : "ap");
            httpd_resp_set_hdr(request, "X-Firmware", esp_app_get_description()->version);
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

        void request_stop()
        {
            portENTER_CRITICAL(&shared_lock);
            stop_requested = stop_pending = true;
            end_motion(true);
            portEXIT_CRITICAL(&shared_lock);
        }

        // If the socket is down, the dashboard can still request a motor stop.
        esp_err_t command_handler(httpd_req_t* request)
        {
            if (!authorised(request)) return reply(request, "403 Forbidden", "Reload the dashboard");
            char value = 0;
            if (request->content_len != 1 || httpd_req_recv(request, &value, 1) != 1 || value != 'S')
                return ESP_FAIL;
            request_stop();
            return reply(request, "202 Accepted", "Stop requested");
        }

        void free_drive(void* context)
        {
            auto* session = static_cast<DriveSession*>(context);
            if (session == active_drive)
            {
                active_drive = nullptr;
                portENTER_CRITICAL(&shared_lock);
                end_motion(true);
                portEXIT_CRITICAL(&shared_lock);
            }
            delete session;
        }

        // Echo the ESP clock so the browser can mark commands without synchronising clocks.
        esp_err_t acknowledge(httpd_req_t* request, char result)
        {
            char text[24];
            std::snprintf(text, sizeof(text), "%c%lld", result,
                          static_cast<long long>(esp_timer_get_time() / 1000));
            httpd_ws_frame_t frame{};
            frame.type = HTTPD_WS_TYPE_TEXT;
            frame.payload = reinterpret_cast<uint8_t*>(text);
            frame.len = std::strlen(text);
            return httpd_ws_send_frame(request, &frame);
        }

        esp_err_t drive_handler(httpd_req_t* request)
        {
            if (home_mode && !station_active.load()) return ESP_FAIL;
            if (request->method == HTTP_GET)
            {
                char origin[40]{};
                if (!correct_host(request) ||
                    httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK ||
                    std::strcmp(origin, ap_origin) != 0 ||
                    httpd_ws_get_fd_info(request->handle, httpd_req_to_sockfd(request)) != HTTPD_WS_CLIENT_WEBSOCKET)
                    return ESP_FAIL;
                request->sess_ctx = new (std::nothrow) DriveSession{};
                request->free_ctx = free_drive;
                return request->sess_ctx ? ESP_OK : ESP_ERR_NO_MEM;
            }

            auto* session = static_cast<DriveSession*>(request->sess_ctx);
            char data[48]{};
            httpd_ws_frame_t frame{};
            frame.payload = reinterpret_cast<uint8_t*>(data);
            if (!session || httpd_ws_recv_frame(request, &frame, sizeof(data) - 1) != ESP_OK ||
                !frame.final || frame.type != HTTPD_WS_TYPE_TEXT || !frame.len ||
                std::memchr(data, 0, frame.len)) return ESP_FAIL;

            if (!session->authenticated)
            {
                if (!session_token[0] || frame.len != 32 || std::memcmp(data, session_token, 32))
                    return ESP_FAIL;
                session->authenticated = true;
                active_drive = session;
                portENTER_CRITICAL(&shared_lock);
                end_motion(false);
                portEXIT_CRITICAL(&shared_lock);
                return acknowledge(request, 'K');
            }
            if (session != active_drive) return ESP_FAIL;
            if (frame.len == 1)
            {
                if (data[0] == '?') return acknowledge(request, 'K');
                if (data[0] == 'S')
                {
                    request_stop();
                    return acknowledge(request, 'S');
                }
                if (data[0] != 'N') return ESP_FAIL;
                portENTER_CRITICAL(&shared_lock);
                end_motion(false);
                portEXIT_CRITICAL(&shared_lock);
                return acknowledge(request, 'K');
            }

            // P starts a press. H can only renew an existing hold on this ordered socket.
            if (frame.len < 3 || (data[0] != 'P' && data[0] != 'H') ||
                !std::strchr("FBLR", data[1])) return ESP_FAIL;
            int64_t stamp = 0;
            const auto parsed = std::from_chars(data + 2, data + frame.len, stamp);
            if (parsed.ec != std::errc{} || parsed.ptr != data + frame.len || stamp <= 0)
                return ESP_FAIL;
            const char value = data[1];
            const int64_t now = esp_timer_get_time();
            const bool timely = stamp <= now / 1000 && now / 1000 - stamp <= 300;
            portENTER_CRITICAL(&shared_lock);
            expire_motion(now);
            const bool accepted = timely && !stop_requested && status_fresh(now) &&
                latest_status.running && !latest_status.stopped && !latest_status.fault &&
                (value != 'F' || !latest_status.forward_blocked) &&
                (data[0] == 'P' || (!release_required && held_direction == value));
            if (accepted)
            {
                release_required = false;
                held_direction = pending_direction = value;
                motion_us = now;
            }
            else end_motion(true);
            portEXIT_CRITICAL(&shared_lock);
            return acknowledge(request, accepted ? 'K' : 'X');
        }

        esp_err_t scan_handler(httpd_req_t* request)
        {
            if (!authorised(request)) return reply(request, "403 Forbidden", "Reconnect");
            Status status{};
            if (!read_status(status) || !status.stopped || status.fault)
                return reply(request, "409 Conflict", "Stop motors first");
            // Scanning is only initiated by the Settings button. It never selects a network.
            wifi_scan_config_t scan{};
            scan.scan_time.active.max = 100;
            if (esp_wifi_scan_start(&scan, true) != ESP_OK)
                return reply(request, "503 Service Unavailable", "Enter the network name manually");
            uint16_t count = 12;
            auto* records = new (std::nothrow) wifi_ap_record_t[count];
            if (!records || esp_wifi_scan_get_ap_records(&count, records) != ESP_OK)
            {
                delete[] records;
                esp_wifi_clear_ap_list();
                return reply(request, "503 Service Unavailable", "Scan failed");
            }
            // NUL-separated SSIDs preserve punctuation without interpreting it as HTML.
            char list[12 * 33] = {};
            size_t used = 0;
            for (unsigned i = 0; i < count; ++i)
            {
                const auto& entry = records[i];
                if (!entry.ssid[0] || entry.authmode == WIFI_AUTH_OPEN) continue;
                const size_t length = strnlen(reinterpret_cast<const char*>(entry.ssid), 32);
                std::memcpy(list + used, entry.ssid, length);
                used += length + 1;
            }
            delete[] records;
            httpd_resp_set_type(request, "application/octet-stream");
            return httpd_resp_send(request, list, used);
        }

        esp_err_t settings_handler(httpd_req_t* request)
        {
            if (!authorised(request)) return reply(request, "403 Forbidden", "Reconnect");
            Status status{};
            if (!read_status(status) || !status.stopped || status.fault)
                return reply(request, "409 Conflict", "Stop motors first");
            // J + one length byte + SSID bytes + password bytes, or a single action byte.
            uint8_t body[2 + 32 + 63]{};
            const size_t size = request->content_len;
            if (size == 0 || size > sizeof(body)) return reply(request, "400 Bad Request", "Bad length");
            size_t received = 0;
            while (received < size)
            {
                const int n = httpd_req_recv(request, reinterpret_cast<char*>(body) + received, size - received);
                if (n <= 0) return ESP_FAIL;
                received += n;
            }
            NetworkChange change{};
            change.action = body[0];
            if (change.action == 'J')
            {
                const size_t len = body[1];
                if (!len || len > 32 || size < len + 10 || size > len + 65 ||
                    std::memchr(body + 2, 0, size - 2))
                    return reply(request, "400 Bad Request", "Check network name and password");
                std::memcpy(change.ssid, body + 2, len);
                std::memcpy(change.passphrase, body + 2 + len, size - 2 - len);
            }
            else if (size != 1 || (change.action != 'F' && change.action != 'R'))
                return reply(request, "400 Bad Request", "Invalid action");

            mbedtls_platform_zeroize(body, sizeof(body));
            bool accepted = false;
            if (!changing.exchange(true))
            {
                accepted = xQueueSend(changes, &change, 0) == pdTRUE;
                if (!accepted) changing.store(false);
            }
            mbedtls_platform_zeroize(&change, sizeof(change));
            if (!accepted) return reply(request, "409 Conflict", "Network busy");
            return reply(request, "202 Accepted", "Check the LCD for the new address");
        }

        void cancel_drive()
        {
            portENTER_CRITICAL(&shared_lock);
            end_motion(true);
            neutral_pending = true;
            portEXIT_CRITICAL(&shared_lock);
        }

        const char* disconnect_reason(unsigned reason)
        {
            switch (reason)
            {
                case WIFI_REASON_BEACON_TIMEOUT: return "Router beacon timeout";
                case WIFI_REASON_NO_AP_FOUND: return "Network not found";
                case WIFI_REASON_AUTH_FAIL: return "Authentication failed";
                case WIFI_REASON_ASSOC_FAIL: return "Association failed";
                case WIFI_REASON_HANDSHAKE_TIMEOUT: return "Wi-Fi handshake timed out";
                case WIFI_REASON_CONNECTION_FAIL: return "Connection failed";
                case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: return "Incompatible Wi-Fi security";
                case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: return "Security below configured minimum";
                case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD: return "Signal below configured minimum";
                default: return "See ESP-IDF Wi-Fi reason code";
            }
        }

        void wifi_event(void*, esp_event_base_t base, int32_t event, void* data)
        {
            if (base == WIFI_EVENT && event == WIFI_EVENT_STA_CONNECTED)
            {
                if (home_enabled.load())
                {
                    xEventGroupSetBits(events, associated);
                    ESP_LOGI(tag, "Home Wi-Fi connected; waiting for an IP address");
                }
                return;
            }
            if (base == IP_EVENT && event == IP_EVENT_STA_GOT_IP)
            {
                if (!home_enabled.load()) return;
                xEventGroupSetBits(events, got_ip);
                ESP_LOGI(tag, "Home Wi-Fi IP address assigned");
                return;
            }
            if (base == WIFI_EVENT && event == WIFI_EVENT_AP_START)
                xEventGroupSetBits(events, ap_started);
            if (base == WIFI_EVENT && event == WIFI_EVENT_AP_STACONNECTED)
            {
                portENTER_CRITICAL(&shared_lock);
                wifi_connected = true;
                portEXIT_CRITICAL(&shared_lock);
            }
            if (base == WIFI_EVENT && event == WIFI_EVENT_AP_STADISCONNECTED)
            {
                portENTER_CRITICAL(&shared_lock);
                wifi_connected = false;
                end_motion(true);
                portEXIT_CRITICAL(&shared_lock);
            }
            if ((base == WIFI_EVENT && event == WIFI_EVENT_STA_DISCONNECTED) ||
                (base == IP_EVENT && event == IP_EVENT_STA_LOST_IP))
            {
                if (!home_enabled.load()) return; // Ignore intentional radio shutdown.
                if (base == WIFI_EVENT) xEventGroupClearBits(events, associated | got_ip);
                else xEventGroupClearBits(events, got_ip);
                const bool was_active = station_active.exchange(false);
                if (was_active)
                {
                    cancel_drive();
                    NetworkChange lost{};
                    lost.action = 'D';
                    xQueueSend(changes, &lost, 0);
                }

                if (base == IP_EVENT)
                    ESP_LOGW(tag, "Home Wi-Fi lost its IP address");
                else if (data)
                {
                    const auto* info = static_cast<const wifi_event_sta_disconnected_t*>(data);
                    const unsigned reason = info->reason;
                    ESP_LOGW(tag, "Home Wi-Fi disconnected: %s (reason=%u)",
                             disconnect_reason(reason), reason);
                    if (info->rssi < 0)
                        ESP_LOGI(tag, "Signal at disconnect: %d dBm", static_cast<int>(info->rssi));
                }
                if (was_active) ESP_LOGW(tag, "Home link lost; switching to Elektor-Robot AP");
            }
        }

        void publish(const NetworkInfo& info)
        {
            portENTER_CRITICAL(&shared_lock);
            network_info = info;
            portEXIT_CRITICAL(&shared_lock);
        }

        esp_err_t open_dashboard();
        void close_dashboard()
        {
            if (server)
            {
                httpd_ssl_stop(server);
                server = nullptr;
            }
            session_token[0] = 0;
            cancel_drive();
        }

        esp_err_t start_network(const Credentials& credentials, bool home)
        {
            home_mode = home;
            wifi_config_t cfg{};
            if (home)
            {
                std::memcpy(cfg.sta.ssid, credentials.ssid, sizeof(cfg.sta.ssid));
                std::memcpy(cfg.sta.password, credentials.passphrase, sizeof(credentials.passphrase));
                cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
                cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
                cfg.sta.failure_retry_cnt = home_retries;
                cfg.sta.pmf_cfg.capable = true;
                cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
            }
            else
            {
                std::memcpy(cfg.ap.ssid, network_name, sizeof(network_name));
                cfg.ap.ssid_len = sizeof(network_name) - 1;
                std::memcpy(cfg.ap.password, credentials.ap_password, sizeof(credentials.ap_password));
                cfg.ap.channel = 6;
                cfg.ap.max_connection = 1;
                cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
            }
            // The idle station interface in AP mode is only for a user-requested scan.
            ESP_RETURN_ON_ERROR(esp_wifi_set_mode(home ? WIFI_MODE_STA : WIFI_MODE_APSTA), tag, "Wi-Fi mode");
            ESP_RETURN_ON_ERROR(esp_wifi_set_config(home ? WIFI_IF_STA : WIFI_IF_AP, &cfg), tag, "Wi-Fi setup");
            home_enabled.store(home);
            xEventGroupClearBits(events, got_ip | ap_started | associated);
            ESP_RETURN_ON_ERROR(esp_wifi_start(), tag, "Radio start");
            if (home)
            {
                // Receive drive commands without waiting for the router’s next wake interval.
                ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), tag, "Disable station modem sleep");
                ESP_LOGI(tag, "Joining home Wi-Fi (up to %u retries per AP, %d s total)",
                         home_retries, home_connect_ms / 1000);
                ESP_RETURN_ON_ERROR(esp_wifi_connect(), tag, "Station connect");
                if (!(xEventGroupWaitBits(events, got_ip, pdTRUE, pdFALSE, pdMS_TO_TICKS(home_connect_ms)) & got_ip))
                {
                    if (xEventGroupGetBits(events) & associated)
                        ESP_LOGW(tag, "Home Wi-Fi timeout: connected but no IP address received");
                    else
                        ESP_LOGW(tag, "Home Wi-Fi timeout: no active connection to the router");
                    return ESP_ERR_TIMEOUT;
                }
                station_active.store(true);
                wifi_ap_record_t link{};
                if (esp_wifi_sta_get_ap_info(&link) != ESP_OK) return ESP_FAIL;
            }
            else if (!(xEventGroupWaitBits(events, ap_started, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000)) & ap_started))
                return ESP_ERR_TIMEOUT;
            esp_netif_ip_info_t ip{};
            ESP_RETURN_ON_ERROR(esp_netif_get_ip_info(home ? station : access_point, &ip), tag, "Read IP");
            if (!ip.ip.addr) return ESP_FAIL;
            std::snprintf(ap_host, sizeof(ap_host), IPSTR, IP2STR(&ip.ip));
            std::snprintf(ap_origin, sizeof(ap_origin), "https://%s", ap_host);
            return open_dashboard();
        }

        void stop_network()
        {
            home_enabled.store(false);
            station_active.store(false);
            close_dashboard();
            esp_wifi_stop();
            portENTER_CRITICAL(&shared_lock);
            wifi_connected = false;
            portEXIT_CRITICAL(&shared_lock);
        }

        esp_err_t run_network()
        {
            ESP_RETURN_ON_ERROR(esp_netif_init(), tag, "Network setup");
            const esp_err_t loop = esp_event_loop_create_default();
            if (loop != ESP_OK && loop != ESP_ERR_INVALID_STATE) return loop;
            access_point = esp_netif_create_default_wifi_ap();
            station = esp_netif_create_default_wifi_sta();
            if (!station || !access_point) return ESP_ERR_NO_MEM;
            wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
            init.nvs_enable = 0;
            ESP_RETURN_ON_ERROR(esp_wifi_init(&init), tag, "Radio setup");
            ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), tag, "Wi-Fi storage");
            ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr), tag, "Wi-Fi events");
            ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr), tag, "IP events");

            NetworkChange change{};
            for (;;)
            {
                Credentials candidate = saved;
                NetworkInfo info{};
                if (change.action == 'J')
                {
                    std::memcpy(candidate.ssid, change.ssid, sizeof(candidate.ssid));
                    std::memcpy(candidate.passphrase, change.passphrase, sizeof(candidate.passphrase));
                }
                else if (change.action == 'F')
                {
                    std::memset(candidate.ssid, 0, sizeof(candidate.ssid));
                    std::memset(candidate.passphrase, 0, sizeof(candidate.passphrase));
                }
                if (change.action == 'R') random_password(candidate.ap_password);

                bool use_home = candidate.ssid[0] && (!change.action || change.action == 'J' ||
                                                     (change.action == 'R' && home_mode));
                info.mode = use_home ? NetworkMode::Connecting : NetworkMode::Starting;
                publish(info);
                if (change.action)
                {
                    // The HTTP handler has returned before httpd_ssl_stop completes.
                    if (change.action != 'D') vTaskDelay(pdMS_TO_TICKS(350));
                    stop_network();
                }
                const esp_err_t join_result = use_home ? start_network(candidate, true) : ESP_OK;
                if (join_result != ESP_OK)
                {
                    ESP_LOGW(tag, "Home network startup failed (%s); starting Elektor-Robot AP",
                             esp_err_to_name(join_result));
                    stop_network();
                    use_home = false;
                    info.join_failed = true;
                }

                // Never replace working credentials with a failed join.
                if ((change.action == 'J' && use_home) || change.action == 'F' || change.action == 'R')
                {
                    if (save_credentials(candidate) == ESP_OK) saved = candidate;
                    else
                    {
                        info.save_failed = true;
                        if (use_home) stop_network();
                        use_home = false;
                    }
                }
                if (!use_home)
                    ESP_RETURN_ON_ERROR(start_network(saved, false), tag, "Fallback access point");
                info.mode = use_home ? NetworkMode::Home : NetworkMode::AccessPoint;
                std::snprintf(info.name, sizeof(info.name), "%s", use_home ? saved.ssid : network_name);
                std::snprintf(info.address, sizeof(info.address), "%s", ap_host);
                if (!use_home) std::memcpy(info.ap_password, saved.ap_password, sizeof(info.ap_password));
                publish(info);
                xEventGroupSetBits(events, dashboard_ready);
                mbedtls_platform_zeroize(&candidate, sizeof(candidate));
                mbedtls_platform_zeroize(&change, sizeof(change));
                changing.store(false);
                do
                {
                    xQueueReceive(changes, &change, portMAX_DELAY);
                } while (change.action == 'D' && !use_home);
            }
        }

        void network_task(void*)
        {
            const esp_err_t result = run_network();
            ESP_LOGE(tag, "Network unavailable (%s)", esp_err_to_name(result));
            NetworkInfo info{};
            info.mode = NetworkMode::Failed;
            publish(info);
            xEventGroupSetBits(events, startup_failed);
            vTaskDelete(nullptr);
        }

        esp_err_t update_handler(httpd_req_t* req)
        {
            Status s{};
            if (!authorised(req) || !home_mode || !station_active.load() || changing.load() ||
                !read_status(s) || !s.stopped || s.running || s.fault) {
                reply(req, "409 Conflict", "Use home Wi-Fi and STOP MOTORS first");
                return ESP_FAIL;
            }
            return robot_ota::handle(req);
        }

        // Only a local USB build provisions the device key. Release binaries have no key.
        struct Identity {
            uint8_t cert[1024], key[512];
            uint32_t cert_size, key_size;
        };
        static Identity identity{};
        esp_err_t load_identity()
        {
            nvs_handle_t n;
            esp_err_t err = nvs_open_from_partition("identity", "https", NVS_READWRITE, &n);
            if (err != ESP_OK) return err;
            size_t len = sizeof identity;
            err = nvs_get_blob(n, "pair", &identity, &len);
#ifndef ROBOT_RELEASE
            if (err == ESP_ERR_NVS_NOT_FOUND) {
                identity.cert_size = cert_end - cert_start;
                identity.key_size = key_end - key_start;
                if (identity.cert_size <= sizeof identity.cert && identity.key_size <= sizeof identity.key) {
                    std::memcpy(identity.cert, cert_start, identity.cert_size);
                    std::memcpy(identity.key, key_start, identity.key_size);
                    err = nvs_set_blob(n, "pair", &identity, sizeof identity);
                    if (err == ESP_OK) err = nvs_commit(n);
                    len = sizeof identity;
                }
            }
#endif
            nvs_close(n);
            if (err != ESP_OK) return err;
            return len == sizeof identity && identity.cert_size && identity.key_size &&
                identity.cert_size <= sizeof identity.cert && identity.key_size <= sizeof identity.key
                ? ESP_OK : ESP_FAIL;
        }

        esp_err_t open_dashboard()
        {
            ESP_RETURN_ON_ERROR(load_identity(), tag, "Dashboard identity");
            httpd_ssl_config_t tls = HTTPD_SSL_CONFIG_DEFAULT();
            auto& config = tls.httpd;
            tls.servercert = identity.cert;
            tls.servercert_len = identity.cert_size;
            tls.prvtkey_pem = identity.key;
            tls.prvtkey_len = identity.key_size;
            tls.port_secure = 443;
            config.task_priority = 1;
            config.core_id = 0;
            config.stack_size = 16384;
            config.max_uri_handlers = 10;
            config.max_open_sockets = 3; // One drive socket plus dashboard HTTPS requests.
            config.lru_purge_enable = true;
            config.recv_wait_timeout = 1;
            config.send_wait_timeout = 1;
            const esp_err_t result = httpd_ssl_start(&server, &tls);
            if (result != ESP_OK) { server = nullptr; return result; }
            const httpd_uri_t routes[] = {
                {.uri = "/", .method = HTTP_GET, .handler = page_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/session", .method = HTTP_GET, .handler = session_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/firmware", .method = HTTP_POST, .handler = update_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/poll", .method = HTTP_POST, .handler = poll_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/networks", .method = HTTP_POST, .handler = scan_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/settings", .method = HTTP_POST, .handler = settings_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/drive", .method = HTTP_GET, .handler = drive_handler, .user_ctx = nullptr, .is_websocket = true,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr},
                {.uri = "/command", .method = HTTP_POST, .handler = command_handler, .user_ctx = nullptr, .is_websocket = false,
                 .handle_ws_control_frames = false, .supported_subprotocol = nullptr}
            };
            for (const httpd_uri_t& route : routes)
            {
                esp_err_t result = httpd_register_uri_handler(server, &route);
                if (result != ESP_OK)
                {
                    close_dashboard();
                    return result;
                }
            }
            ESP_LOGI(tag, "Dashboard: %s", ap_origin);
            return ESP_OK;
        }

    }

    NetworkInfo network_status()
    {
        portENTER_CRITICAL(&shared_lock);
        const NetworkInfo copy = network_info;
        portEXIT_CRITICAL(&shared_lock);
        return copy;
    }

    esp_err_t start_network_manager()
    {
        if (changes) return ESP_ERR_INVALID_STATE;
        ESP_RETURN_ON_ERROR(load_credentials(saved), tag, "Open Wi-Fi storage");
        events = xEventGroupCreate();
        if (!events) return ESP_ERR_NO_MEM;
        changes = xQueueCreate(1, sizeof(NetworkChange));
        if (!changes || xTaskCreatePinnedToCore(network_task, "wifi_manager", 8192, nullptr,
                                                2, nullptr, 0) != pdPASS)
        {
            if (changes) vQueueDelete(changes);
            changes = nullptr;
            vEventGroupDelete(events);
            return ESP_ERR_NO_MEM;
        }
        // Only startup waits here. A later link loss never blocks the balance loop.
        const auto bits = xEventGroupWaitBits(events, dashboard_ready | startup_failed,
                                              pdFALSE, pdFALSE, pdMS_TO_TICKS(network_startup_ms));
        if (bits & startup_failed) return ESP_FAIL;
        return (bits & dashboard_ready) ? ESP_OK : ESP_ERR_TIMEOUT;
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
