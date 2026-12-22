#include "robot_telemetry.hpp"
#include "robot_remote.hpp"
#include "robot_encoders.hpp"
#include "robot_wheel_speed.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <fcntl.h>
#include <unistd.h>

namespace robot_telemetry
{
    namespace
    {
        constexpr bool enabled = true;
        constexpr char destination[] = "192.168.1.147";
        constexpr unsigned port = 9870;
        constexpr char tag[] = "telemetry";

        struct Sample
        {
            double pitch, target;
            int left_pwm, right_pwm;
            robot_control::DriveDirection direction;
            robot_control::PidTerms pid;
        };
        QueueHandle_t latest = nullptr;
        std::atomic<int> millivolts{0};

        int command(robot_control::DriveDirection direction)
        {
            using robot_control::DriveDirection;
            switch (direction)
            {
                case DriveDirection::Forward: return 1;
                case DriveDirection::Reverse: return -1;
                case DriveDirection::Left: return -2;
                case DriveDirection::Right: return 2;
                default: return 0;
            }
        }

        void stream(void* context)
        {
            const auto queue = static_cast<QueueHandle_t>(context);
            sockaddr_in dest{};
            dest.sin_family = AF_INET;
            dest.sin_port = htons(port);
            if (inet_pton(AF_INET, destination, &dest.sin_addr) != 1)
            {
                ESP_LOGE(tag, "Invalid destination");
                vTaskDelete(nullptr);
                return;
            }

            const double upright = robot_control::drive_target(robot_control::DriveDirection::Neutral, 180.0);
            int fd = -1;
            int64_t previous_us = 0;
            int64_t retry_us = 0;
            robot_control::WheelSpeedEstimator speed{};
            for (;;)
            {
                vTaskDelay(pdMS_TO_TICKS(20));
                Sample s{};
                const bool home = robot_remote::network_status().mode == robot_remote::NetworkMode::Home;
                if (xQueueReceive(queue, &s, 0) != pdTRUE || !home)
                {
                    previous_us = 0;
                    if (fd >= 0 && !home)
                    {
                        close(fd);
                        fd = -1;
                    }
                    continue;
                }
                if (!std::isfinite(s.pitch) || !std::isfinite(s.target)) continue;
                if (fd < 0)
                {
                    if (esp_timer_get_time() < retry_us) continue;
                    fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
                    if (fd < 0 || fcntl(fd, F_SETFL, O_NONBLOCK) < 0)
                    {
                        if (fd >= 0) close(fd);
                        fd = -1;
                        retry_us = esp_timer_get_time() + 5000000;
                        ESP_LOGW(tag, "UDP socket unavailable, retrying in 5 s");
                        continue;
                    }
                    ESP_LOGI(tag, "PlotJuggler UDP destination %s:%u", destination, port);
                }

                // Read cumulative counts independently of the controller's neutral feedback.
                robot_hardware::EncoderCounts counts{};
                const int64_t now = esp_timer_get_time();
                const int64_t elapsed = now - previous_us;
                const bool first = !previous_us || elapsed <= 0 || elapsed > 150000;
                if (first) speed = {};
                if (robot_hardware::read_encoder_counts(counts) != ESP_OK ||
                    !speed.update(counts.motor_a, counts.motor_b, first ? 0.02f : elapsed * 1e-6f))
                {
                    previous_us = 0;
                    continue;
                }
                previous_us = now;
                if (first) continue;
                const auto& rpm = speed.speeds();
                if (!std::isfinite(s.pid.p) || !std::isfinite(s.pid.i) ||
                    !std::isfinite(s.pid.d) || !std::isfinite(s.pid.output)) continue;
                char json[384];
                const int n = std::snprintf(json, sizeof(json),
                    "{\"tilt\":%.3f,\"target\":%.3f,\"pwm_left\":%d,\"pwm_right\":%d,"
                    "\"rpm_left\":%.2f,\"rpm_right\":%.2f,\"voltage\":%.3f,\"command\":%d,"
                    "\"pid_p\":%.3f,\"pid_i\":%.3f,\"pid_d\":%.3f,\"pid_output\":%.3f}",
                    s.pitch - upright, s.target - upright, s.left_pwm, s.right_pwm,
                    rpm.left_rpm, rpm.right_rpm, millivolts.load() / 1000.0, command(s.direction),
                    s.pid.p, s.pid.i, s.pid.d, s.pid.output);
                if (n > 0 && static_cast<size_t>(n) < sizeof(json))
                    sendto(fd, json, n, 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
            }
        }
    }

    void start()
    {
        if (!enabled || latest) return;
        auto queue = xQueueCreate(1, sizeof(Sample));
        if (!queue || xTaskCreatePinnedToCore(stream, "plot_udp", 4096, queue,
                                             tskIDLE_PRIORITY + 1, nullptr, 0) != pdPASS)
        {
            if (queue) vQueueDelete(queue);
            ESP_LOGW(tag, "Telemetry unavailable");
            return;
        }
        latest = queue;
    }

    void voltage(float volts)
    {
        millivolts.store(std::isfinite(volts) && volts > 0 && volts < 100 ?
                         static_cast<int>(volts * 1000 + 0.5f) : 0);
    }

    void sample(double pitch, double target, int left_pwm, int right_pwm,
                robot_control::DriveDirection direction, const robot_control::PidTerms& pid)
    {
        if (!latest) return;
        const Sample value{pitch, target, left_pwm, right_pwm, direction, pid};
        xQueueOverwrite(latest, &value);
    }
}
