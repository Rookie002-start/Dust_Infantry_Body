// SPDX-License-Identifier: Apache-2.0
#include "Init_entry.hpp"
#include "referee_to.hpp"
#include "thread.hpp"

#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(trd_referee, LOG_LEVEL_INF);

namespace {

const device *const uart = DEVICE_DT_GET(DT_ALIAS(referee_uart));
RING_BUF_DECLARE(rx_buffer, 512);
K_SEM_DEFINE(rx_ready, 0, 1);

k_spinlock rx_lock{};
bool stream_discontinuous = false;
Thread<1536> rx_thread{};

#if defined(CONFIG_DEBUG_RTT)
struct UartStats {
    uint32_t bytes = 0;
    uint32_t framing = 0;
    uint32_t noise = 0;
    uint32_t overrun = 0;
    uint32_t overflow = 0;
};
UartStats uart_stats{};  // 由 rx_lock 保护
uint32_t robot_frames = 0;
uint8_t last_robot_id = 0;

void ReportRx()
{
    const auto key = k_spin_lock(&rx_lock);
    const auto stats = uart_stats;
    uart_stats = {};
    k_spin_unlock(&rx_lock, key);

    LOG_INF("referee RX: bytes=%u framing=%u noise=%u overrun=%u overflow=%u "
            "frames_0201=%u robot_id=%u",
            stats.bytes, stats.framing, stats.noise, stats.overrun, stats.overflow,
            robot_frames, static_cast<unsigned>(last_robot_id));
    robot_frames = 0;
}
#endif

void OnUartRx(const device *dev, void *)
{
    if (!uart_irq_update(dev)) {
        return;
    }

    const int errors = uart_err_check(dev);
    const bool uart_error = errors != 0;
    if (uart_error) {
        const auto key = k_spin_lock(&rx_lock);
#if defined(CONFIG_DEBUG_RTT)
        if (errors > 0) {
            uart_stats.framing += (errors & UART_ERROR_FRAMING) != 0;
            uart_stats.noise += (errors & UART_ERROR_NOISE) != 0;
            uart_stats.overrun += (errors & UART_ERROR_OVERRUN) != 0;
        }
#endif
        ring_buf_reset(&rx_buffer);
        stream_discontinuous = true;
        k_spin_unlock(&rx_lock, key);
    }

    std::uint8_t bytes[32];
    bool notify = uart_error;
    if (uart_irq_rx_ready(dev)) {
        int count;
        do {
            count = uart_fifo_read(dev, bytes, sizeof(bytes));
            if (count > 0) {
                const auto key = k_spin_lock(&rx_lock);
                const auto size = static_cast<std::uint32_t>(count);
#if defined(CONFIG_DEBUG_RTT)
                uart_stats.bytes += size;
#endif
                if (!uart_error) {
                    if (ring_buf_space_get(&rx_buffer) < size) {
                        ring_buf_reset(&rx_buffer);
                        stream_discontinuous = true;
#if defined(CONFIG_DEBUG_RTT)
                        ++uart_stats.overflow;
#endif
                    }
                    ring_buf_put(&rx_buffer, bytes, size);
                    notify = true;
                }
                k_spin_unlock(&rx_lock, key);
            }
        } while (count == static_cast<int>(sizeof(bytes)));
    }
    if (notify) {
        k_sem_give(&rx_ready);
    }
}

void PublishGame(void *, const referee::GameStatus &status)
{
    const topic::referee_to::GameMessage message{status, k_uptime_get(), true};
    if (zbus_chan_pub(&pub_referee_game_status, &message, K_MSEC(5)) != 0) {
        LOG_DBG("Game status publication timed out");
    }
}

void PublishRobot(void *, const referee::RobotStatus &status)
{
#if defined(CONFIG_DEBUG_RTT)
    ++robot_frames;
    last_robot_id = status.robot_id;
#endif
    const topic::referee_to::RobotMessage message{status, k_uptime_get(), true};
    if (zbus_chan_pub(&pub_referee_robot_status, &message, K_MSEC(5)) != 0) {
        LOG_DBG("Robot status publication timed out");
    }
}

void PublishShoot(void *, const referee::ShootData &data)
{
    static std::uint8_t shot_seq = 0;
    ++shot_seq;
    const topic::referee_to::ShootMessage message{data, k_uptime_get(), true, shot_seq};
    if (zbus_chan_pub(&pub_referee_shoot_data, &message, K_MSEC(5)) != 0) {
        LOG_DBG("Shoot data publication timed out");
    }
}

void PublishAllowance(void *, const referee::ProjectileAllowance &data)
{
    const topic::referee_to::ProjectileAllowanceMessage message{data, k_uptime_get(), true};
    if (zbus_chan_pub(&pub_referee_projectile_allowance, &message, K_MSEC(5)) != 0) {
        LOG_DBG("Projectile allowance publication timed out");
    }
}

void Receive(void *, void *, void *)
{
    referee::Parser parser({PublishGame, PublishRobot, nullptr, PublishShoot, PublishAllowance});
    std::uint8_t bytes[64];
    uart_irq_err_enable(uart);
    uart_irq_rx_enable(uart);

#if defined(CONFIG_DEBUG_RTT)
    constexpr int64_t kReportPeriodMs = 1000;
    int64_t next_report_ms = k_uptime_get() + kReportPeriodMs;
#endif
    while (true) {
#if defined(CONFIG_DEBUG_RTT)
        const int64_t now = k_uptime_get();
        if (now >= next_report_ms) {
            ReportRx();
            next_report_ms = now + kReportPeriodMs;
        }
        k_sem_take(&rx_ready, K_TIMEOUT_ABS_MS(next_report_ms));
#else
        k_sem_take(&rx_ready, K_FOREVER);
#endif
        while (true) {
            const auto key = k_spin_lock(&rx_lock);
            const auto count = ring_buf_get(&rx_buffer, bytes, sizeof(bytes));
            const bool reset_parser = stream_discontinuous;
            stream_discontinuous = false;
            k_spin_unlock(&rx_lock, key);

            if (reset_parser) {
                parser.Reset();
            }
            if (count == 0) {
                break;
            }
            parser.Feed(bytes, count);
        }
    }
}

bool StartReferee()
{
    if (!device_is_ready(uart)) {
        LOG_ERR("Referee UART device is not ready");
        return false;
    }

    const int err = uart_irq_callback_user_data_set(uart, OnUartRx, nullptr);
    if (err != 0) {
        LOG_ERR("Cannot set referee UART callback (%d)", err);
        return false;
    }

    rx_thread.Start(Receive, ThreadPrio::Low);
    return true;
}

REGISTER_THREAD(StartReferee, MidThread, Mid, "referee_rx_start");

} // namespace
