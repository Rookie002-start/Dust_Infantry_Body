// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "referee_protocol.hpp"
#include <zephyr/zbus/zbus.h>

namespace topic::referee_to {

struct GameMessage {
    ::referee::GameStatus status{};
    std::int64_t timestamp_ms = 0;
    bool valid = false;
};

struct RobotMessage {
    ::referee::RobotStatus status{};
    std::int64_t timestamp_ms = 0;
    bool valid = false;
};

struct ShootMessage {
    ::referee::ShootData data{};
    std::int64_t timestamp_ms = 0;
    bool valid = false;
    std::uint8_t shot_seq = 0;
};

struct ProjectileAllowanceMessage {
    ::referee::ProjectileAllowance data{};
    std::int64_t timestamp_ms = 0;
    bool valid = false;
};

} // namespace topic::referee_to

ZBUS_CHAN_DECLARE(pub_referee_game_status, pub_referee_robot_status,
                  pub_referee_shoot_data, pub_referee_projectile_allowance);
