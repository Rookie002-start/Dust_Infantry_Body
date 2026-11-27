// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>

namespace referee {

struct GameStatus {
    std::uint8_t game_type;
    std::uint8_t game_progress;
    std::uint16_t stage_remaining_s;
    std::uint64_t unix_timestamp;
};

struct RobotStatus {
    std::uint8_t robot_id;
    std::uint8_t robot_level;
    std::uint16_t current_hp;
    std::uint16_t maximum_hp;
    std::uint16_t shooter_barrel_cooling_value;
    std::uint16_t shooter_barrel_heat_limit;
    std::uint16_t chassis_power_limit_w;
    float bullet_speed_limit_mps;
    bool gimbal_power_enabled;
    bool chassis_power_enabled;
    bool shooter_power_enabled;
};

struct ShootData {
    std::uint8_t bullet_type;
    std::uint8_t shooter_number;
    std::uint8_t launching_frequency_hz;
    float initial_speed_mps;
};

struct ProjectileAllowance {
    std::uint16_t projectile_allowance_17mm;
    std::uint16_t projectile_allowance_42mm;
    std::uint16_t remaining_gold_coin;
    std::uint16_t projectile_allowance_fortress;
};

struct Callbacks {
    void (*game_status)(void *context, const GameStatus &status) = nullptr;
    void (*robot_status)(void *context, const RobotStatus &status) = nullptr;
    void *context = nullptr;
    void (*shoot_data)(void *context, const ShootData &data) = nullptr;
    void (*projectile_allowance)(void *context, const ProjectileAllowance &data) = nullptr;
};

// One parser per stream. Feed and Reset must be serialized.
// Callbacks run inside Feed. Copy any data needed afterward and do not reenter the parser.
class Parser {
public:
    explicit Parser(Callbacks callbacks = {});

    void Feed(const std::uint8_t *bytes, std::size_t size);
    void Reset();

private:
    // Largest frame on the regular link (0x0301, including framing).
    static constexpr std::size_t kMaxFrameSize = 127;

    void Drain();
    void Decode(std::uint16_t command, const std::uint8_t *data, std::size_t size) const;

    Callbacks callbacks_;
    std::uint8_t frame_[kMaxFrameSize]{};
    std::size_t used_ = 0;
};

} // namespace referee
