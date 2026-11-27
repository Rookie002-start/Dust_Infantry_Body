// SPDX-License-Identifier: Apache-2.0
#include "referee_protocol.hpp"

#include <cstring>
#include <limits>

namespace referee {
namespace {

constexpr std::uint8_t kSof = 0xA5;
constexpr std::size_t kHeaderSize = 5;
constexpr std::size_t kCommandSize = 2;
constexpr std::size_t kTailSize = 2;
constexpr std::size_t kOverhead = kHeaderSize + kCommandSize + kTailSize;
constexpr std::uint16_t kGameStatus = 0x0001;
constexpr std::uint16_t kRobotStatus = 0x0201;
constexpr std::size_t kGameStatusSize = 11;
constexpr std::size_t kRobotStatusSize = 17;
constexpr std::size_t kLegacyRobotStatusSize = 13;
constexpr std::uint16_t kShootData = 0x0207;
constexpr std::size_t kShootDataSize = 7;
constexpr std::uint16_t kProjectileAllowance = 0x0208;
constexpr std::size_t kProjectileAllowanceSize = 8;

template <typename UInt>
UInt ReadLe(const std::uint8_t *bytes)
{
    UInt value = 0;
    for (std::size_t i = 0; i < sizeof(UInt); ++i) {
        value |= static_cast<UInt>(bytes[i]) << (8 * i);
    }
    return value;
}

template <typename UInt>
UInt Crc(const std::uint8_t *bytes, std::size_t size, UInt crc, UInt polynomial)
{
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            const UInt feedback = (crc & 1U) ? polynomial : 0;
            crc = static_cast<UInt>((crc >> 1U) ^ feedback);
        }
    }
    return crc;
}

float ReadFloat(const std::uint8_t *bytes)
{
    static_assert(sizeof(float) == sizeof(std::uint32_t) && std::numeric_limits<float>::is_iec559,
                  "Referee protocol requires IEEE 754 binary32");
    const auto bits = ReadLe<std::uint32_t>(bytes);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

} // namespace

Parser::Parser(Callbacks callbacks) : callbacks_(callbacks) {}

void Parser::Feed(const std::uint8_t *bytes, std::size_t size)
{
    for (std::size_t i = 0; i < size; ++i) {
        if (used_ == 0 && bytes[i] != kSof) {
            continue;
        }
        frame_[used_++] = bytes[i];
        Drain();
    }
}

void Parser::Reset()
{
    used_ = 0;
}

void Parser::Drain()
{
    std::size_t offset = 0;
    while (offset < used_) {
        const auto *candidate = frame_ + offset;
        const auto available = used_ - offset;
        if (candidate[0] != kSof) {
            ++offset;
            continue;
        }
        if (available < kHeaderSize) {
            break;
        }

        const auto payload_size = ReadLe<std::uint16_t>(candidate + 1);
        const auto frame_size = kOverhead + payload_size;
        const auto header_crc = Crc<std::uint8_t>(candidate, kHeaderSize - 1, 0xFF, 0x8C);
        if (frame_size > kMaxFrameSize || header_crc != candidate[kHeaderSize - 1]) {
            ++offset;
            continue;
        }
        if (available < frame_size) {
            break;
        }

        const auto crc_offset = frame_size - kTailSize;
        const auto frame_crc = Crc<std::uint16_t>(candidate, crc_offset, 0xFFFF, 0x8408);
        if (frame_crc != ReadLe<std::uint16_t>(candidate + crc_offset)) {
            ++offset;
            continue;
        }
        const auto command = ReadLe<std::uint16_t>(candidate + kHeaderSize);
        Decode(command, candidate + kHeaderSize + kCommandSize, payload_size);
        offset += frame_size;
    }

    // Preserve a partial candidate while dropping consumed frames and discarded bytes.
    if (offset != 0) {
        used_ -= offset;
        std::memmove(frame_, frame_ + offset, used_);
    }
}

void Parser::Decode(std::uint16_t command, const std::uint8_t *data, std::size_t size) const
{
    if (command == kGameStatus && size == kGameStatusSize && callbacks_.game_status) {
        const GameStatus status{
            static_cast<std::uint8_t>(data[0] & 0x0FU),
            static_cast<std::uint8_t>(data[0] >> 4U),
            ReadLe<std::uint16_t>(data + 1),
            ReadLe<std::uint64_t>(data + 3),
        };
        callbacks_.game_status(callbacks_.context, status);
    }
    if (command == kRobotStatus && callbacks_.robot_status &&
        (size == kRobotStatusSize || size == kLegacyRobotStatusSize)) {
        const bool has_speed_limit = size == kRobotStatusSize;
        const auto power_flags = data[size - 1];
        const RobotStatus status{
            data[0],
            data[1],
            ReadLe<std::uint16_t>(data + 2),
            ReadLe<std::uint16_t>(data + 4),
            ReadLe<std::uint16_t>(data + 6),
            ReadLe<std::uint16_t>(data + 8),
            ReadLe<std::uint16_t>(data + 10),
            has_speed_limit ? ReadFloat(data + 12) : 0.0f,
            (power_flags & 0x01U) != 0,
            (power_flags & 0x02U) != 0,
            (power_flags & 0x04U) != 0,
        };
        callbacks_.robot_status(callbacks_.context, status);
    }
    if (command == kShootData && size == kShootDataSize && callbacks_.shoot_data) {
        const ShootData message{data[0], data[1], data[2], ReadFloat(data + 3)};
        callbacks_.shoot_data(callbacks_.context, message);
    }
    if (command == kProjectileAllowance && size == kProjectileAllowanceSize &&
        callbacks_.projectile_allowance) {
        const ProjectileAllowance message{
            ReadLe<std::uint16_t>(data),
            ReadLe<std::uint16_t>(data + 2),
            ReadLe<std::uint16_t>(data + 4),
            ReadLe<std::uint16_t>(data + 6),
        };
        callbacks_.projectile_allowance(callbacks_.context, message);
    }
}

} // namespace referee
