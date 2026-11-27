// SPDX-License-Identifier: Apache-2.0
#include "referee_to.hpp"

ZBUS_CHAN_DEFINE(pub_referee_game_status, topic::referee_to::GameMessage,
                 nullptr, nullptr, ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT({}));

ZBUS_CHAN_DEFINE(pub_referee_robot_status, topic::referee_to::RobotMessage,
                 nullptr, nullptr, ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT({}));

ZBUS_CHAN_DEFINE(pub_referee_shoot_data, topic::referee_to::ShootMessage,
                 nullptr, nullptr, ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT({}));

ZBUS_CHAN_DEFINE(pub_referee_projectile_allowance, topic::referee_to::ProjectileAllowanceMessage,
                 nullptr, nullptr, ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT({}));
