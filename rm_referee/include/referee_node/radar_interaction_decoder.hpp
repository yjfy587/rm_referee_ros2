#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include <rm_referee_msgs/msg/enemy_gold_coin_rfid.hpp>
#include <rm_referee_msgs/msg/enemy_robot_buff.hpp>
#include <rm_referee_msgs/msg/enemy_robot_hp.hpp>
#include <rm_referee_msgs/msg/enemy_robot_position.hpp>
#include <rm_referee_msgs/msg/enemy_robot_projectile_allowance.hpp>
#include <rm_referee_msgs/msg/robot_interaction.hpp>

namespace referee_node::radar {
// Radar2027/include/radar/app/subReferee/protocol_user.hpp custom payloads.
// These are NOT the official 0x0A01..0x0A05 wire layouts.
constexpr uint16_t kEnemyRobotPosition = 0x0201;
constexpr uint16_t kEnemyRobotHP = 0x0202;
constexpr uint16_t kEnemyRobotProjectileAllowance = 0x0203;
constexpr uint16_t kEnemyGoldCoinRFID = 0x0204;
constexpr uint16_t kEnemyRobotBuff = 0x0205;
constexpr uint16_t kAllRadarInfo = 0x0206;
constexpr size_t kPositionSize = 48;
constexpr size_t kHPSize = 12;
constexpr size_t kProjectileSize = 10;
constexpr size_t kGoldRFIDSize = 8;
constexpr size_t kBuffSize = 36;
constexpr size_t kAllSize = kHPSize + kProjectileSize + kGoldRFIDSize + kBuffSize;

struct Decoded {
  std::optional<rm_referee_msgs::msg::EnemyRobotPosition> position;
  std::optional<rm_referee_msgs::msg::EnemyRobotHP> hp;
  std::optional<rm_referee_msgs::msg::EnemyRobotProjectileAllowance> projectile;
  std::optional<rm_referee_msgs::msg::EnemyGoldCoinRFID> gold_rfid;
  std::optional<rm_referee_msgs::msg::EnemyRobotBuff> buff;
};

// Reject unknown IDs, wrong source/destination, wrong lengths and nonfinite
// active robot coordinates. No partial results from malformed aggregate packets.
std::optional<Decoded> Decode(const rm_referee_msgs::msg::RobotInteraction& frame,
                              uint16_t local_robot_id);
}  // namespace referee_node::radar
