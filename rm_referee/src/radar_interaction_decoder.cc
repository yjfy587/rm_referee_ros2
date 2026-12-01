#include "referee_node/radar_interaction_decoder.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace referee_node::radar {
namespace {
// Read explicit little-endian bytes; never cast wire data to packed C++ objects.
uint16_t U16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
uint32_t U32(const uint8_t* p) {
  return uint32_t{p[0]} | (uint32_t{p[1]} << 8) | (uint32_t{p[2]} << 16) | (uint32_t{p[3]} << 24);
}
float F32(const uint8_t* p) {
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  const uint32_t bits = U32(p);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}
template <typename T>
T Message(const rm_referee_msgs::msg::RobotInteraction& frame) {
  T msg;
  msg.header.stamp = frame.header.stamp;
  msg.data_cmd_id = frame.data_cmd_id;
  msg.sender_id = frame.sender_id;
  msg.receiver_id = frame.receiver_id;
  msg.seq = frame.seq;
  return msg;
}
rm_referee_msgs::msg::EnemyRobotHP HP(
    const rm_referee_msgs::msg::RobotInteraction& frame, const uint8_t* p) {
  auto msg = Message<rm_referee_msgs::msg::EnemyRobotHP>(frame);
  msg.heavyengineer_1_hp = U16(p);
  msg.reserved_1 = U16(p + 2);
  msg.standard_3_hp = U16(p + 4);
  msg.standard_4_hp = U16(p + 6);
  msg.reserved_2 = U16(p + 8);
  msg.sentry_7_hp = U16(p + 10);
  return msg;
}
rm_referee_msgs::msg::EnemyRobotProjectileAllowance Projectile(
    const rm_referee_msgs::msg::RobotInteraction& frame, const uint8_t* p) {
  auto msg = Message<rm_referee_msgs::msg::EnemyRobotProjectileAllowance>(frame);
  msg.heavyengineer_1_projectile_allowance = U16(p);
  msg.standard_3_projectile_allowance = U16(p + 2);
  msg.standard_4_projectile_allowance = U16(p + 4);
  msg.reserved = U16(p + 6);
  msg.sentry_7_projectile_allowance = U16(p + 8);
  return msg;
}
rm_referee_msgs::msg::EnemyGoldCoinRFID GoldRFID(
    const rm_referee_msgs::msg::RobotInteraction& frame, const uint8_t* p) {
  auto msg = Message<rm_referee_msgs::msg::EnemyGoldCoinRFID>(frame);
  msg.enemy_gold_remaining = U16(p);
  msg.enemy_gold_total = U16(p + 2);
  const auto bits = U32(p + 4);
  msg.rfid_status_raw = bits;
  msg.supply_zone_occupied = bits & 1;
  msg.central_highland_status = (bits >> 1) & 3;
  msg.trapezoidal_highland_occupied = (bits >> 3) & 1;
  msg.fortress_buff_status = (bits >> 4) & 3;
  msg.outpost_buff_status = (bits >> 6) & 3;
  msg.base_buff_occupied = (bits >> 8) & 1;
  msg.enemy_front_tunnel_detected = (bits >> 9) & 1;
  msg.enemy_rear_tunnel_detected = (bits >> 10) & 1;
  msg.friendly_front_tunnel_detected = (bits >> 11) & 1;
  msg.friendly_rear_tunnel_detected = (bits >> 12) & 1;
  msg.highland_upper_detected = (bits >> 13) & 1;
  msg.fly_slope_rear_detected = (bits >> 14) & 1;
  msg.road_upper_detected = (bits >> 15) & 1;
  return msg;
}
rm_referee_msgs::msg::RadarRobotBuffInfo BuffEntry(const uint8_t* p) {
  rm_referee_msgs::msg::RadarRobotBuffInfo msg;
  msg.hp_recovery = p[0];
  msg.heat_cooling = U16(p + 1);
  msg.defense = p[3];
  msg.negative_defense = p[4];
  msg.attack = U16(p + 5);
  return msg;
}
rm_referee_msgs::msg::EnemyRobotBuff Buff(
    const rm_referee_msgs::msg::RobotInteraction& frame, const uint8_t* p) {
  auto msg = Message<rm_referee_msgs::msg::EnemyRobotBuff>(frame);
  msg.heavyengineer = BuffEntry(p);
  msg.reserved = BuffEntry(p + 7);
  msg.infantry3 = BuffEntry(p + 14);
  msg.infantry4 = BuffEntry(p + 21);
  msg.sentry = BuffEntry(p + 28);
  msg.sentry_posture = p[35];
  return msg;
}
}  // namespace

std::optional<Decoded> Decode(const rm_referee_msgs::msg::RobotInteraction& frame,
                              uint16_t local_robot_id) {
  // Only our radar may provide typed enemy information to our sentry.
  if ((local_robot_id != 7 && local_robot_id != 107) || frame.receiver_id != local_robot_id ||
      frame.sender_id != local_robot_id + 2) return std::nullopt;
  size_t expected_size;
  switch (frame.data_cmd_id) {
    case kEnemyRobotPosition: expected_size = kPositionSize; break;
    case kEnemyRobotHP: expected_size = kHPSize; break;
    case kEnemyRobotProjectileAllowance: expected_size = kProjectileSize; break;
    case kEnemyGoldCoinRFID: expected_size = kGoldRFIDSize; break;
    case kEnemyRobotBuff: expected_size = kBuffSize; break;
    case kAllRadarInfo: expected_size = kAllSize; break;
    default: return std::nullopt;
  }
  if (frame.payload.size() != expected_size) return std::nullopt;
  const auto* p = frame.payload.data();
  Decoded result;
  switch (frame.data_cmd_id) {
    case kEnemyRobotPosition: {
      auto msg = Message<rm_referee_msgs::msg::EnemyRobotPosition>(frame);
      msg.heavyengineer_1_x = F32(p);
      msg.heavyengineer_1_y = F32(p + 4);
      msg.reserved_1_x = F32(p + 8);
      msg.reserved_1_y = F32(p + 12);
      msg.standard_3_x = F32(p + 16);
      msg.standard_3_y = F32(p + 20);
      msg.standard_4_x = F32(p + 24);
      msg.standard_4_y = F32(p + 28);
      msg.reserved_2_x = F32(p + 32);
      msg.reserved_2_y = F32(p + 36);
      msg.sentry_7_x = F32(p + 40);
      msg.sentry_7_y = F32(p + 44);
      for (float value : {msg.heavyengineer_1_x, msg.heavyengineer_1_y, msg.standard_3_x,
                         msg.standard_3_y, msg.standard_4_x, msg.standard_4_y,
                         msg.sentry_7_x, msg.sentry_7_y}) {
        if (!std::isfinite(value)) return std::nullopt;
      }
      result.position = msg;
      break;
    }
    case kEnemyRobotHP: result.hp = HP(frame, p); break;
    case kEnemyRobotProjectileAllowance: result.projectile = Projectile(frame, p); break;
    case kEnemyGoldCoinRFID: result.gold_rfid = GoldRFID(frame, p); break;
    case kEnemyRobotBuff: result.buff = Buff(frame, p); break;
    case kAllRadarInfo:
      // 66 bytes = HP(12) + allowance(10) + gold/RFID(8) + buff(36).
      // Radar's mapSize expression includes unrelated trailing structs; do not use it.
      result.hp = HP(frame, p);
      result.projectile = Projectile(frame, p + kHPSize);
      result.gold_rfid = GoldRFID(frame, p + kHPSize + kProjectileSize);
      result.buff = Buff(frame, p + kHPSize + kProjectileSize + kGoldRFIDSize);
      break;
  }
  return result;
}
}  // namespace referee_node::radar
