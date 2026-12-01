# Radar2027 custom 0x0301 payload; enemy is relative to receiver_id.
# header.stamp is local reception time, NOT radar measurement time.
std_msgs/Header header
uint16 data_cmd_id
uint16 sender_id
uint16 receiver_id
uint8 seq
# 0x0204: 8 bytes; also emitted from 0x0206.
uint16 enemy_gold_remaining
uint16 enemy_gold_total
uint32 rfid_status_raw
# Bit meanings follow Radar2027's custom struct, NOT official 2027 EventData.
# The enemy/friendly perspective is that of our radar/sentry team.
# Two-bit status: 0 unoccupied, 1 enemy, 2 friendly; fortress also 3 both.
bool supply_zone_occupied
uint8 central_highland_status
bool trapezoidal_highland_occupied
uint8 fortress_buff_status
uint8 outpost_buff_status
bool base_buff_occupied
bool enemy_front_tunnel_detected
bool enemy_rear_tunnel_detected
bool friendly_front_tunnel_detected
bool friendly_rear_tunnel_detected
bool highland_upper_detected
bool fly_slope_rear_detected
bool road_upper_detected
