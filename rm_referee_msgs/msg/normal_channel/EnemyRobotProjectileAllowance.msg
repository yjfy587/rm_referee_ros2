# Radar2027 custom 0x0301 payload; enemy is relative to receiver_id.
# header.stamp is local reception time, NOT radar measurement time.
std_msgs/Header header
uint16 data_cmd_id
uint16 sender_id
uint16 receiver_id
uint8 seq
# 0x0203: 10 bytes; also emitted from 0x0206.
uint16 heavyengineer_1_projectile_allowance
uint16 standard_3_projectile_allowance
uint16 standard_4_projectile_allowance
uint16 reserved
uint16 sentry_7_projectile_allowance
