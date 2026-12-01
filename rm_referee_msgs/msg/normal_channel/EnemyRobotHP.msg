# Radar2027 custom 0x0301 payload; enemy is relative to receiver_id.
# header.stamp is local reception time, NOT radar measurement time.
std_msgs/Header header
uint16 data_cmd_id
uint16 sender_id
uint16 receiver_id
uint8 seq
# 0x0202: 12 bytes; also emitted from 0x0206.
uint16 heavyengineer_1_hp
uint16 reserved_1
uint16 standard_3_hp
uint16 standard_4_hp
uint16 reserved_2
uint16 sentry_7_hp
