# Radar2027 custom 0x0301 payload; enemy is relative to receiver_id.
# header.stamp is local reception time, NOT radar measurement time.
std_msgs/Header header
uint16 data_cmd_id
uint16 sender_id
uint16 receiver_id
uint8 seq
# 0x0201: 48 bytes, twelve little-endian float32 values.
# Values retain radar wire units and coordinates (not yet specified by Radar2027).
# header.frame_id stays empty: do not treat these as navigation map coordinates.
# Reserved slots and zero coordinates do NOT establish target validity.
float32 heavyengineer_1_x
float32 heavyengineer_1_y
float32 reserved_1_x
float32 reserved_1_y
float32 standard_3_x
float32 standard_3_y
float32 standard_4_x
float32 standard_4_y
float32 reserved_2_x
float32 reserved_2_y
float32 sentry_7_x
float32 sentry_7_y
