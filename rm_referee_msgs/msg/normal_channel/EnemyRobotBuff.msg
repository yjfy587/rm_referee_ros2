# Radar2027 custom 0x0301 payload; enemy is relative to receiver_id.
# header.stamp is local reception time, NOT radar measurement time.
std_msgs/Header header
uint16 data_cmd_id
uint16 sender_id
uint16 receiver_id
uint8 seq
# 0x0205: 36 bytes; also emitted from 0x0206.
# This legacy custom payload has NO robot status or armor fortification region.
RadarRobotBuffInfo heavyengineer
RadarRobotBuffInfo reserved
RadarRobotBuffInfo infantry3
RadarRobotBuffInfo infantry4
RadarRobotBuffInfo sentry
uint8 POSTURE_ATTACK=1
uint8 POSTURE_DEFENSE=2
uint8 POSTURE_MOBILE=3
uint8 sentry_posture
