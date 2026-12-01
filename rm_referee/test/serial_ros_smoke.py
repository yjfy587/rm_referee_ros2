#!/usr/bin/env python3
"""Linux PTY -> real RefereeNode -> ROS, plus Tx -> PTY. No physical device.
Source the freshly built workspace; use an unused ROS_DOMAIN_ID.
"""
import os
import pty
import select
import signal
import struct
import subprocess
import tempfile
import time
import tty
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from rm_referee_msgs.msg import (
    EventData, GameRobotHP, RobotInteraction, RobotStatus, EnemyRobotPosition,
    EnemyRobotHP, EnemyRobotProjectileAllowance, EnemyGoldCoinRFID, EnemyRobotBuff,
)
from rm_referee_msgs.srv import Tx


def crc(data, initial, polynomial):
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def frame(cmd, payload):
    raw = bytearray(b'\xa5' + struct.pack('<HB', len(payload), 1))
    raw.append(crc(raw, 0xff, 0x8c))
    raw.extend(struct.pack('<H', cmd) + payload)
    raw.extend(struct.pack('<H', crc(raw, 0xffff, 0x8408)))
    return bytes(raw)


def main():
    master, slave = pty.openpty()
    tty.setraw(slave)
    rclpy.init()
    node = rclpy.create_node('referee_serial_smoke')
    topic_types = {
        'event_data': EventData, 'game_robot_hp': GameRobotHP,
        'robot_interaction': RobotInteraction, 'robot_status': RobotStatus,
        'enemy_robot_position': EnemyRobotPosition, 'enemy_robot_hp': EnemyRobotHP,
        'enemy_robot_projectile_allowance': EnemyRobotProjectileAllowance,
        'enemy_gold_coin_rfid': EnemyGoldCoinRFID, 'enemy_robot_buff': EnemyRobotBuff,
    }
    received = {name: [] for name in topic_types}
    subscriptions = [node.create_subscription(cls, '/rm_referee/' + name,
        lambda msg, key=name: received[key].append(msg), qos_profile_sensor_data)
        for name, cls in topic_types.items()]
    executable = Path(get_package_prefix('rm_referee')) / 'lib/rm_referee/referee_node'
    log = tempfile.NamedTemporaryFile(prefix='referee_serial_', suffix='.log', delete=False)
    proc = subprocess.Popen([str(executable), '--ros-args', '-p', 'enable_normal:=true',
        '-p', 'enable_vt:=false', '-p', 'record_raw_data:=false',
        '-p', 'normal_tty_device:=' + os.ttyname(slave)], stdout=log, stderr=log)

    def wait_for(predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if predicate():
                return
            if proc.poll() is not None:
                raise AssertionError('node exited; inspect ' + log.name)
        raise AssertionError('timeout; inspect ' + log.name)

    def deliver(cmd, payload, topic):
        old = len(received[topic])
        os.write(master, frame(cmd, payload))
        wait_for(lambda: len(received[topic]) > old)
        return received[topic][-1]

    radar_topics = [name for name in received if name.startswith('enemy_')]

    def assert_no_radar_packets(packets):
        counts = {name: len(received[name]) for name in radar_topics}
        for packet in packets:
            os.write(master, packet)
            time.sleep(.01)
        deliver(0x0101, bytes(8), 'event_data')
        end = time.monotonic() + .3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        assert counts == {name: len(received[name]) for name in radar_topics}, 'invalid radar data published'

    def radar_frame(cmd, payload, sender=9, receiver=7):
        return frame(0x0301, struct.pack('<HHH', cmd, sender, receiver) + payload)

    position_values = (1.25, -2.5, 90., 91., 3.5, 4.5, 5.5, 6.5, 92., 93., 7.5, 8.5)
    radar_payloads = {
        0x0201: ('enemy_robot_position', struct.pack('<12f', *position_values)),
        0x0202: ('enemy_robot_hp', struct.pack('<6H', 0x1234, 91, 303, 404, 92, 707)),
        0x0203: ('enemy_robot_projectile_allowance', struct.pack('<5H', 10, 30, 40, 93, 70)),
        0x0204: ('enemy_gold_coin_rfid', struct.pack('<HHI', 0x1234, 0x5678, 0xA5A5ABED)),
        0x0205: ('enemy_robot_buff', b''.join(
            struct.pack('<BHBBH', i+1, 0x1200+i, i+10, i+20, 0x3400+i)
            for i in range(5)) + b'\x03'),
    }
    aggregate = b''.join(radar_payloads[cmd][1] for cmd in range(0x0202, 0x0206))
    assert len(aggregate) == 66

    def verify_fields():
        msg = received['enemy_robot_position'][-1]
        assert tuple(getattr(msg, f'{robot}_{axis}') for robot in
                     ('heavyengineer_1', 'reserved_1', 'standard_3', 'standard_4', 'reserved_2', 'sentry_7')
                     for axis in ('x', 'y')) == position_values
        assert msg.header.frame_id == ''
        msg = received['enemy_robot_hp'][-1]
        assert (msg.heavyengineer_1_hp, msg.reserved_1, msg.standard_3_hp,
                msg.standard_4_hp, msg.reserved_2, msg.sentry_7_hp) == (0x1234, 91, 303, 404, 92, 707)
        msg = received['enemy_robot_projectile_allowance'][-1]
        assert (msg.heavyengineer_1_projectile_allowance, msg.standard_3_projectile_allowance,
                msg.standard_4_projectile_allowance, msg.reserved,
                msg.sentry_7_projectile_allowance) == (10, 30, 40, 93, 70)
        msg = received['enemy_gold_coin_rfid'][-1]
        assert (msg.enemy_gold_remaining, msg.enemy_gold_total, msg.rfid_status_raw) == (0x1234, 0x5678, 0xA5A5ABED)
        assert (msg.supply_zone_occupied, msg.central_highland_status,
                msg.trapezoidal_highland_occupied, msg.fortress_buff_status,
                msg.outpost_buff_status, msg.base_buff_occupied) == (True, 2, True, 2, 3, True)
        assert (msg.enemy_front_tunnel_detected, msg.enemy_rear_tunnel_detected,
                msg.friendly_front_tunnel_detected, msg.friendly_rear_tunnel_detected,
                msg.highland_upper_detected, msg.fly_slope_rear_detected,
                msg.road_upper_detected) == (True, False, True, False, True, False, True)
        msg = received['enemy_robot_buff'][-1]
        for i, name in enumerate(('heavyengineer', 'reserved', 'infantry3', 'infantry4', 'sentry')):
            entry = getattr(msg, name)
            assert (entry.hp_recovery, entry.heat_cooling, entry.defense,
                    entry.negative_defense, entry.attack) == (i+1, 0x1200+i, i+10, i+20, 0x3400+i)
        assert msg.sentry_posture == 3

    def check_radar_side(sender, receiver):
        for cmd, (topic, payload) in radar_payloads.items():
            msg = deliver(0x0301, struct.pack('<HHH', cmd, sender, receiver) + payload, topic)
            assert (msg.data_cmd_id, msg.sender_id, msg.receiver_id, msg.seq) == (cmd, sender, receiver, 1)
            assert msg.header.stamp.sec > 0
        verify_fields()
        counts = {name: len(received[name]) for name in radar_topics}
        os.write(master, radar_frame(0x0206, aggregate, sender, receiver))
        wait_for(lambda: all(len(received[name]) == counts[name]+1 for name in radar_topics[1:]))
        assert len(received['enemy_robot_position']) == counts['enemy_robot_position']
        stamps = set()
        for name in radar_topics[1:]:
            msg = received[name][-1]
            assert (msg.data_cmd_id, msg.sender_id, msg.receiver_id, msg.seq) == (0x0206, sender, receiver, 1)
            stamps.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        assert len(stamps) == 1
        verify_fields()

    try:
        wait_for(lambda: all(node.count_publishers('/rm_referee/' + name) for name in received), 10)
        end = time.monotonic() + 1
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        assert_no_radar_packets([radar_frame(0x0202, radar_payloads[0x0202][1])])
        hp = struct.pack('<12H', 1, 0, 3, 4, 0, 7, 600, 10000, 500, 9000, 45, 21)
        before_id = deliver(0x0003, hp, 'game_robot_hp')
        assert before_id.ally_outpost_hp == 65535
        status = bytes([7]) + bytes(16)
        deliver(0x0201, status, 'robot_status')
        message = deliver(0x0003, hp, 'game_robot_hp')
        assert (message.ally_outpost_hp, message.enemy_outpost_hp,
                message.ally_control_degree, message.enemy_control_degree) == (600, 500, 45, 21)
        # Deliberately split one frame into three serial writes.
        old_events = len(received['event_data'])
        raw = frame(0x0101, struct.pack('<II', 0x12345678, 0x9abcdef0))
        os.write(master, raw[:3]); time.sleep(.02)
        os.write(master, raw[3:9]); time.sleep(.02)
        os.write(master, raw[9:])
        wait_for(lambda: len(received['event_data']) > old_events)
        assert received['event_data'][-1].event_data_2 == 0x9abcdef0
        msg = deliver(0x0301, struct.pack('<HHH', 0x0200, 9, 7) + b'\xaa\xbb', 'robot_interaction')
        assert (msg.sender_id, msg.receiver_id, list(msg.payload)) == (9, 7, [170, 187])
        old = len(received['robot_interaction'])
        for sender, receiver, subcmd in [(109,7,0x0200), (9,3,0x0200), (9,7,0x0120)]:
            os.write(master, frame(0x0301, struct.pack('<HHH', subcmd,sender,receiver) + b'\x00'))
        # A following valid event acts as a barrier: all earlier bytes were decoded.
        deliver(0x0101, bytes(8), 'event_data')
        end = time.monotonic() + .3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        assert len(received['robot_interaction']) == old, 'invalid interaction published'
        check_radar_side(9, 7)
        invalid = []
        for cmd, payload in [(cmd, value[1]) for cmd, value in radar_payloads.items()] + [(0x0206, aggregate)]:
            invalid.extend([radar_frame(cmd, payload[:-1]), radar_frame(cmd, payload + b'\x00')])
            invalid.extend(radar_frame(cmd, payload, sender, receiver)
                           for sender, receiver in [(109, 7), (3, 7), (9, 107), (9, 3)])
        invalid.extend([
            radar_frame(0x0200, radar_payloads[0x0201][1]),
            radar_frame(0x0201, bytes(24)),  # Official 0x0A01 is not custom float32 layout.
            radar_frame(0x0205, bytes(47)),  # Official 0x0A05 is not custom buff layout.
            radar_frame(0x0201, struct.pack('<f', float('nan')) + radar_payloads[0x0201][1][4:]),
            radar_frame(0x0201, radar_payloads[0x0201][1][:-4] + struct.pack('<f', float('inf'))),
        ])
        corrupt = bytearray(radar_frame(0x0202, radar_payloads[0x0202][1]))
        corrupt[-1] ^= 0xff
        invalid.append(corrupt)
        assert_no_radar_packets(invalid)
        # A teammate who is not a sentry must not receive typed radar data either.
        deliver(0x0201, bytes([3]) + bytes(16), 'robot_status')
        assert_no_radar_packets([radar_frame(0x0202, radar_payloads[0x0202][1], 9, 3)])
        deliver(0x0201, bytes([107]) + bytes(16), 'robot_status')
        check_radar_side(109, 107)
        assert_no_radar_packets([radar_frame(0x0202, radar_payloads[0x0202][1], 9, 107)])
        message = deliver(0x0003, hp, 'game_robot_hp')
        assert (message.ally_outpost_hp, message.enemy_outpost_hp) == (500,600)
        client = node.create_client(Tx, '/rm_referee/tx')
        assert client.wait_for_service(timeout_sec=5)
        outgoing = frame(0x0301, struct.pack('<HHHI', 0x0120,107,0x8080,0))
        request = Tx.Request(); request.data = list(outgoing)
        future = client.call_async(request)
        wait_for(future.done)
        assert future.result().ok
        echoed = b''
        deadline = time.monotonic() + 3
        while len(echoed) < len(outgoing) and time.monotonic() < deadline:
            if select.select([master], [], [], .1)[0]:
                echoed += os.read(master, 4096)
        assert echoed == outgoing, 'Tx changed or truncated bytes'
        print('PASS: serial/CRC, 5 typed radar topics, 66-byte aggregate, all field offsets, metadata, red/blue/unknown IDs, source/length/NaN rejection, Tx byte equality')
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill(); proc.wait()
            print('WARNING: node did not exit gracefully')
        node.destroy_node(); rclpy.shutdown()
        os.close(master); os.close(slave); log.close()
        print('Node log:', log.name)
    assert proc.returncode == 0, 'node shutdown failed'


if __name__ == '__main__':
    main()
