#!/usr/bin/env python3
"""No devices, graph or ROS node are started. Inputs match ROS message fields."""
import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from phone_telemetry import BATTERY_MAX_AGE_S, MAX_AGE_S, MODES, Telemetry


def header(ns):
    return NS(stamp=NS(sec=0, nanosec=ns), frame_id='odom')


def odom(ns=10, vx=-.321):
    return NS(header=header(ns), child_frame_id='base', twist=NS(twist=NS(
        linear=NS(x=vx, y=.251), angular=NS(z=-1.23))))


def battery(percentage, present=True, ns=0):
    return NS(header=header(ns), percentage=percentage, present=present, voltage=24.)


class PhoneTelemetryTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.t = Telemetry(clock=lambda: self.now)

    def test_control_target_and_trot_ack_share_one_ble_packet(self):
        from phone_diagnostics import STATUS
        for n, (hardware, target, enabled, flags) in enumerate((
                ('gazebo', 'sim', 'false', 0x1000),
                ('custom_dog_rs485', 'real', 'true', 0x6000),
                ('other', None, 'true', 0)), start=1):
            values = [NS(key='mode', value='MPC_STANCE'), NS(key='trot_enabled', value=enabled)]
            msg = NS(header=header(n), status=[NS(name=STATUS, hardware_id=hardware, values=values)])
            self.t.on_diagnostics(msg)
            diag = self.t.snapshot()['diag']
            self.assertEqual(diag.get('target'), target)
            if target:
                self.assertEqual(diag['trot_enabled'], enabled == 'true')
            packet = self.t.ble()
            self.assertEqual(len(packet), 20)
            self.assertEqual(packet[0], 0xb4 if target else 0xb3)
            self.assertEqual(int.from_bytes(packet[18:], 'little'), flags)
        self.now = MAX_AGE_S
        self.assertNotIn('diag', self.t.snapshot())

    def test_receiver_uses_only_latest_feedback(self):
        try:
            from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
            from sensor_msgs.msg import BatteryState
        except ImportError:
            self.skipTest('ROS environment not sourced')
        node = Mock()
        self.t.attach(node)
        node.create_publisher.assert_not_called()
        calls = node.create_subscription.call_args_list
        self.assertCountEqual([c.args[1] for c in calls],
                              ['/battery_state', '/odom', '/nmpc_wbc_controller/control_mode',
                               '/nmpc_wbc_controller/diagnostics'])
        battery_sub = next(c for c in calls if c.args[1] == '/battery_state')
        self.assertIs(battery_sub.args[0], BatteryState)
        battery_sub.args[2](BatteryState(present=True, percentage=.71))
        self.assertEqual(self.t.snapshot()['battery_pct'], 71)
        for c in calls:
            qos = c.args[3]
            self.assertEqual(qos.depth, 1)
            self.assertEqual(qos.reliability, ReliabilityPolicy.BEST_EFFORT)
            self.assertEqual(qos.durability, DurabilityPolicy.VOLATILE)

    def test_communication_recovery_fault_latch_and_freshness(self):
        def report(ns, ok):
            fields = dict(mode='FAULT', communication_ok=ok, io_last_event='deadline_exceeded',
                          io_event_joint='6', controller_fault_reason=(
                              'State estimate invalid: motor communication is invalid; '
                              'io_last_event=deadline_exceeded; io_event_joint=6'))
            status = NS(name='custom_dog_control/nmpc_wbc',
                        values=[NS(key=k, value=v) for k, v in fields.items()])
            self.t.on_diagnostics(NS(header=header(ns), status=[status]))
        self.t.on_mode(NS(data='FAULT'))
        self.t.on_odom(odom())
        report(40, 'false')
        b3 = struct.Struct('<BB3hBBHBBHBBH')
        self.assertEqual(b3.size, 20)
        self.assertEqual(b3.unpack(self.t.ble()), (0xb3, 5, -321, 251, -1230, 255, 2, 64, 0,
                                                   2, 64, 0, 0, 0))
        self.now = .1
        self.t.on_battery(battery(.75))
        report(50, 'true')
        report(40, 'false')  # delayed feedback cannot paint the motor red again
        self.assertEqual(b3.unpack(self.t.ble())[5:], (75, 2, 64, 0, 0, 0, 0, 2, 64))
        self.now = .52
        self.assertEqual(b3.unpack(self.t.ble())[5:], (75, 2, 64, 0, 0, 0, 0, 0, 0))
        self.now = .61
        self.assertNotIn('diag', self.t.snapshot())
        self.assertEqual(self.t.ble()[0], 0xb2)

    def test_absent_and_expired_are_not_zero(self):
        empty = dict(vx=None, vy=None, wz=None, mode=None, battery_pct=None)
        self.assertEqual(self.t.snapshot(), empty)
        self.assertEqual(self.t.ble(), b'\xb1\xff' + b'\x00\x80' * 3 + b'\x80' * 12)
        self.t.on_odom(odom())
        self.now = .25
        self.t.on_mode(NS(data='MPC_STANCE'))
        self.now = MAX_AGE_S
        self.assertEqual(self.t.snapshot(), dict(empty, mode='MPC_STANCE'))
        self.now += .25
        self.assertEqual(self.t.snapshot(), empty)

    def test_odom_frame_and_stamp_order(self):
        foreign = odom()
        foreign.child_frame_id = 'map'
        self.t.on_odom(foreign)
        foreign = odom()
        foreign.header.frame_id = 'world'
        self.t.on_odom(foreign)
        self.assertIsNone(self.t.snapshot()['vx'])
        self.t.on_odom(odom())
        self.now += .25
        for ns in (-1, 0, 9, 10, 1_000_000_000):
            self.t.on_odom(odom(ns, 1.))
        self.assertEqual(self.t.snapshot()['vx'], -.321)
        self.now = MAX_AGE_S
        self.t.on_odom(odom())
        self.assertIsNone(self.t.snapshot()['vx'])
        self.t.on_odom(odom(2, 0.))
        self.assertEqual(self.t.snapshot()['vx'], 0.)

    def test_velocity_only_packet_preserves_legacy_layout(self):
        self.t.on_mode(NS(data='MPC_TROT'))
        self.t.on_odom(odom())
        s = self.t.snapshot()
        self.assertEqual(s, dict(vx=-.321, vy=.251, wz=-1.23, mode='MPC_TROT', battery_pct=None))
        self.assertEqual(self.t.ble(), struct.pack('<BB3h', 0xB1, 4, -321, 251, -1230) + b'\x80'*12)
        for code, mode in enumerate(MODES):
            self.t.on_mode(NS(data=mode))
            self.assertEqual(self.t.ble()[1], code)

    def test_battery_frame_encodes_0_to_100_and_keeps_motion_fields(self):
        self.t.on_odom(odom())
        self.t.on_mode(NS(data='MPC_TROT'))
        for charge, expected in ((0., 0), (.476, 48), (.98, 98), (1., 100)):
            with self.subTest(charge=charge):
                self.t.on_battery(battery(charge))
                self.assertEqual(self.t.snapshot()['battery_pct'], expected)
                self.assertEqual(self.t.ble(), struct.pack('<BB3hB', 0xB2, 4, -321, 251, -1230,
                                                           expected) + b'\x80' * 11)

    def test_absent_or_invalid_charge_clears_immediately_even_with_voltage(self):
        for msg in (battery(.7, present=False), battery(float('nan')), battery(float('inf')),
                    battery(-.01), battery(1.01), battery(80), battery(None), battery(True)):
            with self.subTest(msg=msg):
                self.t.on_battery(battery(.9))
                self.t.on_battery(msg)
                self.assertIsNone(self.t.snapshot()['battery_pct'])
                self.assertEqual(self.t.ble()[0], 0xB1)
                self.assertEqual(self.t.ble()[8:], b'\x80' * 12)
                json.dumps(self.t.snapshot(), allow_nan=False)

    def test_battery_uses_independent_expiration_and_rejects_replays(self):
        self.t.on_battery(battery(.87, ns=10))
        self.t.on_odom(odom())
        self.now = BATTERY_MAX_AGE_S - .01
        self.t.on_battery(battery(.01, ns=9))
        self.t.on_battery(battery(.02, ns=10))
        self.assertEqual(self.t.snapshot()['battery_pct'], 87)
        self.assertIsNone(self.t.snapshot()['vx'])
        self.t.on_odom(odom(11))
        self.now = 5.
        self.assertIsNone(self.t.snapshot()['battery_pct'])
        self.assertEqual(self.t.ble(), struct.pack('<BB3h', 0xB1, 255, -321, 251, -1230) + b'\x80'*12)
        self.t.on_battery(battery(.73, ns=1))
        self.assertEqual(self.t.snapshot()['battery_pct'], 73)

    def test_invalid_velocity_and_mode_are_json_safe(self):
        self.t.on_odom(odom(vx=float('inf')))
        self.t.on_mode(NS(data='invalid'))
        self.assertIsNone(self.t.snapshot()['vy'])
        self.assertIsNone(self.t.snapshot()['mode'])
        json.dumps(self.t.snapshot(), allow_nan=False)

    def test_ble_out_of_range_values_are_not_wrapped(self):
        self.t.on_odom(odom(vx=1e300))
        self.assertEqual(self.t.ble()[2:4], b'\x00\x80')
        self.assertEqual(self.t.ble()[8:], b'\x80' * 12)


if __name__ == '__main__':
    unittest.main()
