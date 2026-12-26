#!/usr/bin/env python3
"""Offline BLE protocol tests. No Bluetooth adapter, DDS graph or controller."""
from pathlib import Path
import struct
import sys
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
import phone_gamepad as pad


def packet(seq, action=0, x=0, y=0, w=0):
    return struct.pack('BBBbbbB', 0xA1, seq % 256, action, x, y, w, 0)


class PadTest(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.gate = pad.PhoneGate(lambda a, b: self.events.append((a, b)))

    def arm(self):
        for i in range(10):
            self.gate.feed(packet(i), .05 * i)
        self.gate.feed(packet(10, pad.TROT), .50)
        self.gate.feed(packet(11, pad.TROT), .55)
        self.gate.feed(packet(12, pad.DRIVE, -40, 25, 12), .60)

    def test_matches_client_and_legacy(self):
        client = (PACKAGE / 'phone/pad.js').read_text()
        self.assertIn(pad.SERVICE, client)
        self.assertIn(pad.CONTROL, client)
        self.arm()
        self.assertEqual(self.events[-1], ([-.25, .4, -1., -.12, 0., -1.], [0]*10))
        for action, button in enumerate((7, 0, 2, 1, 3), 1):
            axes, buttons = pad.joy_state(action)
            self.assertEqual(axes[2], -1 if action == 1 else 1)
            self.assertEqual(sum(buttons), 1)
            self.assertEqual(buttons[button], 1)

    def test_no_motion_before_center_and_two_x_frames(self):
        for seq, action in ((0, pad.START), (1, 0), (0, pad.DRIVE), (0, pad.STANCE)):
            with self.assertRaises(ValueError):
                self.gate.feed(packet(seq, action), 0.)
        self.gate.feed(packet(0), .1)
        with self.assertRaises(ValueError):
            self.gate.feed(packet(1, pad.TROT), .15)
        for i in range(10):
            self.gate.feed(packet(i), 1 + i*.05)
        self.gate.feed(packet(10, pad.TROT), 1.50)
        with self.assertRaises(ValueError):
            self.gate.feed(packet(11, pad.DRIVE, 40), 1.55)
        self.assertEqual(self.events[-1], pad.joy_state(0))

    def test_heartbeat_timeout_and_disconnect(self):
        self.arm()
        self.gate.expire(.77)
        self.assertTrue(self.gate.armed)
        self.gate.expire(.79)
        self.assertFalse(self.gate.armed)
        self.assertEqual(self.events[-1], pad.joy_state(0))
        n = len(self.events)
        self.gate.expire(5.)
        self.assertEqual(n, len(self.events))
        with self.assertRaises(ValueError):
            self.gate.feed(packet(13, pad.DRIVE, -50), 6.)
        self.arm()
        self.gate.reset()
        self.assertEqual(self.events[-1], pad.joy_state(0))
        self.assertFalse(self.gate.armed)

    def test_invalid_or_replayed_packet_disarms(self):
        for data in (b'', packet(13)[:-1], packet(13)+bytes(1), bytes(7),
                     packet(12, 6, -20), packet(14, 6), packet(13, 7), packet(13, 6, 101),
                     packet(13, 2, 50), packet(13, 3), packet(13)[:-1]+b'\x01'):
            self.arm()
            with self.assertRaises(ValueError):
                self.gate.feed(data, .64)
            self.assertEqual(self.events[-1], pad.joy_state(0))
            self.assertFalse(self.gate.armed)

    def test_authorized_emergency_takes_priority(self):
        self.arm()
        self.gate.feed(packet(86, pad.ESTOP), .61)
        self.assertEqual(self.events[-1], pad.joy_state(pad.ESTOP))
        self.assertFalse(self.gate.armed)
        self.gate.feed(packet(87), .66)
        with self.assertRaises(ValueError):
            self.gate.feed(packet(88, pad.DRIVE, 60), .71)

    def test_wrap_and_explicit_lock(self):
        self.arm()
        for i in range(13, 260):
            self.gate.feed(packet(i, 6), i*.05)
        self.assertTrue(self.gate.armed)
        self.gate.feed(packet(260), 13.)
        self.assertFalse(self.gate.armed)

    def test_sessions_never_interleave_or_resume(self):
        sessions = pad.PhoneSessions(lambda *joy: self.events.append(joy))
        for i in range(10):
            sessions.receive('lan:one', packet(i), i*.05)
        sessions.receive('lan:one', packet(10, pad.TROT), .50)
        sessions.receive('lan:one', packet(11, pad.TROT), .55)
        sessions.receive('lan:one', packet(12, pad.DRIVE, 25), .60)
        with self.assertRaises(ValueError):
            sessions.feed(packet(0), .61)
        sessions.reset()  # A delayed BlueZ disconnect cannot take control.
        self.assertTrue(sessions.gate.armed)
        self.assertEqual(self.events[-1], pad.joy_state(pad.DRIVE, 25))
        sessions.disconnect('lan:one')
        self.assertEqual(self.events[-1], pad.joy_state(pad.NEUTRAL))
        self.assertFalse(sessions.gate.armed)
        self.assertIsNone(sessions.owner)
        sessions.feed(packet(0), .62)
        sessions.disconnect('lan:one')
        self.assertEqual(sessions.owner, 'ble')
        with self.assertRaises(ValueError):
            sessions.feed(packet(1, pad.DRIVE, 25), .67)
        sessions.receive('lan:two', packet(0), .70)
        sessions.expire(.89)
        self.assertIsNone(sessions.owner)
        self.assertEqual(self.events[-1], pad.joy_state(pad.NEUTRAL))
        with self.assertRaises(ValueError):
            sessions.receive('lan:two', packet(1, pad.DRIVE, 25), .90)
        sessions.feed(packet(0), .92)
        self.assertEqual(sessions.owner, 'ble')

    def test_peer(self):
        device = {'Connected': True, 'Paired': True, 'Address': 'AB:CD:00:00:00:01'}
        self.assertTrue(pad.authorized(device, device['Address']))
        self.assertFalse(pad.authorized(device, 'AB:CD:00:00:00:02'))
        for key in device:
            self.assertFalse(pad.authorized({k:v for k,v in device.items() if k != key}, device['Address']))


if __name__ == '__main__':
    unittest.main()
