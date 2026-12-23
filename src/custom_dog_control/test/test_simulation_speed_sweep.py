#!/usr/bin/env python3
"""Pure numeric checks for independent simulation speed measurements.

Importing the script does not initialize rclpy, create a Node, publish commands
or access hardware. No simulator is required for these tests.
"""

import argparse
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
from simulation_speed_sweep_test import body_velocity, legacy_longitudinal_cases, parse_levels, weighted_mean
from simulation_fortress_test import FortressAcceptance, legacy_test_speed


def quaternion(roll, pitch, yaw, scale=1.0):
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return SimpleNamespace(w=scale*(cr*cp*cy+sr*sp*sy),
                           x=scale*(sr*cp*cy-cr*sp*sy),
                           y=scale*(cr*sp*cy+sr*cp*sy),
                           z=scale*(cr*cp*sy-sr*sp*cy))


def rotate_body_to_world(vector, roll, pitch, yaw):
    """Independent elementary-axis rotations, without a quaternion matrix."""
    x, y, z = vector
    y, z = math.cos(roll)*y-math.sin(roll)*z, math.sin(roll)*y+math.cos(roll)*z
    x, z = math.cos(pitch)*x+math.sin(pitch)*z, -math.sin(pitch)*x+math.cos(pitch)*z
    x, y = math.cos(yaw)*x-math.sin(yaw)*y, math.sin(yaw)*x+math.cos(yaw)*y
    return x, y, z


class SpeedSweepMeasurements(unittest.TestCase):
    def assert_vector_close(self, actual, expected):
        for index, (left, right) in enumerate(zip(actual, expected)):
            with self.subTest(component=index):
                self.assertAlmostEqual(left, right, places=12)

    def test_world_y_maps_to_forward_at_quarter_turn(self):
        actual = body_velocity(quaternion(0, 0, math.pi/2), (0, 2, .3))
        self.assert_vector_close(actual, (2, 0, .3))

    def test_full_roll_pitch_yaw_round_trip(self):
        for angles in ((.4, -.7, 1.2), (-.8, .5, -2.4), (1.1, 1.0, .2)):
            for vector in ((1.2, -.6, .3), (-.4, .8, -1.3)):
                with self.subTest(angles=angles, velocity=vector):
                    world = rotate_body_to_world(vector, *angles)
                    self.assert_vector_close(body_velocity(quaternion(*angles), world), vector)

    def test_quaternion_scale_and_sign_do_not_change_velocity(self):
        angles, vector = (.3, -.5, 1.8), (.5, -.4, .2)
        world = rotate_body_to_world(vector, *angles)
        for scale in (-1.0, .2, 4.0):
            with self.subTest(scale=scale):
                self.assert_vector_close(body_velocity(quaternion(*angles, scale), world), vector)

    def test_nonuniform_time_weighted_mean_and_rmse(self):
        samples = [{"stamp": 0., "speed": 0.},
                   {"stamp": 1., "speed": 2.},
                   {"stamp": 3., "speed": 2.}]
        # Trapezoid areas are 1 and 4; samples must not receive equal weight.
        self.assertAlmostEqual(weighted_mean(samples, "speed"), 5/3)
        # Error about target=2: squared-error areas are 2 and 0.
        self.assertAlmostEqual(weighted_mean(samples, "speed", 2), math.sqrt(2/3))

    def test_repeated_callbacks_do_not_reweight_time_integrals(self):
        samples = [{"stamp": 10., "speed": -.2},
                   {"stamp": 10.1, "speed": .4},
                   {"stamp": 10.8, "speed": .7},
                   {"stamp": 12., "speed": .5}]
        repeated = [dict(sample) for sample, count in zip(samples, (20, 1, 50, 3))
                    for _ in range(count)]
        self.assertAlmostEqual(weighted_mean(samples, "speed"),
                               weighted_mean(repeated, "speed"))
        self.assertAlmostEqual(weighted_mean(samples, "speed", .5),
                               weighted_mean(repeated, "speed", .5))

    def test_no_elapsed_truth_time_is_rejected(self):
        for samples in ([], [{"stamp": 1., "speed": 2.}],
                        [{"stamp": 1., "speed": 2.}]*5):
            with self.subTest(samples=samples):
                with self.assertRaises(RuntimeError):
                    weighted_mean(samples, "speed")

    def test_positive_sorted_levels_are_preserved(self):
        self.assertEqual(parse_levels(" 0.1, .3, 0.5 "), [.1, .3, .5])

    def test_invalid_levels_are_rejected(self):
        for value in ("", "nan", "inf", "-inf", "0", "-0.1", "bad", "0.2,0.1",
                      "0.1,0.1", "0.1,nan", "0.1,0", "0.1,"):
            with self.subTest(levels=value):
                with self.assertRaises(argparse.ArgumentTypeError):
                    parse_levels(value)

    def test_legacy_limits_keep_low_speed_commands_representable(self):
        self.assertEqual(legacy_test_speed(None, .05, (.05,)), .05)
        self.assertEqual(legacy_test_speed(None, .05, (1.0, .6)), .05)
        self.assertEqual(legacy_test_speed(None, .2, (3.0,)), .2)
        self.assertEqual(legacy_test_speed(.05, .05, (1.0,)), .05)
        with self.assertRaisesRegex(ValueError, "limits"):
            legacy_test_speed(.061, .05, (.06,))

    def test_sweep_respects_asymmetric_stick_range(self):
        args = ([.1, .2, .3, .4], (1, -1), .3, 1., .1)
        self.assertEqual(legacy_longitudinal_cases(*args, False), [(.1, -1), (.3, 1), (.4, 1)])
        with self.assertRaisesRegex(ValueError, "range"):
            legacy_longitudinal_cases(*args, True)

    def test_legacy_joy_normalizes_using_loaded_axis_limits(self):
        messages = []
        node = SimpleNamespace(joy_limits=(1.0, .6, 3.0), joy_forward_min=0.,
                               motion_guard=SimpleNamespace(set_command=lambda x, y: None),
                               joy_publisher=SimpleNamespace(publish=messages.append))
        FortressAcceptance.publish_legacy_joy(node, 1.0, -.6, 1.5, 2)
        self.assertEqual(list(messages[0].axes[:3]), [1., -1., 1.])
        self.assertAlmostEqual(messages[0].axes[3], -.54)
        self.assertEqual(list(messages[0].axes[4:]), [0., -1.])
        self.assertEqual(messages[0].buttons[2], 1)
        FortressAcceptance.publish_legacy_joy(node, .05, 0., 0., None)
        self.assertAlmostEqual(messages[1].axes[1], -.126)
        node.joy_forward_min = .30
        for speed in (0., .30, .65, 1.):
            FortressAcceptance.publish_legacy_joy(node, speed, 0., 0., None)
            u = max(0., (-messages[-1].axes[1] - .08) / .92)
            self.assertAlmostEqual(.30 + .70 * u if u else 0., speed, places=5)
        with self.assertRaisesRegex(ValueError, "range"):
            FortressAcceptance.publish_legacy_joy(node, .05, 0., 0., None)

    def test_legacy_joy_uses_reverse_limit_only_for_negative_vx(self):
        messages = []
        node = SimpleNamespace(joy_limits=(1.0, .6, 3.0), joy_reverse_limit=.1, joy_reverse_min=0.,
                               motion_guard=SimpleNamespace(set_command=lambda x, y: None),
                               joy_publisher=SimpleNamespace(publish=messages.append))
        FortressAcceptance.publish_legacy_joy(node, -.10, 0., 0., None)
        self.assertAlmostEqual(messages[0].axes[1], 1.)
        FortressAcceptance.publish_legacy_joy(node, -.05, 0., 0., None)
        self.assertAlmostEqual(messages[1].axes[1], .54)
        with self.assertRaisesRegex(ValueError, "range"):
            FortressAcceptance.publish_legacy_joy(node, -.11, 0., 0., None)
        node.joy_reverse_limit, node.joy_reverse_min = 1., .2
        for speed in (.20, .60, 1.):
            FortressAcceptance.publish_legacy_joy(node, -speed, 0., 0., None)
            u = (messages[-1].axes[1] - .08) / .92
            self.assertGreater(u, 0.)
            self.assertAlmostEqual(.20 + .80 * u, speed, places=5)
        with self.assertRaisesRegex(ValueError, "range"):
            FortressAcceptance.publish_legacy_joy(node, -.1, 0., 0., None)


if __name__ == "__main__":
    unittest.main()
