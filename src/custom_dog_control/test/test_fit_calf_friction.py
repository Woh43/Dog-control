#!/usr/bin/env python3
"""Known synthetic bench data checks; these tests make no hardware measurements."""
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools'))
import fit_calf_friction as fit


class FrictionFitTest(unittest.TestCase):
    def test_known_calibrated_bag(self):
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import JointState

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'synthetic_bench'
            writer = rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                        rosbag2_py.ConverterOptions('', ''))
            topic = '/bench/calibrated_loss'
            writer.create_topic(rosbag2_py.TopicMetadata(name=topic,
                                type='sensor_msgs/msg/JointState', serialization_format='cdr'))
            writer.create_topic(rosbag2_py.TopicMetadata(name='/nmpc_wbc_controller/diagnostics',
                                type='diagnostic_msgs/msg/DiagnosticArray', serialization_format='cdr'))
            writer.create_topic(rosbag2_py.TopicMetadata(name='/joint_states',
                                type='sensor_msgs/msg/JointState', serialization_format='cdr'))
            message = JointState()
            message.name = list(fit.CALVES)
            stamp = 1000000000
            for v in [-1.0, 0.5, 1.5, -2.0, 0.0, -0.5, 1.0, -1.5, 2.0]:
                for _ in range(50):
                    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1000000000)
                    message.velocity = [v] * 4
                    message.effort = [float(fc*np.sign(v) + viscous*v)
                                      for fc, viscous in zip([0.3, 0.4, 0.5, 0.6], [0.01, 0.02, 0.03, 0.04])]
                    writer.write(topic, serialize_message(message), stamp)
                    stamp += 10000000
            del writer
            args = SimpleNamespace(bag=path, topic=topic, calibration_note='synthetic, no external load',
                                   validation_bag=None, min_duration=0.35, max_acceleration=0.1, max_rmse_nm=0.05)
            report = fit.analyze(args)
            for index, name in enumerate(fit.CALVES):
                leg = report['joints'][name]
                self.assertEqual((leg['training_plateaus'], leg['heldout_plateaus']), (4, 4))
                self.assertEqual(leg['status'], 'fit')
                self.assertAlmostEqual(leg['Fc_nm'], (index+3)/10)
                self.assertAlmostEqual(leg['B_nm_s_per_rad'], (index+1)/100)
            with self.assertRaisesRegex(ValueError, 'uncalibrated'):
                fit.read_bench(path, '/joint_states')

    def test_unidentifiable_and_heldout_rejection(self):
        with self.assertRaisesRegex(ValueError, 'two steady speed'):
            fit.estimate([(-1, -1), (1, 1)], [], 0.2)
        valid = [(v, float(0.5*np.sign(v)+v*0.2)) for v in [-2, -1, 1, 2]]
        with self.assertRaisesRegex(ValueError, 'negative'):
            fit.estimate([(v, -tau) for v,tau in valid], valid, .2)
        result = fit.estimate(valid, [(v, tau + 1) for v, tau in valid], .2)
        self.assertEqual(result['status'], 'rejected')
        self.assertNotIn('Fc_nm', result)

    def test_ramp_and_reversed_time(self):
        times = np.arange(200)*0.01
        records = list(zip(times, 2+0.5*times, np.ones_like(times)))
        self.assertEqual(fit.plateaus(records, .35, .1), [])
        with self.assertRaisesRegex(ValueError, 'Non-increasing'):
            fit.plateaus(records[::-1], .35, .1)


if __name__ == '__main__':
    unittest.main()
