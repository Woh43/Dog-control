"""Synthetic joint tracking tests. Run directly with Python, without ROS."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_joint_tracking as tracking


def state(ms):
    return tuple(np.arange(24) + 1 + ms / 1000.)


def samples():
    # The controller requests a position reached 8 ms later, and a velocity
    # reached 12 ms later. Diagnostic rows are much sparser than feedback.
    diagnostics = []
    for ms in range(120, 2040, 120):
        values = dict(
            mode='MPC_TROT', joint_array_order=tracking.ORDER,
            controller_request_interface_layout='position,velocity,effort,kp,kd',
            gait_transition='NONE', calibrated='true', estimate_valid='true',
            communication_ok='true', wbc_valid='true',
            joint_feedback_valid=json.dumps([1]*12),
            controller_request_kp_nm_rad=json.dumps([38]*12),
            controller_request_kd_nm_s_rad=json.dumps([2]*12),
            joint_position_rad=json.dumps(state(ms)[:12]),
            joint_velocity_rad_s=json.dumps(state(ms)[12:]),
            controller_request_position_rad=json.dumps(state(ms+8)[:12]),
            controller_request_velocity_rad_s=json.dumps(state(ms+12)[12:]))
        diagnostics.append((ms*tracking.MS, 'robot', values))
    return diagnostics, [(ms*tracking.MS, state(ms)) for ms in range(0, 2040, 4)]


class TrackingTests(unittest.TestCase):
    def test_joint_order_and_invalid_names(self):
        msg = SimpleNamespace(name=tracking.NAMES[::-1], position=list(range(11,-1,-1)),
                              velocity=list(range(23,11,-1)))
        self.assertEqual(tracking.ordered_state(msg), tuple(range(24)))
        msg.name[0] = msg.name[1]
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            tracking.ordered_state(msg)

    def test_known_offsets_and_boundaries(self):
        result = tracking.analyze(*samples())
        self.assertEqual(result['unique_pairs'], 16)
        self.assertEqual(result['retained_rows'], 14)
        self.assertEqual(result['train_rows'], 7)
        for channel, lag in [('position_rad', 8), ('velocity_rad_s', 12)]:
            scores = result[channel]
            self.assertEqual(scores['train_best_ms'], [lag]*12)
            self.assertAlmostEqual(scores['calves_validation_rmse_unshifted'], lag/1000)
            self.assertEqual(scores['calves_validation_rmse_shifted'], 0.)
        json.dumps(result, allow_nan=False)

    def test_held_out_reversal_does_not_change_selected_delay(self):
        diagnostics, states = samples()
        for stamp, _, values in diagnostics[8:]:
            values['controller_request_position_rad'] = json.dumps(state(stamp//tracking.MS-8)[:12])
        score = tracking.analyze(diagnostics, states)['position_rad']
        self.assertEqual(score['train_best_ms'], [8]*12)
        self.assertEqual(score['calves_validation_rmse_shifted'], .016)
        self.assertEqual(score['calves_validation_rmse_unshifted'], .008)

    def test_ambiguous_matches_missing_grid_samples_and_zeroed_slot(self):
        diagnostics, states = samples()
        states[244//4] = (244*tracking.MS, state(240))  # two identical feedback snapshots
        row = list(state(488))
        row[2::3] = [0]*8
        states[488//4] = (488*tracking.MS, tuple(row))
        del states[356//4]
        report = tracking.analyze(diagnostics, states)
        self.assertEqual(report['unique_pairs'], 15)
        self.assertEqual(report['retained_rows'], 11)

    def test_invalid_and_non_trot_rows_split_runs(self):
        for key, value in [('mode', 'MPC_STANCE'), ('communication_ok', 'false'),
                           ('gait_transition', 'STOPPING_TROT'), ('calibrated', 'false'),
                           ('joint_feedback_valid', json.dumps([1]*11+[0]))]:
            with self.subTest(key=key):
                diagnostics, states = samples()
                diagnostics[8][2][key] = value
                # Exclude that row, plus both edges of each of the two runs.
                self.assertEqual(tracking.analyze(diagnostics, states)['retained_rows'], 11)

    def test_missing_data_and_unreliable_sources(self):
        self.assertEqual(tracking.analyze([(1,'robot',{'mode':'PASSIVE'})], [])['status'], 'no_trot')
        diagnostics, states = samples()
        self.assertEqual(tracking.analyze(diagnostics, [])['status'], 'no_overlapping_feedback')
        self.assertEqual(tracking.analyze(diagnostics[:4], states)['status'], 'insufficient_samples')
        with self.assertRaisesRegex(ValueError, 'timestamps'):
            tracking.analyze(diagnostics, states[::-1])
        with self.assertRaisesRegex(ValueError, 'hardware IDs'):
            tracking.analyze(diagnostics+[(3000*tracking.MS, 'other', {})], states)
        diagnostics[2][2]['joint_array_order'] = 'unknown'
        with self.assertRaisesRegex(ValueError, 'joint order'):
            tracking.analyze(diagnostics, states)

    def test_tied_training_offsets_are_not_identified(self):
        score = tracking.score(np.ones((10, len(tracking.LAGS_MS), 12)))
        self.assertEqual(score['train_best_ms'], [None]*12)
        self.assertNotIn('calves_validation_rmse_shifted', score)


if __name__ == '__main__':
    unittest.main()
