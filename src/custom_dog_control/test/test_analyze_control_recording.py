#!/usr/bin/env python3
"""Verify offline metrics, retained segments and measured-effort boundaries."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tools'))
import analyze_control_recording as analyzer


def diagnostic(mode, stamp):
    values = {'joint_array_order': analyzer.ORDER, 'mode': mode,
              'controller_request_interface_layout': 'position,velocity,effort,kp,kd',
              'joint_feedback_valid': json.dumps([0, 1] + [1] * 10),
              'controller_request_position_rad': json.dumps([1] * 12),
              'joint_position_rad': json.dumps([0.75] * 12),
              'controller_request_velocity_rad_s': json.dumps([1] * 12),
              'joint_velocity_rad_s': json.dumps([0.5] * 12),
              'controller_request_kp_nm_rad': json.dumps([0, 0] + [4] * 10),
              'controller_request_kd_nm_s_rad': json.dumps([2] * 12),
              'controller_request_effort_nm': json.dumps([3] * 12),
              'joint_effort_feedback': json.dumps([54321] * 12)}
    return {'header': {'stamp': {'sec': stamp, 'nanosec': 0}},
            'status': [{'name': analyzer.STATUS, 'hardware_id': 'gazebo',
                        'values': [{'key': k, 'value': v} for k, v in values.items()]}]}


class RecordingTests(unittest.TestCase):
    def test_discover_latest_recording_including_rotated_diagnostics(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ros_logs = root / 'logs'
            env = {'ROS_LOG_DIR': str(ros_logs), 'CUSTOM_DOG_ROSBAG_DIR': str(root / 'latest')}
            with (patch.dict(os.environ, env), patch.object(Path, 'home', return_value=root),
                  patch.object(analyzer, '__file__', str(root / 'tools/analyze_control_recording.py'))):
                with self.assertRaisesRegex(ValueError, 'No saved dog recording'):
                    analyzer.latest_recording()
                bag = root / 'latest/bag'
                bag.mkdir(parents=True)
                metadata = bag / 'metadata.yaml'
                metadata.touch()
                self.assertEqual(analyzer.latest_recording(), bag)
                initial = ros_logs / 'run/control-diagnostics.jsonl'
                initial.parent.mkdir(parents=True)
                initial.touch()
                rotated = initial.with_suffix('.part000001.jsonl')
                rotated.touch()
                for i, path in enumerate((initial, metadata, rotated), start=1):
                    os.utime(path, (i, i))
                self.assertEqual(analyzer.latest_recording(), initial)

    def test_rotated_logs_skip_gaps_and_group_matching_valid_pd_channels(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            first = root / 'control-diagnostics.jsonl'
            first.write_text(json.dumps(diagnostic('MPC_TROT', 1)) + '\n')
            fault = diagnostic('FAULT', 8)
            fault['status'][0]['values'].append({'key': 'controller_fault_reason', 'value': 'example'})
            (root / 'control-diagnostics.part000004.jsonl').write_text(json.dumps(fault) + '\n')
            report = analyzer.analyze(first)
        self.assertEqual(report['source']['missing_rotated_parts'], 3)
        self.assertEqual(report['first_recorded_fault']['reason'], 'example')
        self.assertEqual(report['mode_sample_counts'], {'MPC_TROT': 1, 'FAULT': 1})
        data = report['by_active_mode']['MPC_TROT']
        self.assertEqual(data['abs_position_error_rad']['FR_hip_joint']['samples'], 0)
        self.assertEqual(data['abs_position_error_rad']['FR_thigh_joint']['samples'], 0)
        self.assertEqual(data['abs_position_error_rad']['FR_calf_joint']['p95'], .25)
        self.assertEqual(data['abs_same_sample_ff_plus_pd_request_nm']['FR_thigh_joint']['p95'], 4.)
        self.assertEqual(data['abs_same_sample_ff_plus_pd_request_nm']['FR_calf_joint']['p95'], 5.)
        self.assertFalse(report['friction_identification']['identifiable_from_controller_diagnostics'])

    def test_same_sample_component_budget_and_body_frame(self):
        values = {item['key']: item['value'] for item in diagnostic('MPC_TROT', 1)['status'][0]['values']}
        values.update(estimate_valid='true', base_vx_mps='-0.5', base_vy_mps='0.2',
                      base_vz_mps='0.0', base_yaw_rad='3.141592653589793', base_pitch_rad='0',
                      base_roll_rad='0', submitted_vx_mps='0.6', submitted_vy_mps='-0.2',
                      controller_request_effort_nm=json.dumps([-3]*12),
                      joint_effort_limits_nm=json.dumps([4, 0] + [4]*10))
        data = analyzer.summarize([(1, 'test', values)])['by_active_mode']['MPC_TROT']
        self.assertAlmostEqual(data['estimated_body_vx_mps']['mean'], .5)
        self.assertAlmostEqual(data['body_vy_minus_submitted_mps']['mean'], 0)
        self.assertAlmostEqual(data['body_vx_minus_submitted_mps']['mean'], -.1)
        self.assertEqual(data['same_sample_l1_limit_ratio']['FR_thigh_joint']['samples'], 0)
        self.assertEqual(data['same_sample_l1_limit_ratio']['FR_hip_joint']['samples'], 0)
        self.assertEqual(data['same_sample_l1_limit_ratio']['FR_calf_joint']['mean'], 1.25)
        self.assertEqual(data['abs_same_sample_ff_plus_pd_request_nm']['FR_calf_joint']['mean'], 1.)
        del values['base_roll_rad']
        self.assertIsNone(analyzer.body_velocity(values))

    def test_fault_context_is_not_overwritten_by_latched_fault(self):
        records = [(n, 'test', {'mode': 'FAULT', 'io_last_event': event})
                   for n, event in enumerate(('deadline_exceeded', 'motor_error'))]
        first = analyzer.summarize(records)['first_recorded_fault']
        self.assertEqual(first['diagnostic_fields']['io_last_event'], 'deadline_exceeded')

    def test_old_log_without_joint_order_and_positions_keeps_mode_and_command(self):
        records = [(100, 'custom_dog_rs485', {'mode': 'MPC_STANCE', 'requested_vx_mps': '0.0'})]
        report = analyzer.summarize(records)
        mode = report['by_active_mode']['MPC_STANCE']
        self.assertEqual(mode['requested_vx_mps']['samples'], 1)
        self.assertNotIn('abs_position_error_rad', mode)
        self.assertEqual(report['joint_records_skipped_unknown_order_by_mode']['MPC_STANCE'], 1)

    def test_reject_without_controller_or_mixed_hardware_sources(self):
        with self.assertRaisesRegex(ValueError, 'No .* diagnostic samples'):
            analyzer.summarize([])
        with self.assertRaisesRegex(ValueError, 'Multiple hardware IDs'):
            analyzer.summarize([(0, 'gazebo', {'mode': 'PASSIVE'}),
                                (1, 'custom_dog_rs485', {'mode': 'MPC_TROT'})])


if __name__ == '__main__':
    unittest.main()
