#!/usr/bin/env python3
"""Validate real launch parameter merging without launching nodes or opening IO."""

import importlib.util
import logging
import re
import runpy
import numpy as np
from pathlib import Path
import shutil
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from launch import LaunchContext
from launch.actions import LogInfo, SetLaunchConfiguration
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    'dog_real_launch', PACKAGE / 'launch/real.launch.py')
REAL = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(REAL)


class RealLaunchTimingTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='dog_launch_timing_test_')
        self.addCleanup(temporary.cleanup)
        self.log_dir = Path(temporary.name)
        self.context = LaunchContext()
        self.context.launch_configurations.update(
            {'task_file': '', 'control_frequency_hz': ''})
        self.addCleanup(patch.stopall)
        patch.object(REAL, 'launch_config', SimpleNamespace(log_dir=str(self.log_dir))).start()
        # LogInfo remains a real launch action, but its constructor must not
        # create a ROS log directory as a side effect of this offline test.
        patch('launch.logging.get_logger', return_value=Mock()).start()

    def configure(self, override='', common_file=PACKAGE / 'config/controllers.yaml'):
        self.context.launch_configurations['control_frequency_hz'] = override
        actions = REAL._configure_controllers(
            self.context, common_file,
            PACKAGE / 'config/real_controller.yaml', '/model/custom_dog.urdf')
        for action in actions:
            if isinstance(action, SetLaunchConfiguration):
                action.execute(self.context)
        runtime_file = Path(self.context.launch_configurations['real_controllers_file'])
        self.addCleanup(shutil.rmtree, runtime_file.parent, ignore_errors=True)
        self.assertEqual(runtime_file.read_text(),
                         (self.log_dir / 'real-controllers.yaml').read_text())
        message = next(action for action in actions if isinstance(action, LogInfo))
        self.message = ''.join(item.perform(self.context) for item in message.msg)
        config = yaml.safe_load(runtime_file.read_text())
        return (config['controller_manager']['ros__parameters'],
                config['nmpc_wbc_controller']['ros__parameters'])

    def test_opt_in_profiles(self):
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        for name in ('baseline', 'load_transfer', 'wbc_smooth', 'compliant', 'optimized'):
            self.context.launch_configurations['control_profile'] = name
            _, cfg = self.configure()
            experimental_transfer = name in ('load_transfer', 'wbc_smooth', 'compliant')
            self.assertEqual(cfg['trot_period_s'], .60)
            self.assertEqual(cfg['trot_feedforward_transition_s'], .012)
            self.assertEqual(cfg['trot_double_support_s'], .060 if experimental_transfer else .050)
            self.assertEqual(cfg['wbc_contact_force_ramp_s'], .048 if experimental_transfer else 0.)
            self.assertEqual(cfg['stand_up_hip_kp'], 200.)
            self.assertEqual(cfg['hardware_mode'], 'real')
            self.assertFalse(cfg['use_sim_ground_truth'])
            self.assertEqual(cfg.get('reverse_neutral_rearm', False), name == 'optimized')
            self.assertTrue(cfg['posture_recovery'])
            if name == 'baseline':
                baseline = cfg
            if name == 'optimized':
                self.assertEqual(cfg, dict(baseline, reverse_neutral_rearm=True, posture_recovery=True))
            self.assertEqual(cfg['wbc_joint_damping'], 2.2)
            if name != 'optimized':
                self.assertEqual(cfg.get('wbc_redistribute_trot_load', False), name != 'baseline')
                self.assertEqual(cfg['wbc_use_joint_acceleration_decision'], name in ('wbc_smooth','compliant'))
            self.assertEqual(cfg['wbc_hip_stiffness'], 34.56 if name == 'compliant' else 38.4)
        self.context.launch_configurations['control_profile'] = 'unknown'
        with self.assertRaises(ValueError):
            self.configure()

    def test_default_inherits_frequency_and_failure_count(self):
        manager, controller = self.configure()
        self.assertEqual(manager['update_rate'], 250)
        self.assertEqual(controller['max_consecutive_wbc_failures'], 1)
        self.assertEqual(controller['mpc_frequency_hz'], 50.0)
        self.assertEqual(controller['mpc_solver_threads'], 3)
        self.assertIs(controller['mpc_use_friction_cone_cost'], True)
        self.assertNotIn('candidate', self.message)
        self.assertFalse(manager['use_sim_time'])
        self.assertEqual(controller['hardware_mode'], 'real')
        self.assertFalse(controller['fault_on_effort_limit'])
        self.assertTrue(controller['legacy_joy_layout'])
        self.assertEqual(controller['joystick_min_forward_m_s'], .20)
        self.assertEqual(controller['joystick_deceleration_xy'], .65)
        self.assertEqual(controller['joystick_deceleration_yaw'], 2.0)
        self.assertEqual(controller['velocity_limit_x_reverse'], 1.0)
        self.assertEqual(controller['joystick_min_reverse_m_s'], .20)
        self.assertEqual([controller[f'acceleration_limit_{axis}'] for axis in ('xy', 'x_reverse', 'yaw')],
                         [.4, .24, 2.0])
        self.assertEqual(controller['trot_entry_speed_m_s'], 0.020)
        self.assertEqual(controller['trot_exit_speed_m_s'], 0.015)
        self.assertEqual(controller['trot_exit_dwell_s'], 0.30)
        self.assertEqual([controller[f'velocity_limit_{axis}'] for axis in ('x', 'y', 'yaw')],
                         [3.0, 0.3, 3.0])

    def test_run_dog_joystick_limits_are_independent_of_simulation(self):
        common = yaml.safe_load((PACKAGE / 'config/controllers.yaml').read_text())
        self.assertEqual(common['nmpc_wbc_controller']['ros__parameters']['velocity_limit_y'], .3)
        common['nmpc_wbc_controller']['ros__parameters'].update(
            legacy_joy_layout=False, joystick_min_forward_m_s=0.0,
            velocity_limit_x=2.0, velocity_limit_x_reverse=0.2,
            velocity_limit_y=1.2, velocity_limit_yaw=1.0)
        profile = self.log_dir / 'simulation.yaml'
        profile.write_text(yaml.safe_dump(common))
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        _, controller = self.configure(common_file=profile)
        self.assertTrue(controller['legacy_joy_layout'])
        self.assertEqual(controller['joystick_min_forward_m_s'], .20)
        self.assertEqual([controller[f'velocity_limit_{axis}']
                          for axis in ('x', 'x_reverse', 'y', 'yaw')],
                         [3.0, 1.0, .3, 3.0])

    def test_custom_controller_yaml_can_disable_soft_friction_cone_and_select_private_task(self):
        common = yaml.safe_load((PACKAGE / 'config/controllers.yaml').read_text())
        common['nmpc_wbc_controller']['ros__parameters']['mpc_use_friction_cone_cost'] = False
        profile = self.log_dir / 'friction-cone.yaml'
        profile.write_text(yaml.safe_dump(common))
        private_task = self.log_dir / 'task.info'
        shutil.copyfile(PACKAGE / 'config/nmpc/task.info', private_task)
        self.context.launch_configurations['task_file'] = str(private_task)
        _, controller = self.configure(common_file=profile)
        self.assertIs(controller['mpc_use_friction_cone_cost'], False)
        self.assertEqual(Path(controller['task_file']), private_task)

    def test_real_stand_up_uses_configured_timing_and_bounded_pd(self):
        _, controller = self.configure()
        for key, expected in {
            'stand_up_duration_s': 1.0, 'stand_up_settle_duration_s': 0.0,
            'lie_down_duration_s': 2.5, 'lie_down_kp': 100., 'lie_down_kd': 2.2,
            'stand_up_ready_dwell_s': 0.30, 'stand_up_timeout_s': 8.0,
            'stand_up_position_tolerance_rad': 0.15,
            'stand_up_velocity_tolerance_rad_s': 0.5,
            'stand_up_base_velocity_tolerance_m_s': 0.05,
        }.items():
            self.assertEqual(controller[key], expected)
        for prefix in ('stand_up', 'stand_up_settle'):
            self.assertEqual([controller[f'{prefix}_{joint}_kp']
                              for joint in ('hip', 'leg', 'calf')], [200.0] * 3)
            self.assertEqual(controller[f'{prefix}_kd'], 1.2)
        self.assertEqual(controller['stand_up_joint_positions'],
                         controller['nominal_joint_positions'])

    def test_real_raibert_default_and_single_launch_override(self):
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        _, baseline = self.configure()
        self.assertIs(baseline['raibert_foot_placement'], True)
        self.assertIs(baseline['park_in_place'], True)
        self.assertIs(baseline['posture_recovery'], True)
        self.assertIs(baseline['stop_contact_transfer'], True)
        self.assertIn('Raibert placement True', self.message)
        self.assertIs(baseline['smooth_swing_xy'], True)
        for value in ('true', 'false'):
            self.context.launch_configurations['raibert_foot_placement'] = value
            _, cfg = self.configure()
            self.assertEqual(cfg, dict(baseline, raibert_foot_placement=value == 'true'))
            self.assertIn(f"Raibert placement {value == 'true'}", self.message)
        self.context.launch_configurations['raibert_foot_placement'] = 'unknown'
        with self.assertRaises(ValueError):
            self.configure()

    def test_touchdown_cost_weight_requires_raibert_and_preserves_other_settings(self):
        _, baseline = self.configure()
        self.assertEqual(baseline['nmpc_touchdown_weight'], 0.)
        for value in ('30', '0'):
            self.context.launch_configurations['nmpc_touchdown_weight'] = value
            _, cfg = self.configure()
            self.assertEqual(cfg, dict(baseline, nmpc_touchdown_weight=float(value)))
            self.assertIn('NMPC touchdown weight ' + value, self.message)
        for invalid in ('nan', '-1', 'inf', 'abc'):
            self.context.launch_configurations['nmpc_touchdown_weight'] = invalid
            with self.assertRaises(ValueError):
                self.configure()
        self.context.launch_configurations.update(raibert_foot_placement='false', nmpc_touchdown_weight='30')
        with self.assertRaises(ValueError):
            self.configure()

    def test_stand_and_nmpc_share_rearward_stance(self):
        _, controller = self.configure()
        nominal = [0., .848642630032, -1.587837621853] * 4
        self.assertEqual(controller['nominal_height_m'], .32)
        self.assertEqual(controller['nominal_joint_positions'], nominal)
        self.assertIs(controller['stance_recenter'], True)
        self.assertIs(controller['smooth_swing_xy'], True)
        self.assertAlmostEqual(controller['rear_touchdown_backshift_m'], 0.030)
        for filename, key, offset in [('reference.info', 'defaultJointState', 0),
                                      ('task.info', 'initialState', 12)]:
            settings = (PACKAGE / 'config/nmpc' / filename).read_text()
            block = re.search(rf'^{key}\s*\{{([^}}]+)\}}', settings, re.M).group(1)
            values = {int(i): float(v) for i, v in
                      re.findall(r'\((\d+),0\)\s+([^\s;]+)', block)}
            self.assertEqual([values[offset + i] for i in range(12)], nominal)
            if offset:
                self.assertEqual(values[8], controller['nominal_height_m'])

    def test_lowering_a_custom_rate_tightens_failure_budget_and_preserves_gains(self):
        config = yaml.safe_load((PACKAGE / 'config/controllers.yaml').read_text())
        config['controller_manager']['ros__parameters']['update_rate'] = 1000
        config['nmpc_wbc_controller']['ros__parameters']['max_consecutive_wbc_failures'] = 5
        custom_file = self.log_dir / 'custom.yaml'
        custom_file.write_text(yaml.safe_dump(config))
        _, baseline = self.configure(common_file=custom_file)
        manager, controller = self.configure('250', common_file=custom_file)
        self.assertEqual(manager['update_rate'], 250)
        self.assertIsInstance(manager['update_rate'], int)
        self.assertEqual(controller['max_consecutive_wbc_failures'], 1)
        expected = dict(baseline, max_consecutive_wbc_failures=1)
        self.assertEqual(controller, expected)
        self.assertIn('1000 -> 250 Hz', self.message)
        self.assertIn('WBC failure cycles 5 -> 1', self.message)
        self.assertIn('NMPC 50 Hz; policy age limit 0.04 s', self.message)
        self.assertIn('candidate, requires standing validation', self.message)

    def test_higher_rate_does_not_relax_failure_count(self):
        manager, controller = self.configure('500')
        self.assertEqual(manager['update_rate'], 500)
        self.assertEqual(controller['max_consecutive_wbc_failures'], 1)
        self.assertEqual(controller['mpc_frequency_hz'], 50.0)

    def test_desktop_rate_matches_direct_launch(self):
        self.assertEqual(self.configure('250'), self.configure())

    def test_control_prefix_is_optional_and_requires_a_trusted_file(self):
        with patch.object(REAL.os, 'getuid', return_value=1000), \
             patch.dict(REAL.os.environ, {'DOG_CONTROLLER_RT': 'auto'}), \
             patch.object(REAL.Path, 'exists') as exists, \
             patch.object(REAL.Path, 'lstat') as lstat, \
             patch.object(REAL.os, 'access', return_value=True):
            exists.return_value = False
            self.assertIsNone(REAL._controller_prefix())
            self.assertEqual(REAL._io_first_enabled(REAL._controller_prefix()), '0')
            exists.return_value = True
            for uid, mode in [(1000, 0o100755), (0, 0o100775), (0, 0o120755)]:
                lstat.return_value = SimpleNamespace(st_uid=uid, st_mode=mode)
                with self.assertRaisesRegex(RuntimeError, 'Unsafe'):
                    REAL._controller_prefix()
            lstat.return_value = SimpleNamespace(st_uid=0, st_mode=0o100755)
            self.assertEqual(REAL._controller_prefix(), '/usr/local/sbin/qr-controller-rt')
            self.assertEqual(REAL._io_first_enabled(REAL._controller_prefix()), '1')
            with patch.dict(REAL.os.environ, {'DOG_CONTROLLER_RT': 'legacy'}):
                self.assertEqual(REAL._controller_prefix(), '/usr/local/sbin/qr-controller-rt')
                self.assertEqual(REAL._io_first_enabled(REAL._controller_prefix()), '0')
            with patch.dict(REAL.os.environ, {'DOG_CONTROLLER_RT': 'off'}):
                self.assertIsNone(REAL._controller_prefix())
                self.assertEqual(REAL._io_first_enabled(REAL._controller_prefix()), '0')

    def test_compact_terminal_keeps_faults_and_operator_messages(self):
        with patch.object(REAL.launch_config, 'get_screen_handler', create=True) as screen:
            self.context.launch_configurations['compact_terminal'] = 'true'
            REAL._configure_terminal(self.context)
            screen.return_value.addFilter.assert_called_once_with(REAL._desktop_console_message)
        for message, visible in (
            ('[state] [INFO] got segment FR_calf', False),
            ('[bag] [INFO] [rosbag2_recorder]: Subscribed to topic /imu', False),
            ('[controller] [ERROR] WBC failure', True),
            ('[control RT] UID=1000 cgroup=0::/ FIFO=50', True),
            ('[controller] [INFO] Control mode STAND_UP -> MPC_STANCE', True),
            ('[bag] [运行录包] 录包失败：无法写入', True),
        ):
            with self.subTest(message=message):
                record = logging.LogRecord('process-stderr', logging.INFO, '', 0, message, (), None)
                self.assertEqual(REAL._desktop_console_message(record), visible)

    def test_stop_recovery_profile_is_opt_in_and_preserves_other_parameters(self):
        manager, baseline = self.configure()
        self.assertFalse(baseline['stop_contact_transfer'])
        self.assertFalse(baseline.get('posture_recovery', False))
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        expected = dict(baseline, stop_contact_transfer=True, stop_height_recovery=True, posture_recovery=True,
                        wbc_limit_trot_contact_reference=True, wbc_max_contact_force_feedback_az_mps2=2.0)
        self.assertEqual(self.configure(), (manager, expected))

    def test_invalid_or_too_low_rates_are_rejected(self):
        for value in ('0', '-250', 'nan', 'inf', '250.5', '250.0', 'abc', '249', '200', '1'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.configure(value)

    def test_cycle_trace_uses_this_run_directory_and_can_be_disabled(self):
        self.context.launch_configurations['cycle_trace'] = 'true'
        actions = REAL._configure_cycle_trace(self.context)
        for action in actions:
            if isinstance(action, SetLaunchConfiguration):
                action.execute(self.context)
        expected = self.log_dir / 'cycle-trace'
        self.assertTrue(expected.is_dir())
        self.assertEqual(self.context.launch_configurations['cycle_trace_directory'], str(expected))
        self.context.launch_configurations['cycle_trace'] = 'false'
        for action in REAL._configure_cycle_trace(self.context):
            if isinstance(action, SetLaunchConfiguration):
                action.execute(self.context)
        self.assertEqual(self.context.launch_configurations['cycle_trace_directory'], '')
        self.assertTrue(expected.is_dir())  # Disabling never deletes evidence.

    def test_cycle_trace_refuses_reused_path_and_invalid_boolean(self):
        expected = self.log_dir / 'cycle-trace'
        expected.symlink_to('/tmp', target_is_directory=True)
        self.context.launch_configurations['cycle_trace'] = 'true'
        for action in REAL._configure_cycle_trace(self.context):
            if isinstance(action, SetLaunchConfiguration):
                action.execute(self.context)
        self.assertEqual(self.context.launch_configurations['cycle_trace_directory'], '')
        self.context.launch_configurations['cycle_trace'] = 'maybe'
        with self.assertRaises(ValueError):
            REAL._configure_cycle_trace(self.context)


class MeasurementReplayTest(unittest.TestCase):
    def test_imu_sampling_on_one_millisecond_world(self):
        from sensor_msgs.msg import Imu
        bridge = runpy.run_path(str(PACKAGE/'scripts/simulation_imu_replay.py'))['ImuReplay']
        sent = []
        stub = SimpleNamespace(start=None, previous=None, slot=None, last_index=None, jump=False,
                               pub=SimpleNamespace(publish=sent.append), residual=np.zeros((400,9)))
        stub.residual[:,0] = np.arange(400)
        for tick in range(1000):
            msg = Imu()
            msg.header.stamp.nanosec = tick * 1000000
            msg.orientation.w = 1.
            bridge.receive(stub, msg)
        self.assertEqual(len(sent), 400)
        self.assertEqual([m.angular_velocity.x for m in sent], list(range(400)))
        self.assertEqual([m.header.stamp.nanosec for m in sent], [i//2*5000000 for i in range(400)])
        # Rewind must reset both sample indices and the attitude cache.
        msg = Imu()
        msg.orientation.w = 1.
        bridge.receive(stub, msg)
        self.assertEqual(sent[-1].header.stamp.nanosec, 0)
        self.assertEqual(sent[-1].angular_velocity.x, 0.)

    def test_reproducible_correlated_samples(self):
        prepare = runpy.run_path(str(PACKAGE/'launch/simulation_measurements.py'))['prepare']
        names = [f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL')
                 for joint in ('hip','thigh','calf')]
        rows = np.arange(1., 257.)[:, None]
        data = dict(joint_order=names, motor_window=np.arange(256)//128,
                    q_rad=np.tile(rows, (1,12)), dq_rad_s=np.tile(-rows, (1,12)),
                    trot_bout=np.arange(256)//128,
                    previous_parse_to_sdk_ms=np.tile(np.linspace(1., 6., 12), (256,1)),
                    gyro_rad_s=np.tile(rows, (1,3)), accel_mps2=np.tile(rows, (1,3)),
                    ahrs_body_rotvec_rad=np.tile((rows-1)//2, (1,3)),
                    ahrs_update=np.arange(256)%2 == 0)
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            source = tmp/'data.npz'
            np.savez(source, **data)

            def sample(scenario):
                prepare(source, tmp, scenario, 4, 256)
                return np.fromfile(tmp/'motors.bin').reshape(-1,25), np.load(tmp/'imu.npy')

            motor, imu = sample('combined')
            self.assertTrue(np.all(motor[:,0] == 6.))
            np.testing.assert_array_equal(motor[:,1:13], -motor[:,13:])
            np.testing.assert_array_equal(np.diff(motor[:,1].reshape(-1,64), axis=1), 1.)
            np.testing.assert_array_equal(imu[::2,6:], imu[1::2,6:])
            for scenario in ('clean', 'imu', 'joints', 'timing', 'jump', 'combined'):
                m, i = sample(scenario)
                np.testing.assert_array_equal(m[:,0], motor[:,0] if scenario in ('timing','combined') else 0.)
                np.testing.assert_array_equal(m[:,1:], motor[:,1:] if scenario in ('joints','combined') else 0.)
                np.testing.assert_array_equal(i, imu if scenario in ('imu','combined') else 0.)
            data['previous_parse_to_sdk_ms'][0,0] = np.nan
            np.savez(source, **data)
            with self.assertRaises(ValueError):
                sample('timing')
            np.savez(source, **dict(data, joint_order=names[::-1]))
            with self.assertRaises(ValueError):
                sample('combined')


if __name__ == '__main__':
    unittest.main()
