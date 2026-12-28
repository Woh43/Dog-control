#!/usr/bin/env python3
"""Validate real launch parameter merging without launching nodes or opening IO."""

from contextlib import closing, redirect_stderr, redirect_stdout
import importlib.util
import io
import logging
import re
import runpy
import numpy as np
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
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

    def test_desktop_prefers_xbox_then_hotspot_without_starting_ros(self):
        scripts = self.log_dir / 'src/custom_dog_control/scripts'
        scripts.mkdir(parents=True)
        for name in ('gamepad_devices.py', 'run_dog.sh'):
            shutil.copy(PACKAGE / 'scripts' / name, scripts)
        # Keep both launch and preflight offline. The temporary tree contains
        # no motor watcher, and the stand-in launcher only prints its arguments.
        launcher = scripts / 'run_real.sh'
        launcher.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
        launcher.chmod(0o700)
        (scripts / 'phone_lan.py').write_text('import sys\nprint("checked", *sys.argv[1:])\n')
        (scripts / 'evdev.py').write_text("""
import os
class ecodes:
    EV_ABS, EV_KEY, ABS_X, ABS_Y, ABS_RX, ABS_RY = 3, 1, 0, 1, 3, 4
    BTN_A, BTN_B, BTN_X, BTN_Y, BTN_START = 304, 305, 307, 308, 315
def list_devices():
    return ['mouse', 'other'] + (['event6'] if os.getenv('TEST_XBOX') else [])
class InputDevice:
    def __init__(self, path):
        self.path = path
        self.name = 'Generic X-Box pad' if path != 'other' else 'Generic Controller'
    def capabilities(self, absinfo):
        return {} if self.path == 'mouse' else {3:[0,1,3,4],1:[304,305,307,308,315]}
    def close(self): pass
""")
        def desktop(xbox, *args):
            import os
            return subprocess.check_output(
                ['bash', str(scripts / 'run_dog.sh'), *args],
                env=dict(os.environ, TEST_XBOX='1' if xbox else ''), text=True).splitlines()
        physical = desktop(True)
        self.assertIn('joy_source:=event', physical)
        self.assertIn('joy_event_path:=event6', physical)
        self.assertNotIn('joy_source:=phone', physical)
        phone = desktop(False)
        self.assertIn('checked 192.168.78.1 8443', phone)
        self.assertIn('joy_source:=phone', phone)
        self.assertIn('phone_transport:=lan', phone)
        self.assertNotIn('joy_source:=event', phone)
        for args in (physical, phone):
            self.assertIn('startup_alignment_enabled:=true', args)
        self.assertNotIn('joy_source:=event', desktop(True, 'joy_source:=phone'))
        self.assertNotIn('joy_source:=phone', desktop(False, 'joy_source:=event'))
        self.assertNotIn('joy_source:=phone', desktop(False, 'joy_event_path:=manual'))
        self.assertNotIn('joy_source:=phone', desktop(False, '--show-args'))

    def test_phone_alignment_is_opt_in_outside_desktop(self):
        self.context.launch_configurations['joy_source'] = 'phone'
        self.configure()
        self.assertEqual(self.context.launch_configurations['real_startup_alignment_enabled'], 'false')

    def test_real_gamepad_sources_are_exclusive(self):
        cfg = self.context.launch_configurations
        cfg.update(start_joy='true', startup_alignment_enabled='true')
        manager, event = self.configure()
        self.assertFalse(event['phone_gamepad'])
        self.assertEqual(event['joy_timeout_s'], .30)
        self.assertEqual(cfg['real_startup_alignment_enabled'], 'true')
        with patch.object(REAL, 'Node') as node:
            self.assertEqual(REAL._gamepad_nodes(self.context), [node.return_value])
            node.assert_called_once()
            self.assertEqual(node.call_args.kwargs['executable'], 'event2joy.py')
            condition = node.call_args.kwargs['condition']
            self.assertTrue(condition.evaluate(self.context))
            cfg['start_joy'] = 'false'
            self.assertFalse(condition.evaluate(self.context))

        cfg['joy_source'] = 'phone'
        self.assertEqual(self.configure(), (manager, dict(event, phone_gamepad=True,
                                                         legacy_joy_layout=True, joy_timeout_s=.20)))
        self.assertEqual(cfg['real_startup_alignment_enabled'], 'true')
        self.assertIn('/phone_joy', self.message)
        with patch.object(REAL, 'Node') as node:
            self.assertEqual(REAL._gamepad_nodes(self.context), [node.return_value])
            node.assert_called_once_with(package='custom_dog_control', executable='phone_gamepad.py',
                                         arguments=['--publish', '--transport', 'ble'], output='both')
        cfg['joy_source'] = 'both'
        with self.assertRaisesRegex(ValueError, 'joy_source'):
            self.configure()

    def test_phone_lan_and_both_share_one_gateway(self):
        cfg = self.context.launch_configurations
        cfg.update(joy_source='phone', phone_lan_host='192.168.1.20', startup_alignment_enabled='true')
        for transport, port in (('lan', '8443'), ('both', '9443')):
            with self.subTest(transport=transport), patch.object(REAL, 'Node') as node:
                cfg['phone_transport'] = transport
                if transport == 'both':
                    cfg['phone_lan_port'] = port
                _, controller = self.configure()
                self.assertTrue(controller['phone_gamepad'])
                self.assertEqual(controller['joy_timeout_s'], .20)
                self.assertEqual(cfg['real_startup_alignment_enabled'], 'true')
                self.assertEqual(REAL._gamepad_nodes(self.context), [node.return_value])
                node.assert_called_once_with(
                    package='custom_dog_control', executable='phone_gamepad.py', output='both',
                    arguments=['--publish', '--transport', transport, '--lan-host', '192.168.1.20',
                               '--lan-port', port])

    def test_invalid_phone_transport_or_bind_address_fails_before_launch(self):
        cfg = self.context.launch_configurations
        for name, value in (('phone_transport', 'unknown'), ('phone_lan_host', ''),
                            ('phone_lan_host', '0.0.0.0'), ('phone_lan_host', '8.8.8.8'),
                            ('phone_lan_port', '0'), ('phone_lan_port', '65536'),
                            ('phone_lan_port', 'not-a-port')):
            with self.subTest(name=name, value=value), patch.object(REAL, 'Node') as node:
                cfg.update(joy_source='phone', phone_transport='lan',
                           phone_lan_host='10.0.0.5', phone_lan_port='8443')
                cfg[name] = value
                with self.assertRaisesRegex(ValueError, name):
                    REAL._gamepad_nodes(self.context)
                node.assert_not_called()

    def test_fortress_phone_is_opt_in_and_uses_same_layout_and_timeout(self):
        configure = runpy.run_path(str(PACKAGE / 'launch/fortress.launch.py'))['_configure_gamepad']
        self.context.launch_configurations.update(legacy_joy_layout='false')
        params = dict(joy_timeout_s=.30)
        configure(params, self.context)
        self.assertEqual(params, dict(legacy_joy_layout=False, phone_gamepad=False, joy_timeout_s=.30))
        self.context.launch_configurations['phone_gamepad'] = 'true'
        configure(params, self.context)
        self.assertEqual(params, dict(legacy_joy_layout=True, phone_gamepad=True, joy_timeout_s=.20))
        self.context.launch_configurations['phone_gamepad'] = 'unknown'
        with self.assertRaisesRegex(ValueError, 'phone_gamepad'):
            configure(params, self.context)

    def test_opt_in_profiles(self):
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        for name in ('baseline', 'load_transfer', 'wbc_smooth', 'compliant', 'optimized'):
            self.context.launch_configurations['control_profile'] = name
            _, cfg = self.configure()
            experimental_transfer = name in ('load_transfer', 'wbc_smooth', 'compliant')
            self.assertEqual(cfg['trot_period_s'], .60)
            self.assertEqual(cfg['trot_feedforward_transition_s'], .012)
            self.assertEqual(cfg['trot_double_support_s'], .060 if experimental_transfer else .050)
            self.assertEqual(cfg['wbc_contact_force_ramp_s'], .048 if experimental_transfer else .040)
            self.assertTrue(cfg['wbc_limit_trot_contact_reference'])
            self.assertEqual(cfg['wbc_max_contact_force_feedback_az_mps2'], 2.)
            self.assertEqual(cfg['wbc_contact_normal_force_weight'], .40)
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
            self.assertTrue(cfg['wbc_redistribute_trot_load'])
            self.assertEqual(cfg['wbc_use_joint_acceleration_decision'], name != 'load_transfer')
            self.assertEqual(cfg['wbc_hip_stiffness'], 34.56 if name == 'compliant' else 38.4)
        self.context.launch_configurations['control_profile'] = 'unknown'
        with self.assertRaises(ValueError):
            self.configure()

    def test_run_dog_excludes_simulation_handoff_experiments(self):
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        baseline = self.configure()
        config = yaml.safe_load((PACKAGE / 'config/controllers.yaml').read_text())
        params = config['nmpc_wbc_controller']['ros__parameters']
        params.update(wbc_handoff_preview_s=.020, wbc_handoff_force_rate_weight=.12,
                      wbc_handoff_torque_weight=2., wbc_handoff_curve_blend=.65)
        candidate = self.log_dir / 'simulation.yaml'
        candidate.write_text(yaml.safe_dump(config))
        self.assertEqual(self.configure(common_file=candidate), baseline)
        self.assertFalse(any(k.startswith('wbc_handoff_') for k in baseline[1]))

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
        for direction in ('forward', 'reverse', 'lateral'):
            self.assertEqual(controller[f'joystick_min_{direction}_m_s'], .03)
        self.assertEqual(controller['joystick_deceleration_xy'], .65)
        self.assertEqual(controller['joystick_reverse_stop_deceleration'], 1.30)
        self.assertEqual(controller['wbc_support_torque_continuity_weight'], 2.)
        self.assertEqual(controller['trot_thigh_torque_reserve_nm'], 3.)
        self.assertEqual(controller['joystick_deceleration_yaw'], 2.0)
        self.assertEqual(controller['velocity_limit_x_reverse'], 1.0)
        self.assertEqual([controller[f'acceleration_limit_{axis}'] for axis in ('xy', 'x_reverse', 'yaw')],
                         [.4, .24, 2.0])
        self.assertEqual(controller['trot_entry_speed_m_s'], 0.020)
        self.assertEqual(controller['trot_exit_speed_m_s'], 0.015)
        self.assertEqual(controller['trot_exit_dwell_s'], 0.75)
        self.assertEqual([controller[f'velocity_limit_{axis}'] for axis in ('x', 'y', 'yaw')],
                         [3.0, 0.3, 3.0])

    def test_run_dog_joystick_limits_are_independent_of_simulation(self):
        common = yaml.safe_load((PACKAGE / 'config/controllers.yaml').read_text())
        limits = {f'joystick_limit_{axis}': val for axis, val in
                  zip(('x', 'x_reverse', 'y', 'yaw'), (1., 1., .8, 3.1415))}
        minimum_keys = [f'joystick_min_{direction}_m_s' for direction in ('forward', 'reverse', 'lateral')]
        simulation = {**limits, **dict.fromkeys(minimum_keys, .20), 'trot_exit_dwell_s': .30}
        hardware = {**limits, **dict.fromkeys(minimum_keys, .03), 'trot_exit_dwell_s': .75}
        for key, value in simulation.items():
            self.assertEqual(common['nmpc_wbc_controller']['ros__parameters'][key], value)
            common['nmpc_wbc_controller']['ros__parameters'][key] = .05
        common['nmpc_wbc_controller']['ros__parameters'].update(
            legacy_joy_layout=False, joystick_min_forward_m_s=0.0,
            velocity_limit_x=2.0, velocity_limit_x_reverse=0.2,
            velocity_limit_y=1.2, velocity_limit_yaw=1.0)
        profile = self.log_dir / 'simulation.yaml'
        profile.write_text(yaml.safe_dump(common))
        self.context.launch_configurations['trot_stop_recovery'] = 'true'
        _, controller = self.configure(common_file=profile)
        for key, value in hardware.items():
            self.assertEqual(controller[key], value)
        self.assertTrue(controller['legacy_joy_layout'])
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
        self.assertIs(baseline['smooth_swing_xy'], True)
        self.assertEqual(baseline['nmpc_touchdown_weight'], 0.)
        self.assertEqual(baseline['trot_period_s'], .60)
        self.assertEqual(baseline['trot_double_support_s'], .05)
        self.assertIs(baseline['park_in_place'], True)
        self.assertIs(baseline['posture_recovery'], True)
        self.assertIs(baseline['stop_contact_transfer'], True)
        self.assertIn('Raibert placement True', self.message)
        for value in ('true', 'false'):
            self.context.launch_configurations['raibert_foot_placement'] = value
            _, cfg = self.configure()
            self.assertEqual(cfg, dict(baseline, raibert_foot_placement=value == 'true',
                                       smooth_swing_xy=value == 'true'))
            self.assertIn(f"Raibert placement {value == 'true'}", self.message)
        self.context.launch_configurations['raibert_foot_placement'] = 'unknown'
        with self.assertRaises(ValueError):
            self.configure()

    def test_touchdown_cost_weight_requires_raibert_and_preserves_other_settings(self):
        self.context.launch_configurations['raibert_foot_placement'] = 'true'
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
    @staticmethod
    def _exporter():
        tools = PACKAGE.parents[1] / 'tools'
        with patch.object(sys, 'path', [str(tools), *sys.path]):
            return runpy.run_path(str(tools / 'export_sim_measurements.py'))

    @staticmethod
    def _imu_bag(path, defect='', timing=True):
        # Exercise the actual SQLite/CDR exporter without starting a ROS node.
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import Imu
        from std_msgs.msg import Int64MultiArray
        with closing(sqlite3.connect(path)) as db:
            db.executescript("""
                CREATE TABLE topics (id INTEGER, name TEXT, type TEXT);
                CREATE TABLE messages (id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB);
                INSERT INTO topics VALUES (1, '/imu', 'sensor_msgs/msg/Imu');
            """)
            if timing:
                db.execute("INSERT INTO topics VALUES (2, '/imu/timing', 'std_msgs/msg/Int64MultiArray')")
            for i in range(260):
                m = Imu()
                stamp = 1_000_000_000 + (i//2) * 5_000_000
                received = 1_000_000_000 + i * 2_500_000
                m.header.frame_id = 'base'
                m.header.stamp.sec, m.header.stamp.nanosec = divmod(stamp, 10**9)
                m.orientation.w = 1.
                m.linear_acceleration.z = 9.81
                m.angular_velocity.x = .12 if defect == 'rotation' else (i % 5) * .0001
                if defect == 'gap' and i in (64, 65):
                    continue
                if i == 64 and defect == 'impact':
                    m.linear_acceleration.x = 1.
                if i == 64 and defect == 'unpaired':
                    m.orientation.x = .001
                if i in (64, 65) and defect == 'tilt':
                    m.orientation.y = .015
                db.execute('INSERT INTO messages VALUES (?, 1, ?, ?)',
                           (i, received + 2000, serialize_message(m)))
                if timing:
                    raw = i * 2500 + (2500 if i == 64 and defect == 'device' else 0)
                    data = [raw, (i//2)*5000, received, stamp, received + 200]
                    db.execute('INSERT INTO messages VALUES (?, 2, ?, ?)',
                               (i+260, received + 1000, serialize_message(Int64MultiArray(data=data))))
            db.commit()

    def test_imu_only_export_and_replay(self):
        export = self._exporter()['main']
        replay = runpy.run_path(str(PACKAGE/'launch/simulation_measurements.py'))
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            root = Path(tmp)
            bag, source = root / 'bag.db3', root / 'residual.npz'
            self._imu_bag(bag)
            # Both receipt window boundaries bisect an AHRS pair.
            times = ['--imu-ns', '1002502000', '1647502000']
            export(['--imu-only', str(bag), str(source), *times])
            with np.load(source, allow_pickle=False) as data:
                self.assertCountEqual(data.files, replay['IMU_FIELDS'])
                self.assertEqual(data['gyro_rad_s'].shape, (256, 3))
                np.testing.assert_allclose(data['gyro_rad_s'].mean(axis=0), 0., atol=1e-12)
            for scenario in ('joints', 'timing', 'combined', 'jump'):
                with self.assertRaisesRegex(ValueError, 'IMU-only'):
                    replay['prepare'](source, root, scenario, 3)
            self.assertFalse((root/'motors.bin').exists())
            for scenario in ('clean', 'imu', 'imu'):
                replay['prepare'](source, root, scenario, 3, samples=137)
                np.testing.assert_array_equal(np.fromfile(root/'motors.bin'), np.zeros(137 * 25))
                result = np.load(root/'imu.npy')
                self.assertEqual(result.shape, (274, 9))
                if scenario == 'clean':
                    self.assertFalse(result.any())
                    previous = None
                else:
                    self.assertTrue(result[:, 0].any())
                    if previous is not None:
                        np.testing.assert_array_equal(previous, result)
                    previous = result

    def test_export_rejects_bad_clock_pairing_or_motion(self):
        inertial = self._exporter()['inertial']
        with tempfile.TemporaryDirectory() as tmp:
            for defect, reason in [('gap', 'discontinuous'), ('device', '/imu/timing'),
                                   ('unpaired', 'paired'), ('rotation', 'nonstationary'),
                                   ('impact', 'nonstationary'), ('tilt', 'nonstationary')]:
                with self.subTest(defect=defect):
                    bag = Path(tmp)/f'{defect}.db3'
                    self._imu_bag(bag, defect, timing=defect == 'device')
                    with self.assertRaisesRegex(ValueError, reason):
                        inertial(bag, (0, 2_000_000_000))

    def test_export_motor_measurements_require_explicit_trace(self):
        export = self._exporter()['main']
        with tempfile.TemporaryDirectory() as tmp, redirect_stderr(io.StringIO()), redirect_stdout(io.StringIO()):
            root = Path(tmp)
            bag, source = root / 'legacy.db3', root / 'full.npz'
            self._imu_bag(bag, timing=False)
            args = [str(bag), str(root), str(source), '--imu-ns', '0', '2000000000']
            for invalid in (args, [str(bag), *args[2:]], ['--imu-only', *args]):
                with self.assertRaises(SystemExit):
                    export(invalid)
            self.assertFalse(source.exists())
            actuator = Mock(return_value=dict(q_rad=np.zeros((64, 12)), trot_bout=np.zeros(128)))
            with patch.dict(export.__globals__, actuator=actuator):
                export([*args, '--motor-ns', '0', '100', '--motor-ns', '200', '300'])
            actuator.assert_called_once_with(root, [[0, 100], [200, 300]])

    def test_imu_only_file_rejects_invalid_arrays_and_partial_motor_capture(self):
        prepare = runpy.run_path(str(PACKAGE/'launch/simulation_measurements.py'))['prepare']
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'data.npz'
            data = dict(gyro_rad_s=np.zeros((128,3)), accel_mps2=np.zeros((128,3)),
                        ahrs_body_rotvec_rad=np.zeros((128,3)), ahrs_update=np.arange(128)%2 == 0)
            mismatched = data['ahrs_body_rotvec_rad'].copy()
            mismatched[1, 1] = .001
            for invalid in (dict(ahrs_body_rotvec_rad=mismatched), dict(ahrs_update=~data['ahrs_update']),
                            dict(accel_mps2=np.full((128,3), np.nan)), dict(gyro_rad_s=np.ones((128,3))),
                            dict(accel_mps2=np.zeros((64,3))), dict(q_rad=np.zeros((64,12)))):
                np.savez(path, **dict(data, **invalid))
                with self.assertRaises(ValueError):
                    prepare(path, tmp, 'imu', 1, 128)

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
            # The complete-capture seed must reproduce the pre-IMU-only draws.
            np.testing.assert_array_equal(motor[::64, 1], [158., 186., 178., 130.])
            np.testing.assert_array_equal(imu[::128, 0], [127., 11., 59., 79.])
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
