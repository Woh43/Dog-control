import atexit
import logging
import math
import os
import runpy
from pathlib import Path
import shutil
import stat
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, SetEnvironmentVariable,
    SetLaunchConfiguration, TimerAction,
)
from launch.conditions import IfCondition
from launch.logging import launch_config
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _controller_prefix():
    # Only this board's manager needs to leave a zero-RT-budget cgroup.
    # Never prefix ros2 launch, the joystick, IMU, loggers, or simulation.
    helper = Path('/usr/local/sbin/qr-controller-rt')
    if (os.getuid() != 1000 or os.environ.get('DOG_CONTROLLER_RT') == 'off'
            or not helper.exists()):
        return None
    info = helper.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022
            or not os.access(helper, os.X_OK)):
        raise RuntimeError(f'Unsafe controller RT prefix: {helper}')
    return str(helper)


def _io_first_enabled(prefix):
    return '1' if prefix and os.environ.get('DOG_CONTROLLER_RT') != 'legacy' else '0'


def _desktop_console_message(record):
    if record.levelno >= logging.WARNING:
        return True
    message = record.getMessage()
    # Child stdout/stderr is relayed at Python INFO even for a ROS error.
    return any(token in message for token in (
        '[WARN]', '[ERROR]', '[FATAL]', 'WARNING:', 'ERROR:', 'FATAL:',
        'Traceback (most recent call last)', 'what():',
        'All log files can be found below', 'Real control timing:', '[control RT]',
        'Preparing NMPC model libraries', 'CppAD models ready',
        'Configured and activated', '手柄接口已打开', '[phone_gamepad.py-',
        '启动小力矩预对位', '预对位完成', '校准完成',
        'Control mode ', '已使能行走', '行走使能已取消',
        'Reverse ready', 'Reverse recovered', 'Motion height recovery', 'Reverse recovery braking',
        '[运行录包] 输出：', '[rosbag2_recorder]: Recording...',
        '[运行录包] 已正常封存', '[运行录包] 录包失败', '[运行录包] 记录器退出',
        '[运行录包] 无法', '[运行录包] 原生录包退出状态',
        'Cycle trace disabled: cannot create',
    ))


def _configure_terminal(context):
    compact = LaunchConfiguration('compact_terminal').perform(context).lower()
    if compact not in ('true', 'false'):
        raise ValueError('compact_terminal must be true or false')
    if compact == 'true':
        # The launch.log handler is separate and receives the full stream.
        launch_config.get_screen_handler().addFilter(_desktop_console_message)
    return []


def _positive_integer(value, name):
    try:
        result = int(str(value).strip())
    except ValueError as error:
        raise ValueError(f'{name} must be a positive integer') from error
    if result <= 0:
        raise ValueError(f'{name} must be a positive integer')
    return result


def _phone_selected(context):
    source = LaunchConfiguration('joy_source', default='event').perform(context)
    if source not in ('event', 'phone'):
        raise ValueError('joy_source must be event or phone')
    return source == 'phone'


def _phone_arguments(context):
    transport = LaunchConfiguration('phone_transport', default='ble').perform(context)
    if transport not in ('ble', 'lan', 'both'):
        raise ValueError('phone_transport must be ble, lan or both')
    arguments = ['--publish', '--transport', transport]
    if transport != 'ble':
        host = LaunchConfiguration('phone_lan_host', default='').perform(context).strip()
        port = _positive_integer(
            LaunchConfiguration('phone_lan_port', default='8443').perform(context), 'phone_lan_port')
        if port > 65535:
            raise ValueError('phone_lan_port must be in 1..65535')
        # Reuse the server's address policy before launching the hardware.
        helper = Path(__file__).resolve().parents[1] / 'scripts/phone_lan.py'
        if not helper.is_file():
            helper = Path(get_package_prefix('custom_dog_control')) / 'lib/custom_dog_control/phone_lan.py'
        try:
            runpy.run_path(str(helper))['local_ip'](host)
        except ValueError as error:
            raise ValueError(f'Invalid phone_lan_host: {error}') from error
        arguments.extend(['--lan-host', host, '--lan-port', str(port)])
    return arguments


def _gamepad_nodes(context):
    # Select exactly one input at launch. A bridge exit must never switch
    # authority to another device or a queued velocity command.
    if _phone_selected(context):
        return [Node(
            package='custom_dog_control', executable='phone_gamepad.py',
            arguments=_phone_arguments(context), output='both')]
    return [Node(
        package='custom_dog_control',
        executable='event2joy.py',
        name='event2joy_node',
        condition=IfCondition(LaunchConfiguration('start_joy')),
        parameters=[{
            'event_path': LaunchConfiguration('joy_event_path'),
            'publish_hz': 250.0,
        }],
        output='both',
    )]


def merged_controller_config(context, common_file, real_file, canonical_urdf):
    """Resolve the Run Dog parameters without creating nodes or touching hardware."""
    config = yaml.safe_load(Path(common_file).read_text())
    overrides = yaml.safe_load(Path(real_file).read_text())
    for node_name, node in overrides.items():
        config.setdefault(node_name, {}).setdefault('ros__parameters', {}).update(
            node['ros__parameters'])
    parameters = config['nmpc_wbc_controller']['ros__parameters']
    manager = config['controller_manager']['ros__parameters']
    previous_hz = _positive_integer(manager['update_rate'], 'controller update_rate')
    previous_failures = _positive_integer(
        parameters['max_consecutive_wbc_failures'], 'max_consecutive_wbc_failures')
    frequency_override = LaunchConfiguration('control_frequency_hz').perform(context).strip()
    if frequency_override:
        frequency_hz = _positive_integer(frequency_override, 'control_frequency_hz')
        if frequency_hz < previous_hz:
            # Preserve or tighten the nominal WBC failure-time budget. Reject
            # rates where even one failed cycle would exceed the old budget.
            # Actual wall-clock response still depends on scheduling and IO.
            if frequency_hz * previous_failures < previous_hz:
                raise ValueError(
                    'control_frequency_hz is too low: one control period would '
                    'exceed the original nominal WBC failure-time budget')
            parameters['max_consecutive_wbc_failures'] = max(
                1, min(previous_failures,
                       previous_failures * frequency_hz // previous_hz))
        manager['update_rate'] = frequency_hz
    mpc_hz = float(parameters['mpc_frequency_hz'])
    if not math.isfinite(mpc_hz) or mpc_hz <= 0.0:
        raise ValueError('mpc_frequency_hz must be finite and positive')
    # Hardware parameters and temporary robot_description paths do not change
    # the model dynamics. Use the same canonical model as the physics tests.
    parameters['urdf_file'] = canonical_urdf
    parameters['hardware_mode'] = 'real'
    parameters['use_sim_ground_truth'] = False
    phone = _phone_selected(context)
    parameters['phone_gamepad'] = phone
    if phone:
        parameters.update(legacy_joy_layout=True, joy_timeout_s=0.20)
    placement = LaunchConfiguration('raibert_foot_placement', default='').perform(context).lower()
    if placement:
        if placement not in ('true', 'false'):
            raise ValueError('raibert_foot_placement must be true or false')
        parameters['raibert_foot_placement'] = placement == 'true'
    if parameters.get('raibert_foot_placement', False):
        parameters['smooth_swing_xy'] = True
    weight = LaunchConfiguration('nmpc_touchdown_weight', default='').perform(context).strip()
    if weight:
        value = float(weight)
        if not math.isfinite(value) or value < 0.:
            raise ValueError('nmpc_touchdown_weight must be finite and nonnegative')
        if value > 0. and not parameters.get('raibert_foot_placement', False):
            raise ValueError('nmpc_touchdown_weight requires raibert_foot_placement')
        parameters['nmpc_touchdown_weight'] = value
    if not parameters.get('raibert_foot_placement', False):
        parameters['nmpc_touchdown_weight'] = 0.
    stop_recovery = LaunchConfiguration('trot_stop_recovery', default='false').perform(context).lower()
    if stop_recovery not in ('true', 'false'):
        raise ValueError('trot_stop_recovery must be true or false')
    if stop_recovery == 'true':
        parameters.update({
            'stop_contact_transfer': True,
            'posture_recovery': True,
            'stop_height_recovery': True,
            'wbc_limit_trot_contact_reference': True,
            'wbc_max_contact_force_feedback_az_mps2': 2.0,
        })
    profile = LaunchConfiguration('control_profile', default='baseline').perform(context)
    profiles = runpy.run_path(str(Path(__file__).resolve().with_name('control_profiles.py')))
    profiles['apply_profile'](parameters, profile, real=True)
    task_file = LaunchConfiguration('task_file').perform(context)
    if task_file:
        task = Path(task_file).expanduser().resolve(strict=True)
        if not task.is_file():
            raise ValueError(f'NMPC task is not a regular file: {task}')
        parameters['task_file'] = str(task)
    return config, (previous_hz, previous_failures)


def _configure_controllers(context, common_file, real_file, canonical_urdf):
    config, (previous_hz, previous_failures) = merged_controller_config(
        context, common_file, real_file, canonical_urdf)
    parameters = config['nmpc_wbc_controller']['ros__parameters']
    # Keep the 93c59ae hardware profile even when the common simulation
    # configuration contains an experimental overlap objective.
    for key in ('wbc_handoff_preview_s', 'wbc_handoff_force_rate_weight',
                'wbc_handoff_torque_weight', 'wbc_handoff_curve_blend'):
        parameters.pop(key, None)
    manager = config['controller_manager']['ros__parameters']
    mpc_hz = float(parameters['mpc_frequency_hz'])
    phone = parameters['phone_gamepad']
    runtime = Path(tempfile.mkdtemp(prefix='custom_dog_real_'))
    atexit.register(shutil.rmtree, runtime, ignore_errors=True)
    path = runtime / 'controllers.yaml'
    contents = yaml.safe_dump(config, sort_keys=False)
    path.write_text(contents)
    # Keep the exact merged parameters beside the diagnostics after the
    # temporary launch file is removed, including explicit timing candidates.
    snapshot = Path(launch_config.log_dir) / 'real-controllers.yaml'
    snapshot.write_text(contents)
    timing_message = (
        f'Real control timing: {previous_hz} -> {manager["update_rate"]} Hz; '
        f'WBC failure cycles {previous_failures} -> '
        f'{parameters["max_consecutive_wbc_failures"]}; '
        f'NMPC {mpc_hz:g} Hz; policy age limit {2.0 / mpc_hz:g} s; '
        f'Raibert placement {parameters.get("raibert_foot_placement", False)}; '
        f'NMPC touchdown weight {parameters.get("nmpc_touchdown_weight", 0.):g}; '
        + ('phone input only (/phone_joy), startup alignment disabled; ' if phone else '')
        + ('candidate, requires standing validation; ' if manager['update_rate'] != previous_hz else '')
        + f'parameters saved to {snapshot}')
    return [LogInfo(msg=timing_message),
            SetLaunchConfiguration('real_controllers_file', str(path)),
            SetLaunchConfiguration('real_startup_alignment_enabled', 'false' if phone else
                                   LaunchConfiguration('startup_alignment_enabled', default='false')),
            SetLaunchConfiguration('real_motor_pd_signed_budget',
                'true' if float(parameters.get('motor_pd_budget_horizon_s', 0.0)) > 0.0 else 'false')]


def _configure_cycle_trace(context):
    requested = LaunchConfiguration('cycle_trace').perform(context).lower()
    if requested not in ('true', 'false', '1', '0'):
        raise ValueError('cycle_trace must be true or false')
    directory = ''
    if requested in ('true', '1'):
        path = Path(launch_config.log_dir) / 'cycle-trace'
        # A reused/non-directory path must never redirect trace output. Native
        # writers additionally use O_NOFOLLOW and O_EXCL for every file.
        try:
            path.mkdir(mode=0o700)
            directory = str(path)
            retention = runpy.run_path(str(Path(__file__).resolve().with_name('trace_retention.py')))
            retention['prepare'](path)
            atexit.register(retention['finish'], path)
        except OSError as error:
            return [SetLaunchConfiguration('cycle_trace_directory', ''),
                    LogInfo(msg=f'Cycle trace disabled: cannot create {path}: {error}')]
    return [SetLaunchConfiguration('cycle_trace_directory', directory),
            LogInfo(msg=(f'Cycle trace: {directory}; each stream keeps first + newest 3 x 64 MiB, '
                         'background writer; packets are host send attempts, not measured torque'
                         if directory else 'Cycle trace disabled'))]


def generate_launch_description():
    package_share = get_package_share_directory('custom_dog_control')
    description_share = get_package_share_directory('custom_dog_description')
    controllers = os.path.join(package_share, 'config', 'controllers.yaml')
    real_override = os.path.join(
        package_share, 'config', 'real_controller.yaml')
    xacro_file = os.path.join(
        package_share, 'urdf', 'custom_dog.ros2_control.xacro')
    canonical_urdf = os.path.join(
        description_share, 'urdf', 'custom_dog.urdf')

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' hardware_mode:=real',
            ' motor_pd_signed_budget:=', LaunchConfiguration('real_motor_pd_signed_budget'),
            ' description_urdf:=', canonical_urdf,
            ' startup_alignment_enabled:=',
            LaunchConfiguration('real_startup_alignment_enabled'),
            ' physical_estop_verified:=',
            LaunchConfiguration('physical_estop_verified'),
            ' require_physical_estop_confirmation:=',
            LaunchConfiguration('require_physical_estop_confirmation'),
            ' fr_port:=', LaunchConfiguration('fr_port'),
            ' fl_port:=', LaunchConfiguration('fl_port'),
            ' rr_port:=', LaunchConfiguration('rr_port'),
            ' rl_port:=', LaunchConfiguration('rl_port'),
            ' motor_directions:="', LaunchConfiguration('motor_directions'), '"',
            ' parallel_leg_io:=', LaunchConfiguration('parallel_leg_io'),
            ' calibration_hip_deg:=',
            LaunchConfiguration('calibration_hip_deg'),
            ' calibration_thigh_deg:=',
            LaunchConfiguration('calibration_thigh_deg'),
            ' calibration_calf_deg:=',
            LaunchConfiguration('calibration_calf_deg'),
        ]),
        value_type=str,
    )

    controller_prefix = _controller_prefix()
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        prefix=controller_prefix,
        parameters=[
            LaunchConfiguration('real_controllers_file'),
            {'robot_description': robot_description},
        ],
        additional_env={'CUSTOM_DOG_IO_FIRST': _io_first_enabled(controller_prefix),
                        'CUSTOM_DOG_CYCLE_TRACE_DIR': LaunchConfiguration('cycle_trace_directory'),
                        'CUSTOM_DOG_WBC_REPLAY': LaunchConfiguration('wbc_replay')},
        output='both',
    )
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='both',
    )
    imu = Node(
        package='fdilink_ahrs',
        executable='ahrs_driver_node',
        name='ahrs_driver',
        condition=IfCondition(LaunchConfiguration('start_imu')),
        parameters=[{
            'if_debug_': False,
            'serial_port_': LaunchConfiguration('imu_port'),
            'serial_baud_': ParameterValue(
                LaunchConfiguration('imu_baud'), value_type=int),
            'imu_topic': '/imu',
            'imu_frame_id_': 'base',
            'device_type_': 1,
        }],
        output='both',
    )
    load_controllers = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    '--controller-manager-timeout', '1200',
                    '--service-call-timeout', '1200',
                ],
                output='both',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                # A new URDF/task fingerprint compiles CppAD libraries during
                # configure. On ARM64 this can take several minutes; the
                # spawner must not abandon activation after its default 10 s.
                arguments=[
                    'nmpc_wbc_controller',
                    '--controller-manager-timeout', '1200',
                    '--service-call-timeout', '1200',
                ],
                output='both',
            ),
        ],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(
            package_share, 'rviz', 'custom_dog_real.rviz')],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='both',
    )
    diagnostics_recorder = Node(
        package='custom_dog_control',
        executable='record_control_diagnostics.py',
        condition=IfCondition(LaunchConfiguration('record_diagnostics')),
        parameters=[{'output_file': os.path.join(
            launch_config.log_dir, 'control-diagnostics.jsonl')}],
        output='both',
    )
    bag_recorder = ExecuteProcess(
        cmd=[
            os.path.join(get_package_prefix('custom_dog_control'), 'lib',
                         'custom_dog_control', 'record_latest_rosbag.py'),
            '--output-dir', LaunchConfiguration('bag_directory'),
            '--qos-profile-overrides-path',
            os.path.join(package_share, 'config', 'rosbag_qos.yaml'),
        ],
        condition=IfCondition(LaunchConfiguration('record_bag')),
        # Allow the recorder to flush SQLite and rebuild metadata after pruning.
        sigterm_timeout='30',
        sigkill_timeout='10',
        output='both',
    )

    return LaunchDescription([
        # Keep SDK stdout and ROS/Python diagnostics in launch.log as well as
        # the desktop terminal; a screen-only launch loses the failure context.
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
        SetEnvironmentVariable('PYTHONUNBUFFERED', '1'),
        DeclareLaunchArgument(
            'compact_terminal', default_value='false',
            description='Show key startup, mode and fault messages on screen; keep the full launch log'),
        OpaqueFunction(function=_configure_terminal),
        DeclareLaunchArgument(
            'physical_estop_verified', default_value='false'),
        DeclareLaunchArgument(
            'require_physical_estop_confirmation', default_value='true',
            description='Require manual confirmation before activation; not an E-stop input'),
        DeclareLaunchArgument('wbc_replay', default_value='0', choices=['0', '1'],
                              description='Capture complete WBC inputs when cycle_trace is enabled'),
        DeclareLaunchArgument('control_profile', default_value='baseline',
                              choices=['baseline', 'load_transfer', 'wbc_smooth', 'compliant', 'optimized']),
        DeclareLaunchArgument('task_file', default_value=''),
        DeclareLaunchArgument('nmpc_touchdown_weight', default_value='',
                              description='NMPC touchdown lateral weight. Fore-aft uses half. Zero disables.'),
        DeclareLaunchArgument(
            'raibert_foot_placement', default_value='', choices=['', 'true', 'false'],
            description='Override nominal-relative swing placement. Empty inherits the merged hardware configuration'),
        DeclareLaunchArgument(
            'trot_stop_recovery', default_value='false',
            description='Enable early descent, verified contact transfer, load balancing and height recovery at stop'),
        DeclareLaunchArgument(
            'cycle_trace', default_value='true',
            description='Record bounded per-update controller and final SDK packets in this ROS log directory'),
        OpaqueFunction(function=_configure_cycle_trace),
        DeclareLaunchArgument(
            'control_frequency_hz', default_value='',
            description='Explicit positive-integer control-rate candidate; empty inherits YAML. '
                        'Lower rates tighten WBC failure cycles; requires standing validation.'),
        DeclareLaunchArgument('startup_alignment_enabled', default_value='false'),
        DeclareLaunchArgument('fr_port', default_value='/dev/ttyS3'),
        DeclareLaunchArgument('fl_port', default_value='/dev/ttyS4'),
        DeclareLaunchArgument('rr_port', default_value='/dev/ttyS7'),
        DeclareLaunchArgument('rl_port', default_value='/dev/ttyS8'),
        DeclareLaunchArgument(
            'motor_directions',
            default_value='1 -1 1 1 1 -1 -1 -1 1 -1 1 -1',
            description='URDF signs, FR/FL/RR/RL hip/thigh/calf; verify by hand'),
        DeclareLaunchArgument('parallel_leg_io', default_value='true'),
        DeclareLaunchArgument('calibration_hip_deg', default_value='0.0'),
        DeclareLaunchArgument('calibration_thigh_deg', default_value='71.8'),
        DeclareLaunchArgument('calibration_calf_deg', default_value='-161.8'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('imu_baud', default_value='921600'),
        DeclareLaunchArgument('joy_event_path', default_value='auto'),
        DeclareLaunchArgument('start_imu', default_value='true'),
        DeclareLaunchArgument('joy_source', default_value='event', choices=['event', 'phone'],
                              description='phone uses only /phone_joy and disables startup alignment'),
        DeclareLaunchArgument('phone_transport', default_value='ble', choices=['ble', 'lan', 'both'],
                              description='Transport for joy_source=phone. Both share one control session'),
        DeclareLaunchArgument('phone_lan_host', default_value='',
                              description='Explicit private IPv4 bind address for lan or both'),
        DeclareLaunchArgument('phone_lan_port', default_value='8443',
                              description='HTTPS/WSS port for lan or both'),
        DeclareLaunchArgument('start_joy', default_value='true',
                              description='Start event2joy when joy_source is event'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument(
            'record_diagnostics', default_value='true',
            description='Save controller diagnostics beside launch.log'),
        DeclareLaunchArgument(
            'record_bag', default_value='true',
            description='Keep the three newest automatic recordings, each with bounded splits'),
        DeclareLaunchArgument(
            'bag_directory',
            default_value=os.environ.get(
                'CUSTOM_DOG_ROSBAG_DIR',
                os.path.expanduser('~/.ros/custom_dog/rosbag/latest')),
            description='Absolute path ending in latest. Reserves siblings previous-1, previous-2, interrupted and .recording'),
        OpaqueFunction(
            function=_configure_controllers,
            args=[controllers, real_override, canonical_urdf]),
        OpaqueFunction(function=_gamepad_nodes),
        bag_recorder,
        control_node,
        state_publisher,
        imu,
        diagnostics_recorder,
        load_controllers,
        rviz,
    ])
