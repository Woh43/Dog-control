"""Reduce a controller DiagnosticArray to the numeric DogPad log fields.

The first (latched) FAULT and live warnings can describe different joints.
Only the live motor mask describes *current* communication loss. Bit 0 is
FR hip and bit 11 is RL calf. No raw ROS strings are sent to the phone.
"""
from functools import lru_cache
import json
import re


STATUS = 'custom_dog_control/nmpc_wbc'
ORDER = 'FR,FL,RR,RL; each hip,thigh,calf'
_CLEAR = (0, 0, 0)
_INDICES = {str(i) for i in range(12)}
# Extract only the fields needed below. The controller also publishes more
# than 200 other entries, including long joint and solver state arrays.
_FIELDS = frozenset({
    'mode', 'controller_fault_reason', 'joint_array_order', 'communication_ok',
    'io_last_event', 'io_event_joint', 'io_motor_error', 'joint_feedback_valid',
    'startup_alignment_phase', 'startup_alignment', 'imu_valid', 'estimate_valid',
    'mpc_solver_healthy', 'attitude_stop_requested', 'motion_height_stop_requested',
    'attitude_slowdown', 'wbc_consecutive_failures',
})

# Stable wire IDs shared by BLE, LAN and the Chinese messages in the client.
# IDs 1..8 are reserved for motor communications. Recovered events do not
# identify a currently failing motor.
_IO_CODES = {
    'deadline_exceeded': 2, 'no_response': 3, 'partial_response': 4,
    'invalid_frame': 5, 'motor_error': 6, 'transport_error': 7, 'retry_no_response': 8,
}
_FAULT_CODES = {
    'NMPC solver failure': 11, 'NMPC policy stale or invalid': 12,
    'WBC consecutive failures': 13, 'WBC failed': 13,
    'base attitude limit': 14, 'base horizontal speed limit': 15,
    'joint position limit': 16, 'joint velocity limit': 17, 'joint effort limit': 18,
    'motor over-temperature': 19, 'physical emergency stop': 20,
    'software emergency stop': 21, 'Software emergency stop': 21,
    'Stand-up timed out': 22, 'Lie-down blocked': 23,
    'Startup alignment aborted': 24,
    'Invalid host total-torque command': 25, 'Invalid delay-aware motor-PD': 25,
    'Invalid sampled Trot motor-PD': 25,
    'Invalid host stance handoff': 29, 'Missing host stance handoff': 29,
    'invalid motor state': 30, 'non-finite joint state': 30,
}


def _joint_bit(index):
    return 1 << int(index) if index in _INDICES else 0


def _invalid_mask(values):
    """Accept only explicit zero validity bits in the known twelve-axis order."""
    if values.get('joint_array_order') != ORDER:
        return 0
    raw = values.get('joint_feedback_valid', '')
    if not raw or len(raw) > 256:
        return 0
    return _invalid_bits(raw)


@lru_cache(maxsize=1)
def _invalid_bits(raw):
    try:
        bits = json.loads(raw)
    except ValueError:
        return 0
    if not isinstance(bits, list) or len(bits) != 12:
        return 0
    return sum(1 << i for i, bit in enumerate(bits) if type(bit) in (int, float) and bit == 0)


def _communication(fields, mask):
    code = _IO_CODES.get(fields.get('io_last_event'), 1)
    joint = _joint_bit(fields.get('io_event_joint')) if code != 1 else 0
    if mask and joint and not joint & mask:
        # A retained event for a different joint cannot explain this sample.
        return 1, mask, 0
    raw = fields.get('io_motor_error', '')
    error = int(raw) if code == 6 and re.fullmatch('[0-9]{1,3}', raw) else 0
    return code, mask or joint, error if error <= 255 else 0


# A latched fault repeats the same reason for minutes. Cache only this
# immutable parse result, never the live warning or its receipt time.
@lru_cache(maxsize=1)
def _fault(reason):
    """Decode only the snapshot captured at the transition into FAULT."""
    first, *details = reason.split(';')
    first = first.strip().removeprefix('Safety fault: ')
    if first in ('State estimate invalid: motor communication is invalid',
                 'motor communication failure'):
        mask = 0
        fields = {}
        for item in details:
            key, _, value = item.strip().partition('=')
            if key == 'invalid_joint':
                mask |= _joint_bit(value.partition(',')[0])
            elif key.startswith('io_'):
                fields.setdefault(key, value)
        return _communication(fields, mask)
    if first.startswith(('IMU ', 'Invalid IMU ', 'State estimate invalid: IMU ',
                         'State estimate invalid: Invalid IMU ')):
        return 9, 0, 0
    if first.startswith('State estimate invalid') or first == 'invalid horizontal speed':
        return 10, 0, 0
    for prefix, code in _FAULT_CODES.items():
        if first.startswith(prefix):
            index = re.search(r'\bindex=(\d+)\b', first) if code in (16, 17, 18) else None
            return code, _joint_bit(index.group(1)) if index else 0, 0
    return 31, 0, 0


def _warning(values, message):
    # LastIoEvent persists across healthy SDK cycles. Neither that event nor
    # the cumulative failure counter on its own indicates a live outage.
    if values.get('communication_ok') == 'false':
        return _communication(values, _invalid_mask(values))
    if (values.get('startup_alignment_phase') == 'aborted_restart_required'
            or values.get('startup_alignment') == '6'
            or message.startswith('Startup alignment aborted')):
        return 24, 0, 0
    # FAULT deliberately invalidates estimation and policies. Do not report
    # the resulting state as an additional solver or IMU failure.
    if values.get('mode') not in ('STAND_UP', 'MPC_STANCE', 'MPC_TROT', 'LIE_DOWN', 'STAND_RECOVERY'):
        return _CLEAR
    for key, flag, code in (
        ('imu_valid', 'false', 9), ('estimate_valid', 'false', 10),
        ('mpc_solver_healthy', 'false', 11), ('attitude_stop_requested', 'true', 27),
        ('motion_height_stop_requested', 'true', 28), ('attitude_slowdown', 'true', 26),
    ):
        if values.get(key) == flag:
            return code, 0, 0
    if values['mode'] in ('MPC_STANCE', 'MPC_TROT') and re.fullmatch(
            '[1-9][0-9]*', values.get('wbc_consecutive_failures', '')):
        return 13, 0, 0
    return _CLEAR


def decode_diagnostics(msg):
    """Return one compact snapshot, or None for unrelated/ambiguous status."""
    matches = [s for s in msg.status if s.name == STATUS]
    if len(matches) != 1:
        return None
    status = matches[0]
    values = {key: kv.value for kv in status.values if (key := kv.key) in _FIELDS}
    if 'mode' not in values:
        return None
    message = getattr(status, 'message', '')
    fault, fault_mask, fault_error = _CLEAR
    if values['mode'] == 'FAULT':
        fault, fault_mask, fault_error = _fault(values.get('controller_fault_reason') or message)
    warning, motor_mask, motor_error = _warning(values, message)
    if values.get('joint_array_order', ORDER) != ORDER:
        # Never project another controller's numbering onto this robot.
        fault_mask = motor_mask = 0
    return dict(fault=fault, fault_mask=fault_mask, fault_error=fault_error,
                warning=warning, motor_mask=motor_mask, motor_error=motor_error)
