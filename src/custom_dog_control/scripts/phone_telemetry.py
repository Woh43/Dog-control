"""Read-only telemetry shared by the phone transports.

The controller publishes its estimated twist in the base frame on /odom.
The signs are forward, left, and rotation about body +z. Velocities are in
m/s and rad/s. Only an optional robot /battery_state can supply charge.
"""
import math
import struct
import threading
import time

from phone_diagnostics import STATUS, decode_diagnostics


MODES = ('PASSIVE', 'CALIBRATION', 'STAND_UP', 'MPC_STANCE', 'MPC_TROT', 'FAULT', 'LIE_DOWN', 'STAND_RECOVERY')
MAX_AGE_S = .50
BATTERY_MAX_AGE_S = 5.


def _max_age_s(key):
    return BATTERY_MAX_AGE_S if key == 'battery_pct' else MAX_AGE_S


def _stamp_ns(header):
    stamp = header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _speed(value):
    # Reserve the most negative code for unavailable or out-of-range values.
    if value is None or abs(value) > 32.767:
        return -32768
    return round(value * 1000)


class Telemetry:
    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._streams = {}

    def attach(self, node):
        """Call once on an existing node, whose executor must keep spinning."""
        from nav_msgs.msg import Odometry
        from diagnostic_msgs.msg import DiagnosticArray
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import BatteryState
        from std_msgs.msg import String

        # Volatile avoids displaying a latched mode from before this session.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Odometry, '/odom', self.on_odom, qos)
        node.create_subscription(BatteryState, '/battery_state', self.on_battery, qos)
        node.create_subscription(String, '/nmpc_wbc_controller/control_mode', self.on_mode, qos)
        node.create_subscription(DiagnosticArray, '/nmpc_wbc_controller/diagnostics',
                                 self.on_diagnostics, qos)

    def _store(self, key, value, stamp=None):
        with self._lock:
            now = self._clock()
            # Simulation timestamps and wall time need not share an epoch.
            # Use source stamps for order, monotonic receipt time for expiry.
            # A restarted simulator can rewind after this stream has expired.
            if stamp is not None:
                if not stamp:
                    return
                if key in self._streams:
                    received, previous, _ = self._streams[key]
                    if previous is not None and (
                            stamp == previous or (stamp < previous and now - received < _max_age_s(key))):
                        return
            if key == 'diag' and value['warning']:
                # A single ~100 ms warning can fall between 5 Hz BLE polls.
                # Retain its identity briefly for Logs, never as a live mask.
                self._streams['recent'] = (now, stamp, (value['warning'], value['motor_mask']))
            self._streams[key] = (now, stamp, value)

    def on_diagnostics(self, msg):
        diag = decode_diagnostics(msg)
        if diag is not None:
            status = next(s for s in msg.status if s.name == STATUS)
            target = {'gazebo': 'sim', 'custom_dog_rs485': 'real'}.get(getattr(status, 'hardware_id', ''))
            enabled = [v.value for v in status.values if v.key == 'trot_enabled']
            if target and len(enabled) == 1 and enabled[0] in ('true', 'false'):
                diag.update(target=target, trot_enabled=enabled[0] == 'true')
            self._store('diag', diag, _stamp_ns(msg.header))

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base':
            return
        twist = msg.twist.twist
        velocity = (twist.linear.x, twist.linear.y, twist.angular.z)
        self._store('twist', velocity if all(map(math.isfinite, velocity)) else None,
                    _stamp_ns(msg.header))

    def on_battery(self, msg):
        # BatteryState.percentage is a fraction. An invalid or absent report
        # must clear the display immediately, including a stale nonzero level.
        charge = msg.percentage
        if msg.present is not True or type(charge) not in (int, float) or not 0 <= charge <= 1:
            self._store('battery_pct', None)
            return
        # Some BMS drivers omit the optional timestamp. Receipt time then
        # bounds freshness as it does for the controller mode.
        stamp = _stamp_ns(msg.header) if hasattr(msg, 'header') else None
        self._store('battery_pct', int(charge * 100 + .5), stamp or None)

    def on_mode(self, msg):
        self._store('mode', msg.data if msg.data in MODES else None)

    def snapshot(self):
        with self._lock:
            now = self._clock()
            fresh = {key: value for key, (received, _, value) in self._streams.items()
                     if 0 <= now - received < _max_age_s(key)}
        vx, vy, wz = fresh.get('twist') or (None, None, None)
        state = dict(vx=vx, vy=vy, wz=wz, mode=fresh.get('mode'),
                     battery_pct=fresh.get('battery_pct'))
        if 'diag' in fresh:
            diag = state['diag'] = fresh['diag'].copy()
            if not diag['warning'] and 'recent' in fresh:
                diag['recent_warning'], diag['recent_mask'] = fresh['recent']
        return state

    def ble(self):
        """Fit in one 20-byte ATT payload even at the default LE MTU."""
        data = self.snapshot()
        mode = MODES.index(data['mode']) if data['mode'] is not None else 255
        speed = [_speed(data[k]) for k in ('vx', 'vy', 'wz')]
        charge = data['battery_pct']
        if 'diag' in data:
            # B3 uses the 11 spare bytes. 255 means no battery telemetry.
            d = data['diag']
            # B4 keeps all 12 joint bits. Upper bits of recent_mask encode
            # the target and the controller's Trot enable acknowledgement.
            target = {'sim': 1, 'real': 2}.get(d.get('target'), 0)
            flags = (target << 12) | (int(d.get('trot_enabled', False)) << 14)
            return struct.pack('<BB3hBBHBBHBBH', 0xB4 if target else 0xB3, mode, *speed,
                               charge if charge is not None else 255,
                               d['fault'], d['fault_mask'], d['fault_error'],
                               d['warning'], d['motor_mask'], d['motor_error'],
                               d.get('recent_warning', 0), d.get('recent_mask', 0) | flags)
        # B1 retains the old unavailable suffix. B2 uses byte 8 for 0..100%.
        version, percent = (0xB1, 0x80) if charge is None else (0xB2, charge)
        return struct.pack('<BB3hB', version, mode, *speed, percent) + b'\x80' * 11
