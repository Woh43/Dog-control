"""Read-only evdev discovery shared by Run Dog and event2joy."""
from contextlib import closing
import sys

from evdev import InputDevice, ecodes, list_devices


def find_gamepad(*, xbox_only=False, warn=None):
    axes = {ecodes.ABS_X, ecodes.ABS_Y, ecodes.ABS_RX, ecodes.ABS_RY}
    buttons = {ecodes.BTN_A, ecodes.BTN_B, ecodes.BTN_X, ecodes.BTN_Y, ecodes.BTN_START}
    fallback = None
    for path in sorted(list_devices()):
        try:
            with closing(InputDevice(path)) as device:
                name = device.name or ''
                caps = device.capabilities(absinfo=False)
        except OSError as exc:
            if warn:
                warn(f'读取输入设备失败 path={path} error={exc}')
            continue
        if not axes.issubset(caps.get(ecodes.EV_ABS, ())) or not buttons.issubset(caps.get(ecodes.EV_KEY, ())):
            continue
        if any(tag in name.lower() for tag in ('xbox', 'x-box', '360 controller', 'x-input', 'microsoft controller')):
            return path
        if not xbox_only and fallback is None:
            fallback = path
    if fallback and warn:
        warn(f'未找到 Xbox 手柄，选择兼容手柄 {fallback}')
    return fallback


if __name__ == '__main__':
    print(find_gamepad(xbox_only=True, warn=lambda msg: print(msg, file=sys.stderr)) or '')
