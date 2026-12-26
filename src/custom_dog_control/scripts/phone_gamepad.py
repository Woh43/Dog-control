#!/usr/bin/env python3
"""BLE and HTTPS/WSS gateway for the backup pad. Only --publish imports ROS.

The BLE client has one acknowledged write in flight at a time. No worker
periodically republishes cached motion. A lost session emits neutral once.
"""
import argparse
import re
import signal
import struct
import sys
import threading
import time
from pathlib import Path

from phone_telemetry import Telemetry

SERVICE = '54574300-e653-4988-8b09-2b8024f21416'
CONTROL = '54574301-e653-4988-8b09-2b8024f21416'
TOPIC = '/phone_joy'
ADDRESS_FILE = Path.home() / '.config/custom_dog_control/phone.address'
NEUTRAL, START, STANCE, TROT, LIE, ESTOP, DRIVE = range(7)
BUTTON = {START: 7, STANCE: 0, TROT: 2, LIE: 1, ESTOP: 3}
TIMEOUT = .180
PAIRING_DWELL = .350


def joy_state(action, vx=0, vy=0, yaw=0):
    """Legacy event2joy snapshot. Dead zones and velocity limits stay in C++."""
    axes = [-vy / 100., -vx / 100., -1., -yaw / 100., 0., -1.]
    buttons = [0] * 10
    if action in BUTTON:
        buttons[BUTTON[action]] = 1
        if action != START:
            axes[2] = 1.
    return axes, buttons


class PhoneGate:
    def __init__(self, emit):
        self.emit = emit
        self.last = None
        self.armed = False

    def reset(self):
        active = self.last is not None
        self.last = None
        self.armed = False
        if active:
            self.emit(*joy_state(NEUTRAL))

    def expire(self, now):
        if self.last is not None and now - self.last >= TIMEOUT:
            self.reset()

    def feed(self, data, now):
        self.expire(now)
        if len(data) == 7:
            version, seq, action, vx, vy, yaw, reserved = struct.unpack('BBBbbbB', data)
            axes = max(abs(vx), abs(vy), abs(yaw))
            if (version == 0xA1 and reserved == 0 and action <= DRIVE and
                    axes <= 100 and (action == DRIVE or axes == 0)):
                if self._admit(now, seq, action):
                    self.last, self.seq, self.action = now, seq, action
                    self.emit(*joy_state(action, vx, vy, yaw))
                    return
        self.reset()
        raise ValueError('Invalid, stale or unarmed phone frame')

    def _admit(self, now, seq, action):
        # Software emergency stop from the authorized phone is always honored.
        if action == ESTOP:
            self.armed = False
            self.start = now
            return True
        if self.last is None:
            if seq != 0 or action != NEUTRAL:
                return False
            self.start = now
            return True
        if now < self.last or seq != (self.seq + 1) % 256:
            return False
        if action == DRIVE:
            return self.armed
        if action != NEUTRAL and (now - self.start < PAIRING_DWELL or
                                  self.action not in (NEUTRAL, action)):
            return False
        self.armed = action == TROT and self.action == TROT
        return True


class PhoneSessions:
    """One controlling session across both transports, including neutral dwell."""
    def __init__(self, emit):
        self.gate = PhoneGate(emit)
        self.owner = None
        self.lock = threading.Lock()

    def receive(self, session, data, now=None):
        with self.lock:
            now = time.monotonic() if now is None else now
            self.gate.expire(now)
            if self.gate.last is not None and self.owner != session:
                raise ValueError('Another phone link is active')
            self.gate.feed(data, now)
            self.owner = session

    def disconnect(self, session):
        with self.lock:
            if self.owner == session:
                self.gate.reset()
                self.owner = None

    def expire(self, now):
        with self.lock:
            self.gate.expire(now)
            if self.gate.last is None:
                self.owner = None

    # The BlueZ peripheral accepts one paired device. Its disconnect must
    # never reset the newer LAN session, even if the signal is delayed.
    def feed(self, data, now):
        self.receive('ble', data, now)

    def reset(self):
        self.disconnect('ble')


def saved_address():
    try:
        value = ADDRESS_FILE.read_text().strip().upper()
    except FileNotFoundError:
        value = ''
    if not re.fullmatch(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}', value):
        raise ValueError(f'Run --enroll first and save one paired phone address to {ADDRESS_FILE}')
    return value


def authorized(device, address):
    return (device.get('Connected') and device.get('Paired') and
            device.get('Address', '').upper() == address)


def ros_output(telemetry=None):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Joy
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('phone_gamepad')
    pub = node.create_publisher(Joy, TOPIC, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    if telemetry is not None:
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        telemetry.attach(node)
        executor.add_node(node)
        worker = threading.Thread(target=executor.spin, name='phone-telemetry', daemon=True)
        worker.start()

    def emit(axes, buttons):
        msg = Joy(axes=axes, buttons=buttons)
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)

    def close():
        if telemetry is not None:
            executor.shutdown()
            worker.join()
        node.destroy_node()
        rclpy.try_shutdown()

    return emit, close


BLUEZ = 'org.bluez'
DEVICE = BLUEZ + '.Device1'
PROPERTIES = 'org.freedesktop.DBus.Properties'
MANAGER = 'org.freedesktop.DBus.ObjectManager'
GATT = BLUEZ + '.GattManager1'
ADV = BLUEZ + '.LEAdvertisingManager1'
ROOT = '/org/customdog/pad'
SVC_PATH = ROOT + '/service0'
CHAR_PATH = SVC_PATH + '/char0'
ADV_PATH = '/org/customdog/advert'


def serve(bus, adapter, gate, address, telemetry=None, *, publishing=False):
    import dbus
    import dbus.service
    from gi.repository import GLib

    loop = GLib.MainLoop()
    owner = bus.get_name_owner(BLUEZ)
    peer = None
    devices = {}
    failure = []

    def quit_error(error):
        failure.append(str(error))
        loop.quit()

    def dropped(path):
        nonlocal peer
        if peer == path:
            peer = None
            gate.reset()

    def update(path, props, invalid=()):
        state = devices.setdefault(path, {})
        state.update(props)
        for key in invalid:
            state.pop(key, None)
        if not authorized(state, address):
            dropped(path)

    def changed(interface, props, invalid, path=None):
        if interface == DEVICE:
            update(path, props, invalid)

    def added(path, interfaces):
        if DEVICE in interfaces:
            update(path, interfaces[DEVICE])

    def removed(path, interfaces):
        if DEVICE in interfaces:
            devices.pop(path, None)
            dropped(path)

    bus.add_signal_receiver(changed, 'PropertiesChanged', PROPERTIES, owner,
                            arg0=DEVICE, path_keyword='path')
    bus.add_signal_receiver(added, 'InterfacesAdded', MANAGER, owner)
    bus.add_signal_receiver(removed, 'InterfacesRemoved', MANAGER, owner)
    bus.add_signal_receiver(lambda *_: quit_error('BlueZ restarted'), 'NameOwnerChanged',
                            'org.freedesktop.DBus', 'org.freedesktop.DBus', arg0=BLUEZ)
    objects = dbus.Interface(bus.get_object(owner, '/'), MANAGER).GetManagedObjects()
    for path, interfaces in objects.items():
        added(path, interfaces)
    if not {GATT, ADV}.issubset(objects.get(adapter, {})) or not objects[adapter][BLUEZ+'.Adapter1']['Powered']:
        raise ValueError(f'{adapter} must be powered with BLE peripheral / GATT advertising support')
    if address and not any(d.get('Paired') and d.get('Address', '').upper() == address
                           for path, d in devices.items() if path.startswith(adapter + '/')):
        raise ValueError('The configured phone must already be paired on this adapter')

    class NotAuthorized(dbus.DBusException):
        _dbus_error_name = 'org.bluez.Error.NotAuthorized'

    class BadFrame(dbus.DBusException):
        _dbus_error_name = 'org.bluez.Error.Failed'

    class Export(dbus.service.Object):
        def __init__(self, path, interface, properties):
            super().__init__(bus, path)
            self.interface, self.properties = interface, properties

        @dbus.service.method(PROPERTIES, in_signature='s', out_signature='a{sv}')
        def GetAll(self, interface):
            return self.properties if interface == self.interface else {}

    class Characteristic(Export):
        # An encrypted read exposes feedback only to the authorized peer.
        # Unscoped BLE notifications would also reach other subscribers.
        @dbus.service.method(BLUEZ+'.GattCharacteristic1', in_signature='a{sv}', out_signature='ay',
                             sender_keyword='sender')
        def ReadValue(self, options, sender=None):
            path = options.get('device', '')
            if (sender != owner or address is None or peer != path or
                    not authorized(devices.get(path, {}), address) or telemetry is None):
                raise NotAuthorized()
            return dbus.ByteArray(telemetry.ble()[int(options.get('offset', 0)):])

        @dbus.service.method(BLUEZ+'.GattCharacteristic1', in_signature='aya{sv}', out_signature='',
                             sender_keyword='sender')
        def WriteValue(self, value, options, sender=None):
            nonlocal peer
            path = options.get('device', '')
            device = devices.get(path, {})
            if sender != owner or not path.startswith(adapter + '/'):
                raise NotAuthorized()
            if address is None:
                # Enrollment is an isolated receiver. It cannot publish to ROS.
                if len(value) != 7 or value[0] != 0xA1 or any(value[2:]):
                    raise BadFrame('Only neutral frames are allowed during enrollment')
                if device.get('Paired') and device.get('Connected') and peer != path:
                    peer = path
                    print(f"Paired identity: {device['Address']} (verify before saving)", flush=True)
                return
            if not authorized(device, address) or peer not in (None, path):
                raise NotAuthorized()
            peer = path
            if options.get('offset', 0) or options.get('prepare-authorize', False):
                gate.reset()
                raise BadFrame()
            try:
                gate.feed(bytes(value), time.monotonic())
            except ValueError as error:
                raise BadFrame(str(error)) from error

    service = Export(SVC_PATH, BLUEZ+'.GattService1', {
        'UUID': SERVICE, 'Primary': dbus.Boolean(True)})
    control = Characteristic(CHAR_PATH, BLUEZ+'.GattCharacteristic1', {
        'UUID': CONTROL, 'Service': dbus.ObjectPath(SVC_PATH),
        'Flags': dbus.Array(['write', 'encrypt-write', 'read', 'encrypt-read'], signature='s')})

    class Application(dbus.service.Object):
        @dbus.service.method(MANAGER, out_signature='a{oa{sa{sv}}}')
        def GetManagedObjects(self):
            return {x.__dbus_object_path__: {x.interface: x.properties} for x in (service, control)}

    class Advertisement(Export):
        @dbus.service.method(BLUEZ+'.LEAdvertisement1', sender_keyword='sender')
        def Release(self, sender=None):
            if sender != owner:
                raise NotAuthorized()
            loop.quit()

    app = Application(bus, ROOT)
    advert = Advertisement(ADV_PATH, BLUEZ+'.LEAdvertisement1', {
        'Type': 'peripheral', 'ServiceUUIDs': dbus.Array([SERVICE], signature='s'),
        'LocalName': 'DogPad'})
    target = bus.get_object(owner, adapter)

    def ready():
        status = 'Enrollment only, ROS disabled.' if address is None else 'Monitor only, ROS disabled.'
        print('DogPad BLE ready. ' + (f'Publishing on {TOPIC}' if publishing else status), flush=True)

    def advertise():
        dbus.Interface(target, ADV).RegisterAdvertisement(
            ADV_PATH, {}, reply_handler=ready, error_handler=quit_error)

    def watchdog():
        gate.expire(time.monotonic())
        return True

    # Async registration allows BlueZ to introspect the local ObjectManager.
    dbus.Interface(target, GATT).RegisterApplication(
        ROOT, {}, reply_handler=advertise, error_handler=quit_error)
    GLib.timeout_add(10, watchdog)
    for sig in (signal.SIGINT, signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH, sig, loop.quit)
    try:
        loop.run()
    finally:
        gate.reset()
        # Closing the private bus connection withdraws both registrations.
        bus.close()
    if failure:
        raise RuntimeError(failure[0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--enroll', action='store_true', help='pairing only, no ROS or control output')
    mode.add_argument('--publish', action='store_true', help='publish authorized phone input and return telemetry')
    mode.add_argument('--monitor', action='store_true', help='print phone input without ROS')
    parser.add_argument('--adapter', default='hci0')
    parser.add_argument('--transport', choices=['ble', 'lan', 'both'], default='ble')
    parser.add_argument('--lan-host', help='Bind HTTPS only to this private IPv4 address')
    parser.add_argument('--lan-port', type=int, default=8443)
    # ros2 launch may append a node name and log settings.
    args = parser.parse_args(sys.argv[1:sys.argv.index('--ros-args') if '--ros-args' in sys.argv else None])
    if not re.fullmatch('hci[0-9]+', args.adapter):
        parser.error('invalid adapter')
    if args.enroll and args.transport != 'ble':
        parser.error('Enrollment is BLE only')
    use_ble, use_lan = args.transport != 'lan', args.transport != 'ble'
    if use_lan and not args.lan_host:
        parser.error('--lan-host is required for LAN')
    address = saved_address() if use_ble and not args.enroll else None
    if use_lan:
        from phone_lan import LanServer
    if use_ble:
        import dbus
        from dbus.mainloop.glib import DBusGMainLoop
        DBusGMainLoop(set_as_default=True)
        bus = dbus.SystemBus(private=True)
    telemetry = Telemetry()
    emit, close = ros_output(telemetry) if args.publish else (lambda a, b: print(a, b, flush=True), lambda: None)
    sessions = PhoneSessions(emit)
    server = None
    try:
        if use_lan:
            server = LanServer(args.lan_host, args.lan_port, sessions.receive, sessions.disconnect,
                               telemetry.snapshot).start()
            print(f'DogPad LAN ready at {server.url}  ' +
                  (f'Publishing on {TOPIC}' if args.publish else 'Monitor only, ROS disabled.'), flush=True)
        if use_ble:
            serve(bus, '/org/bluez/'+args.adapter, sessions, address, telemetry, publishing=args.publish)
        else:
            stop = threading.Event()
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, lambda *_: stop.set())
            while not stop.wait(.010):
                sessions.expire(time.monotonic())
    finally:
        if server is not None:
            server.stop()
        sessions.disconnect(sessions.owner)
        close()


if __name__ == '__main__':
    main()
