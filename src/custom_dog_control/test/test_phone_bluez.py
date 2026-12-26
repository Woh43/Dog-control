#!/usr/bin/env python3
"""Optional BlueZ integration check. Uses only a temporary D-Bus session, no ROS or hardware."""
import importlib.util
import multiprocessing
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import phone_gamepad as pad

ADAPTER = '/org/bluez/hci0'
ADDRESS = '12:34:56:78:9A:BC'
PHONE = ADAPTER + '/dev_' + ADDRESS.replace(':', '_')
OTHER = ADAPTER + '/dev_00_11_22_33_44_55'


def session():
    import dbus
    from dbus.mainloop.glib import DBusGMainLoop
    DBusGMainLoop(set_as_default=True)
    return dbus.SessionBus(private=True)


def bridge(events):
    gate = pad.PhoneSessions(lambda *joy: events.send(joy))
    pad.serve(session(), ADAPTER, gate, ADDRESS, pad.Telemetry())


def exercise(test):
    import dbus.service
    from gi.repository import GLib
    bus = session()
    test.assertEqual(set(bus.list_names()), {'org.freedesktop.DBus', bus.get_unique_name()})
    bluez = dbus.service.BusName(pad.BLUEZ, bus=bus, do_not_queue=True)
    loop = GLib.MainLoop()
    calls = []

    class Manager(dbus.service.Object):
        @dbus.service.method(pad.MANAGER, out_signature='a{oa{sa{sv}}}')
        def GetManagedObjects(self):
            return {
                ADAPTER: {pad.GATT: {}, pad.ADV: {}, 'org.bluez.Adapter1': {'Powered': True}},
                PHONE: {pad.DEVICE: dict(Connected=True, Paired=True, Address=ADDRESS)},
                OTHER: {pad.DEVICE: dict(Connected=True, Paired=True, Address='00:11:22:33:44:55')},
            }

    class Adapter(dbus.service.Object):
        @dbus.service.method(pad.GATT, in_signature='oa{sv}', sender_keyword='sender')
        def RegisterApplication(self, path, options, sender=None):
            calls.append((sender, path))

        @dbus.service.method(pad.ADV, in_signature='oa{sv}', sender_keyword='sender')
        def RegisterAdvertisement(self, path, options, sender=None):
            calls.append((sender, path))
            loop.quit()

    class Device(dbus.service.Object):
        @dbus.service.signal(pad.PROPERTIES, signature='sa{sv}as')
        def PropertiesChanged(self, interface, values, invalidated):
            pass

    manager, adapter, device = Manager(bluez, '/'), Adapter(bluez, ADAPTER), Device(bluez, PHONE)
    ctx = multiprocessing.get_context('spawn')
    events, sink = ctx.Pipe(duplex=False)
    worker = ctx.Process(target=bridge, args=(sink,), daemon=True)
    worker.start()
    try:
        GLib.timeout_add_seconds(4, loop.quit)
        loop.run()
        test.assertEqual([path for _, path in calls], [pad.ROOT, pad.ADV_PATH])
        owner = calls[0][0]
        test.assertEqual(owner, calls[1][0])
        app = bus.get_object(owner, pad.ROOT)
        objects = dbus.Interface(app, pad.MANAGER).GetManagedObjects(timeout=2)
        service = objects[pad.SVC_PATH]['org.bluez.GattService1']
        test.assertTrue(service['Primary'])
        test.assertEqual(service['UUID'], pad.SERVICE)
        iface = 'org.bluez.GattCharacteristic1'
        char = objects[pad.CHAR_PATH][iface]
        test.assertEqual((char['UUID'], char['Service']), (pad.CONTROL, pad.SVC_PATH))
        test.assertEqual(set(char['Flags']), {'write', 'encrypt-write', 'read', 'encrypt-read'})
        advert = bus.get_object(owner, pad.ADV_PATH)
        adv_iface = 'org.bluez.LEAdvertisement1'
        props = dbus.Interface(advert, pad.PROPERTIES).GetAll(adv_iface, timeout=2)
        test.assertEqual((props['Type'], props['LocalName']), ('peripheral', 'DogPad'))
        test.assertEqual(list(props['ServiceUUIDs']), [pad.SERVICE])

        control = dbus.Interface(bus.get_object(owner, pad.CHAR_PATH), iface)
        stranger = dbus.Interface(session().get_object(owner, pad.CHAR_PATH), iface)

        def write(seq, action=pad.NEUTRAL, x=0, *, target=control, device=PHONE, **options):
            data = struct.pack('BBBbbbB', 0xA1, seq, action, x, 0, 0, 0)
            target.WriteValue(dbus.ByteArray(data), dict(device=dbus.ObjectPath(device), **options),
                              timeout=2)

        def rejected(reason, *args, **kwargs):
            with test.assertRaises(dbus.DBusException) as error:
                write(*args, **kwargs)
            test.assertEqual(error.exception.get_dbus_name(), 'org.bluez.Error.' + reason)

        def expect(action=pad.NEUTRAL, x=0):
            test.assertTrue(events.poll(1), 'missing Joy output')
            test.assertEqual(events.recv(), pad.joy_state(action, x))

        def center_and_x():
            for seq in range(9):
                write(seq)
                expect()
                time.sleep(.05)
            write(9, pad.TROT)
            expect(pad.TROT)

        def arm():
            center_and_x()
            write(10, pad.TROT)
            expect(pad.TROT)
            write(11, pad.DRIVE, -40)
            expect(pad.DRIVE, -40)

        def read(target=control, device=PHONE):
            return bytes(target.ReadValue({'device': dbus.ObjectPath(device)}, timeout=2))

        with test.assertRaises(dbus.DBusException):
            read()  # No successful write yet.
        rejected('NotAuthorized', 0, target=stranger)
        rejected('NotAuthorized', 0, device=OTHER)
        device.PropertiesChanged(pad.DEVICE, {'Paired': False}, [])
        rejected('NotAuthorized', 0, pad.ESTOP)
        device.PropertiesChanged(pad.DEVICE, {'Paired': True}, [])
        rejected('Failed', 0, pad.DRIVE, 40)
        rejected('Failed', 0, offset=dbus.UInt16(1))
        rejected('Failed', 0, **{'prepare-authorize': True})
        test.assertFalse(events.poll())
        center_and_x()
        test.assertEqual(read(), pad.Telemetry().ble())
        with test.assertRaises(dbus.DBusException):
            read(stranger)
        with test.assertRaises(dbus.DBusException):
            read(device=OTHER)
        rejected('Failed', 10, pad.DRIVE, -40)
        expect()
        arm()
        rejected('NotAuthorized', 12, pad.ESTOP, target=stranger)
        rejected('NotAuthorized', 12, pad.ESTOP, device=OTHER)
        expect()  # GLib watchdog must emit one neutral without another write.
        test.assertFalse(events.poll(pad.TIMEOUT + .04))
        rejected('Failed', 12, pad.DRIVE, -40)
        arm()
        device.PropertiesChanged(pad.DEVICE, {'Connected': False}, [])
        rejected('NotAuthorized', 12, pad.DRIVE, -40)
        expect()
        device.PropertiesChanged(pad.DEVICE, {'Connected': True}, [])
        rejected('Failed', 12, pad.DRIVE, -40)
        write(91, pad.ESTOP)
        expect(pad.ESTOP)
        rejected('Failed', 92, pad.DRIVE, 40)
        expect()
        dbus.Interface(advert, adv_iface).Release(timeout=2)
        worker.join(2)
        test.assertEqual(worker.exitcode, 0)
    finally:
        if worker.is_alive():
            worker.terminate()
            worker.join(1)
        bus.close()


class BlueZTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which('dbus-run-session') and importlib.util.find_spec('dbus')
                         and importlib.util.find_spec('gi'), 'needs dbus-run-session, dbus and gi')
    def test_private_session(self):
        subprocess.run(['dbus-run-session', '--', sys.executable, __file__, '--isolated'],
                       check=True, timeout=15)


if __name__ == '__main__':
    if sys.argv[1:] == ['--isolated']:
        exercise(unittest.TestCase())
    else:
        unittest.main()
