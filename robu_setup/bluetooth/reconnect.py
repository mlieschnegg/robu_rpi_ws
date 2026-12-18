#!/usr/bin/python3
"""Recover HID for the configured, trusted and bonded AceGamer only."""

import json
import logging
from pathlib import Path
import re


MANIFEST = Path('/usr/local/share/acegamer-bluetooth/manifest.json')


def read_address(path=MANIFEST):
    address = json.loads(path.read_text())['controller_address'].upper()
    if not re.fullmatch(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}', address):
        raise ValueError('Invalid controller address in manifest')
    return address


def has_input_device(address, sys_input=Path('/sys/class/input')):
    """An existing joystick needs no additional ConnectProfile call."""
    for device in sys_input.glob('js*/device/uniq'):
        try:
            if device.read_text().strip().upper() == address:
                return True
        except OSError:
            continue
    return False


def main():
    import dbus
    from dbus.mainloop.glib import DBusGMainLoop
    from gi.repository import GLib

    address = read_address()
    device_interface = 'org.bluez.Device1'
    properties_interface = 'org.freedesktop.DBus.Properties'
    DBusGMainLoop(set_as_default=True)
    logging.basicConfig(level=logging.INFO, format='%(message)s')
    bus = dbus.SystemBus()
    pending, inflight = {}, {}

    def matches(path):
        return (str(path).startswith('/org/bluez/')
                and str(path).endswith('/dev_' + address.replace(':', '_')))

    def cancel(path):
        source = pending.pop(path, None)
        if source is not None:
            GLib.source_remove(source)

    def finished(path, token, error=None):
        # A reply from an old connection must not clear a newer request.
        if inflight.get(path) is not token:
            return
        inflight.pop(path, None)
        if error is None:
            logging.info('AceGamer HID profile connected')
        else:
            logging.warning('AceGamer HID connection failed: %s', error)

    def connect_profile(path):
        pending.pop(path, None)
        if path in inflight or has_input_device(address):
            return GLib.SOURCE_REMOVE
        token = object()
        try:
            dev = bus.get_object('org.bluez', path)
            props = dbus.Interface(dev, properties_interface).GetAll(device_interface)
            if not (props.get('Connected') and props.get('Bonded')
                    and props.get('Trusted') and not props.get('Blocked')):
                return GLib.SOURCE_REMOVE
            inflight[path] = token
            logging.info('Recovering AceGamer HID profile')
            dbus.Interface(dev, device_interface).ConnectProfile(
                '00001124-0000-1000-8000-00805f9b34fb', timeout=15,
                reply_handler=lambda: finished(path, token),
                error_handler=lambda err: finished(path, token, err))
        except dbus.DBusException as err:
            finished(path, token, err)
        return GLib.SOURCE_REMOVE

    def schedule(path):
        cancel(path)
        pending[path] = GLib.timeout_add(350, connect_profile, path)

    def changed(interface, props, invalidated, path=None):
        if interface != device_interface or not matches(path):
            return
        if 'Connected' in props:
            if props['Connected']:
                schedule(path)
            else:
                cancel(path)
                inflight.pop(path, None)
                logging.info('AceGamer disconnected')

    def added(path, interfaces):
        if matches(path) and interfaces.get(device_interface, {}).get('Connected'):
            schedule(path)

    def discover():
        try:
            objects = dbus.Interface(bus.get_object('org.bluez', '/'),
                'org.freedesktop.DBus.ObjectManager').GetManagedObjects()
            for path, interfaces in objects.items():
                added(path, interfaces)
        except dbus.DBusException as err:
            logging.warning('BlueZ discovery unavailable: %s', err)
        return GLib.SOURCE_REMOVE

    def owner_changed(name, old, new):
        for path in list(pending):
            cancel(path)
        inflight.clear()
        if new:
            GLib.timeout_add(500, discover)

    bus.add_signal_receiver(changed, signal_name='PropertiesChanged',
        dbus_interface=properties_interface, path_keyword='path', bus_name='org.bluez')
    bus.add_signal_receiver(added, signal_name='InterfacesAdded',
        dbus_interface='org.freedesktop.DBus.ObjectManager', bus_name='org.bluez')
    bus.add_signal_receiver(owner_changed, signal_name='NameOwnerChanged',
        dbus_interface='org.freedesktop.DBus', arg0='org.bluez')
    GLib.idle_add(discover)
    logging.info('Waiting for trusted AceGamer %s', address)
    GLib.MainLoop().run()


if __name__ == '__main__':
    main()
