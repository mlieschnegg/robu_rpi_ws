#!/usr/bin/python3
"""Find a Wireless Controller, adopt its address, then trust, pair and connect."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from setup_bluetooth_controller import DOC, LIBEXEC, address, configure_target, installed_version


DEVICE = 'org.bluez.Device1'
PROPERTIES = 'org.freedesktop.DBus.Properties'
ADAPTER = 'org.bluez.Adapter1'


def matching_devices(objects, adapter, seen, name='Wireless Controller', mac=None):
    expected = ' '.join(name.casefold().split())
    matches = []
    for path, interfaces in objects.items():
        props = interfaces.get(DEVICE, {})
        actual = str(props.get('Name') or props.get('Alias') or '')
        if (str(props.get('Adapter')) != adapter
                or ' '.join(actual.casefold().split()) != expected
                or (path not in seen and not props.get('Connected'))):
            continue
        candidate_mac = address(str(props['Address']))
        if mac is None or candidate_mac == mac:
            matches.append({'path': str(path), 'address': candidate_mac, 'name': actual,
                            'rssi': props.get('RSSI')})
    return sorted(matches, key=lambda item: item['address'])


def choose_device(devices, interactive=False, prompt=input):
    if not devices:
        raise ValueError('Kein Wireless Controller gefunden. SHARE + HOME bis zum '
                         'schnellen Blinken halten und erneut starten.')
    if len(devices) == 1:
        return devices[0]
    for number, item in enumerate(devices, 1):
        print(f"  {number}: {item['address']}  {item['name']!r}  RSSI={item['rssi']}")
    if not interactive:
        raise ValueError('Mehrere passende Controller gefunden. Nur einen im Pairing-Modus '
                         'lassen oder --address MAC verwenden.')
    answer = prompt('Controller-Nummer (leer = abbrechen): ').strip()
    if not answer.isdecimal() or not 1 <= int(answer) <= len(devices):
        raise ValueError('Keine gültige Auswahl; kein Gerät wurde vertraut oder gekoppelt.')
    return devices[int(answer) - 1]


def scan_seconds(value):
    value = int(value)
    if not 5 <= value <= 120:
        raise ValueError('Scan-Dauer muss zwischen 5 und 120 Sekunden liegen')
    return value


def ensure_setup(run=subprocess.run):
    manifest = json.loads((DOC / 'manifest.json').read_text())
    if (manifest.get('address_config') != 'runtime-file-v1'
            or manifest.get('package_version') != installed_version()):
        raise ValueError('Zuerst die aktuelle bluetooth_setup.sh ausführen und danach '
                         'dieses Pairing-Skript erneut starten.')
    # rpi_setup.sh defers activation until reboot. Activate a newly installed
    # executable before discovery, so pairing never uses an old running build.
    run(['systemctl', 'start', 'bluetooth.service'], check=True)
    pid = subprocess.check_output(
        ['systemctl', 'show', 'bluetooth.service', '-p', 'MainPID', '--value'], text=True).strip()
    if not pid.isdecimal() or pid == '0':
        raise ValueError('Bluetooth-Dienst läuft nicht')
    selected = subprocess.check_output([str(LIBEXEC / 'bluetoothd-select'), '--print-binary'],
                                       text=True).strip()
    if selected != str(LIBEXEC / 'bluetoothd'):
        raise ValueError('Angepasste BlueZ-Version ist ungültig; bluetooth_setup.sh erneut ausführen')
    if not os.path.samefile(f'/proc/{pid}/exe', LIBEXEC / 'bluetoothd'):
        print('Aktiviere die installierte BlueZ-Version (Bluetooth wird kurz getrennt).', flush=True)
        run(['systemctl', 'restart', 'bluetooth.service'], check=True)
    run(['systemctl', 'start', 'acegamer-reconnect.service'], check=True)


def pair_device(client, device, configure=configure_target):
    path, mac = device['path'], device['address']
    old = client.properties(path)
    with client.agent(path):
        client.trust(path, True)
        try:
            if not old.get('Paired'):
                client.pair(path)
        except (Exception, KeyboardInterrupt):
            if not old.get('Trusted'):
                client.trust(path, False)
            raise
        # A newly found address also drives the workaround, helper and udev rule.
        configure(mac)
        if not client.input_ready(mac):
            try:
                client.connect(path)
            except Exception as err:
                if (not client.input_ready(mac)
                        and getattr(err, 'get_dbus_name', lambda: '')()
                        not in ('org.bluez.Error.InProgress', 'org.bluez.Error.AlreadyConnected')):
                    raise
        if not client.wait_for_input(mac, 25):
            raise ValueError('Controller gekoppelt, aber kein Joystick verfügbar. '
                             'Mit HOME aus-/einschalten und erneut testen; siehe '
                             'journalctl -u acegamer-reconnect -b.')
        props = client.properties(path)
        if not all(props.get(key) for key in ('Paired', 'Bonded', 'Trusted', 'Connected')):
            raise ValueError('Bluetooth-Status nach dem Verbinden unvollständig')
    print(f'Erfolgreich: {device["name"]} ({mac}) gekoppelt, vertraut und verbunden.\n'
          'Linux-Joystick verfügbar. Ab jetzt genügt HOME zum Wiederverbinden.')


class BlueZClient:
    def __init__(self):
        import dbus
        from dbus.mainloop.glib import DBusGMainLoop
        from gi.repository import GLib
        self.dbus, self.GLib = dbus, GLib
        DBusGMainLoop(set_as_default=True)
        self.bus = dbus.SystemBus()

    def interface(self, path, interface):
        return self.dbus.Interface(self.bus.get_object('org.bluez', path), interface)

    def objects(self):
        return self.interface('/', 'org.freedesktop.DBus.ObjectManager').GetManagedObjects()

    def properties(self, path):
        return self.interface(path, PROPERTIES).GetAll(DEVICE)

    def pause(self, seconds):
        loop = self.GLib.MainLoop()
        self.GLib.timeout_add(max(1, int(seconds * 1000)), lambda: loop.quit())
        loop.run()

    def scan(self, seconds, adapter_name=None, name='Wireless Controller', mac=None):
        adapters = [str(path) for path, obj in self.objects().items() if ADAPTER in obj]
        if adapter_name:
            adapters = [p for p in adapters if p.rsplit('/', 1)[-1] == adapter_name]
        if len(adapters) != 1:
            raise ValueError('Kein eindeutiger Bluetooth-Adapter. Adapter prüfen bzw. '
                             '--adapter hci0 verwenden.')
        adapter = adapters[0]
        self.interface(adapter, PROPERTIES).Set(ADAPTER, 'Powered', self.dbus.Boolean(True))
        seen = set()

        def changed(interface, props, invalidated, path=None):
            if interface == DEVICE and ('RSSI' in props or 'Name' in props):
                seen.add(str(path))

        def added(path, interfaces):
            if DEVICE in interfaces:
                seen.add(str(path))

        signals = [self.bus.add_signal_receiver(changed, signal_name='PropertiesChanged',
                   dbus_interface=PROPERTIES, path_keyword='path', bus_name='org.bluez'),
                   self.bus.add_signal_receiver(added, signal_name='InterfacesAdded',
                   dbus_interface='org.freedesktop.DBus.ObjectManager', bus_name='org.bluez')]
        scan = self.interface(adapter, ADAPTER)
        started = False
        try:
            scan.SetDiscoveryFilter(self.dbus.Dictionary({'Transport': 'bredr'}, signature='sv'))
            scan.StartDiscovery()
            started = True
            print(f'Suche {name!r} für {seconds} Sekunden. Controller mit SHARE + HOME '
                  'zum schnellen Blinken bringen.', flush=True)
            self.pause(seconds)
            return matching_devices(self.objects(), adapter, seen, name, mac)
        finally:
            if started:
                try:
                    scan.StopDiscovery()
                except self.dbus.DBusException:
                    pass
            for signal in signals:
                signal.remove()

    @contextmanager
    def agent(self, selected_path):
        import dbus.service
        dbus_module = self.dbus

        class Rejected(dbus_module.DBusException):
            _dbus_error_name = 'org.bluez.Error.Rejected'

        class Agent(dbus.service.Object):
            def check(self, device):
                if str(device) != selected_path:
                    raise Rejected('Agent only authorizes the selected controller')

            @dbus.service.method('org.bluez.Agent1', in_signature='', out_signature='')
            def Release(self):
                pass

            @dbus.service.method('org.bluez.Agent1', in_signature='', out_signature='')
            def Cancel(self):
                pass

            @dbus.service.method('org.bluez.Agent1', in_signature='ou', out_signature='')
            def RequestConfirmation(self, device, passkey):
                self.check(device)

            @dbus.service.method('org.bluez.Agent1', in_signature='o', out_signature='')
            def RequestAuthorization(self, device):
                self.check(device)

            @dbus.service.method('org.bluez.Agent1', in_signature='os', out_signature='')
            def AuthorizeService(self, device, uuid):
                self.check(device)

            @dbus.service.method('org.bluez.Agent1', in_signature='o', out_signature='s')
            def RequestPinCode(self, device):
                raise Rejected('Controller requires a PIN; use bluetoothctl for this model')

            @dbus.service.method('org.bluez.Agent1', in_signature='o', out_signature='u')
            def RequestPasskey(self, device):
                raise Rejected('Controller requires a passkey; use bluetoothctl for this model')

        agent_path = '/org/robu/ControllerPairingAgent'
        agent = Agent(self.bus, agent_path)
        manager = self.interface('/org/bluez', 'org.bluez.AgentManager1')
        registered = False
        try:
            # The initiating application's agent is sufficient; do not replace
            # the default agent used by unrelated applications.
            manager.RegisterAgent(agent_path, 'NoInputNoOutput')
            registered = True
            yield
        finally:
            if registered:
                try:
                    manager.UnregisterAgent(agent_path)
                except self.dbus.DBusException:
                    pass
            agent.remove_from_connection()

    def await_call(self, method, timeout):
        loop, errors = self.GLib.MainLoop(), []

        def done(*args):
            loop.quit()

        def failed(error):
            errors.append(error)
            loop.quit()

        method(reply_handler=done, error_handler=failed, timeout=timeout)
        loop.run()
        if errors:
            raise errors[0]

    def trust(self, path, value):
        self.interface(path, PROPERTIES).Set(DEVICE, 'Trusted', self.dbus.Boolean(value))

    def pair(self, path):
        try:
            self.await_call(self.interface(path, DEVICE).Pair, 60)
        except (Exception, KeyboardInterrupt):
            try:
                self.interface(path, DEVICE).CancelPairing()
            except self.dbus.DBusException:
                pass
            raise

    def connect(self, path):
        self.await_call(self.interface(path, DEVICE).Connect, 12)

    @staticmethod
    def input_ready(mac):
        for path in Path('/sys/class/input').glob('js*/device/uniq'):
            try:
                if path.read_text().strip().upper() == mac:
                    return True
            except OSError:
                continue
        return False

    def wait_for_input(self, mac, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.input_ready(mac):
                return True
            self.pause(0.25)
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', default='Wireless Controller')
    parser.add_argument('--address', type=address, help='Optional: choose one of several matching devices')
    parser.add_argument('--adapter', help='Optional: hci0, hci1, ...')
    parser.add_argument('--timeout', type=scan_seconds, default=20, metavar='SEKUNDEN')
    parser.add_argument('--non-interactive', action='store_true')
    parser.add_argument('--scan-only', action='store_true', help='Discover only; do not trust, pair or reconfigure')
    args = parser.parse_args()
    try:
        if not args.name.strip():
            raise ValueError('Ein nichtleerer Gerätename ist erforderlich')
        if os.geteuid() != 0:
            raise ValueError('Mit bash pair_controller.sh starten (verwendet sudo).')
        if not args.scan_only:
            ensure_setup()
        client = BlueZClient()
        devices = client.scan(args.timeout, args.adapter, args.name, args.address)
        if args.scan_only:
            for device in devices:
                print(f'{device["address"]}  {device["name"]!r}')
            if not devices:
                raise ValueError('Kein passender Controller gefunden')
            return
        device = choose_device(devices, sys.stdin.isatty() and not args.non_interactive)
        print(f'Ausgewählt: {device["name"]!r} ({device["address"]})', flush=True)
        pair_device(client, device)
    except KeyboardInterrupt:
        parser.exit(130, '\nPairing abgebrochen.\n')
    except Exception as err:
        parser.exit(1, f'[ROBU] Pairing fehlgeschlagen: {err}\n')


if __name__ == '__main__':
    main()
