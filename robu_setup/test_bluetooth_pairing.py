"""Pairing behavior without Bluetooth hardware or changes to the host."""

from contextlib import contextmanager, redirect_stdout
import io
import json
from pathlib import Path
import subprocess
import unittest

import test_bluetooth_setup as setup_tests


installer = setup_tests.installer
pairing = setup_tests.load('controller_pairing', setup_tests.SETUP / 'pair_bluetooth_controller.py')
MAC = 'AA:BB:CC:DD:EE:FF'
PATH = '/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF'


class FakeClient:
    def __init__(self, paired=False, fail_pair=False, input_works=True):
        self.state = dict(Paired=paired, Bonded=paired, Trusted=paired, Connected=False)
        self.calls = []
        self.fail_pair, self.input_works = fail_pair, input_works
        self.ready = False

    def properties(self, path):
        return self.state.copy()

    @contextmanager
    def agent(self, path):
        self.calls.append('agent registered')
        try:
            yield
        finally:
            self.calls.append('agent removed')

    def trust(self, path, value):
        self.calls.append(('trust', value))
        self.state['Trusted'] = value

    def pair(self, path):
        self.calls.append('pair')
        if self.fail_pair:
            raise RuntimeError('Authentication failed')
        self.state.update(Paired=True, Bonded=True)

    def connect(self, path):
        self.calls.append('connect')
        self.state['Connected'] = True
        self.ready = self.input_works

    def input_ready(self, mac):
        return self.ready

    def wait_for_input(self, mac, seconds):
        return self.ready


class PairingTests(unittest.TestCase):
    def test_discovery_ignores_stale_cache_alias_spoofs_and_other_adapters(self):
        def obj(name, mac=MAC, **props):
            return {pairing.DEVICE: dict(Name=name, Address=mac, Adapter='/org/bluez/hci0', **props)}

        objects = {
            PATH: obj('wireless   controller'),
            '/stale': obj('Wireless Controller', mac='11:22:33:44:55:66'),
            '/alias': obj('Other device', Alias='Wireless Controller'),
            '/suffix': obj('Wireless Controller Speaker'),
            '/other': {pairing.DEVICE: dict(Name='Wireless Controller', Address=MAC,
                                          Adapter='/org/bluez/hci1', Connected=True)},
        }
        found = pairing.matching_devices(objects, '/org/bluez/hci0', {PATH, '/alias', '/suffix'})
        self.assertEqual([item['address'] for item in found], [MAC])
        self.assertEqual(pairing.matching_devices(objects, '/org/bluez/hci0', set()), [])
        objects[PATH][pairing.DEVICE]['Connected'] = True
        self.assertEqual(len(pairing.matching_devices(objects, '/org/bluez/hci0', set())), 1)

    def test_multiple_controllers_require_selection_or_address(self):
        devices = [dict(path=PATH, address=MAC, name='Wireless Controller', rssi=-30),
                   dict(path='/other', address='11:22:33:44:55:66',
                        name='Wireless Controller', rssi=-40)]
        with redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, 'Mehrere'):
                pairing.choose_device(devices)
            self.assertEqual(pairing.choose_device(devices, True, lambda _: '2'), devices[1])
            with self.assertRaises(ValueError):
                pairing.choose_device(devices, True, lambda _: '')

    def test_fresh_pairing_adopts_discovered_address_and_verifies_input(self):
        client = FakeClient()
        with redirect_stdout(io.StringIO()) as output:
            pairing.pair_device(client, dict(path=PATH, address=MAC, name='Wireless Controller'),
                                lambda mac: client.calls.append(('configure', mac)))
        self.assertEqual(client.calls, ['agent registered', ('trust', True), 'pair',
                                       ('configure', MAC), 'connect', 'agent removed'])
        self.assertIn('Linux-Joystick verfügbar', output.getvalue())

    def test_existing_pairing_is_preserved_and_pair_failure_restores_trust(self):
        client = FakeClient(paired=True)
        with redirect_stdout(io.StringIO()):
            pairing.pair_device(client, dict(path=PATH, address=MAC, name='Wireless Controller'),
                                lambda _: None)
        self.assertNotIn('pair', client.calls)
        failed = FakeClient(fail_pair=True)
        configured = []
        with self.assertRaisesRegex(RuntimeError, 'Authentication'):
            pairing.pair_device(failed, dict(path=PATH, address=MAC), configured.append)
        self.assertFalse(failed.state['Trusted'])
        self.assertEqual(configured, [])
        self.assertEqual(failed.calls[-1], 'agent removed')

    def test_connected_led_without_input_is_not_reported_as_success(self):
        client = FakeClient(input_works=False)
        with redirect_stdout(io.StringIO()) as output:
            with self.assertRaisesRegex(ValueError, 'kein Joystick'):
                pairing.pair_device(client, dict(path=PATH, address=MAC), lambda _: None)
        self.assertNotIn('Erfolgreich', output.getvalue())
        self.assertEqual(client.calls[-1], 'agent removed')


class TargetConfigurationTests(unittest.TestCase):
    setUp = setup_tests.BluetoothSetupTests.setUp
    save_manifest = setup_tests.BluetoothSetupTests.save_manifest
    run_command = setup_tests.BluetoothSetupTests.run_command
    install = setup_tests.BluetoothSetupTests.install

    def test_discovered_address_updates_daemon_helper_and_scoped_permissions(self):
        self.install(restart=False)
        self.calls.clear()
        inputs = self.directory / 'inputs'
        for node, mac in (('js1', MAC), ('event8', MAC), ('event9', '01:02:03:04:05:06')):
            uniq = inputs / node / 'device/uniq'
            uniq.parent.mkdir(parents=True)
            uniq.write_text(mac.lower())
        self.assertTrue(installer.configure_target(MAC, self.root, self.run_command, inputs))
        doc = self.root / str(installer.DOC).lstrip('/')
        manifest = json.loads((doc / 'manifest.json').read_text())
        self.assertEqual(manifest['controller_address'], MAC)
        self.assertEqual(manifest['binary_sha256'], self.manifest['binary_sha256'])
        self.assertEqual((doc / 'controller-address').read_text().strip(), MAC)
        self.assertIn(['udevadm', 'trigger', '--action=change', str(inputs / 'js1')], self.calls)
        self.assertNotIn(['udevadm', 'trigger', '--action=change', str(inputs / 'event9')], self.calls)
        self.assertNotIn(['systemctl', 'restart', 'bluetooth.service'], self.calls)
        self.calls.clear()
        self.assertFalse(installer.configure_target(MAC, self.root, self.run_command, inputs))
        self.assertEqual(self.calls, [])

    def test_failed_helper_restart_restores_all_previous_target_files(self):
        self.install(restart=False)
        before = {p: p.read_bytes() for p in self.root.rglob('*') if p.is_file()}
        inputs = self.directory / 'empty-inputs'
        inputs.mkdir()

        def fail(command, **kwargs):
            if command == ['systemctl', 'restart', 'acegamer-reconnect.service'] and kwargs.get('check'):
                raise subprocess.CalledProcessError(1, command)
            return subprocess.CompletedProcess(command, 0)

        with self.assertRaises(subprocess.CalledProcessError):
            installer.configure_target(MAC, self.root, fail, inputs)
        self.assertEqual(before, {p: p.read_bytes() for p in before})


if __name__ == '__main__':
    unittest.main()
