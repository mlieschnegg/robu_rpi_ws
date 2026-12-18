"""Exercise update fallback and install failure handling without root or hardware."""

import getpass
import hashlib
import importlib.util
import json
from pathlib import Path
import pwd
import subprocess
import tempfile
import unittest


SETUP = Path(__file__).resolve().parent


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


installer = load('bluetooth_installer', SETUP / 'setup_bluetooth_controller.py')
selector = load('bluetooth_selector', SETUP / 'bluetooth/bluetoothd_select.py')
reconnect = load('bluetooth_reconnect', SETUP / 'bluetooth/reconnect.py')


class BluetoothSetupTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.build = self.directory / 'build'
        self.build.mkdir()
        (self.build / 'archives').mkdir()
        self.root = self.directory / 'image'
        self.calls = []
        self.manifest = {
            'format_version': 1,
            'address_config': 'runtime-file-v1',
            'package_version': '5.72-0ubuntu5.8',
            'controller_address': '13:88:21:24:C4:E2',
            'source_files': {},
        }
        for name, key, content in (
                ('bluetoothd', 'binary_sha256', b'test executable'),
                ('acegamer-reconnect.patch', 'patch_sha256', b'test patch')):
            (self.build / name).write_bytes(content)
            self.manifest[key] = hashlib.sha256(content).hexdigest()
        archive = self.build / 'archives/bluez_5.72.orig.tar.xz'
        archive.write_bytes(b'test source archive')
        self.manifest['source_files'][archive.name] = installer.digest(archive)
        self.save_manifest()

    def save_manifest(self):
        (self.build / 'manifest.json').write_text(json.dumps(self.manifest))

    def run_command(self, command, **kwargs):
        self.calls.append(command)
        return subprocess.CompletedProcess(command, 0)

    def install(self, **kwargs):
        installer.install(self.build, getpass.getuser(), root=self.root,
                          run=kwargs.pop('run', self.run_command),
                          version='5.72-0ubuntu5.8', **kwargs)

    def test_update_or_binary_corruption_uses_vendor_daemon(self):
        binary = self.build / 'bluetoothd'
        self.assertEqual(selector.select_binary('5.72-0ubuntu5.8', self.manifest, binary), binary)
        self.assertEqual(selector.select_binary('5.72-0ubuntu5.9', self.manifest, binary),
                         selector.VENDOR)
        binary.write_bytes(b'changed or incomplete binary')
        self.assertEqual(selector.select_binary('5.72-0ubuntu5.8', self.manifest, binary),
                         selector.VENDOR)
        self.assertEqual(selector.select_binary('unknown', {}, binary), selector.VENDOR)

    def test_incomplete_or_wrong_version_build_cannot_change_system(self):
        for error in ('binary', 'version', 'source'):
            with self.subTest(error=error):
                original = self.manifest.copy()
                if error == 'binary':
                    self.manifest['binary_sha256'] = '0' * 64
                elif error == 'version':
                    self.manifest['package_version'] = '5.72-0ubuntu5.9'
                else:
                    self.manifest['source_files'] = {'../outside.tar.xz': '0' * 64}
                self.save_manifest()
                with self.assertRaises(ValueError):
                    self.install()
                self.assertEqual(self.calls, [])
                self.assertFalse(self.root.exists())
                self.manifest = original

    def test_install_is_repeatable_and_no_restart_preserves_live_control(self):
        self.install(restart=False)
        before = {p.relative_to(self.root): p.read_bytes()
                  for p in self.root.rglob('*') if p.is_file()}
        self.install(restart=False)
        after = {p.relative_to(self.root): p.read_bytes()
                 for p in self.root.rglob('*') if p.is_file()}
        self.assertEqual(before, after)
        self.assertFalse(any(c[:2] in (['systemctl', 'start'], ['systemctl', 'restart'],
                                      ['systemctl', 'stop'], ['udevadm', 'trigger'])
                             for c in self.calls))
        override = self.root / str(installer.OVERRIDE).lstrip('/')
        self.assertIn('bluetoothd-select', override.read_text())
        rules = (self.root / 'etc/udev/rules.d/70-robu-gamepad.rules').read_text()
        self.assertIn('13:88:21:24:c4:e2', rules)
        self.assertNotIn('MODE="0666"', rules)
        account = pwd.getpwnam(getpass.getuser())
        self.assertIn(f'OWNER="{account.pw_uid}"', rules)
        self.assertIn(f'GROUP="{account.pw_gid}"', rules)

    def test_unmanaged_override_is_preserved(self):
        override = self.root / str(installer.OVERRIDE).lstrip('/')
        override.parent.mkdir(parents=True)
        override.write_text('[Service]\nExecStart=/other/bluetoothd\n')
        with self.assertRaisesRegex(ValueError, 'unmanaged'):
            self.install()
        self.assertEqual(self.calls, [])
        self.assertIn('/other/bluetoothd', override.read_text())

    def test_failed_custom_service_restores_vendor_selection(self):
        runtime = self.root / str(installer.RUNTIME_OVERRIDE).lstrip('/')
        runtime.parent.mkdir(parents=True)
        runtime.write_text('[Service]\nExecStart=\n'
                           'ExecStart=/usr/local/libexec/acegamer/bluetoothd\n')

        def fail_custom_start(command, **kwargs):
            self.calls.append(command)
            if command == ['systemctl', 'start', 'acegamer-reconnect.service']:
                raise subprocess.CalledProcessError(1, command)
            return subprocess.CompletedProcess(command, 0)

        with self.assertRaises(subprocess.CalledProcessError):
            self.install(run=fail_custom_start)
        self.assertFalse((self.root / str(installer.OVERRIDE).lstrip('/')).exists())
        self.assertFalse(runtime.exists())
        self.assertIn(['systemctl', 'disable', '--now', 'acegamer-reconnect.service'], self.calls)
        self.assertEqual(self.calls[-1], ['systemctl', 'restart', 'bluetooth.service'])

    def test_source_checksums_reject_paths_and_unsupported_versions(self):
        sha = 'a' * 64
        valid = f'Checksums-Sha256:\n {sha} 123 bluez_5.72.orig.tar.xz\nFiles:\n'
        self.assertEqual(installer.source_checksums(valid),
                         {'bluez_5.72.orig.tar.xz': (sha, 123)})
        with self.assertRaises(ValueError):
            installer.source_checksums(valid.replace('bluez_5.72.orig.tar.xz', '../source.tar.xz'))
        with self.assertRaises(ValueError):
            installer.check_version('5.88-1')
        with self.assertRaises(ValueError):
            installer.address('AA:BB:CC:DD:EE:FF; reboot')

    def test_helper_recognizes_existing_target_joystick_only(self):
        inputs = self.directory / 'inputs'
        uniq = inputs / 'js2/device/uniq'
        uniq.parent.mkdir(parents=True)
        uniq.write_text('13:88:21:24:c4:e2\n')
        self.assertTrue(reconnect.has_input_device('13:88:21:24:C4:E2', inputs))
        self.assertFalse(reconnect.has_input_device('AA:BB:CC:DD:EE:FF', inputs))


if __name__ == '__main__':
    unittest.main()
