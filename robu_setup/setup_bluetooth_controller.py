#!/usr/bin/python3
"""Build the Ubuntu BlueZ AceGamer fix as a user; install it separately as root."""

import argparse
import getpass
import hashlib
import json
import os
from pathlib import Path
import pwd
import re
import shutil
import subprocess
import tempfile
import urllib.request


BUNDLE = Path(__file__).resolve().parent / 'bluetooth'
DEFAULT_ADDRESS = '13:88:21:24:C4:E2'
LIBEXEC = Path('/usr/local/libexec/acegamer')
DOC = Path('/usr/local/share/acegamer-bluetooth')
OVERRIDE = Path('/etc/systemd/system/bluetooth.service.d/acegamer.conf')
RUNTIME_OVERRIDE = Path('/run/systemd/system/bluetooth.service.d/acegamer.conf')
MARKER = '# Managed by ROBU Bluetooth setup.\n'


def address(value):
    value = value.upper()
    if not re.fullmatch(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}', value):
        raise ValueError(f'Invalid controller MAC address: {value!r}')
    return value


def check_version(version):
    # Do not silently apply this source change to an untested BlueZ release.
    if not re.fullmatch(r'(?:[0-9]+:)?5\.72-0ubuntu[0-9][A-Za-z0-9.+~]*', version):
        raise ValueError(f'Unsupported BlueZ {version}; this fix targets Ubuntu 5.72. '
                         'The Ubuntu daemon has not been replaced.')
    return version


def installed_version():
    return subprocess.check_output(
        ['dpkg-query', '-W', '-f=${Version}', 'bluez'], text=True).strip()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_checksums(dsc):
    entries = {}
    active = False
    for line in dsc.splitlines():
        if line == 'Checksums-Sha256:':
            active = True
            continue
        if active and not line.startswith(' '):
            break
        if active:
            match = re.fullmatch(r' ([a-f0-9]{64})\s+([0-9]+)\s+(bluez_[A-Za-z0-9.+~_-]+\.tar\.(?:xz|gz|bz2))', line)
            if not match:
                raise ValueError('Unsafe or unsupported filename in source checksums')
            sha, size, name = match.groups()
            entries[name] = (sha, int(size))
    if not entries:
        raise ValueError('Source .dsc contains no SHA256 checksums')
    return entries


def download(url, target):
    print(f'[ROBU] Downloading {url}', flush=True)
    with urllib.request.urlopen(url, timeout=60) as response, target.open('wb') as out:
        shutil.copyfileobj(response, out)


def build(build_dir, controller, jobs=2):
    version = check_version(installed_version())
    controller = address(controller)
    build_dir.mkdir(parents=True, exist_ok=True)
    archives = build_dir / 'archives'
    archives.mkdir()
    architecture = subprocess.check_output(['dpkg', '--print-architecture'], text=True).strip()
    mirror = ('https://archive.ubuntu.com/ubuntu/' if architecture in ('amd64', 'i386')
              else 'https://ports.ubuntu.com/ubuntu-ports/')
    base = mirror + 'pool/main/b/bluez/'
    dsc = archives / f'bluez_{version.split(":", 1)[-1]}.dsc'
    download(base + dsc.name, dsc)
    files = {dsc.name: digest(dsc)}
    for name, (sha, size) in source_checksums(dsc.read_text()).items():
        target = archives / name
        download(base + name, target)
        if target.stat().st_size != size or digest(target) != sha:
            raise ValueError(f'Source checksum mismatch: {name}')
        files[name] = sha
    source = build_dir / 'source'
    subprocess.run(['dpkg-source', '--no-check', '-x', str(dsc), str(source)], check=True)
    patch = (BUNDLE / 'acegamer-reconnect.patch').read_text()
    (build_dir / 'acegamer-reconnect.patch').write_text(patch)
    # Refuse an incompatible source tree rather than applying a fuzzy patch.
    command = ['patch', '-p1', '--fuzz=0', '--batch', '--forward']
    subprocess.run([*command, '--dry-run'], input=patch, text=True, cwd=source, check=True)
    subprocess.run(command, input=patch, text=True, cwd=source, check=True)
    subprocess.run([
        './configure', '--prefix=/usr', '--sysconfdir=/etc', '--localstatedir=/var',
        '--libexecdir=/usr/libexec', '--disable-manpages', '--disable-obex',
        '--disable-cups', '--disable-client', '--disable-testing', '--disable-tools',
        '--disable-monitor', '--disable-mesh', '--enable-systemd', '--enable-sixaxis',
        '--enable-library', '--enable-udev', '--enable-deprecated',
    ], cwd=source, check=True)
    # The default target also generates local Bluetooth headers before compiling.
    subprocess.run(['make', f'-j{jobs}'], cwd=source, check=True)
    if installed_version() != version:
        raise ValueError('BlueZ package changed during build; rerun the installer')
    shutil.copy2(source / 'src/bluetoothd', build_dir / 'bluetoothd')
    manifest = {
        'format_version': 1, 'address_config': 'runtime-file-v1', 'package_version': version,
        'controller_address': controller,
        'binary_sha256': digest(build_dir / 'bluetoothd'),
        'patch_sha256': digest(build_dir / 'acegamer-reconnect.patch'),
        'source_files': files,
    }
    (build_dir / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')


def validate_build(build_dir, version):
    manifest = json.loads((build_dir / 'manifest.json').read_text())
    check_version(version)
    if manifest.get('format_version') != 1 or manifest['package_version'] != version:
        raise ValueError('Build does not match the installed BlueZ package')
    if manifest.get('address_config') != 'runtime-file-v1':
        raise ValueError('Rebuild required: daemon does not support runtime controller selection')
    if address(manifest['controller_address']) != manifest['controller_address']:
        raise ValueError('Build address is not normalized')
    for name, key in (('bluetoothd', 'binary_sha256'),
                      ('acegamer-reconnect.patch', 'patch_sha256')):
        if digest(build_dir / name) != manifest[key]:
            raise ValueError(f'Build checksum mismatch: {name}')
    if not isinstance(manifest.get('source_files'), dict) or not manifest['source_files']:
        raise ValueError('Missing source provenance')
    for name, sha in manifest['source_files'].items():
        if not re.fullmatch(r'bluez_[A-Za-z0-9.+~_-]+\.(?:dsc|tar\.(?:xz|gz|bz2))', name):
            raise ValueError('Unsafe source filename in build manifest')
        if digest(build_dir / 'archives' / name) != sha:
            raise ValueError(f'Archived source checksum mismatch: {name}')
    return manifest


def write_file(path, data, mode=0o644):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as out:
        tmp = Path(out.name)
        try:
            out.write(data)
            out.flush()
            os.fchmod(out.fileno(), mode)
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)


def device_rules(controller, uid, gid):
    return (MARKER + ''.join(
        f'SUBSYSTEM=="input", KERNEL=="event*|js*", ATTRS{{uniq}}=="{mac}", '
        f'OWNER="{uid}", GROUP="{gid}", MODE="0660"\n'
        for mac in sorted({controller, controller.lower()}))).encode()


def configure_target(controller, root=Path('/'), run=subprocess.run,
                     sys_input=Path('/sys/class/input')):
    """Adopt a discovered MAC without rebuilding or restarting Bluetooth."""
    controller = address(controller)
    target = lambda path: root / str(path).lstrip('/')
    manifest_path = target(DOC / 'manifest.json')
    manifest = json.loads(manifest_path.read_text())
    if manifest.get('address_config') != 'runtime-file-v1':
        raise ValueError('Run the updated bluetooth_setup.sh before automatic pairing')
    uid, gid = manifest['device_owner_uid'], manifest['device_owner_gid']
    if type(uid) is not int or type(gid) is not int or min(uid, gid) < 0:
        raise ValueError('Invalid device owner in installed manifest')
    manifest['controller_address'] = controller
    contents = {
        manifest_path: (json.dumps(manifest, indent=2) + '\n').encode(),
        target(DOC / 'controller-address'): (controller + '\n').encode(),
        target(Path('/etc/udev/rules.d/70-robu-gamepad.rules')): device_rules(controller, uid, gid),
    }
    previous = {path: path.read_bytes() if path.exists() else None for path in contents}
    if all(previous[path] == data for path, data in contents.items()):
        return False
    try:
        for path, data in contents.items():
            write_file(path, data)
        run(['udevadm', 'control', '--reload-rules'], check=True)
        # Pair() may have created the device before its discovered MAC was
        # configured. Reapply permissions only to that controller's nodes.
        for node in sys_input.iterdir():
            if not node.name.startswith(('js', 'event')):
                continue
            try:
                selected = (node / 'device/uniq').read_text().strip().upper() == controller
            except OSError:
                continue
            if selected:
                run(['udevadm', 'trigger', '--action=change', str(node)], check=True)
        run(['systemctl', 'restart', 'acegamer-reconnect.service'], check=True)
    except (OSError, subprocess.SubprocessError):
        for path, data in previous.items():
            if data is None:
                path.unlink(missing_ok=True)
            else:
                write_file(path, data)
        run(['udevadm', 'control', '--reload-rules'], check=False)
        run(['systemctl', 'restart', 'acegamer-reconnect.service'], check=False)
        raise
    return True


def install(build_dir, user, restart=True, root=Path('/'), run=subprocess.run, version=None):
    # Validate everything before changing files, groups or service enablement.
    manifest = validate_build(build_dir, installed_version() if version is None else version)
    account = pwd.getpwnam(user)
    target = lambda path: root / str(path).lstrip('/')
    override = target(OVERRIDE)
    if override.exists() and not override.read_text().startswith(MARKER):
        raise ValueError(f'Refusing to overwrite an unmanaged override: {override}')
    runtime_override = target(RUNTIME_OVERRIDE)
    known_test_override = ('[Service]\nExecStart=\n'
                           f'ExecStart={LIBEXEC}/bluetoothd\n')
    if (runtime_override.exists()
            and not runtime_override.read_text().startswith(MARKER)
            and runtime_override.read_text() != known_test_override):
        raise ValueError(f'Refusing to overwrite an unmanaged override: {runtime_override}')
    for name, source in (
            ('bluetoothd', build_dir / 'bluetoothd'),
            ('bluetoothd-select', BUNDLE / 'bluetoothd_select.py'),
            ('reconnect.py', BUNDLE / 'reconnect.py')):
        write_file(target(LIBEXEC / name), source.read_bytes(), 0o755)
    manifest.update(device_owner_uid=account.pw_uid, device_owner_gid=account.pw_gid)
    write_file(target(DOC / 'manifest.json'), (json.dumps(manifest, indent=2) + '\n').encode())
    write_file(target(DOC / 'controller-address'), (manifest['controller_address'] + '\n').encode())
    write_file(target(DOC / 'acegamer-reconnect.patch'),
               (build_dir / 'acegamer-reconnect.patch').read_bytes())
    for name in manifest['source_files']:
        write_file(target(DOC / 'source' / name), (build_dir / 'archives' / name).read_bytes())
    write_file(target(DOC / 'BLUETOOTH.md'), (BUNDLE.parent / 'BLUETOOTH.md').read_bytes())
    write_file(target(Path('/usr/local/sbin/acegamer-bluetooth-rollback')),
               (BUNDLE / 'rollback.py').read_bytes(), 0o755)
    unit = target(Path('/etc/systemd/system/acegamer-reconnect.service'))
    write_file(unit, (BUNDLE / 'acegamer-reconnect.service').read_bytes())
    run(['systemd-analyze', 'verify', str(unit)], check=True)
    write_file(target(Path('/etc/udev/rules.d/70-robu-gamepad.rules')),
               device_rules(manifest['controller_address'], account.pw_uid, account.pw_gid))
    write_file(override, (MARKER + '[Service]\nExecStart=\n'
                         f'ExecStart={LIBEXEC}/bluetoothd-select\n').encode())
    runtime_override.unlink(missing_ok=True)
    run(['systemctl', 'daemon-reload'], check=True)
    run(['udevadm', 'control', '--reload-rules'], check=True)
    run(['systemctl', 'enable', 'bluetooth.service', 'acegamer-reconnect.service'], check=True)
    if restart:
        try:
            run(['systemctl', 'restart', 'bluetooth.service'], check=True)
            run(['systemctl', 'start', 'acegamer-reconnect.service'], check=True)
            run(['systemctl', 'is-active', 'bluetooth.service', 'acegamer-reconnect.service'], check=True)
        except subprocess.CalledProcessError:
            # A failed custom daemon must not leave Bluetooth unavailable.
            run(['systemctl', 'disable', '--now', 'acegamer-reconnect.service'], check=False)
            override.unlink(missing_ok=True)
            run(['systemctl', 'daemon-reload'], check=False)
            run(['systemctl', 'restart', 'bluetooth.service'], check=False)
            raise
    print('[ROBU] Bluetooth setup installed. Device permissions apply on reconnect/reboot.\n'
          '[ROBU] Pair and trust the controller once; afterwards use HOME to reconnect.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--build', action='store_true')
    mode.add_argument('--install', action='store_true')
    parser.add_argument('--build-dir', required=True, type=Path)
    parser.add_argument('--controller-address', default=os.environ.get('ROBU_CONTROLLER_MAC', DEFAULT_ADDRESS))
    parser.add_argument('--user', default=os.environ.get('SUDO_USER') or getpass.getuser())
    parser.add_argument('--jobs', type=int, default=2, choices=range(1, 5))
    parser.add_argument('--no-restart', action='store_true', help='Install/enable only; keep current connections')
    args = parser.parse_args()
    try:
        if args.build:
            if os.geteuid() == 0:
                raise ValueError('Run bluetooth_setup.sh as your normal user; source builds must not run as root')
            build(args.build_dir.resolve(), args.controller_address, args.jobs)
        else:
            if os.geteuid() != 0:
                raise ValueError('Installation requires root')
            install(args.build_dir.resolve(), args.user, not args.no_restart)
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as err:
        parser.exit(1, f'[ROBU] Bluetooth setup failed: {err}\n')


if __name__ == '__main__':
    main()
