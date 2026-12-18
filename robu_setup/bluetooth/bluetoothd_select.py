#!/usr/bin/python3
"""Fall back to Ubuntu's daemon after a package update or invalid custom build."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


MANIFEST = Path('/usr/local/share/acegamer-bluetooth/manifest.json')
CUSTOM = Path('/usr/local/libexec/acegamer/bluetoothd')
VENDOR = Path('/usr/libexec/bluetooth/bluetoothd')


def select_binary(version, manifest, custom=CUSTOM):
    """Use a custom executable only for the package version it was built from."""
    try:
        if (manifest.get('format_version') == 1
                and version == manifest['package_version']
                and hashlib.sha256(custom.read_bytes()).hexdigest()
                == manifest['binary_sha256']):
            return custom
    except (OSError, KeyError, TypeError):
        pass
    return VENDOR


def main():
    try:
        manifest = json.loads(MANIFEST.read_text())
        if not isinstance(manifest, dict):
            manifest = {}
        version = subprocess.check_output(
            ['/usr/bin/dpkg-query', '-W', '-f=${Version}', 'bluez'],
            text=True, timeout=5).strip()
    except (OSError, ValueError, subprocess.SubprocessError):
        manifest, version = {}, 'unknown'
    binary = select_binary(version, manifest)
    if sys.argv[1:] == ['--print-binary']:
        print(binary)
        return
    if binary == VENDOR:
        print('AceGamer: using Ubuntu bluetoothd; custom build needs review for '
              f'BlueZ {version}', file=sys.stderr, flush=True)
    os.execv(binary, [str(binary), *sys.argv[1:]])


if __name__ == '__main__':
    main()
