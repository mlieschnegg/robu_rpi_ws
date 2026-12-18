#!/usr/bin/python3
"""Restore Ubuntu Bluetooth without deleting pairing data."""

from pathlib import Path
import subprocess


def main():
    subprocess.run(['systemctl', 'disable', '--now', 'acegamer-reconnect.service'],
                   check=True)
    for path in ('/etc/systemd/system/bluetooth.service.d/acegamer.conf',
                 '/run/systemd/system/bluetooth.service.d/acegamer.conf'):
        Path(path).unlink(missing_ok=True)
    subprocess.run(['systemctl', 'daemon-reload'], check=True)
    subprocess.run(['systemctl', 'restart', 'bluetooth'], check=True)
    print('Ubuntu Bluetooth restored; pairing data retained.')


if __name__ == '__main__':
    main()
