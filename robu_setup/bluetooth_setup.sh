#!/bin/bash

# Standalone installer and the Bluetooth step used by rpi_setup.sh.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_common.sh"
source "$SCRIPT_DIR/rpi_detect.sh"

main() {
    require_ubuntu_2404
    if ! is_raspberry_pi; then
        echo "[ROBU] Bluetooth controller setup requires a Raspberry Pi." >&2
        return 1
    fi

    local build_dir status
    sudo apt-get update || return $?
    sudo apt-get install -y ca-certificates bluez dbus udev systemd systemd-dev \
        python3 python3-dbus python3-gi gir1.2-glib-2.0 build-essential \
        pkg-config dpkg-dev patch xz-utils libglib2.0-dev libdbus-1-dev \
        libudev-dev libsystemd-dev libusb-1.0-0-dev || return $?
    /usr/bin/python3 -c 'import ssl, dbus; from gi.repository import GLib' || return $?
    pkg-config --exists glib-2.0 dbus-1 libudev libsystemd systemd udev || return $?
    build_dir=$(mktemp -d "${TMPDIR:-/tmp}/robu-bluetooth.XXXXXX") || return $?

    # Compile as the image user; only installing files and services needs root.
    if /usr/bin/python3 "$SCRIPT_DIR/setup_bluetooth_controller.py" \
        --build --build-dir "$build_dir" "$@"; then
        sudo /usr/bin/python3 "$SCRIPT_DIR/setup_bluetooth_controller.py" \
            --install --build-dir "$build_dir" "$@"
        status=$?
    else
        status=$?
    fi
    rm -rf -- "$build_dir"
    return "$status"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
    if robu_setup_report; then exit 0; else exit 1; fi
fi
