#!/bin/bash

# Setup functions can also be sourced safely by the checks.


SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_common.sh"
source "$SCRIPT_DIR/rpi_detect.sh"

WORK_DIR="$HOME/work"
VENV_DIR="$WORK_DIR/.venvs/robu"
SYS_PYTHON="/usr/bin/python3"
AUDIO_BOOT_CONFIG="/boot/firmware/config.txt"
AUDIO_OVERLAY_DIR="/boot/firmware/overlays"

setup_venv_auto_activate() {
    local line='if [ -d "$HOME/work/.venvs/robu" ] && [ -z "$VIRTUAL_ENV" ]; then source "$HOME/work/.venvs/robu/bin/activate"; fi'

    if ! grep -Fq 'work/.venvs/robu/bin/activate' "$HOME/.bashrc"; then
        echo "$line" >> "$HOME/.bashrc"
        echo "[ROBU] Added venv auto-activation to .bashrc"
    fi
}

require_raspberry_pi() {
    if ! is_raspberry_pi; then
        echo "This script is only for Raspberry Pi"
        exit 1
    fi
}

install_apt_packages() {
    sudo apt update
    sudo apt install -y \
        gpiod \
        python3-pip \
        python3-venv \
        python3-packaging \
        python3-dev \
        i2c-tools \
        python3-numpy \
        python3-opencv \
        python3-matplotlib \
        python3-pil \
        python3-lgpio \
        python3-yaml \
        python3-jinja2 \
        python3-json5 \
        python3-typeguard \
        alsa-utils \
        libasound2-plugins \
        libportaudio2 \
        libsndfile1 \
        python3-cffi \
        ffmpeg \
        mpg123 \
        gstreamer1.0-tools
    install_system_python_pkg_if_missing smbus2 smbus2
    install_system_python_pkg_if_missing RPi.GPIO RPi.GPIO python3-rpi.gpio
    install_system_python_pkg_if_missing spidev spidev
}

ensure_group_and_membership() {
    local group_name="$1"

    if ! getent group "$group_name" > /dev/null; then
        sudo groupadd "$group_name"
    fi

    if ! id -nG "$USER" | grep -qw "$group_name"; then
        sudo usermod -aG "$group_name" "$USER"
    fi
}

setup_groups() {
    sudo adduser "$USER" dialout || true
    sudo adduser "$USER" video || true
    sudo adduser "$USER" kmem || true

    ensure_group_and_membership gpio
    ensure_group_and_membership spi
    # SSH sessions need access to /dev/snd without running audio players as root.
    ensure_group_and_membership audio

    if getent group i2c > /dev/null; then
        ensure_group_and_membership i2c
    fi
}

setup_udev_rules() {
    sudo tee /etc/udev/rules.d/99-gpio.rules > /dev/null <<'EOF'
SUBSYSTEM=="gpio", KERNEL=="gpiochip*", MODE="0660", GROUP="gpio"
SUBSYSTEM=="gpio", KERNEL=="gpio*",     MODE="0660", GROUP="gpio"
KERNEL=="gpiomem", MODE="0660", GROUP="gpio"
EOF

    sudo tee /etc/udev/rules.d/99-spi.rules > /dev/null <<'EOF'
KERNEL=="spidev*", MODE="0660", GROUP="spi"
EOF

    sudo tee /etc/udev/rules.d/99-i2c.rules > /dev/null <<'EOF'
KERNEL=="i2c-[0-9]*", MODE="0660", GROUP="i2c"
EOF

    sudo tee /etc/udev/rules.d/99-ttyusb-acm.rules > /dev/null <<'EOF'
KERNEL=="ttyACM[0-9]*", MODE="0660", GROUP="dialout"
KERNEL=="ttyUSB[0-9]*", MODE="0660", GROUP="dialout"
EOF

    sudo udevadm control --reload-rules
    sudo udevadm trigger
}

setup_runtime_permissions() {
    [ -e /dev/ttyACM0 ] && sudo chmod a+rw /dev/ttyACM0
    [ -e /dev/gpiomem ] && sudo chmod a+rw /dev/gpiomem
    [ -e /dev/i2c-1 ] && sudo chmod a+rw /dev/i2c-1
    [ -e /dev/video0 ] && sudo chmod a+rw /dev/video0
    [ -e /dev/ttyUSB0 ] && sudo chmod a+rw /dev/ttyUSB0
    [ -e /dev/mem ] && sudo chmod a+rw /dev/mem
    [ -e /dev/spidev0.0 ] && sudo chmod a+rw /dev/spidev0.0
    [ -e /dev/spidev0.1 ] && sudo chmod a+rw /dev/spidev0.1
    return 0
}

setup_python_venv() {
    mkdir -p "$WORK_DIR/.venvs"

    if [ ! -d "$VENV_DIR" ]; then
        "$SYS_PYTHON" -m venv --system-site-packages "$VENV_DIR"
    fi

    if [ ! -x "$VENV_DIR/bin/python" ]; then
        robu_record_failure 1 "Python venv" "Missing interpreter: $VENV_DIR/bin/python"
        return 0
    fi
}

install_vl53_packages() {
    install_system_python_pkg_if_missing "adafruit_vl53l1x" "adafruit-circuitpython-vl53l1x"

    # Bei Bedarf später aktivieren:
    # install_system_python_pkg_if_missing "adafruit_vl53l0x" "adafruit-circuitpython-vl53l0x"
    # install_system_python_pkg_if_missing "adafruit_vl53l4cd" "adafruit-circuitpython-vl53l4cd"
}

install_camera_packages() {
    install_system_python_pkg_if_missing picamera2 picamera2 python3-picamera2
}

install_python_packages() {
    #
    # ROS/runtime-relevante Python-Pakete:
    # müssen für /usr/bin/python3 verfügbar sein
    #

    install_system_python_pkg_if_missing "rpi_ws281x" "rpi_ws281x"
    install_vl53_packages
    install_camera_packages
    install_system_python_pkg_if_missing sounddevice sounddevice python3-sounddevice
    install_system_python_pkg_if_missing soundfile soundfile python3-soundfile

    #
    # Venv nur für Dev-/Hilfspakete
    # Bei Bedarf aktivieren:
    #
    # install_venv_python_pkg_if_missing "pytest" "pytest"
    # install_venv_python_pkg_if_missing "black" "black"
    # install_venv_python_pkg_if_missing "flake8" "flake8"
}

setup_i2s_audio() {
    # Only update the audio settings; preserve local display/camera/PCIe settings.
    if sudo "$SYS_PYTHON" "$SCRIPT_DIR/setup_i2s_audio.py" \
        --config "$AUDIO_BOOT_CONFIG" --overlay-dir "$AUDIO_OVERLAY_DIR"; then
        sudo sync "$AUDIO_BOOT_CONFIG"
        echo "[ROBU] I2S audio configured. Reboot before testing the MAX98357A."
    else
        robu_record_failure "$?" "I2S audio" "Boot configuration failed; inspect before rebooting"
    fi
}

setup_bluetooth_controller() {
    # Apply on the next boot together with the other Pi hardware settings.
    robu_run_setup_script "$SCRIPT_DIR/bluetooth_setup.sh" --user "$USER" --no-restart
}

setup_system_services() {
    sudo ln -sf "$HOME/work/.robu/config/service/robuboard_power_off_5v.service" \
        /etc/systemd/system/robuboard_power_off_5v.service

    sudo systemctl daemon-reload
    # Recreate enablement links, including removal of obsolete shutdown/reboot
    # links from older installs. Never start this power-cut service with --now.
    sudo systemctl reenable "$HOME/work/.robu/config/service/robuboard_power_off_5v.service"
}

setup_user_services() {
    mkdir -p "$HOME/.config/systemd/user"

    sudo loginctl enable-linger "$USER"

    ln -sf "$HOME/work/.robu/config/service/robuboard_powerswitch.service" \
        "$HOME/.config/systemd/user/robuboard_powerswitch.service"

    systemctl --user daemon-reload
    systemctl --user enable robuboard_powerswitch.service
    systemctl --user start robuboard_powerswitch.service || true
}

setup_fastdds_profile() {
    if /usr/bin/python3 -c "import importlib.util, sys; sys.exit(0 if importlib.util.find_spec('robuboard') else 1)"; then
        if /usr/bin/python3 -c "from robuboard.rpi.utils import is_robuboard_v0; print(is_robuboard_v0())" 2>/dev/null | grep -q "True"; then
            local line='export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/work/.robu/config/fastdds.xml"'
            if ! grep -Fq 'FASTRTPS_DEFAULT_PROFILES_FILE=' "$HOME/.bashrc" 2>/dev/null; then
                echo "$line" >> "$HOME/.bashrc"
            fi
        else
            echo "Skipping FASTDDS profile export: robuboard detected, but board is not v0 or check returned false."
        fi
    else
        echo "Skipping FASTDDS profile export: Python module 'robuboard' is not available yet."
    fi
}

print_runtime_checks() {
    echo
    echo "Runtime checks:"
    echo "  /usr/bin/python3 -c \"import smbus2\""
    echo "  /usr/bin/python3 -c \"import spidev\""
    echo "  /usr/bin/python3 -c \"import RPi.GPIO\""
    echo "  /usr/bin/python3 -c \"import rpi_ws281x\""
    echo "  /usr/bin/python3 -c \"import adafruit_vl53l1x\""
    echo "  /usr/bin/python3 -c \"import sounddevice, soundfile\""
    echo "  aplay -l  # After reboot: look for sndrpihifiberry"
    echo "  /usr/bin/python3 -m sounddevice  # List available Python audio devices"
    echo "  systemctl status bluetooth acegamer-reconnect  # After reboot"
    echo "  bluetoothctl info ${ROBU_CONTROLLER_MAC:-13:88:21:24:C4:E2}"
    echo "  bash $SCRIPT_DIR/pair_controller.sh  # Automatic scan and first pairing"
}

setup_vscode_remote() {
    # Pre-create Remote User settings, even before the first SSH connection.
    "$SYS_PYTHON" "$SCRIPT_DIR/setup_vscode_settings.py" --remote --venv-dir "$VENV_DIR"
}

main() {
    require_ubuntu_2404
    echo "Starting setup for Raspberry Pi"
    require_raspberry_pi
    setup_tool_paths
    install_apt_packages
    setup_groups
    setup_udev_rules
    setup_runtime_permissions
    setup_python_venv
    setup_venv_auto_activate
    install_python_dev_tools
    setup_formatting_configs
    setup_vscode_remote
    install_python_packages
    setup_i2s_audio
    setup_bluetooth_controller
    setup_system_services
    setup_user_services
    setup_fastdds_profile
    print_runtime_checks

    echo
    echo "Python venv: $VENV_DIR"
    echo "Activate with: source $VENV_DIR/bin/activate"
    echo "Log out and back in, or reboot, so new group memberships take effect."
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
    if robu_setup_report; then exit 0; else exit 1; fi
fi
