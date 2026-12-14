#!/bin/bash

# Setup functions can also be sourced safely by the checks.


SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_common.sh"
source "$SCRIPT_DIR/rpi_detect.sh"

WORK_DIR="$HOME/work"
VENV_DIR="$WORK_DIR/.venvs/robu"
SYS_PYTHON="/usr/bin/python3"

setup_passwordless_sudo() {
    echo "[ROBU] Setting up passwordless sudo; enter your password now if requested."
    sudo -v || return $?
    printf '%s ALL=(ALL) NOPASSWD:ALL\n' "$USER" |
        sudo tee "/etc/sudoers.d/$USER" > /dev/null || return $?
    sudo chmod 0440 "/etc/sudoers.d/$USER"
}

setup_venv_auto_activate() {
    local line='if [ -d "$HOME/work/.venvs/robu" ] && [ -z "$VIRTUAL_ENV" ]; then source "$HOME/work/.venvs/robu/bin/activate"; fi'

    if ! grep -Fq 'work/.venvs/robu/bin/activate' "$HOME/.bashrc"; then
        echo "$line" >> "$HOME/.bashrc"
        echo "[ROBU] Added venv auto-activation to .bashrc"
    fi
}

setup_keyboard() {
    sudo sed -i -E 's/^XKBLAYOUT="[^"]*"/XKBLAYOUT="de"/' /etc/default/keyboard
}

install_base_packages() {
    sudo apt update

    sudo apt install -y openssh-server
    sudo systemctl enable --now ssh

    sudo apt install -y \
        git \
        btop \
        tmux \
        neovim \
        ncdu \
        python3-pip \
        python3-venv \
        python3-packaging \
        python3-opencv \
        python3-numpy \
        python3-matplotlib \
        python3-dev \
        python3-pil \
        v4l-utils \
        p7zip-full \
        curl \
        wget \
        python3-json5 \
        software-properties-common

    if is_raspberry_pi; then
        sudo apt install -y i2c-tools
        install_system_python_pkg_if_missing smbus2 smbus2
        install_system_python_pkg_if_missing RPi.GPIO RPi.GPIO python3-rpi.gpio
        install_system_python_pkg_if_missing spidev spidev
    else
        sudo apt install -y terminator rpi-imager
    fi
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

install_runtime_sensor_packages() {
    if ! is_raspberry_pi; then
        return
    fi

    #
    # ROS-/Runtime-relevante Sensorpakete:
    # müssen für /usr/bin/python3 verfügbar sein
    #

    install_system_python_pkg_if_missing "rpi_ws281x" "rpi_ws281x"

    # SparkFun VL53L5CX
    install_system_python_pkg_if_missing "qwiic_vl53l5cx" "git+https://github.com/sparkfun/Qwiic_VL53L5CX_Py.git"

    # pip install sparkfun-qwiic-vl53l5cx --break-system-packages
    # Bei Bedarf später ergänzen:
    # install_system_python_pkg_if_missing "adafruit_vl53l1x" "adafruit-circuitpython-vl53l1x"
    # install_system_python_pkg_if_missing "adafruit_vl53l0x" "adafruit-circuitpython-vl53l0x"
    # install_system_python_pkg_if_missing "adafruit_vl53l4cd" "adafruit-circuitpython-vl53l4cd"
}

install_python_packages() {
    #
    # Venv nur für Dev-/Hilfspakete
    #
    # install_venv_python_pkg_if_missing "PIL" "pillow"

    #
    # ROS-/Runtime-relevante Pakete systemweit
    #
    install_runtime_sensor_packages
}

install_pc_tools() {
    if is_raspberry_pi; then
        return
    fi

    # sudo add-apt-repository --yes ppa:kicad/kicad-9.0-releases
    # sudo apt install -y --install-recommends kicad

    sudo snap install gimp
    sudo snap install code --classic

    # User-wide defaults for the image account, before extensions can index files.
    # JSON5 accepts VS Code settings with comments and trailing commas.
    sudo apt install -y python3-json5
    "$SYS_PYTHON" "$SCRIPT_DIR/setup_vscode_settings.py" --venv-dir "$VENV_DIR"

    install_vscode_extensions

    if [ -f "$SCRIPT_DIR/link_vsc_snippets.sh" ]; then
        robu_run_setup_script "$SCRIPT_DIR/link_vsc_snippets.sh"
    fi

    mkdir -p "$HOME/Desktop"
    cp -r "$HOME/work/.robu/config/desktop/"*.* "$HOME/Desktop"
}

install_exaloop() {
    local installer_script
    if installer_script=$(curl -fsSL https://exaloop.io/install.sh); then
        # ROBU's shared tool_paths.sh already manages ~/.codon/bin in PATH.
        # Decline the installer's separate profile edit without user input.
        /bin/bash -c "$installer_script" <<< 'n'
    else
        robu_record_failure "$?" "Exaloop" "Installer download failed"
    fi
}

run_sub_setup_scripts() {
    for script in git_setup.sh ros_setup.sh microros_setup.sh; do
        if [ -f "$SCRIPT_DIR/$script" ]; then
            robu_run_setup_script "$SCRIPT_DIR/$script"
            if [ "$script" = ros_setup.sh ]; then
                # Child scripts cannot export ROS_DISTRO back to this shell.
                source_ros_environment
            fi
        else
            echo "Skipping missing script: $script"
        fi
    done

    if ! is_raspberry_pi && [ -f "$SCRIPT_DIR/machine_learning_setup.sh" ]; then
        robu_run_setup_script "$SCRIPT_DIR/machine_learning_setup.sh"
    fi
}

check_python_packages() {
    "$SYS_PYTHON" "$SCRIPT_DIR/check_python_stack.py"
    if [ -x "$VENV_DIR/bin/python" ]; then
        "$VENV_DIR/bin/python" "$SCRIPT_DIR/check_python_stack.py"
    fi
}

setup_shell_and_permissions() {
    mkdir -p "$HOME/.colcon"
    ln -sf "$HOME/work/.robu/config/.colcon/defaults.yaml" "$HOME/.colcon/defaults.yaml"

    sudo adduser "$USER" dialout
    sudo adduser "$USER" video
    sudo adduser "$USER" kmem
}

apply_runtime_device_permissions() {
    if ! is_raspberry_pi; then
        return
    fi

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

install_pishrink() {
    if ! cd "$WORK_DIR"; then
        robu_record_failure 1 "PiShrink" "Missing work directory: $WORK_DIR"
        return 0
    fi
    wget -O pishrink.sh https://raw.githubusercontent.com/Drewsif/PiShrink/master/pishrink.sh
    sudo install -m 755 pishrink.sh /usr/local/bin/pishrink.sh
    rm -f pishrink.sh
}

print_runtime_checks() {
    if ! is_raspberry_pi; then
        return
    fi

    echo
    echo "Runtime checks:"
    echo "  /usr/bin/python3 -c \"import smbus2\""
    echo "  /usr/bin/python3 -c \"import RPi.GPIO\""
    echo "  /usr/bin/python3 -c \"import spidev\""
    echo "  /usr/bin/python3 -c \"import rpi_ws281x\""
    echo "  /usr/bin/python3 -c \"import qwiic_vl53l5cx\""
}

main() {
    require_ubuntu_2404
    robu_setup_start_report
    echo "Starting setup for ROBU"
    setup_passwordless_sudo
    mkdir -p "$WORK_DIR"
    setup_tool_paths

    setup_keyboard
    install_base_packages
    install_exaloop
    setup_python_venv
    setup_venv_auto_activate
    install_python_dev_tools
    setup_formatting_configs
    install_python_packages
    install_pc_tools
    run_sub_setup_scripts
    check_python_packages
    setup_shell_and_permissions
    apply_runtime_device_permissions

    if is_raspberry_pi; then
        install_pishrink
    fi

    print_runtime_checks

    echo
    echo "Python venv: $VENV_DIR"
    echo "Activate with: source $VENV_DIR/bin/activate"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
    if robu_setup_report; then exit 0; else exit 1; fi
fi
