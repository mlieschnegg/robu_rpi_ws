#!/bin/bash

# Continue independent setup commands and retain every unhandled failure.
set +e
set -E
set -o pipefail
ROBU_SETUP_FAILURES=()

# Apply the same PATH cleanup now, before any child script builds ROS packages.
source "$(dirname "${BASH_SOURCE[0]}")/../config/shell/tool_paths.sh"

robu_record_failure() {
    local status="$1"
    local location="$2"
    local command_text="$3"
    local failure="${location}: ${command_text} (exit ${status})"
    ROBU_SETUP_FAILURES+=("$failure")
    # Arrays in child shells cannot update the parent shell's summary.
    if [ -n "${ROBU_SETUP_FAILURE_LOG:-}" ]; then
        printf '%s\0' "$failure" >> "$ROBU_SETUP_FAILURE_LOG" ||
            printf '[ROBU] Cannot write to the shared failure summary.\n' >&2
    fi
    printf '[ROBU] ERROR: %s: %s (exit %s); continuing.\n' \
        "$location" "$command_text" "$status" >&2
}

trap 'robu_record_failure "$?" "${BASH_SOURCE[0]}:${LINENO}" "$BASH_COMMAND"' ERR

robu_setup_cleanup_report() {
    if [ "${ROBU_SETUP_REPORT_PID:-}" = "$BASHPID" ]; then
        rm -f -- "$ROBU_SETUP_FAILURE_LOG"
    fi
}

robu_setup_start_report() {
    if [ -f "${ROBU_SETUP_FAILURE_LOG:-}" ]; then
        return 0
    fi
    if ROBU_SETUP_FAILURE_LOG=$(mktemp "${TMPDIR:-/tmp}/robu-setup-failures.XXXXXX"); then
        export ROBU_SETUP_FAILURE_LOG
        ROBU_SETUP_REPORT_PID="$BASHPID"
        trap robu_setup_cleanup_report EXIT
        if [ "${#ROBU_SETUP_FAILURES[@]}" -gt 0 ]; then
            printf '%s\0' "${ROBU_SETUP_FAILURES[@]}" >> "$ROBU_SETUP_FAILURE_LOG"
        fi
    else
        robu_record_failure "$?" "Setup summary" "Cannot create shared failure summary"
    fi
}

robu_setup_report() {
    local -a failures=("${ROBU_SETUP_FAILURES[@]}")
    local error_color="" reset_color=""
    if [ "${ROBU_SETUP_REPORT_PID:-}" = "$BASHPID" ] && [ -f "$ROBU_SETUP_FAILURE_LOG" ]; then
        mapfile -d '' -t failures < "$ROBU_SETUP_FAILURE_LOG"
    fi
    if [ "${#failures[@]}" -eq 0 ]; then
        echo "[ROBU] Setup completed successfully."
        return 0
    fi
    if [ -t 2 ] && [ -z "${NO_COLOR+x}" ]; then
        error_color=$'\033[1;31m'
        reset_color=$'\033[0m'
    fi
    printf '\n%s[ROBU] Setup finished with %s failure(s). Review and retry:\n' \
        "$error_color" "${#failures[@]}" >&2
    printf '  - %s\n' "${failures[@]}" >&2
    printf '%s' "$reset_color" >&2
    return 1
}

robu_run_setup_script() {
    local script="$1"
    # A separate shell keeps exits and shell options inside the child script.
    if bash "$script"; then
        return 0
    else
        robu_record_failure "$?" "$script" "Setup script failed"
    fi
}

robu_os_info() (
    # Read the actual distribution, not ID_LIKE or an inherited environment value.
    ID="" VERSION_ID="" PRETTY_NAME=""
    [ -r /etc/os-release ] || exit 1
    source /etc/os-release || exit 1
    printf '%s\n' "$ID" "$VERSION_ID" "$PRETTY_NAME"
)

require_ubuntu_2404() {
    local -a info=()
    mapfile -t info < <(robu_os_info)
    if [ "${info[0]:-}" = ubuntu ] && [ "${info[1]:-}" = 24.04 ]; then
        return 0
    fi
    if [ -t 2 ] && [ -z "${NO_COLOR+x}" ]; then
        printf '\033[1;31m' >&2
    fi
    printf '\n%s\n' \
        '##############################################################################' \
        '##############################################################################' \
        '               STOPP! FALSCHES BETRIEBSSYSTEM! INSTALLATION ABGEBROCHEN!' \
        '' \
        '               ERLAUBT: NUR UBUNTU 24.04 LTS + ROS 2 JAZZY LTS' \
        '' \
        "  Erkannt: ${info[2]:-unbekannt} (ID: ${info[0]:-unbekannt}, Version: ${info[1]:-unbekannt})" \
        '  Bitte Ubuntu 24.04 LTS installieren und das Setup dort erneut starten.' \
        '  Bei einem anderen Betriebssystem werden LI und SH dich nicht supporten. :-)' \
        '  Auf diesem System werden keine weiteren Installationsschritte ausgeführt.' \
        '' \
        '##############################################################################' \
        '##############################################################################' >&2
    if [ -t 2 ] && [ -z "${NO_COLOR+x}" ]; then
        printf '\033[0m' >&2
    fi
    # An unsupported OS is a fatal prerequisite, unlike a failed optional package.
    exit 1
}

source_ros_environment() {
    require_ubuntu_2404
    if [ "${1:-jazzy}" != jazzy ]; then
        echo "[ROBU] Only ROS 2 Jazzy is permitted." >&2
        return 1
    fi
    # Noninteractive ~/.bashrc commonly returns before appended ROS setup lines.
    source /opt/ros/jazzy/setup.bash
}

debian_package_is_installed() {
    local status
    if status=$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null); then
        [ "$status" = installed ]
    else
        return 1
    fi
}

ubuntu_desktop_is_installed() {
    local package
    # Detect installed desktop packages even over SSH, where DISPLAY may be empty.
    for package in ubuntu-desktop ubuntu-desktop-minimal ubuntu-desktop-raspi; do
        if debian_package_is_installed "$package"; then
            return 0
        fi
    done
    # A desktop may still be present after its metapackage was removed.
    debian_package_is_installed ubuntu-session && debian_package_is_installed gnome-shell
}

apt_candidate_version() {
    local output candidate
    if output=$(LC_ALL=C apt-cache policy "$1"); then
        candidate=$(awk '/^[[:space:]]*Candidate:/ { print $2; exit }' <<< "$output")
        if [ -n "$candidate" ] && [ "$candidate" != '(none)' ]; then
            printf '%s\n' "$candidate"
            return 0
        fi
        return 1
    fi
    return 2
}

python_apt_package() {
    case "${1,,}" in
        cv2|opencv-python|opencv-contrib-python) echo python3-opencv ;;
        sklearn|scikit-learn) echo python3-sklearn ;;
        pyqt5) echo python3-pyqt5 ;;
        pil|pillow) echo python3-pil ;;
        rpi_ws281x|rpi-ws281x) echo python3-rpi-ws281x ;;
        qwiic_vl53l5cx) echo python3-sparkfun-qwiic-vl53l5cx ;;
        adafruit_vl53l1x) echo python3-adafruit-circuitpython-vl53l1x ;;
        *) printf 'python3-%s\n' "${1//_/-}" ;;
    esac
}

write_python_constraints() {
    env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 \
        "${SYS_PYTHON:-/usr/bin/python3}" "$SCRIPT_DIR/write_python_constraints.py" "$@"
}

install_python_package() {
    local target="$1" module="$2" pip_name="$3" apt_name="$4"
    local candidate status interpreter constraint_file
    interpreter="${SYS_PYTHON:-/usr/bin/python3}"
    if [ "$target" = venv ]; then
        interpreter="$VENV_DIR/bin/python"
        if [ ! -x "$interpreter" ]; then
            robu_record_failure 1 "Python package $module" "Missing venv: $VENV_DIR"
            return 0
        fi
    fi
    if candidate=$(apt_candidate_version "$apt_name"); then
        echo "[ROBU] Installing Python package through APT: $apt_name ($candidate)"
        sudo apt-get install -y "$apt_name" || {
            robu_record_failure "$?" "APT Python package" "Installation failed: $apt_name; no pip fallback for an APT error"
            return 0
        }
        env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 \
            "$interpreter" -c "import ${module}"
        return 0
    else
        status=$?
        if [ "$status" -ne 1 ]; then
            robu_record_failure "$status" "APT Python package" "Cannot check availability: $apt_name"
            return 0
        fi
    fi
    if env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 \
        "$interpreter" -c "import ${module}" >/dev/null 2>&1; then
        echo "[ROBU] Python package already present: $module"
        return 0
    fi
    echo "[ROBU] No APT candidate for $apt_name; pip fallback: $pip_name"
    constraint_file=$(mktemp) || return $?
    if write_python_constraints "$constraint_file"; then
        if [ "$target" = system ]; then
            sudo -H env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 \
                "$interpreter" -m pip install --break-system-packages -c "$constraint_file" "$pip_name"
        else
            env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 \
                "$interpreter" -m pip install --require-virtualenv -c "$constraint_file" "$pip_name"
        fi
    else
        robu_record_failure "$?" "Python constraints" "Cannot protect APT packages for $module"
    fi
    rm -f -- "$constraint_file"
}

install_system_python_pkg_if_missing() {
    install_python_package system "$1" "${2:-$1}" "${3:-$(python_apt_package "$1")}"
}

install_venv_python_pkg_if_missing() {
    install_python_package venv "$1" "${2:-$1}" "${3:-$(python_apt_package "$1")}"
}

install_python_dev_tools() {
    if [ ! -x "$VENV_DIR/bin/python" ]; then
        robu_record_failure 1 "Python development tools" "Missing venv: $VENV_DIR"
        return 0
    fi

    local requirement candidate status
    while IFS= read -r requirement || [ -n "$requirement" ]; do
        case "$requirement" in
            ''|'#'*) continue ;;
        esac
        if candidate=$(apt_candidate_version ruff); then
            if dpkg --compare-versions "$candidate" ge 0.17.0 &&
               dpkg --compare-versions "$candidate" lt 0.18.0; then
                if sudo apt-get install -y ruff; then
                    ln -sf /usr/bin/ruff "$VENV_DIR/bin/ruff"
                else
                    robu_record_failure "$?" "Ruff" "APT installation failed; no pip fallback"
                fi
                continue
            fi
            echo "[ROBU] APT Ruff $candidate does not meet the project's >=0.17,<0.18 requirement."
        else
            status=$?
            if [ "$status" -ne 1 ]; then
                robu_record_failure "$status" "Ruff" "Cannot check APT availability"
                continue
            fi
        fi
        "$VENV_DIR/bin/python" -m pip install --require-virtualenv "$requirement"
    done < "$SCRIPT_DIR/requirements-dev.txt"

    # Firmware development runs on the PC; clang-format 19 has no Linux ARM wheel.
    if ! is_raspberry_pi; then
        if candidate=$(apt_candidate_version clang-format-19); then
            if sudo apt-get install -y clang-format-19; then
                ln -sf /usr/bin/clang-format-19 "$VENV_DIR/bin/clang-format"
            else
                robu_record_failure "$?" "clang-format" "APT installation failed; no pip fallback"
            fi
        else
            status=$?
            if [ "$status" -eq 1 ]; then
                "$VENV_DIR/bin/python" -m pip install --require-virtualenv "clang-format==19.1.7"
            else
                robu_record_failure "$status" "clang-format" "Cannot check APT availability"
            fi
        fi
    fi
    "$VENV_DIR/bin/ruff" --version
}

setup_formatting_configs() {
    "$SYS_PYTHON" "$SCRIPT_DIR/setup_formatting.py" --work-dir "$WORK_DIR"
}

setup_tool_paths() {
    "$SYS_PYTHON" "$SCRIPT_DIR/setup_tool_paths.py" "$@"
}

install_vscode_extensions() {
    if ! command -v code >/dev/null 2>&1; then
        robu_record_failure 1 "VS Code extensions" "The code command is unavailable"
        return 0
    fi
    local extension
    while IFS= read -r extension || [ -n "$extension" ]; do
        case "$extension" in
            ''|'#'*) continue ;;
        esac
        code --install-extension "$extension"
    done < "$SCRIPT_DIR/vscode_extensions.txt"
}
