#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_common.sh"
source "$SCRIPT_DIR/rpi_detect.sh"

SYS_PYTHON="/usr/bin/python3"
ML_VENV_DIR="$HOME/work/.venvs/robu-ml"
ML_APT_DISTRIBUTIONS=()

ml_python() {
    # Use APT packages, but exclude user-site packages and inherited ROS paths.
    env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 "$ML_VENV_DIR/bin/python" "$@"
}

setup_ml_venv() {
    local status backup
    if [ -L "$ML_VENV_DIR" ]; then
        robu_record_failure 1 "ML venv" "Refusing to replace symlink: $ML_VENV_DIR"
        return 1
    fi
    if [ -d "$ML_VENV_DIR" ]; then
        if [ ! -x "$ML_VENV_DIR/bin/python" ] || [ ! -f "$ML_VENV_DIR/pyvenv.cfg" ]; then
            robu_record_failure 1 "ML venv" "Not a working venv: $ML_VENV_DIR"
            return 1
        fi
        # Migrate the old isolated venv, or local pip copies that shadow APT.
        if ml_python -c '
import importlib.metadata
from pathlib import Path
import sys
import sysconfig
config = Path(sys.prefix, "pyvenv.cfg")
if sys.prefix == sys.base_prefix or not config.is_file():
    sys.exit(1)
shared = "include-system-site-packages = true" in config.read_text().lower()
provided = {name.lower().replace("_", "-") for name in sys.argv[1:]}
paths = {sysconfig.get_paths()[key] for key in ("purelib", "platlib")}
local = {(dist.metadata.get("Name") or "").lower().replace("_", "-")
         for dist in importlib.metadata.distributions(path=paths)}
sys.exit(0 if shared and not (local & provided) else 2)
' "${ML_APT_DISTRIBUTIONS[@]}"; then
            return 0
        else
            status=$?
        fi
        if [ "$status" -ne 2 ]; then
            robu_record_failure "$status" "ML venv" "Cannot inspect $ML_VENV_DIR"
            return 1
        fi
        backup="${ML_VENV_DIR}.before-apt-$(date +%Y%m%d-%H%M%S)-$$"
        mv -- "$ML_VENV_DIR" "$backup" || {
            robu_record_failure "$?" "ML venv" "Cannot preserve previous environment"
            return 1
        }
        echo "[ROBU] Previous ML environment preserved: $backup"
    fi
    "$SYS_PYTHON" -m venv --system-site-packages "$ML_VENV_DIR" || {
        robu_record_failure "$?" "ML venv" "Cannot create $ML_VENV_DIR"
        return 1
    }
}

install_ml_packages() {
    local requirement pip_name apt_name candidate status constraints_file
    local apt_failed=false
    local -a fallback=()
    ML_APT_DISTRIBUTIONS=()
    sudo apt-get update || {
        robu_record_failure "$?" "ML APT" "Package index update failed; availability is unknown"
        return 0
    }
    sudo apt-get install -y python3-venv python3-pip python3-packaging || {
        robu_record_failure "$?" "ML APT" "Cannot install Python environment tools"
        return 0
    }
    while IFS= read -r requirement || [ -n "$requirement" ]; do
        case "$requirement" in
            ''|'#'*) continue ;;
        esac
        pip_name="${requirement%%[<>=!~]*}"
        apt_name=$(python_apt_package "$pip_name")
        if candidate=$(apt_candidate_version "$apt_name"); then
            echo "[ROBU] ML package through APT: $apt_name ($candidate)"
            if sudo apt-get install -y "$apt_name"; then
                ML_APT_DISTRIBUTIONS+=("$pip_name")
            else
                robu_record_failure "$?" "ML APT" "Installation failed: $apt_name; no pip fallback"
                apt_failed=true
            fi
        else
            status=$?
            if [ "$status" -eq 1 ]; then
                echo "[ROBU] No APT candidate for $apt_name; scheduling pip fallback: $requirement"
                fallback+=("$requirement")
            else
                robu_record_failure "$status" "ML APT" "Cannot check availability: $apt_name"
                apt_failed=true
            fi
        fi
    done < "$SCRIPT_DIR/requirements-ml.txt"
    # A missing APT installation must not be silently replaced by a pip dependency.
    if "$apt_failed"; then
        return 0
    fi
    if ! setup_ml_venv; then
        return 0
    fi
    if [ "${#fallback[@]}" -gt 0 ]; then
        constraints_file=$(mktemp) || return $?
        if ! write_python_constraints "$constraints_file" "${ML_APT_DISTRIBUTIONS[@]}"; then
            robu_record_failure 1 "ML constraints" "Cannot protect installed APT packages"
            rm -f -- "$constraints_file"
            return 0
        fi
        # Resolve all genuinely unavailable packages together, retaining APT versions.
        if ml_python -m pip install --require-virtualenv -c "$constraints_file" "${fallback[@]}"; then
            rm -f -- "$constraints_file"
        else
            robu_record_failure "$?" "ML packages" "pip fallbacks conflict with APT versions or installation failed"
            rm -f -- "$constraints_file"
            return 0
        fi
    fi
    ml_python -m pip check
    ml_python "$SCRIPT_DIR/check_python_stack.py" --ml
    ml_python -m ipykernel install --user --name robu-ml --display-name "Python (ROBU ML)" \
        --env PYTHONPATH "" --env PYTHONHOME "" --env PYTHONNOUSERSITE 1
    echo "ML environment: $ML_VENV_DIR"
    echo "Start Jupyter with: env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 \"$ML_VENV_DIR/bin/jupyter\" lab"
}

main() {
    require_ubuntu_2404
    robu_setup_start_report
    if ! is_raspberry_pi; then
        install_ml_packages
    fi
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
    if robu_setup_report; then exit 0; else exit 1; fi
fi
