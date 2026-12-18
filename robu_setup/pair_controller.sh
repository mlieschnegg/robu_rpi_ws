#!/bin/bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    exec /usr/bin/python3 "$SCRIPT_DIR/pair_bluetooth_controller.py" "$@"
fi
exec sudo /usr/bin/python3 "$SCRIPT_DIR/pair_bluetooth_controller.py" "$@"
