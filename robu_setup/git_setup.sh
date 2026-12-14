#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/setup_common.sh"
source "$SCRIPT_DIR/rpi_detect.sh"

ROBU_RPI_WS="$HOME/work/.robu"
RESCUE_MAZE_REPO="mlieschnegg/rcj-rescue-maze"
RESCUE_MAZE_DIR="$HOME/work/rcj-rescue-maze"

append_once() {
    local line="$1"
    if ! grep -Fqx "$line" "$HOME/.bashrc" 2>/dev/null; then
        echo "$line" >> "$HOME/.bashrc"
    fi
}

setup_autostart() {
    mkdir -p "$HOME/.config/autostart"

    cat > "$HOME/.config/autostart/robu.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=ROBU-RPI-Autostart
Comment=Startet mein Skript beim Anmelden
Exec=bash -c "$HOME/work/.robu/autostart/autostart.sh"
Terminal=false
X-KDE-Autostart-enabled=true
X-GNOME-Autostart-enabled=true
StartupNotify=false
EOF
}

ensure_github_auth() {
    if gh auth status --hostname github.com &>/dev/null; then
        return 0
    fi

    if [ -f "$HOME/.gh_token" ]; then
        if gh auth login --hostname github.com --with-token < "$HOME/.gh_token"; then
            return 0
        fi
    fi

    echo "Skipping repository clone: GitHub authentication required. Run: gh auth login --hostname github.com"
    return 1
}

install_packages() {
    sudo apt install -y git gh
}

clone_repositories() {
    mkdir -p "$HOME/work" || return $?
    if [ ! -d "$ROBU_RPI_WS/.git" ]; then
        git clone https://github.com/mlieschnegg/robu_rpi_ws "$ROBU_RPI_WS"
    fi

    if [ -d "$RESCUE_MAZE_DIR/.git" ]; then
        return 0
    fi

    if ! ensure_github_auth; then
        return 0
    fi

    local can_read
    if ! can_read=$(gh api --hostname github.com "repos/$RESCUE_MAZE_REPO" --jq '.permissions.pull // false'); then
        echo "Skipping repository clone: unable to verify access to $RESCUE_MAZE_REPO."
        return 0
    fi
    if [ "$can_read" != "true" ]; then
        echo "Skipping repository clone: the GitHub account has no read access to $RESCUE_MAZE_REPO."
        return 0
    fi

    # Use the verified GitHub credentials for the HTTPS clone as well.
    gh auth setup-git --hostname github.com || return $?
    git clone "https://github.com/$RESCUE_MAZE_REPO.git" "$RESCUE_MAZE_DIR"
}

setup_shell_environment() {
    append_once '[ -f "$HOME/work/.robu/install/setup.bash" ] && source "$HOME/work/.robu/install/setup.bash"'
}

install_raspberry_pi_compiler_fix() {
    if is_raspberry_pi; then
        sudo apt install -y --reinstall libstdc++-13-dev g++-13
    fi
}

main() {
    echo "Installing git, cloning ROBU and cloning rcj-rescue-maze if authorized"
    echo "Please wait..."
    install_packages
    clone_repositories
    setup_autostart
    setup_shell_environment
    install_raspberry_pi_compiler_fix

    git config --global user.email "rcj@htl-kaindorf.at"
    git config --global user.name "RCJ"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    main "$@"
    if robu_setup_report; then exit 0; else exit 1; fi
fi
