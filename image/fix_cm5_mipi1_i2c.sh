#!/usr/bin/env bash
# Ubuntu CM5: CAM1/MIPI1 muss auf den I2C-Bus @70000 zeigen.
# Normal starten; geschützte Dateien werden intern mit sudo bearbeitet.
# Grundlage: dt_fix_ubuntu_cm5/ANLEITUNG_FIX.md (Basis-DTB, kein Kamera-Overlay).

DTB_PATH="/boot/firmware/bcm2712-rpi-cm5l-cm5io.dtb"
INSTALLED_SCRIPT="/usr/local/sbin/robu-fix-cm5-mipi1-i2c"
APT_HOOK_PATH="/etc/apt/apt.conf.d/99-robu-cm5-mipi1-i2c-fix"
SUDO=()
STAGING_FILE=""
HOOK_TEMP=""

log() { printf '[CM5-MIPI1] %s\n' "$*"; }
fail() { log "FEHLER: $*" >&2; exit 1; }

cleanup() {
    if [[ -n "$STAGING_FILE" ]]; then
        "${SUDO[@]}" rm -f -- "$STAGING_FILE"
    fi
    if [[ -n "$HOOK_TEMP" ]]; then
        rm -f -- "$HOOK_TEMP"
    fi
}

read_model() {
    local file
    for file in /sys/firmware/devicetree/base/model /proc/device-tree/model; do
        if [[ -r "$file" ]]; then
            tr -d '\0' < "$file"
            return 0
        fi
    done
    return 1
}

prepare_sudo() {
    if (( EUID != 0 )); then
        command -v sudo >/dev/null || fail "sudo fehlt."
        SUDO=(sudo)
        sudo -v
    fi
}

ensure_tools() {
    local apply_only="$1"
    if ! command -v fdtget >/dev/null || ! command -v fdtput >/dev/null; then
        # Der APT-Hook darf keine weitere Paketinstallation starten.
        if "$apply_only"; then
            fail "fdtget/fdtput fehlen. device-tree-compiler installieren und Fix erneut starten."
        fi
        "${SUDO[@]}" env DEBIAN_FRONTEND=noninteractive \
            apt-get install -y --no-install-recommends device-tree-compiler
    fi
    command -v fdtget >/dev/null && command -v fdtput >/dev/null ||
        fail "device-tree-compiler ist nicht verfügbar."
}

apply_dtb_fix() {
    local target current reference backup
    local wrong="/axi/pcie@120000/rp1/i2c@88000"
    local correct="/axi/pcie@120000/rp1/i2c@70000"

    target=$("${SUDO[@]}" realpath -e -- "$DTB_PATH") || fail "DTB fehlt: $DTB_PATH"
    "${SUDO[@]}" test -f "$target" || fail "Keine reguläre DTB: $target"
    current=$("${SUDO[@]}" fdtget -t s "$target" /__symbols__ i2c_csi_dsi) ||
        fail "Symbol i2c_csi_dsi fehlt oder DTB ist nicht lesbar."
    reference=$("${SUDO[@]}" fdtget -t s "$target" /__symbols__ i2c_csi_dsi1) ||
        fail "Referenzsymbol i2c_csi_dsi1 fehlt."
    [[ "$reference" == "$correct" ]] || fail "Unerwartetes CAM1-Ziel: $reference"
    "${SUDO[@]}" fdtget -p "$target" "$correct" >/dev/null ||
        fail "Der erwartete CAM1-I2C-Knoten fehlt."

    if [[ "$current" == "$correct" ]]; then
        log "MIPI1 ist bereits korrekt; DTB bleibt unverändert."
        return 0
    fi
    [[ "$current" == "$wrong" ]] || fail "Unbekannter I2C-Verweis: $current; keine Änderung."

    # Symlinks bleiben erhalten; Sicherung und Ersatz betreffen die echte Datei.
    backup=$("${SUDO[@]}" mktemp "${target}.before-mipi1-fix.XXXXXX")
    "${SUDO[@]}" cp -a -- "$target" "$backup"
    log "Original gesichert: $backup"
    STAGING_FILE=$("${SUDO[@]}" mktemp "${target}.mipi1-fix.XXXXXX")
    "${SUDO[@]}" cp -a -- "$backup" "$STAGING_FILE"
    # Nur die eine Eigenschaft ändern; keine DTB einer anderen Kernel-Version kopieren.
    "${SUDO[@]}" fdtput -t s "$STAGING_FILE" /__symbols__ i2c_csi_dsi "$correct"
    [[ $("${SUDO[@]}" fdtget -t s "$STAGING_FILE" /__symbols__ i2c_csi_dsi) == "$correct" ]] ||
        fail "Prüfung der korrigierten DTB fehlgeschlagen."
    "${SUDO[@]}" cmp -s -- "$target" "$backup" ||
        fail "Die DTB wurde während des Fixes verändert. Bitte erneut starten."
    # Im selben Verzeichnis ersetzen und Eigentümer sowie Dateirechte erhalten.
    "${SUDO[@]}" mv -f -- "$STAGING_FILE" "$target"
    STAGING_FILE=""
    "${SUDO[@]}" sync "$target"
    log "MIPI1 korrigiert: i2c_csi_dsi -> $correct. Wirksam nach dem nächsten Boot."
}

install_update_hook() {
    # Die root-ausgeführte Kopie bezieht keinen Code aus einem Benutzerverzeichnis.
    "${SUDO[@]}" install -d -o root -g root -m 0755 \
        "$(dirname "$INSTALLED_SCRIPT")" "$(dirname "$APT_HOOK_PATH")"
    if [[ $(realpath -- "${BASH_SOURCE[0]}") != "$INSTALLED_SCRIPT" ]]; then
        "${SUDO[@]}" install -o root -g root -m 0755 -- "${BASH_SOURCE[0]}" "$INSTALLED_SCRIPT"
    fi
    HOOK_TEMP=$(mktemp)
    printf 'DPkg::Post-Invoke { "%s --apply-only"; };\n' "$INSTALLED_SCRIPT" > "$HOOK_TEMP"
    "${SUDO[@]}" install -o root -g root -m 0644 -- "$HOOK_TEMP" "$APT_HOOK_PATH"
    rm -f -- "$HOOK_TEMP"
    HOOK_TEMP=""
    log "APT-Hook eingerichtet: Nach Paket-Updates wird die DTB erneut geprüft."
}

main() {
    local apply_only=false model
    case "${1:-}" in
        '') ;;
        --apply-only) apply_only=true; shift ;;
        -h|--help)
            echo "Aufruf: bash $0 [--apply-only]"
            echo "Korrigiert die CM5-Basis-DTB und installiert einen dauerhaften APT-Hook."
            echo "--apply-only: nur prüfen/korrigieren, keine Installation (für APT)."
            return 0 ;;
        *) fail "Unbekannte Option: $1" ;;
    esac
    (( $# == 0 )) || fail "Zu viele Argumente."
    model=$(read_model) || model=""
    if [[ "$model" != *"Raspberry Pi Compute Module 5"* ]]; then
        log "Kein CM5 erkannt; Fix übersprungen."
        return 0
    fi
    prepare_sudo
    ensure_tools "$apply_only"
    apply_dtb_fix
    if ! "$apply_only"; then
        install_update_hook
    fi
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    set -Eeuo pipefail
    trap cleanup EXIT
    main "$@"
fi
