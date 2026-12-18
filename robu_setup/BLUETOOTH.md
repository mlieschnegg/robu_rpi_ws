# AceGamer-Controller am CM5

## Installation auf einem frischen Image

Unterstützt: Raspberry Pi mit Ubuntu 24.04 und Ubuntu BlueZ 5.72.
Als normaler Image-Benutzer ausführen:

```bash
bash ~/work/.robu/robu_setup/rpi_setup.sh
```

Das Pi-Setup installiert die Bluetooth-Erweiterung und aktiviert sie beim
nächsten Neustart. Die Geräteberechtigung wird beim Verbinden angewendet.

Nur Bluetooth einrichten und sofort aktivieren (trennt Bluetooth-Verbindungen):

```bash
bash ~/work/.robu/robu_setup/bluetooth_setup.sh
```

Bei laufender Robotersteuerung stattdessen `--no-restart` ergänzen. Dann werden
nur die Dateien und der Autostart eingerichtet; aktuelle Verbindungen bleiben
bestehen. Der nächste Neustart aktiviert die Einrichtung.

## Automatisch koppeln – keine MAC-Eingabe nötig

Nach der Installation bzw. dem Neustart den Controller mit **SHARE + HOME**
in den Pairing-Modus bringen (schnelles Blinken), dann als normaler Benutzer:

```bash
bash ~/work/.robu/robu_setup/pair_controller.sh
```

Das Skript verwendet intern `sudo`. Es schaltet den Bluetooth-Adapter ein,
sucht standardmäßig 20 Sekunden nach dem Namen **Wireless Controller**
(ohne Beachtung der Groß-/Kleinschreibung) und ermittelt dessen Adresse.
Ein nicht mehr erreichbarer Eintrag aus einer alten Geräteliste reicht nicht
als Fund. Ein bereits verbundener passender Controller wird ebenfalls erkannt.

Bei genau einem Treffer führt es **Trust → Pair → Connect** aus. Bestehende
Kopplungsschlüssel werden nicht gelöscht; bereits gekoppelte Geräte werden nicht
nochmals gepairt. Danach wird geprüft, ob tatsächlich ein Linux-Joystick
angelegt wurde. Eine LED oder `Connected: yes` allein reicht nicht aus.

Die gefundene Adresse wird für den BlueZ-Workaround, den Wiederverbindungshelfer
und die gezielte Geräteberechtigung übernommen. Ein Neubau wegen einer anderen
MAC ist nicht erforderlich. Es ist jeweils ein Controller für diesen Workaround
konfiguriert. Zum Wiederverbinden genügt danach **HOME**. Zum Ausschalten HOME
halten, bis die LED erlischt.

Falls mehrere passende Geräte auftauchen, verlangt das Skript eine Auswahl.
Ohne interaktives Terminal bricht es in diesem Fall ab; es vertraut nicht
pauschal allen gefundenen Geräten. Optional kann die Auswahl eingeschränkt werden:

```bash
bash ~/work/.robu/robu_setup/pair_controller.sh --address AA:BB:CC:DD:EE:FF
bash ~/work/.robu/robu_setup/pair_controller.sh --adapter hci0 --timeout 30
```

Nur suchen, ohne Trust, Pairing oder Änderung der Zieladresse:

```bash
bash ~/work/.robu/robu_setup/pair_controller.sh --scan-only
```

Der automatische Agent gilt nur für den ausgewählten Controller und ersetzt
keinen globalen Pairing-Agenten anderer Anwendungen. Geräte mit zusätzlicher
PIN-Eingabe benötigen eine manuelle Kopplung über `bluetoothctl`.

Die Schlüssel entstehen zwischen Controller und Bluetooth-Adapter. Auf einem
frischen Image bzw. nach dem Zurücksetzen des Controllers ist die einmalige
Kopplung daher weiterhin nötig. Vor dem Pairing die aktuelle Installer-Fassung
verwenden. Bei einer noch nicht aktivierten Neuinstallation schaltet das
Pairing-Skript vor dem Scan auf die installierte BlueZ-Version um; dabei kann
Bluetooth kurz getrennt werden. Ein anderes Controller-Modell ist durch den
Test dieses AceGamer nicht automatisch abgedeckt.

Optional bleibt beim Setup `--controller-address MAC` bzw.
`ROBU_CONTROLLER_MAC` für eine vorab bekannte Adresse verfügbar. Standardmäßig
ist zunächst der getestete Controller `13:88:21:24:C4:E2` voreingestellt; das
Pairing-Skript ersetzt diese Einstellung durch den tatsächlich gefundenen MAC.

## Prüfung und ROS

```bash
systemctl status bluetooth acegamer-reconnect
journalctl -u acegamer-reconnect -b --no-pager
bluetoothctl info 13:88:21:24:C4:E2
ls -l /dev/input/js*
```

Der Helfer sollte `AceGamer HID profile connected` melden. Linux muss einen
Joystick anlegen; auf dem getesteten CM5 war es `/dev/input/js0`. Wenn mehrere
Joysticks angeschlossen sind, kann die Nummer abweichen. Die udev-Regel ordnet
nur die Eingabegeräte der konfigurierten MAC-Adresse dem Image-Benutzer und
seiner primären Gruppe mit Modus `0660` zu. Andere Eingabegeräte bleiben
unverändert. Der einzeln aufgerufene Installer unterstützt dafür `--user robu`.

Im Rescue-Maze-Projekt verlangt `joy_teleop.yaml` zum Fahren die gedrückte
Freigabetaste 0 (normalerweise **X/Kreuz**) und den linken Stick. Einträge wie
`Opened joystick: Wireless Controller` und `Action Drive/Rotate` im ROS-Log
belegen bereits die Weitergabe von Eingaben an ROS. Fehlende Fahrbewegung kann
danach weiterhin an der Teleop-Freigabe oder der Verbindung zum Teensy liegen.

## Warum die Erweiterung nötig ist

Der getestete PS4-Nachbau fordert den HID-Steuerkanal an, bevor die
Verschlüsselung bereit ist. Linux lehnt diesen Kanal ab. Der Helfer wartet nach
der Funkverbindung 350 ms und fordert das HID-Profil des vertrauten, gekoppelten,
nicht blockierten Controllers erneut an.

Danach öffnen Controller und BlueZ ohne Korrektur gleichzeitig den
Interrupt-Kanal. Der Patch gibt dem vom Controller geöffneten Kanal 250 ms
Vorrang. Er greift ausschließlich bei der konfigurierten, gekoppelten
MAC-Adresse. Diese steht zur Laufzeit in der root-verwalteten Datei
`/usr/local/share/acegamer-bluetooth/controller-address`. Eine fehlende oder
ungültige Datei aktiviert den Workaround für kein Gerät. Die bestehenden
Kopplungs- und Verschlüsselungsprüfungen bleiben
aktiv. Die Originaldatei `/usr/libexec/bluetooth/bluetoothd` wird nicht ersetzt.

Getestet am CM5: Ubuntu-Paket `5.72-0ubuntu5.8`, Kernel `6.8.0-1068-raspi`.
HOME-Wiederverbindung erzeugte einen Joystick und nachweislich Tasten- und
Achsenereignisse. Das ist kein Test eines kompletten neuen Images und keine
Garantie für andere Controller oder BlueZ-Versionen.

## APT-Pakete und Image-Voraussetzungen

`bluetooth_setup.sh`, auch als Schritt von `rpi_setup.sh`, installiert ausdrücklich:

- Basis und Laufzeit: `ca-certificates`, `bluez`, `dbus`, `udev`, `systemd`,
  `systemd-dev`, `python3`, `python3-dbus`, `python3-gi`, `gir1.2-glib-2.0`.
- Build und Quellen: `build-essential`, `pkg-config`, `dpkg-dev`, `patch`,
  `xz-utils`, `libglib2.0-dev`, `libdbus-1-dev`, `libudev-dev`, `libsystemd-dev`,
  `libusb-1.0-0-dev`.

Nach APT prüft es Python-Importe einschließlich TLS/GLib und die erforderlichen
pkg-config-Einträge. Es verlässt sich dafür nicht auf die ROBU-venv. Zusätzliche
Build-Abhängigkeiten für deaktivierte BlueZ-Funktionen wie OBEX/Mesh/Client sind
nicht nötig; die Konfiguration wird mit genau diesen Optionen gebaut.
[BlueZ-5.72-Buildkonfiguration](https://github.com/bluez/bluez/blob/5.72/configure.ac)

Vorausgesetzt sind Ubuntu Server **24.04** auf dem Raspberry, Internetzugang,
ein funktionierender Bluetooth-Adapter und sudo für den Image-Benutzer. Der
Source-Build wurde auf dem vorhandenen CM5 erfolgreich wiederholt. Ein komplett
frisch geflashtes Image und die Erstkopplung darauf wurden noch nicht praktisch
getestet. Andere Ubuntu-/BlueZ-Versionen werden nicht als unterstützt zugesagt.

## Build, Updates und Rückweg

Der Installer lädt das zur installierten Ubuntu-Paketversion passende
Quellpaket über HTTPS vom offiziellen Ubuntu-Mirror. Er überprüft die
Archivgrößen und SHA256-Werte aus dessen `.dsc`, behält die Ubuntu-Patches bei
und wendet den eigenen Patch ohne Fuzz an. Der Build läuft ohne Rootrechte mit
standardmäßig zwei Jobs; `--jobs 1` reduziert den Speicherbedarf. Andere
BlueZ-Hauptversionen werden nicht automatisch gepatcht. Ein fehlgeschlagener
Download oder Build aktiviert keinen neuen Dienst.

Quellarchive, angewendeter Patch und Manifest liegen nach der Installation in
`/usr/local/share/acegamer-bluetooth/`. Das angepasste Programm und der Helfer
liegen in `/usr/local/libexec/acegamer/`. Die systemd-Erweiterung liegt in
`/etc/systemd/system/bluetooth.service.d/acegamer.conf`.

Der Starter prüft Ubuntu-Paketversion und Prüfsumme des angepassten Programms.
Nach einem BlueZ-Paketupdate verwendet der nächste Dienststart automatisch
wieder die Ubuntu-Version. Für den Workaround dann den Installer erneut
ausführen; bei einer inkompatiblen Quellversion ist eine erneute Prüfung nötig.
Ein bereits laufender Prozess wechselt sein Programm erst beim Dienstneustart.

Zurück zur Ubuntu-Version (trennt die Bluetooth-Verbindung):

```bash
sudo /usr/local/sbin/acegamer-bluetooth-rollback
```

Dabei werden der Helfer deaktiviert und die ROBU-Dienstüberschreibung entfernt.
Die Kopplungsschlüssel bleiben erhalten. Quellarchive und Programme bleiben zur
Nachvollziehbarkeit auf der Platte; die gezielte Geräteberechtigung bleibt
ebenfalls bestehen. `/etc/bluetooth/input.conf` wird vom Installer nicht geändert.
