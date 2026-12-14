# MAX98357A: Lautsprecher am Raspberry Pi / Robuboard

Grundlage ist das Protokoll von Gruppe 3 (Jan Treuer und Jonas Scheucher),
„Lautsprecher mit Rasberry Pi verbinden“. Diese Fassung korrigiert die unten
aufgeführten Punkte und beschreibt das automatische Setup auf Ubuntu 24.04 LTS.

## Automatische Installation

Als normaler Benutzer ausführen:

```bash
bash ~/work/.robu/robu_setup/rpi_setup.sh
```

Installiert werden `alsa-utils` (`aplay`, `speaker-test`), `libasound2-plugins`,
`libportaudio2`, `libsndfile1`, `ffmpeg` (einschließlich `ffplay`), `mpg123`,
NumPy und CFFI über APT. `sounddevice` und `soundfile` werden zuerst als
`python3-sounddevice` bzw. `python3-soundfile` über APT gesucht. Nur ohne
APT-Kandidaten greift der gemeinsame pip-Fallback; die NumPy-Version bleibt
geschützt. Die ROBU-venv greift auf diese Systempakete zu.

Der Benutzer wird Mitglied von `audio`. Systemänderungen verwenden intern
`sudo`; Audioprogramme werden danach ohne sudo gestartet. `setup_i2s_audio.py`
aktualisiert nur die Audioeinstellungen in `/boot/firmware/config.txt`, legt
vor Änderungen eine Sicherung `config.txt.before-i2s-*` an und erhält andere
Boot-Einstellungen, Symlinks sowie Eigentümer und Dateirechte. Ein fehlendes
Overlay oder eine andere erkannte I2S-Audiokonfiguration wird als Fehler gemeldet.

Nach erfolgreichem Setup neu starten. Dadurch werden das Overlay und die neue
Gruppenzugehörigkeit aktiv. Während der Installation wird kein Ton abgespielt.

## Verkabelung

Vor Änderungen herunterfahren und stromlos machen. Die Zuordnung aus dem
Schülerprotokoll ist korrekt:

| MAX98357A-Modul | Physischer Pi-Pin | BCM-GPIO |
| --- | --- | --- |
| VIN | 2 (5 V) | – |
| GND | 6 | – |
| BCLK | 12 | 18 |
| LRC / LRCLK | 35 | 19 |
| DIN | 40 | 21 |

Der Lautsprecher wird ausschließlich zwischen den beiden Verstärkerausgängen
angeschlossen, keiner davon an GND. Die Plus-/Minus-Markierung beibehalten;
bei mehreren Lautsprechern ist die relative Polung für die Phase relevant.

SD darf nur offen bleiben, wenn das verwendete Breakout den nötigen Pull-up
bereits besitzt. Der nackte IC hat einen Pull-down und kann sonst abgeschaltet
bleiben. Bei anderen Modulen deren Schaltplan prüfen. GAIN kann für 9 dB offen
bleiben. [Adafruit-Pinbeschreibung](https://learn.adafruit.com/adafruit-max98357-i2s-class-d-mono-amp/pinouts)

GPIO18/19/21 dürfen nicht gleichzeitig für andere Funktionen verwendet werden.
Insbesondere verwenden die älteren Beispiele `ledstrip_sub.py` und
`rgbstrip_sub.py` GPIO21 für LEDs und können so nicht parallel zu I2S laufen.
Die Robuboard-SPI-LED-Ansteuerung über GPIO10 ist davon zu unterscheiden.

## Boot-Konfiguration

Die Repository-Datei `config/config.txt` enthält vor den Overlays:

```ini
dtparam=audio=off
```

Am Ende steht ausdrücklich wieder `[all]`, damit die Einstellung nicht nur im
vorangehenden `[cm5]`-Abschnitt gilt:

```ini
[all]
dtoverlay=hifiberry-dac
```

Das Overlay schaltet den I2S-Controller selbst ein; zusätzliches
`dtparam=i2s=on` ist dafür nicht nötig.
[Overlay-Quelle](https://github.com/raspberrypi/linux/blob/rpi-6.6.y/arch/arm/boot/dts/overlays/hifiberry-dac-overlay.dts)

Das alternative `max98357a`-Overlay würde ohne zusätzliche Parameter GPIO4 für
SD verwenden. GPIO4/5 sind in unserer CM5-Konfiguration bereits für Dynamixel
UART2 belegt. Deshalb bleibt es beim im Protokoll getesteten `hifiberry-dac`.
[MAX98357A-Overlay](https://github.com/raspberrypi/linux/blob/rpi-6.6.y/arch/arm/boot/dts/overlays/max98357a-overlay.dts)

`audio=off` betrifft das alte Onboard-Audiogerät. HDMI kann über KMS weiterhin
als Soundkarte erscheinen; die I2S-Karte ist deshalb nicht zwangsläufig Karte 0.
Es wird kein globales ALSA-Standardgerät und kein zusätzlicher Soundserver erzwungen.

## Prüfen und abspielen

Nach dem Neustart, in einer neuen Sitzung:

```bash
id -nG
aplay -l
python3 -m sounddevice
```

In der Liste wird `sndrpihifiberry` erwartet. Falls die tatsächliche Karten-ID
abweicht, die folgenden Befehle daran anpassen; keine feste Kartennummer verwenden.
Dateien zunächst leise und als Stereo-PCM mit 48 kHz erzeugen:

```bash
ffmpeg -i mein_song.mp3 -af 'highpass=f=200,volume=0.1' \
  -ar 48000 -ac 2 -c:a pcm_s16le leise.wav
aplay -D 'plughw:CARD=sndrpihifiberry,DEV=0' leise.wav
```

FFmpeg fragt vor dem Überschreiben einer vorhandenen Ausgabedatei nach.
Die geringe Startamplitude ist ein Testwert und keine garantierte Leistungsgrenze.
Bei Verzerrungen Wiedergabe beenden und Verkabelung, Pegel sowie Versorgung prüfen.

MP3 direkt über ALSA abspielen:

```bash
mpg123 -o alsa -a 'plughw:CARD=sndrpihifiberry,DEV=0' --stereo -r 48000 -f 2000 mein_song.mp3
```

Für andere Formate kann FFmpeg ebenfalls eine Stereo-WAV erzeugen. `ffplay`
verwendet das im Desktop/Audio-System gewählte Ausgabegerät; ohne Auswahl ist
die Wiedergabe über den MAX98357A nicht garantiert. Die Konvertierung mit
anschließendem `aplay -D ...` wählt die I2S-Karte ausdrücklich.

Ein kurzer Python-Test wird nur manuell ausgeführt:

```python
import numpy as np
import sounddevice as sd

device = next(i for i, d in enumerate(sd.query_devices())
              if 'hifiberry' in d['name'].lower() and d['max_output_channels'] >= 2)
rate = 48000
t = np.arange(int(rate * 0.3)) / rate
tone = (0.02 * np.sin(2 * np.pi * 440 * t)).astype(np.float32)
stereo = np.column_stack((tone, tone))
sd.play(stereo, samplerate=rate, device=device, blocking=True)
```

Für kleine WAV-/FLAC-Dateien kann `soundfile.read(..., always_2d=True)` die Daten
für `sounddevice` liefern. Abtastrate und Kanalzahl des Ausgabegeräts beachten.
[sounddevice-API](https://python-sounddevice.readthedocs.io/en/latest/api/convenience-functions.html)

## Korrekturen am Schülerprotokoll

- SSH und SCP benötigen ein `@`: `ssh robu@192.168.8.125` bzw.
  `scp "C:\Pfad\mein_song.wav" robu@192.168.8.125:~/`. `ipconfig` zeigt die
  Adresse des eigenen Windows-Rechners, nicht automatisch die des Pi.
- Kein ungezieltes `pip install sounddevice numpy`: APT zuerst, NumPy aus APT
  beibehalten und nur das fehlende Paket über den Setup-Fallback installieren.
- Die ersten beiden GAIN-Zuordnungen sind vertauscht: **direkt an VIN = 6 dB**,
  **über 100 kΩ an VIN = 3 dB**. Offen = 9 dB, direkt GND = 12 dB und
  100 kΩ nach GND = 15 dB stimmen.
  [GAIN-Referenz](https://learn.adafruit.com/adafruit-max98357-i2s-class-d-mono-amp/pinouts)
- Die Rechnung `sqrt(2 W * 8 Ω) = 4 V RMS` stimmt für die angenommene ohmsche
  Last. Die Lautsprecherangabe allein legt aber weder Spitzen-/Dauerbelastbarkeit
  noch eine universell sichere Leistung von 1 W fest.
- `volume=0.4` bedeutet im linearen Bereich 40 % Amplitude bzw. 16 % der
  vorherigen Leistung. Daraus folgt keine feste Watt-Grenze: Eingangspegel,
  Verstärkung, Signal, Clipping und frequenzabhängige Impedanz spielen mit.
  Auch die Vorwiderstandsrechnung ist nur ein vereinfachtes ohmsches Modell.
  Sie ist keine allgemeine Leistungsabsicherung des Lautsprechers.
- Im Protokoll fehlt der angekündigte Inhalt von `ton_test.py`; oben ist ein
  kurzer, ausdrücklich manuell zu startender Test enthalten.

Die Verstärker-Leistungsangaben hängen unter anderem von Last, Versorgung und
Verzerrungsgrenze ab. Grundlage für die elektrische Auslegung ist das
[MAX98357A-Datenblatt](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf).
