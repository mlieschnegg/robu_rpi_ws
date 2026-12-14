# Python für ROS und PlatformIO

Das Setup trennt die Werkzeuge auf **PC und Raspberry Pi**:

Vorgeschrieben sind **Ubuntu 24.04 LTS und ROS 2 Jazzy LTS**. Das Hauptskript
und die ROS-Setup-Skripte lehnen andere Betriebssysteme vor der Installation ab.

| Werkzeug | Python-Umgebung |
| --- | --- |
| ROS und `/usr/bin/colcon` | System-Python `/usr/bin/python3`; ROS-Pakete über APT |
| `pio` und `platformio` | Eigene Umgebung `~/.platformio/penv` |
| Ruff und weitere Entwicklungswerkzeuge | `~/work/.venvs/robu` mit `--system-site-packages` |
| Jupyter, TensorFlow/Keras, SciPy und OpenCV auf dem PC | `~/work/.venvs/robu-ml` mit APT-Systempaketen; ohne Benutzerpakete/ROS-Python-Pfade |

**Nie `~/.platformio/penv/bin` zum globalen `PATH` hinzufügen.** Sonst können
`python3` und `colcon` aus dieser Umgebung kommen; ROS fehlen dann beispielsweise
NumPy und andere Systempakete. Eine venv muss dafür nicht aktiviert sein.

Das Setup verlinkt nur die PlatformIO-Starter nach `~/.local/bin`. Diese verwenden
weiterhin ihr eigenes Python. `config/shell/tool_paths.sh` bereinigt den `PATH`
und wird aus `.bashrc` geladen. Bekannte alte Einträge werden entfernt, sonstige
Shell-Einstellungen und eigene Starter-Dateien bleiben erhalten. Die ursprüngliche
`.bashrc` wird einmalig als `.bashrc.pre-robu-tool-paths.bak` gesichert.

`microros_setup.sh` prüft zuerst APT auf einen passenden PlatformIO-Core (>=6).
Die alte Core-4-Version aus Ubuntu 24.04 genügt nicht; dann bleibt die eigene
Core-Umgebung der Fallback. Alle
ROS-Builds in den angepassten Setup-Skripten verwenden ausdrücklich `/usr/bin/colcon`.
Die ROBU-Entwicklungs-venv bleibt nutzbar und kann auf die Systempakete zugreifen.
Fehler werden gemeldet; nachfolgende unabhängige Installationsschritte laufen weiter.

## NumPy und OpenCV

Für angeforderte Python-Pakete wird zuerst der APT-Kandidat geprüft. Ein
vorhandenes APT-Paket wird darüber installiert. Nur wenn das Paket bzw. eine
zwingend benötigte Version nicht verfügbar ist, wird pip verwendet.
APT-Installationsfehler (Netzwerk, Sperren, defekte Abhängigkeiten) werden
protokolliert und lösen keinen Wechsel zu pip aus.

ROS verwendet weiterhin APTs `python3-numpy`, `python3-opencv` und
`python3-matplotlib`. Matplotlib steht damit auch der ROBU-venv über deren
Systempaketzugriff zur Verfügung. Das ML-Setup
verwendet immer den eigenen Interpreter `~/work/.venvs/robu-ml/bin/python`,
mit `--system-site-packages`, aber ohne geerbtes `PYTHONPATH`/`PYTHONHOME` aus ROS
und mit `PYTHONNOUSERSITE=1`. So werden keine Pakete aus `~/.local` eingeblendet.
Es aktiviert diese Umgebung nicht automatisch für andere Setup-Schritte.

Der bisherige Ablauf installierte zunächst `numpy<2` und danach unbeschränkt
`opencv-contrib-python`. OpenCV-Contrib 4.12 verlangt unter Python >=3.9 jedoch
NumPy >=2. Dadurch konnte pip NumPy wieder hochstufen. Mit NumPy 1.x kompilierte
APT-Module können dann beispielsweise mit `_ARRAY_API not found` oder
`numpy.core.multiarray failed to import` scheitern.

`requirements-ml.txt` ist die Anforderungsliste für APT und pip-Fallbacks.
Unter Ubuntu 24.04 kommen insbesondere NumPy, OpenCV einschließlich Contrib,
Matplotlib, SciPy, scikit-learn, PyQt5 und ipykernel aus APT. Nicht verfügbare
Pakete wie TensorFlow/Keras werden gemeinsam in der ML-venv aufgelöst.
Die numerischen APT-Versionen und explizit gewählten APT-Pakete werden dafür
als pip-Constraints festgehalten. Ein Konflikt führt zu einer Fehlermeldung;
der numerische APT-Stack wird nicht hochgestuft. Auch eine zweite pip-Variante
von OpenCV wird gesperrt, wenn APT bereits `cv2` liefert. Die Pins NumPy 1.26.4
und OpenCV-Contrib 4.11.0.86 gelten nur bei fehlendem APT-Paket.
Anschließend laufen `pip check` und eine echte Bildkonvertierung
zwischen NumPy und OpenCV. Jupyter erhält den Kernel **Python (ROBU ML)**;
auch dieser blendet geerbte ROS-Python-Pfade und Benutzerpakete aus.

```bash
bash ~/work/.robu/robu_setup/machine_learning_setup.sh
env -u PYTHONPATH -u PYTHONHOME PYTHONNOUSERSITE=1 ~/work/.venvs/robu-ml/bin/jupyter lab
```

Das komplette Setup prüft abschließend zusätzlich System-Python und die
ROBU-Entwicklungs-venv mit `check_python_stack.py`. Fehler stehen in der
abschließenden Fehlerliste. Der Check zeigt auch die tatsächlich geladenen
Paketdateien, damit alte Installationen unter `~/.local` erkennbar sind:

```bash
/usr/bin/python3 ~/work/.robu/robu_setup/check_python_stack.py
~/work/.venvs/robu/bin/python ~/work/.robu/robu_setup/check_python_stack.py
```

Bestehende Pakete in System-Python, `~/.local` oder der bisherigen ROBU-venv
werden nicht automatisch deinstalliert. Falls dort bereits eine inkompatible
Mischung liegt, meldet der Check diese; die neue ML-venv repariert alte
Umgebungen nicht. Eine frühere isolierte ML-venv oder lokale pip-Pakete, die
nun gewählte APT-Pakete überdecken, werden durch eine frische APT-fähige venv
ersetzt. Das bisherige Verzeichnis wird vollständig als
`robu-ml.before-apt-<Zeitstempel>-<PID>` erhalten. Ein defektes Verzeichnis oder
ein Symlink wird zur manuellen Prüfung gemeldet.

Ruff wird über APT installiert, wenn dessen Version zur Projektvorgabe
`>=0.17,<0.18` passt; andernfalls gilt der pip-Fallback in der Entwicklungs-venv.
clang-format 19 kommt auf dem PC bevorzugt aus `clang-format-19` (APT).
Die venv enthält passende Starter-Links für VS Code. pip selbst wird nicht mehr
automatisch über PyPI aktualisiert; Python/venv/pip kommen aus APT.

ROS wird nach der Installation direkt über `/opt/ros/<distro>/setup.bash`
geladen, im ROS-Skript selbst und nochmals im Elternprozess vor micro-ROS.
Dadurch hängt die Reihenfolge nicht von einer interaktiven `.bashrc` oder von
Umgebungsänderungen in einem bereits beendeten Unter-Skript ab.

Quellen: [OpenCV-Contrib 4.12: Abhängigkeiten](https://pypi.org/pypi/opencv-contrib-python/4.12.0.88/json),
[NumPy: ABI-Konflikte](https://numpy.org/doc/stable/user/troubleshooting-importerror.html#downstream-importerror-attributeerror-or-c-api-abi-incompatibility).

Bestehende Installation ohne komplettes Setup nachrüsten, **ohne sudo**:

```bash
/usr/bin/python3 ~/work/.robu/robu_setup/setup_tool_paths.py
```

Danach ein **neues Terminal** öffnen. Bereits falsch gebaute ROS-Starter behalten
ihren alten Python-Pfad und müssen neu gebaut werden. Beispiel im ROS-Workspace:

```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/colcon build --packages-select turtlesim_transform --symlink-install
source install/setup.bash
```

Zur Kontrolle: `command -v colcon` sollte `/usr/bin/colcon` zeigen;
`command -v pio` zeigt `~/.local/bin/pio`. Eigene aktivierte venvs können die
Werkzeugauswahl weiterhin verändern; `/usr/bin/colcon` ist der eindeutige ROS-Aufruf.

Quellen: [PlatformIO-Starter](https://docs.platformio.org/en/latest/core/installation/shell-commands.html),
[isolierte Core-Installation](https://docs.platformio.org/en/latest/core/installation/methods/installer-script.html),
[Python-venvs und Interpreterpfade](https://docs.python.org/3.12/library/venv.html#how-venvs-work).
