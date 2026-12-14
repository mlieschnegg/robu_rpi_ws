# robu_rpi_ws

**Für dieses Setup ist Ubuntu 24.04 LTS vorgeschrieben. Es wird ausschließlich
ROS 2 Jazzy LTS installiert.** Andere Ubuntu-Versionen und andere Distributionen
führen vor den Installationsschritten zu einer deutlich sichtbaren Fehlermeldung
und zum Abbruch. Das gilt auch beim separaten Start der ROS-Setup-Skripte.

[I2S-Lautsprecher mit MAX98357A: Installation, Verdrahtung und Tests](robu_setup/AUDIO.md).

Zusätzlich installiert das ROS-Setup Dynamixel-Hardware-Interface, CANopen-
ros2_control und MoveIt-Python auf PC und Raspberry Pi. Topic-based ros2_control
wird auf dem PC installiert; auf dem Pi nur, wenn dafür ein APT-Kandidat existiert
(im aktuellen Jazzy-Katalog fehlt das ARM64-Paket).
Auf dem Raspberry Pi werden ROS-GUI-Pakete nur bei installiertem Ubuntu Desktop
ergänzt. Erkannt werden die Ubuntu-Desktop-Metapakete oder eine vorhandene
Ubuntu-GNOME-Sitzung, auch bei Aufruf über SSH. Ein Pi mit Ubuntu Server erhält
`ros-jazzy-ros-base` sowie MoveIt-/Nav2-Laufzeitkomponenten ohne RViz-, GUI- und
Simulator-Metapakete. Die Standard-Metapakete `moveit`, `navigation2` und
`nav2-bringup` bleiben Desktop-Systemen vorbehalten; insbesondere das
Simulator-Bringup wird auf Pi-Server nicht installiert (eigene Projekt-Launch-Dateien verwenden).
Gazebo- und Synapticon-ros2_control werden auf einem Pi mit Ubuntu Desktop
zusätzlich auf APT-Verfügbarkeit geprüft. Webots bleibt PC-only. Auf dem PC
bleibt die vollständige ROS-Desktop-Auswahl bestehen. Bereits installierte Pakete
werden nicht automatisch entfernt.
Lokale SCARA-Workspaces werden nicht installiert.
