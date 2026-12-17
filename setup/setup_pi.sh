#!/usr/bin/env bash
# Richtet einen frisch installierten Raspberry Pi 5 (Ubuntu 24.04 Server, arm64) genau so ein
# wie den Roboracer am 2026-11-26.
#
# Aufruf auf dem Pi, im entpackten Backup-Ordner, als normaler Benutzer (nicht root):
#   bash setup_pi.sh            # alles installieren (fragt nach dem sudo-Passwort)
#   bash setup_pi.sh --flash    # zusätzlich den Sketch auf den ESP32 flashen
#
# Das Skript kann gefahrlos mehrmals laufen: Schon Erledigtes wird übersprungen.
set -euo pipefail

FLASH=0
[ "${1:-}" = "--flash" ] && FLASH=1
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATE="$HERE/state"
if [ -d "$HERE/files" ]; then
  # Backup-Ordner (OneDrive): Code unter files/
  FILES="$HERE/files"
  CODE_SRC="$FILES/auto"
  ESP_SRC="$FILES/esp32_auto/esp32_auto.ino"
  LIDAR_PATCH="$FILES/ldlidar_patch/pthread.patch"
else
  # GitHub-Repo (seit 2026-12-17): dieses Skript liegt in <repo>/setup/
  CODE_SRC="$(cd "$HERE/.." && pwd)"
  ESP_SRC="$CODE_SRC/esp32_auto/esp32_auto.ino"
  LIDAR_PATCH="$HERE/ldlidar_pthread.patch"
fi

LDLIDAR_URL=https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git
LDLIDAR_COMMIT=bf668a89baf722a787dadc442860dcbf33a82f5a
ARDUINO_CLI_VERSION=1.6.0
ESP32_CORE=esp32:esp32@2.0.17
ESP32_URL=https://espressif.github.io/arduino-esp32/package_esp32_index.json
ESP32_PORT=/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0   # Stand 2026-12-03 (vorher 0:2); sonst: python3 ~/auto/find_ports.py

step() { echo; echo "=================== $* ==================="; }

# ---------------------------------------------------------------- 0. Prüfen
step "0. System prüfen"
[ "$(id -u)" -ne 0 ] || { echo "Bitte als normaler Benutzer starten, nicht mit sudo."; exit 1; }
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || { echo "Erwartet Ubuntu 24.04, gefunden: $PRETTY_NAME"; exit 1; }
[ "$(uname -m)" = "aarch64" ] || { echo "Erwartet aarch64 (Pi 5), gefunden: $(uname -m)"; exit 1; }
echo "$PRETTY_NAME, $(tr -d '\0' < /proc/device-tree/model 2>/dev/null)"
sudo -v

# ---------------------------------------------------------------- 1. Ubuntu-Quellen
step "1. Ubuntu-Paketquellen (noble-updates)"
# Ohne noble-updates scheitert die ROS-Installation an Versionskonflikten (liblz4/libzstd).
if ! grep -rqs "noble-updates" /etc/apt/sources.list /etc/apt/sources.list.d/; then
  sudo tee /etc/apt/sources.list.d/ubuntu-updates.sources >/dev/null <<'EOF'
Types: deb
URIs: http://ports.ubuntu.com/ubuntu-ports
Suites: noble-updates
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF
  echo "noble-updates eingetragen"
else
  echo "noble-updates schon vorhanden"
fi
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get full-upgrade -y
sudo apt-get install -y software-properties-common curl git
sudo add-apt-repository -y universe

# ---------------------------------------------------------------- 2. ROS-Quelle
step "2. ROS 2 Paketquelle"
if [ ! -f /etc/apt/sources.list.d/ros2.sources ]; then
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt-get update
else
  echo "ROS-Quelle schon vorhanden"
fi

# ---------------------------------------------------------------- 3. Pakete
step "3. Pakete installieren"
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  ros-jazzy-ros-base ros-jazzy-v4l2-camera ros-jazzy-foxglove-bridge \
  python3-opencv python3-serial python3-venv python3-colcon-common-extensions \
  build-essential cmake v4l-utils

# ---------------------------------------------------------------- 4. Gruppen
step "4. Benutzergruppen (serielle Ports, Kamera)"
sudo usermod -aG dialout,video "$USER"

# ---------------------------------------------------------------- 5. venv
step "5. Python-venv (~/venv)"
[ -d "$HOME/venv" ] || python3 -m venv "$HOME/venv"
"$HOME/venv/bin/pip" install -q --upgrade pip
"$HOME/venv/bin/pip" install -q -r "$STATE/venv_requirements.txt"
"$HOME/venv/bin/pip" freeze

# ---------------------------------------------------------------- 6. Roboracer-Code
step "6. Roboracer-Code nach ~/auto"
mkdir -p "$HOME/auto" "$HOME/esp32_auto"
if [ "$CODE_SRC" = "$(cd "$HOME/auto" && pwd)" ]; then
  echo "  Repo liegt schon in ~/auto, nichts zu kopieren"
else
  for f in "$CODE_SRC"/*; do
    b=$(basename "$f")
    if [ -f "$HOME/auto/$b" ] && ! cmp -s "$f" "$HOME/auto/$b"; then
      cp "$HOME/auto/$b" "$HOME/auto/$b.vor-setup"; echo "  $b war anders, Sicherung: $b.vor-setup"
    fi
    cp -R "$f" "$HOME/auto/"
  done
fi
chmod +x "$HOME"/auto/*.sh
cp "$ESP_SRC" "$HOME/esp32_auto/"
ls -l "$HOME/auto"

# ---------------------------------------------------------------- 7. Lidar-Treiber
step "7. Lidar-Treiber ldlidar_stl_ros2 (gleicher Stand + pthread-Patch)"
mkdir -p "$HOME/ros2_ws/src"
if [ ! -d "$HOME/ros2_ws/src/ldlidar_stl_ros2/.git" ]; then
  git clone "$LDLIDAR_URL" "$HOME/ros2_ws/src/ldlidar_stl_ros2"
fi
cd "$HOME/ros2_ws/src/ldlidar_stl_ros2"
git checkout -q "$LDLIDAR_COMMIT"
if git apply --check "$LIDAR_PATCH" 2>/dev/null; then
  git apply "$LIDAR_PATCH"; echo "Patch angewendet"
else
  echo "Patch schon angewendet"
fi
cd "$HOME/ros2_ws"
set +u; source /opt/ros/jazzy/setup.bash; set -u
colcon build --symlink-install
ls install/ldlidar_stl_ros2/lib/ldlidar_stl_ros2/ldlidar_stl_ros2_node

# ---------------------------------------------------------------- 8. Boot-Einstellungen
step "8. Boot-Einstellungen (USB-Strom, Kamera-Quirk)"
CFG=/boot/firmware/config.txt
CMD=/boot/firmware/cmdline.txt
if ! grep -q "^usb_max_current_enable=1" "$CFG"; then
  sudo cp "$CFG" "$CFG.vor-setup"
  printf '\n[all]\nusb_max_current_enable=1\n' | sudo tee -a "$CFG" >/dev/null
  echo "usb_max_current_enable=1 eingetragen (Sicherung: $CFG.vor-setup)"
else
  echo "usb_max_current_enable=1 schon gesetzt"
fi
if ! grep -q "usbcore.quirks=046d:0893:k" "$CMD"; then
  sudo cp "$CMD" "$CMD.vor-setup"
  sudo sed -i '1 s/$/ usbcore.quirks=046d:0893:k/' "$CMD"
  echo "Kamera-Quirk eingetragen (Sicherung: $CMD.vor-setup)"
else
  echo "Kamera-Quirk schon gesetzt"
fi

# ---------------------------------------------------------------- 9. Arduino / ESP32
step "9. arduino-cli $ARDUINO_CLI_VERSION + ESP32-Boardpaket 2.0.17"
mkdir -p "$HOME/bin"
if ! "$HOME/bin/arduino-cli" version 2>/dev/null | grep -q "$ARDUINO_CLI_VERSION"; then
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh \
    | BINDIR="$HOME/bin" sh -s "$ARDUINO_CLI_VERSION"
fi
"$HOME/bin/arduino-cli" config init --overwrite >/dev/null
"$HOME/bin/arduino-cli" config add board_manager.additional_urls "$ESP32_URL"
"$HOME/bin/arduino-cli" core update-index
"$HOME/bin/arduino-cli" core install "$ESP32_CORE"
"$HOME/bin/arduino-cli" compile --fqbn esp32:esp32:esp32 "$HOME/esp32_auto"
if [ "$FLASH" = 1 ]; then
  [ -e "$ESP32_PORT" ] || { echo "ESP32 nicht an $ESP32_PORT gefunden (richtiger USB-Port?)"; exit 1; }
  "$HOME/bin/arduino-cli" upload -p "$ESP32_PORT" --fqbn esp32:esp32:esp32 "$HOME/esp32_auto"
else
  echo "Sketch kompiliert, NICHT geflasht (dafür: bash setup_pi.sh --flash)"
fi

# ---------------------------------------------------------------- Fertig
step "Fertig"
cat <<EOF
Alles installiert. Jetzt:
  1. Neu starten:  sudo reboot   (Gruppen + Boot-Einstellungen werden erst dann aktiv)
  2. USB-Stecker wie vorher: Lidar und ESP32 an die schwarzen Ports, Kamera an blau.
     Prüfen:  ls /dev/serial/by-path/   (beide *-usb-0:2:1.0-port0 müssen da sein)
  3. Starten:  cd ~/auto && ./start_auto.sh
  Siehe README.md im Backup-Ordner für die Prüfschritte.
EOF
