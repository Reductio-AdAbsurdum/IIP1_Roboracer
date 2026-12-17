#!/usr/bin/env bash
# Startet alles fürs Linienfolgen: Kamera, Lidar (immer), ESP32-Brücke, Linienfolger.
# Aufruf:  ./start_auto.sh          (Fahrt erst nach Enter; Ports sind unten fest eingetragen)
#          SPEED=0.06 ./start_auto.sh
#          TRACK=1 SPEED=0.13 ./start_auto.sh  (Streckenprofil: erkunden, dann Rundenzeit lernen; TRACK_LAPS=5)
#          TRACK=2 ./start_auto.sh             (benanntes Profil tracks/track_2.json: neu erkunden oder weiterlernen)
#          EXPLORE_MODE=rows MODE=ml ML_MODEL=... TRACK=neu ./start_auto.sh  (fremde Strecke: Erkundung klassisch, Rennen mit Modell)
#          TRACK_FILE=tracks/track_....json ./start_auto.sh   (gespeichertes Profil weiterlernen)
#          CONTROLLER=1 ./start_auto.sh  (Handfahrt mit Bluetooth-Controller am Pi, gamepad_drive.py)
#          MANUAL=1 ./start_auto.sh      (Handfahrt übers Handy, HAND_MAX=0.30 = Gas bei Vollausschlag)
# Beenden mit Ctrl-C: Das Auto wird gestoppt und alle Prozesse werden beendet.

# ======== Einstellungen (hier anpassen) ========
ROS_DISTRO_NAME="${ROS_DISTRO_NAME:-jazzy}"            # Ubuntu 24.04 = jazzy, 22.04 = humble
# ESP32 und Lidar haben denselben USB-Chip (CP2102, Seriennr. 0001), daher by-path
# statt by-id. Die Pfade hängen am USB-Anschluss am Pi. Nach dem Umstecken findet das
# Skript die Ports selbst (find_ports.py), wenn ein eingetragener Port fehlt.
# Stand 2026-12-03: ESP32 an xhci-hcd.1 Buchse 1, Lidar an xhci-hcd.0 Buchse 2.
ESP32_PORT="${ESP32_PORT:-/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0}"   # Stand 2026-12-17
LIDAR_PORT="${LIDAR_PORT:-/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0}"   # Stand 2026-12-17
# Fester Kamera-Pfad: Nach einem USB-Reset kann /dev/video0 zu /dev/video1 werden.
CAMERA_DEVICE="${CAMERA_DEVICE:-/dev/v4l/by-id/usb-046d_Logitech_StreamCam_4F210335-video-index0}"
# 16:9 seit 2026-12-05: 424x240 zeigt links und rechts je 52 px mehr als 320x240 (4:3 = Mitte davon)
CAMERA_SIZE="${CAMERA_SIZE:-[424,240]}"
LIDAR_CMD="${LIDAR_CMD:-}"                             # leer = Standard-Lidar-Befehl mit LIDAR_PORT (unten)
SPEED="${SPEED:-0.17}"                                 # Gas 0..1 (0.17 fährt gut, 2026-12-03)
LINE_IS_DARK="${LINE_IS_DARK:-false}"                  # false = helle Linien (beige auf Holz)
REQUIRE_LIDAR="${REQUIRE_LIDAR:-true}"                 # ohne Lidar-Daten kein Gas
STEER_TRIM="${STEER_TRIM:-0.0}"                        # Lenk-Trimmung, z. B. -0.05 (siehe esp32_bridge.py)
FOXGLOVE="${FOXGLOVE:-true}"                           # Foxglove-Bridge (ws://<pi>:8765) mitstarten
# ML-Spurmodell (ONNX, siehe ml_detector.py). Leer = aus. Beispiel:
#   ML_MODEL=models/test_mobilenet_2026-12-03.onnx ./start_auto.sh   (Schattenbetrieb: rechnet nur mit)
#   ML_MODEL=models/... MODE=ml ./start_auto.sh                       (Modell FÄHRT, erst nach Schattenbetrieb!)
ML_MODEL="${ML_MODEL:-}"
MODE="${MODE:-}"                                       # leer = Standard aus line_follower.py (rows)
# Fahrtaufzeichnung: jedes n-te Kamerabild als JPEG speichern (Trainingsdaten fürs ML).
# 1 = jedes Bild (~0.2 MB/s, 10 min ~ 150 MB), 5 = wie früher, 0 = keine Bilder.
RECORD_EVERY="${RECORD_EVERY:-1}"
# ===============================================

# Nur ein Stack gleichzeitig: Zwei Starts streiten sich um Lidar- und ESP32-Port.
if pgrep -f "[l]ine_follower.py|[l]dlidar_stl_ros2_node|[e]sp32_bridge.py" >/dev/null; then
  echo "Es läuft schon ein Stack (evtl. in einem anderen Terminal, oder Reste davon)."
  echo "Alles stoppen mit:  ~/auto/stop_auto.sh   und dann neu starten."
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="$SCRIPT_DIR/logs"
mkdir -p "$LOG_DIR"
PIDS=()

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" || { echo "ROS2 ${ROS_DISTRO_NAME} nicht gefunden"; exit 1; }
# Eigener Arbeitsbereich mit dem Lidar-Treiber (falls vorhanden)
# shellcheck disable=SC1090
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"

# Ports prüfen; fehlt einer (z. B. nach dem Umstecken), automatisch suchen.
if [ ! -e "$ESP32_PORT" ] || [ ! -e "$LIDAR_PORT" ]; then
  echo "Eingetragener Port fehlt (umgesteckt?). Suche Lidar und ESP32 automatisch (ca. 5 s) ..."
  FOUND="$(python3 "$SCRIPT_DIR/find_ports.py")" || true
  eval "$(echo "$FOUND" | grep -E '^(LIDAR|ESP32)_PORT=/dev/[A-Za-z0-9/._:-]+$')"
  echo "  Lidar: ${LIDAR_PORT}"
  echo "  ESP32: ${ESP32_PORT}"
  if [ ! -e "$ESP32_PORT" ] || [ ! -e "$LIDAR_PORT" ]; then
    echo "Lidar oder ESP32 nicht gefunden. Gefundene serielle Geräte:"
    ls -l /dev/serial/by-path/ 2>/dev/null || echo "  (keine)"
    echo "Diagnose:  python3 $SCRIPT_DIR/find_ports.py -v"
    exit 1
  fi
  echo "Tipp: Pfade oben in start_auto.sh eintragen, dann entfällt die Suche."
fi
# Beide Ports da, aber vertauscht gesteckt? (gleicher USB-Chip; 2026-12-17 las der Lidar-Treiber den ESP32)
# Schnelltest ~1 s am Lidar-Port; nur wenn dort keine Lidar-Pakete kommen, wird der andere Port geprüft.
if ! python3 "$SCRIPT_DIR/check_lidar_port.py" "$LIDAR_PORT" >/dev/null 2>&1; then
  if python3 "$SCRIPT_DIR/check_lidar_port.py" "$ESP32_PORT" >/dev/null 2>&1; then
    echo "Lidar und ESP32 sind vertauscht gesteckt -> nehme die Ports andersherum."
    _P="$LIDAR_PORT"; LIDAR_PORT="$ESP32_PORT"; ESP32_PORT="$_P"
    echo "  Lidar: ${LIDAR_PORT}"
    echo "  ESP32: ${ESP32_PORT}"
  else
    echo "WARNUNG: An keinem Port kommen Lidar-Daten (dreht der Lidar? Stecker am Lidar/Adapter?)."
    echo "         Ohne Lidar gibt das Auto kein Gas (REQUIRE_LIDAR). Prüfen: python3 $SCRIPT_DIR/check_lidar_port.py <port>"
  fi
fi
[ -n "$LIDAR_CMD" ] || LIDAR_CMD="ros2 run ldlidar_stl_ros2 ldlidar_stl_ros2_node --ros-args -p product_name:=LDLiDAR_LD19 -p topic_name:=scan -p frame_id:=base_laser -p port_name:=$LIDAR_PORT -p port_baudrate:=230400 -p laser_scan_dir:=true -p enable_angle_crop_func:=false"

cleanup() {
  trap - INT TERM HUP EXIT
  trap '' HUP          # Aufräumen auch zu Ende führen, wenn die SSH-Verbindung abreisst
  echo; echo "Stoppe Auto und beende Prozesse ..."
  ros2 param set /line_follower enabled false >/dev/null 2>&1
  ros2 topic pub --once /cmd_drive geometry_msgs/msg/Twist \
    "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1
  sleep 0.5
  # Ganze Prozessgruppe beenden: "ros2 run" startet den Node als Kindprozess,
  # der sonst weiterläuft und z. B. den Lidar-Port blockiert.
  for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null; done
  sleep 2
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
  wait 2>/dev/null
  echo "Fertig."
}
trap cleanup INT TERM HUP EXIT

start() {   # start <name> <befehl ...>
  local name="$1"; shift
  echo "Starte $name (Log: logs/$name.log)"
  setsid "$@" >"$LOG_DIR/$name.log" 2>&1 &   # eigene Prozessgruppe (PGID = PID)
  PIDS+=($!)
}

start camera ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:="$CAMERA_DEVICE" -p image_size:="$CAMERA_SIZE"

if [ -n "$LIDAR_CMD" ]; then
  # shellcheck disable=SC2086
  start lidar $LIDAR_CMD
else
  echo "LIDAR_CMD ist leer. Der Lidar wird für die Kollisionsvermeidung immer gebraucht."
  echo "Setze LIDAR_CMD (siehe oben im Skript)."
  exit 1
fi

start bridge python3 "$SCRIPT_DIR/esp32_bridge.py" --ros-args -p port:="$ESP32_PORT" \
  -p steer_trim:="$STEER_TRIM"

if [ "$FOXGLOVE" = "true" ]; then
  if ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    start foxglove ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  else
    echo "Foxglove-Bridge nicht installiert (sudo apt install ros-jazzy-foxglove-bridge), läuft ohne."
  fi
fi
echo "Warte 4 s (ESP32-Neustart und Arming) ..."
sleep 4

FOLLOWER_PY=python3
FOLLOWER_ARGS=(-p speed:="$SPEED" -p line_is_dark:="$LINE_IS_DARK" -p require_lidar:="$REQUIRE_LIDAR"
               -p record_image_every:="$RECORD_EVERY")
if [ -n "$ML_MODEL" ]; then
  # onnxruntime gibt es nur im venv ~/venv_ml (sieht ROS und System-OpenCV mit)
  if [ -x "$HOME/venv_ml/bin/python" ]; then
    FOLLOWER_PY="$HOME/venv_ml/bin/python"
  else
    echo "WARNUNG: ~/venv_ml fehlt, ML-Modell wird nicht geladen (siehe ml_detector.py)."
  fi
  FOLLOWER_ARGS+=(-p ml_model:="$ML_MODEL")
  echo "ML-Modell: $ML_MODEL (${MODE:-rows}: $([ "$MODE" = ml ] && echo FÄHRT || echo Schattenbetrieb))"
fi
[ -n "$MODE" ] && FOLLOWER_ARGS+=(-p mode:="$MODE")
# ML_GAIN=1.3: Lenkung von Hand-Modellen verstärken (lenken sonst zaghafter als der Mensch), live: ml_steer_gain
[ -n "${ML_GAIN:-}" ] && FOLLOWER_ARGS+=(-p ml_steer_gain:="$ML_GAIN")
# Streckenprofil: TRACK=1 = neues Profil (Zeitstempel), TRACK=<name> = Profil tracks/track_<name>.json
# (gibt es das schon: laden und weiterlernen, sonst erkunden und dort speichern), TRACK_FILE=<pfad> = genau diese Datei
if [ -n "$TRACK" ] && [ "$TRACK" != "0" ] && [ "$TRACK" != "1" ] && [ -z "$TRACK_FILE" ]; then
  case "$TRACK" in *[!A-Za-z0-9_-]*) echo "TRACK-Name nur mit Buchstaben, Ziffern, _ und -: $TRACK"; exit 1;; esac
  TRACK_FILE="tracks/track_${TRACK}.json"
fi
if [ "$TRACK" = "1" ] || [ -n "$TRACK_FILE" ]; then
  FOLLOWER_ARGS+=(-p track_mode:=auto -p track_v_max:="${TRACK_VMAX:-0.30}" -p track_explore_laps:="${TRACK_LAPS:-5}")
  [ -n "$TRACK_FILE" ] && FOLLOWER_ARGS+=(-p track_file:="$TRACK_FILE")
  # EXPLORE_MODE=rows: Erkundung mit dem klassischen Linienfolger, danach Rennen mit MODE (z. B. ml) – für fremde Strecken
  if [ -n "$EXPLORE_MODE" ]; then
    FOLLOWER_ARGS+=(-p explore_mode:="$EXPLORE_MODE")
    echo "ERKUNDUNG lenkt mit $EXPLORE_MODE, Rennmodus danach mit ${MODE:-rows}"
  fi
  if [ -n "$TRACK_FILE" ] && [ -f "$SCRIPT_DIR/$TRACK_FILE" -o -f "$TRACK_FILE" ]; then
    echo "STRECKENPROFIL: lade $TRACK_FILE, Rennmodus, lernt weiter (max. Gas ${TRACK_VMAX:-0.30})"
  else
    echo "STRECKENPROFIL: ${TRACK_FILE:-neu} – Erkundung ${TRACK_LAPS:-5} Runden, Ausreisser verworfen, dann Rennmodus (max. Gas ${TRACK_VMAX:-0.30})"
  fi
fi
if [ "$CONTROLLER" = "1" ]; then
  # Handfahrt mit Bluetooth-Controller am Pi (gamepad_drive.py), Aufzeichnung läuft
  FOLLOWER_ARGS+=(-p manual:=true -p manual_max:="${HAND_MAX:-0.30}")
  start gamepad python3 "$SCRIPT_DIR/gamepad_drive.py"
  echo "HANDFAHRT mit Controller: linker Stick = Lenkung, rechter Trigger = Gas (max. ${HAND_MAX:-0.30})"
  echo "  Start/Options = Fahrt freigeben, B/Kreis = sperren. Controller-Log: logs/gamepad.log"
elif [ "$MANUAL" = "1" ]; then
  # Handfahrt: Handy-Webseite (hand_drive.py) gibt Gas und Lenkung, Aufzeichnung läuft.
  # Auch für den Controller am MacBook (ML/training/gamepad_mac.py schickt an dieselbe Schnittstelle).
  FOLLOWER_ARGS+=(-p manual:=true -p manual_max:="${HAND_MAX:-0.30}")
  start hand python3 "$SCRIPT_DIR/hand_drive.py" --ros-args -p port:="${HAND_PORT:-8080}"
  echo "HANDFAHRT: Handy im selben WLAN -> http://$(hostname -I | awk '{print $1}'):${HAND_PORT:-8080}"
  echo "  links = Gas (max. ${HAND_MAX:-0.30}), rechts = Lenkung, loslassen = Stopp"
  echo "  Controller am MacBook: python gamepad_mac.py (im Ordner ML/training)"
fi
start follower "$FOLLOWER_PY" "$SCRIPT_DIR/line_follower.py" --ros-args "${FOLLOWER_ARGS[@]}"

echo "Warte auf den Linienfolger ..."
for _ in $(seq 1 20); do
  ros2 node list 2>/dev/null | grep -q line_follower && break
  sleep 0.5
done

# Prüfen, ob alles noch läuft
for pid in "${PIDS[@]}"; do
  kill -0 "$pid" 2>/dev/null || { echo "Ein Prozess ist ausgefallen, siehe logs/*.log"; exit 1; }
done

# Kamera prüfen: Am Pi 5 meldet sie sich beim Streamen ab, wenn der USB-Strom nicht reicht.
if grep -q "No such device" "$LOG_DIR/camera.log"; then
  echo
  echo "FEHLER: Die Kamera hat sich vom USB abgemeldet und liefert keine Bilder."
  echo "Ursache ist fast immer zu wenig USB-Strom (usb_max_current_enable=$(vcgencmd get_config usb_max_current_enable 2>/dev/null | cut -d= -f2))."
  echo "Lösung: stärkere 5-V-Versorgung und usb_max_current_enable=1 in /boot/firmware/config.txt."
  exit 1
fi

echo
echo "Alles läuft. Das Auto steht noch (Fahrt ist gesperrt)."
echo "Bild zum Prüfen: Foxglove -> ws://$(hostname -I | awk '{print $1}'):8765, Image-Panel mit /line/debug"
echo "Lenkung trimmen: ros2 param set /esp32_bridge steer_trim -0.05  (Wert danach als STEER_TRIM eintragen)"
read -r -p "Enter drücken, um die Fahrt freizugeben (Ctrl-C = Stopp) ... "
ros2 param set /line_follower enabled true
echo "Fahrt freigegeben. Ctrl-C zum Beenden."
wait
