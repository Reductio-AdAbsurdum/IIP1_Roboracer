#!/usr/bin/env bash
# Stoppt den Roboracer-Stack vollständig, auch übrig gebliebene Prozesse.
# Aufruf auf dem Pi:  ~/auto/stop_auto.sh
PATTERN='[l]ine_follower.py|[e]sp32_bridge.py|[l]dlidar_stl_ros2_node|[v]4l2_camera_node|[f]oxglove_bridge'

# 1) Startskript sauber beenden (stoppt das Auto und räumt selbst auf)
pkill -INT -f 'bash ./start_auto[.]sh'
for _ in $(seq 1 10); do pgrep -f "$PATTERN" >/dev/null || break; sleep 1; done

# 2) Reste: erst freundlich, dann hart
pkill -INT -f "$PATTERN"
for _ in $(seq 1 5); do pgrep -f "$PATTERN" >/dev/null || break; sleep 1; done
pkill -KILL -f "$PATTERN"
pkill -KILL -f "ros2 (run|launch) (v4l2_camera|ldlidar_stl_ros2|foxglove_bridge)"
sleep 1

if pgrep -f "$PATTERN" >/dev/null; then
  echo "Es laufen noch Prozesse:"; pgrep -af "$PATTERN"; exit 1
fi
echo "Alles gestoppt."
