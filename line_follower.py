#!/usr/bin/env python3
"""Linienfolger: Kamera -> Lenkung, Lidar als Stopp-Sicherung.

Abonniert:  /image_raw (sensor_msgs/Image: rgb8, bgr8 oder mono8)
            /scan      (sensor_msgs/LaserScan)
Publiziert: /cmd_drive (geometry_msgs/Twist: linear.x = Gas 0..1,
                        angular.z = Lenkung -1..1, +1 = rechts)
            /line/debug/compressed (JPEG mit eingezeichneter Linie, für Foxglove)
            /line/debug (dasselbe roh, ~300 KB/Bild, nur mit debug_raw:=true)
            /lap_time   (std_msgs/Float32: Rundenzeit in s, siehe lap_timer.py)

ML-Spurmodell (ml_detector.py, ONNX, braucht ~/venv_ml): Parameter ml_model = Pfad zum Modell.
  mode != 'ml'  -> Schattenbetrieb: Modell rechnet mit, fährt aber nicht (Spalten ml_* in drive.csv)
  mode == 'ml'  -> Modell ersetzt den Detektor (offset, curve); Regler und Sicherungen bleiben
  Modell aus Handfahrten (JSON target 'hand' oder 'mix', train.py --target hand|mix): Ausgang 0 ist direkt
  die Lenkung (kein kp/kd), Ausgang 1 die Kurve voraus für die Kurvenbremse.

Das Auto fährt erst, wenn der Parameter `enabled` auf true gesetzt wird:
  ros2 param set /line_follower enabled true
und stoppt sofort mit:
  ros2 param set /line_follower enabled false

Handfahrt (manual:=true, start_auto.sh: MANUAL=1): Gas und Lenkung kommen von /hand_cmd
(hand_drive.py, Handy-Webseite). Spurerkennung läuft mit und wird aufgezeichnet
(auto_steer = was der Regler gelenkt hätte), steer = deine Lenkung. Lidar-Stopp bleibt aktiv.

Streckenprofil (track_mode:=auto, start_auto.sh: TRACK=1, siehe track_profile.py): erst Erkundung
(langsam, SPEED), nach zwei ähnlichen Runden Rennmodus: Gas je Stelle der Runde, wird pro Runde gelernt.
Lenkung bleibt beim gewählten mode (rows/ml). Braucht den Rundenzähler (Start-Ziel-Band).
"""
import collections
import csv
import json
import subprocess
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan

from std_msgs.msg import Float32

from ml_preprocess import center_4_3
from lap_timer import LAP_HUES, LapTimer, marker_mask, marker_width
from track_profile import TrackProfile
from line_detect import (LaneDetector, LaneGuard, RowLaneDetector, color_line_mask, detect_line,
                         front_obstacle_distance)


def image_to_gray(msg):
    ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
    if ch is None:
        raise ValueError(f'Bildformat {msg.encoding} nicht unterstützt (rgb8/bgr8/mono8)')
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    arr = arr[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if ch == 1:
        return arr[:, :, 0]
    code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
    return cv2.cvtColor(arr, code)


def shape_throttle(thr, steer, front_min, curve_slowdown, stop_dist, slow_dist,
                   min_speed_frac, min_drive_speed):
    """Gas anpassen: langsamer in Kurven und vor Hindernissen, aber nie unter min_drive_speed.

    thr == 0 (Linie verloren, gesperrt) bleibt 0. Echte Stopps (Hindernis < stop_dist,
    keine Lidar-Daten) setzt der Aufrufer danach auf 0, die gehen über das Mindestgas.
    min_drive_speed wird nie über das eingestellte Gas (thr) angehoben.
    """
    if thr <= 0.0:
        return 0.0
    base = thr
    thr *= max(0.3, 1.0 - curve_slowdown * abs(steer))
    if slow_dist > stop_dist and stop_dist <= front_min < slow_dist:
        k = (front_min - stop_dist) / (slow_dist - stop_dist)     # 0 bei stop, 1 bei slow
        thr *= min_speed_frac + (1.0 - min_speed_frac) * k
    return float(min(base, max(thr, min_drive_speed)))


class DriveRecorder:
    """Schreibt pro Kamerabild eine Zeile in drive.csv (+ optional kleine JPEGs).

    Spalten: t (s seit Start), enabled, offset (-1..1, None = Linie nicht gefunden),
    steer, thr (gesendetes Gas), speed_set, bend (für Kurvenbremse), curve (Krümmung
    voraus), front_m (Lidar-Korridor), n_path, left_x, right_x, kp, smooth, image.
    cpu_temp (°C), cpu_mhz (Takt CPU0), throttled (Hex wie vcgencmd get_throttled):
    einmal pro Sekunde aus /sys gelesen, dazwischen leer. Der Pi 5 drosselt ab ~80 °C.
    manual (1 = Handfahrt, steer ist dann die Lenkung vom Handy), auto_steer (Lenkung des Reglers).
    track_pos (Position in der Runde 0..1, nur Rennmodus), track_target (Gas aus dem Streckenprofil),
    guard (Gegenlenkung des Spurhalte-Wächters, 0 = kein Eingriff).
    """

    TEMP = '/sys/class/thermal/thermal_zone0/temp'
    MHZ = '/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq'
    THROTTLED = '/sys/devices/platform/soc/soc:firmware/get_throttled'

    FIELDS = ['t', 'enabled', 'offset', 'steer', 'thr', 'speed_set', 'bend', 'curve',
              'front_m', 'n_path', 'left_x', 'right_x', 'kp', 'smooth', 'image',
              'marker', 'lap', 'lap_time', 'ml_offset', 'ml_curve', 'ml_ms',
              'cpu_temp', 'cpu_mhz', 'throttled', 'manual', 'auto_steer',
              'track_pos', 'track_target', 'guard']

    def __init__(self, base_dir):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.dir = os.path.join(base_dir, f'drive_{stamp}')
        os.makedirs(os.path.join(self.dir, 'img'), exist_ok=True)
        self.f = open(os.path.join(self.dir, 'drive.csv'), 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(self.FIELDS)
        self.t0 = None
        self.n = 0
        self.next_sys = None

    def write(self, now, enabled, off, steer, thr, speed, bend, curve, front, n_path, sides,
              kp, smooth, img=None, marker=None, lap=0, lap_time=None, ml=(None, None, None),
              manual=False, auto_steer=None, track_pos=None, track_target=None, guard=None):
        if self.t0 is None:
            self.t0 = now
        name = ''
        if img is not None:
            name = f'{self.n:06d}.jpg'
            # Höhe 120, Breite im Seitenverhältnis der Kamera (4:3 -> 160, 16:9 424x240 -> 212);
            # ml_preprocess schneidet fürs Modell die 4:3-Mitte heraus
            small = cv2.resize(img, (int(round(120 * img.shape[1] / img.shape[0])), 120),
                               interpolation=cv2.INTER_AREA)
            cv2.imwrite(os.path.join(self.dir, 'img', name), small, [cv2.IMWRITE_JPEG_QUALITY, 80])
        r = lambda v, k=3: '' if v is None else round(float(v), k)
        self.w.writerow([r(now - self.t0), int(enabled), r(off), r(steer), r(thr), r(speed),
                         r(bend), r(curve), '' if front == float('inf') else r(front),
                         n_path, r(sides[0], 1), r(sides[1], 1), r(kp), r(smooth), name,
                         r(marker, 2), lap, r(lap_time), r(ml[0]), r(ml[1]), r(ml[2], 1),
                         *self.sys_state(now), int(manual), r(auto_steer),
                         r(track_pos), r(track_target), r(guard)])
        self.n += 1
        if self.n % 30 == 0:
            self.f.flush()

    @staticmethod
    def read_sys(path):
        try:
            with open(path) as f:
                return f.read().strip()
        except OSError:                              # z. B. nicht auf einem Pi
            return None

    def sys_state(self, now):
        """[cpu_temp, cpu_mhz, throttled] einmal pro Sekunde, sonst leer (spart Dateizugriffe)."""
        if self.next_sys is not None and now < self.next_sys:
            return ['', '', '']
        self.next_sys = now + 1.0
        temp, mhz, thr = (self.read_sys(p) for p in (self.TEMP, self.MHZ, self.THROTTLED))
        return [round(int(temp) / 1000.0, 1) if temp else '',
                int(mhz) // 1000 if mhz else '',
                f'0x{int(thr, 16):x}' if thr else '']

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass


def image_to_bgr(msg):
    """Farbbild als BGR (für die Farberkennung), None bei Graubild-Kamera."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    arr = arr[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else arr


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')
        p = self.declare_parameter
        p('enabled', False)          # Sicherheit: Start nur auf Befehl
        p('speed', 0.08)             # Gas 0..1 (klein anfangen!)
        p('kp', 1.6)                 # Lenkverstärkung (0.9 war zu schwach: Auto rutschte am Kurvenende raus)
        p('kd', 0.15)                # Dämpfung gegen Schlingern
        p('smooth', 0.3)             # 0 = keine Glättung, 0.9 = sehr träge (0.5 war zu träge in Kurven)
        # 'rows' = Spur zeilenweise verfolgen (robust in scharfen Kurven, Standard)
        # 'lane' = zwei Linienstücke, Mitte dazwischen (alt); 'line' = einer Linie folgen
        p('mode', 'rows')
        p('curve_slowdown', 0.8)     # in Kurven langsamer: Gas * (1 - curve_slowdown * Kurve), Kurve 0..1
        p('hand_curve_lookahead', False)  # Kurve voraus auch bei Modellen aus Handfahrten nutzen (bremst viel)
        p('curve_lookahead', True)   # Kurve = max(|Lenkung|, Krümmung der Spur voraus) -> bremst früher
        p('min_drive_speed', 0.13)   # Bremsen (Kurve/Bremszone) geht nie unter dieses Gas, sonst bleibt er stehen
        p('line_color', 'blue')      # 'blue' = blaues Klebeband (Farberkennung), 'bright' = helle Linie
        p('line_is_dark', False)     # nur für 'bright': False = helle Linien auf dunklerem Boden
        p('roi_top', 0.33)           # Suchbereich ab 33 % Bildhöhe: darüber liegt (Halle HSLU) der Horizont mit blauen Gegenständen
        p('line_min_sat', 40)        # Mindestsättigung blaues Band (40: blasses Band in der Ferne auf grauem Glanzboden zählt noch)
        p('threshold', -1)           # -1 = automatisch (Otsu)
        p('min_line_height', 0.35)   # Linienstück muss über 35 % der Suchbereichs-Höhe reichen
        p('min_line_elong', 2.0)     # ... und mind. 2x so lang wie breit sein (gegen Spiegelungen)
        p('lost_hold', 1.0)          # so lange (s) mittlere Lenkung halten, wenn die Linie weg ist (Ecken)
        p('curve_deadzone', 0.45)    # Krümmung voraus darunter = Gerade (Messung 2026-12-03: Geraden 0.2-0.45)
        p('stop_dist', 0.30)         # Lidar: stoppt, wenn ein Hindernis näher ist (m)
        p('slow_dist', 0.60)         # ab hier linear langsamer bis stop_dist (Auto rollt sonst aus)
        p('min_speed_frac', 0.6)     # Restgas kurz vor stop_dist (Anteil von speed), damit es noch anfährt
        p('obstacle_hold', 1.0)      # nach einem Hindernis-Stopp so lange (s) stehen bleiben
        p('min_range', 0.10)         # Lidar-Punkte näher als 10 cm werden ignoriert
        p('car_half_width', 0.12)    # halbe Breite des Fahrkorridors (m)
        p('lidar_to_front', 0.0)     # Abstand Lidar bis Fahrzeugfront (m), ausmessen!
        p('lidar_flipped', True)     # Lidar hängt kopfüber (Drehrichtung gespiegelt)
        # Richtung "vorne" im Roh-Winkel des Treibers. Geführter Handtest 2026-11-26:
        # vorne ~65-80, links ~330-5, rechts ~170-225 Grad (Lidar wurde ~75 Grad verdreht montiert).
        p('front_angle_deg', 75.0)
        # Auto selbst ausblenden: [von_grad, bis_grad, bis_m] im Roh-Winkel des Treibers.
        # Gemessen 2026-11-26: Halterung/Karosserie bei 230-325 Grad in 6-23 cm (liegt hinter dem Lidar).
        p('self_mask', [225.0, 330.0, 0.25])
        p('scan_timeout', 0.5)       # keine Lidar-Daten seit x s -> Stopp
        p('require_lidar', True)     # ohne Lidar-Daten kein Gas
        p('debug_every', 3)          # nur jedes n-te Debug-Bild senden (schont das WLAN)
        p('debug_color', True)       # Debug-Bild in Farbe (False = Graubild, etwas weniger Rechenzeit)
        p('debug_jpeg_quality', 60)  # Qualität von /line/debug/compressed (Foxglove übers WLAN)
        p('debug_raw', False)        # True = zusätzlich rohes /line/debug (300 KB/Bild, Foxglove hängt übers WLAN)
        p('record', True)            # Fahrtaufzeichnung nach ~/auto/logs/drive_<zeit>/drive.csv
        p('record_image_every', 5)   # jedes n-te Kamerabild klein als JPEG mitspeichern (0 = keine Bilder)
        # Rundenzeit: farbiges Querband an der Start-Ziel-Linie (siehe lap_timer.py)
        p('lap_timer', True)         # Rundenzeitmessung an/aus
        # Grün: kam auf 648 Bildern vom 3.12. nie vor. Rot löste bei Holz vor der Kamera aus.
        # Gelb seit 2026-12-05 (Strecke Halle HSLU, kein grünes Tape): 13 Überfahrten in der Handfahrt erkannt
        p('lap_color', 'yellow')     # 'green', 'red', 'yellow' oder 'custom' (dann lap_hue)
        p('lap_hue', [45, 85])       # nur für 'custom': Farbton-Bereiche [von, bis, ...], OpenCV H 0..179
        p('lap_min_sat', 60)         # Mindestsättigung; gelbes Band hat S 40-105 (110 fand fast nichts). Grün: 110
        p('lap_band_top', 0.55)      # Band nur im unteren Bildstreifen ab 55 % Höhe suchen
        p('lap_on_width', 0.5)       # Überfahrt, wenn das Band >= 50 % der Bildbreite füllt
        p('lap_min_s', 8.0)          # Überfahrten schneller als das zählen nicht (Doppelzählung bei 7 s gesehen)
        # ML-Spurmodell (siehe ml_detector.py). Leer = aus. Relativer Pfad = ab ~/auto.
        # Mit mode 'rows' rechnet es nur mit (Schattenbetrieb), mit mode 'ml' fährt es.
        p('ml_model', '')
        p('ml_threads', 2)           # CPU-Kerne für das Modell (Pi 5 hat 4)
        # Handfahrt über hand_drive.py (Handy): Gas/Lenkung von /hand_cmd statt vom Regler
        p('manual', False)
        p('manual_max', 0.22)        # Gas bei Vollausschlag am Handy (0..1)
        p('hand_timeout', 0.3)       # so lange (s) ohne Eingabe vom Handy -> Gas 0, Räder gerade
        # Streckenprofil (track_profile.py): 'auto' = erst erkunden, dann Rennmodus
        p('track_mode', 'off')          # 'off' oder 'auto' (nicht 'on': ROS liest das als true)
        # Lenkung während der Erkundung: '' = wie mode; 'rows'/'lane' = klassischer Linienfolger lernt die
        # Strecke kennen, danach fährt mode (z. B. ml) im Rennmodus. Für fremde Strecken, die das Modell nicht kennt.
        p('explore_mode', '')
        p('track_file', '')          # Profil laden/weiterlernen (tracks/....json); leer = neu erkunden
        p('track_thr0', 0.115)       # Gas, bei dem das Auto gerade nicht mehr rollt (für den Weg; Messung 0.10-0.12)
        # Modelle aus Handfahrten lenken zaghafter als der Mensch (Mittelung): Fahrt 2026-12-14 11:40 lenkte das
        # Modell in 34 % der Bilder stark (|Lenkung|>0.6), die Handfahrten 40-47 %. Live: ros2 param set ... ml_steer_gain 1.3
        p('ml_steer_gain', 1.0)
        # Rennmodus langsam steigern (2026-12-14): Deckel startet beim Erkundungstempo (speed), +step nach jeder
        # sauberen Runde (nie ausserhalb, Wächter-Korrektur nie >= race_clean_guard), -step nach einer unsauberen.
        # ML-Modus: Modell gibt immer eine Lenkung aus, auch ohne Linie im Bild. Ohne blaue Linie (Farbmaske
        # < ml_line_min_px Pixel) länger als ml_line_lost_s: Stopp (2026-12-14: fuhr ohne Linie weiter).
        # Messung: mit Linie 3000-6000 Pixel, ohne 0 (Bild 424x240).
        p('ml_line_min_px', 150)
        p('ml_line_lost_s', 3.0)        # 3 s wie der Wächter (Wunsch 2026-12-14)
        p('race_ramp_step', 0.01)    # 0 = aus (Profil darf sofort bis track_v_max)
        p('race_clean_guard', 0.8)
        p('track_v_max', 0.30)       # Rennmodus: höchstes Gas, das gelernt werden darf
        p('track_auto_race', True)   # nach fertigem Profil selbst in den Rennmodus wechseln
        p('track_explore_laps', 5)   # so viele Erkundungsrunden, Ausreisser werden verworfen
        # Spurhalte-Wächter (line_detect.LaneGuard): lenkt gegen, wenn direkt vor den Rädern eine Linie
        # in die Bildmitte kommt (Auto fährt über die Linie / kürzt ab). Nur blaues Band.
        # Standard 'always' seit Fahrt 2026-12-05 11:44: mit 'explore' kam das Auto im Rennen 18x in 150 s ab
        p('lane_guard', 'always')    # 'always' = immer, 'explore' = nur bei der Erkundung, 'off'
        p('guard_gain', 0.8)         # stärkste Gegenlenkung (Linie genau in der Mitte)
        p('guard_danger', 0.35)      # Gefahrenzone: Linie näher als 35 % der halben Bildbreite an der Mitte

        self.pub = self.create_publisher(Twist, '/cmd_drive', 10)
        # Rohbild nur auf Wunsch: sonst wählt man in Foxglove leicht /line/debug statt /compressed
        self.dbg = self.create_publisher(Image, '/line/debug', 1) if self.g('debug_raw') else None
        # JPEG-Version fürs WLAN (Foxglove): ~15 KB statt ~300 KB pro Bild, kaum Verzögerung
        self.dbg_jpg = self.create_publisher(CompressedImage, '/line/debug/compressed', 1)
        self.lap_pub = self.create_publisher(Float32, '/lap_time', 10)
        self.create_subscription(Image, '/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/hand_cmd', self.on_hand, 10)
        self.hand = (0.0, 0.0, -1e9)           # (lenkung, gas 0..1, zeit) vom Handy

        self.front_min = float('inf')
        self.scan_time = 0.0
        self.last_warn = 0.0
        self.prev_off = 0.0
        self.prev_t = None
        self.steer = 0.0
        self.last_seen = 0.0
        self.steer_hist = collections.deque()   # (zeit, lenkung) der letzten 0.5 s mit Linie
        self.lost_steer = None
        self.frame = 0
        self.lane = LaneDetector()
        self.rows = RowLaneDetector()
        self.guard = LaneGuard()
        self.guard_corr = 0.0
        self.race_cap = None                   # Tempo-Deckel im Rennmodus (steigt pro sauberer Runde)
        self.all_laps = []                     # alle Rundenzeiten dieser Fahrt (für meta.json)
        self.ml_line_t = -1e9                  # zuletzt blaue Linie im Bild (ML-Modus)
        self.lap_clean = True
        self.obstacle_time = -1e9
        self.laps = LapTimer(on_width=self.g('lap_on_width'), min_lap_s=self.g('lap_min_s'))
        self.marker = 0.0
        self.ml = None
        self.ml_hand = False                   # Modell lenkt direkt (aus Handfahrten gelernt)
        self.ml_ms_sum, self.ml_n = 0.0, 0
        model = self.g('ml_model')
        if model:
            if not os.path.isabs(model):
                model = os.path.join(os.path.dirname(os.path.abspath(__file__)), model)
            try:
                from ml_detector import MLDetector
                self.ml = MLDetector(model, self.g('ml_threads'))
                self.ml_hand = self.ml.meta.get('target') in ('hand', 'mix')   # Modell lenkt direkt
                role = 'FÄHRT (mode ml)' if self.g('mode') == 'ml' else 'Schattenbetrieb (fährt nicht)'
                self.get_logger().info(f'ML-Modell geladen, {role}: {self.ml.describe()}')
            except Exception as e:                       # z. B. onnxruntime fehlt (System-Python)
                self.get_logger().error(f'ML-Modell nicht geladen ({type(e).__name__}: {e}). '
                                        'Linienfolger läuft ohne Modell; mode ml fährt NICHT.')
        elif self.g('mode') == 'ml':
            self.get_logger().error('mode ml ohne ml_model: kein Detektor, Auto fährt nicht.')
        self.track = None
        self.track_racing = False
        self.track_target = None
        if self.g('track_mode') == 'auto':
            base = os.path.dirname(os.path.abspath(__file__))
            self.track = TrackProfile(thr0=self.g('track_thr0'), explore_speed=self.g('speed'),
                                      v_min=self.g('min_drive_speed'), v_max=self.g('track_v_max'),
                                      explore_laps=self.g('track_explore_laps'))
            tf = self.g('track_file')
            if tf and not os.path.isabs(tf):
                tf = os.path.join(base, tf)
            self.track_path = tf or os.path.join(base, 'tracks', time.strftime('track_%Y%m%d_%H%M%S.json'))
            if tf and os.path.exists(tf):
                self.track.load(tf)
                self.track_racing = self.track.ready
                self.get_logger().info(f'Streckenprofil geladen: {tf} -> Rennmodus')
            else:
                self.get_logger().info(f'Streckenprofil: Erkundung (Gas {self.g("speed")}), '
                                       f'speichert nach {self.track_path}')
        self.rec = None
        if self.g('record'):
            self.rec = DriveRecorder(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs'))
            # meta.json (seit 2026-12-17): wer/was/womit gefahren wurde, für die Auswertung (Kap. 6)
            self.param_changes = []
            self.add_post_set_parameters_callback(self._log_param_change)
            self._meta_timer = self.create_timer(1.0, self._write_meta_once)
            self.get_logger().info(f'Fahrtaufzeichnung: {self.rec.dir}')

    def g(self, name):
        return self.get_parameter(name).value

    def on_hand(self, msg):
        self.hand = (float(msg.angular.z), float(msg.linear.x), time.monotonic())

    def on_scan(self, msg):
        self.front_min = front_obstacle_distance(
            msg.ranges, msg.angle_min, msg.angle_increment,
            self.g('front_angle_deg'), self.g('lidar_flipped'),
            max(self.g('min_range'), msg.range_min), self.g('car_half_width'),
            self.g('lidar_to_front'), self.g('self_mask'))
        self.scan_time = time.monotonic()

    def on_image(self, msg):
        now = time.monotonic()
        mode = self.g("mode")
        if self.g('explore_mode') and self.track is not None and not self.track_racing:
            mode = self.g('explore_mode')         # Erkundung mit dem klassischen Linienfolger
        self.active_mode = mode
        gray = image_to_gray(msg)
        path = []
        ml_out = (None, None, None)
        if self.ml is not None:
            bgr_ml = image_to_bgr(msg)
            if bgr_ml is not None:
                ml_out = self.ml.predict(bgr_ml)
                self.ml_ms_sum += ml_out[2]
                self.ml_n += 1
        if mode == 'rows':
            color = self.g('line_color')
            bgr = image_to_bgr(msg) if color == 'blue' else None
            off, mask, y0, sides = self.rows.detect(gray, self.g('roi_top'),
                                                    self.g('line_is_dark'), self.g('threshold'),
                                                    0.0, 0.0, bgr, color, self.g('line_min_sat'))
            path = self.rows.path
        elif mode == 'lane':
            color = self.g('line_color')
            bgr = image_to_bgr(msg) if color == 'blue' else None
            off, mask, y0, sides = self.lane.detect(gray, self.g('roi_top'),
                                                    self.g('line_is_dark'), self.g('threshold'),
                                                    self.g('min_line_height'), self.g('min_line_elong'),
                                                    bgr, color, self.g('line_min_sat'))
        elif mode == 'ml':
            off = ml_out[0]                               # None, wenn kein Modell geladen -> Stopp
            y0 = int(gray.shape[0] * self.g('roi_top'))
            mask = np.zeros((gray.shape[0] - y0, gray.shape[1]), np.uint8)
            sides = (None, None)
        else:
            off, mask, y0 = detect_line(gray, self.g('roi_top'), self.g('line_is_dark'),
                                        self.g('threshold'))
            sides = (None, None)
        thr = 0.0
        if off is not None:
            self.last_seen = now
            dt = (now - self.prev_t) if self.prev_t else 0.05
            d = (off - self.prev_off) / max(dt, 1e-3)
            if self.ml_hand and mode == 'ml':
                raw = off * self.g('ml_steer_gain')   # Modell gibt direkt die Lenkung aus (verstärkt)
            else:
                raw = self.g('kp') * off + self.g('kd') * d
            a = self.g('smooth')
            self.steer = float(np.clip(a * self.steer + (1 - a) * raw, -1.0, 1.0))
            self.prev_off, self.prev_t = off, now
            thr = self.g('speed')
            self.steer_hist.append((now, self.steer))
            while self.steer_hist and now - self.steer_hist[0][0] > 0.5:
                self.steer_hist.popleft()
            self.lost_steer = None
        elif now - self.last_seen < self.g('lost_hold'):
            # Linie kurz weg (z. B. in der Ecke aus dem Bild): mittlere Lenkung der letzten
            # 0.5 s halten statt des letzten (evtl. falschen) Werts, langsam weiterrollen
            if self.lost_steer is None and self.steer_hist:
                self.lost_steer = float(np.mean([s for _, s in self.steer_hist]))
            if self.lost_steer is not None:
                self.steer = self.lost_steer
            thr = self.g('min_drive_speed')
        else:
            self.steer = 0.0        # Linie verloren: Stopp
            self.steer_hist.clear()
        # Kurvenbremse, Bremszone vor Hindernissen, Mindestgas
        stop, slow = self.g('stop_dist'), self.g('slow_dist')
        dz = self.g('curve_deadzone')
        bend = max(0.0, abs(self.steer) - 0.25) / 0.75          # leichtes Lenken auf Geraden bremst nicht
        curve_ahead = None                                       # Krümmung voraus der aktiven Quelle
        if mode == 'rows':
            curve_ahead = self.rows.curve
        elif mode == 'ml':
            # Modelle aus Handfahrten (target hand/mix) lernen «Kurve voraus» = grösste |Lenkung| der nächsten
            # 0.6 s; bei viel Lenkung in der Handfahrt meldet das fast immer ~0.9 -> Kurvenbremse dauernd an
            # (Fahrt 2026-12-11 11:03: 92 % Mindestgas). Darum dort nur nach der echten Lenkung bremsen.
            if not (self.ml_hand and not self.g('hand_curve_lookahead')):
                curve_ahead = ml_out[1]
        if self.g('curve_lookahead') and curve_ahead is not None:
            # Krümmung voraus erst ab der Totzone zählen (Geraden messen 0.2-0.45, Ecken 0.8-1.0)
            bend = max(bend, max(0.0, curve_ahead - dz) / max(1e-3, 1.0 - dz))
        thr = shape_throttle(thr, bend, self.front_min, self.g('curve_slowdown'),
                             stop, slow, self.g('min_speed_frac'), self.g('min_drive_speed'))
        manual = bool(self.g('manual'))
        if self.track_racing and self.track_target is not None and off is not None and not manual:
            # Rennmodus: Gas aus dem gelernten Streckenprofil (bremst vor Kurven selbst),
            # nur noch die Bremszone vor Hindernissen kommt dazu
            thr = shape_throttle(self.track_target, 0.0, self.front_min, 0.0, stop, slow,
                                 self.g('min_speed_frac'), self.g('min_drive_speed'))
        steer_out = self.steer
        gmode = self.g('lane_guard')
        self.guard_corr = 0.0
        if (gmode == 'always' or (gmode == 'explore' and self.track is not None and not self.track_racing)) \
                and not manual and self.g('line_color') == 'blue':
            if mode in ('rows', 'lane'):
                gmask, gy0 = mask, y0                      # Farbmaske des Detektors wiederverwenden
            else:
                gbgr = image_to_bgr(msg)
                gmask, gy0 = (color_line_mask(gbgr, self.g('roi_top'), min_sat=self.g('line_min_sat'))
                              if gbgr is not None else (None, y0))
                if gmask is not None:
                    mask, y0 = gmask, gy0                  # im ML-Modus Linien im Debug-Bild zeigen
            if gmask is not None and int(np.count_nonzero(gmask)) >= self.g('ml_line_min_px'):
                self.ml_line_t = now
            if gmask is not None:
                self.guard.gain, self.guard.danger = self.g('guard_gain'), self.g('guard_danger')
                self.guard_corr = self.guard.update(gmask, gy0, gray.shape[0], now)
                if self.guard.outside:
                    # ausserhalb der Spur: Wächter lenkt allein zurück (Modell kennt die Sicht von aussen
                    # nicht), langsam; ohne Linie zu lange: anhalten, bis das Auto zurückgestellt wird
                    steer_out = float(np.clip(self.guard_corr, -1.0, 1.0))
                    thr = min(thr, self.g('min_drive_speed'))
                    if self.guard.lost:
                        thr = 0.0
                        if now - self.last_warn > 2.0:
                            self.last_warn = now
                            self.get_logger().warn('Spur verloren: Auto hält. Zurück in die Spur stellen, '
                                                   'dann fährt es weiter.')
                else:
                    steer_out = float(np.clip(steer_out + self.guard_corr, -1.0, 1.0))
        else:
            self.guard.reset()
        if manual:
            hs, ht, htime = self.hand
            if now - htime > self.g('hand_timeout'):
                hs, ht = 0.0, 0.0                               # Handy weg/losgelassen
            steer_out = float(np.clip(hs, -1.0, 1.0))
            thr = float(np.clip(ht, 0.0, 1.0)) * self.g('manual_max')

        if self.guard.outside or abs(self.guard_corr) >= self.g('race_clean_guard'):
            self.lap_clean = False
        if (mode == 'ml' and not manual and gmode != 'off' and self.g('line_color') == 'blue'
                and now - self.ml_line_t > self.g('ml_line_lost_s')):
            thr = 0.0                           # keine Linie im Bild: nicht blind weiterfahren
            self.lap_clean = False
            if now - self.last_warn > 2.0:
                self.last_warn = now
                self.get_logger().warn('Keine Linie im Bild: Stopp (fährt weiter, sobald eine Linie zu sehen ist)')
        # Sicherungen (echte Stopps, gehen über das Mindestgas)
        if self.front_min < stop:
            self.obstacle_time = now
            if now - self.last_warn > 1.0:
                self.last_warn = now
                self.get_logger().warn(f'Hindernis bei {self.front_min:.2f} m: Stopp')
        if now - self.obstacle_time < self.g('obstacle_hold'):
            thr = 0.0
        if self.g('require_lidar') and now - self.scan_time > self.g('scan_timeout'):
            thr = 0.0
            if now - self.last_warn > 1.0:
                self.last_warn = now
                self.get_logger().warn('Keine Lidar-Daten: Stopp')
        if not self.g('enabled'):
            thr = 0.0
            steer_out = 0.0     # gesperrt: Räder geradeaus (Lenkung nur im Debug-Bild sichtbar)

        cmd = Twist()
        cmd.linear.x = float(thr)
        cmd.angular.z = float(steer_out)
        self.pub.publish(cmd)
        self.frame += 1
        if self.track is not None:
            # track_v_max live änderbar (ros2 param set): Lernen und gelerntes Gas sofort begrenzen
            vmax = float(self.g('track_v_max'))
            self.track.v_max = vmax
            self.track_target = self.track.update(
                now, steer_out, thr, lost=(off is None) or self.guard.outside,   # abgekommen = Problemstelle
                saturated=abs(steer_out) > 0.95,
                obstacle=now - self.obstacle_time < self.g('obstacle_hold'))
            if self.track_target is not None:
                self.track_target = min(self.track_target, vmax)
                if self.race_cap is not None and self.g('race_ramp_step') > 0:
                    self.track_target = min(self.track_target, self.race_cap)
        lap_time = self.update_lap(msg, now)
        if self.rec is not None:
            every = int(self.g('record_image_every'))
            img = None
            if every > 0 and self.frame % every == 0:
                img = image_to_bgr(msg) if msg.encoding in ('rgb8', 'bgr8') else gray
            self.rec.write(now, bool(self.g('enabled')), off, steer_out, thr, self.g('speed'), bend,
                           curve_ahead if curve_ahead is not None else 0.0,
                           self.front_min, len(path), sides,
                           self.g('kp'), self.g('smooth'), img,
                           self.marker, self.laps.lap, lap_time, ml_out,
                           manual, self.steer,
                           self.track.pos if self.track_racing else None, self.track_target,
                           self.guard_corr)
        if self.frame % max(1, int(self.g('debug_every'))) == 0:
            self.publish_debug(gray, mask, y0, off, sides, path, ml_out, msg)

    def update_lap(self, msg, now):
        """Querband prüfen und Runden zählen. Rückgabe: Rundenzeit (s), wenn gerade eine fertig wurde."""
        if not self.g('lap_timer'):
            return None
        bgr = image_to_bgr(msg)
        if bgr is None:
            return None                   # Graubild-Kamera: keine Farbe, keine Rundenzeit
        color = self.g('lap_color')
        hues = LAP_HUES.get(color) if color != 'custom' else self.g('lap_hue')
        if not hues:
            return None
        # Band nur in der 4:3-Mitte messen: so bleibt lap_on_width (Anteil der Bildbreite) bei 16:9 gültig
        lmask, _ = marker_mask(center_4_3(bgr), hues, self.g('lap_band_top'), self.g('lap_min_sat'))
        self.marker = marker_width(lmask)
        self.laps.on_width = self.g('lap_on_width')
        self.laps.min_lap_s = self.g('lap_min_s')
        ev = self.laps.update(now, self.marker, bool(self.g('enabled')))
        if ev is None:
            return None
        kind, t = ev
        self.track_line(now)
        if kind == 'start':
            self.get_logger().info('Start-Ziel-Linie: Zeitmessung läuft')
            return None
        self.lap_pub.publish(Float32(data=float(t)))
        self.all_laps.append(float(t))          # LapTimer leert seine Liste beim Sperren (enabled false)
        self.get_logger().info(f'Runde {self.laps.lap}: {t:.2f} s (Bestzeit {self.laps.best:.2f} s)')
        return t

    def track_line(self, now):
        """Überfahrt der Start-Ziel-Linie ans Streckenprofil melden, ggf. Rennmodus starten."""
        if self.track is None:
            return
        msg = self.track.on_line(now)
        if msg:
            self.get_logger().info(f'Streckenprofil: {msg}')
        if self.track.ready:
            if (not self.track_racing and self.g('track_auto_race') and not self.g('manual')):
                self.track_racing = True
                self.get_logger().info('Streckenprofil fertig: RENNMODUS, Gas wird pro Runde gelernt'
                                       + (f', Lenkung jetzt {self.g("mode")}' if self.g('explore_mode') else ''))
            self.update_race_cap()
            try:
                self.track.save(self.track_path)
            except OSError as e:
                self.get_logger().warn(f'Streckenprofil nicht gespeichert: {e}')

    def update_race_cap(self):
        """An der Start-Ziel-Linie im Rennmodus: Tempo-Deckel nach sauberer Runde +step, sonst -step."""
        step = float(self.g('race_ramp_step'))
        base = float(self.g('speed'))
        if not self.track_racing or step <= 0:
            self.race_cap, self.lap_clean = None, True
            return
        if self.race_cap is None:
            self.race_cap = base                # erste Rennrunde: Erkundungstempo
            self.get_logger().info(f'Rennmodus: Tempo-Deckel startet bei {base:.3f}, +{step:.3f} pro saubere Runde')
        elif self.lap_clean:
            self.race_cap = min(float(self.g('track_v_max')), self.race_cap + step)
            self.get_logger().info(f'Saubere Runde: Tempo-Deckel {self.race_cap:.3f}')
        else:
            self.race_cap = max(base, self.race_cap - step)
            self.get_logger().info(f'Wächter griff ein: Tempo-Deckel {self.race_cap:.3f}')
        self.lap_clean = True

    def _log_param_change(self, params):
        t = round(time.monotonic() - self.rec.t0, 2) if getattr(self.rec, 't0', None) else None
        for p in params:
            self.param_changes.append({'t': t, 'zeit': time.strftime('%H:%M:%S'), 'name': p.name, 'wert': p.value})

    def _write_meta_once(self):
        self._meta_timer.cancel()
        self.write_meta(final=False)

    def write_meta(self, final=False):
        """Schreibt drive_<zeit>/meta.json: Einstellungen, Modell, Git-Stand, Live-Änderungen, (am Ende) Runden."""
        if self.rec is None:
            return
        base = os.path.dirname(os.path.abspath(__file__))
        try:
            git = subprocess.run(['git', '-C', base, 'describe', '--always', '--dirty'], capture_output=True,
                                 text=True, timeout=2).stdout.strip()
        except Exception:
            git = None
        params = {}
        for name, p in self._parameters.items():
            v = p.value
            params[name] = list(v) if isinstance(v, (list, tuple)) or type(v).__name__ == 'array' else v
        mm = getattr(self.ml, 'meta', {}) if self.ml is not None else {}
        meta = {
            'fahrt': os.path.basename(self.rec.dir),
            'start': time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(time.time() - (time.monotonic() - self.rec.t0)))
            if getattr(self.rec, 't0', None) else None,
            'git': git,
            'modus': 'Hand' if self.g('manual') else self.g('mode'),
            'modell': os.path.basename(self.g('ml_model')) if self.g('ml_model') else None,
            'modell_info': {k: mm.get(k) for k in ('aspect', 'preprocess_version', 'target', 'created', 'val_mae',
                                                     'train_drives', 'init_from') if k in mm},
            'streckenprofil': self.track_path if self.track is not None else None,
            'rennmodus_beim_start': bool(self.track_racing) if not final else None,
            'parameter': params,
            'live_aenderungen': self.param_changes,
        }
        if final:
            meta['ende'] = time.strftime('%Y-%m-%d %H:%M:%S')
            meta['runden_s'] = [round(t, 2) for t in self.all_laps]
            meta['bestzeit_s'] = round(min(self.all_laps), 2) if self.all_laps else None
        try:
            with open(os.path.join(self.rec.dir, 'meta.json'), 'w') as f:
                json.dump(meta, f, indent=1, ensure_ascii=False, default=str)
        except OSError as e:
            self.get_logger().warn(f'meta.json nicht geschrieben: {e}')

    def destroy_node(self):
        self.write_meta(final=True)
        if self.ml_n:
            self.get_logger().info(f'ML-Modell: {self.ml_n} Bilder, im Mittel '
                                   f'{self.ml_ms_sum / self.ml_n:.1f} ms pro Bild')
        if self.laps.laps:
            txt = ', '.join(f'{t:.2f}' for t in self.laps.laps)
            self.get_logger().info(f'Rundenzeiten (s): {txt}; Bestzeit {self.laps.best:.2f} s')
        if self.rec is not None:
            self.rec.close()
        super().destroy_node()

    def publish_debug(self, gray, mask, y0, off, sides=(None, None), path=(), ml_out=(None, None, None),
                      msg=None):
        if (self.dbg is None or self.dbg.get_subscription_count() == 0) and self.dbg_jpg.get_subscription_count() == 0:
            return
        h, w = gray.shape
        color = image_to_bgr(msg) if (msg is not None and self.g('debug_color')) else None
        img = color.copy() if color is not None else cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        img[y0:, :, 1] = np.maximum(img[y0:, :, 1], mask)  # Linie grün markieren
        cv2.line(img, (w // 2, y0), (w // 2, h - 1), (255, 0, 0), 1)
        for sx in sides:                                     # erkannte Begrenzungslinien gelb
            if sx is not None:
                cv2.line(img, (int(sx), y0), (int(sx), h - 1), (0, 255, 255), 1)
        for px, py in path:                                  # Spurmitte je Zeile: magenta Punkte
            cv2.circle(img, (int(np.clip(px, 0, w - 1)), int(py)), 2, (255, 0, 255), -1)
        if off is not None:
            x = int(w / 2 + off * w / 2)
            cv2.line(img, (x, y0), (x, h - 1), (0, 0, 255), 2)
        if ml_out[0] is not None:                            # ML-Spurmitte: orange, gestrichelt wirkend
            xm = int(w / 2 + ml_out[0] * w / 2)
            for yy in range(y0, h - 1, 8):
                cv2.line(img, (xm, yy), (xm, min(h - 1, yy + 4)), (0, 165, 255), 2)
            cv2.putText(img, f'ML {ml_out[0]:+.2f} k{ml_out[1]:.2f} {ml_out[2]:.0f}ms', (4, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 165, 255), 1, cv2.LINE_AA)
        if self.g('lap_timer'):                              # Rundenanzeige oben links
            txt = f'Runde {self.laps.lap}  Band {self.marker:.2f}'
            if self.laps.best is not None:
                txt += f'  Best {self.laps.best:.1f}s'
            col = (0, 255, 255) if self.marker >= self.g('lap_on_width') else (255, 255, 255)
            cv2.putText(img, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
        if self.guard_corr != 0.0 or self.guard.lost:       # Spurhalte-Wächter greift ein
            yb = int(h * (1.0 - self.guard.band))
            cv2.line(img, (0, yb), (w - 1, yb), (0, 0, 255), 1)
            gt = ('SPUR VERLOREN - zurueckstellen' if self.guard.lost else
                  f'AUSSERHALB -> zurueck {self.guard_corr:+.2f}' if self.guard.outside else
                  f'WAECHTER {self.guard_corr:+.2f}')
            cv2.putText(img, gt, (4, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1, cv2.LINE_AA)
        if self.track is not None:                          # Streckenprofil: Modus, Position, Ziel-Gas
            if self.track_racing:
                tt = f'RENNEN Pos {self.track.pos:.2f}'
                if self.track_target is not None:
                    tt += f' Gas {self.track_target:.3f}' + (f' Deckel {self.race_cap:.2f}' if self.race_cap is not None else '')
                col = (0, 255, 0)
            else:
                n = len(self.track.laps) + 1
                tt = f'ERKUNDUNG Runde {n}' + (f'/{self.track.explore_laps}' if n <= self.track.explore_laps else ' extra')
                tt += f' ({getattr(self, "active_mode", "")})'
                col = (0, 200, 255)
            cv2.putText(img, tt, (4, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
        if self.dbg_jpg.get_subscription_count() > 0:
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(self.g('debug_jpeg_quality'))])
            if ok:
                cm = CompressedImage()
                cm.header.stamp = self.get_clock().now().to_msg()
                cm.format = 'jpeg'
                cm.data = jpg.tobytes()
                self.dbg_jpg.publish(cm)
        if self.dbg is not None and self.dbg.get_subscription_count() > 0:
            out = Image()
            out.height, out.width = img.shape[:2]
            out.encoding = 'bgr8'
            out.step = out.width * 3
            out.data = img.tobytes()
            self.dbg.publish(out)


def main():
    rclpy.init()
    node = LineFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as e:
        # Ctrl-C über start_auto.sh beendet den ROS-Kontext; ein Bild in Arbeit wirft dann RCLError /
        # ExternalShutdownException. Trotzdem sauber abschliessen (Rundenzeiten, meta.json, CSV schliessen).
        if not isinstance(e, KeyboardInterrupt) and rclpy.ok():
            raise
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
