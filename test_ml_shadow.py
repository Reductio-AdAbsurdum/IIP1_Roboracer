"""Test ML-Schattenbetrieb und mode ml (ohne Kamera/Motoren, eigene ROS-Domain).

Aufruf auf dem Pi (im Ordner mit line_follower.py):
  source /opt/ros/jazzy/setup.bash
  ROS_DOMAIN_ID=77 ~/venv_ml/bin/python test_ml_shadow.py models/<modell>.onnx   (mit onnxruntime)
  ROS_DOMAIN_ID=77 python3 test_ml_shadow.py models/<modell>.onnx --fallback   (System-Python ohne onnxruntime)
Füttert aufgezeichnete Bilder (logs/drive_*/img) in den Linienfolger und prüft die Ausgaben.
Die eigenen Test-Aufzeichnungen in logs/ werden am Ende gelöscht (sonst landen sie im Training).
"""
import csv
import glob
import os
import shutil
import sys

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

import line_follower as lf

ok = True
test_dirs = []                                   # eigene Aufzeichnungen, werden am Ende gelöscht


def check(name, cond, info=''):
    global ok
    ok &= bool(cond)
    print(f"{'OK ' if cond else 'FEHLER'} {name} {info}")


def msg_of(bgr):
    m = Image()
    m.height, m.width = bgr.shape[:2]
    m.encoding = 'bgr8'
    m.step = m.width * 3
    m.data = bgr.tobytes()
    return m


def run(model, mode, enabled, frames, record):
    args = [sys.argv[0], '--ros-args', '-p', f'mode:={mode}',
            '-p', f'record:={str(record).lower()}', '-p', 'require_lidar:=false',
            '-p', f'enabled:={str(enabled).lower()}', '-p', 'record_image_every:=0']
    if model:                                    # leerer Parameter ist für ROS ungültig (wie start_auto.sh)
        args += ['-p', f'ml_model:={model}']
    rclpy.init(args=args)
    node = lf.LineFollower()
    cmds = []
    node.create_subscription(Twist, '/cmd_drive', lambda m: cmds.append((m.linear.x, m.angular.z)), 10)
    real = lf.time.monotonic
    clock = [real()]
    lf.time.monotonic = lambda: clock[0]       # simulierte Uhr: Bilder im echten 30-Bilder-Takt
    try:                                       # (sonst wird der kd-Anteil bei schnellem Einspeisen riesig)
        for f in frames:
            clock[0] += 1.0 / 30.0
            node.on_image(msg_of(f))
    finally:
        lf.time.monotonic = real
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.02)
    rec_dir = node.rec.dir if node.rec else None
    if rec_dir:
        test_dirs.append(rec_dir)
    ml_loaded = node.ml is not None
    node.destroy_node()
    rclpy.shutdown()
    return cmds, rec_dir, ml_loaded


model = sys.argv[1]
fallback = '--fallback' in sys.argv
paths = sorted(glob.glob(os.path.expanduser('~/auto/logs/drive_20261203_142059/img/*.jpg')))[20:140]
frames = [cv2.resize(cv2.imread(p), (320, 240)) for p in paths]
print(f'{len(frames)} echte Bilder (aus der Aufzeichnung, auf 320x240 vergrössert)')

# 1) Schattenbetrieb: mode rows + Modell
cmds, rec_dir, loaded = run(model, 'rows', False, frames, True)
rows = list(csv.DictReader(open(os.path.join(rec_dir, 'drive.csv'))))
have = [r for r in rows if r.get('ml_offset')]
if fallback:
    check('Fallback: Modell nicht geladen, Node läuft trotzdem', not loaded and len(rows) == len(frames))
    check('Fallback: Spalten ml_* leer', not have)
else:
    check('Schattenbetrieb: Modell geladen', loaded)
    check('drive.csv hat Spalten ml_offset/ml_curve/ml_ms', 'ml_ms' in rows[0])
    check('ML-Wert für jedes Bild', len(have) == len(frames), f'{len(have)}/{len(frames)}')
    ms = [float(r['ml_ms']) for r in have]
    check('Rechenzeit < 15 ms im Mittel', np.mean(ms) < 15, f'Mittel {np.mean(ms):.1f} ms, max {max(ms):.1f} ms')
    both = [r for r in have if r['offset']]
    d = [abs(float(r['ml_offset']) - float(r['offset'])) for r in both]
    print(f'   Info: |ML - Detektor| offset im Mittel {np.mean(d):.3f} ({len(both)} Bilder mit beiden Werten)')
    check('Schattenbetrieb fährt nicht anders (enabled=false -> Gas 0)', all(c[0] == 0.0 for c in cmds))

if not fallback:
    # 2) mode ml, freigegeben: Gas > 0 und Lenkrichtung folgt dem Modell
    cmds, rec_dir2, _ = run(model, 'ml', True, frames, True)
    rows2 = list(csv.DictReader(open(os.path.join(rec_dir2, 'drive.csv'))))
    drove = [c for c in cmds if c[0] > 0]
    check('mode ml: fährt (Gas > 0)', len(drove) > len(cmds) * 0.8, f'{len(drove)}/{len(cmds)}')
    pairs = np.array([(float(r['ml_offset']), float(r['steer'])) for r in rows2[5:] if r['ml_offset']])
    corr = float(np.corrcoef(pairs[:, 0], pairs[:, 1])[0, 1])   # Lenkung = geglätteter PD auf offset
    check('mode ml: Lenkung folgt dem Modell-offset (Korrelation > 0.7)', corr > 0.7, f'r = {corr:.2f}')
    check('mode ml: offset-Spalte = ML-Wert', all(r['offset'] == r['ml_offset'] for r in rows2 if r['ml_offset']))
    # 3) mode ml ohne Modell: darf nicht fahren
    cmds3, _, _ = run('', 'ml', True, frames[:20], False)
    check('mode ml ohne Modell: Gas bleibt 0', all(c[0] == 0.0 for c in cmds3))

for d in test_dirs:
    shutil.rmtree(d, ignore_errors=True)
print(f'{len(test_dirs)} Test-Aufzeichnungen gelöscht')
print('ALLE TESTS OK' if ok else 'TESTS FEHLGESCHLAGEN')
sys.exit(0 if ok else 1)
