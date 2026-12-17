"""Tests für die Rundenzeit (läuft auf dem Pi in ~/lap_test, ROS_DOMAIN_ID=77)."""
import glob
import os
import sys

import cv2
import numpy as np

from lap_timer import LAP_HUES, LapTimer, marker_mask, marker_width

ok = True


def check(name, cond, info=''):
    global ok
    ok &= bool(cond)
    print(f"{'OK ' if cond else 'FEHLER'} {name} {info}")


# 1) LapTimer-Logik mit künstlichem Signal (30 Bilder/s)
lt = LapTimer(min_lap_s=3.0)
events = []
def drive(widths, t0, en=True):
    for i, w in enumerate(widths):
        ev = lt.update(t0 + i / 30.0, w, en)
        if ev:
            events.append((round(t0 + i / 30.0, 2), ev[0], round(ev[1], 2)))

band = [0.0] * 10 + [0.3, 0.7, 0.9, 0.8, 0.4, 0.1] + [0.0] * 10
drive(band, 0.0)                    # Start
drive(band, 1.0)                    # 1 s später: zu schnell, ignorieren
drive(band, 10.0)                   # Runde 1 (10 s)
drive([0.9, 0.1, 0.9, 0.1, 0.9], 15.0)   # Flackern ohne 5 freie Bilder -> höchstens 1 Ereignis
drive(band, 30.0)
print('Ereignisse:', events)
check('Start erkannt', events[0][1] == 'start')
check('Doppelzählung unterdrückt', not any(e[0] < 9 and e[1] == 'lap' for e in events))
check('Runde 1 ~10 s', any(e[1] == 'lap' and abs(e[2] - 10.0) < 0.1 for e in events))
lt2 = LapTimer()
lt2.update(0, 0.9, True); lt2.update(5, 0.0, False)
check('Sperre setzt zurück', lt2.start is None and lt2.lap == 0)

# 2) Keine Fehlauslösung auf allen aufgezeichneten Bildern (Steinboden, ohne Band)
imgs = sorted(glob.glob(os.path.expanduser('~/auto/logs/drive_*/img/*.jpg')))
worst = (0.0, '')
for p in imgs:
    im = cv2.resize(cv2.imread(p), (320, 240))
    for col in ('red', 'green', 'yellow'):
        w = marker_width(marker_mask(im, LAP_HUES[col])[0])
        if w > worst[0]:
            worst = (w, f'{col} {os.path.basename(os.path.dirname(os.path.dirname(p)))}/{os.path.basename(p)}')
for col in ('red', 'yellow'):
    mx = max(marker_width(marker_mask(cv2.resize(cv2.imread(p), (320, 240)), LAP_HUES[col])[0]) for p in imgs)
    print(f'   Info: {col} auf echten Bildern ohne Band: max Breite {mx:.2f}'
          f'{"  -> NICHT verwenden" if mx >= 0.3 else ""}')
green_max = max(marker_width(marker_mask(cv2.resize(cv2.imread(p), (320, 240)), LAP_HUES['green'])[0]) for p in imgs)
check(f'grün (Standard): {len(imgs)} echte Bilder ohne Band, max Breite < 0.2', green_max < 0.2, f'{green_max:.2f}')

# 3) Künstliche Querbänder auf echtem Bodenbild (leicht schräg, 18 px dick)
base = cv2.resize(cv2.imread(imgs[len(imgs) // 2]), (320, 240))
for col, bgr_col in (('green', (60, 170, 40)), ('red', (40, 30, 200))):
    im_c = base.copy()
    cv2.line(im_c, (0, 200), (319, 188), bgr_col, 18)
    w = marker_width(marker_mask(im_c, LAP_HUES[col])[0])
    check(f'Querband {col} erkannt', w >= 0.5, f'Breite {w:.2f}')
    if col == 'green':
        im = im_c
# Ganzes Bild farbig (Wand vor der Kamera) darf nicht zählen
wall = np.full_like(base, (40, 30, 200))
check('farbige Fläche (Wand) zählt nicht', marker_width(marker_mask(wall, LAP_HUES['red'])[0]) == 0.0)
# Band ganz nah (dick, 40 px) muss noch zählen
thick = base.copy(); cv2.line(thick, (0, 210), (319, 205), (60, 170, 40), 40)
w3 = marker_width(marker_mask(thick, LAP_HUES['green'])[0])
check('dickes Band (nah) zählt noch', w3 >= 0.5, f'Breite {w3:.2f}')

# 4) Integration: Linienfolger-Node mit Kunstbildern füttern
if '--node' in sys.argv:
    import rclpy
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import Image
    import line_follower as lf

    rclpy.init(args=["test", "--ros-args", "-p", "record:=false"])   # keine Aufzeichnung in logs/
    node = lf.LineFollower()
    node.set_parameters([Parameter('record', value=False), Parameter('enabled', value=True),
                         Parameter('require_lidar', value=False)])
    node.rec = None
    got = []
    node.create_subscription(lf.Float32, '/lap_time', lambda m: got.append(m.data), 10)

    def msg_of(bgr):
        m = Image(); m.height, m.width = bgr.shape[:2]; m.encoding = 'bgr8'
        m.step = m.width * 3; m.data = bgr.tobytes(); return m

    import time as _t
    fake = [0.0]
    lf.time.monotonic = lambda: fake[0]
    seq = []
    for lap_t in (0.0, 6.0, 12.5):
        seq += [(lap_t + i / 30.0, base) for i in range(10)]
        seq += [(lap_t + (10 + i) / 30.0, im) for i in range(4)]
        seq += [(lap_t + (14 + i) / 30.0, base) for i in range(10)]
    for t, frame in seq:
        fake[0] = t
        node.on_image(msg_of(frame))
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.05)
    print('   /lap_time empfangen:', [round(x, 2) for x in got], 'Runden:', node.laps.laps)
    check('Node zählt 2 Runden (6.0 s, 6.5 s)', [round(x, 1) for x in node.laps.laps] == [6.0, 6.5])
    check('/lap_time publiziert', len(got) == 2)
    node.destroy_node()
    rclpy.shutdown()

print('ALLE TESTS OK' if ok else 'TESTS FEHLGESCHLAGEN')
sys.exit(0 if ok else 1)
