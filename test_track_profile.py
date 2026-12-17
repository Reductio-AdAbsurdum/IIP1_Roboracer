#!/usr/bin/env python3
"""Offline-Test des Streckenprofils an Aufzeichnungen (ohne Auto).

Aufruf:  python3 test_track_profile.py logs/drive_A [logs/drive_B]
  drive_A: daraus wird das Profil erkundet (Runden zwischen Überfahrten der Start-Ziel-Linie)
  drive_B: (optional, sonst A) darauf wird die Ortung geprüft: geschätzte Position vs. echte
           (echte = Weganteil der Runde, nachträglich aus der ganzen Runde berechnet).
Die Überfahrten werden aus der Spalte lap gelesen; fehlt sie (alte Fahrten), aus den Bildern
mit dem Rundenzähler (lap_color yellow) neu bestimmt.
"""
import csv
import os
import sys

import numpy as np

from track_profile import TrackProfile


def line_events(d, rows):
    laps = [int(r['lap'] or 0) for r in rows]
    ev = [float(rows[i]['t']) for i in range(1, len(rows)) if laps[i] != laps[i - 1]]
    if ev:
        return ev
    import cv2
    from lap_timer import LAP_HUES, LapTimer, marker_mask, marker_width
    lt, ev = LapTimer(on_width=0.5, min_lap_s=8.0), []
    for r in rows:
        if r['image']:
            w = marker_width(marker_mask(cv2.imread(os.path.join(d, 'img', r['image'])), LAP_HUES['yellow'], 0.55, 60)[0])
            if lt.update(float(r['t']), w, True):
                ev.append(float(r['t']))
    return ev


def load(d):
    rows = list(csv.DictReader(open(os.path.join(d, 'drive.csv'))))
    return rows, line_events(d, rows)


def run(tp, rows, ev, check=False, verbose=True):
    errs = []
    ei = 0
    lap_rows = []
    for r in rows:
        t = float(r['t'])
        while ei < len(ev) and t >= ev[ei]:
            if check and tp.ready and lap_rows:
                errs += lap_error(tp, lap_rows)
            msg = tp.on_line(ev[ei])
            if msg and verbose:
                print('  ', msg)
            ei += 1
            lap_rows = []
        thr = float(r['thr'] or 0)
        g = tp.update(t, float(r['steer'] or 0), thr if r['enabled'] == '1' else 0.0)
        lap_rows.append((t, thr, tp.pos, g))
    return errs


def lap_error(tp, lap_rows):
    a = np.array([(t, thr, p) for t, thr, p, _ in lap_rows])
    dt = np.diff(a[:, 0], prepend=a[0, 0])
    d = np.cumsum(np.maximum(0, a[:, 1] - tp.thr0) * dt)
    if d[-1] <= 0 or a[-1, 0] - a[0, 0] > 60:
        return []
    truth = d / d[-1]
    e = np.abs(a[:, 2] - truth)
    print(f'   Ortung in dieser Runde ({a[-1,0]-a[0,0]:.0f} s): Fehler Mittel {e.mean()*100:.1f} %, '
          f'max {e.max()*100:.1f} % der Runde')
    return list(e)


if __name__ == '__main__':
    A = sys.argv[1]
    B = sys.argv[2] if len(sys.argv) > 2 else A
    tp = TrackProfile()
    rows, ev = load(A)
    print(f'Erkundung auf {os.path.basename(A)} ({len(ev)} Überfahrten)')
    run(tp, rows, ev)
    if not tp.ready:
        sys.exit('Kein Profil: Runden zu unterschiedlich.')
    rows, ev = load(B)
    print(f'Ortung auf {os.path.basename(B)} ({len(ev)} Überfahrten)')
    tp.reset_lap(None)
    e = run(tp, rows, ev, check=True, verbose=False)
    if e:
        print(f'Gesamt: Fehler Mittel {np.mean(e)*100:.1f} %, 90 % unter {np.percentile(e, 90)*100:.1f} % der Runde')
