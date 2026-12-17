#!/usr/bin/env python3
"""Zeichnet ein Streckenprofil (tracks/*.json) als ungefähren Streckenplan, eingefärbt nach Gas.

Das Auto kennt keine Meter und keine Himmelsrichtung, nur «wie stark gelenkt an welcher Stelle der
Runde». Daraus wird die Form rekonstruiert: Lenkung -> Krümmung, aufsummiert = Fahrtrichtung.
Die Lenkung wird so skaliert, dass eine Runde genau eine volle Drehung (360°) ergibt, und der
kleine Rest wird verteilt, damit sich die Runde schliesst. Krümmung = Vorzeichen * |Lenkung|^p:
p wird so gewählt, dass sich die Runde von selbst am besten schliesst (Lenkung am Anschlag heisst
nicht doppelt so enge Kurve wie halber Ausschlag; Strecke 2026-12-05: p 0.5, Lücke 0.7 % statt 6 %). Die Form ist darum nur ungefähr
(Lenkung am Anschlag, Rutschen, ungleiches Tempo verzerren sie), Reihenfolge und Art der Kurven stimmen.

Aufruf:  python3 track_map.py [tracks/track_....json] [ausgabe.png]
         (ohne Angabe: neuestes Profil, Bild daneben als .png)
"""
import glob
import json
import os
import sys

import cv2
import numpy as np


def _raw(s, p):
    e = np.sign(s) * np.abs(s) ** p
    total = e.sum()
    if abs(total) < 1e-6:
        return None
    heading = -np.cumsum(e) * 2 * np.pi / abs(total)   # Lenkung + = rechts = im Uhrzeigersinn
    return np.cumsum(np.cos(heading)), np.cumsum(np.sin(heading)), heading


def best_power(s):
    """Exponent p (0.3..1.5), bei dem die Runde ohne Korrektur am besten schliesst."""
    best = (None, 1.0)
    for p in np.arange(0.3, 1.51, 0.05):
        r = _raw(s, p)
        if r is not None:
            g = np.hypot(r[0][-1], r[1][-1]) / len(s)
            if best[0] is None or g < best[0]:
                best = (g, float(p))
    return best[1], best[0]


def shape(profile, power=None):
    s = np.asarray(profile, float)
    if power is None:
        power, _ = best_power(s)
    s = np.sign(s) * np.abs(s) ** power
    total = s.sum()
    if abs(total) < 1e-6:
        raise ValueError('Profil ohne Gesamtdrehung, keine Runde?')
    k = 2 * np.pi / abs(total)
    heading = -np.cumsum(s) * k                   # Lenkung + = rechts = im Uhrzeigersinn
    x = np.concatenate([[0.0], np.cumsum(np.cos(heading))])
    y = np.concatenate([[0.0], np.cumsum(np.sin(heading))])
    t = np.linspace(0, 1, len(x))                 # Schliessfehler gleichmässig verteilen
    x -= t * x[-1]
    y -= t * y[-1]
    return x, y


def color(v, lo, hi):
    """Gas -> Farbe (BGR): blau = langsam, grün, rot = schnell."""
    a = 0.0 if hi <= lo else float(np.clip((v - lo) / (hi - lo), 0, 1))
    hsv = np.uint8([[[int(120 - 120 * a), 230, 255]]])   # OpenCV-Farbton 120 = blau, 0 = rot
    return tuple(int(c) for c in cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0])


def draw(d, size=700):
    x, y = shape(d['profile'])
    speed = np.asarray(d.get('speed') or [0] * len(d['profile']), float)
    pad = 60
    sx, sy = x.max() - x.min(), y.max() - y.min()
    sc = (size - 2 * pad) / max(sx, sy)
    px = ((x - x.min()) * sc + pad + (size - 2 * pad - sx * sc) / 2).astype(int)
    py = (size - ((y - y.min()) * sc + pad + (size - 2 * pad - sy * sc) / 2)).astype(int)
    img = np.full((size + 60, size, 3), 255, np.uint8)
    lo, hi = float(speed.min()), float(speed.max())
    for i in range(len(speed)):
        cv2.line(img, (px[i], py[i]), (px[i + 1], py[i + 1]), color(speed[i], lo, hi), 9, cv2.LINE_AA)
    for i in range(0, len(speed), 10):                # Marken alle 10 % der Runde
        cv2.putText(img, f'{i}%', (px[i] + 8, py[i] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1, cv2.LINE_AA)
    # Start-Ziel-Linie quer zur Fahrtrichtung, Pfeil in Fahrtrichtung
    dx, dy = px[2] - px[0], py[2] - py[0]
    n = np.hypot(dx, dy) or 1
    ox, oy = int(-dy / n * 18), int(dx / n * 18)
    cv2.line(img, (px[0] - ox, py[0] - oy), (px[0] + ox, py[0] + oy), (0, 200, 230), 5)
    cv2.arrowedLine(img, (px[0], py[0]), (int(px[0] + dx / n * 40), int(py[0] + dy / n * 40)), (0, 0, 0), 2,
                    tipLength=0.4)
    times = d.get('lap_times') or []
    txt = f'Gas {lo:.3f} (blau) bis {hi:.3f} (rot)'
    if times:
        txt += f'   Runden {len(times)}, Bestzeit {min(times):.1f} s, letzte {times[-1]:.1f} s'
    cv2.putText(img, txt, (12, size + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, 'Form nur ungefaehr (aus der Lenkung rekonstruiert), gelb = Start-Ziel',
                (12, size + 48), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (90, 90, 90), 1, cv2.LINE_AA)
    return img


if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    src = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.join(here, 'tracks', '*.json')),
                                                    key=os.path.getmtime)
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + '.png'
    with open(src) as f:
        data = json.load(f)
    cv2.imwrite(out, draw(data))
    print(f'{src} -> {out}')
