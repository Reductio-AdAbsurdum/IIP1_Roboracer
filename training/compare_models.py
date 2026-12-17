#!/usr/bin/env python3
"""Vergleicht zwei Lenkmodelle (ONNX) auf einer autonomen Fahrt mit Spurhalte-Wächter.

Gemessen wird, wie nahe jedes Modell an der GEFAHRENEN Lenkung liegt (Modell + Korrektur des Wächters),
getrennt nach:
  Wächter-Stellen   Bilder, in denen der Wächter korrigiert hat: hier zählt es (bessere Lenkung als das alte Modell)
  normal            übrige Bilder in der Spur
Bilder ausserhalb der Spur werden weggelassen. Kleinerer Fehler = besser.

Aufruf (Mac, im venv):
  python compare_models.py ~/roboracer-ml/data/drive_X alt.onnx neu.onnx
"""
import csv
import os
import sys

import cv2
import numpy as np
import onnxruntime as ort

import ml_preprocess as mp


def main():
    drive, models = sys.argv[1], sys.argv[2:]
    rows = list(csv.DictReader(open(os.path.join(drive, 'drive.csv'))))
    sel = []
    for r in rows:
        if r.get('enabled') != '1' or not r.get('image') or float(r.get('thr') or 0) <= 0:
            continue
        g, s = float(r.get('guard') or 0), float(r['steer'])
        if g != 0 and abs(s - g) < 1e-3:
            continue                                   # ausserhalb der Spur
        sel.append((os.path.join(drive, 'img', r['image']), s, g != 0))
    sel = sel[::2]
    x = np.concatenate([mp.preprocess(cv2.imread(p)) for p, _, _ in sel])
    y = np.array([s for _, s, _ in sel])
    gmask = np.array([g for _, _, g in sel])
    print(f'{os.path.basename(drive)}: {len(sel)} Bilder ({gmask.sum()} Wächter-Stellen)')
    for m in models:
        sess = ort.InferenceSession(m, providers=['CPUExecutionProvider'])
        name = sess.get_inputs()[0].name
        pred = np.array([sess.run(None, {name: x[i:i + 1]})[0][0, 0] for i in range(len(x))])   # Modell hat Batch 1
        e = np.abs(pred - y)
        print(f'  {os.path.basename(os.path.dirname(m)) or m}: Fehler Wächter-Stellen {e[gmask].mean():.3f}, '
              f'normal {e[~gmask].mean():.3f}, gesamt {e.mean():.3f}')


if __name__ == '__main__':
    main()
