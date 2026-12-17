#!/usr/bin/env python3
"""Misst Inferenzzeit und Ausgabe eines exportierten Modells – auf dem Mac oder auf dem Pi.

Braucht nur numpy, OpenCV und onnxruntime (kein torch), läuft also auch auf dem Pi:
  python3 bench_onnx.py runs/<zeit>/model.onnx [bild.jpg ...]
Ohne Bilder wird mit einem Zufallsbild gemessen.
"""
import json
import os
import sys
import time

import cv2
import numpy as np
import onnxruntime as ort

import ml_preprocess as mp


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    meta_path = os.path.splitext(path)[0] + '.json'
    if os.path.exists(meta_path):
        meta = json.load(open(meta_path))
        if meta.get('preprocess_version') != mp.PREPROCESS_VERSION:
            sys.exit(f'Modell wurde mit preprocess_version {meta.get("preprocess_version")} trainiert, '
                     f'ml_preprocess.py hat {mp.PREPROCESS_VERSION} -> passt nicht zusammen.')
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2                    # Pi: 2 Kerne lassen ROS/Kamera Luft
    sess = ort.InferenceSession(path, opts, providers=['CPUExecutionProvider'])
    imgs = [cv2.imread(p) for p in sys.argv[2:]] or [np.random.randint(0, 255, (240, 320, 3), np.uint8)]
    for p, img in zip(sys.argv[2:] or ['Zufallsbild'], imgs):
        off, cur = sess.run(None, {'image': mp.preprocess(img)})[0][0]
        print(f'{os.path.basename(p)}: offset {off:+.3f}  curve {cur:.3f}')
    x = mp.preprocess(imgs[0])
    for _ in range(10):
        sess.run(None, {'image': x})
    n, t0 = 200, time.perf_counter()
    for _ in range(n):
        sess.run(None, {'image': mp.preprocess(imgs[0])})   # inkl. Vorbereitung, wie im Betrieb
    ms = (time.perf_counter() - t0) / n * 1000
    print(f'{ms:.1f} ms pro Bild inkl. Vorbereitung -> max. {1000 / ms:.0f} Bilder/s '
          f'(Kamera liefert 30)')


if __name__ == '__main__':
    main()
