"""Spur-Modell (ONNX) auf dem Pi: Kamerabild -> offset, curve – wie der RowLaneDetector.

Braucht onnxruntime, das nur im venv ~/venv_ml installiert ist (start_auto.sh nimmt dieses
venv automatisch, sobald ML_MODEL gesetzt ist). Ohne onnxruntime wirft der Konstruktor
ImportError; der Linienfolger fährt dann ohne Modell weiter.

Die Bildvorbereitung kommt aus ml_preprocess.py. Die Datei muss mit der im Trainingsordner
übereinstimmen; das Modell-JSON enthält die preprocess_version, die hier geprüft wird.
"""
import json
import os
import time

import ml_preprocess as mp


class MLDetector:
    def __init__(self, model_path, threads=2):
        import onnxruntime as ort                       # nur in ~/venv_ml vorhanden
        if not os.path.exists(model_path):
            raise FileNotFoundError(f'Modell nicht gefunden: {model_path}')
        meta_path = os.path.splitext(model_path)[0] + '.json'
        self.meta = {}
        if os.path.exists(meta_path):
            with open(meta_path) as f:
                self.meta = json.load(f)
            v = self.meta.get('preprocess_version')
            # Version 1 = 4:3-Mitte, 2 = volles 16:9 (seit 2026-12-14); Vorverarbeitung passend umschalten
            try:
                mp.set_version(int(v))
            except (TypeError, ValueError):
                raise ValueError(f'Modell braucht preprocess_version {v}, ml_preprocess.py kann 1 und 2: '
                                 'Dateien passen nicht zusammen.')
            want = self.meta.get('input_size')
            if want and list(want) != [mp.INPUT_W, mp.INPUT_H]:
                raise ValueError(f'Modell erwartet Eingabe {want}, Vorverarbeitung liefert '
                                 f'{[mp.INPUT_W, mp.INPUT_H]}')
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = int(threads)        # 2 Kerne: ROS, Kamera, Lidar brauchen den Rest
        self.sess = ort.InferenceSession(model_path, opts, providers=['CPUExecutionProvider'])
        self.input = self.sess.get_inputs()[0].name
        self.path = model_path

    def describe(self):
        m = self.meta
        mae = m.get('val_mae', {})
        return (f'{os.path.basename(self.path)} ({m.get("arch", "?")}, {m.get("aspect", "4:3")}, trainiert {m.get("created", "?")}, '
                f'Val-MAE offset {mae.get("offset", float("nan")):.3f})')

    def predict(self, bgr):
        """BGR-Kamerabild -> (offset -1..1, curve 0..1, Rechenzeit in ms)."""
        t0 = time.perf_counter()
        off, cur = self.sess.run(None, {self.input: mp.preprocess(bgr)})[0][0]
        return float(off), float(cur), (time.perf_counter() - t0) * 1000.0
