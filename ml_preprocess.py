"""Bildvorbereitung für das Spur-Modell – GEMEINSAM für Training (Mac) und Fahrt (Pi).

Wichtig: Training und Pi müssen exakt dieselbe Vorbereitung benutzen. Darum hängt diese Datei
nur von numpy und OpenCV ab (kein torch) und wird 1:1 auf den Pi kopiert.
Wer hier etwas ändert, muss PREPROCESS_VERSION erhöhen und das Modell neu trainieren.

Ablauf:  Kamerabild (BGR, beliebige Grösse, z. B. 320x240 live oder 160x120 aus der Aufzeichnung)
         -> breiter als 4:3 (16:9-Kamera seit 2026-12-05, 424x240)? mittleren 4:3-Ausschnitt nehmen.
            Gemessen: das 4:3-Bild der StreamCam ist genau die Mitte ihres 16:9-Bildes (Spalten 52-372
            bei 424x240), darum sehen alte Modelle dasselbe wie vorher. Für 4:3-Bilder ändert sich
            nichts, deshalb bleibt PREPROCESS_VERSION 1.
         -> auf 160x120 verkleinern -> oberen Teil abschneiden (wie roi_top im Linienfolger)
         -> RGB, 0..1, ImageNet-Normierung -> Array (1, 3, H, W) float32

Version 2 (seit 2026-12-14, set_version(2), train.py --wide): volles 16:9-Bild statt 4:3-Mitte,
         auf 212x120 verkleinern (so zeichnet der Pi seit dem 16:9-Wechsel auf) -> Eingabe 90 x 212.
         Das Modell sieht die Linie in engen Kurven / der S-Kurve länger. Der Pi wählt die Version
         anhand von preprocess_version im Modell-JSON (ml_detector.py), alte Modelle bleiben bei 1.
"""
import cv2
import numpy as np

PREPROCESS_VERSION = 1
BASE_W, BASE_H = 160, 120          # so speichert der DriveRecorder die Bilder
ROI_TOP = 0.25                     # wie roi_top im line_follower (Stand 2026-12-03)
CROP_Y0 = int(BASE_H * ROI_TOP)    # 30 -> Eingabe 90 x 160
INPUT_H, INPUT_W = BASE_H - CROP_Y0, BASE_W

# ImageNet-Normierung (passt zu vortrainierten torchvision-Netzen)
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


WIDE = False                       # Version 2: volles 16:9


def set_version(v):
    """Vorverarbeitung umschalten: 1 = 4:3-Mitte 160x120 (Standard), 2 = volles 16:9 212x120."""
    global PREPROCESS_VERSION, BASE_W, BASE_H, CROP_Y0, INPUT_H, INPUT_W, WIDE
    if v not in (1, 2):
        raise ValueError(f'unbekannte preprocess_version {v}')
    PREPROCESS_VERSION, WIDE = v, v == 2
    BASE_W, BASE_H = (212, 120) if WIDE else (160, 120)
    CROP_Y0 = int(BASE_H * ROI_TOP)
    INPUT_H, INPUT_W = BASE_H - CROP_Y0, BASE_W


def center_4_3(img):
    """Breitere Bilder (z. B. 16:9) auf den mittleren 4:3-Ausschnitt zuschneiden, sonst unverändert."""
    h, w = img.shape[:2]
    w43 = int(round(h * 4 / 3))
    if w > w43 + 1:
        x0 = (w - w43) // 2
        return img[:, x0:x0 + w43]
    return img


def crop_bgr(bgr):
    """Kamerabild -> verkleinerter Ausschnitt (INPUT_H x INPUT_W x 3, uint8, BGR)."""
    if not WIDE:
        bgr = center_4_3(bgr)
    if bgr.shape[1] != BASE_W or bgr.shape[0] != BASE_H:
        bgr = cv2.resize(bgr, (BASE_W, BASE_H), interpolation=cv2.INTER_AREA)
    return bgr[CROP_Y0:]


def to_tensor_array(crop):
    """Ausschnitt (uint8, BGR) -> normiertes Array (3, H, W) float32 in RGB."""
    rgb = crop[:, :, ::-1].astype(np.float32) / 255.0
    rgb = (rgb - MEAN) / STD
    return np.ascontiguousarray(rgb.transpose(2, 0, 1))


def preprocess(bgr):
    """Komplette Vorbereitung für EIN Bild -> (1, 3, INPUT_H, INPUT_W) float32 (für ONNX Runtime)."""
    return to_tensor_array(crop_bgr(bgr))[None]


def meta():
    """Kenndaten, die mit dem Modell gespeichert werden (Pi prüft sie beim Laden)."""
    return {'preprocess_version': PREPROCESS_VERSION, 'base_size': [BASE_W, BASE_H],
            'roi_top': ROI_TOP, 'input_size': [INPUT_W, INPUT_H],
            'mean': MEAN.tolist(), 'std': STD.tolist(), 'color': 'RGB', 'aspect': '16:9' if WIDE else '4:3'}
