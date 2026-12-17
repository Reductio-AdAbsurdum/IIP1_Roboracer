#!/usr/bin/env python3
"""Rundenzeit über ein farbiges Querband an der Start-Ziel-Linie (reine Rechenfunktionen, ohne ROS).

Idee: Ein Streifen Klebeband in einer Farbe, die sonst nicht vorkommt (Standard: grün;
rot ist auf Holz/rötlichem Steinboden riskant, siehe marker_width),
liegt quer über die ganze Spur. Fährt das Auto darüber, füllt das Band im unteren
Bildbereich einen grossen Teil der Bildbreite. Jede neue Überfahrt = Runde fertig.

Kalibrieren (auf dem Pi, mit einem Bild vom Band, z. B. aus logs/drive_*/img/):
    python3 lap_timer.py logs/drive_.../img/000123.jpg [green|red|yellow]
zeigt, wie breit das Band erkannt wird und welche Farbtöne im unteren Bild vorkommen.
"""
import sys

import cv2
import numpy as np

# OpenCV-HSV: Farbton H 0..179. Rot liegt an beiden Enden der Skala.
LAP_HUES = {
    'red': [0, 8, 170, 179],
    'green': [45, 85],
    'yellow': [20, 35],
}


def marker_mask(bgr, hue_ranges, band_top=0.55, min_sat=110, min_val=60):
    """Binärmaske des Querbands im unteren Bildstreifen (ab band_top * Bildhöhe).

    hue_ranges: flache Liste [von, bis, von, bis, ...] im OpenCV-Farbton (0..179).
    Hohe Mindestsättigung, weil der Steinboden mit Licht leicht rötlich/orange wirkt.
    """
    h = bgr.shape[0]
    y0 = int(h * band_top)
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr[y0:], (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for i in range(0, len(hue_ranges) - 1, 2):
        lo = np.array([int(hue_ranges[i]), int(min_sat), int(min_val)], np.uint8)
        hi = np.array([int(hue_ranges[i + 1]), 255, 255], np.uint8)
        mask |= cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return mask, y0


def marker_width(mask, min_rows=3, max_fill=0.45):
    """Anteil der Bildspalten (0..1), in denen das Band vorkommt (mind. min_rows Pixel).

    Ein Querband ergibt grosse Werte (0.5-1.0), Flecken oder Spiegelungen kleine.
    Füllt die Farbe mehr als max_fill des ganzen Suchstreifens, ist es kein Band,
    sondern z. B. eine Wand/ein Möbel direkt vor der Kamera -> 0.
    (Gemessen 2026-12-03: Holz vor der Kamera färbt das ganze Bild rotbraun.)
    """
    if mask.size == 0:
        return 0.0
    if np.count_nonzero(mask) > max_fill * mask.size:
        return 0.0
    cols = np.count_nonzero(mask, axis=0) >= min_rows
    return float(cols.mean())


class LapTimer:
    """Zählt Runden aus dem Signal «Band gesehen» (Breite je Kamerabild).

    - Überfahrt = Breite steigt über on_width, nachdem sie mindestens clear_frames
      Bilder lang unter off_width lag (Hysterese, kein Flackern).
    - Erste Überfahrt nach der Freigabe startet die Zeitmessung, jede weitere
      beendet eine Runde. Überfahrten schneller als min_lap_s werden ignoriert.
    - Wird die Fahrt gesperrt (enabled = False), beginnt die Messung neu:
      Eine Runde mit Halt dazwischen zählt nicht.
    """

    def __init__(self, on_width=0.5, off_width=0.2, clear_frames=5, min_lap_s=3.0):
        self.on_width = on_width
        self.off_width = off_width
        self.clear_frames = clear_frames
        self.min_lap_s = min_lap_s
        self.reset()

    def reset(self):
        self.armed = True          # bereit für die nächste Überfahrt
        self.clear = self.clear_frames
        self.start = None          # Zeit der letzten gezählten Überfahrt
        self.lap = 0               # Anzahl fertiger Runden
        self.laps = []             # Rundenzeiten (s)
        self.best = None

    def update(self, now, width, enabled=True):
        """Rückgabe: None, ('start', 0.0) oder ('lap', rundenzeit)."""
        if not enabled:
            if self.start is not None or self.lap:
                self.reset()
            return None
        if width < self.off_width:
            self.clear += 1
            if self.clear >= self.clear_frames:
                self.armed = True
            return None
        self.clear = 0
        if not (self.armed and width >= self.on_width):
            return None
        if self.start is not None and now - self.start < self.min_lap_s:
            return None            # zu schnell: dieselbe Überfahrt oder Fehlauslösung
        self.armed = False
        if self.start is None:
            self.start = now
            return ('start', 0.0)
        t = now - self.start
        self.start = now
        self.lap += 1
        self.laps.append(t)
        self.best = t if self.best is None else min(self.best, t)
        return ('lap', t)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    color = sys.argv[2] if len(sys.argv) > 2 else 'green'
    img = cv2.imread(sys.argv[1])
    if img is None:
        sys.exit(f'Bild nicht lesbar: {sys.argv[1]}')
    mask, y0 = marker_mask(img, LAP_HUES[color])
    print(f'Bild {img.shape[1]}x{img.shape[0]}, Suchstreifen ab Zeile {y0}')
    print(f'Erkannte Bandbreite ({color}): {marker_width(mask):.2f}  (Runde zählt ab 0.50)')
    hsv = cv2.cvtColor(img[y0:], cv2.COLOR_BGR2HSV)
    sat = hsv[..., 1] >= 110
    if sat.any():
        hist = np.bincount(hsv[..., 0][sat], minlength=180)
        top = np.argsort(hist)[::-1][:5]
        print('Häufigste gesättigte Farbtöne H (Anzahl Pixel):',
              ', '.join(f'{h}({hist[h]})' for h in top if hist[h]))
    else:
        print('Keine stark gesättigten Farben im Suchstreifen.')


if __name__ == '__main__':
    main()
