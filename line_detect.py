"""Linienerkennung und Lidar-Hindernisprüfung (reine Rechenfunktionen, ohne ROS)."""
import math

import cv2
import numpy as np


def front_obstacle_distance(ranges, angle_min, angle_inc, front_angle_deg=0.0,
                            flipped=True, min_range=0.10, half_width=0.12,
                            lidar_to_front=0.0, self_mask=()):
    """Kürzester Abstand zu einem Hindernis im Fahrkorridor vor dem Auto (in m).

    Der Korridor ist ein Rechteck vor dem Auto, so breit wie das Auto (2 * half_width).
    Punkte näher als min_range (z. B. Kamera, Halterung) werden ignoriert.
    self_mask: Teile vom Auto selbst ausblenden, flache Liste aus Dreiergruppen
               [von_grad, bis_grad, bis_m, ...] im Roh-Winkel des Treibers.
               Punkte in diesem Sektor, die näher als bis_m sind, werden ignoriert.
    flipped=True: Lidar hängt kopfüber, die Drehrichtung ist gespiegelt.
    lidar_to_front: Abstand Lidar-Mitte bis Fahrzeugfront (m), wird abgezogen.
    Rückgabe: Abstand ab Fahrzeugfront oder inf, wenn der Korridor frei ist.
    """
    r = np.asarray(ranges, dtype=np.float64)
    raw = angle_min + np.arange(r.size) * angle_inc
    ok = np.isfinite(r) & (r >= min_range)
    raw_deg = np.degrees(raw) % 360.0
    for i in range(0, len(self_mask) - 2, 3):
        lo, hi, dist = (float(v) for v in self_mask[i:i + 3])
        lo, hi = lo % 360.0, hi % 360.0
        sector = (raw_deg >= lo) & (raw_deg <= hi) if lo <= hi else \
                 (raw_deg >= lo) | (raw_deg <= hi)
        ok &= ~(sector & (r < dist))
    ang = raw - math.radians(front_angle_deg)
    if flipped:
        ang = -ang
    x = r[ok] * np.cos(ang[ok])      # nach vorne
    y = r[ok] * np.sin(ang[ok])      # nach links
    inside = (x > 0.0) & (np.abs(y) < half_width)
    if not inside.any():
        return float('inf')
    return float(x[inside].min() - lidar_to_front)


def detect_line(gray, roi_top=0.6, line_is_dark=True, threshold=-1,
                min_area=0.01, max_area=0.5):
    """Sucht die Linie im unteren Bildbereich.

    gray:      Graustufenbild (uint8)
    roi_top:   Ab welchem Anteil der Bildhöhe von oben gesucht wird (0.6 = untere 40 %)
    threshold: fester Schwellwert 0..255 oder -1 für automatisch (Otsu)
    min/max_area: gültiger Flächenanteil der Linie im Ausschnitt

    Rückgabe: (offset, mask, roi_y0)
      offset = Abweichung der Linie von der Bildmitte, -1 (links) .. +1 (rechts),
               oder None, wenn keine Linie gefunden wurde.
    """
    h, w = gray.shape[:2]
    y0 = int(h * roi_top)
    roi = cv2.GaussianBlur(gray[y0:, :], (5, 5), 0)

    mode = cv2.THRESH_BINARY_INV if line_is_dark else cv2.THRESH_BINARY
    if threshold < 0:
        _, mask = cv2.threshold(roi, 0, 255, mode + cv2.THRESH_OTSU)
    else:
        _, mask = cv2.threshold(roi, threshold, 255, mode)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    area = cv2.countNonZero(mask) / float(mask.size)
    if area < min_area or area > max_area:
        return None, mask, y0

    m = cv2.moments(mask, binaryImage=True)
    if m['m00'] <= 0:
        return None, mask, y0
    cx = m['m10'] / m['m00']
    offset = (cx - w / 2.0) / (w / 2.0)
    return float(np.clip(offset, -1.0, 1.0)), mask, y0


def drop_thick_blobs(mask, max_width, near_scale=1.0):
    """Entfernt Flecken, die dicker sind als ein Klebeband (z. B. Lichtspiegelungen).

    Dicke = 2 x grösster Abstand eines Pixels zum Rand des Stücks (Distanztransformation),
    also der Durchmesser des grössten Kreises, der hineinpasst. Für ein Band ist das
    seine Breite, egal wie stark es gebogen ist; ein Lichtfleck ist viel dicker.
    near_scale: Perspektive – nahe am Auto (unterer Maskenrand) ist das Band breiter. Erlaubte
    Dicke steigt von max_width (oberer Rand) linear bis max_width * near_scale (unterer Rand),
    gemessen an der Stelle, wo das Stück am dicksten ist. (2026-12-05: nahes Band ~40-50 px
    bei 320 px Bildbreite, wurde mit festen 27 px verworfen -> Auto sah die Linie beim Überfahren nicht.)
    """
    n, labels, _, _ = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return mask
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 3)
    thick = np.zeros(n)
    np.maximum.at(thick, labels.ravel(), dist.ravel())     # max. Abstand je Stück
    allowed = np.full(n, float(max_width))
    if near_scale != 1.0 and mask.shape[0] > 1:
        ys = np.arange(mask.shape[0], dtype=float)[:, None] / (mask.shape[0] - 1)
        frac = np.zeros(n)                                   # Höhe der dicksten Stelle je Stück
        at_max = dist >= thick[labels] - 1e-3
        np.maximum.at(frac, labels[at_max], np.broadcast_to(ys, mask.shape)[at_max])
        allowed = max_width * (1.0 + (near_scale - 1.0) * frac)
    bad = np.flatnonzero(2.0 * thick > allowed)
    bad = bad[bad > 0]
    if bad.size == 0:
        return mask
    out = mask.copy()
    out[np.isin(labels, bad)] = 0
    return out


def color_line_mask(bgr, roi_top=0.45, hue=(103, 135), min_sat=50, min_val=30,
                    max_width_frac=0.085, near_scale=2.5):
    """Binärmaske farbiger Linien (Standard: blaues Klebeband) im unteren Bildbereich.

    Arbeitet im HSV-Farbraum (OpenCV: H 0-179). Gemessen:
      2026-11-26 Holzboden: Band H 106-117, S 85-253; Boden S <= 45
      2026-12-03 Steinboden: Band H 105-114, S 55-166; Spiegelung der türkisen
                 Deckenlampe H 92-101, ~25 px dick  -> Farbton ab 103 + Dickenfilter
    max_width_frac: Stücke, die dicker sind als dieser Anteil der Bildbreite
    (Standard 27 px bei 320 px; Band misst 6-18 px, Lichtfleck 30+), werden verworfen. Rückgabe: (mask, roi_y0).
    """
    h, w = bgr.shape[:2]
    y0 = int(h * roi_top)
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr[y0:], (5, 5), 0), cv2.COLOR_BGR2HSV)
    lo = np.array([hue[0], min_sat, min_val], np.uint8)
    hi = np.array([hue[1], 255, 255], np.uint8)
    mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    if max_width_frac:
        # Breite des 4:3-Bildes als Bezug: bei 16:9 (424 px) bleibt die erlaubte Banddicke gleich viele Pixel
        mask = drop_thick_blobs(mask, max_width_frac * min(w, h * 4 / 3), near_scale)
    return mask, y0


class LaneGuard:
    """Spurhalte-Wächter: verhindert, dass das Auto über eine Linie fährt, und holt es zurück.

    Schaut nur in den untersten Bildstreifen (band = Anteil der Bildhöhe, Standard 15 %), also
    direkt vor die Räder. d = Abstand der nächsten Linie zur Bildmitte / halbe Bildbreite.
    - In der Spur: Kommt eine Linie in die Gefahrenzone (|d| < danger), fährt das Auto auf sie.
      Gegenlenken, umso stärker, je näher an der Mitte: gain * (danger - |d|) / danger.
      Die Seite (links/rechts) wird beim Hereinkommen gemerkt, sonst kippt sie beim Überfahren.
    - Verlässt die Linie die Zone auf der ANDEREN Seite, hat das Auto sie überquert: ausserhalb.
      Dann zur Linie zurücklenken (back_gain) und darüber, bis sie die Zone wieder auf der
      ursprünglichen Seite verlässt: wieder drin. (Vorher wirkte die Linie von aussen wie eine
      Wand, das Auto kam nicht mehr zurück – Fahrt 2026-12-05 11:40.)
    - Ausserhalb und lost_s Sekunden keine Linie: lost = True (Linienfolger hält an). Sieht die
      Kamera danach wieder eine Linie (Auto von Hand zurückgestellt), beginnt alles von vorn.
    Eine Linie quer vor dem Auto (Kurve voraus) erreicht den untersten Streifen erst, wenn das
    Auto schon darauf ist; darum ist der Streifen schmal.
    """

    def __init__(self, danger=0.35, band=0.15, gain=0.8, min_px=15, back_gain=0.6, lost_s=3.0):
        self.danger, self.band, self.gain, self.min_px = danger, band, gain, min_px
        self.back_gain, self.lost_s = back_gain, lost_s
        self.side = 0                     # Seite der Linie beim Hereinkommen in die Zone (-1 links, +1 rechts)
        self.inside = False               # Linie ist gerade in der Gefahrenzone
        self.outside = False              # Auto hat eine Linie überquert und ist ausserhalb der Spur
        self.back_dir = 0                 # ausserhalb: in diese Richtung lenken (dort liegt die Linie)
        self.last_seen = None
        self.lost = False
        self.d = None

    def reset(self):
        self.__init__(self.danger, self.band, self.gain, self.min_px, self.back_gain, self.lost_s)

    def update(self, mask, roi_y0, img_h, now=None):
        """mask: Linienmaske ab roi_y0. Rückgabe: Lenk-Korrektur (-1..1), 0 = alles gut."""
        import time as _time
        now = _time.monotonic() if now is None else now
        w = mask.shape[1]
        part = mask[max(0, int(img_h * (1.0 - self.band)) - roi_y0):]
        cols = np.flatnonzero(np.count_nonzero(part, axis=0) >= 2) if part.size else np.array([])
        if cols.size == 0 or np.count_nonzero(part) < self.min_px:
            self.d, self.inside = None, False
            if self.outside:
                if self.last_seen is not None and now - self.last_seen > self.lost_s:
                    self.lost = True
                return float(self.back_dir * self.back_gain)   # weiter Richtung Linie
            return 0.0
        if self.lost:                                    # war verloren, jetzt wieder Linie: Auto wurde
            self.reset()                                 # zurückgestellt -> neu anfangen, als wäre es drin
        self.last_seen, self.lost = now, False
        cx = (w - 1) / 2.0
        x = cols[np.argmin(np.abs(cols - cx))]           # Linienpixel, das der Mitte am nächsten ist
        # Bezug halbe Breite des 4:3-Bildes (160 px bei Höhe 240): gleiche Gefahrenzone in Pixeln wie
        # vorher, auch wenn das Bild breiter ist (16:9); |d| kann dann über 1 gehen
        d = (x - cx) / (min(w, img_h * 4 / 3) / 2.0)
        self.d = float(d)
        here = 1 if d > 0 else -1
        if abs(d) >= self.danger:                         # Linie ausserhalb der Gefahrenzone
            if self.inside and here != self.side:         # auf der anderen Seite hinaus: überquert
                if not self.outside:
                    self.outside, self.back_dir = True, here
                else:
                    self.outside, self.back_dir = False, 0
            self.side, self.inside = here, False
            if self.outside:
                self.back_dir = here                      # Linie liegt dort -> hinlenken
                return float(self.back_dir * self.back_gain)
            return 0.0
        if not self.inside:                              # gerade hereingekommen: Seite festlegen
            if abs(d) > 0.05 or self.side == 0:
                self.side = here
            self.inside = True
        if self.outside:                                 # auf dem Rückweg: weiter hinüber
            return float(self.back_dir * self.back_gain)
        return float(-self.side * self.gain * (self.danger - abs(d)) / self.danger)


def line_mask(gray, roi_top=0.6, line_is_dark=False, threshold=-1,
              max_line_frac=0.15, min_contrast=20):
    """Binärmaske der Linien im unteren Bildbereich. Rückgabe: (mask, roi_y0).

    Sucht schmale Streifen, die heller (bzw. dunkler) sind als ihre Umgebung links
    und rechts (morphologischer Top-Hat). So stören dunkle Gegenstände oder
    Helligkeitsverläufe im Bild nicht, solange die Linie schmaler ist als
    max_line_frac * Bildbreite.
    threshold: Mindest-Kontrast 0..255 oder -1 = automatisch (Otsu, mind. min_contrast)
    """
    h, w = gray.shape[:2]
    y0 = int(h * roi_top)
    roi = cv2.GaussianBlur(gray[y0:, :], (5, 5), 0)
    k = max(3, int(w * max_line_frac) | 1)
    kernel = np.ones((1, k), np.uint8)
    op = cv2.MORPH_BLACKHAT if line_is_dark else cv2.MORPH_TOPHAT
    contrast = cv2.morphologyEx(roi, op, kernel)
    if threshold < 0:
        t, _ = cv2.threshold(contrast, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        t = max(t, min_contrast)
    else:
        t = threshold
    _, mask = cv2.threshold(contrast, t, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return mask, y0


class LaneDetector:
    """Fahrspur aus zwei Begrenzungslinien (z. B. helle Linien auf Holzboden).

    Sucht die zwei grössten Linienstücke im unteren Bildbereich. Bei zwei Linien
    ist das Ziel die Mitte dazwischen. Bei nur einer Linie wird die Mitte mit der
    zuletzt gemessenen halben Spurbreite geschätzt.
    """

    def __init__(self, lane_half_frac=0.35, min_comp=0.003, max_comp=0.35):
        self.half = None                  # halbe Spurbreite in Pixel (gelernt)
        self.lane_half_frac = lane_half_frac
        self.min_comp = min_comp          # min. Flächenanteil eines Linienstücks
        self.max_comp = max_comp          # grösser = Boden/Fehlschwelle, ignorieren
        self.left = None                  # letzte x-Positionen (Pixel)
        self.right = None

    def detect(self, gray, roi_top=0.6, line_is_dark=False, threshold=-1,
               min_height=0.35, min_elong=2.0, bgr=None, line_color='bright', min_sat=50):
        """Rückgabe: (offset, mask, roi_y0, (x_links, x_rechts)).

        Formfilter gegen Spiegelungen/Lichtflecken: Ein Linienstück zählt nur, wenn es
        über mindestens min_height der Höhe des Suchbereichs reicht und mindestens
        min_elong-mal so lang wie breit ist. Die zurückgegebene Maske enthält nur die
        akzeptierten Stücke (so sieht man im Debug-Bild, was als Linie zählt).
        line_color: 'bright' = helle Linie (Graubild), 'blue' = blaues Band (Farbe, braucht bgr).
        """
        w = gray.shape[1]
        if line_color == 'blue' and bgr is not None:
            raw, y0 = color_line_mask(bgr, roi_top, min_sat=min_sat)
            # Farbe ist eindeutig: kein Formfilter, sonst fliegen Kurven und Querlinien raus
            min_height, min_elong = 0.0, 0.0
        else:
            raw, y0 = line_mask(gray, roi_top, line_is_dark, threshold)
        n, labels, stats, cents = cv2.connectedComponentsWithStats(raw)
        total = float(raw.size)
        roi_h = raw.shape[0]
        mask = np.zeros_like(raw)
        comps = []
        for i in range(1, n):
            area = stats[i, cv2.CC_STAT_AREA]
            if not (self.min_comp * total <= area <= self.max_comp * total):
                continue
            if stats[i, cv2.CC_STAT_HEIGHT] < min_height * roi_h:
                continue                                   # zu kurz: Fleck, keine Linie
            pts = np.column_stack(np.nonzero(labels == i)[::-1]).astype(np.float32)
            (_, _), (rw, rh), _ = cv2.minAreaRect(pts)
            if max(rw, rh) < min_elong * max(1.0, min(rw, rh)):
                continue                                   # zu rund: Spiegelung
            comps.append((area, float(cents[i][0])))
            mask[labels == i] = 255
        comps.sort(reverse=True)
        half = self.half if self.half else self.lane_half_frac * w

        left = right = None
        if len(comps) >= 2:
            (a1, x1), (a2, x2) = comps[0], comps[1]
            if abs(x1 - x2) < 0.8 * half:          # zu nah: zwei Stücke derselben Linie
                comps = [(a1 + a2, (a1 * x1 + a2 * x2) / (a1 + a2))]
            else:
                left, right = min(x1, x2), max(x1, x2)
        if len(comps) == 1:
            x = comps[0][1]
            if self.left is not None and self.right is not None:
                is_left = abs(x - self.left) < abs(x - self.right)
            elif self.left is not None:
                is_left = abs(x - self.left) < half
            elif self.right is not None:
                is_left = abs(x - self.right) >= half
            else:
                is_left = x < w / 2.0
            left, right = (x, None) if is_left else (None, x)

        if left is not None and right is not None:
            self.half = 0.8 * half + 0.2 * (right - left) / 2.0 if self.half else (right - left) / 2.0
            center = (left + right) / 2.0
        elif left is not None:
            center = left + half
        elif right is not None:
            center = right - half
        else:
            return None, mask, y0, (None, None)

        self.left, self.right = left, right
        offset = (center - w / 2.0) / (w / 2.0)
        return float(np.clip(offset, -1.0, 1.0)), mask, y0, (left, right)


class RowLaneDetector:
    """Zeilenweise Spurverfolgung, robust in scharfen Kurven.

    Geht im Suchbereich von unten nach oben und sucht in jeder Zeile die nächste
    Linie links und rechts der bisherigen Spurmitte (Innenkanten der Linien).
    Fehlt eine Seite (Linie aus dem Bild), wird die gemerkte Spurbreite dieser
    Zeile benutzt. Läuft eine Linie quer durch die Spurmitte (Aussenseite einer
    Kurve), endet die Suche dort. Ziel = Mittelwert der gefundenen Spurmitten.
    """

    def __init__(self, step=4, width_bottom=0.95, width_top=0.45, learn=0.2, lookahead_weight=3.0):
        self.step = step
        self.lookahead_weight = lookahead_weight   # Gewicht der obersten (fernsten) Zeile ggü. der untersten
        self.width_bottom = width_bottom   # Annahme Spurbreite (Anteil Bildbreite) unten ...
        self.width_top = width_top         # ... und oben, solange nichts gelernt ist
        self.learn = learn
        self.widths = None                 # gelernte Spurbreite je Zeile (Pixel)
        self.start_x = None                # Spurmitte der untersten Zeile (letztes Bild)
        self.path = []                     # [(x, y)] für das Debug-Bild
        self.curve = 0.0                   # Krümmung voraus 0..1 (für die Kurvenbremse)

    def detect(self, gray, roi_top=0.25, line_is_dark=False, threshold=-1,
               min_height=0.0, min_elong=0.0, bgr=None, line_color='blue', min_sat=50):
        """Rückgabe: (offset, mask, roi_y0, (x_links_unten, x_rechts_unten)).
        min_sat: Mindestsättigung fürs blaue Band (tiefer = blasses Band in der Ferne zählt noch)."""
        h, w = gray.shape[:2]
        if line_color == 'blue' and bgr is not None:
            mask, y0 = color_line_mask(bgr, roi_top, min_sat=min_sat)
        else:
            mask, y0 = line_mask(gray, roi_top, line_is_dark, threshold)
        rh = mask.shape[0]
        if self.widths is None or self.widths.size != rh:
            frac = np.linspace(self.width_top, self.width_bottom, rh)
            self.widths = frac * w
        cx = self.start_x if self.start_x is not None else w / 2.0
        mids, self.path = [], []
        first_sides = (None, None)
        blocked = False
        self.curve = 0.0
        for y in range(rh - 1, -1, -self.step):
            xs = np.flatnonzero(mask[y])
            if xs.size == 0:
                continue
            if np.any(np.abs(xs - cx) <= 2):
                blocked = True
                break                                   # Linie quer vor uns: Spur endet hier
            lc, rc = xs[xs < cx], xs[xs > cx]
            L = float(lc.max()) if lc.size else None    # Innenkante links
            R = float(rc.min()) if rc.size else None    # Innenkante rechts
            wid = self.widths[y]
            if L is not None and R is not None:
                if R - L > 0.3 * wid:
                    self.widths[y] = (1 - self.learn) * wid + self.learn * (R - L)
                    mid = (L + R) / 2.0
                elif cx - L < R - cx:                   # zu schmal: nur die nähere Linie zählt
                    R = None; mid = L + wid / 2.0
                else:
                    L = None; mid = R - wid / 2.0
            elif L is not None:
                mid = L + wid / 2.0
            else:
                mid = R - wid / 2.0
            if first_sides == (None, None):
                first_sides = (L, R)
            mids.append(mid)
            self.path.append((mid, y0 + y))
            cx = float(np.clip(mid, 3, w - 4))          # Suche folgt der Spur nach oben
        if not mids:
            self.start_x = None
            return None, mask, y0, (None, None)
        self.start_x = float(np.clip(mids[0], 3, w - 4))
        # Weiter vorne zählt mehr (bis lookahead_weight-fach): früher in Ecken einlenken
        wts = 1.0 + (self.lookahead_weight - 1.0) * np.linspace(0.0, 1.0, len(mids))
        target = float(np.average(mids, weights=wts))
        offset = (target - w / 2.0) / (w / 2.0)
        # Krümmung voraus (0 = gerade, 1 = scharf): wie weit die Spurmitte oben
        # gegenüber unten seitlich wandert; Linie quer vor uns zählt als scharfe Kurve.
        k = max(1, len(mids) // 3)
        bend = abs(np.mean(mids[-k:]) - np.mean(mids[:k])) / (w / 2.0)
        self.curve = float(min(1.0, max(bend * 2.0, 0.8 if blocked else 0.0)))
        return float(np.clip(offset, -1.0, 1.0)), mask, y0, first_sides
