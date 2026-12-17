#!/usr/bin/env python3
"""Wertet eine Fahrtaufzeichnung (drive.csv vom Linienfolger) aus.

Aufruf:  python3 analyze_drive.py logs/drive_20261203_153000        (Ordner oder drive.csv)
         python3 analyze_drive.py --latest                           (neueste Fahrt in ./logs)

Ausgabe: Kennzahlen (Spurhaltung auf Geraden/in Kurven, Schlingern, verlorene Linie,
Rausrutschen am Kurvenende, Hindernis-Stopps), Rundenzeiten (wenn das Auto über das
Querband an der Start-Ziel-Linie gefahren ist, siehe lap_timer.py) und konkrete
Einstellungsvorschläge.
Braucht nur die Python-Standardbibliothek.
"""
import csv
import glob
import os
import statistics as st
import sys

STRAIGHT, CURVE = 0.3, 0.5          # Krümmung voraus: < 0.3 gerade, >= 0.5 Kurve


def load(path):
    if os.path.isdir(path):
        path = os.path.join(path, 'drive.csv')
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            num = lambda k: None if r.get(k, '') == '' else float(r[k])
            rows.append({'t': num('t'), 'en': r['enabled'] == '1', 'off': num('offset'),
                         'steer': num('steer') or 0.0, 'thr': num('thr') or 0.0,
                         'speed': num('speed_set') or 0.0, 'curve': num('curve') or 0.0,
                         'front': num('front_m'), 'kp': num('kp'), 'smooth': num('smooth'),
                         'lap_time': num('lap_time'),   # fehlt in älteren Aufzeichnungen -> None
                         'ml_off': num('ml_offset'), 'ml_curve': num('ml_curve'), 'ml_ms': num('ml_ms'),
                         'temp': num('cpu_temp'), 'mhz': num('cpu_mhz'),
                         'throttled': int(r['throttled'], 16) if r.get('throttled') else None})
    return path, rows


def pct(vals, p):
    if not vals:
        return float('nan')
    s = sorted(vals)
    return s[min(len(s) - 1, int(round(p / 100.0 * (len(s) - 1))))]


def runs(flags):
    """Längen zusammenhängender True-Folgen."""
    out, n = [], 0
    for f in flags:
        if f:
            n += 1
        elif n:
            out.append(n); n = 0
    if n:
        out.append(n)
    return out


def analyze(rows):
    drive = [r for r in rows if r['en']]
    if len(drive) < 10:
        return None, ['Zu wenige Daten mit freigegebener Fahrt (Enter gedrückt?).']
    dur = drive[-1]['t'] - drive[0]['t']
    fps = (len(drive) - 1) / dur if dur > 0 else 0
    seen = [r for r in drive if r['off'] is not None]
    lost_flags = [r['off'] is None for r in drive]
    lost_runs = runs(lost_flags)
    straight = [r for r in seen if r['curve'] < STRAIGHT]
    curve = [r for r in seen if r['curve'] >= CURVE]
    absoff = lambda rs: [abs(r['off']) for r in rs]

    # Schlingern auf Geraden: Vorzeichenwechsel der Lenkung pro Sekunde (Totzone 0.05)
    sign, flips = 0, 0
    for r in straight:
        s = 1 if r['steer'] > 0.05 else (-1 if r['steer'] < -0.05 else 0)
        if s and sign and s != sign:
            flips += 1
        if s:
            sign = s
    straight_time = len(straight) / fps if fps else 0
    osc = flips / straight_time if straight_time > 1 else 0.0

    # Rausrutschen am Kurvenende: max |Abweichung| in 1 s nach Kurvenende
    exits, in_curve = [], False
    for i, r in enumerate(drive):
        c = r['curve'] >= CURVE
        if in_curve and r['curve'] < STRAIGHT:
            win = [abs(x['off']) for x in drive[i:i + int(fps or 20)] if x['off'] is not None]
            if win:
                exits.append(max(win))
        in_curve = c if c or r['curve'] < STRAIGHT else in_curve

    m = {
        'Dauer (s)': dur, 'Bilder/s': fps,
        'Linie verloren (%)': 100.0 * sum(lost_flags) / len(drive),
        'Linie verloren: Anzahl / längste (s)': (len(lost_runs), (max(lost_runs) / fps) if lost_runs and fps else 0),
        'Gerade: |Abweichung| Mittel / 95%': (st.mean(absoff(straight)) if straight else float('nan'), pct(absoff(straight), 95)),
        'Kurve:  |Abweichung| Mittel / 95%': (st.mean(absoff(curve)) if curve else float('nan'), pct(absoff(curve), 95)),
        'Anteil Kurve (%)': 100.0 * len(curve) / max(1, len(seen)),
        'Schlingern Gerade (Wechsel/s)': osc,
        'Voll eingeschlagen in Kurven (%)': 100.0 * sum(abs(r['steer']) >= 0.98 for r in curve) / max(1, len(curve)),
        'Kurvenausgang: max |Abweichung| (Mittel über Kurven)': st.mean(exits) if exits else float('nan'),
        'Anzahl Kurven': len(exits),
        'Gas Gerade / Kurve (Mittel)': (st.mean([r['thr'] for r in straight]) if straight else 0,
                                        st.mean([r['thr'] for r in curve]) if curve else 0),
        'Hindernis-Stopps (Bilder mit < 0.30 m)': sum(1 for r in drive if r['front'] is not None and r['front'] < 0.30),
        'kp / smooth (zuletzt)': (drive[-1]['kp'], drive[-1]['smooth']),
    }
    laps = [r['lap_time'] for r in rows if r['lap_time'] is not None]
    if laps:
        m['Runden: Anzahl'] = len(laps)
        m['Runden: Bestzeit / Mittel / Streuung (s)'] = (
            min(laps), st.mean(laps), st.pstdev(laps) if len(laps) > 1 else 0.0)
        m['Rundenzeiten (s)'] = ' '.join(f'{t:.2f}' for t in laps)
    else:
        m['Runden'] = 'keine (kein Querband überfahren oder ältere Aufzeichnung)'
    ml = [r for r in drive if r['ml_off'] is not None]
    if ml:                                           # ML-Modell lief mit (Schatten- oder Fahrbetrieb)
        both = [r for r in ml if r['off'] is not None]
        diff = [abs(r['ml_off'] - r['off']) for r in both]
        ms = [r['ml_ms'] for r in ml if r['ml_ms'] is not None]
        m['ML: Bilder mit Modell / Rechenzeit Mittel / max (ms)'] = (len(ml), st.mean(ms), max(ms))
        if diff:
            m['ML vs. Detektor: |offset-Differenz| Mittel / 95%'] = (st.mean(diff), pct(diff, 95))
            same = sum((r['ml_off'] >= 0) == (r['off'] >= 0) or abs(r['ml_off'] - r['off']) < 0.1 for r in both)
            m['ML vs. Detektor: gleiche Richtung (%)'] = 100.0 * same / len(both)
        m['ML liefert Wert, Detektor nicht (Bilder)'] = len(ml) - len(both)
    temps = [r['temp'] for r in rows if r['temp'] is not None]   # ganze Aufzeichnung, auch Stillstand
    if temps:
        mhz = [r['mhz'] for r in rows if r['mhz'] is not None]
        m['CPU-Temperatur Start / max / Ende (°C)'] = (temps[0], max(temps), temps[-1])
        m['CPU-Takt min / max (MHz)'] = (min(mhz), max(mhz))
        flags = 0
        for r in rows:
            flags |= r['throttled'] or 0
        warn = []                                    # Bits wie vcgencmd get_throttled: jetzt | seit Start
        if flags & 0x40004:
            warn.append('GEDROSSELT')
        if flags & 0x80008:
            warn.append('Temperaturgrenze erreicht')
        if flags & 0x10001:
            warn.append('UNTERSPANNUNG')
        m['CPU: Drosselung'] = ', '.join(warn) + f' (0x{flags:x})' if warn else 'nein'
        if max(temps) >= 75:
            m['CPU: Hinweis'] = 'heiss (>= 75 °C): Kühlung prüfen, ab ~80 °C drosselt der Pi 5'

    tips = []
    kp = drive[-1]['kp'] or 0
    if m['Linie verloren (%)'] > 5:
        tips.append(f"Linie oft verloren ({m['Linie verloren (%)']:.0f} %): langsamer fahren oder Erkennung prüfen "
                    "(Foxglove-Bild an der Stelle).")
    drift = (m['Kurvenausgang: max |Abweichung| (Mittel über Kurven)'] > 0.45 or
             m['Kurve:  |Abweichung| Mittel / 95%'][1] > 0.5)
    saturated = m['Voll eingeschlagen in Kurven (%)'] > 25
    if drift and saturated:
        tips.append("Kurven: rutscht raus, obwohl oft voll eingeschlagen -> zu schnell: min_drive_speed -0.01 "
                    "oder curve_slowdown erhöhen.")
    elif drift and osc > 1.5:
        tips.append(f"Rutscht in Kurven raus UND schlingert auf Geraden -> kp erhöhen ({kp:.1f} -> {kp + 0.2:.1f}) "
                    "und gleichzeitig kd erhöhen (+0.1, dämpft das Schlingern, ohne die Kurven zu schwächen).")
    elif drift:
        tips.append(f"Kurven: rutscht raus und lenkt nicht voll -> kp erhöhen ({kp:.1f} -> {kp + 0.2:.1f}).")
    elif osc > 1.5:
        tips.append(f"Schlingert auf Geraden ({osc:.1f} Wechsel/s) -> kd erhöhen (+0.1) oder kp senken "
                    f"({kp:.1f} -> {max(0.5, kp - 0.2):.1f}).")
    good = (m['Linie verloren (%)'] < 1 and osc < 0.8 and
            (m['Kurve:  |Abweichung| Mittel / 95%'][1] < 0.3 or not curve))
    if good:
        tips.append("Fährt sauber -> Tempo kann hoch: speed +0.01 (und min_drive_speed +0.005).")
    if not tips:
        tips.append("Keine eindeutige Empfehlung - Werte im Normalbereich.")
    return m, tips


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('-')]
    if '--latest' in sys.argv or not args:
        cands = sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', 'drive_*')))
        cands = [c for c in cands if os.path.exists(os.path.join(c, 'drive.csv'))]
        if not cands:
            sys.exit('Keine Aufzeichnung gefunden (logs/drive_*/drive.csv).')
        args = [cands[-1]]
    path, rows = load(args[0])
    m, tips = analyze(rows)
    print(f'Fahrt: {path}  ({len(rows)} Zeilen)')
    if m:
        for k, v in m.items():
            if isinstance(v, tuple):
                v = ' / '.join(f'{x:.2f}' if isinstance(x, float) else str(x) for x in v)
            elif isinstance(v, float):
                v = f'{v:.2f}'
            # Strings (Rundenzeiten, Hinweise) unverändert ausgeben
            print(f'  {k:52s} {v}')
    print('Vorschläge:')
    for t in tips:
        print(f'  - {t}')


if __name__ == '__main__':
    main()
