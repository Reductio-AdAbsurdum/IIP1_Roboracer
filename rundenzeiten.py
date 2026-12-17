#!/usr/bin/env python3
"""Übersicht aller Rundenzeiten aus allen Fahrtaufzeichnungen (für die Dokumentation).

Liest logs/drive_*/drive.csv und logs/archiv/drive_*/drive.csv (Spalte lap_time, gesetzt in der Zeile,
in der das Auto über das Start-Ziel-Band fährt) und schreibt:
  logs/rundenzeiten.csv          eine Zeile pro Runde
  logs/rundenzeiten.md           Tabelle pro Fahrt (Anzahl, Bestzeit, Mittel) + Gesamtbestzeiten

Pro Runde wird aus den Zeilen der Runde abgeleitet:
  art    Hand (manual=1 in der Mehrheit der Zeilen) oder autonom
  phase  Rennen (Streckenprofil gibt Gas vor, Spalte track_target), Erkundung (Fahrt mit Profil, aber noch
         vor dem Rennmodus) oder leer (Fahrt ohne Streckenprofil / Profil nicht fertig)
  gueltig nein = kürzer als die Hälfte des Medians der Fahrt (meist Start-Ziel-Band doppelt erkannt);
         zählt nicht für Bestzeit und Mittel
Welches Modell / welche Einstellungen gefahren wurden, steht nicht in drive.csv (nur im überschriebenen follower.log).

Aufruf:  cd ~/auto && python3 rundenzeiten.py            (Ausgabe nach logs/)
         python3 rundenzeiten.py --out /pfad/ordner
"""
import argparse
import csv
import glob
import os
import statistics
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))


def drive_start(name):
    """drive_20261211_150436 -> datetime."""
    try:
        return datetime.strptime(name[len('drive_'):], '%Y%m%d_%H%M%S')
    except ValueError:
        return None


def laps_of(csv_path):
    with open(csv_path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows or 'lap_time' not in rows[0]:
        return []
    has_track = any(r.get('track_target') for r in rows)
    first_race = next((i for i, r in enumerate(rows) if r.get('track_target')), None)
    laps, start_i = [], None
    for i, r in enumerate(rows):
        if not r.get('lap_time'):
            continue
        if start_i is not None:                     # erste Überfahrt startet nur die Zeitmessung
            seg = rows[start_i:i + 1]
            manual = sum(1 for x in seg if x.get('manual') == '1') > len(seg) / 2
            if not has_track:
                phase = ''
            elif first_race is not None and start_i >= first_race:
                phase = 'Rennen'
            else:
                phase = 'Erkundung'
            thr = [float(x['thr']) for x in seg if x.get('thr')]
            laps.append({'lap_time': float(r['lap_time']), 'art': 'Hand' if manual else 'autonom',
                         'phase': phase, 'gas_mittel': statistics.mean(thr) if thr else None})
        start_i = i
    if laps:
        med = statistics.median(l['lap_time'] for l in laps)
        for l in laps:
            l['ok'] = l['lap_time'] >= 0.5 * med
    return laps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--logs', default=os.path.join(HERE, 'logs'))
    ap.add_argument('--out', default=None, help='Zielordner (Standard: --logs)')
    a = ap.parse_args()
    out = a.out or a.logs
    paths = sorted(glob.glob(os.path.join(a.logs, 'drive_*', 'drive.csv')) +
                   glob.glob(os.path.join(a.logs, 'archiv', 'drive_*', 'drive.csv')),
                   key=lambda p: os.path.basename(os.path.dirname(p)))
    all_laps, drives = [], []
    for p in paths:
        name = os.path.basename(os.path.dirname(p))
        laps = laps_of(p)
        if not laps:
            continue
        st = drive_start(name)
        for n, l in enumerate(laps, 1):
            all_laps.append({'datum': st.strftime('%Y-%m-%d') if st else '', 'start': st.strftime('%H:%M') if st else '',
                             'fahrt': name, 'runde': n, 'zeit_s': f"{l['lap_time']:.2f}", 'art': l['art'],
                             'phase': l['phase'],
                             'gas_mittel': f"{l['gas_mittel']:.3f}" if l['gas_mittel'] is not None else '',
                             'gueltig': 'ja' if l['ok'] else 'nein',
                             'archiv': 'ja' if '/archiv/' in p else ''})
        ok = [l for l in laps if l['ok']]
        if not ok:
            continue
        t = [l['lap_time'] for l in ok]
        arten = sorted({l['art'] for l in ok})
        phasen = [ph for ph in ('Erkundung', 'Rennen') if any(l['phase'] == ph for l in ok)]
        race = [l['lap_time'] for l in ok if l['phase'] == 'Rennen']
        drives.append({'name': name, 'st': st, 'n': len(t), 'best': min(t), 'mean': statistics.mean(t),
                       'art': '/'.join(arten), 'phase': '+'.join(phasen) or '–',
                       'race_best': min(race) if race else None, 'bad': len(laps) - len(ok)})

    os.makedirs(out, exist_ok=True)
    csv_out = os.path.join(out, 'rundenzeiten.csv')
    with open(csv_out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['datum', 'start', 'fahrt', 'runde', 'zeit_s', 'art', 'phase',
                                          'gas_mittel', 'gueltig', 'archiv'])
        w.writeheader()
        w.writerows(all_laps)

    md = ['# Rundenzeiten Roboracer', '',
          f'Erstellt {datetime.now():%Y-%m-%d %H:%M} mit `rundenzeiten.py` aus {len(drives)} Fahrten, '
          f'{len(all_laps)} Runden. Jede Runde einzeln: `rundenzeiten.csv`.', '',
          '- **art**: Hand = von Hand gefahren (Handy/Controller), autonom = Linienfolger oder ML-Modell',
          '- **phase**: Erkundung/Rennen = Fahrt mit Streckenprofil (TRACK=…), – = ohne Profil',
          '- **verworfen**: Runden kürzer als die Hälfte des Medians der Fahrt (Band doppelt erkannt), '
          'nicht in Bestzeit/Mittel',
          '- Strecken: bis 2026-12-11 11:24 alte Strecke(n), ab 2026-12-11 13:26 neue Strecke '
          '(Zuordnung von Hand, nicht in den Daten). Zeiten verschiedener Strecken nicht vergleichen.',
          '- Welches Modell bei einer Fahrt aktiv war, ist in den Aufzeichnungen nicht gespeichert '
          '(siehe Arbeitsprotokoll).', '']
    for art in ('autonom', 'Hand'):
        sel = [d for d in all_laps if d['art'] == art and d['gueltig'] == 'ja']
        if sel:
            b = min(sel, key=lambda d: float(d['zeit_s']))
            md.append(f"**Bestzeit {art}:** {b['zeit_s']} s ({b['datum']} {b['start']}, {b['fahrt']}, Runde {b['runde']}"
                      + (f", {b['phase']}" if b['phase'] else '') + ')  ')
    md += ['', '| Datum | Start | Fahrt | Art | Phase | Runden | verworfen | Bestzeit (s) | Mittel (s) | Beste Rennrunde (s) |',
           '|---|---|---|---|---|---:|---:|---:|---:|---:|']
    for d in drives:
        md.append(f"| {d['st']:%Y-%m-%d} | {d['st']:%H:%M} | {d['name']} | {d['art']} | {d['phase']} | {d['n']} | {d['bad'] or ''} | "
                  f"{d['best']:.2f} | {d['mean']:.2f} | {'' if d['race_best'] is None else f'{d['race_best']:.2f}'} |"
                  if d['st'] else
                  f"| | | {d['name']} | {d['art']} | {d['phase']} | {d['n']} | {d['bad'] or ''} | {d['best']:.2f} | {d['mean']:.2f} | |")
    md_out = os.path.join(out, 'rundenzeiten.md')
    with open(md_out, 'w') as f:
        f.write('\n'.join(md) + '\n')
    print(f'{len(drives)} Fahrten, {len(all_laps)} Runden -> {csv_out}, {md_out}')


if __name__ == '__main__':
    main()
