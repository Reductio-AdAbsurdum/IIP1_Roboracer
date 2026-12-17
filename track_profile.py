#!/usr/bin/env python3
"""Streckenprofil: Strecke erkunden, Position ab Start-Ziel-Linie schätzen, Tempo pro Stelle lernen.

Ohne Rad-Encoder/IMU gibt es keine echte Karte. Stattdessen merkt sich das Auto die Strecke als
Lenkverlauf über die Rundenlänge (100 Abschnitte = «bins», 0 = Start-Ziel-Linie, 1 = eine Runde).

Ablauf (Parameter track_mode im Linienfolger):
  explore  langsam fahren (SPEED), jede Runde zwischen zwei Überfahrten der Start-Ziel-Linie
           aufzeichnen. Nach explore_laps Runden (Standard 5): Runden, die vom Median-Verlauf
           abweichen (Korrelation < match_corr oder Rundenweg ausserhalb 0.7-1.4), werden verworfen,
           die übrigen gemittelt. Mindestens 3 gute Runden (bzw. alle, wenn explore_laps < 3), sonst
           wird weiter erkundet (mit den letzten explore_laps Runden). Dann race (ausser Handfahrt).
  race     Position = zurückgelegter Weg seit der Linie (Weg ~ Gas über thr0 mal Zeit), laufend
           korrigiert, indem die letzten Sekunden Lenkung mit dem Profil verglichen werden.
           Gas kommt aus dem gelernten Tempo der Stelle, mit Vorausschau (vor Kurven bremsen).
           Nach jeder Runde: Stellen mit Problemen und die 8 % davor langsamer, alle anderen
           schneller. Problem = Linie verloren, Hindernis, oder Lenkung an dieser Stelle deutlich
           öfter am Anschlag als bei der langsamen Erkundung (= Auto schiebt über die Vorderräder)
           UND dort schneller gefahren als bei der Erkundung (sonst lag es nicht am Tempo).
           Lenkung am Anschlag allein ist kein Problem: enge Kurven brauchen das auch langsam.
Das Profil wird nach jeder Runde als JSON gespeichert (tracks/) und lässt sich wieder laden.

Reine Rechenfunktionen ohne ROS: offline an Aufzeichnungen testbar (test_track_profile.py).
"""
import json
import os
import time

import numpy as np

NB = 100                       # Abschnitte pro Runde


def _smooth_circ(x, k):
    """Gleitender Mittelwert über k Abschnitte, ringförmig (Runde schliesst sich)."""
    if k <= 1:
        return x.copy()
    pad = np.concatenate([x[-k:], x, x[:k]])
    return np.convolve(pad, np.ones(k) / k, 'same')[k:-k]


def lap_to_bins(dist, steer):
    """Weg (0..1, aufsteigend) und Lenkung einer Runde -> mittlere Lenkung je Abschnitt (NB Werte)."""
    idx = np.minimum((dist * NB).astype(int), NB - 1)
    s = np.zeros(NB)
    n = np.zeros(NB)
    np.add.at(s, idx, steer)
    np.add.at(n, idx, 1)
    out = np.where(n > 0, s / np.maximum(n, 1), np.nan)
    if np.isnan(out).any():                          # leere Abschnitte interpolieren
        good = ~np.isnan(out)
        out = np.interp(np.arange(NB), np.flatnonzero(good), out[good])
    return out


class TrackProfile:
    def __init__(self, thr0=0.115, explore_speed=0.13, v_min=0.13, v_max=0.30,
                 match_corr=0.6, min_lap_s=8.0, max_lap_s=120.0, explore_laps=5):
        self.thr0 = thr0                  # Gas, unter dem das Auto steht (Weg ~ Gas - thr0)
        self.explore_speed = explore_speed
        self.v_min, self.v_max = v_min, v_max
        self.match_corr = match_corr      # so ähnlich muss eine Erkundungsrunde dem Median sein (Korrelation)
        self.explore_laps = max(2, int(explore_laps))
        self.min_lap_s, self.max_lap_s = min_lap_s, max_lap_s
        self.look = 0.04                  # Vorausschau fürs Bremsen (Anteil der Runde)
        self.sat_margin = 0.25            # so viel öfter am Anschlag als bei der Erkundung = Problem
        self.sat_base = None              # Anteil Lenkung am Anschlag je Abschnitt bei der Erkundung
        self.thr_base = None              # gefahrenes Gas je Abschnitt bei der Erkundung
        self.faster = 0.003               # so viel mehr Gas als bei der Erkundung zählt als «schneller»
        self.profile = None               # Lenkung je Abschnitt (geglättet)
        self.lap_dist = None              # Weg einer Runde in Einheiten (Gas - thr0) * s
        self.speed = None                 # gelerntes Gas je Abschnitt
        self.laps = []                    # Erkundungsrunden (Lenkung je Abschnitt)
        self.lap_times = []
        self.reset_lap(None)

    # ------------------------------------------------------------------ Runde / Linie
    def reset_lap(self, now):
        self.t_line = now
        self.buf = []                     # (t, weg, lenkung, gas) der laufenden Runde
        self.d = 0.0
        self.pos = 0.0                    # geschätzte Position 0..1 (race)
        self.n_bin = np.zeros(NB)         # Bilder je Abschnitt (race)
        self.sat_bin = np.zeros(NB)       # davon Lenkung am Anschlag
        self.thr_bin = np.zeros(NB)       # Summe Gas
        self.bad_bin = np.zeros(NB)       # davon Linie weg oder Hindernis
        self.trouble = np.zeros(NB, bool) # Problemstellen der letzten Runde
        self.lost_loc = 0.0               # Zeit mit schlechter Übereinstimmung (s)
        self.last_t = now
        self.last_fix = now
        self.fit = None                   # letzte Übereinstimmung (Korrelation) der Ortung

    @property
    def ready(self):
        return self.profile is not None

    def on_line(self, now):
        """Überfahrt der Start-Ziel-Linie. Rückgabe: Text fürs Log (oder None)."""
        msg = None
        if self.t_line is not None and len(self.buf) > 20:
            dur = now - self.t_line
            if self.min_lap_s <= dur <= self.max_lap_s:
                msg = self._finish_lap(dur)
        self.reset_lap(now)
        return msg

    def _finish_lap(self, dur):
        b = np.array(self.buf)
        total = b[-1, 1]
        if total <= 0:
            return None
        bins = lap_to_bins(b[:, 1] / total, b[:, 2])
        sat = lap_to_bins(b[:, 1] / total, (np.abs(b[:, 2]) > 0.95).astype(float))
        gas = lap_to_bins(b[:, 1] / total, b[:, 3])
        if not self.ready:
            self.laps.append((_smooth_circ(bins, 3), total, sat, gas))
            n = len(self.laps)
            of = f'/{self.explore_laps}' if n <= self.explore_laps else ' (Zusatzrunde)'
            msg = f'Erkundung: Runde {n}{of} aufgezeichnet ({dur:.1f} s)'
            if n >= self.explore_laps:
                msg += ' -> ' + self._combine()
            return msg
        # race: Runde auswerten und Tempo lernen (nur wenn die Ortung die ganze Runde hielt)
        self.lap_times.append(dur)
        # Weg pro Runde IMMER nachführen: die Linie ist die Wahrheit, auch wenn die Ortung unsicher war.
        # Gas-Weg-Verhältnis ist nicht linear (schneller fahren -> Weg überschätzt); 2026-12-14 lag die
        # Schätzung 10-20 % daneben und wurde nie korrigiert, weil «Ortung unsicher» das Nachführen übersprang.
        ratio = total / self.lap_dist
        weg = ''
        if 0.6 < ratio < 1.6:
            a = 0.5 if abs(ratio - 1.0) > 0.08 else 0.2       # grosse Abweichung schnell übernehmen
            self.lap_dist = (1 - a) * self.lap_dist + a * total
            weg = f', Weg/Runde {ratio * 100:.0f} %'
        if self.lost_loc > 2.0:
            return f'Runde {dur:.2f} s: Ortung unsicher ({self.lost_loc:.1f} s), Tempo bleibt{weg}'
        self.learn()
        bad = int(self.trouble.sum())
        return (f'Runde {dur:.2f} s (Bestzeit {min(self.lap_times):.2f} s), Problemstellen {bad}, '
                f'Gas {self.speed.min():.2f}-{self.speed.max():.2f}, Vorausschau {self.look:.2f}{weg}')

    def _combine(self):
        """Letzte explore_laps Runden vergleichen, Ausreisser verwerfen, Rest mitteln."""
        laps = self.laps[-self.explore_laps:]
        P = np.array([l[0] for l in laps])
        D = np.array([l[1] for l in laps])
        med, dmed = np.median(P, axis=0), np.median(D)
        corr = np.array([np.corrcoef(p, med)[0, 1] for p in P])
        good = (corr >= self.match_corr) & (D / dmed > 0.7) & (D / dmed < 1.4)
        first = len(self.laps) - len(laps) + 1
        info = ', '.join(f'R{first + i} {c:.2f}{"" if g else " (verworfen)"}'
                         for i, (c, g) in enumerate(zip(corr, good)))
        need = min(3, self.explore_laps)
        if good.sum() < need:
            return f'nur {good.sum()} gute Runden ({info}), erkunde weiter'
        idx = np.flatnonzero(good)
        self.build(P[idx].mean(axis=0), float(D[idx].mean()),
                   np.mean([laps[i][2] for i in idx], axis=0), np.mean([laps[i][3] for i in idx], axis=0))
        return f'Profil fertig aus {len(idx)} Runden (Ähnlichkeit zum Median: {info})'

    def build(self, profile, lap_dist, sat_base=None, thr_base=None):
        """Profil übernehmen und Starttempo je Abschnitt aus der Kurvigkeit ableiten."""
        self.profile = _smooth_circ(profile, 3)
        self.lap_dist = float(lap_dist)
        self.sat_base = self._sat_base_default() if sat_base is None else _smooth_circ(sat_base, 3)
        self.thr_base = np.full(NB, self.explore_speed) if thr_base is None else np.array(thr_base, float)
        k = np.clip(np.abs(self.profile) / 0.8, 0, 1)            # 0 = gerade, 1 = scharfe Kurve
        straight = min(self.v_max, self.explore_speed * 1.25)
        self.speed = straight - (straight - self.explore_speed) * k

    # ------------------------------------------------------------------ pro Kamerabild
    def update(self, now, steer, thr, lost=False, saturated=False, obstacle=False):
        """Ein Kamerabild. Rückgabe: Ziel-Gas (race) oder None (kein Eingriff)."""
        if self.t_line is None:
            return None                       # noch keine Linie gesehen: Position unbekannt
        dt = 0.0 if self.last_t is None else min(0.2, now - self.last_t)
        self.last_t = now
        self.d += max(0.0, thr - self.thr0) * dt
        self.buf.append((now, self.d, steer, thr))
        if not self.ready:
            return None
        self.pos = min(1.2, self.pos + max(0.0, thr - self.thr0) * dt / self.lap_dist)
        if now - self.last_fix > 0.5:
            self.last_fix = now
            self._correct()
        b = min(NB - 1, int(self.pos * NB))
        self.n_bin[b] += 1
        self.sat_bin[b] += bool(saturated)
        self.thr_bin[b] += thr
        self.bad_bin[b] += bool(lost or obstacle)
        if self.pos > 1.1 or self.lost_loc > 3.0:
            return self.v_min                 # Linie verpasst / Ortung weg: vorsichtig bis zur Linie
        ahead = int(self.look * NB) + 1
        idx = (np.arange(b, b + ahead)) % NB
        return float(self.speed[idx].min())

    def _correct(self):
        """Letzte 3 s Lenkung mit dem Profil vergleichen und Position leicht nachschieben."""
        b = np.array(self.buf[-90:])
        if len(b) < 30 or b[-1, 0] - b[0, 0] < 1.5:
            return
        obs = np.convolve(b[:, 2], np.ones(9) / 9, 'same')
        rel = (b[:, 1] - b[-1, 1]) / self.lap_dist             # Weg relativ zu jetzt (<= 0)
        best, best_err, err0 = 0.0, None, None
        for delta in np.arange(-0.08, 0.0801, 0.005):
            p = (self.pos + delta + rel) * NB
            ref = np.interp(p % NB, np.arange(NB + 1), np.append(self.profile, self.profile[0]))
            err = float(np.mean((obs - ref) ** 2))
            if abs(delta) < 1e-9:
                err0 = err
            if best_err is None or err < best_err:
                best, best_err = delta, err
        p = (self.pos + best + rel) * NB
        ref = np.interp(p % NB, np.arange(NB + 1), np.append(self.profile, self.profile[0]))
        self.fit = float(np.corrcoef(obs, ref)[0, 1]) if obs.std() > 0.05 and ref.std() > 0.05 else None
        if self.fit is not None and self.fit < 0.3:
            self.lost_loc += 0.5
        elif self.fit is not None:
            self.lost_loc = max(0.0, self.lost_loc - 0.5)
        if best_err < 0.8 * err0:                              # nur bei klarer Verbesserung
            self.pos += 0.5 * best

    def _sat_base_default(self):
        """Für alte Profile ohne Messung: scharfe Kurven (|Lenkung| > 0.6) gelten als oft am Anschlag."""
        return np.clip((np.abs(self.profile) - 0.6) / 0.3, 0, 1)

    def learn(self, dec=0.01, inc=0.008, back=0.08):
        """Problemstellen und die Abschnitte davor langsamer, alle anderen schneller."""
        n = np.maximum(self.n_bin, 1)
        faster = self.thr_bin / n > self.thr_base + self.faster
        understeer = (self.n_bin >= 3) & (self.sat_bin / n > self.sat_base + self.sat_margin) & faster
        bad = (self.bad_bin >= 3) | understeer
        self.trouble = bad
        slow = np.zeros(NB, bool)
        for b in np.flatnonzero(bad):
            slow[(np.arange(b - int(back * NB), b + 1)) % NB] = True
        k = np.clip(np.abs(self.profile) / 0.8, 0, 1)
        # Kurven +inc, Geraden bis +1.5*inc pro saubere Runde. Kleine Schritte: das Auto fährt knapp über
        # der Anfahrschwelle, +0.01 Gas kann dort das Tempo fast verdoppeln (Messung 2026-12-05)
        self.speed = np.where(slow, self.speed - dec, self.speed + inc * (1.5 - 0.5 * k))
        self.speed = np.clip(self.speed, self.v_min, self.v_max)

    # ------------------------------------------------------------------ Speichern
    def to_dict(self):
        return {'profile': None if self.profile is None else [round(float(x), 4) for x in self.profile],
                'speed': None if self.speed is None else [round(float(x), 4) for x in self.speed],
                'sat_base': None if self.sat_base is None else [round(float(x), 3) for x in self.sat_base],
                'thr_base': None if self.thr_base is None else [round(float(x), 4) for x in self.thr_base],
                'lap_dist': self.lap_dist, 'look': self.look, 'thr0': self.thr0,
                'lap_times': [round(x, 2) for x in self.lap_times],
                'saved': time.strftime('%Y-%m-%d %H:%M:%S')}

    def save(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path + '.tmp', 'w') as f:
            json.dump(self.to_dict(), f, indent=1)
        os.replace(path + '.tmp', path)

    def load(self, path):
        with open(path) as f:
            d = json.load(f)
        if d.get('profile'):
            self.profile = np.array(d['profile'])
            self.speed = np.array(d['speed'])
            self.lap_dist = float(d['lap_dist'])
            # Vorausschau nicht übernehmen: alte Profile (vor 2026-12-05 11:20) liessen sie auf 0.14 wachsen
            sb = d.get('sat_base')
            self.sat_base = np.array(sb) if sb else self._sat_base_default()
            tb = d.get('thr_base')
            self.thr_base = np.array(tb) if tb else np.full(NB, self.explore_speed)
            self.lap_times = list(d.get('lap_times', []))
