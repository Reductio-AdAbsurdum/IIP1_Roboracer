#!/usr/bin/env python3
"""Handfahrt mit einem Bluetooth-Controller am MacBook -> Roboracer (Pi) übers WLAN.

Liest den Controller mit pygame (SDL GameController: gleiche Belegung für Xbox, PlayStation, 8BitDo ...)
und schickt Gas und Lenkung 20x pro Sekunde an die Handy-Schnittstelle auf dem Pi (hand_drive.py).
Auf dem Pi muss dafür die Handfahrt laufen:   MANUAL=1 ./start_auto.sh
Die Fahrt wird dort aufgezeichnet (steer = deine Lenkung) -> Trainingsdaten (train.py --target hand).

Belegung:
  linker Stick links/rechts   Lenkung
  rechter Trigger (RT / R2)   Gas (0 bis manual_max auf dem Pi, Standard 0.22)
  Start / Options             Fahrt freigeben
  B / Kreis                   Fahrt sperren (sofort Gas 0)
Sicherheit: Kommt 0.3 s nichts an (WLAN, Skript beendet, Controller weg), stoppt der Pi das Auto.
Der Pi ist hier über WLAN angebunden: etwas mehr Verzögerung als mit dem Controller direkt am Pi
(gamepad_drive.py, CONTROLLER=1).

Einmalig im venv:   ~/roboracer-ml/.venv/bin/pip install pygame
Start:              ~/roboracer-ml/.venv/bin/python gamepad_mac.py [--pi 192.168.29.166] [--test]
"""
import argparse
import json
import threading
import time
import urllib.request


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pi', default='192.168.29.166', help='Adresse des Pi')
    ap.add_argument('--port', type=int, default=8080, help='Port von hand_drive.py')
    ap.add_argument('--rate', type=float, default=20.0, help='Sendungen pro Sekunde')
    ap.add_argument('--deadzone', type=float, default=0.06)
    ap.add_argument('--expo', type=float, default=0.3, help='0 = linear, höher = feiner um die Mitte')
    ap.add_argument('--test', action='store_true', help='nur anzeigen, nichts an den Pi schicken')
    a = ap.parse_args()

    import os
    os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
    import pygame
    from pygame._sdl2 import controller as sdlc

    pygame.init()
    sdlc.init()
    base = f'http://{a.pi}:{a.port}'
    pad = None
    stopped = False
    last_info = 0.0
    fails = 0

    def get(path):
        with urllib.request.urlopen(base + path, timeout=0.25) as r:
            return json.loads(r.read() or b'{}')

    def enable(on):
        def run():
            try:
                get(f'/enable?on={1 if on else 0}')
                print('\nFahrt FREIGEGEBEN' if on else '\nFahrt GESPERRT')
            except Exception as e:
                print(f'\n/enable fehlgeschlagen: {e} (läuft hand_drive.py neu genug?)')
        threading.Thread(target=run, daemon=True).start()

    def shape(x):
        if abs(x) < a.deadzone:
            return 0.0
        x = (abs(x) - a.deadzone) / (1 - a.deadzone) * (1 if x > 0 else -1)
        return (1 - a.expo) * x + a.expo * x ** 3

    print(f'Ziel: {base}  ({"TEST, sendet nichts" if a.test else "sende"})  Ctrl-C = Ende')
    try:
        while True:
            t0 = time.monotonic()
            for ev in pygame.event.get():
                if ev.type == pygame.CONTROLLERDEVICEADDED and pad is None:
                    pad = sdlc.Controller(ev.device_index)
                    print(f'Controller verbunden: {pad.name}')
                elif ev.type == pygame.CONTROLLERDEVICEREMOVED:
                    pad = None
                    print('\nController getrennt: sende nichts mehr -> Auto stoppt')
                elif ev.type == pygame.CONTROLLERBUTTONDOWN and not a.test:
                    if ev.button == pygame.CONTROLLER_BUTTON_START:
                        stopped = False
                        enable(True)
                    elif ev.button == pygame.CONTROLLER_BUTTON_B:
                        stopped = True
                        enable(False)
            if pad is None:
                if sdlc.get_count() > 0:
                    pad = sdlc.Controller(0)
                    print(f'Controller verbunden: {pad.name}')
                elif t0 - last_info > 3:
                    print('Kein Controller (in den macOS-Bluetooth-Einstellungen verbinden) ...')
                    last_info = t0
                time.sleep(0.2)
                continue
            steer = shape(pad.get_axis(pygame.CONTROLLER_AXIS_LEFTX) / 32767.0)
            gas = 0.0 if stopped else max(0.0, pad.get_axis(pygame.CONTROLLER_AXIS_TRIGGERRIGHT) / 32767.0)
            status = ''
            if not a.test:
                try:
                    get(f'/cmd?t={gas:.3f}&s={steer:.3f}')
                    fails = 0
                except Exception:
                    fails += 1
                    status = '  KEINE VERBINDUNG zum Pi (läuft MANUAL=1 ./start_auto.sh?)'
            print(f'Gas {gas * 100:3.0f} %  Lenkung {steer:+.2f}{" GESPERRT" if stopped else ""}{status}   ',
                  end='\r')
            time.sleep(max(0.0, 1.0 / a.rate - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        print()
    finally:
        if not a.test:
            try:
                get('/cmd?t=0&s=0')
            except Exception:
                pass


if __name__ == '__main__':
    main()
