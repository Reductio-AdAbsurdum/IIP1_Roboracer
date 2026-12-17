#!/usr/bin/env python3
"""Lenkung trimmen: Mittelstellung des Servos direkt am ESP32 einstellen (Gas immer 0).

Aufruf auf dem Pi (Stack vorher mit Ctrl-C beenden, sonst ist der Port belegt):
  ~/venv/bin/python3 ~/auto/trim_lenkung.py

Tasten:  a / d   = 0.02 nach links / rechts
         A / D   = 0.10 nach links / rechts
         0       = zurück auf 0
         q       = fertig (zeigt den Wert für STEER_TRIM und STEER_CENTER_US)
"""
import sys
import termios
import threading
import time
import tty

import serial

PORT = '/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0'   # Stand 2026-12-03
STEER_RANGE_US = 300   # wie im Sketch


def esp32_port():
    """Eingetragenen Port nehmen; fehlt er (umgesteckt), automatisch suchen."""
    import os
    if os.path.exists(PORT):
        return PORT
    from find_ports import candidates, read
    for p in candidates():
        data, _ = read(p, 115200, 4.0)
        if data and b'ST,' in data:
            print(f'ESP32 gefunden: {p}')
            return p
    sys.exit('ESP32 nicht gefunden (Stack noch aktiv? Dann erst ~/auto/stop_auto.sh)')
trim = 0.0
running = True


def sender(ser):
    while running:
        ser.write(f'C,{trim:.3f},0\n'.encode())
        ser.read(512)
        time.sleep(0.05)
    ser.write(b'C,0,0\n')


def main():
    global trim, running
    ser = serial.Serial(esp32_port(), 115200, timeout=0)
    print('Warte 3.5 s (ESP32-Arming) ...')
    time.sleep(3.5)
    th = threading.Thread(target=sender, args=(ser,), daemon=True)
    th.start()
    print(__doc__.split('Tasten:')[1])
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while True:
            print(f'\rLenkung = {trim:+.2f}  ({round(trim * STEER_RANGE_US):+d} us zur Sketch-Mitte)   ',
                  end='', flush=True)
            k = sys.stdin.read(1)
            step = {'a': -0.02, 'd': 0.02, 'A': -0.10, 'D': 0.10}.get(k)
            if step is not None:
                trim = max(-1.0, min(1.0, round(trim + step, 2)))
            elif k == '0':
                trim = 0.0
            elif k in ('q', 'Q'):
                break
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        running = False
        th.join(timeout=1)
        ser.close()
    print(f'\n\nFertig. STEER_TRIM={trim:+.2f}   bzw. im Sketch STEER_CENTER_US '
          f'um {round(trim * STEER_RANGE_US):+d} us ändern')


if __name__ == '__main__':
    main()
