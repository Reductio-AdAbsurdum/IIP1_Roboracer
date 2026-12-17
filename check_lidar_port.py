#!/usr/bin/env python3
"""Prüft schnell, ob an einem seriellen Port der LD19-Lidar hängt (für start_auto.sh).

Aufruf:  python3 check_lidar_port.py <port> [<port> ...]
Gibt den ersten Port aus, an dem echte Lidar-Pakete ankommen (Kopf 0x54 0x2C, Paket alle 47 Bytes),
Exit-Code 0; sonst nichts und Exit-Code 1.
Hintergrund: Lidar und ESP32 haben denselben USB-Chip (CP2102, gleiche Seriennummer); werden die Stecker
getauscht, existieren beide Ports weiter, nur vertauscht (2026-12-17: Lidar-Treiber las den ESP32 und brach ab).
Das ESP32-Statusformat «ST,...» enthält ebenfalls 0x54 0x2C, darum zählt nur die 47-Byte-Kette.
Der Lidar-Port wird zuerst geprüft; der ESP32 (startet beim Öffnen neu) wird nur geöffnet, wenn nötig.
"""
import sys
import termios
import time

import serial

PKT = 47


def lidar_packets(port, seconds=0.2):
    # kurz lesen: close() blockiert im cp210x-Treiber ~7x so lange wie gelesen wurde (1 s lesen -> 5 s close)
    try:
        s = serial.Serial(port, 230400, timeout=0.05)
    except (serial.SerialException, OSError):
        return 0
    buf = b''
    t = time.time()
    try:
        while time.time() - t < seconds:
            buf += s.read(4096)
    except (serial.SerialException, OSError):
        pass
    finally:
        try:
            termios.tcflush(s.fd, termios.TCIOFLUSH)   # sonst hängt close() ~5 s, solange der Lidar sendet
        except (termios.error, OSError, AttributeError):
            pass
        s.close()
    n = 0
    i = buf.find(b'\x54\x2c')
    while 0 <= i and i + PKT + 1 < len(buf):
        if buf[i + PKT:i + PKT + 2] == b'\x54\x2c':
            n += 1
            i += PKT
        else:
            i = buf.find(b'\x54\x2c', i + 1)
    return n


def main():
    for port in sys.argv[1:]:
        n = lidar_packets(port)
        print(f'{port}: {n} Lidar-Pakete', file=sys.stderr)
        if n >= 20:                       # LD19: ~450 Pakete/s -> ~80 in 0.2 s; ESP32 liefert 0
            print(port)
            return 0
    return 1


if __name__ == '__main__':
    sys.exit(main())
