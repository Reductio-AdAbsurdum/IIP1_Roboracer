#!/usr/bin/env python3
"""Findet die seriellen Ports von Lidar und ESP32 automatisch.

Beide hängen an einem CP2102 mit derselben Seriennummer, deshalb geht es nur über
den Inhalt: Der Lidar (LD19/D500) sendet bei 230400 Baud ständig Pakete, die mit
0x54 0x2C beginnen. Der ESP32 (esp32_auto.ino) schreibt bei 115200 Baud "ST,...".

Ausgabe (für start_auto.sh):  LIDAR_PORT=/dev/serial/by-path/...
                              ESP32_PORT=/dev/serial/by-path/...
Aufruf:  python3 find_ports.py          (Diagnose mit -v)
"""
import glob
import sys
import time

import serial


def candidates():
    # by-path ist stabil pro USB-Buchse; "usbv2"-Einträge sind Duplikate derselben Geräte
    ports = sorted(p for p in glob.glob('/dev/serial/by-path/*port0') if '-usbv2-' not in p)
    return ports or sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))


def read(port, baud, sec):
    try:
        s = serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as e:
        return None, str(e)
    data, t = b'', time.time()
    while time.time() - t < sec:
        data += s.read(4096)
    s.close()
    return data, None


def main():
    verbose = '-v' in sys.argv
    lidar = esp32 = None
    for p in candidates():
        data, err = read(p, 230400, 1.0)
        if err:
            if verbose:
                print(f'# {p}: {err}', file=sys.stderr)
            continue
        packets = data.count(bytes([0x54, 0x2C]))
        if verbose:
            print(f'# {p}: {len(data)} Bytes bei 230400, Lidar-Pakete {packets}', file=sys.stderr)
        if packets > 20 and lidar is None:
            lidar = p
            continue
        data, _ = read(p, 115200, 4.0)   # Öffnen startet den ESP32 neu (3 s Arming)
        is_esp = data is not None and b'ST,' in data
        if verbose:
            print(f'# {p}: bei 115200 {"ESP32 (ST,...)" if is_esp else "keine ST-Zeilen"}', file=sys.stderr)
        if is_esp and esp32 is None:
            esp32 = p
    if lidar:
        print(f'LIDAR_PORT={lidar}')
    if esp32:
        print(f'ESP32_PORT={esp32}')
    sys.exit(0 if (lidar and esp32) else 1)


if __name__ == '__main__':
    main()
