#!/usr/bin/env python3
"""Handfahrt mit einem Bluetooth-Controller am Pi (Xbox, PlayStation, 8BitDo, ...).

Liest den Controller direkt aus /dev/input/event* (Linux-Eingabe, keine Zusatzpakete) und publiziert
wie die Handy-Seite (hand_drive.py) auf /hand_cmd (geometry_msgs/Twist: linear.x = Gas 0..1,
angular.z = Lenkung -1..1, +1 = rechts). Der Linienfolger fährt damit, wenn er mit manual:=true läuft;
die Fahrt wird wie immer aufgezeichnet (steer = deine Lenkung) -> Trainingsdaten (train.py --target hand).

Belegung (Standard):
  linker Stick links/rechts   Lenkung
  rechter Trigger (RT / R2)   Gas (0 bis manual_max im Linienfolger, Standard 0.22)
  Start / Options             Fahrt freigeben  (ros2 param set /line_follower enabled true)
  B / Kreis                   Fahrt sperren    (enabled false, sofort Gas 0)
Gas und Lenkung werden 30x pro Sekunde gesendet. Bricht die Verbindung ab, kommt nichts mehr und der
Linienfolger stoppt nach 0.3 s (hand_timeout). Lidar-Stopp gilt weiter.

Start:   MANUAL=1 CONTROLLER=1 ./start_auto.sh       (startet dieses Skript statt der Handy-Seite)
Testen:  python3 gamepad_drive.py --test              (zeigt Achsen und Tasten live, ohne ROS)
Andere Achsen:  ... --ros-args -p steer_axis:=0 -p gas_axis:=9   (Codes siehe --test)

Voraussetzungen am Pi (einmalig, siehe README «Controller»):
  - Controller per bluetoothctl gekoppelt (pair, trust, connect)
  - Benutzer in der Gruppe input (sudo usermod -aG input $USER, dann neu anmelden)
"""
import fcntl
import os
import select
import struct
import subprocess
import sys
import threading
import time

# Linux input: struct input_event (64 bit) = timeval (2x long), type, code, value
EVENT = struct.Struct('llHHi')
EV_KEY, EV_ABS = 0x01, 0x03
ABS_NAMES = {0: 'X (linker Stick links/rechts)', 1: 'Y (linker Stick hoch/runter)', 2: 'Z (oft L2/LT)',
             3: 'RX (rechter Stick)', 4: 'RY (rechter Stick)', 5: 'RZ (oft R2/RT)', 9: 'GAS (Xbox RT)',
             10: 'BRAKE (Xbox LT)', 16: 'HAT0X (Steuerkreuz)', 17: 'HAT0Y (Steuerkreuz)'}
KEY_NAMES = {304: 'A / Kreuz', 305: 'B / Kreis', 307: 'X / Viereck', 308: 'Y / Dreieck', 310: 'LB / L1',
             311: 'RB / R1', 314: 'Select / Share', 315: 'Start / Options', 316: 'Home / PS'}
BTN_EAST, BTN_START = 305, 315


def _ioc_absinfo(axis):
    """ioctl-Nummer EVIOCGABS(axis): struct input_absinfo = 6 x int32 (value, min, max, fuzz, flat, res)."""
    return (2 << 30) | (24 << 16) | (ord('E') << 8) | (0x40 + axis)


def abs_range(fd, axis):
    try:
        buf = fcntl.ioctl(fd, _ioc_absinfo(axis), bytes(24))
        value, lo, hi, _, flat, _ = struct.unpack('6i', buf)
        return lo, hi, value, flat
    except OSError:
        return None


def _bits(line):
    """Bitmaske aus /proc/bus/input/devices (z. B. 'B: KEY=7fdb0000 0 0 0 0') -> Menge gesetzter Bits."""
    words = line.split('=', 1)[1].split()
    out = set()
    for i, w in enumerate(reversed(words)):          # letztes Wort = niedrigste Bits
        v = int(w, 16)
        out |= {i * 64 + k for k in range(64) if v >> k & 1}
    return out


def find_controller():
    """Erstes Eingabegerät, das wie ein Controller aussieht: hat Achse X und eine Gamepad-Taste
    (BTN_SOUTH 304 oder BTN_TRIGGER 288) oder einen Joystick-Handler js*. Ohne joydev-Modul gibt es
    kein js*, darum zählen die Fähigkeiten. Rückgabe: (/dev/input/eventN, Name) oder (None, None)."""
    try:
        text = open('/proc/bus/input/devices').read()
    except OSError:
        return None, None
    for block in text.strip().split('\n\n'):
        lines = block.splitlines()
        name = next((l.split('=', 1)[1].strip('"') for l in lines if l.startswith('N: Name=')), '')
        handlers = next((l.split('=', 1)[1].split() for l in lines if l.startswith('H: Handlers=')), [])
        ev = [h for h in handlers if h.startswith('event')]
        if not ev:
            continue
        keys = next((_bits(l) for l in lines if l.startswith('B: KEY=')), set())
        absb = next((_bits(l) for l in lines if l.startswith('B: ABS=')), set())
        if any(h.startswith('js') for h in handlers) or (0 in absb and (304 in keys or 288 in keys)):
            return '/dev/input/' + ev[0], name
    return None, None


class Pad:
    """Hält den aktuellen Zustand aller Achsen (normiert) und Tasten eines Controllers."""

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.ranges = {a: abs_range(self.fd, a) for a in range(0x40)}
        self.ranges = {a: r for a, r in self.ranges.items() if r and r[1] > r[0]}
        self.raw = {a: r[2] for a, r in self.ranges.items()}
        self.keys = {}

    def axis(self, a, trigger=False):
        """Achse normiert: Stick -1..1 (Mitte 0), Trigger 0..1 (losgelassen 0)."""
        if a not in self.ranges:
            return 0.0
        lo, hi, _, flat = self.ranges[a]
        v = self.raw.get(a, lo)
        if trigger:
            return min(1.0, max(0.0, (v - lo) / (hi - lo)))
        mid = (lo + hi) / 2.0
        x = (v - mid) / ((hi - lo) / 2.0)
        return min(1.0, max(-1.0, x))

    def poll(self, timeout=0.05):
        """Neue Ereignisse lesen. Rückgabe: Liste (typ, code, wert) für Tasten-/Achsänderungen."""
        r, _, _ = select.select([self.fd], [], [], timeout)
        out = []
        if not r:
            return out
        data = os.read(self.fd, EVENT.size * 64)            # OSError, wenn der Controller weg ist
        for i in range(0, len(data) - EVENT.size + 1, EVENT.size):
            _, _, typ, code, value = EVENT.unpack_from(data, i)
            if typ == EV_ABS:
                self.raw[code] = value
                out.append((typ, code, value))
            elif typ == EV_KEY:
                self.keys[code] = value
                out.append((typ, code, value))
        return out

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


def test_mode():
    """Ohne ROS: Achsen und Tasten anzeigen, um die Belegung herauszufinden."""
    path, name = find_controller()
    if not path:
        sys.exit('Kein Controller gefunden. Gekoppelt und verbunden? (bluetoothctl, siehe README)')
    try:
        pad = Pad(path)
    except PermissionError:
        sys.exit(f'Keine Leserechte auf {path}: sudo usermod -aG input $USER, dann neu anmelden.')
    print(f'{name} ({path})\nAchsen: ' + ', '.join(f'{a}={ABS_NAMES.get(a, "?")}' for a in sorted(pad.ranges)))
    print('Sticks bewegen, Trigger drücken, Tasten drücken (Ctrl-C = Ende) ...')
    try:
        while True:
            for typ, code, value in pad.poll(0.5):
                if typ == EV_KEY:
                    print(f'  Taste {code} ({KEY_NAMES.get(code, "?")}): {"gedrückt" if value else "los"}')
                elif typ == EV_ABS:
                    trig = code in (2, 5, 9, 10)
                    print(f'  Achse {code} ({ABS_NAMES.get(code, "?")}): roh {value}, '
                          f'normiert {pad.axis(code, trigger=trig):+.2f}', end='\r')
    except KeyboardInterrupt:
        print()


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node

    class GamepadDrive(Node):
        def __init__(self):
            super().__init__('gamepad_drive')
            p = self.declare_parameter
            p('steer_axis', 0)            # ABS_X = linker Stick links/rechts
            p('gas_axis', -1)             # -1 = automatisch: ABS_GAS (9) falls vorhanden, sonst ABS_RZ (5)
            p('deadzone', 0.06)           # kleine Stick-Ausschläge = geradeaus (Stick zittert in der Mitte)
            p('expo', 0.3)                # 0 = linear, höher = feiner um die Mitte, voller Ausschlag bleibt 1
            p('invert_steer', False)
            p('rate', 30.0)
            self.pub = self.create_publisher(Twist, '/hand_cmd', 10)
            self.pad = None
            self.name = ''
            self.lock = threading.Lock()
            self.state = (0.0, 0.0)       # (lenkung, gas)
            self.stopped = False          # B gedrückt: Gas 0, bis Start
            self.running = True
            threading.Thread(target=self.reader, daemon=True).start()
            self.create_timer(1.0 / float(self.get_parameter('rate').value), self.send)

        def g(self, name):
            return self.get_parameter(name).value

        def set_enabled(self, on):
            # eigener Prozess, damit das Lesen des Controllers nicht hängt
            subprocess.Popen(['ros2', 'param', 'set', '/line_follower', 'enabled', 'true' if on else 'false'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.get_logger().info('Fahrt FREIGEGEBEN (Start)' if on else 'Fahrt GESPERRT (B / Kreis)')

        def reader(self):
            last_msg = 0.0
            while self.running:
                if self.pad is None:
                    path, name = find_controller()
                    if not path:
                        if time.monotonic() - last_msg > 5:
                            self.get_logger().warn('Kein Controller gefunden (gekoppelt und verbunden?)')
                            last_msg = time.monotonic()
                        time.sleep(1.0)
                        continue
                    try:
                        self.pad, self.name = Pad(path), name
                    except PermissionError:
                        if time.monotonic() - last_msg > 5:
                            self.get_logger().error(f'Keine Leserechte auf {path}: '
                                                    'sudo usermod -aG input $USER, dann neu anmelden')
                            last_msg = time.monotonic()
                        time.sleep(2.0)
                        continue
                    gas = self.gas_axis()
                    self.get_logger().info(f'Controller: {name} ({path}), Lenkung Achse {self.g("steer_axis")}, '
                                           f'Gas Achse {gas}')
                try:
                    for typ, code, value in self.pad.poll(0.05):
                        if typ == EV_KEY and value == 1 and code == BTN_START:
                            self.stopped = False
                            self.set_enabled(True)
                        elif typ == EV_KEY and value == 1 and code == BTN_EAST:
                            self.stopped = True
                            self.set_enabled(False)
                    with self.lock:
                        self.state = (self.steer_value(), 0.0 if self.stopped else
                                      self.pad.axis(self.gas_axis(), trigger=True))
                except OSError:                       # Controller weg (Akku, ausser Reichweite)
                    self.get_logger().warn('Controller getrennt: sende nichts mehr -> Auto stoppt')
                    self.pad.close()
                    self.pad = None
                    with self.lock:
                        self.state = None

        def gas_axis(self):
            a = int(self.g('gas_axis'))
            if a >= 0 or self.pad is None:
                return a
            return 9 if 9 in self.pad.ranges else 5

        def steer_value(self):
            x = self.pad.axis(int(self.g('steer_axis')))
            dz = float(self.g('deadzone'))
            if abs(x) < dz:
                return 0.0
            x = (abs(x) - dz) / (1.0 - dz) * (1 if x > 0 else -1)
            e = float(self.g('expo'))
            x = (1 - e) * x + e * x ** 3
            return -x if self.g('invert_steer') else x

        def send(self):
            with self.lock:
                st = self.state
            if self.pad is None or st is None:
                return                                # nichts senden -> Linienfolger stoppt nach 0.3 s
            cmd = Twist()
            cmd.angular.z = float(st[0])
            cmd.linear.x = float(st[1])
            self.pub.publish(cmd)

    rclpy.init()
    node = GamepadDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        if rclpy.ok():
            try:
                node.pub.publish(Twist())             # Gas 0, Räder gerade
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if '--test' in sys.argv:
        test_mode()
    else:
        main()
