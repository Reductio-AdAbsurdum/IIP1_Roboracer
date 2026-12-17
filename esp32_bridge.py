#!/usr/bin/env python3
"""ROS2-Brücke Pi -> ESP32.

Hört auf /cmd_drive (geometry_msgs/Twist):
  linear.x  = Gas 0..1
  angular.z = Lenkung -1..1 (+1 = rechts)
und schickt "C,<lenkung>,<gas>" per USB-Seriell an den ESP32.
Kommt 0.3 s lang nichts, sendet die Brücke Gas 0 und Lenkung 0.

Start:
  python3 esp32_bridge.py --ros-args -p port:=/dev/serial/by-id/usb-...
Hinweis: Beim Öffnen des Ports startet der ESP32 neu (3 s Arming).
"""
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('timeout', 0.3)
        self.declare_parameter('rate', 30.0)
        # Lenk-Trimmung: wird zu jeder Lenkung addiert, damit 0 wirklich geradeaus ist.
        # Live einstellen: ros2 param set /esp32_bridge steer_trim -0.05
        # (1 Einheit = STEER_RANGE_US = 300 us, also 0.05 = 15 us)
        self.declare_parameter('steer_trim', 0.0)

        port = self.get_parameter('port').value
        self.ser = serial.Serial(port, self.get_parameter('baud').value, timeout=0)
        self.timeout = self.get_parameter('timeout').value
        self.steer = 0.0
        self.thr = 0.0
        self.last = time.monotonic()
        self.create_subscription(Twist, '/cmd_drive', self.on_cmd, 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.get_logger().info(f'Brücke läuft auf {port}')

    def on_cmd(self, msg):
        self.steer = float(msg.angular.z)
        self.thr = float(msg.linear.x)
        self.last = time.monotonic()

    def tick(self):
        steer, thr = self.steer, self.thr
        if time.monotonic() - self.last > self.timeout:
            steer, thr = 0.0, 0.0
        trim = float(self.get_parameter('steer_trim').value)
        steer = max(-1.0, min(1.0, steer + trim))
        try:
            self.ser.write(f'C,{steer:.3f},{thr:.3f}\n'.encode())
            self.ser.read(256)  # Statuszeilen des ESP32 verwerfen
        except serial.SerialException as e:
            self.get_logger().error(f'Serieller Fehler: {e}')

    def destroy_node(self):
        try:
            self.ser.write(b'C,0,0\n')
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
