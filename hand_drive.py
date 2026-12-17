#!/usr/bin/env python3
"""Handsteuerung übers Handy (oder Laptop): Webseite mit Gas- und Lenkfeld.

Startet einen kleinen Webserver (Standard Port 8080) und publiziert jede Eingabe auf
/hand_cmd (geometry_msgs/Twist: linear.x = Gas 0..1, angular.z = Lenkung -1..1, +1 = rechts).
Der Linienfolger fährt damit, wenn er mit manual:=true läuft (start_auto.sh: MANUAL=1).
Er zeichnet die Fahrt wie gewohnt auf; die Spalte steer ist dann deine Lenkung.

Sicherheit: Die Seite schickt 20x pro Sekunde. Kommt 0.3 s nichts (WLAN weg, Seite zu,
Finger weg), setzt der Linienfolger Gas auf 0. Lidar-Stopp gilt auch bei Handfahrt.

Bedienung Handy: linke Hälfte = Gas (unten 0, oben voll), rechte Hälfte = Lenkung
(links/rechts von der Mitte). Loslassen = Gas 0 und Räder gerade.
Laptop: Pfeiltasten (hoch = Gas, links/rechts = lenken).
Controller per Kabel am Handy/Laptop (Browser-Gamepad-API): linker Stick = Lenkung, rechter Trigger = Gas,
Start = freigeben, B = sperren. Ob das Handy den Controller erkennt, zeigt die Statuszeile.
Controller am MacBook: ML/training/gamepad_mac.py schickt Gas/Lenkung an /cmd und Start/B an /enable.

Schnittstelle: GET /cmd?t=<gas 0..1>&s=<lenkung -1..1>   GET /enable?on=1|0 (Fahrt freigeben/sperren)
"""
import json
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

PAGE = r"""<!DOCTYPE html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Roboracer Handsteuerung</title>
<style>
  html,body{margin:0;height:100%;background:#111;color:#eee;font-family:system-ui,sans-serif;
            overflow:hidden;touch-action:none;user-select:none;-webkit-user-select:none}
  #wrap{display:flex;height:100%}
  .pad{flex:1;position:relative;border:1px solid #333}
  .lbl{position:absolute;top:8px;left:0;right:0;text-align:center;color:#888;font-size:14px}
  #gasbar{position:absolute;left:0;right:0;bottom:0;background:#2a7;opacity:.6;height:0}
  #steerdot{position:absolute;top:50%;width:40px;height:40px;margin:-20px;border-radius:50%;
            background:#39f;left:50%}
  #mid{position:absolute;top:0;bottom:0;left:50%;border-left:1px dashed #555}
  #status{position:fixed;bottom:6px;left:0;right:0;text-align:center;font-size:14px;color:#aaa}
</style></head><body>
<div id="wrap">
  <div class="pad" id="gas"><div class="lbl">GAS (hoch = mehr)</div><div id="gasbar"></div></div>
  <div class="pad" id="steer"><div class="lbl">LENKUNG</div><div id="mid"></div><div id="steerdot"></div></div>
</div>
<div id="status">verbinde ...</div>
<script>
let gas = 0, steer = 0, gasId = null, steerId = null, keys = {};
const G = document.getElementById('gas'), S = document.getElementById('steer');
function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }
function setGas(y) { const r = G.getBoundingClientRect(); gas = clamp((r.bottom - y) / r.height * 1.25 - 0.1, 0, 1); }
function setSteer(x) { const r = S.getBoundingClientRect(); steer = clamp(((x - r.left) / r.width - 0.5) * 2.4, -1, 1); }
function onTouch(e) {
  e.preventDefault();
  let g = false, s = false;
  for (const t of e.touches) {
    const el = document.elementFromPoint(t.clientX, t.clientY);
    if (t.identifier === gasId || (gasId === null && G.contains(el) && !g)) { gasId = t.identifier; setGas(t.clientY); g = true; }
    else if (t.identifier === steerId || (steerId === null && S.contains(el) && !s)) { steerId = t.identifier; setSteer(t.clientX); s = true; }
  }
  if (!g) { gasId = null; gas = 0; }
  if (!s) { steerId = null; steer = 0; }
}
for (const ev of ['touchstart', 'touchmove', 'touchend', 'touchcancel']) document.addEventListener(ev, onTouch, {passive: false});
// Maus (zum Testen am Laptop)
let mouse = null;
G.onmousedown = e => { mouse = 'g'; setGas(e.clientY); };
S.onmousedown = e => { mouse = 's'; setSteer(e.clientX); };
document.onmousemove = e => { if (mouse === 'g') setGas(e.clientY); if (mouse === 's') setSteer(e.clientX); };
document.onmouseup = () => { mouse = null; gas = 0; steer = 0; };
document.onkeydown = e => { keys[e.key] = true; e.preventDefault(); };
document.onkeyup = e => { keys[e.key] = false; };
function keyInput() {
  const k = keys.ArrowUp || keys.ArrowLeft || keys.ArrowRight;
  if (!k && mouse === null && gasId === null && steerId === null) { gas = 0; steer = 0; return; }
  if (keys.ArrowUp) gas = Math.min(1, gas + 0.08); else if (k && mouse === null && gasId === null) gas = 0;
  const want = (keys.ArrowRight ? 1 : 0) - (keys.ArrowLeft ? 1 : 0);
  if (keys.ArrowLeft || keys.ArrowRight) steer = clamp(steer + want * 0.15, -1, 1);
  else if (mouse === null && steerId === null) steer = 0;
}
// Controller am Handy/Laptop (Browser-Gamepad-API, Standard-Belegung): linker Stick = Lenkung,
// rechter Trigger = Gas, Start = freigeben, B = sperren. Safari/Chrome melden den Controller erst,
// nachdem eine Taste gedrückt wurde.
let padName = '', padPrev = {}, padStop = false;
function shapeStick(x) {
  const dz = 0.06; if (Math.abs(x) < dz) return 0;
  x = (Math.abs(x) - dz) / (1 - dz) * Math.sign(x);
  return 0.7 * x + 0.3 * x * x * x;
}
function padInput() {
  const pads = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(p => p && p.connected) : [];
  if (!pads.length) { padName = ''; return false; }
  const gp = pads[0];
  padName = gp.id + (gp.mapping === 'standard' ? '' : ' (Belegung nicht Standard)');
  const btn = i => gp.buttons[i] ? gp.buttons[i].value : 0;
  const pressed = i => { const now = btn(i) > 0.5, was = padPrev[i]; padPrev[i] = now; return now && !was; };
  if (pressed(9)) { padStop = false; fetch('/enable?on=1').catch(() => {}); }
  if (pressed(1)) { padStop = true; fetch('/enable?on=0').catch(() => {}); }
  steer = clamp(shapeStick(gp.axes[0] || 0), -1, 1);
  gas = padStop ? 0 : clamp(btn(7), 0, 1);
  return true;
}
window.addEventListener('gamepadconnected', e => { padName = e.gamepad.id; });
let busy = false, fails = 0;
setInterval(async () => {
  if (!padInput()) keyInput();
  document.getElementById('gasbar').style.height = (gas * 100) + '%';
  document.getElementById('steerdot').style.left = (50 + steer * 45) + '%';
  if (busy) return;
  busy = true;
  try {
    const r = await fetch(`/cmd?t=${gas.toFixed(3)}&s=${steer.toFixed(3)}`, {cache: 'no-store'});
    const j = await r.json(); fails = 0;
    document.getElementById('status').textContent =
      `Gas ${(gas * 100).toFixed(0)} %  Lenkung ${steer.toFixed(2)}  ` + (j.note || '') +
      (padName ? `  | Controller: ${padName}${padStop ? ' GESPERRT' : ''}` : '  | kein Controller (Taste drücken)');
  } catch (e) {
    fails++; document.getElementById('status').textContent = 'KEINE VERBINDUNG zum Pi';
  }
  busy = false;
}, 50);
</script></body></html>
"""


class HandDrive(Node):
    def __init__(self):
        super().__init__('hand_drive')
        self.declare_parameter('port', 8080)
        self.pub = self.create_publisher(Twist, '/hand_cmd', 10)

    def send(self, thr, steer):
        cmd = Twist()
        cmd.linear.x = float(min(1.0, max(0.0, thr)))
        cmd.angular.z = float(min(1.0, max(-1.0, steer)))
        if not rclpy.ok():                   # beim Beenden (Ctrl-C) nicht mehr senden
            return
        try:
            self.pub.publish(cmd)
        except Exception:                    # ROS wird gerade heruntergefahren
            pass


def make_handler(node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):        # kein Log pro Anfrage (20 pro Sekunde)
            pass

        def reply(self, code, body, ctype):
            data = body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == '/':
                self.reply(200, PAGE, 'text/html; charset=utf-8')
            elif u.path == '/cmd':
                q = parse_qs(u.query)
                try:
                    thr = float(q.get('t', ['0'])[0])
                    steer = float(q.get('s', ['0'])[0])
                except ValueError:
                    thr, steer = 0.0, 0.0
                node.send(thr, steer)
                self.reply(200, json.dumps({'ok': True}), 'application/json')
            elif u.path == '/enable':
                on = parse_qs(u.query).get('on', ['0'])[0] == '1'
                if not on:
                    node.send(0.0, 0.0)
                subprocess.Popen(['ros2', 'param', 'set', '/line_follower', 'enabled', 'true' if on else 'false'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                node.get_logger().info('Fahrt FREIGEGEBEN (Controller)' if on else 'Fahrt GESPERRT (Controller)')
                self.reply(200, json.dumps({'enabled': on}), 'application/json')
            else:
                self.reply(404, 'nicht gefunden', 'text/plain')
    return Handler


def main():
    rclpy.init()
    node = HandDrive()
    port = int(node.get_parameter('port').value)
    srv = ThreadingHTTPServer(('0.0.0.0', port), make_handler(node))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    node.get_logger().info(f'Handsteuerung: http://<Pi-IP>:{port} im Browser öffnen')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        srv.shutdown()
        node.send(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
