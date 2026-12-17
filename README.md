# IIP1 Roboracer

Autonomes RC-Auto (Projekt IIP1, HSLU, Herbst 2026): fährt eine mit blauem Klebeband abgesteckte Strecke selbstständig,
wahlweise mit einem klassischen Linienfolger oder einem gelernten Modell (Behavior Cloning aus Handfahrten).

- **Fahrzeug:** RC-Chassis, Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy), ESP32 für Lenkservo und Fahrtregler,
  Logitech StreamCam (16:9, 424×240), LDROBOT D500/LD19-LiDAR für den Hindernis-Stopp.
- **Modell:** MobileNetV3-Small, Kamerabild → Lenkung, ONNX Runtime auf dem Pi (~5 ms pro Bild). Training auf einem MacBook (PyTorch, MPS).
- **Dokumentation:** Projektbericht (LaTeX) und Arbeitsprotokolle liegen im Team-OneDrive, nicht in diesem Repo.

## Inhalt

| Ordner / Datei | Was |
|---|---|
| `start_auto.sh`, `stop_auto.sh` | Startet/stoppt alles auf dem Pi (Kamera, LiDAR, ESP32-Brücke, Foxglove, Linienfolger). Optionen oben im Skript. |
| `line_follower.py` | Hauptknoten: Spurerkennung (klassisch oder ML), Regler, Spurhalte-Wächter, Sicherungen, Rundenzeit, Streckenprofil, Aufzeichnung (`logs/drive_<zeit>/` mit `drive.csv`, `meta.json`, Bildern). |
| `line_detect.py`, `lap_timer.py`, `track_profile.py`, `ml_detector.py`, `ml_preprocess.py` | Bausteine des Linienfolgers. |
| `esp32_bridge.py`, `esp32_auto/` | ROS-Brücke zum ESP32 und dessen Firmware (Arduino-Sketch). |
| `hand_drive.py`, `gamepad_drive.py` | Handfahrt per Handy-Webseite bzw. PS5-/Xbox-Controller am Pi (liefert Trainingsdaten). |
| `models/` | Alle trainierten Modelle (`*.onnx` + `*.json` mit Kenndaten). |
| `tracks/` | Gelernte Streckenprofile (`TRACK=<name>`) und daraus gezeichnete Streckenpläne. |
| `training/` | Training auf dem Mac: `ml_cycle.sh` (holen → trainieren → prüfen → auf den Pi), `train.py`, Auswertung. Eigene README. |
| `setup/` | `setup_pi.sh` (frischen Pi aufsetzen), ausführliche Betriebsanleitung `README_setup.md`, LiDAR-Treiber-Patch. |
| `analyze_drive.py`, `rundenzeiten.py`, `track_map.py`, `test_*.py` | Auswertung von Fahrten und Offline-Tests. |

## Schnellstart (auf dem Pi)

```bash
cd ~/auto && ./start_auto.sh                                   # klassischer Linienfolger
cd ~/auto && SPEED=0.14 ML_GAIN=1.1 MODE=ml \
  ML_MODEL=models/lane_20261217_133321_mobilenet_169.onnx ./start_auto.sh   # mit ML-Modell
cd ~/auto && ... TRACK=strecke4 ./start_auto.sh                # zusätzlich Streckenprofil (Erkundung, dann Rennmodus)
cd ~/auto && CONTROLLER=1 ./start_auto.sh                      # Handfahrt mit Controller (Aufzeichnung fürs Training)
```

Danach Enter (bzw. Options am Controller) gibt die Fahrt frei, Ctrl-C stoppt. Live-Bild: Foxglove `ws://<pi>:8765`, Topic `/line/debug/compressed`.
Alle Optionen und Parameter: `setup/README_setup.md`.

## Modelle

Empfohlen ist **`lane_20261217_133321_mobilenet_169`** (volles 16:9-Bild, Handfahrten von vier Strecken plus Wächter-Korrekturen).
Die Spalte `val_mae` in der jeweiligen JSON-Datei ist der Lenkfehler auf zurückgehaltenen Fahrten (Wertebereich −1 … +1).
Ältere Modelle (4:3, einzelne Strecken) bleiben zur Nachvollziehbarkeit erhalten; der Pi wählt die passende Bildvorbereitung
anhand von `preprocess_version` automatisch.

## Fahrtaufzeichnungen mit Bildern

Die Kamerabilder der 85 Fahrten (3,1 GB, 445 000 JPEGs) sind nicht im Git, sondern als Archive im
[GitHub-Release «fahrten-2026-12»](../../releases) (Teil 1: 3.–5.12., Teil 2: 11.12., Teil 3: 14.–17.12.).
Entpacken nach `logs/` (Pi) bzw. `~/roboracer-ml/data/` (Mac, für `training/`):

```bash
tar -xf fahrten_teil2_2026-12-11.tar -C ~/roboracer-ml/data     # Ordner drive_<zeit>/ mit drive.csv, meta.json, img/
```

## Neuen Pi aufsetzen

```bash
git clone git@github.com:Reductio-AdAbsurdum/IIP1_Roboracer.git ~/auto
bash ~/auto/setup/setup_pi.sh            # installiert ROS 2, Treiber, Python-Umgebungen; fragt nach dem sudo-Passwort
```

Details, Verkabelung, Prüfschritte und bekannte Stolpersteine (USB-Strom, vertauschte Ports, LiDAR-Ausrichtung): `setup/README_setup.md`.
