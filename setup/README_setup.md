> **Im GitHub-Repo:** Diese Datei ist die Betriebs- und Setup-Anleitung aus dem Team-Backup (OneDrive). Pfade wie `files/auto/…`
> beziehen sich auf das Backup; im Repo liegt der Code im Hauptordner, `setup/setup_pi.sh` erkennt beides.
> Neuer Pi: `git clone … ~/auto && bash ~/auto/setup/setup_pi.sh`.

# Roboracer – Backup und Neuinstallation

Stand: siehe **`STAND.txt`** (Datum, Git-Commit, Prüfsummen; wird bei jedem Backup automatisch geschrieben).
Alles, um einen neu aufgesetzten Raspberry Pi 5 genau so einzurichten wie den laufenden Roboracer.

**Backup aktualisieren** (auf dem Mac, Pi im selben WLAN): `bash backup_pi.sh` in diesem Ordner.
Holt den aktuellen Git-Stand, das Git-Bundle, den ESP32-Sketch und den Ist-Zustand vom Pi.

## Inhalt

| Ordner/Datei | Was |
|---|---|
| `setup_pi.sh` | Installiert alles auf einem frischen Pi (Schritte unten) |
| `files/auto/` | Der Roboracer-Code (`~/auto` auf dem Pi), Stand 2026-12-03 inkl. Rundenzeit |
| `files/auto_git.bundle` | Das ganze Git-Repository von `~/auto` (mit Verlauf) als eine Datei |
| `files/auto_alt_2026-11-26/` | Der alte Code vom 26.11. zum Vergleich |
| `files/esp32_auto/esp32_auto.ino` | ESP32-Sketch, Lenkmitte getrimmt (`STEER_CENTER_US = 1308`) |
| `files/ldlidar_patch/pthread.patch` | Nötiger Patch, damit der Lidar-Treiber baut |
| `state/` | Ist-Zustand des Pi beim letzten Backup (Pakete, venv, Boot-Dateien, SSH-Einstellungen, Versionen) |
| `STAND.txt` | Wann und von welchem Git-Commit das Backup stammt |
| `backup_pi.sh` | Aktualisiert dieses Backup vom Pi (auf dem Mac ausführen) |

## Git (seit 2026-12-03)

`~/auto` auf dem Pi ist ein Git-Repository (ohne Remote). `logs/` ist ausgeschlossen.
Der ESP32-Sketch liegt als Kopie in `~/auto/esp32_auto/`, das Original zum Flashen weiterhin in `~/esp32_auto/`.

```bash
cd ~/auto && git log --oneline        # Verlauf
git status                            # was wurde seit dem letzten Commit geändert?
git add -A && git commit -m "Was und warum"
```

Wiederherstellen aus dem Bundle (auf dem Pi, nach `setup_pi.sh`):
```bash
git clone ~/roboracer_backup/files/auto_git.bundle ~/auto_neu   # dann Dateien nach ~/auto übernehmen
```

**Nicht** im Backup (bewusst): WLAN-Passwort, SSH-Schlüssel, Benutzerpasswort.

## Feste Werte, die im Code stecken

Diese gelten für **genau diesen Aufbau**. Wird etwas umgebaut, müssen sie neu gemessen werden:

| Wert | Datei | Bedeutung |
|---|---|---|
| `front_angle_deg = 75` | `line_follower.py` | Lidar-Winkel, der nach vorne zeigt (Handtest 2026-11-26) |
| `self_mask = [225, 330, 0.25]` | `line_follower.py` | Teile vom Auto, die der Lidar sieht |
| `stop_dist = 0.30`, `slow_dist = 0.60` | `line_follower.py` | Stopp bei 30 cm, Bremszone ab 60 cm |
| `CAMERA_SIZE = [424,240]` (16:9, seit 2026-12-05) | `start_auto.sh` | Mehr Sicht links/rechts; Modell und Rundenzähler nehmen die 4:3-Mitte (= altes 320x240-Bild), Aufzeichnung 212x120 |
| `roi_top = 0.33`, `line_min_sat = 40`, `line_color = blue`, `mode = rows` | `line_follower.py` | Suchbereich der Kamera (ab 33 %, Horizont Halle HSLU), Mindestsättigung blaues Band, zeilenweise Spurverfolgung (Stand 2026-12-05) |
| `kp = 1.6`, `smooth = 0.3`, `min_drive_speed = 0.13` | `line_follower.py` | Regler und Mindestgas (Stand 2026-12-03). 0.9/0.5 war zu schwach (rutschte am Kurvenende raus); bei Gas ~0.085 blieb das Auto stehen |
| `curve_slowdown = 0.8`, `curve_lookahead = True`, `curve_deadzone = 0.45` | `line_follower.py` | Kurvenbremse nach Krümmung der Spur voraus; Krümmung unter 0.45 gilt als Gerade (volles Tempo) |
| `lost_hold = 1.0` | `line_follower.py` | Linie weg: mittlere Lenkung der letzten 0.5 s bis 1 s halten, mit Mindestgas |
| `lookahead_weight = 3` | `line_detect.py` (RowLaneDetector) | Spurmitte weiter vorne zählt bis 3x mehr: früher in Ecken einlenken |
| Farbfilter Blau H 103–135, S ≥ 50, Dicke ≤ 27 px | `line_detect.py` (`color_line_mask`) | Band H 105–117; türkise Deckenlicht-Spiegelung H 92–101 und dicke Lichtflecken fliegen raus. Auf rötlichem Steinboden wirkt Blau violett (H 145–165) und wird nicht erkannt |
| `lap_color = green`, `lap_on_width = 0.5` | `line_follower.py` | Rundenzeit: grünes Querband an der Start-Ziel-Linie |
| `STEER_CENTER_US = 1308` | `esp32_auto.ino` | Lenkmitte des Servos |
| `SPEED = 0.17` | `start_auto.sh` | Standard-Gas (Stand 2026-12-03) |
| USB-Ports (by-path) | `start_auto.sh` | Lidar = `xhci-hcd.0` Buchse 2, ESP32 = `xhci-hcd.1` **Buchse 1** (Stand 2026-12-03). Fehlt ein Port, sucht `find_ports.py` automatisch. |

## Rundenzeit (seit 2026-12-03)

Ein **grünes** Klebeband quer über die ganze Spur an der Start-Ziel-Linie. Der Linienfolger erkennt es
in der Kamera (`lap_timer.py`). Erste Überfahrt nach der Freigabe = Start, jede weitere = Runde.
Rundenzeiten erscheinen im Log (`logs/follower.log`), auf dem Topic `/lap_time`, im Foxglove-Bild
`/line/debug` oben links und in `drive.csv` (Spalten `marker`, `lap`, `lap_time`).
`python3 analyze_drive.py --latest` zeigt Bestzeit, Mittel und alle Rundenzeiten.
Rot und Gelb sind nicht empfohlen (lösen auf Holz bzw. rötlichem Steinboden aus). Test: `python3 test_lap.py`.

**Seit 2026-12-05: gelbes Band** (kein grünes Tape da). Standard jetzt `lap_color yellow`, `lap_min_sat 60`,
`lap_min_s 8`. Zurück auf Grün: `ros2 param set /line_follower lap_color green` und `lap_min_sat 110`.

## CPU-Temperatur (seit 2026-12-03, Commit `2b2717e`)

`drive.csv` hat die Spalten `cpu_temp`, `cpu_mhz` und `throttled`; sie werden einmal pro Sekunde gefüllt.
`analyze_drive.py` zeigt die höchste Temperatur und meldet, ob der Pi gedrosselt hat. Der Pi 5 drosselt ab etwa 80 °C.
Live mitlesen: `watch -n 2 'vcgencmd measure_temp; vcgencmd get_throttled'`.

## ML-Spurmodell, Schattenbetrieb (seit 2026-12-03)

Ein ONNX-Modell (Training: `ML/training/` im OneDrive) schätzt aus dem Kamerabild `offset` und `curve`, wie der `RowLaneDetector`.
- **Schattenbetrieb** (das Modell rechnet nur mit, der klassische Detektor fährt):
  `ML_MODEL=models/test_mobilenet_2026-12-03.onnx ./start_auto.sh`
  - Im Foxglove-Bild erscheint die ML-Spurmitte als orange gestrichelte Linie.
  - In `drive.csv` landen die Spalten `ml_offset`, `ml_curve`, `ml_ms`.
  - `analyze_drive.py` vergleicht ML und Detektor.
- **Fahren mit dem Modell:** zusätzlich `MODE=ml`. Erst nach ausgewertetem Schattenbetrieb. Das Testmodell ist **nicht** zum Fahren gedacht.
- Braucht das venv **`~/venv_ml`** (onnxruntime). `start_auto.sh` nimmt es automatisch, sobald `ML_MODEL` gesetzt ist.
  Neu anlegen: `python3 -m venv --system-site-packages ~/venv_ml && ~/venv_ml/bin/pip install onnxruntime`
  (nicht Teil von `setup_pi.sh`).
- Die `.onnx`-Dateien sind nicht in Git und nicht in diesem Backup (`models/*.onnx` in `.gitignore`); sie werden aus dem Training neu erzeugt.
- Tests: `ROS_DOMAIN_ID=77 ~/venv_ml/bin/python test_ml_shadow.py models/<modell>.onnx`

## Streckenprofil: erkunden, dann Rundenzeit lernen (seit 2026-12-05, Commit `3a8aaf6`)

Ohne Rad-Encoder/IMU keine echte Karte; das Auto merkt sich die Strecke als Lenkverlauf über die Runde
(100 Abschnitte ab der Start-Ziel-Linie, Code `track_profile.py`).

    TRACK=1 SPEED=0.13 ML_MODEL=models/lane_20261205_103332_hand.onnx MODE=ml ./start_auto.sh
    TRACK_FILE=tracks/track_<zeit>.json MODE=ml ML_MODEL=... ./start_auto.sh      # gespeichertes Profil weiterlernen
    TRACK=2 MODE=ml ML_MODEL=... ./start_auto.sh      # benanntes Profil tracks/track_2.json: beim 1. Mal erkunden, danach weiterlernen

1. **Erkundung**: fährt mit `SPEED` (langsam) `TRACK_LAPS` Runden (Standard 5, seit Commit `d6f6ac8`).
2. Jede Runde wird mit dem Median-Verlauf verglichen; Runden mit Korrelation < 0.6 oder stark abweichender Länge
   werden verworfen (Log z. B. «R3 -0.08 (verworfen)»), der Rest gemittelt. Mindestens 3 gute Runden, sonst wird
   weiter erkundet. Dann **Rennmodus** (Log: «RENNMODUS»). Bei Handfahrt (`MANUAL=1`) wird nur erkundet.
3. **Rennmodus**: Position = Weg seit der Linie (Gas über `track_thr0` = 0.115 mal Zeit), alle 0.5 s mit den
   letzten 3 s Lenkung abgeglichen. Gas = gelerntes Tempo der Stelle, mit Vorausschau (bremst vor Kurven).
4. Nach jeder Runde: Problemstellen und die 8 % davor −0.02 Gas, alle anderen +0.01 (Kurven) bis +0.015
   (Geraden), Grenzen `min_drive_speed` … `TRACK_VMAX` (0.30). Problem = Linie verloren, Hindernis, oder Lenkung
   an der Stelle um > 25 Prozentpunkte öfter am Anschlag als bei der Erkundung (seit Commit `96cc1fa`;
   vorher zählte jeder Anschlag, dadurch blieben enge Kurven ewig langsam). Vorausschau fest 4 % der Runde.
   Seit Commit `ee5b23d` zusätzlich nur, wenn dort mehr Gas als bei der Erkundung (+0.003); Schritte +0.008 / −0.01
   (Gas 0.13 → 0.138 halbierte die Rundenzeit: das Auto fährt knapp über der Anfahrschwelle), `track_thr0` 0.115.
5. **Streckenplan ansehen**: `python3 track_map.py` zeichnet das neueste Profil als `tracks/<name>.png`
   (Form aus der Lenkung rekonstruiert, nur ungefähr; blau = langsam, rot = schnell, gelb = Start-Ziel).
   Foxglove `/line/debug` ist farbig (`debug_color`) und zeigt «ERKUNDUNG» bzw. «RENNEN Pos … Gas …».
   Log pro Runde: Zeit, Bestzeit, Problemstellen, Gasbereich. Profil wird nach jeder Runde in `tracks/` gespeichert
   (nicht in Git, aber im Backup).

**Spurhalte-Wächter** (seit 2026-12-05): Kommt im untersten Bildstreifen (15 %) eine Linie nahe der Bildmitte,
fährt das Auto über sie → Gegenlenken bis 0.8 (`guard_gain`). Standard seit Commit `a50091e` immer (`lane_guard always`),
nur Erkundung: `ros2 param set /line_follower lane_guard explore`. Abkommen zählt im Profil als Problemstelle. Foxglove zeigt «WAECHTER +0.50», drive.csv Spalte `guard`.
Hat das Auto eine Linie ganz überquert, gilt es als ausserhalb: Der Wächter lenkt allein zurück zur Linie und
darüber (Mindestgas), Foxglove «AUSSERHALB -> zurueck». Ausserhalb 3 s ohne Linie: Auto hält («SPUR VERLOREN»);
von Hand zurück in die Spur stellen, dann fährt es selbst weiter.

Offline prüfen: `python3 test_track_profile.py logs/drive_A [logs/drive_B]` (Profil aus A, Ortung auf B).
Gemessen: Ortungsfehler im Mittel 2.1 % der Runde (ML-Fahrt), 3.4 % mit Profil aus der Handfahrt.
drive.csv: Spalten `track_pos` (Position 0..1) und `track_target` (Gas aus dem Profil).

- **Fremde Strecke, die das Modell nicht kennt** (seit 2026-12-11, Commit `362d008`): Erkundung mit dem klassischen
  Linienfolger, danach Rennen mit dem Modell:
  `SPEED=0.14 EXPLORE_MODE=rows ML_MODEL=models/lane_20261205_121217_mix.onnx MODE=ml TRACK=<name> ./start_auto.sh`.
  Parameter `explore_mode` ('' = wie `mode`). Das Debug-Bild zeigt die aktive Lenkung, z. B. «ERKUNDUNG Runde 2/5 (rows)».

## Foxglove und Tempo (2026-12-11)

- Foxglove: im Image-Panel **`/line/debug/compressed`** wählen (JPEG, ~14 KB pro Bild). Das rohe `/line/debug`
  (~300 KB, hängt übers WLAN stark hinterher) gibt es nur noch mit `-p debug_raw:=true`.
- Kein Bild in Foxglove: zuerst `logs/camera.log` prüfen. «No such device» = Kamera vom USB gefallen (Strom),
  `start_auto.sh` neu starten.
- Modelle aus Handfahrten (target hand/mix) bremsen nur nach der echten Lenkung, nicht nach ihrer «Kurve voraus»
  (die liegt fast immer bei ~0.9). Wieder einschalten: `ros2 param set /line_follower hand_curve_lookahead true`.
- Das Auto fährt knapp über der Anfahrschwelle: Mindestgas `min_drive_speed` 0.13 ist fast Kriechen, 0.14 schon
  deutlich schneller. Live ändern: `ros2 param set /line_follower min_drive_speed 0.14`, `curve_slowdown 0.4`.

## Gas-Obergrenzen (seit 2026-12-14, Commit `dd6b56b`)

- ESP32 (`esp32_auto.ino`): `MAX_THROTTLE = 0.35` (vorher 0.20). Der alte Wert kappte jedes Gas: Handfahrt (0.22) und
  Rennmodus (Profil bis `TRACK_VMAX` 0.30) kamen nie über 0.20.
- Handfahrt (Controller/Handy): Vollgas `HAND_MAX` = 0.30 (vorher 0.22), z. B. `HAND_MAX=0.25 CONTROLLER=1 ./start_auto.sh`.
- Achtung Rennmodus: Profile, die bis 0.30 gelernt haben, fahren jetzt wirklich so schnell. Vorsichtig mit `TRACK_VMAX=0.22` beginnen.
- `track_v_max` ist live änderbar: `ros2 param set /line_follower track_v_max 0.22` begrenzt das gelernte Gas sofort.
- Rennmodus steigert langsam: Tempo-Deckel startet beim Erkundungstempo, +0.01 pro saubere Runde (nie ausserhalb, Wächter < 0.8), sonst −0.01. Aus: `-p race_ramp_step:=0`.
- **16:9-Modelle** (Name endet auf `_169`, seit 2026-12-14): sehen das ganze Bild; der Pi stellt die Vorverarbeitung automatisch um. Training: `WIDE=1 ... bash ml_cycle.sh`.
- Hand-Modelle lenken zaghafter als der Mensch: `ML_GAIN=1.3` beim Start oder live `ros2 param set /line_follower ml_steer_gain 1.3`.
- ESP32 flashen (Stack gestoppt): `cp ~/auto/esp32_auto/esp32_auto.ino ~/esp32_auto/ && ~/bin/arduino-cli compile --fqbn esp32:esp32:esp32 ~/esp32_auto && ~/bin/arduino-cli upload -p /dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0 --fqbn esp32:esp32:esp32 ~/esp32_auto`

## Handfahrt mit Bluetooth-Controller (seit 2026-12-11)

**Am Pi (empfohlen, kein WLAN dazwischen):** `CONTROLLER=1 ./start_auto.sh` startet `gamepad_drive.py`.
Linker Stick = Lenkung, rechter Trigger = Gas (max. `HAND_MAX`, 0.22), Start/Options = freigeben, B/Kreis = sperren.
Belegung prüfen: `python3 gamepad_drive.py --test`. Andere Achsen: `-p steer_axis:=… -p gas_axis:=…`.

Einmalig am Pi (braucht sudo, Stand 2026-12-11 fehlte beides):

    sudo apt install bluez
    sudo usermod -aG input roboracer        # danach ab- und wieder anmelden (neue SSH-Sitzung)

Koppeln (Controller in den Kopplungsmodus, z. B. Xbox: Koppeltaste oben halten; PS: Share+PS halten):

    bluetoothctl
      power on
      agent on
      default-agent
      scan on                 # warten, bis der Controller mit Adresse XX:XX:... erscheint
      pair XX:XX:XX:XX:XX:XX
      trust XX:XX:XX:XX:XX:XX # verbindet sich künftig von selbst
      connect XX:XX:XX:XX:XX:XX
      quit

**Controller per Kabel am Handy oder Laptop** (z. B. 8BitDo Ultimate C 2.4G ohne Dongle – hat kein Bluetooth):
`MANUAL=1 ./start_auto.sh`, Seite `http://192.168.29.166:8080` öffnen, Controller anstecken, eine Taste drücken.
Die Statuszeile zeigt «Controller: …», wenn der Browser ihn erkennt. Stick = Lenkung, RT = Gas, Start/B = frei/gesperrt.
Mit Dongle am Pi: Dongle einstecken, `CONTROLLER=1` (meldet sich wie ein Xbox-Controller, Treiber xpad vorhanden).

**Am MacBook:** Controller in den macOS-Bluetooth-Einstellungen verbinden, einmalig
`~/roboracer-ml/.venv/bin/pip install pygame`; auf dem Pi `MANUAL=1 ./start_auto.sh`, auf dem Mac
`~/roboracer-ml/.venv/bin/python gamepad_mac.py` (Ordner ML/training). Schickt an hand_drive.py (`/cmd`, `/enable`).

## Handfahrt übers Handy (seit 2026-12-05, Commit `b6405eb`)

Für neue Strecken, auf denen der Linienfolger noch nicht zurechtkommt: per Hand fahren, die Fahrt wird
wie immer aufgezeichnet (jedes Kamerabild, `steer` = Lenkung vom Handy, `auto_steer` = was der Regler
gelenkt hätte, `manual` = 1).

    cd ~/auto && MANUAL=1 ./start_auto.sh            # Gas bei Vollausschlag: HAND_MAX=0.22 (Standard)

Handy im selben WLAN wie der Pi, Browser: `http://192.168.29.166:8080`. Linke Hälfte = Gas (hoch = mehr),
rechte Hälfte = Lenkung, loslassen = Gas 0 und Räder gerade. Am Laptop gehen auch die Pfeiltasten.
Danach wie gewohnt Enter im Terminal = Fahrt freigeben. Sicherungen: 0.3 s ohne Eingabe → Stopp,
Lidar-Stopp (30 cm) gilt auch bei Handfahrt. Code: `hand_drive.py` (Webserver, publiziert `/hand_cmd`),
Parameter `manual`, `manual_max`, `hand_timeout` in `line_follower.py`.

### Wächter als Lehrer (seit 2026-12-05, Commit `a769310`)

Mac: `TARGET=mix bash ML/training/ml_cycle.sh` (oder `train.py --target mix`): Handfahrten + autonome Fahrten mit
Spalte `guard`. Stellen, an denen der Wächter korrigiert hat, zählen dreifach; ausserhalb der Spur und 1.5 s davor
weggelassen. Vergleich zweier Modelle: `python compare_models.py <fahrt> alt.onnx neu.onnx`.
Aktuelles Modell: `ML_MODEL=models/lane_20261205_121217_mix.onnx MODE=ml` (an Wächter-Stellen Fehler 0.045 statt 0.212).

### Aus Handfahrten lernen (seit 2026-12-05)

Mac: `TARGET=hand bash ML/training/ml_cycle.sh` (oder `train.py --target hand`). Nimmt nur Fahrten mit
`manual=1`, lernt deine Lenkung (0.15 s vorausgemittelt) und die Kurve voraus (grösste |Lenkung| in 0.6 s).
Modell-JSON hat `target: hand`; dann lenkt der Linienfolger im `mode ml` direkt mit dem Modellwert:

    ML_MODEL=models/lane_20261205_103332_hand.onnx MODE=ml SPEED=0.14 ./start_auto.sh

Erstes Modell: Val-MAE Lenkung 0.170 (ohne Modell 0.451), 4.1 ms/Bild auf dem Pi. Die `.onnx` liegt nur
auf dem Pi und in `~/roboracer-ml/runs/20261205_103332/` auf dem Mac (nicht in Git).

## Fahrten aufzeichnen und auswerten

- **Backup der Fahrten (seit 2026-12-17):** `logs/` hier im Backup-Ordner = alle Fahrten OHNE Bilder (drive.csv, meta.json,
  Prozess-Logs, rundenzeiten.*; ~46 MB), wird von `backup_pi.sh` nachgeführt. Die Kamerabilder (~3 GB, 445 000 JPEGs) liegen
  NUR auf dem Pi (`~/auto/logs`, `~/auto/logs/archiv`); es gibt keine weitere Kopie (Entscheid 2026-12-17). Fürs Training holt
  `ml_cycle.sh` die Fahrten bei Bedarf wieder vom Pi (archivierte Fahrten nicht automatisch).

- **meta.json pro Fahrt** (seit 2026-12-17): Modus, Modell, alle Parameter, Live-Änderungen, Git-Stand, Rundenzeiten – im Fahrtordner neben drive.csv.

- **Alle Rundenzeiten** (für die Dokumentation): `cd ~/auto && python3 rundenzeiten.py` → `logs/rundenzeiten.csv` (jede Runde)
  und `logs/rundenzeiten.md` (Tabelle pro Fahrt). Fehlmessungen (Runde < halber Median der Fahrt) werden verworfen.
  Kopie in `ML/auswertungen/`.

Jede Fahrt wird automatisch aufgezeichnet (`record = True`): `~/auto/logs/drive_<datum_zeit>/drive.csv`
(eine Zeile pro Kamerabild) und seit 2026-12-05 **jedes** Bild klein als JPEG in `img/` (ca. 7.6 MB pro Minute;
`RECORD_EVERY=5 ./start_auto.sh` = nur jedes 5., wie früher). Die Bilder sind die Trainingsdaten fürs ML
(Lern-Kreislauf: `ML/training/ml_cycle.sh` auf dem Mac, siehe `ML/training/README.md`).

```bash
python3 ~/auto/analyze_drive.py --latest     # neueste Fahrt: Kennzahlen, Rundenzeiten, Einstellungsvorschläge
```

## Zugang

- SSH mit Schlüssel und (seit 2026-12-03) mit Passwort. Der Passwort-Login ist über
  `/etc/ssh/sshd_config.d/01-passwort-login.conf` freigeschaltet (Ubuntu/cloud-init schaltet ihn sonst ab).
  Abschalten: `sudo rm /etc/ssh/sshd_config.d/01-passwort-login.conf && sudo systemctl reload ssh`
- Foxglove: `ws://<pi-adresse>:8765`, Bild `/line/debug`.

## Neuinstallation Schritt für Schritt

1. **SD-Karte flashen** mit dem Raspberry Pi Imager:
   - Betriebssystem: *Other general-purpose OS → Ubuntu → Ubuntu Server 24.04 LTS (64-bit)*
   - Einstellungen: Hostname `roboracer`, Benutzer `roboracer`, WLAN eintragen, **SSH aktivieren**
2. Pi starten, etwa 2 Minuten warten, vom Mac aus verbinden:
   ```bash
   ssh roboracer@192.168.29.166
   ```
   (Die Adresse kann sich ändern. Sonst `ssh roboracer@roboracer.local` versuchen oder im Router nachsehen.)
3. **Backup auf den Pi kopieren** (auf dem Mac):
   ```bash
   cd "<OneDrive>/IIP1 RoboRacer - TM - Dokumente/Dokumente/backup"
   scp -r roboracer_backup roboracer@192.168.29.166:~/
   ```
4. **Installieren** (auf dem Pi, dauert 15–30 Minuten):
   ```bash
   cd ~/roboracer_backup && bash setup_pi.sh
   ```
   Mit `bash setup_pi.sh --flash` wird zusätzlich der ESP32 neu geflasht (nur nötig bei neuem ESP32).
5. **Neu starten:** `sudo reboot`
6. **Prüfen** (auf dem Pi):
   ```bash
   ls /dev/serial/by-path/ | grep -v usbv2     # zwei Einträge: xhci-hcd.0 (Lidar) und xhci-hcd.1 (ESP32)
   vcgencmd get_config usb_max_current_enable  # muss 1 sein
   cd ~/auto && ./start_auto.sh                # muss «Alles läuft» melden
   ```
7. **Test aufgebockt:** Enter drücken → Räder drehen; Hand 30 cm vor das Auto → Räder stoppen.

## Wenn etwas umgebaut wurde

- **Lidar gedreht oder neu montiert:** Stopp greift nicht oder meldet eine Seitenwand.
  → Handtest machen (vorne/links/rechts) und `front_angle_deg` + `self_mask` neu setzen.
- **Servo-Hebel neu aufgesteckt:** Räder stehen schräg.
  → `~/venv/bin/python3 ~/auto/trim_lenkung.py` (Stack vorher stoppen), Wert in `STEER_CENTER_US` eintragen und neu flashen.
- **USB umgesteckt:** `start_auto.sh` sucht Lidar und ESP32 automatisch. Diagnose: `python3 ~/auto/find_ports.py -v`;
  gefundene Pfade oben in `start_auto.sh` eintragen, dann entfällt die Suche.
- **Neuer Raum / anderer Boden:** Linienfarbe und Spiegelungen neu messen (Farbbereich in `color_line_mask`).

## Was das Setup-Skript im Einzelnen macht

1. Prüft Ubuntu 24.04 / aarch64
2. Trägt `noble-updates` als Paketquelle ein und aktualisiert das System
3. Richtet die ROS-2-Paketquelle ein
4. Installiert `ros-jazzy-ros-base`, `ros-jazzy-v4l2-camera`, `ros-jazzy-foxglove-bridge`,
   `python3-opencv`, `python3-serial`, `python3-venv`, `colcon`, `build-essential`, `cmake`, `v4l-utils`
5. Fügt den Benutzer zu den Gruppen `dialout` und `video` hinzu
6. Legt `~/venv` an mit `numpy 2.5.4`, `opencv-python-headless 5.0.0.93`, `pyserial 3.5`, `PyYAML 6.0.3`
7. Kopiert den Code nach `~/auto` und den Sketch nach `~/esp32_auto`
8. Klont den Lidar-Treiber auf Commit `bf668a8`, wendet den pthread-Patch an und baut ihn
9. Setzt `usb_max_current_enable=1` (config.txt) und den Kamera-Quirk `usbcore.quirks=046d:0893:k` (cmdline.txt)
10. Installiert `arduino-cli 1.6.0` mit ESP32-Boardpaket `2.0.17` und kompiliert den Sketch
