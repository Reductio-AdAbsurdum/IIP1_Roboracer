# Training Spur-Modell (MacBook) – Startpunkt

> **Stand:** Erster Stand dieses Ordners vom 3.12.2026, danach laufend erweitert (Handfahrten, mix, Fine-Tuning, 16:9, Auswahl einzelner Fahrten).
>
> **Getestet** (Windows-PC, CPU, 3.12.2026): kompletter Durchlauf mit den echten Aufzeichnungen vom Pi (Laden → Training → ONNX-Export → Vergleich ONNX Runtime ↔ PyTorch → `bench_onnx.py`). Ergebnisse siehe Abschnitt «Erster Testlauf».
> **Auf dem Pi gemessen** (3.12.): `bench_onnx.py` in `~/venv_ml`, siehe unten.
> **Nicht getestet:** auf dem MacBook (MPS), im laufenden Fahrbetrieb, auf der Strecke.

## Wozu

Das Modell lernt aus dem Kamerabild dieselben zwei Grössen, die heute der klassische `RowLaneDetector` auf dem Pi berechnet:

| Ausgang | Bereich | Bedeutung |
|---|---|---|
| `offset` | −1 … +1 | Spurmitte relativ zur Bildmitte (+ = rechts) |
| `curve` | 0 … 1 | Krümmung voraus (0 = gerade, 1 = scharfe Kurve) |

Später ersetzt es auf dem Pi nur den Detektor (`mode: ml`). PD-Regler, Kurvenbremse, Lidar-Stopp und Fahrtaufzeichnung bleiben unverändert. Hintergrund: `../ML_Umsetzungsvorschlag.md`.

## Dateien

| Datei | Was |
|---|---|
| `ml_preprocess.py` | Bildvorbereitung. **Wird identisch auf dem Pi benutzt.** Nur numpy + OpenCV. |
| `train.py` | Daten laden, Training (MPS/CPU), ONNX-Export, Vergleich, Plot |
| `bench_onnx.py` | Inferenzzeit und Ausgaben eines Modells messen (Mac oder Pi, ohne torch) |
| `fetch_data.sh` | Fahrtaufzeichnungen vom Pi auf den Mac holen (rsync) |
| `requirements.txt` | Python-Pakete für den Mac |
| `ml_cycle.sh` | **Lern-Kreislauf in einem Befehl** (siehe unten): auswerten → holen → trainieren → prüfen → auf den Pi |

## Lern-Kreislauf (seit 2026-12-05)

Pro Trainingsrunde auf dem Auto und dem Mac:

1. **Auf dem Pi fahren und aufzeichnen.** `start_auto.sh` speichert seit 2026-12-05 **jedes Bild** (`RECORD_EVERY=1`).
   Verschiedene Layouts, beide Fahrtrichtungen, unterschiedliches Licht. Ein Layout nur zum Testen zurückhalten.
2. **Auf dem Mac:** `cd ~/roboracer-ml/training && bash ml_cycle.sh`
   - wertet die letzte Fahrt auf dem Pi aus (Rundenzeiten, «ML vs. Detektor»)
   - holt neue Fahrten (`fetch_data.sh`)
   - trainiert (Apple-GPU, `--only-enabled`; Validierung = neueste Fahrt)
   - **Qualitätsprüfung:** Nur wenn der Fehler unter 70 % von «immer Mittelwert» liegt (`MAX_RATIO`), geht das Modell auf den Pi
   - kopiert es als `~/auto/models/lane_<datum_zeit>_<arch>.onnx/.json` auf den Pi
   - schreibt den Verlauf nach `~/roboracer-ml/modelle.csv` (Datenmenge, Fehler pro Modell)
   - Pi nicht erreichbar → trainiert trotzdem, legt das Modell in `~/roboracer-ml/models_ready/` bereit und überträgt es beim nächsten Lauf
3. **Auf dem Pi:** zuerst Schattenbetrieb `ML_MODEL=models/<name>.onnx ./start_auto.sh`, dann `python3 analyze_drive.py --latest`
   («ML vs. Detektor»). Erst wenn das passt: `ML_MODEL=models/<name>.onnx MODE=ml ./start_auto.sh`.

**Was das für die Rundenzeit bringt (ehrlich):** Das Modell ersetzt nur die *Erkennung* der Spur. Schneller werden die Runden,
wenn die Erkennung robuster ist (weniger «Linie verloren», kein Rausrutschen durch Fehlerkennung), weil dann `speed` und
`min_drive_speed` höher gehen. Den direkten Gewinn an Rundenzeit bringt das Abstimmen von Tempo und Regler anhand der
gemessenen Rundenzeiten (ML-Vorschlag Stufe 4.1). Beides vergleicht man mit `analyze_drive.py` (Rundenzeiten pro Fahrt).

## Einrichten (einmal, MacBook)

```bash
mkdir -p ~/roboracer-ml && cd ~/roboracer-ml
python3 -m venv .venv && source .venv/bin/activate
pip install -r "<OneDrive>/ML/training/requirements.txt"
python -c "import torch; print(torch.backends.mps.is_available())"    # muss True sein
```

Den Ordner `training/` am besten nach `~/roboracer-ml/` kopieren und dort arbeiten. Grund: Die Trainingsläufe (`runs/`) und Daten gehören nicht in den OneDrive.

## Ablauf

```bash
cd ~/roboracer-ml/training && source ../.venv/bin/activate
bash fetch_data.sh                                   # -> ~/roboracer-ml/data/drive_*
python train.py --data ~/roboracer-ml/data --only-enabled    # MobileNetV3-Small, ImageNet-vortrainiert
python train.py --data ~/roboracer-ml/data --arch small    # kleines eigenes CNN zum Vergleich
python bench_onnx.py runs/<zeit>/model.onnx ~/roboracer-ml/data/drive_*/img/000004.jpg
```

Ausgabe je Lauf in `runs/<zeit>/`:
- `model.onnx` – das Modell
- `model.json` – Kenndaten: Vorbereitung, Fahrten, Fehler
- `best.pt` – PyTorch-Gewichte
- `val_plot.png` – Modell gegen Label in der Validierungsfahrt
- `log.txt`

### Worauf achten

- **Validierung nach Fahrten:** Standard ist die jüngste Fahrt. Mit `--val-drives drive_…` wählbar. Ideal ist eine Fahrt auf einem Layout, das im Training nicht vorkommt.
- **Vergleichswert «immer Mittelwert»:** `train.py` gibt aus, wie gut man ohne Modell wäre. Liegt das Modell nicht deutlich darunter, hat es nichts gelernt.
- **Labels kommen vom Detektor** und enthalten dessen Fehler. Bilder ohne Detektor-Ergebnis werden übersprungen; ihre Anzahl wird ausgegeben. Korrekturen trägt man in `data/corrections.csv` ein (Spalten `drive,image,offset,curve`). Sie überschreiben bzw. ergänzen die Labels. Ein Klick-Tool dafür gibt es noch nicht.
- **Mehr und bessere Daten:** Auf dem Pi wird seit 2026-12-05 jedes Bild gespeichert (`RECORD_EVERY=1` in `start_auto.sh`). Auf mehreren Layouts, Böden und bei verschiedenem Licht fahren. Achtung: Auf dem rötlichen Steinboden der Eingangshalle wird das blaue Band nicht erkannt.
- **Wer `ml_preprocess.py` ändert**, erhöht `PREPROCESS_VERSION` und trainiert neu. `bench_onnx.py` (und später der Pi) verweigern Modelle mit anderer Version.

## Testlauf MacBook M4 Pro (MPS), 3.12.2026

Eingerichtet genau nach «Einrichten» oben, mit `uv` statt pip:
`~/roboracer-ml/.venv` (Python 3.12 Homebrew, torch 2.15.0, torchvision 0.29.2, onnxruntime 1.32.0, OpenCV 5.1, numpy 2.5.5),
Skripte nach `~/roboracer-ml/training/`, Daten mit `fetch_data.sh` nach `~/roboracer-ml/data/`. **MPS verfügbar: ja.**
Dieselben zwei Fahrten wie unten.

| Lauf | Bilder Train / Val | Val-MAE `offset` | Val-MAE `curve` | ONNX ↔ PyTorch | Dauer Training | Zeit/Bild (Mac-CPU, ONNX) |
|---|---|---|---|---|---|---|
| MobileNetV3-Small, vortrainiert | 274 / 250 | **0,193** (ohne Modell: 0,298) | 0,212 (0,316) | 3·10⁻⁷ ✓ | 44 s (30 Epochen) | 0,8 ms (1,6 ms inkl. Vorbereitung) |
| Kleines CNN | 274 / 250 | 0,200 (0,298) | 0,199 (0,316) | 3·10⁻⁸ ✓ | ~30 s | 0,1 ms |
| MobileNet, `--only-enabled` | 238 / 149 | **0,134** (ohne Modell: 0,355) | 0,208 (0,370) | 5·10⁻⁷ ✓ | ~40 s | 0,8 ms |

- Ergebnisse praktisch gleich wie auf dem Windows-PC (kleine Abweichungen durch Zufall/MPS). Die Kette läuft auf dem Mac.
- Plot und Kenndaten: `ergebnisse/2026-12-03_mac_*`.
- Beobachtung im Plot: Bei «Gerade» schätzt das Modell `curve` ≈ 0,4, der Detektor ≈ 0,1. Bei so wenig Daten kein Grund zur Sorge; mit mehr Geraden-Bildern prüfen.
- Trainingsläufe liegen nur lokal in `~/roboracer-ml/training/runs/` (nicht im OneDrive, wie oben empfohlen).

## Erster Testlauf (Windows-PC, CPU, 3.12.2026)

**Daten:** zwei Fahrten vom 3.12. (`drive_20261203_141606` = Training, `drive_20261203_142059` = Validierung). Gespeichert war nur jedes 5. Bild, also 648 Bilder; 124 davon ohne Detektor-Ergebnis. (`drive_20261203_153236` war keine Fahrt, sondern eine Testaufzeichnung; sie ist auf dem Pi gelöscht. Falls schon kopiert, bitte auch in `data/` löschen.) torch 2.15 CPU, onnxruntime 1.32.

| Lauf | Bilder Train / Val | Val-MAE `offset` | Val-MAE `curve` | ONNX ↔ PyTorch | Zeit/Bild (PC-CPU) |
|---|---|---|---|---|---|
| MobileNetV3-Small, vortrainiert (1,0 Mio. Param.) | 274 / 250 | **0,188** (ohne Modell: 0,298) | 0,208 (0,316) | 5·10⁻⁷ ✓ | 3,2 ms |
| Kleines CNN (0,12 Mio. Param.) | 274 / 250 | 0,202 (0,298) | 0,224 (0,316) | 1·10⁻⁷ ✓ | 1,1 ms |
| MobileNet, `--only-enabled` | 238 / 149 | **0,137** (ohne Modell: 0,355) | 0,228 (0,370) | 6·10⁻⁸ ✓ | 2,7 ms |

**Lesart:**
- Die Kette funktioniert von Anfang bis Ende, und das Modell lernt etwas: Der Fehler liegt klar unter dem Vergleichswert ohne Modell.
- Ein fahrtaugliches Modell ist das nicht: Die Bilder stammen von einer Strecke und einem Boden, und es sind viel zu wenige.
- Im Plot (`beispiel_val_plot_2026-12-03.png`) folgt das Modell dem Detektor beim Fahren gut. Die starken Sprünge im Label macht es nicht mit, z. B. `offset` −1 bei Bild 175–185 und das Zappeln, solange das Auto steht. Das sind vermutlich **Fehler des Detektors**, nicht des Modells. Genau diese Stellen gehören in `corrections.csv`.
- Empfehlung: **`--only-enabled`** benutzen. Standbilder vor dem Start bringen nichts und haben unruhige Labels.
- **Zeit auf dem Pi 5** (gemessen 3.12., `~/venv_ml`, onnxruntime 1.32, 2 Threads, 320×240-Bild inkl. Vorbereitung, ohne laufenden Stack):
  - MobileNet **4,0 ms**
  - kleines CNN **1,6 ms**

  Bei 30 Bildern/s stehen 33 ms zur Verfügung. Beide passen also locker, MobileNet ist als Standard ok. Mit laufendem Stack (Kamera, Lidar, ROS) neu messen.
- **Pi und PC liefern dieselben Werte** für dieselben Bilder (auf 3 Nachkommastellen), obwohl auf dem Pi OpenCV 4.6 und auf dem PC 5.1 läuft. Die Vorbereitung ist also konsistent.
- Hinweis: torch ≥ 2.9 meldet beim Export eine DeprecationWarning (alter TorchScript-Exporter). Die Warnung ist harmlos; der Export wird gegen ONNX Runtime geprüft.

## Nächste Schritte

1. Auf dem Mac einrichten und den Testlauf wiederholen (MPS).
2. Mehr Fahrten mit `record_image_every=1` aufnehmen.
3. ✅ Auf dem Pi: `~/venv_ml` mit `onnxruntime` steht, Zeit gemessen (3.12.). Wiederholen mit `~/venv_ml/bin/python bench_onnx.py model.onnx`. `ml_preprocess.py` muss danebenliegen.
4. ✅ `MLDetector` und `mode ml` sind im Linienfolger eingebaut (3.12., Pi `~/auto`, siehe `models/README.md` dort).
   - Ein neues Modell kommt so auf den Pi: `runs/<zeit>/model.onnx` und `model.json` unter gleichem Namen nach `~/auto/models/` kopieren, z. B. `scp model.onnx roboracer:auto/models/lane_<datum>.onnx` (die `.json` genauso).
   - Schattenbetrieb: `ML_MODEL=models/lane_<datum>.onnx ./start_auto.sh`, danach `python3 analyze_drive.py --latest`.
5. Schattenbetrieb auf dem echten Auto fahren und auswerten, erst dann `MODE=ml`.
