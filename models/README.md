# Modelle für den Linienfolger (`ml_model`)

Hier liegen die ONNX-Spurmodelle (`*.onnx`) mit ihren Kenndaten (`*.json`).
Die `.onnx`-Dateien sind nicht in Git: Sie sind binär und lassen sich aus dem Training neu erzeugen.
Trainiert wird auf dem MacBook, siehe `ML/training/` im Teams-OneDrive.

| Datei | Was |
|---|---|
| `test_mobilenet_2026-12-03.onnx/.json` | **Nur zum Testen** der Technik. MobileNetV3-Small, trainiert auf 238 Bildern einer einzigen Fahrt (`--only-enabled`), Val-MAE `offset` 0,137. **Nicht zum Fahren.** |

Schattenbetrieb (Modell rechnet mit, der klassische Detektor fährt):
```bash
ML_MODEL=models/test_mobilenet_2026-12-03.onnx ./start_auto.sh
python3 analyze_drive.py --latest        # Abschnitt «ML vs. Detektor»
```
Im Foxglove-Bild `/line/debug` erscheint die Spurmitte des Modells als orange gestrichelte Linie, dazu oben die Zeile «ML …».

Neues Modell vom Mac übernehmen: `model.onnx` und `model.json` aus `runs/<zeit>/` mit gleichem Namen hierher kopieren
(z. B. `lane_2026-12-10.onnx` + `lane_2026-12-10.json`). `ml_preprocess.py` muss dieselbe `PREPROCESS_VERSION` haben wie im JSON.
