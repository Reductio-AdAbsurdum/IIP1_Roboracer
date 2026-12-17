#!/usr/bin/env bash
# Ein Lern-Durchlauf für den Roboracer (auf dem MacBook ausführen):
#   1. letzte Fahrt auf dem Pi auswerten (Rundenzeiten, ML vs. Detektor)
#   2. neue Fahrten vom Pi holen
#   3. Modell trainieren (Apple-GPU), geprüft auf der neuesten Fahrt
#   4. Qualitätsprüfung: nur ein klar besseres Modell geht auf den Pi
#   5. Modell nach ~/auto/models/ auf dem Pi kopieren
#   6. Verlauf in ~/roboracer-ml/modelle.csv
#
# Aufruf:   bash ml_cycle.sh
#           ARCH=small bash ml_cycle.sh            # kleines CNN statt MobileNet
#           OFFLINE=1 bash ml_cycle.sh             # ohne Pi: nur mit vorhandenen Daten trainieren
#           EPOCHS=40 MAX_RATIO=0.6 bash ml_cycle.sh
#           TARGET=hand bash ml_cycle.sh           # aus Handfahrten (MANUAL=1) deine Lenkung lernen
#           ONLY_DRIVE=drive_20261211_143549 TARGET=hand bash ml_cycle.sh   # nur auf dieser einen Fahrt trainieren
#           ONLY_DRIVE="drive_A drive_B" TARGET=mix bash ml_cycle.sh        # Handfahrt + autonome Fahrt (Wächter-Korrekturen)
#           INIT_FROM=~/roboracer-ml/runs/<zeit> EPOCHS=20 ... bash ml_cycle.sh # Fine-Tuning eines früheren Modells (LR=3e-4)
# Danach auf dem Pi:  ML_MODEL=models/<name>.onnx ./start_auto.sh          (Schattenbetrieb)
#                     ML_MODEL=models/<name>.onnx MODE=ml ./start_auto.sh  (Modell fährt)
#
set -euo pipefail

PI="${PI:-roboracer@192.168.29.166}"
ML="${ML:-$HOME/roboracer-ml}"
ARCH="${ARCH:-mobilenet}"
EPOCHS="${EPOCHS:-30}"
MAX_RATIO="${MAX_RATIO:-0.7}"      # Modellfehler muss < MAX_RATIO x Fehler «immer Mittelwert» sein
OFFLINE="${OFFLINE:-0}"
TARGET="${TARGET:-detector}"        # detector = Detektor-Werte lernen, hand = Lenkung aus Handfahrten
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$ML/.venv/bin/python"
DATA="$ML/data"
SSH=(ssh -o ConnectTimeout=8 "$PI")

[ -x "$PY" ] || { echo "Python-Umgebung fehlt: $PY (siehe README «Einrichten»)"; exit 1; }
mkdir -p "$DATA"

if [ "$OFFLINE" != 1 ] && ! "${SSH[@]}" true 2>/dev/null; then
  echo "!! Pi ($PI) nicht erreichbar -> arbeite offline mit den vorhandenen Daten."
  OFFLINE=1
fi

if [ "$OFFLINE" != 1 ]; then
  echo "== 1. Letzte Fahrt auf dem Pi"
  "${SSH[@]}" 'cd ~/auto && python3 analyze_drive.py --latest 2>&1 | grep -iE "Fahrt:|Runde|Bestzeit|Mittel|ML vs|ML |Linie verloren|Gerade|Kurve:|GEDROSSELT|cpu" | head -25' || true
  echo
  echo "== 2. Neue Fahrten holen"
  bash "$HERE/fetch_data.sh" "$DATA" | tail -12
fi

TRAIN_DATA="$DATA"
if [ -n "${ONLY_DRIVE:-}" ]; then
  # Nur diese Fahrt: eigener Ordner mit Verweis darauf (Validierung = letzte 20 % der Fahrt)
  # mehrere Fahrten mit Leerzeichen: ONLY_DRIVE="drive_A drive_B"
  TRAIN_DATA="$ML/data_only"
  rm -rf "$TRAIN_DATA"; mkdir -p "$TRAIN_DATA"
  for d in $ONLY_DRIVE; do
    [ -d "$DATA/$d" ] || { echo "Fahrt $d nicht in $DATA"; exit 1; }
    ln -s "$DATA/$d" "$TRAIN_DATA/$d"
  done
  echo "Nur Fahrt(en): $ONLY_DRIVE"
fi

echo
echo "== 3. Training ($ARCH, $EPOCHS Epochen, Ziel $TARGET)"
cd "$HERE"
EXTRA=()
# Fine-Tuning: INIT_FROM=<runs-Ordner oder best.pt>, kleinere Lernrate (Standard 3e-4)
# WIDE=1: volles 16:9-Bild (preprocess_version 2)
[ "${WIDE:-0}" = 1 ] && EXTRA+=(--wide)
[ "${VAL_ALL:-0}" = 1 ] && EXTRA+=(--val-tail-all)   # von jeder Fahrt die letzten 20 % prüfen
# TRAIN_ARGS="--auto-every 1 --guard-weight 5": weitere train.py-Optionen (z. B. neue Strecke stärker gewichten)
[ -n "${TRAIN_ARGS:-}" ] && read -r -a _TA <<< "$TRAIN_ARGS" && EXTRA+=("${_TA[@]}")
if [ -n "${INIT_FROM:-}" ]; then EXTRA+=(--init-from "$INIT_FROM" --lr "${LR:-3e-4}"); elif [ -n "${LR:-}" ]; then EXTRA+=(--lr "$LR"); fi
"$PY" train.py --data "$TRAIN_DATA" --only-enabled --target "$TARGET" --arch "$ARCH" --epochs "$EPOCHS" --out "$ML/runs" "${EXTRA[@]}" 2>&1 \
  | grep -vE "Warning|warn\(|^ *torch.onnx.export|%" | grep -E "Val-MAE drive|Fine-Tuning|Bilder|Handfahrten|Training:|Validierung:|Gerät|Vergleich|Bestes|ONNX:|Fertig|Zu wenige|Error|error" || true
RUN="$(ls -td "$ML"/runs/*/ 2>/dev/null | head -1)"
RUN="${RUN%/}"
[ -f "$RUN/model.onnx" ] && [ -f "$RUN/model.json" ] || { echo "Training ohne Ergebnis (siehe $RUN/log.txt)"; exit 1; }

echo
echo "== 4. Qualitätsprüfung"
read -r MAE BASE NTRAIN NVAL VALD < <("$PY" - "$RUN/model.json" <<'PYEOF'
import json, sys
m = json.load(open(sys.argv[1]))
print(f"{m['val_mae']['offset']:.4f} {m['baseline_mae']['offset']:.4f} {m['n_train']} {m['n_val']} {','.join(m['val_drives'])}")
PYEOF
)
RATIO="$("$PY" -c "print(f'{$MAE/$BASE:.2f}')")"
echo "Val-MAE offset $MAE  (ohne Modell $BASE, Verhältnis $RATIO, Grenze $MAX_RATIO)  Train $NTRAIN / Val $NVAL Bilder"
NAME="lane_$(date +%Y%m%d_%H%M%S)_$ARCH$([ "${WIDE:-0}" = 1 ] && echo _169)"
OK="$("$PY" -c "print(1 if $MAE < $MAX_RATIO * $BASE else 0)")"

HIST="$ML/modelle.csv"
[ -f "$HIST" ] || echo "datum,name,arch,n_train,n_val,val_drives,val_mae_offset,baseline_offset,verhaeltnis,auf_pi" > "$HIST"

if [ "$OK" != 1 ]; then
  echo "!! Modell ist nicht klar besser als «immer Mittelwert» -> NICHT auf den Pi kopiert."
  echo "   Mehr Fahrten aufnehmen (verschiedene Strecken/Böden) und erneut versuchen."
  echo "$(date '+%F %H:%M'),$NAME,$ARCH,$NTRAIN,$NVAL,$VALD,$MAE,$BASE,$RATIO,nein (zu schwach)" >> "$HIST"
  exit 2
fi

if [ "$OFFLINE" = 1 ]; then
  mkdir -p "$ML/models_ready"
  cp "$RUN/model.onnx" "$ML/models_ready/$NAME.onnx"; cp "$RUN/model.json" "$ML/models_ready/$NAME.json"
  echo "Offline: Modell liegt bereit in $ML/models_ready/$NAME.onnx (beim nächsten Lauf mit Pi übertragen:"
  echo "  scp $ML/models_ready/$NAME.* $PI:auto/models/ )"
  echo "$(date '+%F %H:%M'),$NAME,$ARCH,$NTRAIN,$NVAL,$VALD,$MAE,$BASE,$RATIO,bereit (offline)" >> "$HIST"
  exit 0
fi

echo
echo "== 5. Modell auf den Pi"
scp -q "$RUN/model.onnx" "$PI:auto/models/$NAME.onnx"
scp -q "$RUN/model.json" "$PI:auto/models/$NAME.json"
# noch offline bereitgelegte Modelle mitnehmen
if ls "$ML"/models_ready/*.onnx >/dev/null 2>&1; then
  scp -q "$ML"/models_ready/* "$PI:auto/models/" && rm -f "$ML"/models_ready/*
fi
"${SSH[@]}" "ls -la ~/auto/models/$NAME.onnx ~/auto/models/$NAME.json"
echo "$(date '+%F %H:%M'),$NAME,$ARCH,$NTRAIN,$NVAL,$VALD,$MAE,$BASE,$RATIO,ja" >> "$HIST"

echo
echo "== 6. Verlauf ($HIST)"
column -s, -t < "$HIST" | tail -8
echo
echo "Fertig. Auf dem Pi (Auto aufgebockt bzw. auf der Strecke):"
echo "  cd ~/auto && ML_MODEL=models/$NAME.onnx ./start_auto.sh            # Schattenbetrieb: vergleicht nur"
echo "  cd ~/auto && ML_MODEL=models/$NAME.onnx MODE=ml ./start_auto.sh    # Modell fährt (erst nach gutem Schattenbetrieb)"
