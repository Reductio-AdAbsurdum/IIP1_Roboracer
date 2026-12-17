#!/usr/bin/env bash
# Holt alle Fahrtaufzeichnungen (logs/drive_*) vom Pi auf den Mac. Schon vorhandene werden übersprungen.
# Aufruf:  bash fetch_data.sh [ziel]          (Standard-Ziel: ~/roboracer-ml/data)
#          PI=roboracer@192.168.29.166 bash fetch_data.sh
set -euo pipefail
PI="${PI:-roboracer@192.168.29.166}"
DEST="${1:-$HOME/roboracer-ml/data}"
mkdir -p "$DEST"
# Nur die Fahrtordner, nicht die Prozess-Logs (*.log). Einfache Muster, damit auch das rsync von macOS klappt.
# logs/archiv/ (ältere Fahrten, seit 2026-12-11 aussortiert) nicht holen; auf dem Mac liegen sie in data_archiv/
rsync -av --ignore-existing --exclude='*.log' --exclude='archiv/' --exclude='rundenzeiten.*' "$PI:auto/logs/" "$DEST/"
echo
echo "Fahrten in $DEST:"
for d in "$DEST"/drive_*; do
  [ -f "$d/drive.csv" ] && echo "  $(basename "$d"): $(($(wc -l < "$d/drive.csv") - 1)) Zeilen, $(ls "$d/img" 2>/dev/null | wc -l | tr -d ' ') Bilder"
done
