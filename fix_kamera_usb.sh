#!/usr/bin/env bash
# Schaltet den USB-3-Stromsparmodus (LPM) nur für die Logitech StreamCam (046d:0893) ab.
# Grund: Am Pi 5 meldet sich die Kamera beim Start des Bildstroms vom USB ab
#        ("Could not enable U1 link state", "Failed to resubmit video URB").
# Aufruf auf dem Pi:  sudo bash ~/auto/fix_kamera_usb.sh
set -e
QUIRK="046d:0893:k"
CMDLINE=/boot/firmware/cmdline.txt

# 1) Sofort wirksam (ohne Neustart)
echo "$QUIRK" > /sys/module/usbcore/parameters/quirks
echo "Quirk aktiv: $(cat /sys/module/usbcore/parameters/quirks)"

# 2) Dauerhaft: an die (einzeilige) cmdline.txt anhängen, vorher Sicherung
if grep -q "usbcore.quirks=" "$CMDLINE"; then
  echo "In $CMDLINE steht schon ein usbcore.quirks-Eintrag, bitte von Hand prüfen:"
  grep -o "usbcore.quirks=[^ ]*" "$CMDLINE"
else
  cp "$CMDLINE" "$CMDLINE.bak"
  sed -i "1 s/\$/ usbcore.quirks=$QUIRK/" "$CMDLINE"
  echo "Eingetragen in $CMDLINE (Sicherung: $CMDLINE.bak)"
fi

# 3) Kamera neu anmelden, damit der Quirk greift
for d in /sys/bus/usb/devices/*; do
  if [ "$(cat "$d/idVendor" 2>/dev/null):$(cat "$d/idProduct" 2>/dev/null)" = "046d:0893" ]; then
    echo 0 > "$d/authorized"; sleep 1; echo 1 > "$d/authorized"
    echo "Kamera neu angemeldet: $(basename "$d")"
  fi
done
sleep 2
ls -l /dev/v4l/by-id/
