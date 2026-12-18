#!/bin/bash
# Doppelklick: liest auf dem Pi rund eine Minute den Lagesensor aus. Ändert nichts, Momo läuft weiter. Ergebnis bleibt auf dem Mac.
cd "$(dirname "$0")" || exit 1
mkdir -p "$HOME/Momo_Berichte"
clear; echo; echo " MOMO  Lagesensor messen"; echo; echo " Momo still stehen lassen. Es wird nichts geändert."; echo
ZIEL="$HOME/Momo_Berichte/sensor_messung_$(date +%Y-%m-%d_%H%M%S).json"
if ssh -q -o ConnectTimeout=10 momo@momo-pi.local "python3 -" < sensor_messung.py > "$ZIEL" && [ -s "$ZIEL" ]; then echo; echo " ✓ Fertig. Ergebnis: $ZIEL"
else rm -f "$ZIEL"; echo; echo " ✗ Hat nicht geklappt. Es wurde nichts geändert."; fi
echo; read -rp " Fenster kann zu. "
