#!/bin/bash
# Doppelklick: Rückenmark-Update mit Mitschnitt fürs Video (rueckenmark_zeigen.sh). Der Mitschnitt bleibt auf dem Mac.
cd "$(dirname "$0")" || exit 1
printf '\e[8;34;100t'; clear
mkdir -p "$HOME/Unreal/Momo_Videos/roh"
python3 ../werkzeug/video/terminal_mitschnitt.py "$HOME/Unreal/Momo_Videos/roh/terminal_rueckenmark_$(date +%H%M%S).cast" bash ./rueckenmark_zeigen.sh momo-pi.local
echo; read -rp "Fenster kann zu. "
