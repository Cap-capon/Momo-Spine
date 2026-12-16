#!/bin/bash
# Doppelklick: holt vom Pi den Bericht, warum das Rückenmark nicht startet. Liest nur, ändert und startet nichts.
cd "$(dirname "$0")" || exit 1
Z="$HOME/Unreal/Momo_Videos/roh/pi_bericht_$(date +%H%M%S).txt"; mkdir -p "$(dirname "$Z")"
echo "Bericht vom Pi holen. Es wird nur gelesen. Passwort des Pi:"
ssh momo@momo-pi.local 'J="journalctl --no-pager -o short-iso"; sudo -n true 2>/dev/null && J="sudo -n $J"
echo "== Zustand"; systemctl status momo-rueckenmark --no-pager -l | head -25
echo "== Rückenmark, letzte 150 Zeilen"; $J -u momo-rueckenmark -n 150
echo "== Rückenmark seit dem Einschalten, erste 60 Zeilen"; $J -b -u momo-rueckenmark | head -60
echo "== Kern"; $J -b -k | grep -iE "i2c|tty|usb|voltage|error" | tail -30
echo "== Anschlüsse"; ls -l /dev/i2c* /dev/serial* /dev/ttyACM* /dev/ttyUSB* /dev/serial/by-id 2>&1
echo "== Prozess"; ps -eo pid,etime,stat,wchan:30,args | grep -E "rueckenmark|stromlos" | grep -v grep
echo "== Sicherungen"; ls -d ~/momo/sicherung_*' > "$Z" 2>&1 && echo "Fertig, danke." || echo "Nicht geklappt, steht im Bericht."
read -rp "Fenster kann zu. "
