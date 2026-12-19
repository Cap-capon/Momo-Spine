#!/bin/bash
# Doppelklick: hält das Rückenmark kurz an, liest die Werte der zehn Bein-Servos und startet es wieder. Schreibt nichts in die Servos.
cd "$(dirname "$0")" || exit 1
mkdir -p "$HOME/Momo_Berichte"
PI="${1:-momo@momo-pi.local}"; DIENST=momo-rueckenmark
clear; echo; echo " MOMO  Servo-Werte lesen"; echo
echo " Es wird nichts geändert. Die Beine werden dabei stromlos, Momo muss im Ständer hängen."; echo
read -rp " Hängt Momo im Ständer? Dann Eingabetaste. "
DOSE="$(mktemp -d)/s"; trap 'ssh -q -o ControlPath="$DOSE" -O exit "$PI" 2>/dev/null' EXIT
pi() { ssh -q -o ConnectTimeout=10 -o ControlMaster=auto -o ControlPath="$DOSE" -o ControlPersist=120 "$PI" "$@"; }
ende() { echo; echo " ✗ $1"; echo; read -rp " Fenster kann zu. "; exit 1; }
pi true || ende "Keine Verbindung zum Pi. Es wurde nichts geändert."
PW=""
if ! pi 'sudo -n true 2>/dev/null'; then read -rsp " Passwort des Pi noch einmal: " PW; echo; printf '%s\n' "$PW" | pi "sudo -S -p '' -k true" 2>/dev/null || ende "Passwort stimmt nicht. Es wurde nichts geändert."; fi
wurzel() { if [ -n "$PW" ]; then printf '%s\n' "$PW" | pi "sudo -S -p '' $1" 2>/dev/null; else pi "sudo -n $1"; fi; }
ZIEL="$HOME/Momo_Berichte/servo_register_$(date +%Y-%m-%d_%H%M%S).json"; GUT=0
# Der Pi startet das Rückenmark nach 60 s auch dann wieder, wenn dieses Fenster zugeht oder das WLAN abreißt.
wurzel "systemd-run --quiet --collect --on-active=60 systemctl start $DIENST" || ende "Absicherung ließ sich nicht einrichten. Es wurde nichts geändert."
wurzel "systemctl stop $DIENST" && pi '/home/momo/duck-venv/bin/python -' < servo_register_lesen.py > "$ZIEL" && GUT=1
wurzel "systemctl start $DIENST"; [ "$(pi "systemctl is-active $DIENST")" = active ] && echo " ✓ Rückenmark läuft wieder." || echo " ✗ Rückenmark startet nicht. Bitte Momo aus- und wieder einschalten."
if [ "$GUT" = 1 ]; then echo " ✓ Fertig. Ergebnis: $ZIEL"; else echo " ✗ Nicht alle Servos haben geantwortet."; [ -s "$ZIEL" ] || rm -f "$ZIEL"; fi
echo; read -rp " Fenster kann zu. "
