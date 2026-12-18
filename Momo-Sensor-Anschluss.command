#!/bin/bash
# Doppelklick: Der Pi wartet danach auf den Lagesensor (sensor_anschluss.py). Sichert vorher, startet den Pi neu, prüft und misst nach.
# Findet der Pi den Sensor danach nicht, stellt das Skript den alten Stand selbst wieder her.   Zurück: … Momo-Sensor-Anschluss.command zurueck
set -uo pipefail
cd "$(dirname "$0")" || exit 1
mkdir -p "$HOME/Momo_Berichte"
ZIEL="${MOMO_PI:-momo@momo-pi.local}"; TUN="${1:-an}"; STECK="$HOME/.ssh/momo-sensor-$$"
SSH_OPT=(-o ControlMaster=auto -o "ControlPath=$STECK" -o ControlPersist=900 -o ConnectTimeout=10)
pi() { command ssh -q "${SSH_OPT[@]}" "$ZIEL" "$@"; }
trap 'command ssh -q "${SSH_OPT[@]}" -O exit "$ZIEL" 2>/dev/null || true' EXIT
ende() { echo; echo " ✗ $1"; echo; read -rp " Fenster kann zu. "; exit 1; }
wurzel() { if [ -n "$PW" ]; then printf '%s\n' "$PW" | pi "sudo -S -p '' $1"; else pi "sudo -n $1"; fi; }
neustart() {   # startet den Pi neu und meldet sich wieder an
  local alt; alt="$(pi 'cat /proc/sys/kernel/random/boot_id')"
  wurzel "systemctl reboot" >/dev/null 2>&1; command ssh -q "${SSH_OPT[@]}" -O exit "$ZIEL" 2>/dev/null
  echo " Pi startet neu, das dauert etwa eine Minute …"; sleep "${WARTEN:-30}"
  for _ in $(seq 40); do nc -z -G 3 "${ZIEL#*@}" 22 >/dev/null 2>&1 && break; sleep 3; done
  echo " Pi ist wieder da. Bitte das Passwort noch einmal eingeben."
  for _ in 1 2 3; do sleep "${PAUSE:-5}"; [ "$(pi 'cat /proc/sys/kernel/random/boot_id')" != "$alt" ] && pi true && return 0; done
  return 1
}
clear; echo; echo " MOMO  Anschluss des Lagesensors"; echo
echo " Momo auf den Ständer stellen oder festhalten: Beim Neustart werden die Beine stromlos."; echo
read -rp " Steht er sicher? Eingabetaste. "
pi true || ende "Keine Verbindung zum Pi. Nichts geändert."
PW=""
if ! pi 'sudo -n true 2>/dev/null'; then           # Passwort nur im Speicher dieses Skripts, geht über die Standardeingabe an sudo
  read -rsp " Der Pi will es noch einmal: " PW; echo; wurzel "true" 2>/dev/null || ende "Passwort stimmt nicht. Nichts geändert."
fi
command scp -q "${SSH_OPT[@]}" sensor_anschluss.py "$ZIEL:momo/sensor_anschluss.py" || ende "Kopieren abgebrochen. Nichts geändert."
PFAD=/home/momo/momo/sensor_anschluss.py
if [ "$TUN" = zurueck ]; then
  wurzel "python3 $PFAD zurueck" || ende "Nichts geändert."
  neustart || ende "Der Pi antwortet noch nicht. Der alte Stand ist eingetragen."
  echo; echo " ✓ Alter Stand ist zurück."; read -rp " Fenster kann zu. "; exit 0
fi
A="$(wurzel "python3 $PFAD an" 2>&1)"
case "$A" in *neu*) neustart || ende "Der Pi antwortet noch nicht. Bitte schreib mir das im Chat.";; *schon*) echo " Ist schon umgestellt, ich messe nur.";; *) ende "${A:-Umstellen ging nicht}";; esac
gefunden=0; for _ in $(seq 10); do P="$(wurzel "python3 $PFAD pruefen" 2>/dev/null)" && { gefunden=1; break; }; sleep "${PAUSE:-3}"; done
if [ $gefunden = 0 ]; then
  echo " Der Pi findet den Sensor so nicht. Ich stelle den alten Stand wieder her."
  wurzel "python3 $PFAD zurueck" && neustart; ende "Alter Stand ist wieder eingetragen. Bitte schreib mir das im Chat."
fi
echo " ✓ Sensor gefunden"; echo " Ich messe jetzt rund eine Minute nach. Momo bitte nicht anfassen."; sleep "${PAUSE:-10}"
ERG="$HOME/Momo_Berichte/sensor_messung_$(date +%Y-%m-%d_%H%M%S).json"
if pi "python3 -" < sensor_messung.py > "$ERG" && W="$(python3 sensor_bitfehler.py "$ERG")"; then
  echo; echo " ✓ Fertig. Falsche Sprünge: ${W% *} % (vorher 36 %). Ergebnis: $ZIEL"
else echo; echo " Umgestellt, aber die Messung hat nicht geklappt. Bitte schreib mir das im Chat."; fi
echo; read -rp " Fenster kann zu. "
