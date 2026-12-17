#!/bin/bash
# Rückenmark-Update für die Kamera: gleiche Dateien und gleiche Prüfung wie rueckenmark_einrichten.sh, aber mit ruhiger, großer Ausgabe
# ohne Adressen, Benutzernamen und Pfade. Aufruf am Mac:
#   bash 09_code/rueckenmark/rueckenmark_zeigen.sh momo-pi.local
# Teil 1 (nicht aufnehmen): anmelden, Passwort tippen, alten Stand sichern. Teil 2 nach der Eingabetaste: das Update.
# Zurück zum alten Stand:  bash 09_code/rueckenmark/rueckenmark_zeigen.sh momo-pi.local zurueck
set -euo pipefail
PI="${1:?Adresse des Pi angeben, z. B. momo-pi.local}"; ZIEL="momo@$PI"; TUN="${2:-update}"
HIER="$(cd "$(dirname "$0")" && pwd)"; cd "$HIER"
SSH_OPT=(-o ControlMaster=auto -o "ControlPath=$HOME/.ssh/momo-pi-%r@%h:%p" -o ControlPersist=900)
[ -n "${MOMO_SPRUNG:-}" ] && SSH_OPT+=(-o "ProxyJump=$MOMO_SPRUNG")
pi() { command ssh -q "${SSH_OPT[@]}" "$ZIEL" "$@"; }
trap 'command ssh "${SSH_OPT[@]}" -O exit "$ZIEL" 2>/dev/null || true' EXIT
T=$'\e[38;5;80m'; G=$'\e[38;5;114m'; R=$'\e[38;5;203m'; L=$'\e[38;5;245m'; F=$'\e[1m'; N=$'\e[0m'
ok() { printf '   %s✓%s %s\n' "$G" "$N" "$1"; }
schritt() { printf '\n %s%s%s\n' "$F$T" "$1" "$N"; sleep "${TAKT:-0.8}"; }
ende() { printf '\n   %s✗ %s%s\n\n' "$R" "$1" "$N"; exit 1; }

BASIS="$HIER/../../02_assets/3ddruck - Dateien/offizieller Körper/github_docs/BEST_WALK_ONNX_2.onnx"
LAUF="$HIER/$(python3 -c 'import json,os; print(os.path.basename(json.load(open("rueckenmark.json"))["modell"]))')"
[ "$(basename "$LAUF")" = BEST_WALK_ONNX_2.onnx ] && LAUF="$BASIS"
PROGRAMM=(rueckenmark.py stromlos.py gelenke.py lage.py eigene_einstellungen.py rueckenmark.json duck_config.json momo-rueckenmark.service momo-vital.service ../inbetriebnahme/vital.py)
NAMEN=("Rückenmark" "Servos stromlos schalten" "Gelenke und Grenzen" "Lagesensor" "Eigene Einstellungen" "Werte und Grenzen" "Aufbau des Roboters" "Autostart" "Autostart Vitalwerte" "Vitalwerte")
for d in "${PROGRAMM[@]}" "$BASIS" "$LAUF"; do [ -f "$d" ] || ende "Datei fehlt: $(basename "$d")"; done
NEU="$(sed -n 's/^FW *= *"\([^"]*\)".*/\1/p' rueckenmark.py | head -1)"
[ "$(python3 -c 'import json; print(json.load(open("rueckenmark.json"))["laufen_frei"])')" = False ] || ende "Laufen ist in rueckenmark.json freigegeben. Hier wird nur mit gesperrtem Laufen aufgespielt."

echo; echo "Teil 1, noch nicht aufnehmen: Passwort des Pi eingeben."
pi true || ende "Keine Verbindung."
pi 'sudo -n true 2>/dev/null' && SUDO="sudo -n" || SUDO="sudo -S -p ''"
PW=""
if [ "$SUDO" != "sudo -n" ]; then                  # Passwort nur im Speicher dieses Skripts, geht über die Standardeingabe an sudo
  read -rsp "Der Pi will es zum Einrichten noch einmal: " PW; echo
  printf '%s\n' "$PW" | pi "$SUDO -k true" 2>/dev/null || ende "Passwort stimmt nicht."
fi
wurzel() { if [ -n "$PW" ]; then printf '%s\n' "$PW" | pi "$SUDO sh -c '$1'" 2>/dev/null; else pi "$SUDO sh -c '$1'"; fi; }
neustart() { wurzel 'for d in rueckenmark vital; do install -m 644 /home/momo/momo/rueckenmark/momo-$d.service /etc/systemd/system/; done; systemctl daemon-reload; systemctl enable -q momo-rueckenmark momo-vital; systemctl restart momo-rueckenmark momo-vital'; }

if [ "$TUN" = zurueck ]; then
  S="$(pi 'ls -1d ~/momo/sicherung_* 2>/dev/null | tail -1')"; [ -n "$S" ] || ende "Keine Sicherung auf dem Pi gefunden."
  read -rp "Momo steht sicher oder wird gehalten? Eingabetaste stellt den alten Stand wieder her. "
  pi "cp -a $S/rueckenmark/. ~/momo/rueckenmark/ && cp -a $S/modelle/. ~/momo/modelle/" && neustart && sleep 5
  ok "Alter Stand ist zurück: $(pi 'systemctl is-active momo-rueckenmark')"; exit 0
fi

ALT="$(pi 'sed -n "s/^FW *= *\"\([^\"]*\)\".*/\1/p" ~/momo/rueckenmark/rueckenmark.py 2>/dev/null | head -1')"
SICH="$(date +%Y-%m-%d_%H%M%S)"
pi 'set -e; s=~/momo/sicherung_'"$SICH"'; mkdir -p $s ~/momo/rueckenmark ~/momo/modelle; cp -a ~/momo/rueckenmark ~/momo/modelle $s/' || ende "Sicherung des alten Stands nicht möglich, es wurde nichts geändert."
echo "Alter Stand ist auf dem Pi gesichert."
echo; echo "Momo muss jetzt sicher auf dem Ständer stehen oder gehalten werden: Beim Neustart werden die Beine kurz stromlos."
read -rp "Aufnahme starten, dann Eingabetaste. "

clear; sleep 1.2
printf '\n %sMOMO%s  %sRückenmark aktualisieren%s\n' "$F$T" "$N" "$F" "$N"
printf ' %sBisher %s, neu %s%s\n' "$L" "${ALT:-unbekannt}" "$NEU" "$N"; sleep 1
schritt "Daten auf Momo kopieren"
for i in "${!PROGRAMM[@]}"; do
  command scp -q "${SSH_OPT[@]}" "${PROGRAMM[$i]}" "$ZIEL:momo/rueckenmark/" || ende "Kopieren abgebrochen."
  ok "${NAMEN[$i]}"
done
command scp -q "${SSH_OPT[@]}" "$BASIS" "$LAUF" "$ZIEL:momo/modelle/" || ende "Kopieren abgebrochen."
ok "Gelerntes Laufen"
schritt "Prüfen, ob alles richtig angekommen ist"
SOLL="$(for d in "${PROGRAMM[@]}" "$BASIS" "$LAUF"; do md5 -q "$d"; done)"
FERN=""; for d in "${PROGRAMM[@]}"; do FERN="$FERN momo/rueckenmark/$(basename "$d")"; done
IST="$(pi "md5sum $FERN momo/modelle/BEST_WALK_ONNX_2.onnx momo/modelle/$(basename "$LAUF")" | cut -d' ' -f1)"
if [ "$SOLL" != "$IST" ]; then
  pi "cp -a ~/momo/sicherung_$SICH/rueckenmark/. ~/momo/rueckenmark/; cp -a ~/momo/sicherung_$SICH/modelle/. ~/momo/modelle/"
  ende "Prüfsummen stimmen nicht. Der alte Stand ist wieder da und läuft weiter."
fi
ok "$(echo "$SOLL" | wc -l | tr -d ' ') von $(echo "$SOLL" | wc -l | tr -d ' ') Dateien stimmen"
schritt "Rückenmark neu starten"
VON="$(pi 'date "+%Y-%m-%d %H:%M:%S"')"
neustart || ende "Neustart hat nicht geklappt."
for _ in $(seq 20); do sleep 1; P="$(wurzel "journalctl -u momo-rueckenmark --since \"$VON\" --no-pager -o cat" || true)"; grep -q "Rückenmark $NEU" <<<"$P" && break; done
sleep 4
[ "$(pi 'systemctl is-active momo-rueckenmark' || true)" = active ] && grep -q "Rückenmark $NEU" <<<"$P" || ende "Das neue Rückenmark meldet sich nicht. Zurück geht es mit: rueckenmark_zeigen.sh … zurueck"
ok "Version $NEU läuft"
if grep -q "Laufen freigegeben" <<<"$P"; then ok "Laufen ist freigegeben (Dashboard: Bewegung › Sicherheit)"; else ok "Laufen ist gesperrt, freigeben im Dashboard: Bewegung › Sicherheit › „Laufen freigeben“"; fi
printf '\n %sFertig.%s\n\n' "$F$G" "$N"; sleep 2
