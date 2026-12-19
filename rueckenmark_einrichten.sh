#!/bin/bash
# Rückenmark auf den Pi bringen und als Dienst einschalten. Aufruf am Mac:
#   bash rueckenmark_einrichten.sh 192.168.1.50
# Fragt das Passwort von momo höchstens einmal (eine gemeinsame SSH-Verbindung für alle Schritte; mit Schlüssel gar nicht:
# einmalig ssh-copy-id momo@<Adresse>) und für sudo nur, wenn der Pi es verlangt. Ändert auf dem Pi: ~/momo/rueckenmark, ~/momo/modelle und
# /etc/systemd/system/momo-rueckenmark.service und momo-vital.service. Die Einstellungen (rueckenmark.json) kommen immer von hier: auf dem Mac ändern.
set -e
PI="${1:?Adresse des Pi angeben, z. B. 192.168.1.50}"; ZIEL="momo@$PI"
HIER="$(cd "$(dirname "$0")" && pwd)"
STEUER="$HOME/.ssh/momo-pi-%r@%h:%p"
SSH_OPT=(-o ControlMaster=auto -o "ControlPath=$STEUER" -o ControlPersist=120)
# Ist der Pi nur über den Jetson erreichbar: MOMO_SPRUNG=momo@momo.local bash rueckenmark_einrichten.sh <Adresse>
[ -n "$MOMO_SPRUNG" ] && SSH_OPT+=(-o "ProxyJump=$MOMO_SPRUNG")
md5q() { if command -v md5 >/dev/null; then md5 -q "$1"; else md5sum "$1" | cut -d" " -f1; fi; }   # macOS oder Linux
ssh() { command ssh "${SSH_OPT[@]}" "$@"; }
scp() { command scp "${SSH_OPT[@]}" "$@"; }
mkdir -p "$HOME/.ssh"
MODELL="$HIER/modelle/BEST_WALK_ONNX_2.onnx"   # GitHub-Paket: Policy liegt daneben
[ -f "$MODELL" ] || MODELL="$HIER/../../02_assets/3ddruck - Dateien/offizieller Körper/github_docs/BEST_WALK_ONNX_2.onnx"
# Die Policy aus rueckenmark.json („modell“) liegt hier im Ordner; das Original geht als Rückfall immer mit.
LAUF="$HIER/$(python3 -c 'import json,os,sys; print(os.path.basename(json.load(open(sys.argv[1]))["modell"]))' "$HIER/rueckenmark.json")"
[ "$(basename "$LAUF")" = "$(basename "$MODELL")" ] && LAUF="$MODELL"
DATEIEN=(rueckenmark.py stromlos.py gelenke.py lage.py servotest.py eigene_einstellungen.py rueckenmark.json duck_config.json momo-rueckenmark.service momo-vital.service)   # momo_gelenke.json, momo_einstellungen.json, imu_calib_data.pkl nie: kommen vom Dashboard
VITAL="$HIER/vital.py"           # dieselbe Datei wie auf dem Jetson; auf dem Pi mit --dienst nur Grundwerte
cd "$HIER"
for d in "${DATEIEN[@]}"; do test -f "$d" || { echo "fehlt: $d"; exit 1; }; done
test -f "$MODELL" || { echo "fehlt: $MODELL"; exit 1; }
test -f "$LAUF" || { echo "fehlt: $LAUF (modell in rueckenmark.json)"; exit 1; }
test -f "$VITAL" || { echo "fehlt: $VITAL"; exit 1; }
echo "=== Kopiere nach $ZIEL"
ssh "$ZIEL" "mkdir -p ~/momo/rueckenmark ~/momo/modelle"
scp -q "${DATEIEN[@]}" "$VITAL" "$ZIEL:momo/rueckenmark/"
scp -q "$MODELL" "$LAUF" "$ZIEL:momo/modelle/"
echo "=== Prüfsummen vergleichen"
SOLL=$(cd "$HIER" && for d in "${DATEIEN[@]}"; do md5q "$d"; done; md5q "$VITAL"; md5q "$MODELL"; md5q "$LAUF")
IST=$(ssh "$ZIEL" 'cd ~/momo/rueckenmark && for d in rueckenmark.py stromlos.py gelenke.py lage.py servotest.py eigene_einstellungen.py rueckenmark.json duck_config.json momo-rueckenmark.service momo-vital.service vital.py; do md5sum "$d" | cut -d" " -f1; done; md5sum ~/momo/modelle/BEST_WALK_ONNX_2.onnx | cut -d" " -f1; md5sum ~/momo/modelle/'"$(basename "$LAUF")"' | cut -d" " -f1')
[ "$SOLL" = "$IST" ] || { echo "Prüfsummen stimmen NICHT überein:"; paste <(echo "$SOLL") <(echo "$IST"); exit 1; }
echo "    alle $(( ${#DATEIEN[@]} + 3 )) Dateien gleich"
echo "=== Python-Pakete für Lagesensor, Fußschalter und Akku-Messung"
# Blinka lädt auf dem Pi gpiod, bringt es aber nicht mit: ohne gpiod scheitert schon „import board“. smbus2 liest den INA226.
ssh "$ZIEL" 'P=~/duck-venv/bin/python; [ -x "$P" ] || { echo "~/duck-venv fehlt: erst die Open_Duck_Mini_Runtime einrichten (README, Einrichten)"; exit 1; }
  if "$P" -c "import gpiod, smbus2" 2>/dev/null; then echo "    da"; else "$P" -m pip install -q gpiod smbus2 && "$P" -c "import gpiod, smbus2" && echo "    installiert"; fi'
echo "=== Dienst einrichten (fragt das sudo-Passwort)"
ssh -t "$ZIEL" 'sudo install -m 644 ~/momo/rueckenmark/momo-rueckenmark.service ~/momo/rueckenmark/momo-vital.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable momo-rueckenmark momo-vital && sudo systemctl restart momo-rueckenmark momo-vital && sleep 4 && systemctl --no-pager --lines=12 status momo-rueckenmark && systemctl --no-pager --lines=3 status momo-vital && (curl -s -m 3 http://127.0.0.1:8081/vital.json | head -c 300 || true); echo; systemctl is-active -q momo-rueckenmark' || LAEUFT=nein
ssh -O exit "$ZIEL" 2>/dev/null || true
if [ "${LAEUFT:-ja}" = nein ]; then
  echo "=== Kopiert, aber der Dienst läuft NICHT. Grund auf dem Pi: journalctl -u momo-rueckenmark -n 40"
  echo "    Steht dort „/dev/serial0“, ist UART aus: sudo raspi-config → Interface Options → Serial Port (Konsole nein, Hardware ja), dann neu starten."
  exit 1
fi
echo "=== Fertig. Protokoll auf dem Pi: journalctl -u momo-rueckenmark -f"
echo "    Vitalwerte: im Dashboard unter Einstellungen „Adresse des Rückenmarks“ = http://$PI:8081 eintragen"
