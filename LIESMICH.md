# Rückenmark (Pi Zero 2 W)

Stand 05.12.2026 (1.2.0). Programm für den Raspberry Pi im Rumpf: Laufen mit der Policy des Originals, Reflexe ohne den Jetson,
Verbindung zum Jetson über die UART-Leitung (Schnittstellen-Protokoll 0.8, `docs/Schnittstellen_Protokoll.md`).

| Datei | Inhalt |
|---|---|
| `rueckenmark.py` | das Programm (Steuerung, Reflexe, Akku, Kopf, Leitung, Laufschritt, echte Teile, Attrappe) |
| `gelenke.py` | Gelenk-Datei `momo_gelenke.json` lesen und prüfen, Grenzen, Versätze (gleiches Modul auf dem Jetson) |
| `test_gelenke.py` | Prüfung ohne Hardware: `python3 test_gelenke.py` |
| `rueckenmark.json` | Einstellungen. **Nur hier ändern**, das Einrichtungsskript überschreibt die Fassung auf dem Pi |
| `duck_config.json` | Konfiguration für die Runtime des Originals (Gelenk-Versätze: MESSEN mit `find_soft_offsets.py`) |
| `momo-rueckenmark.service` | Systemdienst: startet beim Einschalten, nach Absturz neu |
| `rueckenmark_einrichten.sh` | am Mac: kopiert alles auf den Pi, prüft die Prüfsummen, schaltet den Dienst ein |

## Voraussetzung auf dem Pi

Raspberry Pi OS (Legacy, 64-bit) Lite, I²C und UART an, Konsole und Bluetooth aus (`serial0 → ttyAMA0`), Runtime in
`~/Open_Duck_Mini_Runtime` (Branch v2) mit der Umgebung `~/duck-venv` .

## Einrichten (am Mac)

```
bash rueckenmark_einrichten.sh 192.168.1.50
```

Fragt das Passwort von `momo` und einmal für `sudo`. Protokoll auf dem Pi: `journalctl -u momo-rueckenmark -f`.
Ohne Hardware zum Ausprobieren: `python3 rueckenmark.py --attrappe`.

## Verhalten

- Startet ohne Drehmoment. Meldet alle 5 s `ready`, bis der Jetson den ersten Befehl schickt; danach 20-mal je Sekunde `state`.
- Fehlt ein Teil (Bus-Adapter ohne Strom, Sensor nicht gesteckt), meldet es `error` und versucht es alle 5 s erneut.
- Reflexe: 500 ms ohne Befehl → stehen (`heartbeat_lost`); STOP-Leitung (GPIO 17) beim Laufen → stehen (`stop_reflex`);
  gekippt über 50° aus dem Stehen oder Laufen → Servos stromlos (`fall`); liegt beim Einschalten → bleibt stromlos
  (`not_upright`); Akku bis 10 % → nicht laufen. Nach einem Reflex läuft Momo erst wieder, wenn der Jetson einmal etwas
  anderes als `walk` geschickt hat.
- **Laufen ist ab Werk aus** (`laufen_frei: false`): Die Policy des Originals ist für dessen Gewicht trainiert. Freigeben erst
  nach Versuchen auf dem Prüfstand, mit eigener Policy (Training, `06_dev_handoff/06_Training_Sim2Real.md`).
- Kopf: jede Pose und jede Geste bleibt in den Gelenkgrenzen (`gesten.regelverstoesse`).
- **Gelenke (1.1.0, 28.11.2026):** Nullversätze, Grenzen und Stehpose kommen aus `momo_gelenke.json` (angelernt im Dashboard,
  Seite „Gelenke einrichten“). Ohne gültige Datei bleiben die Servos stromlos und es meldet `not_calibrated` mit Grund.
  Jedes Ziel, auch das der Laufpolicy, wird auf die Grenzen begrenzt (nie weiter als der Bauplan aus gesten.py). Einschalten:
  1 s Ist-Lage halten mit wenig Kraft, dann mit `einschalt_max_rad_s` (0,5 rad/s) in die Stehpose statt in einem Sprung.
  Eine neue Gelenk-Datei gilt erst, wenn die Servos stromlos sind. Das Einrichtungsskript überschreibt sie nie.
- **Werkstatt** (`{"t":"werkstatt","op":…}`, nur bei stromlosen Servos): `stand`, `lesen` (Rohwinkel und Temperatur aller 14),
  `wackeln` (ein Gelenk 1–10° hin und zurück, höchstens 20°/s, wenig Kraft, Abbruch wenn es nicht folgt), `stromlos`,
  `gelenk` (Werte je Gelenk) und `speichern` (prüft und schreibt `momo_gelenke.json`).

- **Hals am Jetson (1.2.0, 05.12.2026):** Hals und Kopf (IDs 30–33) hängen an einem eigenen Bus-Adapter am
  Jetson; der Kopf folgt dort mit der Kamera den Menschen (`inbetriebnahme/hals.py`). Mit `hals_am_jetson: true` liest und stellt
  das Rückenmark nur die 10 Bein-Servos. Die Policy arbeitet weiter mit 14 Gelenken: Hals und Kopf bekommt sie als gemeldete
  Stellung `{"t":"kopf","ist":{"neck_pitch":…,"head_pitch":…,"head_yaw":…,"head_roll":…}}` (rad, zählt nicht als Herzschlag),
  ihre Kopf-Ausgabe geht an keinen Servo. Ohne Meldung gilt die letzte (der Kopf hält sie selbst), vor der ersten die
  Grundstellung. Eingerichtet sein müssen nur die 10 Bein-Gelenke; Werkstatt `lesen` liefert nur sie, `wackeln`/`anfahren` für
  Hals und Kopf wird abgelehnt. Gesten (`gesture`) bewegen den Kopf vom Rückenmark aus nicht mehr.
  **Offen:** Der Jetson schickt die Kopf-Meldung noch nicht (die Leitung zum Rückenmark nutzt im Betrieb heute nur die Seite
  „Gelenke einrichten“). Solange Laufen aus ist (`laufen_frei: false`), wirkt sich das nicht aus.

## Vor dem ersten Einschalten mit Beinen messen

`kopf_vorzeichen` (nach `servo_wackeln.py`), `bno055_achsen` (aufrecht: roll und pitch im Zustand nahe 0), `stand_pose`,
`sturz_grad`. Gelenk-Versätze, Grenzen und Stehpose nicht mehr von Hand: Dashboard „Gelenke einrichten“ (`momo_gelenke.json`).
