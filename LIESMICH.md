# Rückenmark (Pi Zero 2 W)

Programm für den Raspberry Pi im Rumpf: Balancieren und Laufen mit dem Modell, das in `rueckenmark.json` unter `modell` steht, Reflexe ohne den Jetson,
Verbindung zum Jetson über die UART-Leitung (Schnittstellen-Protokoll 0.8, `docs/Schnittstellen_Protokoll.md`). Welche Version läuft, steht in `rueckenmark.py` (`FW`)
und im Dashboard. Unten steht bei jeder Funktion, seit welcher Version es sie gibt.

| Datei | Inhalt |
|---|---|
| `rueckenmark.py` | das Programm (Steuerung, Reflexe, Akku, Kopf, Leitung, Laufschritt, echte Teile, Attrappe) |
| `servotest.py` | Beinservos einzeln vermessen: Testbewegung, Abbruchgründe, eigene Servoleitung für diese Zeit |
| `gelenke.py` | Gelenk-Datei `momo_gelenke.json` lesen und prüfen, Grenzen, Versätze (gleiches Modul auf dem Jetson) |
| `test_gelenke.py` | Prüfung ohne Hardware: `python3 test_gelenke.py` |
| `test_lage.py` | Prüfung Lagesensor, Einstellungen, Fahrbefehl, Auslauf: `python3 test_lage.py` |
| `test_ausfall.py` | Prüfung Ausfälle (Bus, Policy, Sensoren, Beenden): `python3 test_ausfall.py` |
| `rueckenmark.json` | Einstellungen. **Nur hier ändern**, das Einrichtungsskript überschreibt die Fassung auf dem Pi |
| `duck_config.json` | Konfiguration für die Runtime des Originals (Gelenk-Versätze: MESSEN mit `find_soft_offsets.py`) |
| `stromlos.py` | schaltet die Servos ab, wenn das Programm endet, abstürzt oder hängt (ruft der Dienst auf) |
| `momo-rueckenmark.service` | Systemdienst: startet beim Einschalten, nach Absturz oder Hänger (6 s ohne Takt) neu |
| `rueckenmark_einrichten.sh` | am Mac: kopiert alles auf den Pi, prüft die Prüfsummen, schaltet den Dienst ein |

## Voraussetzung auf dem Pi

Raspberry Pi OS (Legacy, 64-bit) Lite, I²C und UART an, Konsole und Bluetooth aus (`serial0 → ttyAMA0`), Runtime in
`~/Open_Duck_Mini_Runtime` (Branch v2) mit der Umgebung `~/duck-venv` . Dazu die Pakete `gpiod` (ohne es
scheitern Lagesensor und Fußschalter) und `smbus2` (INA226); das Einrichtungsskript installiert sie, wenn sie fehlen.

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
  (`not_upright`); Akku bis 20 % → nicht laufen (bis 17.12.2026: 10 %). Nach einem Reflex läuft Momo erst wieder, wenn der Jetson einmal etwas
  anderes als `walk` geschickt hat.
- **Auslauf beim Funkabriss (1.3.1, 12.12.2026):** `herzschlag_auslauf_s` in `rueckenmark.json`, steht auf **2**; 0 = sofort Stehpose wie
  bisher, höchstens 3. Mit z. B. 2 läuft die Policy nach `heartbeat_lost` mit Fahrbefehl 0 weiter (Glättung und Anfahrrampe gelten
  dabei nicht), bis `herzschlag_s` + 2 s nach dem letzten Befehl; dann Stehpose und Sperre (`heartbeat_auslauf_ende`,
  `abgebrochen: true`, wenn ein anderer Reflex früher griff). Alle anderen Reflexe greifen auch im Auslauf sofort. Ein `walk` im
  Auslauf setzt das Laufen nicht fort, jeder andere Befehl gilt sofort. Nicht im Dashboard einstellbar. Grund: aus der Fahrt kippt
  Momo im Zwilling beim sofortigen Wechsel in die Stehpose.
- **Auslauf bei leerem Akku (1.3.5, 12.12.2026):** `akku_auslauf_s` in `rueckenmark.json`, steht auf **2**; 0 = sofort Stehpose wie bisher,
  höchstens 3. Mit z. B. 2 läuft die Policy ab `laufen_ab_prozent` (20 %, seit 18.12.2026) noch 2 s mit Fahrbefehl 0, dann Stehpose und Sperre `akku`
  (Ereignisse `walk_abgebrochen` mit Grund und `akku_auslauf_ende`). Frei durch einen anderen Befehl als `walk`; solange der Akku leer
  ist, läuft er trotzdem nicht. STOP-Leitung, `hochgehoben`, Sturz und Ausfälle halten auch dann sofort an. Wird der Akku während eines
  Auslaufs beim Funkabriss leer, gilt dessen Ende. Nicht im Dashboard einstellbar.
- **Ausfall beim Laufen (1.3.2, 12.12.2026):** Stehpose mit voller Steifigkeit, Sperre `ausfall`, Ereignis `walk_abgebrochen` mit
  Grund, wenn die Policy eine Ausnahme wirft, länger als `policy_frist_s` (0,2 s) nicht antwortet, 5 Takte lang kein brauchbares
  Ziel kommt (NaN, unendlich, Servos nicht lesbar), der Lagesensor 0,2 s nichts Neues liefert oder der Servo-Bus weg ist. Ein
  einzelner schlechter Takt hält das letzte Ziel. Frei wie nach jedem Reflex: ein anderer Befehl als `walk`. Ist die STOP-Leitung
  nicht lesbar, gilt sie als aktiv. **Ohne Lagesensor erkennt er keinen Sturz**: kippt er dann, drücken die Servos weiter.
- **Stromlos (1.3.2):** wird wiederholt, bis es ohne Busfehler durchging. Auch beim Programmstart und beim Beenden
  (`systemctl stop`, `restart`, Herunterfahren) schaltet er stromlos: **Momo vorher hinlegen oder festhalten, er sackt zusammen.**
- **Überwachung (1.3.3, 12.12.2026):** systemd bekommt aus jedem Takt ein Lebenszeichen. Bleibt es 6 s aus, beendet es das
  Programm, `stromlos.py` schaltet die Servos ab und das Programm startet neu. Auch ein Absturz in rustypot beendet es nicht mehr:
  Bus neu öffnen; steht oder läuft er, halten die Servos weiter (1.3.4), sonst stromlos. Solange `torque_off` gilt, wiederholt er das Abschalten alle 0,5 s (der Bus quittiert es nicht).
- **Bus und Policy (1.3.3):** Ist der Bus weg, versucht er ihn jede Sekunde. Neu geöffnet heißt zuerst stromlos, außer die Servos
  hielten ihn gerade. Die Laufpolicy lädt nur stromlos und rechnet dabei einmal zur Probe. Fehlt sie und er steht, meldet er
  „wird erst stromlos geladen“.
- **Lagesensor (1.3.3):** Misst er 0,2 bis 0,4 s keine Erdbeschleunigung oder 1 s (Stand: gut 3 s) lang bitgleiche Werte (`lage_gleich_s`), gilt er als
  ausgefallen. Ohne Lage schaltet er die Servos nicht ein (`not_upright`). Fällt er im Stehen aus, bleibt Momo steif stehen;
  `lage_weg_stromlos_s` schaltet ihn stattdessen nach dieser Zeit stromlos (Vorgabe `null`, Entscheidung offen).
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

- **Umgedrehte Bein-Servos (1.3.13, 13.12.2026):** `richtung: −1` in `momo_gelenke.json` gleicht `RichtungIO` am Servo-Bus aus, an genau
  einer Stelle für Ziele, Winkel und Tempo. Alles darüber (Policy, Grenzen, Stehpose, Rampen) bleibt im Modellwinkel. Erlaubt nur bei
  Oberschenkel, Knie und Knöchel und nur, wenn die gemessenen Anschläge es belegen (`gelenke.anschlag_passt`). Die Werkstatt spricht
  mit dem rohen Servo und rechnet die Richtung selbst.

- **Nullabgleich des Lagesensors (1.3.21, 18.12.2026):** `lage_null` in `momo_einstellungen.json` ist die Schwerkraft in Momos Achsen bei
  geradem Rumpf (Einheitsvektor). Der Lese-Faden dreht Kreisel und Beschleunigung damit, also auch, was die Policy liest, höchstens
  um 10°. Die Sturzerkennung liest weiter die Winkel des Chips ohne Abgleich. Werkstatt-Befehl `lage_null` mit `acc` oder `aus: true`,
  nur stromlos. Eine neue Einbaulage (`lage_achsen`) löscht ihn. Nach einer neuen Kalibrierung der Beschleunigung neu abgleichen.

- **Schutzschalter ohne Neustart (1.3.20, 18.12.2026):** `einstellungen_setzen` nur mit Schlüsseln aus `eigene_einstellungen.SOFORT`
  (`laufen_frei`, `hochgehoben_halt`, `stop_leitung`) gilt ab dem nächsten Takt, stromlos und im Stand. Beim Gehen und Balancieren wird
  es abgelehnt. `policy_fehlt: true` in der Antwort heißt: Die Policy ist nicht geladen, Beine einmal aus- und einschalten. Alle anderen
  Werte starten das Rückenmark weiter neu, dabei werden die Beine stromlos.

## Vor dem ersten Einschalten mit Beinen messen

`kopf_vorzeichen` (nach `servo_wackeln.py`), `bno055_achsen` (aufrecht: roll und pitch im Zustand nahe 0), `stand_pose`,
`sturz_grad`. Gelenk-Versätze, Grenzen und Stehpose nicht mehr von Hand: Dashboard „Gelenke einrichten“ (`momo_gelenke.json`).
- **Mitschrift der Laufpolicy (1.3.21, 18.12.2026):** Schalter `mitschrift` (ab Werk an seit 18.12.2026, 20:50, gilt sofort, Werkstatt-Befehl
  `einstellungen_setzen`). Je Takt Eingang und Ausgabe der Policy, Gelenk-Soll und -Ist, Phase, Zeiten. Ringpuffer 30 s, Datei erst nach
  dem Lauf in einem eigenen Faden: `mitschriften/lauf_JJJJMMTT_HHMMSS_mmm.npz`, höchstens 20. Aufbau in `rueckenmark.Mitschrift`, lesen mit
  `z = numpy.load(datei); json.loads(str(z["meta"]))`. vital.py gibt sie dem Jetson mit dem Schlüssel der Vitalwerte. Test: `test_mitschrift.py`.
- **Sensor-Abgleich beim Start zurücklesen (1.3.21):** Kommen die gespeicherten Werte nicht im BNO055 an, steht „Lagesensor-Abgleich“ unter
  den gestörten Teilen. Dass der Chip sie später selbst nachstellt, sieht man daran nicht.
- **Zustand `bus` (1.3.21):** false = Servoleitung weg. `mode` kann dann „stand“ melden, obwohl die Beine nicht folgen.
- **Entlasteter Takt (1.3.22, 18.12.2026):** Strommesser und Schreiben auf die Schnittstelle in eigenen Fäden, Servotemperatur beim Laufen je Takt nur ein Servo (alle 0,2 s), `rueckenmark.json` wird für „einstellungen“ nur einmal gelesen. `gesundheit` hat neu `takt_teile_ms`: mittlere ms je Abschnitt im letzten Lauf, getrennt nach `spaet` und `sonst`.
- **Laufpolicy auf einem Kern (1.3.28, 19.12.2026):** Die ONNX-Sitzung der Runtime nutzt alle vier Kerne, ihre Helfer warten unter Volllast auf die
  nächste Rechnung und heizen den Pi. `policy_sparsam` ersetzt sie durch eine Sitzung mit einem Kern. Die Aktionen bleiben gleich.
- **Mitschrift im Stand (1.3.27, 19.12.2026):** Ein einzelnes langsames Lesen (über 30 ms) wird ausgelassen. Erst nach fünf hintereinander oder einem
  über 100 ms schaltet sich „Läufe mitschreiben“ ab, der Grund steht unter `gesundheit.fehler.Mitschrift`. Bis 1.3.26 reichte ein einziges.
- **Schalter „Im Stand ruhig stehen“ (1.3.26, 19.12.2026):** `stand_ruhig`, ab Werk aus, im Dashboard unter „Tempo“. An = Haltephase 13, außer `phase_halten` in rueckenmark.json ist gesetzt. Umstellen nur stromlos, gilt nach dem Neustart des Rückenmarks.
- **Schrittuhr anhalten (1.3.23, 18.12.2026):** `phase_halten` in rueckenmark.json, `null` = aus (ab Werk). Eine Zahl, z. B. 13: Ohne
  Fahrbefehl (Betrag von vx, vy, wz höchstens 0,01) läuft die Schrittuhr bis zu dieser Phase und hält dort. Mit Fahrbefehl
  läuft sie von dort weiter. Die Phase steht in der Mitschrift. Erst einschalten, wenn die Beschleunigungs-Grenze der Beinservos geklärt ist
  (Zwilling: bei 10 V beim Gehen 8 statt 2 Stürze von 10). Test: `test_gelenke.py`.
- **Mitschrift, stand 3 (1.3.21):** starre Stehpose vor oder nach einem Lauf; obs, aktion und phase sind dort NaN. Für den Vergleich nur stand 0 nehmen.

- **Beinservos vermessen (1.3.24, 19.12.2026):** Werkstatt-Befehl `vermessen` mit `tun`: `start`, `abbruch` oder `stand`. `start` darf unter
  `kopf` die Register der Kopfservos vom Jetson mitbringen. Antwort: `laeuft`, `gelenk`, `nr`, `von`, `ergebnis`, `grund`, bei einer Ablehnung
  `ok: false` und `abgelehnt`. Nur in der Stehpose mit freien Füßen. In dieser Zeit gehört die Servoleitung `servotest.ServoBus`, weil rustypot
  0.1.0 weder Temperatur noch Register liest und bei einem stummen Servo eine Sekunde wartet. Geschrieben werden nur Zielposition (42) und
  Drehmoment aus (40). Klemmt ein Gelenk oder schweigt ein Servo, werden alle stromlos. Wieder an gehen sie erst nach `torque_off` und `stand`.
  Je Gelenk eine Mitschrift: `stand` 4, dazu `test_gelenk`, `test_abschnitt`, `servo_strom`, `servo_last`, `servo_volt`, `akku` (Volt, Ampere),
  seit 1.3.25 `servo_temp` (°C, roh). Das bewegte Gelenk meldet vereinzelt falsche Temperaturen (44, dann 61 oder 150 °C). Abbruch und
  Anzeige nehmen darum den Median der letzten Sekunde.
