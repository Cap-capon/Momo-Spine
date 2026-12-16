# Schnittstellen-Protokoll

Stand: 16.11.2026 · Version 0.8

Alle Verbindungen nutzen JSON-Zeilen: ein JSON-Objekt pro Zeile, abgeschlossen mit `\n`, UTF-8. Jede Nachricht hat das Feld `t` (Typ). Einheiten: Meter, Radiant, Sekunden, Volt, Ampere.

Warum JSON-Zeilen: lesbar beim Debuggen mit einem seriellen Terminal, leicht zu erweitern, bei diesen Datenraten schnell genug. Wird es eng, kann einzelnes (z. B. Wärmebild) auf ein binäres Format umziehen.

## 1. Gehirn ↔ Rückenmark (UART, 115200 Bd)

### Gehirn → Rückenmark

**Befehl** (mindestens 5 Hz, sonst greift der Herzschlag-Schutz nach 500 ms):

```json
{"t":"cmd","seq":1042,"mode":"walk","vx":0.10,"vy":0.0,"wz":0.3,"head":{"pitch":0.0,"yaw":0.25,"roll":0.0}}
```

| Feld | Bedeutung |
|---|---|
| `seq` | fortlaufende Nummer |
| `mode` | `stand`, `walk`, `sit`, `crouch`, `pause`, `torque_off` |
| `crouch` | nur bei `mode: crouch`: `{"depth": 0.0–1.0, "lean": 0.0–1.0}` Tiefe der Hocke und Vorneigung (Stufe D3, eigene Policy) |
| `arms` | `rest` oder `moving`. Info für das Rückenmark; die Arme selbst steuert das Gehirn direkt |
| `vx`, `vy` | Gehgeschwindigkeit vor/seitlich in m/s (wird auf die Grenzen der Policy begrenzt) |
| `wz` | Drehrate in rad/s |
| `head` | Kopfpose in rad, wird vom Rückenmark begrenzt und geglättet |

**Kopfstellung** (Rückenmark ab 1.2.0, seit die Kopfservos am Jetson hängen): Der Jetson meldet sie nach jedem Schritt der Kopfregelung, etwa 30-mal je Sekunde, nur solange der Hals Drehmoment hat. Gelenkwinkel in rad, Vorzeichen wie unten bei „Kopf“. Die Policy rechnet damit, gestellt wird nichts. Zählt nicht als Herzschlag.

```json
{"t":"kopf","ist":{"neck_pitch":0.0,"head_pitch":-0.1745,"head_yaw":0.0,"head_roll":0.0}}
```

**Kopf-Geste** (vordefinierte Bewegung, läuft im Rückenmark ab):

```json
{"t":"gesture","name":"nod","count":2,"speed":1.0}
```

Namen: `nod`, `shake`, `tilt_left`, `tilt_right`, `look_up`, `look_down`, `recoil`.

### Rückenmark → Gehirn (20 Hz)

```json
{"t":"state","seq":88231,"mode":"walk","imu":{"roll":0.02,"pitch":-0.05,"yaw":1.31},"feet":[1,0],"bat":{"v":11.42,"a":4.8},"akku_pct":64,"stop":false,"fall":false,"servo_temp_max":47}
```

**Ereignisse** (sofort, zusätzlich zum Zustand):

```json
{"t":"event","name":"fall"}
{"t":"event","name":"stop_reflex","source":"edge"}
{"t":"event","name":"battery_low","v":10.2,"akku_pct":14}
{"t":"event","name":"heartbeat_lost"}
```

`akku_pct`: Ladezustand 0–100 aus dem INA226 (Spannung und mitgezählte Ladung). `battery_low` kommt beim Unterschreiten von 30 %, 15 % und 10 %.

Not-Aus: Es gibt keine Meldung `estop` mehr. Der Not-Aus (XT60-Brücke, `12_Anschlussplan.md` 6.4) trennt den ganzen Roboter vom Akku; Rückenmark und Gehirn sind dann aus. Nach dem Wiedereinstecken startet jede Seite neu, meldet `ready` und steht still, bis ein Befehl kommt (Rückenmark: ohne Befehl kein Drehmoment).

### Rückenmark 1.0.0 (16.11.2026, `09_code/rueckenmark/`): so ist es umgesetzt

- **Start:** ohne Drehmoment. `{"t":"ready","fw":"1.0.0"}` beim Start und alle 5 s, bis der erste Befehl kommt (der Jetson startet später).
- **Zustand** zusätzlich mit `"sperre"`: `null`, `"stop"`, `"herzschlag"` oder `"sturz"`. `feet` ist `[links, rechts]`, 1 = Fuß auf dem Boden. `imu` in rad; fehlt ein Teil, steht dort `null`.
- **Kopf** (`head` im Befehl, Gesten): Vorzeichen wie `gesten.py` (nicken + = nach oben, gieren und rollen + = nach links), begrenzt nach `gesten.regelverstoesse()`.
- **Nach einem Reflex** (`stop_reflex`, `heartbeat_lost` beim Laufen, `fall`) läuft das Rückenmark erst wieder, wenn der Anlass vorbei ist **und** einmal ein Befehl mit anderem `mode` als `walk` kam (bewusste Freigabe). Ein weiterer `walk`-Befehl im Takt reicht nicht.
- **Weitere Ereignisse:** `walk_unavailable` (mit `grund`: nicht freigegeben, Policy/Sensor/Bus fehlt, Akku bis 10 %, STOP, Sperre), `mode_unavailable` (`sit`, `crouch` gibt es noch nicht; es steht), `not_upright` (liegt beim Einschalten, Servos bleiben aus), `error` (mit `teil` und `text`, fehlendes oder ausgefallenes Teil).
- **Laufen** ist ab Werk aus (`laufen_frei` in `rueckenmark.json`).

### Rückenmark 1.1.0 (28.11.2026): Gelenke und Werkstatt

- **Neues Ereignis** `{"t":"event","name":"not_calibrated","grund":"…"}`: `momo_gelenke.json` fehlt oder ist unvollständig, die
  Servos bleiben stromlos (jeder Modus außer `torque_off` wird zu `torque_off`).
- **Werkstatt** (Dashboard „Gelenke einrichten“), Gehirn → Rückenmark `{"t":"werkstatt","op":"…",…}`, Antwort
  `{"t":"werkstatt","op":"…","ok":true|false,…}`. Bewegende Befehle nur, wenn der Modus `torque_off` ist.

| op | Felder | Antwort |
|---|---|---|
| `stand` | – | `stand` (Zeit der Datei), `fehler` (Liste), `fw` |
| `lesen` | – | `servo_grad` {Gelenk: Rohwinkel, 0 = Mitte 2048}, `temp`, `strom` |
| `wackeln` | `gelenk`, `grad` (±1…10), `tempo_grad_s` (2…20) | sofort `dauer_s`; am Ende `fertig`, `ab_max_grad`, bei Anschlag `ok:false` mit `grund` |
| `stromlos` | – | `ok` |
| `gelenk` | `name`, `werte` (Eintrag wie in `momo_gelenke.json`) | `anzahl` gesammelter Gelenke |
| `speichern` | `stehpose_grad`, `rand_grad` | `stand` oder `fehler` |

Eine Zeile bleibt unter 1024 Byte, darum schickt das Dashboard die Gelenke einzeln (`gelenk`) und dann `speichern`.

### Rückenmark 1.3.0 (11.12.2026): Lagesensor, eigene Einstellungen, Zustand

Weitere Werkstatt-Befehle (Dashboard „Lagesensor“ und „Bewegung“). Lesen geht in jedem Modus, Schreiben nur bei `torque_off`.

| op | Felder | Antwort |
|---|---|---|
| `lage` | – | `acc`, `gyro`, `euler`, `kalib` [sys, gyro, acc, mag] je 0…3, `achsen`, `datei`, `datei_stand` |
| `lage_kalib_speichern` | – | Offsets vom Chip nach `imu_calib_data.pkl`; nur wenn gyro, acc, mag = 3 |
| `lage_kalib_laden` | `werte` {accelerometer, gyroscope, magnetometer: je 3 int16} | schreibt Chip und Datei |
| `lage_achsen` | `achsen` [x, y, z, x_vz, y_vz, z_vz] | setzt `axis_remap` und `bno055_achsen` in `momo_einstellungen.json` |
| `einstellungen` | – | `schema`, `vorgabe`, `eigen`, `wirksam`, `fehler`, `neu_starten`, `fw` (Antwort bis etwa 2,5 KB) |
| `einstellungen_setzen` | `werte` {Schlüssel: Wert oder `{"vorgabe":true}`} | `ok` oder `fehler` (Liste); nichts wird teilweise gespeichert |
| `neustart` | – | `ok`; das Rückenmark beendet sich nach 0,5 s, systemd startet es neu, danach kommt `ready` |
| `gesundheit` | – | `takt_soll_hz`, `takt_ist_hz`, `abweichung_ms`, `verspaetet`, `bus_fehler`, `temp`, `fehler`, `modus`, `sperre`, `eigene` |

- **Eigene Einstellungen** liegen in `momo_einstellungen.json` neben `rueckenmark.json` und gelten über ihr. Erlaubt sind nur die
  Schlüssel aus `eigene_einstellungen.SCHEMA`, jeder mit Grenzen. `laufen_frei` und das Modell lassen sich so nicht setzen.
  Art `fest` (`action_scale`, `kp`, `kd`, `filter_hz`, `max_motor_rad_s`, `phase_versatz`) wird angezeigt, Setzen wird abgelehnt.
- **Neues Ereignis** `{"t":"event","name":"picked_up"}` und neue Sperre `hochgehoben`: nur wenn `hochgehoben_halt` an ist und beide
  Fußschalter mindestens `hochgehoben_s` frei sind. Freigabe wie bei den anderen Sperren (Füße wieder unten, dann ein Befehl ohne `walk`).
- `stick_glaetten` (1 = aus) und `anfahr_rampe` (0 = aus) glätten `cmd` vor der Policy. Ab Werk ändert sich am Laufen nichts.

## 2. Gehirn ↔ Ausdruck (USB-Seriell am Kopf-Board über den Hub im Kopf, 921600 Bd)

### Gehirn → Ausdruck

```json
{"t":"face","expr":"traurig","int":0.6,"fade":250}
{"t":"gaze","x":-0.3,"y":0.1}
{"t":"mouth","lvl":0.62}
{"t":"idle","on":true}
{"t":"say","lang":"de","text":"Hallo, ich bin …","ms":2400}
{"t":"say_end"}
{"t":"akku","pct":64,"charging":false,"show":"auto"}
{"t":"bright","pct":80}
{"t":"ping"}
```

| Nachricht | Bedeutung |
|---|---|
| `face` | Ausdruck (Schlüssel aus der Ausdrucksbibliothek), Intensität 0–1, Überblendzeit in ms |
| `gaze` | Blickrichtung, −1…1 horizontal (+ = rechts im Bild) und vertikal (+ = nach oben). Gilt 3 s, danach wieder eigene Blicksprünge |
| `mouth` | Mundöffnung 0–1, beim Sprechen mit 30 Hz (Lautstärke-Hüllkurve). Optional `"v"`: Mundform `a` `e` `i` `o` `u` `m` (zu) `f`. Kommt 150 ms nichts, schließt der Mund |
| `idle` | Leerlauf-Animation (Blinzeln, Atmen, kleine Blicksprünge) ein/aus |
| `say` | Er spricht jetzt: Sprache (`de`/`vi`), Text, geschätzte Dauer in ms. Das Gesicht wechselt in den Sprechmodus: der Mund folgt `mouth`, Augen, Blinzeln und Extras des Ausdrucks bleiben. Ohne `say_end` endet der Sprechmodus nach `ms` + 0,8 s |
| `say_end` | Sprechen beendet, Mund schließt, der Mund des Ausdrucks kommt zurück |
| `akku` | Akku-Symbol mit Prozent unten links (`pct` vom Rückenmark). `show`: `auto` = unter 30 % oder beim Laden, `on` = jetzt 5 s anzeigen (Sprachfrage), `off`. `charging`: Lade-Symbol |
| `bright` | Helligkeit 0–100 % (Hilfscontroller 0x30 des Boards). Standard 80 % |
| `ping` | Verbindungstest, Antwort `{"t":"pong","fw":"3.6.0"}` (ab 3.6.0 mit Version; davor `{"t":"pong"}`). Daran erkennt das Gehirn, ob ein Firmware-Update nötig ist (`gesicht_fw.py`) und ob das Display `schmollen` kennt |

**Firmware-Update über dieselbe Leitung (ab 3.5.0):** Gehirn → `{"t":"ota","size":<Byte>,"md5":"<32 hex>"}`, Ausdruck → `{"t":"ota_ok","chunk":1024}`. Danach schickt das Gehirn die App-Datei binär in Blöcken zu 1024 Byte und wartet nach jedem Block auf `{"t":"ota_ack","n":<bisher empfangen>}`. Am Ende `{"t":"ota_done"}`, das Board startet neu. Fehler: `{"t":"ota_err","msg":"…"}` (5 s Pause = Abbruch). Geschrieben wird in die zweite Firmware-Hälfte (Partitionsschema `app3M_fat9M_16MB`); erst nach 15 s sauberem Lauf gilt die neue Version als gut, sonst startet der Bootloader wieder die alte. Werkzeug: `09_code/gesicht/ota_update.py`.

`subtitles` und `thermal` gibt es nicht mehr. Die Firmware ignoriert sie.

Ausdrucks-Schlüssel (49, Quelle `05_mockups/quelle/gen_faces.py`, Bilder `05_mockups/ausdruecke/`): `neutral`, `freude`, `lachen`, `neugierig`, `nachdenklich`, `spricht`, `ueberrascht`, `stolz`, `verliebt`, `verlegen`, `verwirrt`, `traurig`, `aengstlich`, `wuetend`, `gelangweilt`, `zwinkern`, `muede`, `schlafend`, `denkt`, `zuhoeren`, `begeistert`, `skeptisch`, `verschmitzt`, `konzentriert`, `schuechtern`, `weint`, `kichern`, `staunend`, `erleichtert`, `suchend`, `frech`, `entschlossen`, `wachsam`, `lernt`, `schmollen`, `mitfuehlend`, `besorgt`, `geruehrt`, `enttaeuscht`, `genervt`, `bittend`, `geblendet`, `schwindelig`, `schwitzt`, `geniesst`, `vorsichtig`, `aufgeregt`, `veraergert`, `erschrocken`.

Neu mit Firmware 3.6.0 (15.11.2026): `schmollen`, `mitfuehlend`, `besorgt`, `geruehrt`, `enttaeuscht`, `genervt`, `bittend`, `geblendet`, `schwindelig`, `schwitzt`, `geniesst`, `vorsichtig`, `aufgeregt`, `veraergert`, `erschrocken`. Ein Display mit älterer Firmware kennt diese Namen nicht; das Gehirn schickt ihm dafür einen Ersatz (`AUSDRUCK_AB` in `gespraech.py`).

`zwinkern` und `frech` sind ab 3.6.0 ein Ablauf: Das Display zeigt beide Augen offen, schließt 350 ms nach dem Wechsel einmal das rechte Auge für 650 ms und öffnet es wieder. Derselbe Ausdruck noch einmal geschickt: Es zwinkert noch einmal.

`denkt` ist der Ausdruck, solange das Sprachmodell rechnet: Blick wandert oben, die drei Denkpunkte laufen nacheinander. `zuhoeren` während der Spracherkennung. Blinzeln und kleine Blicksprünge macht das Gesicht selbst (`idle`).

### Ausdruck → Gehirn

```json
{"t":"touch","zone":"face","gesture":"tap","x":0.42,"y":0.31}
{"t":"touch","zone":"face","gesture":"stroke","dir":"right"}
{"t":"ready","fw":"3.6.0"}
{"t":"pong","fw":"3.6.0"}
```

`touch`: Touch auf dem Gesicht (ein Finger), Koordinaten 0…1 bezogen auf das Bild. Gesten: `tap`, `double_tap`, `long`, `stroke` (Wischen = Streicheln, mit Richtung). Das Gesicht reagiert sofort selbst (z. B. Blinzeln bei Tippen aufs Auge), das Gehirn entscheidet über die weitere Reaktion. Eine Service-Ansicht (Akku, IP, Fehler) öffnet sich nur mit langem Druck in die Ecke oben links, 3 s. Langer Druck an anderer Stelle zeigt das Akku-Symbol mit Prozent; das Gesicht reagiert darauf selbst mit dem zuletzt empfangenen `akku`-Wert.

## 2a. Gehirn → Antennen (Feetech-Bus über den Hub im Kopf)

Die Antennen sind 2 × STS3032 (IDs 40 links, 41 rechts) an einem eigenen Bus-Servo-Adapter im Kopf. Das Gehirn spricht sie direkt mit dem Feetech-Protokoll an (gleiche Treiberklasse wie Arme und Beine, `SMS_STS`), ohne JSON. Winkel in Grad: 0 = senkrecht, + = nach außen, Ruhe 10°, Bereich −15 … +130° mit den Regeln aus `04_Software_Gehirn.md`. Wackeln und andere Antennen-Gesten erzeugt das Gehirn als Keyframes (`05_mockups/quelle/animation/gesten.py`).

## 3. Sensorik → Gehirn (USB-CDC, 20 Hz)

```json
{"t":"range","front":[[812,790,...],[...]],"left":1240,"right":430,"edge_l":92,"edge_r":95,"us_front":780,"stop":false}
```

| Feld | Bedeutung |
|---|---|
| `front` | 8 × 8 Abstände des VL53L5CX in mm |
| `left`, `right` | seitliche Abstände in mm |
| `edge_l`, `edge_r` | Abstand schräg nach unten in mm, springt der Wert, ist dort eine Kante |
| `us_front` | Ultraschall vorne in mm |
| `stop` | STOP-Leitung aktiv |

Konfiguration vom Gehirn an die Sensorik:

```json
{"t":"cfg","stop_front_mm":150,"edge_jump_mm":40}
```

## 4. STOP-Leitung (Sensorik → Rückenmark)

- Eine Leitung, Open-Drain, aktiv low, Pull-up am Pi.
- Aktiv, solange ein Hindernis im Nahbereich ist oder eine Kante erkannt wurde.
- Das Rückenmark geht sofort in `stand` und meldet `stop_reflex`. Weitergehen erst, wenn die Leitung frei ist und ein neuer Befehl vom Gehirn kommt.

## Versionierung

- Jede Seite meldet beim Start `{"t":"ready","fw":"x.y.z"}`.
- Unbekannte Felder werden ignoriert, unbekannte Typen geloggt. So lassen sich Erweiterungen ohne gleichzeitiges Update aller Knoten einspielen.
