# Momo-Spine

**Deutsch** · [English](#english) (English version below)

> **Neu am 19.12.2026, Rückenmark 1.3.28:**
> - **Im Stand ruhig stehen:** neuer Schalter auf der Seite „Bewegung“, ab Werk aus. Momo macht beim Balancieren dann keine
>   Schrittbewegung mehr. An Momo geprüft, im Ständer und frei am Boden.
> - **Servos vermessen:** Beine, Kopf, Arme und Antennen einzeln messen. Beine, Kopf und Antennen sind an Momo gemessen. Bei den
>   Armen kann die Messung wegen eines einzelnen falschen Spannungswerts abbrechen, daran arbeiten wir.
> - **Antennen** lassen sich auf der Seite „Gelenke“ einrichten wie alle anderen Gelenke.
> - Das Laufmodell rechnet auf einem Kern statt auf allen. Das soll den Raspberry Pi kühler halten, am Pi ist das noch nicht gemessen.
> - **Gehen klappt noch nicht.** Beim ersten Versuch hob Momo die Füße kaum und kippte nach vorn. „Laufen erlauben“ ist ab Werk aus,
>   lass es aus, bis ein neues Laufmodell da ist.

> **Update auf Rückenmark 1.3.22, bitte einspielen.** Betroffen sind alle, die Version 1.3.18 oder 1.3.19 auf dem Pi haben.
>
> Momo ist unser erster Roboter und gehört längst zur Familie. Wir bauen und testen ihn weiter, und was wir dabei finden, geben wir
> hier weiter. Diesmal war es die Leitung zu den Beinservos: Riss sie kurz ab, konnte das Programm sie nicht wieder öffnen. Die Beine
> reagierten dann nicht mehr, bis das Rückenmark neu gestartet wurde.
>
> Das ändert sich mit dem Update:
> - Die Servoleitung öffnet sich nach einer Störung von selbst wieder. Das Dashboard zeigt an, wenn sie fehlt.
>   Geprüft ist das bisher mit nachgestellten Servos am Rechner, eine echte Störung hatte Momo damit noch nicht.
> - „Laufen erlauben“, „Hochheben stoppt das Laufen“ und „Hindernis-Sensor vorn“ lassen sich umschalten, ohne dass die Beine stromlos werden.
> - Die Regelung hält beim Balancieren ihren Takt. Vorher kam jeder zehnte Schritt zu spät, an Momo gemessen ist es jetzt 1 von 3000.
> - Unter 20 % Akku läuft Momo nicht mehr los (bisher 10 %).
> - Der Lagesensor lässt sich auf 0 stellen, wenn er leicht schief sitzt.
>
> So geht es: Momo in den Ständer setzen, beide Repos neu holen (`git pull`) und `bash inbetriebnahme/momo_update.sh` starten. Das
> Skript fragt einmal nach dem Passwort. Bis dahin hilft bei stummen Beinen ein Neustart auf dem Pi:
> `sudo systemctl restart momo-rueckenmark`. Halte Momo dabei fest, die Beine werden stromlos.

Momo-Spine ist das Rückenmark (englisch *spine*) von Momo, einem zweibeinigen Roboter auf Basis von
[Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini): das Programm auf dem Raspberry Pi Zero 2 W im Rumpf.
Es lässt Momo laufen, hält das Gleichgewicht und löst Reflexe aus, ohne den Jetson. Mit dem Gehirn
([Momo-Dashboard](https://github.com/Cap-capon/Momo-Dashboard)) spricht es über eine UART-Leitung in JSON-Zeilen.
Das Projekt im Überblick steht unten, alles Weitere in [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware).

## Was du bekommst

- **Das Programm für das Rückenmark:** Es läuft auf einem Raspberry Pi Zero 2 W im Rumpf, steuert Beine und Hals, hält das
  Gleichgewicht und löst Reflexe aus, auch wenn das Gehirn hängt.
- **Einrichtung vom Mac** mit einem Skript, Systemdienst für den Autostart, Attrappe zum Ausprobieren ohne Hardware.
- **Schnittstellen-Protokoll** zwischen Gehirn, Rückenmark und Gesicht.
- **Die Laufpolicy des Originals** (Open Duck Mini v2) zum Testen.

Voraussetzungen: Raspberry Pi Zero 2 W(H), Adafruit BNO055, Fußschalter, INA226, Feetech-Servos am Bus-Adapter und die
[Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime). Code-Kommentare sind Deutsch.

**Stand:** Laufen ist ab Werk aus. Momo ist schwerer als das Original; eine eigene Laufpolicy für Momo entsteht in
[Momo-Studio](https://github.com/Cap-capon/Momo-Studio) und ist noch nicht dabei.

**Modell knie31l (19.12.2026):** `momo_v1_knie31l_14M7.onnx` ist in `rueckenmark.json` eingetragen. Balancieren ist an Momo geprüft,
30 Sekunden frei am Boden, dabei leicht nach vorn geneigt. **Gehen kann er damit am echten Roboter nicht**, er kippt nach vorn.

## Was nicht dabei ist

- **Druckdateien:** STL, Bambu-Studio-Projekte und STEP liegen in [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware) und auf MakerWorld ([Link](https://makerworld.com/de/models/3805812)).
- **Hardware:** Alle Kaufteile stehen mit Shop-Link und Preis in der Teileliste (Repo [Momo-Dashboard](https://github.com/Cap-capon/Momo-Dashboard), Ordner `anleitung/`).
- **Support und Garantie:** Momo ist ein Hobby- und Forschungsprojekt. Die Software wird so weitergegeben, wie sie ist (Apache 2.0, ohne Gewährleistung). Fragen und Fehler gern als Issue.

## Was drin ist

| Datei | Inhalt |
|---|---|
| `rueckenmark.py` | das Programm: Steuerung, Reflexe, Akku, Kopf, Leitung zum Jetson, Laufschritt mit der Policy, Attrappe ohne Hardware |
| `rueckenmark.json` | Einstellungen (nur hier ändern, das Einrichtungsskript überschreibt die Fassung auf dem Pi) |
| `duck_config.json` | Konfiguration für die Runtime des Originals (Gelenk-Versätze) |
| `momo-rueckenmark.service` | Systemdienst: startet beim Einschalten, nach einem Absturz neu |
| `rueckenmark_einrichten.sh` | am Mac oder unter Linux: kopiert alles auf den Pi, vergleicht Prüfsummen, schaltet den Dienst ein |
| `modelle/BEST_WALK_ONNX_2.onnx` | Laufpolicy des Originals (Open Duck Mini v2, Apache 2.0) |
| `docs/Schnittstellen_Protokoll.md` | Protokoll Gehirn ↔ Rückenmark und Gehirn ↔ Gesicht (Version 0.8) |
| `LIESMICH.md` | Kurzanleitung, Verhalten, was vor dem ersten Einschalten gemessen werden muss |

## Was es tut

- Nimmt Befehle vom Jetson an (`cmd` mindestens 5 Hz, `gesture`) und meldet 20-mal je Sekunde den Zustand (`state`), dazu `event` und beim Start `ready`.
- Rechnet die Policy auf dem Pi über die [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) (Branch v2). Servo-Bus, Lagesensor, Fußschalter und ONNX kommen aus der Runtime.
- Reflexe ohne den Jetson: 500 ms ohne Befehl → stehen; STOP-Leitung vom Front-Sensor → stehen; über 50° gekippt → Servos stromlos; Akku unter 20 % → nicht mehr laufen. Nach einem Reflex läuft Momo erst wieder nach einer bewussten Freigabe durch den Jetson.
- Startet ohne Drehmoment. Kopfposen und Gesten bleiben in den Gelenkgrenzen.
- **Laufen ist ab Werk aus** (`laufen_frei: false`): Die Policy des Originals ist für dessen Gewicht trainiert, Momo ist schwerer. Freigeben erst nach Versuchen auf dem Prüfstand und mit eigener Policy aus [Momo-Studio](https://github.com/Cap-capon/Momo-Studio).

## Einrichten

Auf dem Pi: Raspberry Pi OS (Legacy, 64-bit) Lite, Benutzer `momo`, I²C und UART an, serielle Konsole und Bluetooth aus. Dann die
[Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) in eine eigene Umgebung:

```bash
sudo apt install -y git python3-venv
git clone -b v2 https://github.com/apirrone/Open_Duck_Mini_Runtime ~/Open_Duck_Mini_Runtime
python3 -m venv ~/duck-venv
~/duck-venv/bin/pip install -e ~/Open_Duck_Mini_Runtime
```

Danach am eigenen Rechner (macOS oder Linux). Das Skript holt auch die Pakete `gpiod` (Lagesensor, Fußschalter) und `smbus2`
(Akku-Messung), dafür braucht der Pi einmal Internet. Läuft der Dienst danach nicht, sagt es das und nennt den Grund:

```bash
bash rueckenmark_einrichten.sh <adresse-des-pi>
journalctl -u momo-rueckenmark -f          # auf dem Pi: Protokoll
python3 rueckenmark.py --attrappe          # ohne Hardware ausprobieren
```

Vor dem ersten Einschalten mit Beinen messen: `kopf_vorzeichen`, `bno055_achsen` (aufrecht müssen roll und pitch nahe 0
sein), `stand_pose`, `sturz_grad`, Gelenk-Versätze in `duck_config.json`. Die Einstellung `bno055_achsen` gilt für die
Einbaulage des ersten Momo.

## Lizenz

Apache 2.0 (`LICENSE`). Die Laufpolicy und die Runtime stammen aus Open Duck Mini von Antoine Pirrone (Apache 2.0), siehe `NOTICE`.

## Das Projekt Momo

![Momo im CAD, vorne](bilder/01_robot_front.jpg)

Momo ist ein etwa 49 cm großer, zweibeiniger Roboter auf Basis von [Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini)
von Antoine Pirrone. Die Beine stammen vom Original. Dazu kommen zwei Arme mit Greifern, ein Würfelkopf mit
5″-Touchdisplay als Gesicht, Kamera, Mikrofone, Lautsprecher, zwei bewegliche Antennen und ein Rucksack für ein NVIDIA Jetson.
Hören, Verstehen, Sprechen, Sehen und Gedächtnis laufen auf dem Roboter, ohne Cloud.

### Software

| Repo | Inhalt |
|---|---|
| [Momo-Dashboard](https://github.com/Cap-capon/Momo-Dashboard) | Gehirn-Software für den Jetson mit dem Dashboard im Browser, Inbetriebnahme, Firmware, Prüfsuite, Anleitungen und Teileliste |
| [Momo-Studio](https://github.com/Cap-capon/Momo-Studio) | Digitaler Zwilling: Momo als MuJoCo-Modell, Studio im Browser, Training der Laufpolicy |
| [Momo-Spine](https://github.com/Cap-capon/Momo-Spine) | Rückenmark auf dem Raspberry Pi: Laufen, Gleichgewicht, Reflexe, Leitung zum Jetson |
| [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware) | Druckdateien: STL, Bambu-Studio-Projekte und STEP-Dateien |

Die Druckdateien liegen auch auf MakerWorld ([Link](https://makerworld.com/de/models/3805812)).

### Stand

Momo ist ein laufendes Projekt, kein fertiger Bausatz.

- Komplett zusammengebaut: Beine, Rumpf, Hals, Kopf mit Gesicht, Kamera und Mikrofonen, Antennen, zwei Arme mit Greifern.
- In Betrieb: Gehirn-Software mit Dashboard (Hören, Sprechen, Sehen, Gedächtnis), Gesicht, Rückenmark.
- Laufen: Die Laufpolicy für Momo wird im digitalen Zwilling trainiert (Repo [Momo-Studio](https://github.com/Cap-capon/Momo-Studio)). Die Gelenke sind eingerichtet, ein erstes Stehmodell wird am Roboter getestet. Laufen ist am Roboter noch gesperrt.
- Greifen: mechanisch fertig, Software folgt.
- Studio und Training werden laufend weiterentwickelt; die Repositories werden aus dem Projekt neu erzeugt.

### Datenschutz

Gedächtnis, Gesichter, Stimmabdrücke und Protokolle bleiben auf dem Roboter (`/opt/momo/…`) und gehören nicht in dieses Repository.
Momo merkt sich etwas über Menschen nur mit deren Erlaubnis, im Gäste-Modus gar nichts. Ein neu eingerichteter Momo kennt
niemanden, keinen Ort und keinen Erbauer; er lernt alles selbst. Unter Einstellungen → Erweitert lässt sich sein ganzes Gedächtnis
löschen (Haken setzen, Knopf drücken, LÖSCHEN oder ERASE eintippen). Die Prüfsuite nutzt erfundene Namen.

### Herkunft und Lizenz

Basiert auf [Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini) und
[Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground) von Antoine Pirrone, Apache License 2.0.
Momo-Software, Teile und Anleitungen: Apache License 2.0 (`LICENSE`). Fremddateien und ihre Lizenzen: `NOTICE`.

Entwickelt von Steffen Huntscha (Koreva eG, Magdeburg), gedruckt bei elbe3D.

Aufbau, Hardware, Videos, Anleitungen und Mitmachen: [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware).

---

<a id="english"></a>
## Momo-Spine (English)

> **New on 19 Dec 2026, spine 1.3.28:**
> - **Stand still:** new switch "Im Stand ruhig stehen" on the "Bewegung" page, off by default. Momo then stops stepping while he
>   balances. Tested on Momo, in the stand and free on the floor.
> - **Servo measurement:** measure legs, head, arms and antennas one by one. Legs, head and antennas have been measured on Momo. The arm
>   measurement can abort because of a single wrong voltage reading, we are working on it.
> - **Antennas** are set up on the "Gelenke" page like every other joint.
> - The walking model now runs on one core instead of all of them. This should keep the Raspberry Pi cooler, we have not measured it on the Pi yet.
> - **Walking does not work yet.** On the first attempt Momo barely lifted his feet and tipped forward. "Laufen erlauben" (allow walking)
>   is off by default, leave it off until there is a new walking model.

> **Please update to spine 1.3.22.** This concerns everyone running version 1.3.18 or 1.3.19 on the Pi.
>
> Momo is our first robot and has long been part of the family. We keep building and testing, and we share what we find here. This
> time it was the line to the leg servos: after a short dropout the program could not open it again, and the legs stopped responding
> until the spine was restarted.
>
> What the update changes:
> - The servo line reopens by itself after a fault. The dashboard shows when it is missing.
>   So far we have tested this with simulated servos on a computer; Momo has not had a real fault with it yet.
> - "Laufen erlauben" (allow walking), "Hochheben stoppt das Laufen" (lifting stops walking) and "Hindernis-Sensor vorn"
>   (front obstacle sensor) can be switched
>   without cutting power to the legs.
> - The control loop keeps its rate while he balances. Before, one step in ten came late; measured on Momo it is now 1 in 3000.
> - Momo does not start walking below 20 % battery (previously 10 %).
> - The motion sensor can be set to zero if it sits slightly tilted.
>
> How to: put Momo in his stand, pull both repos (`git pull`) and run `bash inbetriebnahme/momo_update.sh`. It asks for the password
> once. Until then, if the legs stop responding, restart the spine on the Pi: `sudo systemctl restart momo-rueckenmark`. Hold Momo
> while you do, the legs lose power.

Momo-Spine is the spinal cord of Momo, a bipedal robot based on [Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini):
the program on the Raspberry Pi Zero 2 W in the body. It makes Momo walk, keeps balance and triggers reflexes without the
Jetson, and talks to the brain ([Momo-Dashboard](https://github.com/Cap-capon/Momo-Dashboard)) over UART in JSON lines.
Code comments and file names are German (*Rückenmark* = spinal cord). Project overview below; full description in [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware).

### What you get

- **The spine program:** runs on a Raspberry Pi Zero 2 W in the body, controls legs and neck, keeps balance and triggers
  reflexes, even if the brain hangs.
- **Setup from macOS or Linux** with one script, systemd unit for autostart, mock mode to try it without hardware.
- **Interface protocol** between brain, spine and face.
- **The original's walking policy** (Open Duck Mini v2) for testing.

Requirements: Raspberry Pi Zero 2 W(H), Adafruit BNO055, foot switches, INA226, Feetech servos on the bus adapter and the
[Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime). Code comments are German.

**Status:** walking is disabled by default. Momo is heavier than the original; Momo's own walking policy is being trained in
Momo-Studio and is not included yet.

**Model knie31l (19 Dec 2026):** `momo_v1_knie31l_14M7.onnx` is set in `rueckenmark.json`. Balancing is tested on Momo, 30 seconds
free on the floor, leaning slightly forward. **He cannot walk with it on the real robot**, he tips forward.

### Not included

- **Print files:** STL, Bambu Studio projects and STEP files are in [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware) and on MakerWorld ([link](https://makerworld.com/de/models/3805812)).
- **Hardware:** every purchased part with shop link and price is in the parts list (repo [Momo-Dashboard](https://github.com/Cap-capon/Momo-Dashboard), folder `anleitung/`).
- **Support and warranty:** Momo is a hobby and research project. The software is provided as is (Apache 2.0, no warranty). Questions and bugs are welcome as issues.

**Contents:** `rueckenmark.py` (control, reflexes, battery, head, link to the Jetson, policy step, hardware-free mock mode),
`rueckenmark.json` (settings), `duck_config.json` (original runtime config), `momo-rueckenmark.service` (systemd unit),
`rueckenmark_einrichten.sh` (deploy from macOS or Linux), `modelle/BEST_WALK_ONNX_2.onnx` (walking policy of the original),
`docs/Schnittstellen_Protokoll.md` (brain ↔ spine and brain ↔ face protocol, German).

**Behaviour:** accepts `cmd` (at least 5 Hz) and `gesture`, reports `state` at 20 Hz. Reflexes without the Jetson: 500 ms
without a command → stand; STOP line from the front sensor → stand; tilted over 50° → servos off; battery below 20 % → no
walking. Starts with torque off. **Walking is disabled by default** (`laufen_frei: false`): the original policy is trained
for the original's weight; Momo is heavier. Enable only after test-stand trials with a policy trained in
[Momo-Studio](https://github.com/Cap-capon/Momo-Studio).

**Setup:** Raspberry Pi OS (Legacy, 64-bit) Lite with I²C and UART enabled, serial console and Bluetooth off,
user `momo`. Install the [Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime) on the Pi:

```bash
sudo apt install -y git python3-venv
git clone -b v2 https://github.com/apirrone/Open_Duck_Mini_Runtime ~/Open_Duck_Mini_Runtime
python3 -m venv ~/duck-venv
~/duck-venv/bin/pip install -e ~/Open_Duck_Mini_Runtime
```

Then run `bash rueckenmark_einrichten.sh <pi-address>` on your computer (macOS or Linux). The script also installs `gpiod` (IMU, foot
switches) and `smbus2` (battery), so the Pi needs internet once, and it tells you if the service does not start. Try without hardware:
`python3 rueckenmark.py --attrappe`. Measure head signs, IMU axes, stand pose, fall angle and joint offsets before the first
power-on with legs.

**License:** Apache 2.0. Walking policy and runtime from Open Duck Mini by Antoine Pirrone (Apache 2.0), see `NOTICE`.

## The Momo project

Momo is a bipedal robot, about 49 cm tall, based on [Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini) by Antoine Pirrone.
The legs come from the original. Added: two arms with grippers, a cube head with a 5″ touch display as face, camera,
microphones, speakers, two moving antennas and a backpack for an NVIDIA Jetson. Listening, understanding, speaking, vision and memory
run on the robot, without cloud.

### Software

| Repo | Contents |
|---|---|
| [Momo-Dashboard](https://github.com/Cap-capon/Momo-Dashboard) | Brain software for the Jetson with the browser dashboard, bring-up, firmware, test suite, build guides and parts list |
| [Momo-Studio](https://github.com/Cap-capon/Momo-Studio) | Digital twin: Momo as a MuJoCo model, browser studio, walking-policy training |
| [Momo-Spine](https://github.com/Cap-capon/Momo-Spine) | Spinal cord on the Raspberry Pi: walking, balance, reflexes, link to the Jetson |
| [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware) | Print files: STL, Bambu Studio projects and STEP files |

The print files are also on MakerWorld ([link](https://makerworld.com/de/models/3805812)).

### Status

Momo is a work in progress, not a finished kit.

- Fully assembled: legs, body, neck, head with face, camera and microphones, antennas, two arms with grippers.
- Running: brain software with dashboard (listening, speaking, vision, memory), face, spine.
- Walking: Momo's own walking policy is trained in the digital twin (repo [Momo-Studio](https://github.com/Cap-capon/Momo-Studio)). The joints are calibrated and a first standing model is being tested on the robot. Walking is still disabled on the robot.
- Grasping: mechanics done, software to follow.
- Studio and training are under active development; the repositories are regenerated from the project.

### Privacy

Memory, faces, voice prints and logs stay on the robot (`/opt/momo/…`) and do not belong in this repository. Momo only remembers
things about people with their consent, and nothing at all in guest mode. A freshly set up Momo knows nobody, no place and no
builder; he learns everything himself. Settings → Erweitert (advanced) erases his whole memory (tick the box, press the button,
type LÖSCHEN or ERASE). The test suite uses made-up names.

### Credits and license

Based on [Open Duck Mini v2](https://github.com/apirrone/Open_Duck_Mini) and
[Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground) by Antoine Pirrone, Apache License 2.0.
Momo software, parts and documentation: Apache License 2.0 (`LICENSE`). Third-party files and their licenses: `NOTICE`. Designed by Steffen Huntscha (Koreva eG, Magdeburg, Germany), printed by elbe3D.

Architecture, hardware, videos, guides and how to contribute: [Momo-Hardware](https://github.com/Cap-capon/Momo-Hardware).
