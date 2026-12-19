#!/usr/bin/env python3
"""Rückenmark von Momo (Raspberry Pi Zero 2 W): Laufen, Reflexe, Verbindung zum Jetson.

Was es tut
  - Nimmt Befehle vom Jetson über die UART-Leitung an (Schnittstellen-Protokoll 0.8, `docs/Schnittstellen_Protokoll.md`):
    JSON-Zeilen `cmd` (mindestens 5 Hz) und `gesture`. Meldet 20-mal je Sekunde `state`, dazu `event` und beim Start `ready`.
  - Läuft mit der Policy des Originals (Open_Duck_Mini_Runtime, Branch v2). Die Bausteine der Runtime (Servo-Bus, Lagesensor,
    Fußschalter, ONNX, Bewegungsvorlage) werden importiert, nicht kopiert; die Beobachtung baut `RLWalk.get_obs` der Runtime.
    Der Regelschritt rechnet wie die Schleife in `scripts/v2_rl_walk_mujoco.py` (Phase, Policy, Aktionsverlauf, Ziel =
    Grundstellung + Aktion × Skalierung, Kopf obendrauf).
  - Reflexe ohne den Jetson: Herzschlag (500 ms ohne Befehl → stehen), STOP-Leitung vom Front-Sensor (→ stehen), Sturz
    (→ Servos stromlos), Akku (→ nicht mehr laufen). Nach einem Reflex läuft Momo erst wieder, wenn der Jetson einmal etwas
    anderes als `walk` geschickt hat (bewusste Freigabe) und der Anlass vorbei ist.
  - Startet ohne Drehmoment und schaltet die Servos erst mit dem ersten Befehl ein.
    (Modul `gelenke.py`, angelernt im Dashboard). Ohne gültige Datei bleiben die Servos stromlos (`not_calibrated`). Jedes Ziel,
    auch das der Laufpolicy, wird auf die Grenzen begrenzt. Beim Einschalten hält er zuerst die Ist-Lage und fährt dann langsam
    (`einschalt_max_rad_s`) in die Stehpose, statt in einem Sprung. Werkstatt-Befehle (`werkstatt`) für das Dashboard: lesen,
    ein Gelenk langsam wackeln, stromlos, Gelenk-Datei übernehmen – nur wenn die Servos stromlos sind.
  - Hals am Jetson: Hals und Kopf (IDs 30–33)
    hängen an einem eigenen Bus-Adapter am Jetson, der Kopf folgt dort mit der Kamera den Menschen. Das Rückenmark liest und stellt
    nur die 10 Bein-Servos (`BeinIO`). Die Policy arbeitet weiter mit 14 Gelenken: Hals und Kopf bekommt sie als gemeldete
    Stellung (`{"t":"kopf","ist":{…}}` vom Jetson, rad), ihre Kopf-Ausgabe geht an keinen Servo. Ohne Meldung gilt die zuletzt
    gemeldete Stellung (der Kopf hält sie mit eigenem Drehmoment), vor der ersten Meldung die Grundstellung. Laufen hängt so nicht
    am Jetson. Eingerichtet sein müssen nur die 10 Bein-Gelenke; Hals und Kopf richtet der Jetson ein.
    jederzeit), `lage_kalib_speichern`, `lage_kalib_laden`, `lage_achsen` (nur bei stromlosen Servos). Kalibrierdatei im Format
    der Runtime (`lage.py`). Was das Dashboard einstellt, steht in `momo_einstellungen.json` über rueckenmark.json
    (`eigene_einstellungen.py`); das Einrichtungsskript überschreibt die Datei nie.
  - Auslauf beim Funkabriss (seit 1.3.1, `herzschlag_auslauf_s`, Vorgabe 0 = aus): fällt der Herzschlag beim Laufen aus, läuft die
    Policy so lange mit Fahrbefehl 0 weiter, dann steht er und ist gesperrt. Aus dem Schritt sofort in die starre Stehpose kippte er
    im Zwilling nach vorn. Alle anderen Reflexe greifen auch im Auslauf sofort; ein `walk` im Auslauf setzt das Laufen nicht fort.
  - Fehler beim Laufen (seit 1.3.2): Policy-Ausnahme, Policy ohne Antwort, 5 Takte ohne brauchbares Ziel (ungültige Zahl, Servos
    nicht lesbar) oder Lagesensor ohne neue Werte → Stehpose mit voller Steifigkeit, Sperre `ausfall`, Ereignis `walk_abgebrochen`.
    Die Policy rechnet in einem eigenen Thread, damit die Reflexe weiterlaufen, wenn sie hängt; den Servo-Bus benutzt nur der
    Takt. Stromlos wird wiederholt, auch beim Start und beim Beenden (SIGTERM).
  - systemd überwacht den Takt (seit 1.3.3, WatchdogSec): bleibt er hängen, beendet es das Programm, `stromlos.py` schaltet die
    Servos ab und das Programm startet neu.

  - Beine spüren: Jede fünfte `state`-Meldung trägt die gelesene
    Stellung der 10 Bein-Gelenke (`beine`, Grad wie im Bauplan), bei Kraft das gestellte Ziel (`beine_ziel`), das Alter der Lesung
    (`beine_alter`, s), `beine_seq` und `beine_einschalt` (fährt gerade in die Stehpose). Beim Laufen liest die Policy die Beine
    ohnehin in jedem Takt (hier nur mitgeschrieben). Selbst liest das Rückenmark sie nur stromlos (höchstens alle BEIN_LESEN_S),
    nie mit Kraft (ein stummer Servo hielte den Takt bis 1 s an und damit die Reflexe), nie in der Werkstatt oder während das
    Dashboard Gelenke liest. Dauert ein Lesen länger als BEIN_LANGSAM_S oder schlägt es fehl, liest es bis zum nächsten neuen Bus
    nicht mehr selbst. Nur lesen: an Zielen und Reflexen ändert sich nichts.

  - Nullabgleich des Lagesensors:
    `lage_null` in momo_einstellungen.json hält die Schwerkraft bei geradem Rumpf. Kreisel und Beschleunigung für Policy und
    Dashboard werden um diese höchstens 10° gedreht. Die Sturzerkennung liest weiter die Winkel des Chips ohne Abgleich. Eine neue
    Einbaulage löscht ihn. Werkstatt-Befehl `lage_null` nur bei stromlosen Servos.

  - Aktionsverlauf wie im Training (seit 1.3.19, `aktion_wie_training` in rueckenmark.json, ab Werk aus): Die Policy sieht ihre
    letzten drei Aktionen in derselben Reihenfolge wie im Training, also einen Takt älter als bisher. Nicht im Dashboard.

  - Mitschrift (seit 1.3.21, `mitschrift`, ab Werk an, gilt sofort): Solange die Policy die Beine stellt, hält ein Ringpuffer je Takt
    ihren ganzen Eingang, ihre Ausgabe, Gelenk-Soll und Gelenk-Ist fest. Geschrieben wird nach dem Lauf in einem eigenen Faden nach
    `mitschriften/`. Der Jetson holt die Dateien über vital.py ab. Nur mitlesen: ein Fehler darin beendet die Mitschrift, nicht den Lauf.

    und das Schreiben auf die Schnittstelle laufen darum in eigenen Fäden, die Servotemperaturen kommen beim Laufen einzeln.
    „gesundheit“ nennt in `takt_teile_ms`, in welchem Abschnitt späte Takte ihre Zeit verlieren.

  - Schrittuhr anhalten (seit 1.3.23, `phase_halten` in rueckenmark.json, ab Werk aus): Ohne Fahrbefehl
    lief die Schrittuhr der Policy weiter, Momo wackelte am Boden mit 1,9 Hz. Mit `phase_halten` = 13 läuft sie ohne Fahrbefehl bis
    Phase 13 und bleibt dort stehen, mit Fahrbefehl läuft sie von dort weiter. Nicht einschalten, bevor die Beschleunigungs-Grenze
    der Beinservos geklärt ist: Im Zwilling stürzt er damit bei 10 V beim Gehen öfter. Nicht im Dashboard.

  - Beinservos einzeln vermessen: Werkstatt-Befehl `vermessen`, nur in der Stehpose mit beiden
    Füßen in der Luft. Ablauf, Abbruchgründe und Servoleitung in servotest.py. Je Gelenk eine Mitschrift mit `art` „servotest“.
    Klemmt ein Gelenk oder schweigt ein Servo, werden alle stromlos; wieder an gehen sie erst nach einem torque_off.

Sicherheit: Laufen und Reflexe hängen nie an der KI. Der Not-Aus (XT60-Brücke) schaltet den ganzen Roboter ab.
Laufen ist ab Werk aus (`laufen_frei` in rueckenmark.json): Die Policy des Originals ist für dessen Gewicht trainiert, Momo
ist schwerer. Freigeben erst nach Versuchen auf dem Prüfstand.

Aufruf: python3 rueckenmark.py            (auf dem Pi, normalerweise als Dienst momo-rueckenmark)
        python3 rueckenmark.py --attrappe (ohne Hardware: Steuerung und Leitung mit nachgestellten Teilen)
"""
import collections
import contextlib
import gc
import hashlib
import json
import math
import os
import queue
import signal
import socket
import sys
import threading
import time

HIER = os.path.dirname(os.path.abspath(__file__))
if HIER not in sys.path: sys.path.insert(0, HIER)
import gelenke as G                                  # noqa: E402  (nur Standardbibliothek)
import lage as L                                     # noqa: E402
import servotest                                      # noqa: E402
import eigene_einstellungen as E                     # noqa: E402
FW = "1.3.28"
MODI = ("stand", "walk", "sit", "crouch", "pause", "torque_off")
GESTEN = ("nod", "shake", "tilt_left", "tilt_right", "look_up", "look_down", "recoil")
KOPF_GRENZEN = {"neck_pitch": (-20, 35), "head_pitch": (-40, 45), "head_yaw": (-35, 35), "head_roll": (-30, 30)}
KOPF_SUMME = (-30, 20)                     # Hals + Kopf nicken zusammen
AUSLAUF_MAX_S = 3.0                        # ohne Jetson sieht niemand Hindernisse, länger läuft er auch bei einem Tippfehler nicht weiter
POLICY_LUECKE = 5                          # ab so vielen Takten ohne brauchbares Ziel hält er an; ein einzelner Lesefehler am Bus nicht
WERK_NACH_S = 1.5                          # Werkstatt: so lange am Ende den Start halten, bis das Gelenk dort ist
BUS_FOLGE = 5                              # ab so vielen Busfehlern hintereinander neu verbinden, vorher im nächsten Takt wiederholen
POLICY_FRIST_S = 0.2                       # so lange wartet der Takt auf die Policy: wie sturz_halte_s, der Sturzreflex kommt kaum später
BEIN_LESEN_S = 0.5                         # Beine spüren (1.3.18): im Stand/stromlos höchstens so oft selbst lesen
BEIN_LANGSAM_S = 0.03                      # dauert ein Lesen länger (stummer Servo, Busfehler): bis zum neuen Bus nicht mehr selbst lesen
STAND_FOLGE = 5                            # Mitschrift im Stand: erst nach so vielen langsamen oder gescheiterten Lesungen hintereinander aus
STAND_SEHR_LANGSAM_S = 0.1                 # dauert eine einzige so lange, sofort aus: sie hielte den Takt auf
BEIN_WERK_S = 2.0                          # so lange nach einem Werkstatt-„lesen“ nicht selbst lesen (Dashboard richtet ein)
BEIN_MELDEN_JEDE = 5                       # jede fünfte state-Meldung trägt die Beine (bei zustand_hz 20: 4-mal je Sekunde)
POLICY_VOR_S = 10.0                        # Probelauf beim Laden, stromlos: ONNX Runtime legt dabei ihre Puffer an
SCHLECHT_FENSTER, SCHLECHT_MAX = 50, 10    # so viele schlechte von so vielen Takten: auch verstreut heißt das, er läuft nicht geregelt
STUMM_WDH_S = 3.0                          # so oft wird beim Einrichten ein stummer Servo noch einmal gefragt
BUS_WEG_S = 0.2                            # wie LAGE_ALT_S; nach Zeit, weil ein stummer Servo schon einen Takt 1 bis 2 s aufhält
STROMLOS_WDH_S = 0.5                       # der Bus quittiert das Abschalten nicht (Sync-Write), ein verlorenes Telegramm fiele nicht auf
BEENDEN_S = 2.0                            # unter TimeoutStopSec (5 s) im Dienst, dahinter folgt noch stromlos.py
ENDE = (SystemExit, KeyboardInterrupt)     # alles andere fängt der Takt, auch PanicException aus rustypot (eine BaseException)
ERDE_MIN = 1.0                             # m/s²: so wenig misst ein arbeitender Sensor nur im freien Fall
LAGE_ALT_S = 0.2                           # Höchstalter der Lage: vier Leseversuche (alle 0,05 s), nicht länger als sturz_halte_s
MITSCHRIFT_S = 30.0                        # Ringpuffer: so viel vom Ende eines Laufs bleibt
MITSCHRIFT_DATEIEN = 20                    # ältere werden gelöscht, je Datei rund 1 MB
KOPF_SUMME_ROLL = (-20, 15)                # unter −20° Summe höchstens ±15° rollen
# Ladezustand einer Li-Ion-Zelle (NMC) in Ruhe: (Spannung, Prozent). MESSEN: an den Molicel M65A nachmessen.
ZELLE_OCV = [(3.20, 0), (3.40, 5), (3.50, 10), (3.60, 20), (3.70, 35), (3.80, 50), (3.90, 65), (4.00, 80), (4.10, 90), (4.20, 100)]


EIGEN = {"werte": {}, "fehler": []}       # was aus momo_einstellungen.json gilt (nur beim echten Start ohne Pfad)


def lade_konfig(pfad=None):
    with open(pfad or os.path.join(HIER, "rueckenmark.json"), encoding="utf-8") as f:
        k = json.load(f)
    k = {n: v for n, v in k.items() if not n.startswith("_")}
    if pfad is None:
        EIGEN["werte"], EIGEN["fehler"] = E.laden(os.path.join(HIER, E.DATEI))
        for f in EIGEN["fehler"]: print("  eigene Einstellung übergangen:", f, flush=True)
        k = E.anwenden(k, EIGEN["werte"])
    return k


def pfad(p):
    """~ und relative Pfade (zum Ordner dieses Programms) auflösen."""
    p = os.path.expanduser(p)
    return p if os.path.isabs(p) else os.path.join(HIER, p)


# ---------------------------------------------------------------------------------------------------- Kopf

def _endlich(v):
    """Endliche Zahl? Eine Ganzzahl jenseits von float (400 Stellen in einer Nachricht) löst in isfinite OverflowError aus."""
    if isinstance(v, bool) or not isinstance(v, (int, float)): return False
    try: return math.isfinite(v)
    except OverflowError: return False


def _zahl_oder(v, vorgabe):
    """Zahl aus einer Nachricht: fehlt sie, die Vorgabe; ist sie keine endliche Zahl, None."""
    if v is None: return vorgabe
    return float(v) if _endlich(v) else None


def endliche_werte(m):
    """Zahlen eines cmd: vx, vy, wz und Kopf pitch/yaw/roll (fehlend = 0). → dict oder None, wenn eine davon keine endliche
    Zahl ist (NaN, unendlich, Text, Wahrheitswert). Ein solcher Befehl wird ganz verworfen, nicht teilweise übernommen."""
    h = m.get("head")
    if h is None: h = {}
    if not isinstance(h, dict): return None
    aus = {}
    for k, q in (("vx", m), ("vy", m), ("wz", m), ("pitch", h), ("yaw", h), ("roll", h)):
        v = q.get(k)
        if v is None: v = 0.0
        if not _endlich(v): return None
        aus[k] = float(v)
    return aus


def kopf_begrenzen(nick, gier, roll, hals=0.0):
    """Kopfpose in Grad in die Gelenkgrenzen holen (wie gesten.regelverstoesse). → (hals, nick, gier, roll) in Grad."""
    c = lambda v, g: max(g[0], min(g[1], v))
    hals, nick, gier, roll = (float(v) if isinstance(v, (int, float)) and math.isfinite(v) else 0.0 for v in (hals, nick, gier, roll))
    hals, nick = c(hals, KOPF_GRENZEN["neck_pitch"]), c(nick, KOPF_GRENZEN["head_pitch"])
    gier, roll = c(gier, KOPF_GRENZEN["head_yaw"]), c(roll, KOPF_GRENZEN["head_roll"])
    s = hals + nick
    if s > KOPF_SUMME[1]: nick -= s - KOPF_SUMME[1]
    elif s < KOPF_SUMME[0]: nick += KOPF_SUMME[0] - s
    nick = c(nick, KOPF_GRENZEN["head_pitch"])
    if hals + nick < KOPF_SUMME_ROLL[0]: roll = c(roll, (-KOPF_SUMME_ROLL[1], KOPF_SUMME_ROLL[1]))
    if hals > 35 and abs(roll) > 15: roll = math.copysign(15, roll)
    return hals, nick, gier, roll


def geste_pose(name, t, anzahl=1, tempo=1.0):
    """Kopfpose einer Geste zur Zeit t (s seit Beginn), Grad, Vorzeichen wie gesten.py (nicken + = nach oben, gieren und rollen
    + = nach links). → (hals, nick, gier, roll) oder None, wenn die Geste vorbei ist."""
    tempo = max(0.25, min(3.0, float(tempo or 1.0))); anzahl = max(1, min(5, int(anzahl or 1)))
    t = t * tempo
    if name in ("nod", "shake"):                       # Schwünge: je 0,6 s ein Hin und Her
        if t >= 0.6 * anzahl: return None
        w = math.sin(2 * math.pi * t / 0.6)
        return (0.0, -12.0 * w, 0.0, 0.0) if name == "nod" else (0.0, 0.0, 20.0 * w, 0.0)
    halten = {"tilt_left": (0.0, 0.0, 0.0, 20.0), "tilt_right": (0.0, 0.0, 0.0, -20.0), "look_up": (0.0, 18.0, 0.0, 0.0),
              "look_down": (0.0, -25.0, 0.0, 0.0), "recoil": (0.0, 15.0, 0.0, 0.0)}.get(name)
    if halten is None: return None
    hin, dauer = (0.15, 0.6) if name == "recoil" else (0.4, 1.4)      # hin, stehen, zurück
    if t >= dauer: return None
    f = min(1.0, t / hin, (dauer - t) / hin)
    return tuple(v * f for v in halten)


# ---------------------------------------------------------------------------------------------------- Akku


def vital_schluessel(datei=None):
    """Schlüssel für vital.json. Gleiche Datei und Regel wie vital.schluessel:
    beim ersten Mal anlegen, nur für den Nutzer lesbar. → str oder None."""
    datei = datei or os.environ.get("MOMO_VITAL_SCHLUESSEL", os.path.join(os.path.dirname(os.path.abspath(__file__)), "vital_schluessel"))
    import secrets
    for _ in range(2):
        try:
            with open(datei, encoding="utf-8") as f: s = f.read().strip()
            if s: return s
        except FileNotFoundError: pass
        except OSError: return None
        try:
            tmp = f"{datei}.{os.getpid()}"
            fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            try: os.write(fd, secrets.token_hex(32).encode())
            finally: os.close(fd)
            try: os.link(tmp, datei)
            except FileExistsError: pass
            finally: os.unlink(tmp)
        except OSError: return None
    return None

class Akku:
    """Ladezustand aus Spannung und mitgezählter Ladung (INA226). Beim ersten Wert aus der Spannung (Innenwiderstand
    herausgerechnet), danach die Ladung mitzählen und bei kleinem Strom langsam zur Spannung hin nachführen."""

    def __init__(self, zellen=3, kapazitaet_ah=6.5, innenwiderstand_ohm=0.06, warnungen=(30, 15, 10), **_):
        self.zellen, self.kap, self.ri = zellen, kapazitaet_ah, innenwiderstand_ohm
        self.warnungen = sorted(warnungen, reverse=True)
        self.pct, self.t, self.gewarnt = None, None, set()

    def aus_spannung(self, v, a):
        u = (v + max(0.0, a) * self.ri) / self.zellen
        if u <= ZELLE_OCV[0][0]: return 0.0
        for (u1, p1), (u2, p2) in zip(ZELLE_OCV, ZELLE_OCV[1:]):
            if u <= u2: return p1 + (p2 - p1) * (u - u1) / (u2 - u1)
        return 100.0

    def messen(self, v, a, jetzt):
        """v, a: Busspannung und Strom (A, + = Verbrauch). → (Prozent, [Ereignisse])."""
        p_v = self.aus_spannung(v, a)
        if self.pct is None: self.pct = p_v
        else:
            dt = max(0.0, min(5.0, jetzt - self.t))
            self.pct -= a * dt / 3600.0 / self.kap * 100.0
            self.pct += (p_v - self.pct) * min(1.0, dt / 600.0)      # Zählfehler langsam zur Spannung hin ausgleichen
        self.pct, self.t = max(0.0, min(100.0, self.pct)), jetzt
        ev = []
        for w in self.warnungen:
            if self.pct <= w and w not in self.gewarnt:
                self.gewarnt.add(w); ev.append({"t": "event", "name": "battery_low", "v": round(v, 2), "akku_pct": int(round(self.pct))}); break
            if self.pct > w + 5: self.gewarnt.discard(w)
        return self.pct, ev


# ---------------------------------------------------------------------------------------------------- Steuerung (ohne Hardware)

class Steuerung:
    """Entscheidet aus Befehlen und Sensoren, was der Körper tut. Rein rechnerisch, damit sich jede Regel ohne Hardware prüfen
    lässt. Zeiten in Sekunden (time.monotonic())."""

    def __init__(self, k):
        self.k = k
        self.wunsch, self.cmd_t, self.seq = None, None, None
        self.geschw = (0.0, 0.0, 0.0)                  # was an die Policy geht (geglättet, falls eingestellt)
        self.geschw_ziel = (0.0, 0.0, 0.0)             # was der Jetson zuletzt wollte (begrenzt)
        self.t_schritt = None
        self.hoch_seit, self.hochgehoben = None, False
        self.blind_seit = None
        self.kopf = (0.0, 0.0, 0.0)                    # nick, gier, roll in Grad
        self.geste = None                              # (name, beginn, anzahl, tempo)
        self.fehlt = None                              # was zum Laufen fehlt, vor jedem Schritt gesetzt
        self.sperre = None                             # None | "stop" | "herzschlag" | "sturz" | "hochgehoben" | "ausfall" | "akku"
        self.stop_aktiv = self.sturz = self.kippt = False
        self.kipp_seit = None
        self.herz_gemeldet = False
        self.auslauf_bis = None                        # Ende des Auslaufs (Herzschlag weg oder Akku leer beim Laufen), None = keiner
        self.auslauf_akku = False                      # der laufende Auslauf kommt vom leeren Akku
        self.akku_ausgelaufen = False                  # dieser Lauf ist schon einmal wegen leerem Akku ausgelaufen
        self.gemeldet = set()                          # einmalige Hinweise je Anlass
        self.modus = "torque_off"

    def _ereignis(self, schluessel, **felder):
        if schluessel in self.gemeldet: return []
        self.gemeldet.add(schluessel)
        return [dict({"t": "event"}, **felder)]

    def befehl(self, m, jetzt):
        """Eine Nachricht vom Jetson (bereits als dict). → [Ereignisse]."""
        if m.get("t") == "gesture":
            if m.get("name") not in GESTEN: return []
            anzahl, tempo = _zahl_oder(m.get("count"), 1.0), _zahl_oder(m.get("speed"), 1.0)
            if anzahl is None or tempo is None:        # geste_pose rechnet damit in jedem Takt: ungültig hielte es alle Takte an
                return self._ereignis("bad_gesture", name="bad_value", grund="Geste mit ungültiger Zahl verworfen")
            self.gemeldet.discard("bad_gesture")
            self.geste = (m["name"], jetzt, anzahl, tempo)
            return []
        if m.get("t") != "cmd" or m.get("mode") not in MODI: return []
        werte = endliche_werte(m)
        if werte is None:                              # NaN/unendlich/kein Zahlwert: Befehl verwerfen.
            if "bad_value" not in self.gemeldet:       # Kein neuer Herzschlag: bleibt es dabei, greift nach 500 ms der Reflex.
                self.gemeldet.add("bad_value")
                return [{"t": "event", "name": "bad_value", "grund": "Befehl mit ungültiger Zahl verworfen"}]
            return []
        self.gemeldet.discard("bad_value")
        self.cmd_t, self.seq, self.herz_gemeldet = jetzt, m.get("seq"), False
        self.wunsch = m["mode"]
        # Ein „walk“ im Auslauf setzt das Laufen nicht fort, sonst hielte ihn bei flatterndem Funk ein Befehl alle 2 s dauerhaft in
        # Fahrt. Jeder andere Befehl ist die bewusste Freigabe und beendet den Auslauf sofort.
        if self.wunsch != "walk": self.auslauf_bis = None
        g = self.k["geschw_grenzen"]
        c = lambda v, b: max(b[0], min(b[1], v))
        if self.auslauf_bis is None:
            self.geschw_ziel = (c(werte["vx"], g["vx"]), c(werte["vy"], g["vy"]), c(werte["wz"], g["wz"]))
            if self.k.get("policy_nur_stehen"): self.geschw_ziel = (0.0, 0.0, 0.0)
            if not self._glaettet(): self.geschw = self.geschw_ziel
        self.kopf = tuple(math.degrees(werte[n]) for n in ("pitch", "yaw", "roll"))
        if self.wunsch != "walk":                      # bewusste Freigabe nach einem Reflex
            if self.sperre in ("herzschlag", "ausfall", "akku", "vermessung"): self.sperre = None
            elif self.sperre == "vermessung_aus" and self.wunsch == "torque_off": self.sperre = None
            elif self.sperre == "stop" and not self.stop_aktiv: self.sperre = None
            elif self.sperre == "sturz" and not self.sturz: self.sperre = None
            elif self.sperre == "hochgehoben" and not self.hochgehoben: self.sperre = None
            self.gemeldet.discard("walk_unavailable")
        if self.wunsch not in ("sit", "crouch"): self.gemeldet.discard("mode_unavailable")
        return []

    def _glaettet(self):
        r = self.k.get("anfahr_rampe") or {}
        return self.k.get("stick_glaetten", 1.0) < 1.0 or any((r.get(n) or 0) > 0 for n in ("vx", "vy", "wz"))

    def _auslauf_s(self, schluessel="herzschlag_auslauf_s"):
        """Dauer des Auslaufs, höchstens AUSLAUF_MAX_S. Keine gültige Zahl → 0 (sofort stehen, altes Verhalten)."""
        a = _zahl_oder(self.k.get(schluessel), 0.0)
        return 0.0 if a is None else max(0.0, min(AUSLAUF_MAX_S, a))

    def _geschw_nachfuehren(self, dt):
        """Fahrbefehl je Takt zum Ziel nachführen wie Microduck robotd: erst glätten (cmd += a · (Ziel − cmd)), dann die Änderung
        je Achse auf die Anfahrrampe (m/s² bzw. rad/s²) begrenzen. Ohne beides gilt das Ziel sofort."""
        a, r = self.k.get("stick_glaetten", 1.0), self.k.get("anfahr_rampe") or {}
        neu = []
        for i, n in enumerate(("vx", "vy", "wz")):
            alt, ziel = self.geschw[i], self.geschw_ziel[i]
            w = alt + a * (ziel - alt) if a < 1.0 else ziel
            rampe = r.get(n) or 0
            if rampe > 0: w = alt + max(-rampe * dt, min(rampe * dt, w - alt))
            neu.append(w)
        self.geschw = tuple(neu)

    def schritt(self, jetzt, stop_leitung, lage, akku_pct, laufen_moeglich, eingerichtet=None, fuesse=None, laeuft=None, ausfall=None, blind=False):
        """Ein Regeltakt. lage: (roll, pitch, yaw) in rad oder None. eingerichtet: None (nicht geprüft) oder (ok, grund) aus der
        Gelenk-Datei. fuesse: [links, rechts] 1 = Boden oder None. laeuft: stellt die Policy gerade wirklich die Beine (None =
        unbekannt, dann gilt der Modus). ausfall: Grund, warum das Laufen seit dem letzten Takt abgebrochen ist, oder None.
        blind: Der Lagesensor liefert nichts, ein Sturz wäre nicht erkennbar.
        → (modus, [Ereignisse])."""
        k, ev = self.k, []
        dt = 0.0 if self.t_schritt is None else max(0.0, min(0.2, jetzt - self.t_schritt))
        self.t_schritt = jetzt
        if self._glaettet(): self._geschw_nachfuehren(dt)
        # Hochgehoben (wie Microduck „picked up“, abschaltbar, Vorgabe aus): beide Füße länger als hochgehoben_s ohne Boden
        # → nicht laufen, bis er wieder steht und der Jetson einmal etwas anderes als walk geschickt hat.
        if k.get("hochgehoben_halt") and fuesse is not None and not any(fuesse):
            self.hoch_seit = jetzt if self.hoch_seit is None else self.hoch_seit
            if jetzt - self.hoch_seit >= k.get("hochgehoben_s", 0.5): self.hochgehoben = True
        else:
            self.hoch_seit, self.hochgehoben = None, False
        # Herzschlag
        weg = self.cmd_t is not None and jetzt - self.cmd_t > k["herzschlag_s"]
        if weg and not self.herz_gemeldet:
            self.herz_gemeldet = True; ev.append({"t": "event", "name": "heartbeat_lost"})
            # Nach einem Sturz bleibt dessen Sperre: sie hält die Servos stromlos, die des Herzschlags ließe ihn aufstehen.
            if self.wunsch == "walk" and self.auslauf_bis is None and self.sperre != "sturz":
                # Ab dem letzten Befehl gerechnet, damit ein hängender Takt den Auslauf nicht verlängert. Beim Einschalten ist der
                # Modus schon „walk“, die Policy läuft aber noch nicht: dann kein Auslauf.
                dauer = self._auslauf_s(); ende = self.cmd_t + k["herzschlag_s"] + dauer
                if dauer > 0 and jetzt < ende and self.modus == "walk" and laeuft is not False:
                    self.auslauf_bis, self.auslauf_akku = ende, False
                    # Sofort 0, an Glättung und Anfahrrampe vorbei: eine flache Rampe bremste sonst länger, als der Auslauf dauert.
                    self.geschw = self.geschw_ziel = (0.0, 0.0, 0.0)
                else: self.sperre = "herzschlag"
        im_auslauf = self.auslauf_bis is not None and jetzt < self.auslauf_bis and laeuft is not False
        # Sturz: gekippt über sturz_grad (sturz_halte_s lang); wieder aufrecht erst unter aufrecht_grad. Gekippt aus dem Stehen
        # oder Laufen heraus ist ein Sturz (Servos stromlos, Sperre); gekippt ohne Drehmoment (getragen, liegt auf dem Tisch)
        # schaltet er nur nicht ein.
        zu_schraeg = False
        if lage is not None:
            kipp = max(abs(lage[0]), abs(lage[1]))
            zu_schraeg = kipp > math.radians(k["sturz_grad"])
            if zu_schraeg:
                self.kipp_seit = self.kipp_seit if self.kipp_seit is not None else jetzt
                if jetzt - self.kipp_seit >= k["sturz_halte_s"]: self.kippt = True
            elif kipp < math.radians(k["aufrecht_grad"]):
                self.kipp_seit, self.kippt = None, False
        if self.kippt and not self.sturz and self.modus in ("stand", "walk"):
            self.sturz, self.sperre = True, "sturz"; ev.append({"t": "event", "name": "fall"})
        if self.sturz and not self.kippt: self.sturz = False
        # STOP-Leitung
        if stop_leitung and not self.stop_aktiv:
            self.stop_aktiv = True
            if self.modus == "walk": self.sperre = "stop"; ev.append({"t": "event", "name": "stop_reflex", "source": "front"})
        elif not stop_leitung: self.stop_aktiv = False
        # Modus
        w = self.wunsch or "torque_off"
        # Mitten im Laufen ausgefallen: gesperrt, sonst liefe er mit dem nächsten Takt oder nach dem Neuverbinden von selbst weiter.
        if w == "walk" and self.modus == "walk" and self.sperre is None and (ausfall or not laufen_moeglich):
            self.sperre = "ausfall"
            ev.append({"t": "event", "name": "walk_abgebrochen", "grund": ausfall or self.fehlt or "Policy, Lagesensor oder Servo-Bus ausgefallen"})
        # Akku leer beim Laufen: ausgelaufen wird nur, wenn kein anderer Reflex ansteht. STOP, hochgehoben, Sturz und Ausfall halten sofort an.
        # Ohne gültige Grenze in der JSON gilt der Akku als leer: kein Laufen, aber stand und torque_off müssen weiter gehen.
        akku_grenze = _zahl_oder(k["akku"].get("laufen_ab_prozent"), None)
        akku_leer = akku_pct is not None and (akku_grenze is None or akku_pct <= akku_grenze)
        akku_auslauf = self._auslauf_s("akku_auslauf_s")
        if (akku_leer and akku_auslauf > 0 and w == "walk" and self.modus == "walk" and self.auslauf_bis is None and not weg and self.sperre is None
                and laeuft is not False and not self.hochgehoben and k["laufen_frei"] and not self.akku_ausgelaufen):
            self.auslauf_bis, self.auslauf_akku, im_auslauf = jetzt + akku_auslauf, True, True
            self.akku_ausgelaufen = True
            self.geschw = self.geschw_ziel = (0.0, 0.0, 0.0)
            ev.append({"t": "event", "name": "walk_abgebrochen", "grund": "Akku zu leer, läuft aus"})
        if w == "walk" and (weg or self.auslauf_bis is not None) and not im_auslauf: w = "stand"
        if w in ("sit", "crouch"):
            ev += self._ereignis("mode_unavailable", name="mode_unavailable", mode=w, grund="noch keine Bewegung dafür"); w = "stand"
        if w == "pause": w = "stand"
        if w == "walk" and self.hochgehoben and self.sperre is None:
            self.sperre = "hochgehoben"; ev.append({"t": "event", "name": "picked_up"})
        if w == "walk":
            grund = ("Laufen nicht freigegeben (laufen_frei)" if not k["laufen_frei"] else (self.fehlt or "Policy, Lagesensor oder Servo-Bus fehlen") if not laufen_moeglich
                     else "Akku zu leer" if akku_leer and not (im_auslauf and akku_auslauf > 0)
                     else "STOP-Leitung aktiv" if self.stop_aktiv else f"gesperrt ({self.sperre}), erst ein anderer Befehl als walk" if self.sperre else None)
            if grund:
                ev += self._ereignis("walk_unavailable", name="walk_unavailable", grund=grund); w = "stand"
        # Aus dem stromlosen Zustand schaltet er nur ein, wenn er gerade steht – ohne die Wartezeit, sonst stünden die Servos
        # 0,2 s unter Strom, während er noch liegt.
        liegt = self.kippt or (self.modus == "torque_off" and zu_schraeg)
        if liegt and w != "torque_off" and not self.sturz:
            ev += self._ereignis("not_upright", name="not_upright", grund="liegt oder wird getragen: Servos bleiben aus")
        if not liegt: self.gemeldet.discard("not_upright")
        if liegt or self.sperre in ("sturz", "vermessung_aus"): w = "torque_off"
        # Ohne Lage nicht einschalten: er könnte liegen. Steht er schon, bleibt er steif stehen, außer lage_weg_stromlos_s ist gesetzt.
        self.blind_seit = (jetzt if self.blind_seit is None else self.blind_seit) if blind else None
        if blind:
            grenze = _zahl_oder(k.get("lage_weg_stromlos_s"), None)
            if self.modus == "torque_off" or (grenze is not None and jetzt - self.blind_seit >= grenze):
                if w != "torque_off": ev += self._ereignis("ohne_lage", name="not_upright", grund="Lagesensor liefert nichts: Servos bleiben aus")
                w = "torque_off"
        else: self.gemeldet.discard("ohne_lage")
        # Ohne eingerichtete Gelenke (Versatz, Richtung, Grenzen) nie Drehmoment: er würde mit falscher Nullstellung losfahren.
        if eingerichtet is not None and not eingerichtet[0]:
            if w != "torque_off": ev += self._ereignis("not_calibrated", name="not_calibrated", grund=eingerichtet[1] or "Gelenke nicht eingerichtet")
            w = "torque_off"
        elif eingerichtet is not None: self.gemeldet.discard("not_calibrated")
        # Auslauf vorbei, Policy stellt nicht mehr oder von einem anderen Reflex beendet: in jedem Fall gesperrt. Akku und fehlende Teile setzen selbst keine
        # Sperre, ohne diese liefe er danach auf „walk“ von selbst wieder los.
        if self.auslauf_bis is not None and w != "walk":
            ev.append({"t": "event", "name": "akku_auslauf_ende" if self.auslauf_akku else "heartbeat_auslauf_ende", "abgebrochen": jetzt < self.auslauf_bis})
            self.auslauf_bis = None
            if self.sperre is None: self.sperre = "akku" if self.auslauf_akku else "herzschlag"
        # Erst wenn er wirklich nicht mehr läuft: „stand“ und „walk“ im selben Takt (gestaute Zeilen) starteten sonst den Auslauf neu.
        if w != "walk": self.akku_ausgelaufen = False
        self.modus = w
        return w, ev

    def kopf_ziel(self, jetzt):
        """Kopfpose in Grad (hals, nick, gier, roll), begrenzt. Eine laufende Geste ersetzt die Kopfpose aus dem Befehl."""
        n, g, r = self.kopf
        if self.geste:
            p = geste_pose(self.geste[0], jetzt - self.geste[1], self.geste[2], self.geste[3])
            if p is None: self.geste = None
            else: return kopf_begrenzen(p[1], p[2], p[3], p[0])
        return kopf_begrenzen(n, g, r)


# ---------------------------------------------------------------------------------------------------- Leitung zum Jetson

class Leitung:
    """JSON-Zeilen über die UART-Leitung. Kaputte Zeilen werden verworfen, nie das Programm."""
    MAX = 1024

    def __init__(self, port=None, baud=115200, geraet=None):
        if geraet is None:
            import serial
            geraet = serial.Serial(port, baud, timeout=0)
            self.raus = queue.Queue(maxsize=200)
        else: self.raus = None                         # Prüfungen: sofort schreiben
        self.g, self.puffer, self.sperre, self.verworfen = geraet, b"", threading.Lock(), 0
        if self.raus is not None: threading.Thread(target=self._schreiben, daemon=True).start()

    def lesen(self):
        try:
            n = self.g.in_waiting
            if n: self.puffer += self.g.read(n)
        except Exception:
            return []
        aus = []
        while b"\n" in self.puffer:
            zeile, self.puffer = self.puffer.split(b"\n", 1)
            try:
                m = json.loads(zeile.decode("utf-8"))
                if isinstance(m, dict) and "t" in m: aus.append(m)
                else: self.verworfen += 1
            except Exception:
                self.verworfen += 1 if zeile.strip() else 0
        if len(self.puffer) > self.MAX: self.puffer, self.verworfen = b"", self.verworfen + 1
        return aus

    def senden(self, m):
        z = (json.dumps(m, separators=(",", ":"), ensure_ascii=False) + "\n").encode("utf-8")
        if self.raus is None: return self._raus(z)
        try: self.raus.put_nowait(z)
        except queue.Full: pass

    def _raus(self, z):
        with self.sperre:
            try: self.g.write(z)
            except Exception: pass

    def _schreiben(self):
        """Eigener Faden (1.3.22): Ist der Puffer der Schnittstelle voll, wartet write(). Die Antwort auf „einstellungen“ hielt den Takt
        beim Balancieren rund 240 ms an."""
        while True: self._raus(self.raus.get())


# ---------------------------------------------------------------------------------------------------- Hardware

def begrenze_schritt(alt, ziel, max_rad):
    """Jedes Gelenk höchstens max_rad pro Takt bewegen (sanfter Übergang Lauf ↔ Stand). Gelenke ohne gültiges neues Ziel
    behalten ihr altes (nie fallen lassen, nie springen)."""
    aus = dict(alt)
    for n, v in ziel.items():
        if not isinstance(v, (int, float)) or not math.isfinite(v): continue
        aus[n] = v if alt.get(n) is None else alt[n] + max(-max_rad, min(max_rad, v - alt[n]))
    return aus


class PolicyFehler(Exception):
    """Die Policy liefert nichts Brauchbares (Ausnahme, Frist, Beobachtung). Kein Fehler des Servo-Busses."""


def policy_sparsam(p, datei):
    """Die Runtime rechnet auf allen vier Kernen, und die Helfer warten zwischen zwei Takten unter Volllast (ONNX Runtime, „spinning“).
    Das heizt den Pi beim Balancieren. Ein Kern reicht für dieses Netz und wartet nicht. Geht es nicht, bleibt die Sitzung der Runtime."""
    if not hasattr(p, "ort_session"): return p
    try:
        import onnxruntime as ort
        s = ort.SessionOptions(); s.intra_op_num_threads = s.inter_op_num_threads = 1
        p.ort_session = ort.InferenceSession(datei, s, providers=["CPUExecutionProvider"])
    except Exception as e: print("  Laufpolicy rechnet auf allen Kernen weiter:", repr(e)[:160], flush=True)
    return p


class Rechner:
    """Rechnet die Policy in einem eigenen Thread. Hängt sie, wartet der Takt höchstens die Frist und macht mit den Reflexen weiter.
    Der Thread fasst nur die Policy an, nie Bus oder Sensoren."""

    def __init__(self, policy, frist=POLICY_FRIST_S):
        self.policy, self.frist = policy, frist
        self.ein, self.offen = queue.Queue(), None
        threading.Thread(target=self._arbeiten, daemon=True).start()

    def _arbeiten(self):
        while True:
            a = self.ein.get()
            if a is None: return
            try: a["aus"] = self.policy.infer(a["obs"])
            except BaseException as e: a["fehler"] = e  # auch SystemExit: sonst endet der Thread und jede weitere Rechnung hinge
            a["fertig"].set()

    def beenden(self):
        """Thread und ONNX-Sitzung freigeben, wenn eine neue Policy geladen wird."""
        self.ein.put(None)

    def haengt(self):
        return self.offen is not None and not self.offen["fertig"].is_set()

    def infer(self, obs, frist=None):
        if self.haengt(): raise PolicyFehler("Policy hängt noch")
        frist = self.frist if frist is None else frist
        self.offen = a = {"obs": obs, "fertig": threading.Event()}
        self.ein.put(a)
        # Das zweite, kurze Warten: stand der ganze Prozess still, ist die Frist um, ohne dass der Thread rechnen durfte.
        if not (a["fertig"].wait(frist) or a["fertig"].wait(0.02)): raise PolicyFehler(f"Policy antwortet seit {frist} s nicht")
        if "fehler" in a: raise PolicyFehler(f"{type(a['fehler']).__name__}: {a['fehler']}")
        return a["aus"]


class RohPruefer:
    """Erkennt an Kreisel und Beschleunigung einen Lagesensor, der ohne Fehlermeldung nichts mehr misst: nach einem eigenen Neustart
    liefert der BNO055 Nullen (sieht aus wie aufrecht), eingefroren immer dieselben Werte. Echte Messwerte rauschen auch im Stand.
    null_n, gleich_n: so viele Messungen hintereinander; gleich_n 0 = Gleichheit nicht prüfen (Attrappen mit festen Werten)."""

    def __init__(self, null_n, gleich_n):
        self.null_n, self.gleich_n = max(1, int(round(null_n))), int(round(gleich_n))
        self.leeren()

    def leeren(self): self.null = self.gleich = 0; self.alt = None

    def sehen(self, gyro, accel):
        """→ Grund oder None."""
        w = tuple(map(float, (*gyro, *accel)))
        self.null = self.null + 1 if math.hypot(*w[3:]) < ERDE_MIN else 0
        self.gleich = self.gleich + 1 if w == self.alt else 0
        self.alt = w
        if self.null >= self.null_n: return "Lagesensor misst keine Erdbeschleunigung"
        if self.gleich_n and self.gleich >= self.gleich_n: return "Lagesensor eingefroren, Kreisel und Beschleunigung unverändert"
        return None


PHASE_STEHT = 0.01                                     # Betrag des Fahrbefehls (vx, vy, wz), darunter gilt er als stehend (Training, joystick.py)


PHASE_RUHIG = 13                       # Haltephase des Schalters „Im Stand ruhig stehen“


def phase_halten(k):
    """Haltephase der Schrittuhr: Zahl aus rueckenmark.json, sonst der Schalter aus dem Dashboard, sonst None (aus)."""
    return k["phase_halten"] if k.get("phase_halten") is not None else PHASE_RUHIG if k.get("stand_ruhig") is True else None


class Laeufer:
    """Ein Regelschritt der Laufpolicy wie in der Runtime v2 (scripts/v2_rl_walk_mujoco.py, RLWalk.run). Die Beobachtung
    baut RLWalk.get_obs der Runtime selbst; dafür bekommt ein RLWalk-Objekt (ohne dessen __init__, der sofort die Servos
    einschaltet) die Teile, die get_obs liest."""

    def __init__(self, rlwalk_klasse, hwi, imu, fuesse, policy, prm, action_scale, phase_versatz, filter_=None, begrenzen=None,
                 max_rad_s=None, takt_hz=50, kopf_aktion_null=False, frist=POLICY_FRIST_S, gleich_s=0.0, aktion_wie_training=False, phase_halten=None):
        rl = rlwalk_klasse.__new__(rlwalk_klasse)
        self.begrenzen = begrenzen                     # Ziel → Ziel in den Gelenkgrenzen (gelenke.py), None = ohne
        # Wie im Training (USE_MOTOR_SPEED_LIMITS, max_motor_velocity 5,24 rad/s): das Ziel wandert je Takt höchstens
        # max_rad_s/takt_hz vom letzten Ziel weg. Die Runtime des Originals hat diese Klemme auskommentiert.
        self.max_schritt = None if max_rad_s is None else float(max_rad_s) / float(takt_hz)
        # Momo-Policies sind mit kopf_jetson trainiert: Kopf-Ausgänge 5–8 wirken nicht und gehen als 0 in die letzte Aktion.
        self.kopf_aktion_null = bool(kopf_aktion_null)
        # Das Training baut die Beobachtung, bevor es die letzten drei Aktionen weiterschiebt (joystick.py, step): die Policy sieht
        # dort die vorletzte Aktion als neueste. Die Runtime schiebt sofort. True = Reihenfolge wie im Training.
        self.aktion_wie_training = bool(aktion_wie_training)
        self.phase_halten = None if phase_halten is None else float(phase_halten) % prm.nb_steps_in_period
        rl.hwi, rl.imu, rl.feet_contacts, rl.num_dofs = hwi, imu, fuesse, 14
        rl.init_pos = list(hwi.init_pos.values())
        self.rl, self.policy, self.prm, self.scale, self.versatz, self.filter = rl, Rechner(policy, frist), prm, action_scale, phase_versatz, filter_
        self.imu_alt, self.imu_alt_max = 0, int(round(LAGE_ALT_S * takt_hz))   # Takte ohne neue Kreiselwerte
        self.roh = RohPruefer(LAGE_ALT_S * takt_hz, gleich_s * takt_hz)
        self.letzte_obs = self.letzte_aktion = None; self.zeiten = [math.nan] * 3; self.obs_n = 0      # für die Mitschrift
        self.zuruecksetzen()

    def zuruecksetzen(self, ziel=None):
        """ziel: letztes Servoziel (Name → rad). Von dort aus gilt die Tempogrenze, sonst springt er beim Anlaufen aus einer
        Stehpose, die er noch nicht erreicht hat."""
        import numpy as np
        rl = self.rl
        rl.last_action = np.zeros(14); rl.last_last_action = np.zeros(14); rl.last_last_last_action = np.zeros(14)
        self.aktion_wartet = np.zeros(14)              # nur bei aktion_wie_training: kommt erst nach der nächsten Beobachtung in den Verlauf
        rl.motor_targets = np.array([(ziel or {}).get(n, p) for n, p in zip(rl.hwi.joints, rl.init_pos)], dtype=float)
        self.imu_alt = 0; self.roh.leeren()
        rl.last_commands = [0.0] * 7
        rl.imitation_i, rl.imitation_phase = 0, np.array([0, 0])
        self.start_t = time.monotonic()

    def vorrechnen(self):
        """Einmal rechnen, bevor es darauf ankommt: die erste Rechnung dauert viel länger als jede weitere."""
        obs = self.rl.get_obs()
        if obs is None: raise RuntimeError("Servos nicht lesbar")
        self.obs_n = len(obs)
        self.policy.infer(obs, POLICY_VOR_S)

    def _phase_setzen(self, i):
        import numpy as np
        n = self.prm.nb_steps_in_period
        self.rl.imitation_i = i
        self.rl.imitation_phase = np.array([np.cos(i / n * 2 * np.pi), np.sin(i / n * 2 * np.pi)])

    def _phase_weiter(self, steht):
        """Schrittuhr einen Takt weiter. steht und phase_halten gesetzt: nicht über die Haltephase hinaus."""
        n, i, schritt = self.prm.nb_steps_in_period, self.rl.imitation_i, 1.0 + self.versatz
        if steht and self.phase_halten is not None and (self.phase_halten - i) % n <= schritt: self._phase_setzen(self.phase_halten)
        else: self._phase_setzen((i + schritt) % n)

    def filter_leeren(self):
        """Nach einem Abbruch: der Filter fängt an wie beim Programmstart."""
        if self.filter is not None: self.filter.last_action = self.filter.current_action = 0

    def schritt(self, befehle):
        """Ein Schritt samt Schreiben auf den Bus. → Zieldict (rad) oder None. PolicyFehler, wenn die Policy ausfällt; ein Fehler
        beim Schreiben kommt als solcher durch."""
        try: d = self.rechnen(befehle)
        except PolicyFehler: raise
        except Exception as e: raise PolicyFehler(f"{type(e).__name__}: {e}") from e
        if d is not None:
            self.rl.hwi.set_position_all(d)
            # Erst nach dem Schreiben, sonst liefe das Ziel bei Busfehlern voraus und der Servo spränge hinterher. Gemerkt wird das
            # begrenzte Ziel: das unbegrenzte liefe hinter der Grenze davon und müsste erst zurückkommen.
            import numpy as np
            self.rl.motor_targets = np.array([d[n] for n in self.rl.hwi.joints], dtype=float)
        return d

    def rechnen(self, befehle):
        """befehle: [vx, vy, wz, hals, kopf_nick, kopf_gier, kopf_roll] (m/s, rad/s, rad). → Zieldict (rad) oder None.
        Verlauf, Phase und Filter ändern sich nur mit geprüften Zahlen: eine ungültige bliebe sonst über die Beobachtung für immer drin."""
        import numpy as np
        from mini_bdx_runtime.rl_utils import make_action_dict
        rl = self.rl
        rl.last_commands = list(befehle)
        steht = math.hypot(*befehle[:3]) <= PHASE_STEHT    # Kopfbefehle zählen nicht
        self.letzte_obs = self.letzte_aktion = None; self.zeiten = [time.monotonic(), math.nan, math.nan]
        # Der Sensor-Thread der Runtime gibt ohne neue Messung dasselbe Objekt noch einmal heraus (raw_imu.py, last_imu_data).
        imu_vorher = getattr(rl.imu, "last_imu_data", None)
        obs = self.letzte_obs = rl.get_obs()
        self.zeiten[1] = time.monotonic()
        self.imu_alt = self.imu_alt + 1 if imu_vorher is not None and rl.imu.last_imu_data is imu_vorher else 0
        if self.imu_alt >= self.imu_alt_max: raise PolicyFehler("Lagesensor liefert keine neuen Kreiselwerte")
        if obs is None or not np.all(np.isfinite(np.asarray(obs, dtype=float))): return None
        grund = self.roh.sehen(obs[0:3], obs[3:6])      # get_obs der Runtime: zuerst Kreisel, dann Beschleunigung
        if grund: raise PolicyFehler(grund)
        a = np.array(self.policy.infer(obs), dtype=float)
        self.letzte_aktion, self.zeiten[2] = a.copy(), time.monotonic()
        if not np.all(np.isfinite(a)): return None     # nichts senden, Servos halten das letzte Ziel
        self._phase_weiter(steht)
        if self.kopf_aktion_null: a[5:9] = 0.0
        neueste = a
        if self.aktion_wie_training: neueste, self.aktion_wartet = self.aktion_wartet, a.copy()
        rl.last_last_last_action, rl.last_last_action, rl.last_action = rl.last_last_action.copy(), rl.last_action.copy(), neueste.copy()
        ziel = np.array(rl.init_pos) + a * self.scale
        if self.filter is not None:
            self.filter.push(ziel); gefiltert = self.filter.get_filtered_action()
            if time.monotonic() - self.start_t > 1: ziel = gefiltert
        ziel[5:9] = np.array(rl.last_commands[3:]) + ziel[5:9]
        if self.max_schritt is not None:
            ziel = np.clip(ziel, rl.motor_targets - self.max_schritt, rl.motor_targets + self.max_schritt)
        if not np.all(np.isfinite(ziel)): return None
        namen = list(rl.hwi.joints.keys())
        d = make_action_dict(ziel, namen)
        if self.begrenzen is not None: d = self.begrenzen(d)
        if len(d) != len(namen): return None            # ein Gelenk ohne gültiges Ziel: ganzen Schritt auslassen
        return d


class Mitschrift:
    """Ringpuffer über die letzten Takte der Laufpolicy. zeile() läuft im Takt und kopiert nur Zahlen; die Datei schreibt ein eigener
    Faden, sichern() übergibt ihm den ganzen Puffer.

    Datei (numpy .npz), je Takt eine Zeile:
      t        Beginn des Takts, Ende Beobachtung, Ende Policy, Ende Schreiben, Messzeit der Lage (s, time.monotonic)
      obs      Eingang der Policy (Aufteilung in meta["obs_aufbau"]), aktion = ihre Ausgabe, bevor der Kopf auf 0 gesetzt wird
      ziel     Gelenk-Soll an die Servos, ist = gelesene Stellung (rad, Reihenfolge meta["gelenke"])
      acc_roh  Beschleunigung ohne Nullabgleich, lage = Rollen, Nicken, Kurs des Chips (rad), phase = imitation_i nach dem Schritt
      stand    0 Ziel gestellt, 1 kein brauchbares Ziel, 2 Abbruch oder Busfehler, 3 starre Stehpose, 4 Servo-Vermessung (beide ohne obs, aktion, phase)
    Das Stehen vor einem Lauf steht in derselben Datei, das danach in der nächsten. Sie wird geschrieben, sobald er losläuft und wieder
    steht oder stromlos wird.
    Was in einem Takt fehlt, ist NaN."""

    def __init__(self, ordner, takt_hz, sekunden=MITSCHRIFT_S, schreiber=None):
        """schreiber: andere Mitschrift, deren Faden die Dateien mitschreibt."""
        self.schreiber = schreiber or self
        self.ordner, self.n_max = ordner, max(1, int(round(sekunden * takt_hz)))
        self.puffer, self.n, self.faden, self.auftrag = None, 0, None, queue.Queue()

    def zeile(self, **w):
        import numpy as np
        if self.puffer is None:
            self.puffer = {s: np.full((self.n_max, *np.shape(v)), np.nan, dtype=np.float64 if s == "t" else np.float32) for s, v in w.items()}
        i = self.n % self.n_max
        for s, v in w.items(): self.puffer[s][i] = v
        self.n += 1

    def sichern(self, meta):
        if not self.n: return
        s = self.schreiber
        s.auftrag.put((self.puffer, self.n, dict(meta, uhr=time.time(), monotonic=time.monotonic())))
        self.puffer, self.n = None, 0
        if s.faden is None:
            s.faden = threading.Thread(target=s._schreiben, daemon=True); s.faden.start()

    def warten(self, s):
        """Beim Programmende: höchstens s auf offene Dateien warten."""
        ende = time.monotonic() + s
        while self.auftrag.unfinished_tasks and time.monotonic() < ende: time.sleep(0.02)

    def _schreiben(self):
        while True:
            a = self.auftrag.get()
            try: self._datei(*a)
            except Exception as e: print(f"  Mitschrift nicht gesichert: {type(e).__name__}: {e}"[:200], flush=True)
            finally: self.auftrag.task_done()

    def _datei(self, puffer, n, meta):
        import numpy as np
        m, i = min(n, self.n_max), n % self.n_max
        reihe = {s: v[:m] if n <= self.n_max else np.concatenate((v[i:], v[:i])) for s, v in puffer.items()}
        os.makedirs(self.ordner, exist_ok=True)
        ms, ziel = int(meta["uhr"] * 1000), None
        while ziel is None or os.path.exists(ziel):        # zwei im selben Moment: nicht überschreiben
            ziel = os.path.join(self.ordner, time.strftime("lauf_%Y%m%d_%H%M%S", time.localtime(ms // 1000)) + f"_{ms % 1000:03d}.npz"); ms += 1
        with open(ziel + ".tmp", "wb") as f:
            np.savez(f, meta=np.array(json.dumps(dict(meta, takte=n, zeilen=m), ensure_ascii=False)), **reihe)
            f.flush(); os.fsync(f.fileno())                # nach einem Sturz zieht jemand vielleicht gleich den Not-Aus
        os.replace(ziel + ".tmp", ziel)
        alle = sorted(d for d in os.listdir(self.ordner) if d.startswith("lauf_") and d.endswith(".npz"))
        for d in alle[:-MITSCHRIFT_DATEIEN]: os.remove(os.path.join(self.ordner, d))
        print(f"  Mitschrift: {os.path.basename(ziel)}, {m} Takte", flush=True)


class KopfVomJetson:
    """Stellung von Hals und Kopf, gemeldet vom Jetson (1.2.0): {"t":"kopf","ist":{"neck_pitch":…,"head_pitch":…,"head_yaw":…,
    "head_roll":…}} in rad, Gelenkwinkel wie die Runtime (0 = Bauplan-Nullhaltung). Ungültige Meldungen werden ganz verworfen.
    Zwischen zwei Meldungen gilt die letzte; die Geschwindigkeit gilt nur, solange die Meldung frisch ist (sonst steht der Kopf)."""

    def __init__(self, frisch_s=0.5):
        self.frisch_s = float(frisch_s)
        self.ist = {n: 0.0 for n in G.HALS}
        self.geschw = {n: 0.0 for n in G.HALS}
        self.t = None
        self.anzahl = 0

    def melden(self, m, jetzt):
        """→ [Ereignisse] (bad_value bei ungültiger Meldung)."""
        ist = m.get("ist")
        if not isinstance(ist, dict) or any(not G._zahl(ist.get(n)) for n in G.HALS):
            return [{"t": "event", "name": "bad_value", "grund": "Kopf-Meldung ohne gültige Winkel verworfen"}]
        neu = {}
        for n in G.HALS:                                      # nie weiter als der mechanische Bereich aus dem Modell
            lo, hi = (math.radians(w) for w in G.MODELL_GRAD[n])
            neu[n] = max(lo, min(hi, float(ist[n])))
        dt = None if self.t is None else jetzt - self.t
        self.geschw = {n: (neu[n] - self.ist[n]) / dt if dt and 0.005 <= dt <= 1.0 else 0.0 for n in G.HALS}
        self.ist, self.t = neu, jetzt
        self.anzahl += 1
        return []

    def frisch(self, jetzt):
        return self.t is not None and jetzt - self.t <= self.frisch_s

    def geschw_jetzt(self, jetzt):
        return dict(self.geschw) if self.frisch(jetzt) else {n: 0.0 for n in G.HALS}


class BeinIO:
    """Servo-Bus der Runtime (rustypot), aber nur für die Bein-Servos (1.2.0, Hals am Jetson). Die HWI der Runtime spricht weiter
    alle 14 IDs an; hier gehen Schreiben, Kraft und Drehmoment nur an die Beine. Gelesen werden die Beine vom Bus, Hals und Kopf
    aus der Meldung des Jetson (KopfVomJetson). So bleibt die Reihenfolge der 14 Gelenke für die Policy unverändert."""

    def __init__(self, io, kopf_ids, kopf, uhr=time.monotonic):
        self.io, self.kopf_ids, self.kopf, self.uhr = io, dict(kopf_ids), kopf, uhr     # kopf_ids: {Servo-ID: Gelenkname}

    def _beine(self, ids, werte=None):
        if werte is None: return [i for i in ids if i not in self.kopf_ids]
        paare = [(i, w) for i, w in zip(ids, werte) if i not in self.kopf_ids]
        return [i for i, _ in paare], [w for _, w in paare]

    def read_present_position(self, ids):
        b = self._beine(ids)
        echt = dict(zip(b, self.io.read_present_position(b))) if b else {}
        return [echt[i] if i in echt else self.kopf.ist[self.kopf_ids[i]] for i in ids]

    def read_present_velocity(self, ids):
        b = self._beine(ids)
        echt = dict(zip(b, self.io.read_present_velocity(b))) if b else {}
        g = self.kopf.geschw_jetzt(self.uhr())
        return [echt[i] if i in echt else g[self.kopf_ids[i]] for i in ids]

    def read_present_temperature(self, ids):
        b = self._beine(ids)
        echt = dict(zip(b, self.io.read_present_temperature(b))) if b else {}
        return [echt.get(i) for i in ids]                   # Hals und Kopf: None (misst der Jetson)

    def write_goal_position(self, ids, pos):
        b, w = self._beine(ids, pos)
        if b: self.io.write_goal_position(b, w)

    def set_kps(self, ids, kps):
        b, w = self._beine(ids, kps)
        if b: self.io.set_kps(b, w)

    def set_kds(self, ids, kds):
        b, w = self._beine(ids, kds)
        if b: self.io.set_kds(b, w)

    def disable_torque(self, ids):
        b = self._beine(ids)
        if b: self.io.disable_torque(b)

    def enable_torque(self, ids):
        b = self._beine(ids)
        if b: self.io.enable_torque(b)

    def __getattr__(self, name):                              # alles andere unverändert an den echten Bus
        return getattr(self.io, name)


class RichtungIO:
    """Umgedreht eingebaute Bein-Servos (richtung −1 in momo_gelenke.json) ausgleichen: Winkel und Tempo wechseln hier das Vorzeichen,
    darüber gilt überall der Bauplan. Die Werkstatt rechnet die Richtung selbst und spricht mit .bus."""

    def __init__(self, bus): self.bus, self.vz = bus, {}              # vz: {Servo-ID: −1}, fehlt = +1

    def _mal(self, ids, werte): return None if werte is None else [w * self.vz.get(i, 1) for i, w in zip(ids, werte)]

    def read_present_position(self, ids): return self._mal(ids, self.bus.read_present_position(ids))
    def read_present_velocity(self, ids): return self._mal(ids, self.bus.read_present_velocity(ids))
    def write_goal_position(self, ids, pos): self.bus.write_goal_position(ids, self._mal(ids, pos))

    def __getattr__(self, name): return getattr(self.bus, name)       # Kraft, Drehmoment, Temperatur: ohne Vorzeichen


HALS_GRUND = "Hals und Kopf hängen am Jetson (eigener Bus-Adapter), dort einrichten"


class SicherLesen:
    """I2C-Gerät des BNO055 ohne das falsche erste Bit. Der Chip hält nach seiner Adresse den Takt an, der I2C-Teil des Pi kann das nicht
    x der Beschleunigung, Kurs und x der Drehrate sprangen um genau 128 Schritte (1,28 m/s², 8°, 8 °/s), die übrigen Werte standen.
    Messwerte (0x08–0x35, lückenlos): ein Register früher anfangen, erstes Byte verwerfen. Kalibrierwerte (ab 0x55) stehen fest: achtmal
    lesen, ein Bit gilt nur, wenn es jedes Mal 1 war. Übrige Register: einmal, die Bibliothek wertet Bit 7 dort nicht aus. Dort nie früher anfangen: vor der Betriebsart (0x3D) liegt ein reserviertes
    Register. Mit 1.3.8 kam die Betriebsart als 0 zurück, die Bibliothek schrieb sie so wieder hin, der Chip blieb im Einstellmodus."""
    MESSWERTE, KALIBRIERUNG = range(0x08, 0x36), range(0x55, 0x6B)

    def __init__(self, geraet): self.geraet = geraet
    def __enter__(self): self.bus = self.geraet.__enter__(); return self
    def __exit__(self, *a): return self.geraet.__exit__(*a)
    def __getattr__(self, n): return getattr(self.geraet, n)       # schreiben und Rest unverändert

    def write_then_readinto(self, aus, ein, *, out_start=0, out_end=None, in_start=0, in_end=None):
        reg, ende = aus[out_start], len(ein) if in_end is None else in_end     # aus und ein sind in der Bibliothek derselbe Puffer
        if reg in self.MESSWERTE:
            roh = bytearray(ende - in_start + 1)
            self.bus.write_then_readinto(bytes([reg - 1]), roh)
            ein[in_start:ende] = roh[1:]; return
        roh, erstes = bytearray(ende - in_start), 0xFF
        for _ in range(8 if reg in self.KALIBRIERUNG else 1):
            self.bus.write_then_readinto(bytes([reg]), roh); erstes &= roh[0]
        ein[in_start:ende] = bytes([erstes]) + roh[1:]


NDOF = 0x0C                                            # Betriebsart, in der der BNO055 die Lage rechnet (wie raw_imu.Imu)


def chip_misst(chip):
    """Nach jedem Umstellen: Steht der Chip wirklich wieder auf Messen? Sonst einschalten und prüfen."""
    if not hasattr(type(chip), "mode"): return
    for _ in range(3):
        if chip.mode == NDOF: return
        chip.mode = NDOF
    if chip.mode != NDOF: raise RuntimeError("Lagesensor bleibt im Einstellmodus")


def neuester(q, wert):
    """In der Queue (Platz für einen Wert) immer nur den neuesten halten. Das Original der Runtime wartet mit put, bis der Takt den alten
    abgeholt hat: Die Policy bekam Lagewerte, die bis zu 2 Takte alt waren, und damit fällt Momo im Zwilling oft."""
    while True:
        try: return q.put_nowait(wert)
        except queue.Full:
            try: q.get_nowait()
            except queue.Empty: pass                   # der Takt war schneller, dann ist jetzt Platz


@contextlib.contextmanager
def bus_frei(imu, s=0.05):
    """Den Lagesensor lesen, ohne dass der Lese-Faden dazwischen liest: Die Bibliothek benutzt für alle Zugriffe denselben Puffer.
    Wartet höchstens s, sonst TimeoutError, damit ein hängender Bus nie den Takt mit anhält."""
    sperre = getattr(imu, "bus_sperre", None)
    if sperre is not None and not sperre.acquire(timeout=s): raise TimeoutError("Lagesensor-Bus belegt")
    try: yield
    finally:
        if sperre is not None: sperre.release()


def imu_mit_sperre(takt_hz):
    """Imu der Runtime, deren Lese-Faden sich den Sensor mit dem Haupt-Faden teilt. Im Original liest er ohne Pause weiter, sobald der
    Chip im Einstellmodus steht (Werte None), und lässt den Haupt-Faden nie mehr an den Bus: Stillstand im ersten Takt am Pi, auch
    schon mit 1.2.0. Wer den Chip umstellt, hält bus_sperre."""
    from mini_bdx_runtime.raw_imu import Imu
    import numpy as np

    class ImuMitSperre(Imu):
        ohne_werte = False
        null = None                                    # Drehmatrix des Nullabgleichs (lage.null_matrix), None = ohne
        bus_sperre = threading.Lock()                  # je Aufruf eine eigene Klasse, also eine Sperre je Sensor; gilt schon beim Start des Fadens

        def __init__(self, **kw):
            super().__init__(**kw)
            with self.bus_sperre:
                if hasattr(self.imu, "i2c_device"): self.imu.i2c_device = SicherLesen(self.imu.i2c_device)

        def imu_worker(self):
            while True:
                t = time.monotonic()
                try:
                    with self.bus_sperre: g, b = self.imu.gyro, self.imu.acceleration
                except Exception: g = b = None
                self.ohne_werte = not (g and b and None not in g and None not in b)
                if not self.ohne_werte:
                    m = self.null
                    neuester(self.imu_queue, {"gyro": np.array(L.drehen(m, g)), "accelero": np.array(L.drehen(m, b)), "accelero_roh": np.array(b), "t": t})
                time.sleep(max(0.005, 1.0 / self.sampling_freq - (time.monotonic() - t)))      # immer eine Pause, auch ohne Werte

    return ImuMitSperre(sampling_freq=takt_hz, upside_down=False)


class PiHardware:
    """Die echten Teile. Fehlt eines (Bus-Adapter ohne Strom, Sensor nicht gesteckt), läuft das Programm trotzdem weiter,
    meldet es und versucht es alle 5 s erneut. Alles von der Runtime wird erst hier importiert."""

    def __init__(self, k):
        self.k, self.fehler, self.versucht = k, {}, {}
        self.hwi = self.imu = self.fuesse = self.stop_pin = self.ina = self.laeufer = None
        self.dreh = False; self.ein_phase = None; self.ziel = {}; self.war = None
        self.ohne_ziel = math.inf                              # Takte, seit die Policy zuletzt ein Ziel gestellt hat (inf = läuft nicht)
        self.ausfall = None                                    # Grund, warum die Policy seit dem letzten Takt abgebrochen hat
        self.bus_seit, self.schlecht_seit = None, None         # Beginn der laufenden Folge von Busfehlern bzw. Takten ohne Ziel
        self.schlecht = collections.deque(maxlen=SCHLECHT_FENSTER)
        self.aus_t = -math.inf                                 # letztes Abschalten
        self.roh, self.roh_t, self.roh_grund = RohPruefer(2, 5 * 3 * k.get("lage_gleich_s", 0.0)), -math.inf, None
        # im Stand 5 Messungen je Sekunde und dreimal so lang wie beim Laufen: er rauscht dort wenig, 5 gleiche wären noch Zufall
        self.bus_folge, self.neu_verbunden = 0, False          # Busfehler hintereinander; neuer Bus, Servos vielleicht noch bestromt
        self.aus_sicher = False                                # stromlos bestätigt; beim Start unbekannt (Neustart nach Absturz)
        self.temp, self.temp_t, self.temp_lesbar = None, 0.0, True
        self.temp_n = -1                                       # beim Laufen zuletzt gelesener Servo
        self.temps, self.bus_fehler = {}, 0                    # je Bein-Servo °C (alle 2 s), Busfehler seit dem Start
        self.akku_wert, self.akku_t, self.lage_wert, self.lage_t = None, 0.0, None, 0.0
        self.lage_auskunft = {"kalib": None, "achsen": None, "datei": None, "datei_stand": None}      # letzte Auskunft vor dem Laufen
        self.stand_schlecht = 0                        # langsame Lesungen im Stand hintereinander (_stand_mitschreiben)
        self.md5, self.mit_lauf = {}, False            # Prüfsummen der Policy-Dateien; stehen im Puffer schon Takte eines Laufs?
        self.kalib_t, self.kalib_gut, self.kalib_gemerkt = -math.inf, 0, False
        self.lage_ok_t, self.lage_seit = -math.inf, None       # zuletzt gültig; erste Abfrage nach dem Verbinden
        self.gelenke, self.gel_fehler, self.gel_mtime = None, ["Gelenk-Datei noch nicht gelesen"], None
        self.grenzen = G.grenzen_rad(None, G.RUECKENMARK)          # bis zur Datei: Bauplan
        self.init_orig, self.einschalt, self.werk, self.werk_neu = None, False, None, {}
        self.werk_einzeln = None                                   # Einrichten: Servos einzeln prüfen, weil einer nicht antwortet
        self.vorgabe = None                                        # rueckenmark.json ohne eigene Einstellungen
        self.neustart_bei = None                                   # Dashboard: nach dem Speichern von Einstellungen neu starten
        self.hals_jetson = bool(k.get("hals_am_jetson", False))     # 1.2.0: Hals und Kopf am Jetson
        self.pflicht = G.BEINE if self.hals_jetson else G.RUECKENMARK
        self.bein_ist, self.bein_selbst_aus = None, False          # (Zeit, {Gelenk: rad}) der letzten Lesung; nach Fehler/langsam: aus bis neuer Bus
        self.werk_lesen_t = -math.inf                              # letztes Werkstatt-„lesen“ vom Dashboard
        self.kopf_jetson = KopfVomJetson(k.get("kopf_frisch_s", 0.5))
        self.mitschrift, self.abbruch_grund = Mitschrift(pfad("mitschriften"), k["takt_hz"]), None
        self.messung, self.mess_mit = None, Mitschrift(None, k["takt_hz"], schreiber=self.mitschrift)      # servotest.Vermessung, solange sie läuft
        self.mess_stand, self.mess_neu, self.mess_aus = {"laeuft": False}, False, False
        sk = pfad(k["runtime_skripte"])
        if sk not in sys.path: sys.path.insert(0, sk)

    def _versuch(self, name, jetzt, f, pause=5.0):
        if jetzt - self.versucht.get(name, -1e9) < pause: return None
        self.versucht[name] = jetzt
        try:
            o = f(); self.fehler.pop(name, None); return o
        except Exception as e:
            neu = name not in self.fehler
            self.fehler[name] = f"{type(e).__name__}: {e}"[:160]
            if neu: print(f"  {name}: {self.fehler[name]}", flush=True)
            return None

    def _bus_oeffnen(self):
        from mini_bdx_runtime.duck_config import DuckConfig
        from mini_bdx_runtime.rustypot_position_hwi import HWI
        k = self.k
        if "Servo-Bus" in self.fehler: gc.collect()      # hält noch ein Ring den alten Bus, bleibt der Port sonst belegt („Device or resource busy“)
        h = HWI(DuckConfig(config_json_path=pfad(k["duck_config"]), ignore_default=True), k["bus_port"])
        if k.get("stand_pose"): h.init_pos.update(k["stand_pose"])
        self.hwi = self.hwi_vorbereiten(h); self.init_orig = dict(h.init_pos); self._gelenke_anwenden()
        self.neu_verbunden, self.aus_sicher = True, False
        return True

    def bus_verwerfen(self):
        """Bus schließen, verbinden() öffnet ihn neu. Auch die Policy hält ihn: solange jemand ihn hält, bleibt der Port belegt."""
        if self.messung is not None: self.messung.bus.schliessen(); self.messung = None
        if self.hwi is not None: vars(self.hwi).pop("get_present_positions", None)      # unsere Hülle hält die HWI in einem Ring fest
        self.hwi = self.werk = self.war = self.bus_seit = None; self.bus_folge = 0
        if self.laeufer is not None: self.laeufer.rl.hwi = None

    def _bus_kaputt(self, e):
        """Absturz in rustypot: der Bus ist danach unbrauchbar. self.dreh bleibt wie beim Busabriss: steht oder läuft er, halten
        die Servos weiter, sonst sackte er für die weiche Einschaltphase zusammen. Sonst schaltet verbinden() zuerst stromlos."""
        self.bus_fehler += 1
        self.fehler["Servo-Bus"] = f"{type(e).__name__}: {e}"[:160]
        print("  Servo-Bus verworfen:", self.fehler["Servo-Bus"], flush=True)
        self.bus_verwerfen()

    def verbinden(self, jetzt):
        k = self.k
        if self.hwi is None and self._versuch("Servo-Bus", jetzt, self._bus_oeffnen, 0.9) and not self.dreh:
            # Zuerst stromlos, dann alles andere: Sensoren und Policy laden dauert Sekunden. Scheitert es, wiederholt es anwenden().
            self._versuch("Abschalten", jetzt, lambda: self._stromlos(jetzt), 0.0)
        self.gelenke_laden()
        if self.fuesse is None:
            def fuesse():
                from mini_bdx_runtime.feet_contacts import FeetContacts
                return FeetContacts()
            self.fuesse = self._versuch("Fußschalter", jetzt, fuesse)
        if self.stop_pin is None and k.get("stop_leitung", True):
            def stop():
                import board, digitalio
                p = digitalio.DigitalInOut(getattr(board, k["stop_pin"])); p.direction = digitalio.Direction.INPUT; p.pull = digitalio.Pull.UP
                return p
            self.stop_pin = self._versuch("STOP-Leitung", jetzt, stop)
        if self.imu is None:
            def imu():
                i = imu_mit_sperre(int(k["takt_hz"]))
                i.null = L.null_matrix(k["lage_null"]) if k.get("lage_null") else None
                with i.bus_sperre:
                    if k.get("bno055_achsen"): i.imu.axis_remap = tuple(k["bno055_achsen"])
                    w, _ = L.datei_lesen(pfad(k.get("imu_kalibrierung", L.DATEI)))
                    falsch = L.offsets_einspielen(i.imu, w) if w else None       # die Runtime sucht die Datei im Arbeitsordner, hier unabhängig davon
                    chip_misst(i.imu)
                self.fehler.pop("Lagesensor-Abgleich", None)
                if falsch: self.fehler["Lagesensor-Abgleich"] = falsch; print("  Lagesensor-Abgleich:", falsch, flush=True)
                return i
            self.imu = self._versuch("Lagesensor BNO055", jetzt, imu)
        if self.ina is None:
            self.ina = self._versuch("Strommesser INA226", jetzt, lambda: Nebenher(Ina226(**k["ina226"]).lesen, 0.2))
        if self.laeufer is None and k["laufen_frei"] and self.hwi and self.imu and self.fuesse and (self.dreh or self.werk):
            # Laden hält den Takt sekundenlang an, so lange wirkt kein Reflex.
            self.fehler["Laufpolicy"] = "wird erst stromlos geladen: torque_off schicken"
        elif self.laeufer is None and k["laufen_frei"] and self.hwi and self.imu and self.fuesse:
            def lauf():
                from mini_bdx_runtime.onnx_infer import OnnxInfer
                from mini_bdx_runtime.poly_reference_motion import PolyReferenceMotion
                from mini_bdx_runtime.rl_utils import LowPassActionFilter
                from v2_rl_walk_mujoco import RLWalk
                filt = LowPassActionFilter(k["takt_hz"], k["filter_hz"]) if k.get("filter_hz") else None
                l = Laeufer(RLWalk, self.hwi, self.imu, self.fuesse, policy_sparsam(OnnxInfer(pfad(k["modell"]), awd=True), pfad(k["modell"])), PolyReferenceMotion(pfad(k["polynom"])),
                               k["action_scale"], self.hwi.duck_config.phase_frequency_factor_offset if k.get("phase_versatz") is None else k["phase_versatz"], filt, begrenzen=self._begrenzen,
                               max_rad_s=k.get("max_motor_rad_s"), takt_hz=k["takt_hz"], kopf_aktion_null=k.get("kopf_aktion_null", False),
                               frist=k.get("policy_frist_s", POLICY_FRIST_S), gleich_s=k.get("lage_gleich_s", 0.0),
                               aktion_wie_training=k.get("aktion_wie_training", False), phase_halten=phase_halten(k))
                self.md5 = {n: hashlib.md5(open(pfad(k[n]), "rb").read()).hexdigest() for n in ("modell", "polynom") if os.path.isfile(pfad(k[n]))}
                try: l.vorrechnen()
                except Exception: l.policy.beenden(); raise
                return l
            sd_lang(True)
            try: self.laeufer = self._versuch("Laufpolicy", jetzt, lauf)
            finally: sd_lang(False)

    def laufen_moeglich(self):
        return self.laufen_fehlt() is None

    def laufen_fehlt(self):
        """Welcher Teil zum Laufen fehlt, als Satz fürs Dashboard, oder None."""
        if self.hwi is None: return "Servo-Bus fehlt: Beinservos nicht erreichbar"
        if self.lage_wert is None: return "Lagesensor liefert nichts"
        if self.laeufer is None: return "Laufpolicy nicht geladen" + (f" ({self.fehler['Laufpolicy']})" if "Laufpolicy" in self.fehler else "")
        return "Laufpolicy rechnet nicht" if self.laeufer.policy.haengt() else None

    def ausfall_holen(self):
        a, self.ausfall = self.ausfall, None
        return a

    def policy_laeuft(self):
        """Stellt die Policy gerade die Beine? `war` taugt dafür nicht: es ist auch beim Einschalten schon „walk“."""
        return self.ohne_ziel < POLICY_LUECKE

    def hwi_vorbereiten(self, h):
        """Hals am Jetson: den Bus der HWI auf die Bein-Servos beschränken; darüber die Drehrichtung (einmal je HWI)."""
        if isinstance(h.io, RichtungIO): return h
        self.bein_selbst_aus = False                   # neuer Bus: Beine wieder selbst lesen dürfen (1.3.18)
        if self.hals_jetson:
            h.io = BeinIO(h.io, {h.joints[n]: n for n in G.HALS if n in h.joints}, self.kopf_jetson)
        h.io = RichtungIO(h.io)
        def lesen_und_merken(*a, **kw):                # 1.3.18: jede Lesung (auch die der Policy) für „Beine spüren“ merken
            r = type(h).get_present_positions(h, *a, **kw)      # über die Klasse: genau wie ohne Hülle
            try:
                if r is not None and len(r) == len(h.joints) and all(math.isfinite(float(v)) for v in r):
                    self.bein_ist = (time.monotonic(), {n: float(v) for n, v in zip(h.joints, r)})
            except Exception: pass
            return r
        h.get_present_positions = lesen_und_merken
        return h

    def beine_melden(self, jetzt, modus):
        """Beine spüren (1.3.18): {"beine": {Gelenk: Grad}, "beine_alter": s[, "beine_ziel": {Gelenk: Grad}]} oder None. Liest im Stand
        und stromlos selbst (höchstens alle BEIN_LESEN_S, nie in der Werkstatt, beim Einschalten oder nach einem langsamen Lesen)."""
        h = self.hwi
        if h is None: return None
        t_ = time.monotonic()
        if ((self.bein_ist is None or t_ - self.bein_ist[0] > BEIN_LESEN_S) and modus == "torque_off" and not self.dreh
                and not self.werk and self.werk_einzeln is None and jetzt - self.werk_lesen_t >= BEIN_WERK_S
                and not self.bus_folge and not self.bein_selbst_aus):
            try:
                h.get_present_positions()
                if time.monotonic() - t_ > BEIN_LANGSAM_S: self.bein_selbst_aus = True
            except ENDE: raise
            except Exception: self.bein_selbst_aus = True
            except BaseException as e: self.bein_selbst_aus = True; self._bus_kaputt(e)      # PanicException aus rustypot: Bus unbrauchbar
        if self.bein_ist is None: return None
        alter = time.monotonic() - self.bein_ist[0]
        if alter > 2.0: return None
        ist = self.bein_ist[1]
        aus = {"beine": {n: round(math.degrees(ist[n]), 1) for n in G.BEINE if n in ist}, "beine_alter": round(alter, 2)}
        # Ziel immer mitschicken (None = ohne Kraft): der Jetson führt den Zustand mit update() weiter, ein altes Ziel bliebe sonst stehen
        aus["beine_ziel"] = ({n: round(math.degrees(self.ziel[n]), 1) for n in G.BEINE if n in self.ziel}
                             if self.dreh and self.ziel and modus != "torque_off" else None)
        aus["beine_einschalt"] = bool(self.einschalt or self.ein_phase is not None)
        return aus

    def kopf_melden(self, m, jetzt):
        """Kopf-Meldung vom Jetson. → [Ereignisse]."""
        if not self.hals_jetson: return []
        return self.kopf_jetson.melden(m, jetzt)

    def _kopf_ids(self, h):
        return {h.joints[n] for n in G.HALS if n in h.joints} if self.hals_jetson else set()

    # ------------------------------------------------------------------ Gelenke (momo_gelenke.json)

    def gelenke_laden(self):
        """Datei lesen, wenn sie neu ist. Nie bei laufenden Servos: eine neue Nullstellung mitten im Stehen würde rucken."""
        p = pfad(self.k.get("gelenke", "momo_gelenke.json"))
        try: mt = os.path.getmtime(p)
        except OSError: mt = None
        if mt == self.gel_mtime and self.gel_mtime is not None: return
        if self.dreh: return
        self.gel_mtime = mt
        d = G.lesen(p) if mt is not None else None
        f = G.pruefen(d, self.pflicht)
        self.gelenke, self.gel_fehler = (d, f)
        self.grenzen = G.grenzen_rad(d if not f else None, G.RUECKENMARK)
        print(f"  Gelenke: {'eingerichtet, Stand ' + str(d.get('stand')) if not f else f[0]}", flush=True)
        self._gelenke_anwenden()

    def _gelenke_anwenden(self):
        h = self.hwi
        if h is None or self.init_orig is None: return
        ok = not self.gel_fehler
        h.joints_offsets = G.versatz_rad(self.gelenke) if ok else {n: 0.0 for n in h.joints}
        if isinstance(h.io, RichtungIO):
            g = (self.gelenke or {}).get("gelenke") or {} if ok else {}
            h.io.vz = {h.joints[n]: -1 for n in G.BEINE if n in h.joints and (g.get(n) or {}).get("richtung") == -1}
        if self.hals_jetson:                           # Hals und Kopf sind gemeldete Gelenkwinkel, kein Servo-Versatz
            h.joints_offsets.update({n: 0.0 for n in G.HALS})
        pose = dict(self.init_orig)
        if ok: pose.update(G.stehpose_rad(self.gelenke))
        h.init_pos = self._begrenzen(pose)
        l = self.laeufer
        if l is None: return
        if list(h.init_pos.values()) == list(l.rl.init_pos): l.rl.hwi = h; return      # nur ein neuer Bus: Policy behalten
        l.policy.beenden(); self.laeufer = None        # baut sich mit der neuen Grundstellung neu

    def eingerichtet(self):
        return (not self.gel_fehler, "; ".join(self.gel_fehler[:2]) if self.gel_fehler else None)

    def _begrenzen(self, ziel):
        return G.begrenzen(ziel, self.grenzen)[0]

    # ------------------------------------------------------------------ Werkstatt (Dashboard „Gelenke einrichten“)

    def _werk_daten(self, n):
        """Gelenk-Daten für die Werkstatt: gespeicherte Datei, darüber der Entwurf aus dem Dashboard (op gelenk)."""
        d = G.leer()
        alt = ((self.gelenke or {}).get("gelenke") or {}).get(n)
        if isinstance(alt, dict): d["gelenke"][n].update(alt)
        neu = self.werk_neu.get(n)
        if isinstance(neu, dict): d["gelenke"][n].update(neu)
        return d

    @staticmethod
    def _roh_io(h): return h.io.bus if isinstance(h.io, RichtungIO) else h.io

    def _werk_lesen(self, h, namen, jetzt):
        """Winkel fürs Einrichten. Antwortet ein Servo nicht, scheitert das gemeinsame Lesen für alle: dann je Aufruf einen einzeln prüfen
        (ein stummer hält bis 1 s auf, darum nie, während sich ein Gelenk bewegt) und die übrigen gemeinsam lesen. → ({Gelenk: rad}, [stumme Gelenke])."""
        lies = lambda ns: dict(zip(ns, self._roh_io(h).read_present_position([h.joints[n] for n in ns]))) if ns else {}
        e = self.werk_einzeln
        if e is None:
            try: return lies(namen), []
            except Exception: self.werk_einzeln = {"offen": list(namen), "da": [], "stumm": [], "t": jetzt}; raise      # einmal melden
        n = None if self.werk else e["offen"].pop(0) if e["offen"] else e["stumm"].pop(0) if e["stumm"] and jetzt - e["t"] >= STUMM_WDH_S else None
        if n is not None:
            e["t"] = jetzt
            try: lies([n]); e["da"].append(n)
            except Exception: e["stumm"].append(n)
        if not e["offen"] and not e["stumm"]: self.werk_einzeln = None       # alle wieder da
        try: return lies([n for n in namen if n in e["da"]]), list(e["stumm"])
        except Exception: self.werk_einzeln = None; return {}, list(e["stumm"])

    def werkstatt(self, m, jetzt, modus):
        """Ein Werkstatt-Befehl. Bewegt nur bei stromlosen Servos und immer nur ein Gelenk. → [Antworten]."""
        op, h = m.get("op"), self.hwi
        a = lambda ok, **f: [dict({"t": "werkstatt", "op": op, "ok": ok}, **f)]
        if self.messung is not None:
            if op in ("lesen", "lage"): modus = "walk"      # aus dem, was die Messung schon gelesen hat
            elif op == "stromlos": self._messung_ende("stromlos geschaltet", stromlos=True); return a(True)
            elif op not in ("stand", "einstellungen"): return a(False, grund="Die Beinservos werden gerade vermessen")
        if isinstance(op, str) and op.startswith("lage"): return self._lage(m, op, modus, a)
        if op in ("einstellungen", "einstellungen_setzen", "neustart"): return self._einstellungen(m, op, modus, a)
        if op == "stand":
            return a(True, stand=(self.gelenke or {}).get("stand"), fehler=self.gel_fehler, fw=FW)
        if h is None: return a(False, grund="Servo-Bus fehlt")
        namen, ids = list(h.joints.keys()), list(h.joints.values())
        if self.hals_jetson:                           # nur die Bein-Servos hängen hier
            namen = [n for n in namen if n not in G.HALS]; ids = [h.joints[n] for n in namen]
        if op == "lesen" and modus == "walk":          # wie bei „lage“: nur, was die Policy schon gelesen hat
            ist = self.bein_ist[1] if self.bein_ist else {}
            vz, off = getattr(h.io, "vz", {}), h.joints_offsets
            return a(True, servo_grad={n: round(math.degrees(vz.get(h.joints[n], 1) * (ist[n] + off.get(n, 0.0))), 2) for n in namen if n in ist}, temp=None, stumm=[n for n in namen if n not in ist],
                     strom=True, hals_am_jetson=self.hals_jetson)
        if op == "lesen":
            pos, stumm = self._werk_lesen(h, namen, jetzt)
            aus = {n: round(math.degrees(p), 2) for n, p in pos.items()}
            temp, da = None, list(pos)
            try: temp = {n: int(t) for n, t in zip(da, self._roh_io(h).read_present_temperature([h.joints[n] for n in da]))} if da else None
            except Exception: pass
            return a(True, servo_grad=aus, temp=temp, stumm=stumm, strom=bool(self.dreh or self.werk), hals_am_jetson=self.hals_jetson)
        if op == "stromlos":
            self.werk = None; self._stromlos(jetzt)
            return a(True)
        if modus != "torque_off" or self.dreh:
            return a(False, grund="nur bei stromlosen Servos (erst torque_off schicken)")
        if op in ("wackeln", "anfahren") and self.hals_jetson and m.get("gelenk") in G.HALS:
            return a(False, grund=HALS_GRUND)
        if op == "wackeln":
            n = m.get("gelenk")
            if n not in h.joints: return a(False, grund=f"unbekanntes Gelenk {n}")
            if self.werk: return a(False, grund="es wackelt schon ein Gelenk")
            roh_grad, roh_tempo = _zahl_oder(m.get("grad"), 5.0), _zahl_oder(m.get("tempo_grad_s"), 10.0)
            if roh_grad is None or roh_tempo is None: return a(False, grund="ungültige Zahl")
            grad = max(1.0, min(10.0, abs(roh_grad))) * (1 if roh_grad >= 0 else -1)
            tempo = max(2.0, min(20.0, roh_tempo))
            sid = h.joints[n]; start = self._roh_io(h).read_present_position([sid])[0]
            if not isinstance(start, (int, float)) or not math.isfinite(start): return a(False, grund="Winkel nicht lesbar")
            # Nie über den mechanischen Bereich aus dem Modell: wo steht das Gelenk, wohin ginge es?
            # Ohne Nullstellung ist der Versatz unbekannt (bis ±15°): dann diesen Abstand zusätzlich frei lassen.
            d = self._werk_daten(n); e = d["gelenke"][n]
            rand = 0.0 if (e.get("geprueft") or {}).get("null") and e.get("richtung") in (1, -1) else G.UNGEEICHT_RAND_GRAD
            lo, hi = G.MODELL_GRAD[n]; lo, hi = lo + rand, hi - rand
            g0 = G.gelenk_aus_servo(n, math.degrees(start), d)
            r = e.get("richtung") if e.get("richtung") in (1, -1) else 1
            passt = lambda s_grad: lo <= g0 + r * s_grad <= hi and lo <= g0 <= hi
            if not passt(grad):
                if not passt(-grad): return a(False, grund="Gelenk steht zu nah am Ende seines Bereichs, bitte von Hand zur Mitte drehen")
                grad = -grad
            en = getattr(self._roh_io(h), "enable_torque", None)
            self.aus_sicher = False
            self._roh_io(h).set_kps([sid], [self.k.get("werkstatt_kp", 6)])
            self._roh_io(h).write_goal_position([sid], [start])
            if en: en([sid])
            self.werk = {"op": "wackeln", "n": n, "id": sid, "start": start, "weg": math.radians(grad), "dauer": 2 * abs(grad) / tempo,
                         "t0": jetzt, "ab_seit": None, "ab_max": 0.0}
            return a(True, gelenk=n, grad=grad, dauer_s=round(self.werk["dauer"], 2))
        if op == "anfahren":
            # Probefahrt (Dashboard): ein eingerichtetes Gelenk langsam auf ziel_grad und zurück. Ziel immer innerhalb der Grenze
            # aus dem Entwurf (nie weiter als Bauplan und Modell), nur mit vollständig geprüftem Eintrag.
            n = m.get("gelenk")
            if n not in h.joints: return a(False, grund=f"unbekanntes Gelenk {n}")
            if self.werk: return a(False, grund="es bewegt sich schon ein Gelenk")
            ziel, tempo = _zahl_oder(m.get("ziel_grad"), None), _zahl_oder(m.get("tempo_grad_s"), 10.0)
            if ziel is None or tempo is None: return a(False, grund="ungültige Zahl")
            d = self._werk_daten(n)
            f = G.pruefen(dict(d, stehpose_grad=None), [n])
            if f: return a(False, grund=f[0])
            lo, hi = G.grenzen_grad(d, [n])[n]
            mlo, mhi = G.MODELL_GRAD[n]; lo, hi = max(lo, mlo), min(hi, mhi)
            ziel = max(lo, min(hi, ziel)); tempo = max(2.0, min(20.0, tempo))
            sid = h.joints[n]; start = self._roh_io(h).read_present_position([sid])[0]
            if not isinstance(start, (int, float)) or not math.isfinite(start): return a(False, grund="Winkel nicht lesbar")
            g0 = G.gelenk_aus_servo(n, math.degrees(start), d)
            slo, shi = G.start_bereich(n, d)
            if not slo <= g0 <= shi: return a(False, grund="Gelenk steht hinter seinem gemessenen Anschlag, bitte von Hand zurückdrehen")
            weg_grad = d["gelenke"][n]["richtung"] * (ziel - g0)     # in Servo-Richtung
            if abs(weg_grad) < 0.5: return a(True, gelenk=n, ziel_grad=round(ziel, 1), dauer_s=0.0, fertig=True)
            en = getattr(self._roh_io(h), "enable_torque", None)
            self.aus_sicher = False
            self._roh_io(h).set_kps([sid], [self.k.get("werkstatt_kp", 6)])
            self._roh_io(h).write_goal_position([sid], [start])
            if en: en([sid])
            self.werk = {"op": "anfahren", "n": n, "id": sid, "start": start, "weg": math.radians(weg_grad),
                         "dauer": 2 * abs(weg_grad) / tempo, "t0": jetzt, "ab_seit": None, "ab_max": 0.0}
            return a(True, gelenk=n, ziel_grad=round(ziel, 1), dauer_s=round(self.werk["dauer"], 2))
        if op == "gelenk":
            n, w = m.get("name"), m.get("werte")
            if n not in G.RUECKENMARK or not isinstance(w, dict): return a(False, grund=f"unbekanntes Gelenk {n}")
            self.werk_neu[n] = w
            return a(True, name=n, anzahl=len(self.werk_neu))
        if op == "speichern":
            d = G.leer()
            d["gelenke"] = {n: dict(d["gelenke"][n], **self.werk_neu.get(n, {})) for n in G.RUECKENMARK}
            d["stehpose_grad"] = m.get("stehpose_grad"); d["rand_grad"] = m.get("rand_grad", G.RAND_GRAD)
            f = G.pruefen(d, self.pflicht)
            if f: return a(False, fehler=f[:6])
            d = G.speichern(pfad(self.k.get("gelenke", "momo_gelenke.json")), d)
            self.werk_neu, self.gel_mtime = {}, None; self.gelenke_laden()
            return a(True, stand=d["stand"])
        return a(False, grund=f"unbekannter Befehl {op}")

    def _einstellungen(self, m, op, modus, a):
        """Einstellungen fürs Laufen (Dashboard): lesen jederzeit; setzen und neu starten nur bei stromlosen Servos. Gesetzt wird in
        momo_einstellungen.json, wirksam nach dem Neustart des Rückenmarks (systemd startet es nach 2 s wieder, stromlos).
        Ausnahme E.SOFORT (1.3.20): diese Schalter gelten sofort und gehen auch im Stehen, nur nicht beim Laufen oder Balancieren."""
        ziel = os.path.join(HIER, E.DATEI)
        if self.vorgabe is None: self.vorgabe = lade_konfig(os.path.join(HIER, "rueckenmark.json"))      # ändert sich nur mit einem Update, danach startet er neu
        vorgabe = self.vorgabe
        if op == "einstellungen":
            eigen, fehler = E.laden(ziel)
            return a(True, schema=E.SCHEMA, vorgabe={n: E.wert(vorgabe, n) for n in E.SCHEMA}, eigen=eigen,
                     wirksam={n: E.wert(self.k, n) for n in E.SCHEMA}, fehler=fehler, neu_starten=eigen != EIGEN["werte"], fw=FW, sofort=list(E.SOFORT))
        neu = m.get("werte")
        sofort = op == "einstellungen_setzen" and isinstance(neu, dict) and bool(neu) and set(neu) <= set(E.SOFORT)
        if sofort:
            if modus not in ("torque_off", "stand"): return a(False, grund="Momo läuft oder balanciert gerade: erst anhalten")
        elif modus != "torque_off" or self.werk or self.dreh and not (op == "neustart" and self.hwi is None):      # ohne Bus hilft nur der Neustart
            return a(False, grund="nur bei stromlosen Servos (erst torque_off schicken)")
        if op == "neustart":
            self.neustart_bei = time.monotonic() + 0.5
            return a(True)
        if not isinstance(neu, dict) or not neu: return a(False, grund="keine Werte")
        eigen, _ = E.laden(ziel)
        fehler = []
        for n, v in neu.items():
            if n not in E.SCHEMA: fehler.append(f"{n}: im Dashboard nicht einstellbar"); continue
            if isinstance(v, dict) and v.get("vorgabe") is True: eigen.pop(n, None); continue      # zurück auf die Vorgabe
            w, f = E.pruefen(n, v)
            if f: fehler.append(f)
            else: eigen[n] = w
        if not fehler: fehler = E.zusammen_pruefen(E.anwenden(vorgabe, eigen))
        if fehler: return a(False, fehler=fehler[:6], grund=fehler[0])
        E.speichern(ziel, eigen)
        if not sofort: return a(True, eigen=eigen, neu_starten=True)
        for n in neu:                                  # self.k ist dasselbe dict wie in Steuerung und Takt
            self.k[n] = eigen.get(n, vorgabe.get(n))
            if n == "mitschrift": self.fehler.pop("Mitschrift", None); self.stand_schlecht = 0
            if n in eigen: EIGEN["werte"] = dict(EIGEN["werte"], **{n: eigen[n]})
            else: EIGEN["werte"] = {x: v for x, v in EIGEN["werte"].items() if x != n}
        print("  Schutzschalter: " + ", ".join(f"{n} {'an' if self.k[n] else 'aus'}" for n in neu), flush=True)
        # Das Laden der Policy hält den Takt sekundenlang an, darum nie unter Strom (verbinden()): einmal aus- und einschalten.
        return a(True, eigen=eigen, neu_starten=eigen != EIGEN["werte"],
                 policy_fehlt=bool(self.k.get("laufen_frei") and self.laeufer is None and modus != "torque_off"))

    def _lage(self, m, op, modus, a):
        """Lagesensor fürs Dashboard. Lesen geht immer; alles, was in den Chip oder in Dateien schreibt, nur bei stromlosen
        Servos: der Chip ist dabei kurz im Konfigurationsmodus und liefert keine Lage."""
        datei = pfad(self.k.get("imu_kalibrierung", L.DATEI))
        if self.imu is None:
            return a(False, grund="Lagesensor fehlt: " + self.fehler.get("Lagesensor BNO055", "noch nicht verbunden"))
        if op == "lage":
            if modus == "walk":
                # Beim Laufen kein Zugriff auf den Sensor: Eine offene Seite „Lagesensor“ hielt jeden zehnten Takt rund 27 ms auf
                d = getattr(self.imu, "last_imu_data", None) or {}
                z = lambda v: [round(float(x), 3) for x in v] if v is not None and len(v) == 3 else [None] * 3
                w = dict(self.lage_auskunft, acc=z(d.get("accelero")), acc_roh=z(d.get("accelero_roh", d.get("accelero"))), gyro=z(d.get("gyro")),
                         euler=None if self.lage_wert is None else [round(math.degrees(self.lage_wert[i]), 3) for i in (2, 0, 1)])
                return a(True, **w, null=self.k.get("lage_null"), eigene=sorted(EIGEN["werte"]), eigene_fehler=EIGEN["fehler"][:4])
            try:
                with bus_frei(self.imu): w = L.auskunft(self.imu, datei)
            except TimeoutError as e: return a(False, grund=str(e))
            self.lage_auskunft = dict(w)
            if m.get("werte"): w["werte"] = L.datei_lesen(datei)[0]      # für die Kopie auf dem Jetson, falls die Karte im Pi stirbt
            return a(True, **w, null=self.k.get("lage_null"), eigene=sorted(EIGEN["werte"]), eigene_fehler=EIGEN["fehler"][:4])
        if modus != "torque_off" or self.dreh or self.werk:
            return a(False, grund="nur bei stromlosen Servos (erst torque_off schicken)")
        chip, sperre = self.imu.imu, getattr(self.imu, "bus_sperre", None) or contextlib.nullcontext()
        try:
            if op == "lage_kalib_speichern":
                with bus_frei(self.imu): st = [int(x) for x in chip.calibration_status]
                if min(st[1:3]) < 3:                       # den Kompass liest weder die Policy noch die Sturzerkennung
                    return a(False, kalib=st, grund="noch nicht fertig kalibriert (Kreisel und Beschleunigung müssen 3 zeigen)")
                with sperre: w = L.offsets_lesen(chip); chip_misst(chip)
                w = L.datei_schreiben(datei, w)
                return a(True, werte={n: list(v) for n, v in w.items()}, kalib=st)
            if op == "lage_kalib_laden":
                w, f = L.offsets_pruefen(m.get("werte"))
                if f: return a(False, grund=f)
                with sperre: L.offsets_schreiben(chip, w); chip_misst(chip)
                L.datei_schreiben(datei, w)
                return a(True, werte={n: list(v) for n, v in w.items()})
            if op == "lage_achsen":
                w, f = E.pruefen("bno055_achsen", m.get("achsen"))
                if f: return a(False, grund=f)
                ziel = os.path.join(HIER, E.DATEI)
                alt, _ = E.laden(ziel)
                with sperre: chip.axis_remap = tuple(w); chip_misst(chip)
                alt.pop("lage_null", None)             # gilt nur für die Achsen, in denen er gemessen wurde
                E.speichern(ziel, dict(alt, bno055_achsen=w))
                EIGEN["werte"] = {n: v for n, v in dict(EIGEN["werte"], bno055_achsen=w).items() if n != "lage_null"}
                self.k["bno055_achsen"], self.k["lage_null"], self.imu.null = w, None, None
                return a(True, achsen=w)
            if op == "lage_null":                      # {"acc": [x, y, z]} ohne Abgleich gemessen, oder {"aus": true}
                w, f = (None, None) if m.get("aus") is True else E.pruefen("lage_null", m.get("acc"))
                if f: return a(False, grund=f)
                ziel = os.path.join(HIER, E.DATEI)
                alt, _ = E.laden(ziel)
                eigen = dict(EIGEN["werte"])
                for d in (alt, eigen):
                    d.pop("lage_null", None)
                    if w: d["lage_null"] = w
                E.speichern(ziel, alt)
                EIGEN["werte"], self.k["lage_null"] = eigen, w
                self.imu.null = L.null_matrix(w) if w else None
                return a(True, null=w)
        except Exception as e:
            return a(False, grund=f"Lagesensor: {type(e).__name__}: {e}"[:160])
        return a(False, grund=f"unbekannter Befehl {op}")

    def werkstatt_takt(self, jetzt):
        """Läuft ein Wackeln, das Ziel nachführen (Dreieck hin und zurück) und prüfen, ob das Gelenk folgt. → [Antworten]."""
        w, h = self.werk, self.hwi
        if not w or h is None: return []
        t = (jetzt - w["t0"]) / w["dauer"]
        soll = w["start"] + w["weg"] * (2 * t if t < 0.5 else max(0.0, 2 - 2 * t))
        try:
            self._roh_io(h).write_goal_position([w["id"]], [soll])
            ist = self._roh_io(h).read_present_position([w["id"]])[0]
        except Exception as e:
            self.werk = None                           # anwenden() schaltet im selben Takt ab und wiederholt es, bis es gelingt
            return [{"t": "werkstatt", "op": w.get("op", "wackeln"), "ok": False, "gelenk": w["n"], "grund": f"Bus: {e}"[:120]}]
        ab = abs(ist - soll); w["ab_max"] = max(w["ab_max"], ab)
        w["ab_seit"] = (w["ab_seit"] or jetzt) if ab > math.radians(4) else None
        blockiert = w["ab_seit"] is not None and jetzt - w["ab_seit"] > 0.3 and t < 1.0
        # Am Ende den Start noch halten, bis das Gelenk dort ist: mit Werkstatt-Kp 6 hängt es sonst ein paar Grad davor und sackt
        # stromlos ab. Höchstens WERK_NACH_S.
        if t >= 1.0 and not blockiert and ab > math.radians(1.5) and jetzt - w["t0"] < w["dauer"] + WERK_NACH_S: return []
        if blockiert or t >= 1.0:
            self.werk = None
            self._roh_io(h).disable_torque([w["id"]])
            return [{"t": "werkstatt", "op": w.get("op", "wackeln"), "ok": not blockiert, "fertig": True, "gelenk": w["n"],
                     "ab_max_grad": round(math.degrees(w["ab_max"]), 1), "grund": "Gelenk folgt nicht (Anschlag oder klemmt)" if blockiert else None}]
        return []

    def kalib_merken(self, jetzt, modus):
        """Der BNO055 gleicht sich im Betrieb selbst ab. Meldet er Kreisel und Beschleunigung fertig und sind die Servos stromlos, die
        Werte ohne Zutun sichern: einmal je Start, höchstens einmal am Tag. Der Chip misst dabei kurz nicht."""
        if self.imu is None or self.kalib_gemerkt or jetzt - self.kalib_t < 5.0: return False
        self.kalib_t = jetzt
        if modus != "torque_off" or self.dreh or self.werk: self.kalib_gut = 0; return False
        try:
            ziel, chip = pfad(self.k.get("imu_kalibrierung", L.DATEI)), self.imu.imu
            _, stand = L.datei_lesen(ziel)
            if stand is not None and 0 <= time.time() - stand < 86400: return False
            with bus_frei(self.imu): st = [int(x) for x in chip.calibration_status]
            self.kalib_gut = self.kalib_gut + 1 if min(st[1:3]) == 3 else 0
            if self.kalib_gut < 3: return False
            with bus_frei(self.imu): w = L.offsets_lesen(chip); chip_misst(chip)
            L.datei_schreiben(ziel, w); self.kalib_gemerkt = True
            print("Lagesensor: eigene Kalibrierung gesichert", flush=True); return True
        except Exception as e:
            self.kalib_gut = 0; print(f"Lagesensor: Kalibrierung nicht gesichert: {type(e).__name__}: {e}"[:160], flush=True); return False

    def _roh_pruefen(self, jetzt):
        """Beim Laufen prüft der Laeufer die Messwerte, sonst hier direkt am Chip: get_data nähme dem Laeufer Messungen weg."""
        chip = self.imu.imu
        if self.war == "walk": self.roh.leeren(); self.roh_grund = None; return
        if jetzt - self.roh_t < 0.2 or not hasattr(type(chip), "acceleration"): return
        self.roh_t = jetzt
        g, a = chip.gyro, chip.acceleration
        if g and a and None not in g and None not in a: self.roh_grund = self.roh.sehen(g, a)

    def lage(self, jetzt):
        if self.imu is None: return None
        if jetzt - self.lage_t >= 0.05:
            self.lage_t = jetzt
            if self.lage_seit is None: self.lage_seit = jetzt
            try:
                with bus_frei(self.imu):
                    self._roh_pruefen(jetzt)
                    e = self.imu.imu.euler             # (heading, roll, pitch) in Grad, adafruit_bno055
                if self.roh_grund is None and e and None not in e and all(map(math.isfinite, e)):
                    self.lage_wert = (math.radians(e[1]), math.radians(e[2]), math.radians(e[0])); self.lage_ok_t = jetzt
                    self.fehler.pop("Lage", None)
            except Exception: pass
            if jetzt - self.lage_ok_t > LAGE_ALT_S and self.lage_wert is not None:
                self.lage_wert = None; self.fehler["Lage"] = (self.roh_grund or f"Lagesensor liefert seit {LAGE_ALT_S} s nichts") + ", Sturz nicht erkennbar"
            elif self.lage_wert is None and "Lage" not in self.fehler and jetzt - max(self.lage_ok_t, self.lage_seit) > 1.0:
                self.fehler["Lage"] = (self.roh_grund or "Lagesensor liefert nichts") + ", Sturz nicht erkennbar"      # auch, wenn er seit dem Start nie geliefert hat
        return self.lage_wert

    def fuesse_lesen(self):
        try: return [int(bool(x)) for x in self.fuesse.get()] if self.fuesse else None
        except Exception: return None

    def stop_leitung(self):
        # Ab Werk an. Ohne Front-Sensor ausschaltbar
        if self.stop_pin is None or not self.k.get("stop_leitung", True): return False
        try: w = not self.stop_pin.value
        except Exception as e:                         # nicht lesbar heißt: eine Wand bliebe unbemerkt. Gilt wie eine aktive Leitung.
            self.fehler["STOP-Leitung"] = f"nicht lesbar: {type(e).__name__}: {e}"[:160]
            return True
        self.fehler.pop("STOP-Leitung", None)
        return w

    def akku(self, jetzt):
        if self.ina is None: return None
        if jetzt - self.akku_t >= 0.2:
            self.akku_t = jetzt
            try: self.akku_wert = self.ina.lesen()
            except Exception: self.akku_wert = None
        return self.akku_wert

    def servo_temp_max(self, jetzt):
        if self.messung is not None: return self.temp      # kommt dort in jedem Takt mit
        lies = getattr(getattr(self.hwi, "io", None), "read_present_temperature", None)
        einzeln = self.war == "walk"                   # beim Laufen je Takt nur ein Servo, alle zusammen dauern zu lange (1.3.22)
        if lies is None or not self.temp_lesbar or jetzt - self.temp_t < (0.2 if einzeln else 2.0): return self.temp
        self.temp_t = jetzt
        try:
            namen = [n for n, i in self.hwi.joints.items() if i not in self._kopf_ids(self.hwi)]
            if einzeln: self.temp_n = (self.temp_n + 1) % len(namen); namen = [namen[self.temp_n]]
            werte = lies([self.hwi.joints[n] for n in namen])
            neu = {n: int(t) for n, t in zip(namen, werte) if t is not None}
            self.temps = {**self.temps, **neu} if einzeln else neu
            self.temp = max(self.temps.values()) if self.temps else None
        except Exception: self.temp_lesbar = False
        except ENDE: raise
        except BaseException as e: self._bus_kaputt(e)
        return self.temp

    def _stromlos(self, jetzt):
        self.hwi.turn_off()
        self.dreh, self.ein_phase, self.aus_sicher, self.aus_t = False, None, True, jetzt

    def beenden(self):
        """Programmende (SIGTERM, Neustart): Servos stromlos. Danach regelt sie niemand mehr und kein Reflex schützt sie."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < BEENDEN_S:
            try:
                if self.hwi is None: self._bus_oeffnen()
                self._stromlos(t0)
                self._mitschrift_ende("Programmende"); self.mitschrift.warten(1.0); return
            except ENDE: raise
            except BaseException as e:
                print("  Beenden, Servo-Bus:", repr(e)[:160], flush=True)
                self.bus_verwerfen(); time.sleep(0.1)

    def _kps(self):
        k = self.k
        kps = [k["kp"]] * 14; kps[5:9] = [k["kp_kopf"]] * 4
        return kps

    def _lesbar(self, ist):
        return ist is not None and len(ist) == len(self.hwi.joints) and all(math.isfinite(v) for v in ist)

    def _halten(self):
        """Neuer Bus, Servos waren vorher an: Sie halten ihr letztes Ziel noch, wenn nur der Adapter weg war. Dann voll steif weiter,
        ohne die weiche Phase des Einschaltens. Stehen sie woanders, waren sie stromlos: dann neu einschalten."""
        h = self.hwi
        ist = h.get_present_positions()
        if not self._lesbar(ist): raise RuntimeError("Ist-Lage nicht lesbar")
        nah = all(abs(v - self.ziel.get(n, v)) < 0.35 for n, v in zip(h.joints, ist) if n in self.pflicht)
        if self.ein_phase is None and nah:
            h.set_kds([self.k["kd"]] * 14); h.set_kps(self._kps())
        else: self.dreh = False

    def anwenden(self, modus, geschw, kopf, jetzt):
        """kopf: (hals, nick, gier, roll) in Grad. Ein einzelner Busfehler: letztes Ziel halten, nächster Takt versucht es wieder."""
        ohne_ziel, self.ohne_ziel = self.ohne_ziel, math.inf
        if self.mitschrift.n and (self.war is None or self.war == "stand" and self.mit_lauf): self._mitschrift_ende(modus)
        if self.hwi is None: return
        t0 = time.monotonic()
        try: self._anwenden(modus, geschw, kopf, jetzt, ohne_ziel)
        except ENDE: raise
        except Exception as e:
            self.bus_fehler += 1; self.bus_folge += 1
            self.bus_seit = jetzt if self.bus_seit is None else self.bus_seit
            self.fehler["Servo-Bus"] = f"{type(e).__name__}: {e}"[:160]
            print("  Servo-Bus:", self.fehler["Servo-Bus"], flush=True)
            # self.dreh und self.ziel bleiben: die Servos halten weiter, der neue Bus muss das wissen.
            if self.bus_folge >= BUS_FOLGE or jetzt + time.monotonic() - t0 - self.bus_seit >= BUS_WEG_S: self.bus_verwerfen()
        except BaseException as e:
            if modus == "torque_off": self.dreh, self.ein_phase = False, None
            self._bus_kaputt(e)
        else:
            if self.bus_folge: self.bus_folge, self.bus_seit = 0, None; self.fehler.pop("Servo-Bus", None)

    def _anwenden(self, modus, geschw, kopf, jetzt, ohne_ziel):
        """Vorzeichen des Kopfs je Gelenk aus rueckenmark.json (MESSEN)."""
        h, k = self.hwi, self.k
        if modus == "torque_off" or not self.eingerichtet()[0]:     # zweite Schranke zur Steuerung
            self.war = None
            if self.messung is not None: return self._messung_ende("Beine wurden stromlos", stromlos=True)
            if self.dreh or not self.werk and (not self.aus_sicher or jetzt - self.aus_t >= STROMLOS_WDH_S): self._stromlos(jetzt)
            return
        if self.werk: return                   # Werkstatt wackelt gerade ein Gelenk
        if self.messung is not None: return self._messung_takt(h, jetzt)
        if self.neu_verbunden:
            if self.dreh: self._halten()
            self.neu_verbunden = False
        if not self.dreh:                      # Einschalten: erst die Ist-Lage halten (wenig Kraft), dann langsam in die Stehpose
            ist = h.get_present_positions()
            if not self._lesbar(ist): raise RuntimeError("Ist-Lage nicht lesbar, Servos bleiben aus")
            self.aus_sicher = False
            h.kps = self._kps(); h.set_kds([k["kd"]] * 14)
            ziel = {n: float(v) for n, v in zip(h.joints.keys(), ist)}
            h.set_position_all(ziel); self.ziel = ziel
            h.io.set_kps(list(h.joints.values()), list(h.low_torque_kps))
            self.dreh, self.ein_phase, self.einschalt = True, jetzt, True
        v = k["kopf_vorzeichen"]
        if self.hals_jetson:                   # Kopfbefehl an die Policy = gemeldete Stellung relativ zur Grundstellung
            kopf_rad = [self.kopf_jetson.ist[n] - h.init_pos.get(n, 0.0) for n in G.HALS]
        else:
            kopf_rad = [math.radians(w) * s for w, s in zip(kopf, (v["neck_pitch"], v["head_pitch"], v["head_yaw"], v["head_roll"]))]
        if self.ein_phase is not None:
            if jetzt - self.ein_phase < 1.0: return
            h.set_kps(h.kps); self.ein_phase = None
        if modus == "walk" and self.laeufer is not None and not self.einschalt:
            if self.war != "walk":
                self.laeufer.zuruecksetzen(self.ziel); ohne_ziel = 0; self.schlecht.clear(); self.schlecht_seit = None
            self.war, self.ohne_ziel = "walk", ohne_ziel + 1        # vor dem Schreiben: auch ein Busfehler zählt als Takt ohne Ziel
            self.schlecht.append(1)
            if self.schlecht_seit is None: self.schlecht_seit = jetzt
            t0, d, stand = time.monotonic(), None, 2
            try:
                d = self.laeufer.schritt([geschw[0], geschw[1], geschw[2]] + kopf_rad)
                stand = 0 if d else 1
            except PolicyFehler as e: self._abbruch(str(e)[:160]); return
            finally: self._mitschreiben(d, stand)
            if d: self.ziel, self.ohne_ziel, self.schlecht_seit = d, 0, None; self.schlecht[-1] = 0
            elif self.ohne_ziel >= POLICY_LUECKE or jetzt + time.monotonic() - t0 - self.schlecht_seit >= BUS_WEG_S:
                self._abbruch("kein brauchbares Ziel mehr (ungültige Zahl oder Servos nicht lesbar)")
            if self.war == "walk" and sum(self.schlecht) >= SCHLECHT_MAX:
                self._abbruch(f"{SCHLECHT_MAX} von {SCHLECHT_FENSTER} Takten ohne brauchbares Ziel")
            return
        ziel = dict(h.init_pos)
        for n, w in zip(("neck_pitch", "head_pitch", "head_yaw", "head_roll"), kopf_rad): ziel[n] = h.init_pos[n] + w
        ziel = self._begrenzen(ziel)
        tempo = k.get("einschalt_max_rad_s", 0.5) if self.einschalt else k["stand_max_rad_s"]
        neu = begrenze_schritt(self.ziel, ziel, tempo / k["takt_hz"])
        h.set_position_all(neu); self.ziel = neu       # gemerkt erst nach dem Schreiben, wie beim Laufen
        if self.einschalt and all(abs(self.ziel[n] - v) < 1e-3 for n, v in ziel.items() if not (self.hals_jetson and n in G.HALS)):
            self.einschalt = False
        self.war = "stand"
        if k.get("mitschrift"): self._stand_mitschreiben(h, neu)

    # ------------------------------------------------------------------ Beinservos einzeln vermessen (servotest.py)

    def vermessen(self, m, jetzt, st, pct):
        """Werkstatt-Befehl „vermessen“. tun: start | abbruch | stand. kopf: Registerblöcke der Kopfservos vom Jetson. → [Antworten]"""
        tun, grund = m.get("tun"), None
        if tun == "abbruch": self._messung_ende("abgebrochen")
        elif tun == "start":
            grund = "läuft schon" if self.messung is not None else self._messung_hindert(st, pct) or self._messung_start(m, jetzt)
        return [self._messung_melden(grund is None, **({"abgelehnt": grund} if grund else {}))]

    def _messung_melden(self, ok=True, **f):
        s = self.mess_stand if self.messung is None else self.messung.stand(True)
        return dict({"t": "werkstatt", "op": "vermessen", "ok": ok}, **s, **f)

    def _messung_hindert(self, st, pct):
        fuesse, grenze = self.fuesse_lesen(), _zahl_oder(self.k["akku"].get("laufen_ab_prozent"), None)
        return ("Servo-Bus fehlt" if self.hwi is None else "Gelenke sind nicht eingerichtet" if self.gel_fehler
                else "Er steht noch nicht in der Stehpose" if st.modus != "stand" or st.wunsch != "stand" or self.war != "stand" or self.einschalt or self.ein_phase is not None or self.neu_verbunden
                or any(abs(self.ziel[n] - self.hwi.init_pos[n]) > 1e-3 for n in G.BEINE)
                else "Der Sensor vorn meldet ein Hindernis" if st.stop_aktiv
                else "Fußschalter nicht lesbar" if fuesse is None else "Beide Füße müssen in der Luft hängen" if any(fuesse)
                else "Akku zu leer" if grenze is None or pct is not None and pct <= grenze
                else "„Läufe mitschreiben“ ist aus" if not self.k.get("mitschrift") else None)

    def _messung_start(self, m, jetzt):
        """Servoleitung von rustypot übernehmen, die Servos halten dabei ihr Ziel. → Grund, wenn es nicht geht, sonst None."""
        h, io, name = self.hwi, self.hwi.io, "bus"
        if isinstance(io.bus, BeinIO): io, name = io.bus, "io"
        setattr(io, name, None)                            # rustypot gibt die Schnittstelle erst frei, wenn niemand mehr darauf zeigt
        try:
            bus = servotest.ServoBus(self.k["bus_port"]); setattr(io, name, bus)
            g = {n: tuple(map(math.degrees, self.grenzen[n])) for n in G.BEINE}
            self.messung = servotest.Vermessung(bus, {n: h.joints[n] for n in G.BEINE}, {n: math.degrees(h.init_pos[n]) for n in G.BEINE}, g, self.k["takt_hz"])
            kopf = m.get("kopf") if isinstance(m.get("kopf"), dict) else {}
            try: self.messung.register.update({str(int(i)): servotest.register_lesbar(b) for i, b in kopf.items()})
            except (TypeError, ValueError, AttributeError, KeyError): print("  Vermessung: Register der Kopfservos unlesbar", flush=True)
        except Exception as e: self._bus_neu(); return f"Servoleitung: {type(e).__name__}: {e}"[:160]
        print("  Vermessung der Beinservos beginnt", flush=True)
        return None

    def _bus_neu(self):
        self.bus_verwerfen(); self._versuch("Servo-Bus", -math.inf, self._bus_oeffnen, -math.inf)      # scheitert es, versucht verbinden() es gleich wieder

    def messung_pruefen(self, st, jetzt):
        """Vor den Reflexen dieses Takts. → [Meldungen]"""
        v = self.messung
        if v is not None:
            weg = st.cmd_t is None or jetzt - st.cmd_t > self.k["herzschlag_s"]
            grund = ("Der Jetson schweigt" if weg else "STOP, Sensor vorn" if st.stop_aktiv else "ein anderer Befehl kam" if st.wunsch != "stand" or any(st.geschw_ziel)
                     else "ein Fuß hat Boden" if v.boden_pruefen(self.fuesse_lesen()) else None)
            if grund:
                if st.wunsch == "walk": st.sperre = "vermessung"      # sonst liefe er aus der Teststellung los
                self._messung_ende(grund)
        if self.mess_aus:
            self.mess_aus = False
            if st.wunsch != "torque_off" and st.sperre != "sturz": st.sperre = "vermessung_aus"      # sonst schaltete der nächste „stand“ sie wieder ein
        if not self.mess_neu: return []
        self.mess_neu = False
        return [self._messung_melden()]

    def _messung_ende(self, grund, stromlos=False):
        """grund None: fertig. Danach fährt ihn der gewöhnliche Stand mit stand_max_rad_s in die Stehpose, außer bei stromlos."""
        v = self.messung
        if v is None: return
        if stromlos:
            try: self._stromlos(time.monotonic())
            except Exception as e: print("  Vermessung, Abschalten:", repr(e)[:160], flush=True)
            self.dreh, self.ein_phase, self.aus_sicher, self.mess_aus = False, None, False, True
        if grund and v.gelenk: v.ergebnis[v.gelenk] = grund
        self._messung_sichern(grund); v.grund, v.gelenk = grund, None
        self.mess_stand, self.mess_neu = v.stand(False), True
        print(f"  Vermessung: {grund or 'fertig'}", flush=True)
        self._bus_neu()
        if not self.temp_lesbar: self.temps, self.temp = {}, None

    def _messung_sichern(self, abbruch=None):
        v, h = self.messung, self.hwi
        self.mess_mit.sichern(dict(self._mitschrift_meta("stand"), art="servotest", abbruch=abbruch, gelenk=v.gelenk, ids=dict(v.ids), register=v.register, abschnitte=list(servotest.ABSCHNITTE),
                                   akku_volt=[v.volt_vorher, self.akku_wert[0] if self.akku_wert else v.volt], temperatur=dict(v.temps), grundstellung=[float(x) for x in h.init_pos.values()]))

    def _messung_takt(self, h, jetzt):
        """Erst lesen, dann prüfen, dann schreiben: t[0] liegt direkt vor dem Lesen, t[3] direkt nach dem Schreiben."""
        v, nan = self.messung, math.nan
        try:
            if v.register_takt(): return
            if v.plan is None and v.begonnen and not v.offen: return self._messung_ende(None)
            t0 = time.monotonic(); w = v.messen(); t1 = time.monotonic()
            z = None
            if w is not None:
                vz, off = h.io.vz, h.joints_offsets
                ist = {n: vz.get(i, 1) * w[i]["pos"] - off.get(n, 0.0) for n, i in v.ids.items()}
                self.bein_ist = (t1, dict({n: self.kopf_jetson.ist[n] for n in G.HALS} if self.hals_jetson else {}, **ist)); self.temps, self.temp = dict(v.temps), max(v.temps.values())
                v.volt = v.pruefen(jetzt, w, {n: math.degrees(x) for n, x in ist.items()}, {n: math.degrees(self.ziel[n]) for n in ist}, self.akku_wert[0] if self.akku_wert else None)
                if v.volt_vorher is None: v.volt_vorher = v.volt
                z = v.naechstes()
                if z is None:
                    if v.gelenk is not None and v.plan is None: v.ergebnis[v.gelenk] = "gemessen"; self._messung_sichern(); self.mess_neu = True; v.gelenk = None
                    return
                _, v.abschnitt, grad = z
                soll = self._begrenzen(dict(self.ziel, **{n: math.radians(x) for n, x in grad.items()}))
                neu = begrenze_schritt(self.ziel, soll, (self.k.get("max_motor_rad_s") or 5.24) / self.k["takt_hz"])
                h.set_position_all(neu); self.ziel = neu
            if v.plan is None: return
            t3, imu, teile = time.monotonic(), getattr(self.imu, "last_imu_data", None) or {}, list(h.joints)
            je = lambda f: [w[v.ids[n]][f] if w and n in v.ids else nan for n in teile]
            self.mess_mit.zeile(t=[t0, t1, nan, t3, imu.get("t", nan)], obs=[nan] * 101, aktion=[nan] * 14, ziel=[self.ziel[n] for n in teile],
                                ist=[self.bein_ist[1].get(n, nan) if w else nan for n in teile], acc_roh=imu.get("accelero_roh", [nan] * 3), lage=self.lage_wert or [nan] * 3, phase=nan, stand=4,
                                test_gelenk=teile.index(v.gelenk), test_abschnitt=servotest.ABSCHNITTE.index(v.abschnitt), servo_strom=je("strom"), servo_last=je("last"), servo_volt=je("volt"), servo_temp=je("temp"),
                                akku=self.akku_wert or [nan, nan])
        except servotest.Halt as e: self._messung_ende(str(e), e.stromlos)
        except Exception as e: self._messung_ende(f"Servoleitung: {type(e).__name__}: {e}"[:160], stromlos=True)

    def _mitschreiben(self, d, stand):
        if not self.k.get("mitschrift"): return
        try:
            l, h = self.laeufer, self.hwi
            if l.letzte_obs is None: return
            self.mit_lauf = True
            nan, imu = [math.nan], getattr(self.imu, "last_imu_data", None) or {}
            ist = self.bein_ist[1] if self.bein_ist and self.bein_ist[0] >= l.zeiten[0] else {}
            self.mitschrift.zeile(
                t=[*l.zeiten, time.monotonic(), imu.get("t", math.nan)], obs=l.letzte_obs, aktion=nan * 14 if l.letzte_aktion is None else l.letzte_aktion,
                ziel=[d[n] for n in h.joints] if d else nan * len(h.joints), ist=[ist.get(n, math.nan) for n in h.joints],
                acc_roh=imu.get("accelero_roh", nan * 3), lage=self.lage_wert or nan * 3, phase=float(l.rl.imitation_i), stand=stand)
        except Exception as e: self._mitschrift_aus(e)

    def _mitschrift_aus(self, e):
        self.k["mitschrift"] = False                       # bis zum Neustart oder bis jemand den Schalter neu umlegt
        self.fehler["Mitschrift"] = (e if isinstance(e, str) else f"{type(e).__name__}: {e}")[:160]; print("  Mitschrift:", self.fehler["Mitschrift"], flush=True)

    def _stand_mitschreiben(self, h, ziel):
        """Starre Stehpose: Soll und Ist zeigen, wie weit die Servos unter Last nachgeben. Sonst liest das Rückenmark im Stand nicht mit."""
        l = self.laeufer
        if l is None or not l.obs_n or self.mit_lauf: return      # mit_lauf: der Lauf davor ist noch nicht gesichert
        t0, nan = time.monotonic(), math.nan
        try:
            try: ist, grund = h.get_present_positions(), None
            except ENDE: raise
            except Exception as e: ist, grund = None, f"{type(e).__name__}: {e}"
            t1 = time.monotonic()
            if grund or t1 - t0 > BEIN_LANGSAM_S:
                self.stand_schlecht += 1
                if self.stand_schlecht >= STAND_FOLGE or t1 - t0 > STAND_SEHR_LANGSAM_S:
                    self._mitschrift_aus(f"Servos im Stand {self.stand_schlecht}-mal hintereinander nicht lesbar ({grund})" if grund else
                                         f"Servos antworten im Stand zu langsam: {self.stand_schlecht}-mal hintereinander, zuletzt {1000 * (t1 - t0):.0f} ms")
                return
            self.stand_schlecht = 0
            imu = getattr(self.imu, "last_imu_data", None) or {}
            self.mitschrift.zeile(
                t=[t0, t1, nan, time.monotonic(), imu.get("t", nan)], obs=[nan] * l.obs_n, aktion=[nan] * 14, ziel=[ziel[n] for n in h.joints],
                ist=[nan] * len(h.joints) if ist is None or len(ist) != len(h.joints) else [float(v) for v in ist], acc_roh=imu.get("accelero_roh", [nan] * 3), lage=self.lage_wert or [nan] * 3,
                phase=nan, stand=3)
        except ENDE: raise
        except Exception as e: self._mitschrift_aus(e)

    def _mitschrift_meta(self, danach):
        k, gel = self.k, (self.gelenke or {}).get("gelenke") or {}
        return {
            "md5_modell": self.md5.get("modell"), "md5_polynom": self.md5.get("polynom"), "nb_steps_in_period": getattr(getattr(self.laeufer, "prm", None), "nb_steps_in_period", None),
            "grenzen_rad": {n: list(map(float, w)) for n, w in self.grenzen.items()},
            "versatz_rad": {n: float(w) for n, w in getattr(self.hwi, "joints_offsets", {}).items()} if self.hwi is not None else G.versatz_rad(self.gelenke) if self.gelenke else None,
            "richtung": {n: (gel.get(n) or {}).get("richtung", 1) for n in G.BEINE},
            "fw": FW, "danach": danach, "abbruch": self.abbruch_grund, "modell": os.path.basename(str(k.get("modell"))), "gelenke": list(self.init_orig or ()),
            "grundstellung": [float(v) for v in self.laeufer.rl.init_pos] if self.laeufer is not None else None,
            "obs_aufbau": "Kreisel 3, Beschleunigung 3, Fahrbefehl 7, Stellung minus Grundstellung 14, Geschwindigkeit mal 0,05 14, letzte drei Aktionen je 14, Motorziele 14, Füße 2 (links, rechts), Phase 2",
            "einstellungen": {n: k.get(n) for n in ("takt_hz", "kp", "kp_kopf", "kd", "action_scale", "max_motor_rad_s", "filter_hz", "kopf_aktion_null", "aktion_wie_training",
                                                    "phase_versatz", "phase_halten", "stand_ruhig", "lage_null", "bno055_achsen", "geschw_grenzen", "anfahr_rampe", "stick_glaetten")}}

    def _mitschrift_ende(self, danach):
        try: self.mitschrift.sichern(self._mitschrift_meta(danach))
        except Exception as e: self.mitschrift.n = 0; print("  Mitschrift:", repr(e)[:160], flush=True)
        self.abbruch_grund, self.mit_lauf = None, False

    def _abbruch(self, grund):
        """Die Policy fällt aus: Ziel bleibt stehen, die Steuerung sperrt im nächsten Takt und führt ihn in die Stehpose."""
        print("  Laufpolicy:", grund, flush=True)
        self.ausfall, self.ohne_ziel, self.war = grund, math.inf, None
        self.abbruch_grund = grund                             # für die Mitschrift: ausfall hat die Steuerung dann schon abgeholt
        self.laeufer.filter_leeren()


class Ina226:
    """Busspannung und Strom (wie inbetriebnahme/ina226_test.py: Shunt 2 mΩ, 1 mA/Bit, 16 Mittelungen)."""

    def __init__(self, adresse=0x40, shunt_ohm=0.002, strom_vorzeichen=1, bus=1, **_):
        from smbus2 import SMBus
        self.b, self.a, self.vz, self.lsb = SMBus(bus), adresse, strom_vorzeichen, 0.001
        if self._lies(0xFE) != 0x5449: raise RuntimeError("kein INA226 auf 0x%02X" % adresse)
        cal = int(0.00512 / (self.lsb * shunt_ohm))
        self._schreib(0x00, 0x4527); self._schreib(0x05, cal)

    def _lies(self, reg, vz=False):
        v = self.b.read_word_data(self.a, reg); v = ((v & 0xFF) << 8) | (v >> 8)
        return v - 65536 if vz and v > 32767 else v

    def _schreib(self, reg, v):
        self.b.write_word_data(self.a, reg, ((v & 0xFF) << 8) | (v >> 8))

    def lesen(self):
        return self._lies(0x02) * 1.25e-3, self._lies(0x04, True) * self.lsb * self.vz


class Nebenher:
    """Messwerte in einem eigenen Faden holen (1.3.22), damit das Lesen den Regeltakt nicht aufhält. lesen() liefert den letzten Wert
    und wirft, wenn er älter als alt_s ist. Der erste Wert kommt sofort, ein Fehler dabei geht an den Aufrufer."""

    def __init__(self, lies, alle_s, alt_s=1.0):
        self.lies, self.alle_s, self.alt_s = lies, alle_s, alt_s
        self.wert = (time.monotonic(), lies())
        threading.Thread(target=self._lauf, daemon=True).start()

    def _lauf(self):
        while True:
            time.sleep(self.alle_s)
            try: self.wert = (time.monotonic(), self.lies())
            except Exception: pass

    def lesen(self):
        t, w = self.wert
        if time.monotonic() - t > self.alt_s: raise TimeoutError("kein frischer Messwert")
        return w


# ---------------------------------------------------------------------------------------------------- Ablauf

def sd_melden(text):
    """Nachricht an systemd (sd_notify ohne Zusatzpaket). Ohne Dienst gibt es NOTIFY_SOCKET nicht, dann nichts."""
    ziel = os.environ.get("NOTIFY_SOCKET")
    if not ziel: return
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
            s.settimeout(0.01)                         # der Takt wartet nie auf systemd
            s.sendto(text.encode(), "\0" + ziel[1:] if ziel[0] == "@" else ziel)
    except OSError: pass


def sd_lang(an):
    """Während die Policy lädt (stromlos, mehrere Sekunden), darf der Takt länger stehen, als WatchdogSec erlaubt."""
    normal = os.environ.get("WATCHDOG_USEC")
    if normal: sd_melden("WATCHDOG_USEC=60000000" if an else f"WATCHDOG_USEC={normal}"); sd_melden("WATCHDOG=1")


class Rueckenmark:
    def __init__(self, k, hw, leitung):
        self.k, self.hw, self.l = k, hw, leitung
        self.st, self.akku = Steuerung(k), Akku(**k["akku"])
        self.seq, self.zustand_t, self.ready_t, self.verbunden_t = 0, -1e9, -1e9, -1e9
        self.fehler_gemeldet = {}
        self.pct = None
        self.takte = collections.deque(maxlen=int(5 * k["takt_hz"]))   # Dauer der letzten Takte (s), für die Zustandsseite
        self.marken, self.teile = [], {"spaet": {}, "sonst": {}}
        self.lauf_takte = collections.deque(maxlen=int(60 * k["takt_hz"]))      # nur beim Balancieren und Laufen, letzter Lauf

    def takt(self, jetzt):
        k = self.k
        marken = self.marken = [("", time.monotonic())]      # Abschnitte dieses Takts, für „gesundheit“ (1.3.22)
        fertig = lambda name: marken.append((name, time.monotonic()))
        if jetzt - self.verbunden_t >= 1.0:
            self.verbunden_t = jetzt; self.hw.verbinden(jetzt)
            for n, f in list(getattr(self.hw, "fehler", {}).items()):
                if self.fehler_gemeldet.get(n) != f: self.fehler_gemeldet[n] = f; self.l.senden({"t": "event", "name": "error", "teil": n, "text": f})
        if self.st.cmd_t is None and jetzt - self.ready_t >= 5.0:      # bis der Jetson spricht: alle 5 s „bin da“
            self.ready_t = jetzt; self.l.senden({"t": "ready", "fw": FW})
        fertig("Verbinden")
        neu = self.l.lesen()
        # Vom Werkstatt-Lesen nur das jüngste: bei stummem Servo dauert jedes 1 s, gestaut hielten sie den Takt länger an als WatchdogSec.
        lesen = [i for i, m in enumerate(neu) if m.get("t") == "werkstatt" and m.get("op") == "lesen"]
        if lesen: self.hw.werk_lesen_t = jetzt                  # 1.3.18: dann liest beine_melden nicht selbst
        for i in reversed(lesen[:-1]): del neu[i]
        for m in neu:
            # Jede Nachricht für sich: eine kaputte darf weder die übrigen (torque_off) noch die Reflexe dieses Takts verhindern.
            try: self.nachricht(m, jetzt)
            except ENDE: raise
            except BaseException as e: self._melden(f"Nachricht {str(m.get('t'))[:20]}", e)
        for e in getattr(self.hw, "werkstatt_takt", lambda j: [])(jetzt): self.l.senden(e)
        nb = getattr(self.hw, "neustart_bei", None)
        if nb is not None and jetzt >= nb and self.st.modus == "torque_off":
            print("Neustart auf Wunsch des Dashboards (neue Einstellungen), Servos stromlos", flush=True)
            raise SystemExit(0)                                     # systemd (Restart=always) startet das Rückenmark neu
        for e in getattr(self.hw, "messung_pruefen", lambda s, j: [])(self.st, jetzt): self.l.senden(e)
        fertig("Nachrichten")
        ak = self.hw.akku(jetzt); fertig("Akku")
        ev = []
        if ak: self.pct, ev = self.akku.messen(ak[0], ak[1], jetzt)
        lage = self.hw.lage(jetzt); fertig("Lage")
        ein = getattr(self.hw, "eingerichtet", None)
        laeuft = getattr(self.hw, "policy_laeuft", None)
        ausfall = getattr(self.hw, "ausfall_holen", None)
        self.st.fehlt = getattr(self.hw, "laufen_fehlt", lambda: None)()
        modus, ev2 = self.st.schritt(jetzt, self.hw.stop_leitung(), lage, self.pct, self.hw.laufen_moeglich(), ein() if ein else None,
                                     self.hw.fuesse_lesen(), laeuft() if laeuft else None, ausfall() if ausfall else None, lage is None)
        for e in ev + ev2: self.l.senden(e)
        fertig("Reflexe")
        self.hw.anwenden(modus, self.st.geschw, self.st.kopf_ziel(jetzt), jetzt)
        zeiten = getattr(getattr(self.hw, "laeufer", None), "zeiten", None) or [math.nan] * 3
        if zeiten[0] >= marken[-1][1]: marken += [(n, t) for n, t in zip(("Vorlauf", "Beobachtung", "Policy"), zeiten) if t == t]
        fertig("Schreiben")
        getattr(self.hw, "kalib_merken", lambda j, m: None)(jetzt, modus)
        per = 1.0 / k["zustand_hz"]
        if jetzt >= self.zustand_t + per - 1e-6:          # im Mittel genau zustand_hz, auch wenn der Takt nicht aufgeht
            self.zustand_t = max(self.zustand_t + per, jetzt - per); self.seq += 1
            self.l.senden(self.zustand(modus, lage, ak, jetzt))
        fertig("Zustand")

    def _takt_merken(self, dauer):
        """Ein Takt beim Balancieren oder Laufen: Dauer und Summe je Abschnitt, getrennt nach pünktlich und spät."""
        self.lauf_takte.append(dauer)
        g = self.teile["spaet" if dauer > 1.5 / self.k["takt_hz"] else "sonst"]
        g["n"] = g.get("n", 0) + 1
        for (_, a), (n, b) in zip(self.marken, self.marken[1:]): g[n] = g.get(n, 0.0) + b - a
        if self.marken: g["Warten"] = g.get("Warten", 0.0) + dauer - (self.marken[-1][1] - self.marken[0][1])

    def nachricht(self, m, jetzt):
        if m.get("t") == "kopf":                      # 1.2.0: Stellung von Hals und Kopf vom Jetson (kein Herzschlag)
            aus = getattr(self.hw, "kopf_melden", lambda m_, j: [])(m, jetzt)
        elif m.get("t") == "werkstatt" and m.get("op") == "gesundheit": aus = [self.gesundheit()]
        elif m.get("t") == "werkstatt" and m.get("op") == "vermessen" and hasattr(self.hw, "vermessen"): aus = self.hw.vermessen(m, jetzt, self.st, self.pct)
        elif m.get("t") == "werkstatt" and m.get("op") == "vital_schluessel":    # 1.3.17: Schlüssel für vital.json, nur über das Kabel
            aus = [{"t": "werkstatt", "op": "vital_schluessel", "ok": True, "schluessel": vital_schluessel()}]
        elif m.get("t") == "werkstatt":
            w = getattr(self.hw, "werkstatt", None)
            aus = w(m, jetzt, self.st.modus) if w else [{"t": "werkstatt", "op": m.get("op"), "ok": False, "grund": "keine Werkstatt"}]
        else: aus = self.st.befehl(m, jetzt)
        for e in aus: self.l.senden(e)

    def _melden(self, teil, e):
        """Fehler einmal melden, nicht in jedem Takt. Ein Absturz in rustypot verwirft dazu den Bus."""
        text = repr(e)[:160]
        if not isinstance(e, Exception) and hasattr(self.hw, "_bus_kaputt"): self.hw._bus_kaputt(e)
        if self.fehler_gemeldet.get(teil) == text: return
        self.fehler_gemeldet[teil] = text
        print(f"  {teil}:", text, flush=True)
        self.l.senden({"t": "event", "name": "error", "teil": teil, "text": text})

    def gesundheit(self):
        """Wie Microduck „monitor“: Takt (Soll, Ist, größte Abweichung, verspätete Takte) über die letzten 5 s, Busfehler,
        Temperatur je Bein-Servo, Teile mit Fehler."""
        soll = self.k["takt_hz"]; d = list(self.takte)
        ist = round(len(d) / sum(d), 1) if d and sum(d) > 0 else None
        return {"t": "werkstatt", "op": "gesundheit", "ok": True, "fw": FW, "takt_soll_hz": soll, "takt_ist_hz": ist,
                "abweichung_ms": round(max(abs(x - 1.0 / soll) for x in d) * 1000, 1) if d else None,
                "verspaetet": sum(1 for x in d if x > 1.5 / soll), "lauf_takte": len(self.lauf_takte), "lauf_spaet": sum(1 for x in list(self.lauf_takte) if x > 1.5 / soll), "bus_fehler": getattr(self.hw, "bus_fehler", 0),
                # mittlere ms je Abschnitt im letzten Lauf: Wo „spaet“ deutlich über „sonst“ liegt, geht die Zeit verloren
                "takt_teile_ms": {w: {n: round(1000 * v / g["n"], 1) for n, v in g.items() if n != "n"} for w, g in self.teile.items() if g},
                "temp": getattr(self.hw, "temps", {}), "fehler": dict(getattr(self.hw, "fehler", {})), "modus": self.st.modus,
                "sperre": self.st.sperre, "eigene": sorted(EIGEN["werte"]),
                # Teststufen im Dashboard: Kann das aufgespielte Paket gehen oder nur stehen und balancieren?
                "nur_stehen": bool(self.st.k.get("policy_nur_stehen")), "modell": os.path.basename(str(self.st.k.get("modell") or ""))}

    def zustand(self, modus, lage, ak, jetzt):
        r = lambda x: None if x is None else round(x, 3)
        z = self._zustand(modus, lage, ak, jetzt, r)
        b = getattr(self.hw, "beine_melden", None)
        if b is not None and self.seq % BEIN_MELDEN_JEDE == 0:       # 1.3.18: Beine spüren (nur lesen)
            try: extra = b(jetzt, modus)
            except ENDE: raise
            except BaseException: extra = None
            if extra: z.update(extra, beine_seq=self.seq)
        return z

    def _zustand(self, modus, lage, ak, jetzt, r):
        return {"t": "state", "seq": self.seq, "mode": modus,
                "imu": None if lage is None else {"roll": r(lage[0]), "pitch": r(lage[1]), "yaw": r(lage[2])},
                "feet": self.hw.fuesse_lesen(), "bat": None if not ak else {"v": round(ak[0], 2), "a": round(ak[1], 2)},
                "akku_pct": None if self.pct is None else int(round(self.pct)), "stop": bool(self.st.stop_aktiv), "fall": bool(self.st.sturz),
                "sperre": self.st.sperre, "bus": getattr(self.hw, "hwi", True) is not None, "servo_temp_max": self.hw.servo_temp_max(jetzt)}

    def laufen(self):
        dt = 1.0 / self.k["takt_hz"]
        print(f"Rückenmark {FW}: Takt {self.k['takt_hz']} Hz, Laufen {'freigegeben' if self.k['laufen_frei'] else 'aus (laufen_frei)'}", flush=True)
        vorher, bereit, lief = None, False, False
        soll = time.monotonic()
        try:
            while True:
                t = time.monotonic()
                if vorher is not None:
                    self.takte.append(t - vorher)
                    if lief: self._takt_merken(t - vorher)
                vorher = t
                # Im ersten Takt laden Sensoren und Policy. Erst danach ist der Dienst bereit und systemd überwacht ihn.
                try: self.takt(t); sd_melden("WATCHDOG=1" if bereit else "READY=1"); bereit = True
                except ENDE: raise
                except Exception as e:                     # nie stehen bleiben: Fehler melden, weiter
                    print("  Takt:", repr(e)[:200], flush=True)
                    self.l.senden({"t": "event", "name": "error", "teil": "Rückenmark", "text": repr(e)[:160]})
                    time.sleep(0.2)
                except BaseException as e: self._melden("Rückenmark", e)
                if self.st.modus == "walk" and not lief: self.lauf_takte.clear(); self.teile = {"spaet": {}, "sonst": {}}
                lief = self.st.modus == "walk"
                soll = max(soll + dt, time.monotonic())      # fester Takt ohne Aufholen: ein zu langer Takt verschiebt alle weiteren
                time.sleep(max(0.0, soll - time.monotonic()))
        finally:
            getattr(self.hw, "beenden", lambda: None)()


class Attrappe:
    """Hardware zum Ausprobieren und Prüfen: alles da, nichts bewegt sich."""

    def __init__(self):
        self.fehler, self.modi, self.lage_w, self.stop, self.akku_w, self.moeglich, self.feet = {}, [], (0.0, 0.0, 0.0), False, (11.8, 0.4), True, [1, 1]

    def verbinden(self, jetzt): pass
    def laufen_moeglich(self): return self.moeglich
    def lage(self, jetzt): return self.lage_w
    def fuesse_lesen(self): return self.feet
    def stop_leitung(self): return self.stop
    def akku(self, jetzt): return self.akku_w
    def servo_temp_max(self, jetzt): return None
    def anwenden(self, modus, geschw, kopf, jetzt): self.modi.append((modus, geschw, kopf))


def main():
    k = lade_konfig()
    if "--attrappe" in sys.argv:
        class Echo:                                    # Leitung zum Bildschirm, ohne Eingang
            in_waiting = 0
            def write(self, z): sys.stdout.write(z.decode()); sys.stdout.flush()
            def read(self, n): return b""
        Rueckenmark(k, Attrappe(), Leitung(geraet=Echo())).laufen()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))      # systemctl stop und Herunterfahren: über laufen() stromlos schalten
    Rueckenmark(k, PiHardware(k), Leitung(k["uart"]["port"], k["uart"]["baud"])).laufen()


if __name__ == "__main__":
    main()
