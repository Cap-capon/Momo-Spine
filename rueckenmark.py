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

Sicherheit: Laufen und Reflexe hängen nie an der KI. Der Not-Aus (XT60-Brücke) schaltet den ganzen Roboter ab.
Laufen ist ab Werk aus (`laufen_frei` in rueckenmark.json): Die Policy des Originals ist für dessen Gewicht trainiert, Momo
ist schwerer. Freigeben erst nach Versuchen auf dem Prüfstand.

Aufruf: python3 rueckenmark.py            (auf dem Pi, normalerweise als Dienst momo-rueckenmark)
        python3 rueckenmark.py --attrappe (ohne Hardware: Steuerung und Leitung mit nachgestellten Teilen)
"""
import json
import math
import os
import sys
import threading
import time

HIER = os.path.dirname(os.path.abspath(__file__))
if HIER not in sys.path: sys.path.insert(0, HIER)
import gelenke as G                                  # noqa: E402  (nur Standardbibliothek)
FW = "1.2.0"
MODI = ("stand", "walk", "sit", "crouch", "pause", "torque_off")
GESTEN = ("nod", "shake", "tilt_left", "tilt_right", "look_up", "look_down", "recoil")
KOPF_GRENZEN = {"neck_pitch": (-20, 35), "head_pitch": (-40, 45), "head_yaw": (-35, 35), "head_roll": (-30, 30)}
KOPF_SUMME = (-30, 20)                     # Hals + Kopf nicken zusammen
KOPF_SUMME_ROLL = (-20, 15)                # unter −20° Summe höchstens ±15° rollen
# Ladezustand einer Li-Ion-Zelle (NMC) in Ruhe: (Spannung, Prozent). MESSEN: an den Molicel M65A nachmessen.
ZELLE_OCV = [(3.20, 0), (3.40, 5), (3.50, 10), (3.60, 20), (3.70, 35), (3.80, 50), (3.90, 65), (4.00, 80), (4.10, 90), (4.20, 100)]


def lade_konfig(pfad=None):
    with open(pfad or os.path.join(HIER, "rueckenmark.json"), encoding="utf-8") as f:
        k = json.load(f)
    return {n: v for n, v in k.items() if not n.startswith("_")}


def pfad(p):
    """~ und relative Pfade (zum Ordner dieses Programms) auflösen."""
    p = os.path.expanduser(p)
    return p if os.path.isabs(p) else os.path.join(HIER, p)


# ---------------------------------------------------------------------------------------------------- Kopf

def _zahl_oder(v, vorgabe):
    """Zahl aus einer Nachricht: fehlt sie, die Vorgabe; ist sie keine endliche Zahl, None."""
    if v is None: return vorgabe
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v): return None
    return float(v)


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
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v): return None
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
        self.geschw = (0.0, 0.0, 0.0)
        self.kopf = (0.0, 0.0, 0.0)                    # nick, gier, roll in Grad
        self.geste = None                              # (name, beginn, anzahl, tempo)
        self.sperre = None                             # None | "stop" | "herzschlag" | "sturz"
        self.stop_aktiv = self.sturz = self.kippt = False
        self.kipp_seit = None
        self.herz_gemeldet = False
        self.gemeldet = set()                          # einmalige Hinweise je Anlass
        self.modus = "torque_off"

    def _ereignis(self, schluessel, **felder):
        if schluessel in self.gemeldet: return []
        self.gemeldet.add(schluessel)
        return [dict({"t": "event"}, **felder)]

    def befehl(self, m, jetzt):
        """Eine Nachricht vom Jetson (bereits als dict). → [Ereignisse]."""
        if m.get("t") == "gesture":
            if m.get("name") in GESTEN: self.geste = (m["name"], jetzt, m.get("count", 1), m.get("speed", 1.0))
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
        g = self.k["geschw_grenzen"]
        c = lambda v, b: max(b[0], min(b[1], v))
        self.geschw = (c(werte["vx"], g["vx"]), c(werte["vy"], g["vy"]), c(werte["wz"], g["wz"]))
        self.kopf = tuple(math.degrees(werte[n]) for n in ("pitch", "yaw", "roll"))
        if self.wunsch != "walk":                      # bewusste Freigabe nach einem Reflex
            if self.sperre == "herzschlag": self.sperre = None
            elif self.sperre == "stop" and not self.stop_aktiv: self.sperre = None
            elif self.sperre == "sturz" and not self.sturz: self.sperre = None
            self.gemeldet.discard("walk_unavailable")
        if self.wunsch not in ("sit", "crouch"): self.gemeldet.discard("mode_unavailable")
        return []

    def schritt(self, jetzt, stop_leitung, lage, akku_pct, laufen_moeglich, eingerichtet=None):
        """Ein Regeltakt. lage: (roll, pitch, yaw) in rad oder None. eingerichtet: None (nicht geprüft) oder (ok, grund) aus der
        Gelenk-Datei. → (modus, [Ereignisse])."""
        k, ev = self.k, []
        # Herzschlag
        weg = self.cmd_t is not None and jetzt - self.cmd_t > k["herzschlag_s"]
        if weg and not self.herz_gemeldet:
            self.herz_gemeldet = True; ev.append({"t": "event", "name": "heartbeat_lost"})
            if self.wunsch == "walk": self.sperre = "herzschlag"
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
        if weg and w == "walk": w = "stand"
        if w in ("sit", "crouch"):
            ev += self._ereignis("mode_unavailable", name="mode_unavailable", mode=w, grund="noch keine Bewegung dafür"); w = "stand"
        if w == "pause": w = "stand"
        if w == "walk":
            grund = ("Laufen nicht freigegeben (laufen_frei)" if not k["laufen_frei"] else "Policy, Lagesensor oder Servo-Bus fehlen" if not laufen_moeglich
                     else "Akku zu leer" if akku_pct is not None and akku_pct <= k["akku"]["laufen_ab_prozent"]
                     else "STOP-Leitung aktiv" if self.stop_aktiv else f"gesperrt ({self.sperre}), erst ein anderer Befehl als walk" if self.sperre else None)
            if grund:
                ev += self._ereignis("walk_unavailable", name="walk_unavailable", grund=grund); w = "stand"
        # Aus dem stromlosen Zustand schaltet er nur ein, wenn er gerade steht – ohne die Wartezeit, sonst stünden die Servos
        # 0,2 s unter Strom, während er noch liegt.
        liegt = self.kippt or (self.modus == "torque_off" and zu_schraeg)
        if liegt and w != "torque_off" and not self.sturz:
            ev += self._ereignis("not_upright", name="not_upright", grund="liegt oder wird getragen: Servos bleiben aus")
        if not liegt: self.gemeldet.discard("not_upright")
        if liegt or self.sperre == "sturz": w = "torque_off"
        # Ohne eingerichtete Gelenke (Versatz, Richtung, Grenzen) nie Drehmoment: er würde mit falscher Nullstellung losfahren.
        if eingerichtet is not None and not eingerichtet[0]:
            if w != "torque_off": ev += self._ereignis("not_calibrated", name="not_calibrated", grund=eingerichtet[1] or "Gelenke nicht eingerichtet")
            w = "torque_off"
        elif eingerichtet is not None: self.gemeldet.discard("not_calibrated")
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
        self.g, self.puffer, self.sperre, self.verworfen = geraet, b"", threading.Lock(), 0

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
        with self.sperre:
            try: self.g.write(z)
            except Exception: pass


# ---------------------------------------------------------------------------------------------------- Hardware

def begrenze_schritt(alt, ziel, max_rad):
    """Jedes Gelenk höchstens max_rad pro Takt bewegen (sanfter Übergang Lauf ↔ Stand). Gelenke ohne gültiges neues Ziel
    behalten ihr altes (nie fallen lassen, nie springen)."""
    aus = dict(alt)
    for n, v in ziel.items():
        if not isinstance(v, (int, float)) or not math.isfinite(v): continue
        aus[n] = v if alt.get(n) is None else alt[n] + max(-max_rad, min(max_rad, v - alt[n]))
    return aus


class Laeufer:
    """Ein Regelschritt der Laufpolicy wie in der Runtime v2 (scripts/v2_rl_walk_mujoco.py, RLWalk.run). Die Beobachtung
    baut RLWalk.get_obs der Runtime selbst; dafür bekommt ein RLWalk-Objekt (ohne dessen __init__, der sofort die Servos
    einschaltet) die Teile, die get_obs liest."""

    def __init__(self, rlwalk_klasse, hwi, imu, fuesse, policy, prm, action_scale, phase_versatz, filter_=None, begrenzen=None):
        rl = rlwalk_klasse.__new__(rlwalk_klasse)
        self.begrenzen = begrenzen                     # Ziel → Ziel in den Gelenkgrenzen (gelenke.py), None = ohne
        rl.hwi, rl.imu, rl.feet_contacts, rl.num_dofs = hwi, imu, fuesse, 14
        rl.init_pos = list(hwi.init_pos.values())
        self.rl, self.policy, self.prm, self.scale, self.versatz, self.filter = rl, policy, prm, action_scale, phase_versatz, filter_
        self.zuruecksetzen()

    def zuruecksetzen(self):
        import numpy as np
        rl = self.rl
        rl.last_action = np.zeros(14); rl.last_last_action = np.zeros(14); rl.last_last_last_action = np.zeros(14)
        rl.motor_targets = np.array(rl.init_pos, dtype=float)
        rl.last_commands = [0.0] * 7
        rl.imitation_i, rl.imitation_phase = 0, np.array([0, 0])
        self.start_t = time.monotonic()

    def schritt(self, befehle):
        """befehle: [vx, vy, wz, hals, kopf_nick, kopf_gier, kopf_roll] (m/s, rad/s, rad). → Zieldict (rad) oder None."""
        import numpy as np
        from mini_bdx_runtime.rl_utils import make_action_dict
        rl = self.rl
        rl.last_commands = list(befehle)
        obs = rl.get_obs()
        if obs is None: return None
        n = self.prm.nb_steps_in_period
        rl.imitation_i = (rl.imitation_i + 1.0 + self.versatz) % n
        rl.imitation_phase = np.array([np.cos(rl.imitation_i / n * 2 * np.pi), np.sin(rl.imitation_i / n * 2 * np.pi)])
        a = self.policy.infer(obs)
        rl.last_last_last_action, rl.last_last_action, rl.last_action = rl.last_last_action.copy(), rl.last_action.copy(), a.copy()
        ziel = np.array(rl.init_pos) + a * self.scale
        if self.filter is not None:
            self.filter.push(ziel); gefiltert = self.filter.get_filtered_action()
            if time.monotonic() - self.start_t > 1: ziel = gefiltert
        ziel[5:9] = np.array(rl.last_commands[3:]) + ziel[5:9]
        if not np.all(np.isfinite(ziel)):              # Policy liefert NaN/unendlich: nichts senden, Servos halten das letzte Ziel
            return None
        rl.motor_targets = ziel
        d = make_action_dict(ziel, list(rl.hwi.joints.keys()))
        if self.begrenzen is not None: d = self.begrenzen(d)
        if len(d) != len(rl.hwi.joints): return None    # ein Gelenk ohne gültiges Ziel: ganzen Schritt auslassen
        rl.hwi.set_position_all(d)
        return d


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


HALS_GRUND = "Hals und Kopf hängen am Jetson (eigener Bus-Adapter), dort einrichten"


class PiHardware:
    """Die echten Teile. Fehlt eines (Bus-Adapter ohne Strom, Sensor nicht gesteckt), läuft das Programm trotzdem weiter,
    meldet es und versucht es alle 5 s erneut. Alles von der Runtime wird erst hier importiert."""

    def __init__(self, k):
        self.k, self.fehler, self.versucht = k, {}, {}
        self.hwi = self.imu = self.fuesse = self.stop_pin = self.ina = self.laeufer = None
        self.dreh = False; self.ein_phase = None; self.ziel = {}; self.war = None
        self.temp, self.temp_t, self.temp_lesbar = None, 0.0, True
        self.akku_wert, self.akku_t, self.lage_wert, self.lage_t = None, 0.0, None, 0.0
        self.gelenke, self.gel_fehler, self.gel_mtime = None, ["Gelenk-Datei noch nicht gelesen"], None
        self.grenzen = G.grenzen_rad(None, G.RUECKENMARK)          # bis zur Datei: Bauplan
        self.init_orig, self.einschalt, self.werk, self.werk_neu = None, False, None, {}
        self.hals_jetson = bool(k.get("hals_am_jetson", False))     # 1.2.0: Hals und Kopf am Jetson
        self.pflicht = G.BEINE if self.hals_jetson else G.RUECKENMARK
        self.kopf_jetson = KopfVomJetson(k.get("kopf_frisch_s", 0.5))
        sk = pfad(k["runtime_skripte"])
        if sk not in sys.path: sys.path.insert(0, sk)

    def _versuch(self, name, jetzt, f):
        if jetzt - self.versucht.get(name, -1e9) < 5.0: return None
        self.versucht[name] = jetzt
        try:
            o = f(); self.fehler.pop(name, None); return o
        except Exception as e:
            neu = name not in self.fehler
            self.fehler[name] = f"{type(e).__name__}: {e}"[:160]
            if neu: print(f"  {name}: {self.fehler[name]}", flush=True)
            return None

    def verbinden(self, jetzt):
        k = self.k
        if self.hwi is None:
            def bus():
                from mini_bdx_runtime.duck_config import DuckConfig
                from mini_bdx_runtime.rustypot_position_hwi import HWI
                h = HWI(DuckConfig(config_json_path=pfad(k["duck_config"]), ignore_default=True), k["bus_port"])
                if k.get("stand_pose"): h.init_pos.update(k["stand_pose"])
                return h
            self.hwi = self._versuch("Servo-Bus", jetzt, bus)
            if self.hwi is not None: self.hwi_vorbereiten(self.hwi); self.init_orig = dict(self.hwi.init_pos); self._gelenke_anwenden()
        self.gelenke_laden()
        if self.fuesse is None:
            def fuesse():
                from mini_bdx_runtime.feet_contacts import FeetContacts
                return FeetContacts()
            self.fuesse = self._versuch("Fußschalter", jetzt, fuesse)
        if self.stop_pin is None:
            def stop():
                import board, digitalio
                p = digitalio.DigitalInOut(getattr(board, k["stop_pin"])); p.direction = digitalio.Direction.INPUT; p.pull = digitalio.Pull.UP
                return p
            self.stop_pin = self._versuch("STOP-Leitung", jetzt, stop)
        if self.imu is None:
            def imu():
                from mini_bdx_runtime.raw_imu import Imu
                i = Imu(sampling_freq=int(k["takt_hz"]), upside_down=False)
                if k.get("bno055_achsen"): i.imu.axis_remap = tuple(k["bno055_achsen"])
                return i
            self.imu = self._versuch("Lagesensor BNO055", jetzt, imu)
        if self.ina is None:
            self.ina = self._versuch("Strommesser INA226", jetzt, lambda: Ina226(**k["ina226"]))
        if self.laeufer is None and k["laufen_frei"] and self.hwi and self.imu and self.fuesse:
            def lauf():
                from mini_bdx_runtime.onnx_infer import OnnxInfer
                from mini_bdx_runtime.poly_reference_motion import PolyReferenceMotion
                from mini_bdx_runtime.rl_utils import LowPassActionFilter
                from v2_rl_walk_mujoco import RLWalk
                filt = LowPassActionFilter(k["takt_hz"], k["filter_hz"]) if k.get("filter_hz") else None
                return Laeufer(RLWalk, self.hwi, self.imu, self.fuesse, OnnxInfer(pfad(k["modell"]), awd=True), PolyReferenceMotion(pfad(k["polynom"])),
                               k["action_scale"], self.hwi.duck_config.phase_frequency_factor_offset, filt, begrenzen=self._begrenzen)
            self.laeufer = self._versuch("Laufpolicy", jetzt, lauf)

    def laufen_moeglich(self):
        return self.laeufer is not None

    def hwi_vorbereiten(self, h):
        """Hals am Jetson: den Bus der HWI auf die Bein-Servos beschränken (einmal je HWI)."""
        if self.hals_jetson and not isinstance(h.io, BeinIO):
            h.io = BeinIO(h.io, {h.joints[n]: n for n in G.HALS if n in h.joints}, self.kopf_jetson)
        return h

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
        if self.hals_jetson:                           # Hals und Kopf sind gemeldete Gelenkwinkel, kein Servo-Versatz
            h.joints_offsets.update({n: 0.0 for n in G.HALS})
        pose = dict(self.init_orig)
        if ok: pose.update(G.stehpose_rad(self.gelenke))
        h.init_pos = self._begrenzen(pose)
        self.laeufer = None                            # baut sich mit der neuen Grundstellung neu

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

    def werkstatt(self, m, jetzt, modus):
        """Ein Werkstatt-Befehl. Bewegt nur bei stromlosen Servos und immer nur ein Gelenk. → [Antworten]."""
        op, h = m.get("op"), self.hwi
        a = lambda ok, **f: [dict({"t": "werkstatt", "op": op, "ok": ok}, **f)]
        if op == "stand":
            return a(True, stand=(self.gelenke or {}).get("stand"), fehler=self.gel_fehler, fw=FW)
        if h is None: return a(False, grund="Servo-Bus fehlt")
        namen, ids = list(h.joints.keys()), list(h.joints.values())
        if self.hals_jetson:                           # nur die Bein-Servos hängen hier
            namen = [n for n in namen if n not in G.HALS]; ids = [h.joints[n] for n in namen]
        if op == "lesen":
            pos = h.io.read_present_position(ids)
            aus = {n: round(math.degrees(p), 2) for n, p in zip(namen, pos)}
            temp = None
            try: temp = {n: int(t) for n, t in zip(namen, h.io.read_present_temperature(ids))}
            except Exception: pass
            return a(True, servo_grad=aus, temp=temp, strom=bool(self.dreh or self.werk), hals_am_jetson=self.hals_jetson)
        if op == "stromlos":
            self.werk = None; h.turn_off(); self.dreh, self.ein_phase = False, None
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
            sid = h.joints[n]; start = h.io.read_present_position([sid])[0]
            if not isinstance(start, (int, float)) or not math.isfinite(start): return a(False, grund="Winkel nicht lesbar")
            # Nie über den mechanischen Bereich aus dem Modell: wo steht das Gelenk, wohin ginge es?
            # Ohne Nullstellung ist der Versatz unbekannt (bis ±15°): dann diesen Abstand zusätzlich frei lassen.
            d = self._werk_daten(n); e = d["gelenke"][n]
            rand = 0.0 if (e.get("geprueft") or {}).get("null") and e.get("richtung") in (1, -1) else G.VERSATZ_MAX_GRAD
            lo, hi = G.MODELL_GRAD[n]; lo, hi = lo + rand, hi - rand
            g0 = G.gelenk_aus_servo(n, math.degrees(start), d)
            r = e.get("richtung") if e.get("richtung") in (1, -1) else 1
            passt = lambda s_grad: lo <= g0 + r * s_grad <= hi and lo <= g0 <= hi
            if not passt(grad):
                if not passt(-grad): return a(False, grund="Gelenk steht zu nah am Ende seines Bereichs, bitte von Hand zur Mitte drehen")
                grad = -grad
            en = getattr(h.io, "enable_torque", None)
            h.io.set_kps([sid], [self.k.get("werkstatt_kp", 6)])
            h.io.write_goal_position([sid], [start])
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
            sid = h.joints[n]; start = h.io.read_present_position([sid])[0]
            if not isinstance(start, (int, float)) or not math.isfinite(start): return a(False, grund="Winkel nicht lesbar")
            g0 = G.gelenk_aus_servo(n, math.degrees(start), d)
            if not lo - 1.0 <= g0 <= hi + 1.0: return a(False, grund="Gelenk steht außerhalb seiner Grenze, bitte von Hand hineindrehen")
            weg_grad = d["gelenke"][n]["richtung"] * (ziel - g0)     # in Servo-Richtung
            if abs(weg_grad) < 0.5: return a(True, gelenk=n, ziel_grad=round(ziel, 1), dauer_s=0.0, fertig=True)
            en = getattr(h.io, "enable_torque", None)
            h.io.set_kps([sid], [self.k.get("werkstatt_kp", 6)])
            h.io.write_goal_position([sid], [start])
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

    def werkstatt_takt(self, jetzt):
        """Läuft ein Wackeln, das Ziel nachführen (Dreieck hin und zurück) und prüfen, ob das Gelenk folgt. → [Antworten]."""
        w, h = self.werk, self.hwi
        if not w or h is None: return []
        t = (jetzt - w["t0"]) / w["dauer"]
        soll = w["start"] + w["weg"] * (2 * t if t < 0.5 else max(0.0, 2 - 2 * t))
        try:
            h.io.write_goal_position([w["id"]], [soll])
            ist = h.io.read_present_position([w["id"]])[0]
        except Exception as e:
            self.werk = None; h.turn_off()
            return [{"t": "werkstatt", "op": w.get("op", "wackeln"), "ok": False, "gelenk": w["n"], "grund": f"Bus: {e}"[:120]}]
        ab = abs(ist - soll); w["ab_max"] = max(w["ab_max"], ab)
        w["ab_seit"] = (w["ab_seit"] or jetzt) if ab > math.radians(4) else None
        blockiert = w["ab_seit"] is not None and jetzt - w["ab_seit"] > 0.3
        if blockiert or t >= 1.0:
            self.werk = None
            h.io.disable_torque([w["id"]])
            return [{"t": "werkstatt", "op": w.get("op", "wackeln"), "ok": not blockiert, "fertig": True, "gelenk": w["n"],
                     "ab_max_grad": round(math.degrees(w["ab_max"]), 1), "grund": "Gelenk folgt nicht (Anschlag oder klemmt)" if blockiert else None}]
        return []

    def lage(self, jetzt):
        if self.imu is None: return None
        if jetzt - self.lage_t >= 0.05:
            self.lage_t = jetzt
            try:
                e = self.imu.imu.euler                 # (heading, roll, pitch) in Grad, adafruit_bno055
                if e and None not in e: self.lage_wert = (math.radians(e[1]), math.radians(e[2]), math.radians(e[0]))
            except Exception: pass
        return self.lage_wert

    def fuesse_lesen(self):
        try: return [int(bool(x)) for x in self.fuesse.get()] if self.fuesse else None
        except Exception: return None

    def stop_leitung(self):
        try: return self.stop_pin is not None and not self.stop_pin.value
        except Exception: return False

    def akku(self, jetzt):
        if self.ina is None: return None
        if jetzt - self.akku_t >= 0.2:
            self.akku_t = jetzt
            try: self.akku_wert = self.ina.lesen()
            except Exception: self.akku_wert = None
        return self.akku_wert

    def servo_temp_max(self, jetzt):
        lies = getattr(getattr(self.hwi, "io", None), "read_present_temperature", None)
        if lies is None or not self.temp_lesbar or jetzt - self.temp_t < 2.0: return self.temp
        self.temp_t = jetzt
        try: self.temp = int(max(t for t in lies([i for i in self.hwi.joints.values() if i not in self._kopf_ids(self.hwi)]) if t is not None))
        except Exception: self.temp_lesbar = False
        return self.temp

    def anwenden(self, modus, geschw, kopf, jetzt):
        """kopf: (hals, nick, gier, roll) in Grad. Vorzeichen je Gelenk aus rueckenmark.json (MESSEN)."""
        h, k = self.hwi, self.k
        if h is None: return
        try:
            if modus == "torque_off" or not self.eingerichtet()[0]:     # zweite Schranke zur Steuerung
                if self.dreh: h.turn_off(); self.dreh, self.ein_phase = False, None
                return
            if self.werk: return                   # Werkstatt wackelt gerade ein Gelenk
            if not self.dreh:                      # Einschalten: erst die Ist-Lage halten (wenig Kraft), dann langsam in die Stehpose
                ist = h.get_present_positions()
                if ist is None or len(ist) != len(h.joints): raise RuntimeError("Ist-Lage nicht lesbar, Servos bleiben aus")
                kps = [k["kp"]] * 14; kps[5:9] = [k["kp_kopf"]] * 4
                h.kps = kps; h.set_kds([k["kd"]] * 14)
                self.ziel = {n: float(v) for n, v in zip(h.joints.keys(), ist)}
                h.set_position_all(self.ziel)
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
                if self.war != "walk": self.laeufer.zuruecksetzen()
                d = self.laeufer.schritt([geschw[0], geschw[1], geschw[2]] + kopf_rad)
                if d: self.ziel = d
            else:
                ziel = dict(h.init_pos)
                for n, w in zip(("neck_pitch", "head_pitch", "head_yaw", "head_roll"), kopf_rad): ziel[n] = h.init_pos[n] + w
                ziel = self._begrenzen(ziel)
                tempo = k.get("einschalt_max_rad_s", 0.5) if self.einschalt else k["stand_max_rad_s"]
                self.ziel = begrenze_schritt(self.ziel, ziel, tempo / k["takt_hz"])
                if self.einschalt and all(abs(self.ziel[n] - v) < 1e-3 for n, v in ziel.items() if not (self.hals_jetson and n in G.HALS)):
                    self.einschalt = False
                h.set_position_all(self.ziel)
            self.war = modus
        except Exception as e:
            self.fehler["Servo-Bus"] = f"{type(e).__name__}: {e}"[:160]
            print("  Servo-Bus:", self.fehler["Servo-Bus"], flush=True)
            self.hwi = self.laeufer = self.werk = None; self.dreh = False; self.war = None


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


# ---------------------------------------------------------------------------------------------------- Ablauf

class Rueckenmark:
    def __init__(self, k, hw, leitung):
        self.k, self.hw, self.l = k, hw, leitung
        self.st, self.akku = Steuerung(k), Akku(**k["akku"])
        self.seq, self.zustand_t, self.ready_t, self.verbunden_t = 0, -1e9, -1e9, -1e9
        self.fehler_gemeldet = {}
        self.pct = None

    def takt(self, jetzt):
        k = self.k
        if jetzt - self.verbunden_t >= 1.0:
            self.verbunden_t = jetzt; self.hw.verbinden(jetzt)
            for n, f in list(getattr(self.hw, "fehler", {}).items()):
                if self.fehler_gemeldet.get(n) != f: self.fehler_gemeldet[n] = f; self.l.senden({"t": "event", "name": "error", "teil": n, "text": f})
        if self.st.cmd_t is None and jetzt - self.ready_t >= 5.0:      # bis der Jetson spricht: alle 5 s „bin da“
            self.ready_t = jetzt; self.l.senden({"t": "ready", "fw": FW})
        for m in self.l.lesen():
            if m.get("t") == "kopf":                  # 1.2.0: Stellung von Hals und Kopf vom Jetson (kein Herzschlag)
                for e in getattr(self.hw, "kopf_melden", lambda m_, j: [])(m, jetzt): self.l.senden(e)
                continue
            if m.get("t") == "werkstatt":
                w = getattr(self.hw, "werkstatt", None)
                for e in (w(m, jetzt, self.st.modus) if w else [{"t": "werkstatt", "op": m.get("op"), "ok": False, "grund": "keine Werkstatt"}]): self.l.senden(e)
                continue
            for e in self.st.befehl(m, jetzt): self.l.senden(e)
        for e in getattr(self.hw, "werkstatt_takt", lambda j: [])(jetzt): self.l.senden(e)
        ak = self.hw.akku(jetzt)
        ev = []
        if ak: self.pct, ev = self.akku.messen(ak[0], ak[1], jetzt)
        lage = self.hw.lage(jetzt)
        ein = getattr(self.hw, "eingerichtet", None)
        modus, ev2 = self.st.schritt(jetzt, self.hw.stop_leitung(), lage, self.pct, self.hw.laufen_moeglich(), ein() if ein else None)
        for e in ev + ev2: self.l.senden(e)
        self.hw.anwenden(modus, self.st.geschw, self.st.kopf_ziel(jetzt), jetzt)
        per = 1.0 / k["zustand_hz"]
        if jetzt >= self.zustand_t + per - 1e-6:          # im Mittel genau zustand_hz, auch wenn der Takt nicht aufgeht
            self.zustand_t = max(self.zustand_t + per, jetzt - per); self.seq += 1
            self.l.senden(self.zustand(modus, lage, ak, jetzt))

    def zustand(self, modus, lage, ak, jetzt):
        r = lambda x: None if x is None else round(x, 3)
        return {"t": "state", "seq": self.seq, "mode": modus,
                "imu": None if lage is None else {"roll": r(lage[0]), "pitch": r(lage[1]), "yaw": r(lage[2])},
                "feet": self.hw.fuesse_lesen(), "bat": None if not ak else {"v": round(ak[0], 2), "a": round(ak[1], 2)},
                "akku_pct": None if self.pct is None else int(round(self.pct)), "stop": bool(self.st.stop_aktiv), "fall": bool(self.st.sturz),
                "sperre": self.st.sperre, "servo_temp_max": self.hw.servo_temp_max(jetzt)}

    def laufen(self):
        dt = 1.0 / self.k["takt_hz"]
        print(f"Rückenmark {FW}: Takt {self.k['takt_hz']} Hz, Laufen {'freigegeben' if self.k['laufen_frei'] else 'aus (laufen_frei)'}", flush=True)
        while True:
            t = time.monotonic()
            try: self.takt(t)
            except Exception as e:                     # nie stehen bleiben: Fehler melden, weiter
                print("  Takt:", repr(e)[:200], flush=True)
                self.l.senden({"t": "event", "name": "error", "teil": "Rückenmark", "text": repr(e)[:160]})
                time.sleep(0.2)
            time.sleep(max(0.0, dt - (time.monotonic() - t)))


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
    Rueckenmark(k, PiHardware(k), Leitung(k["uart"]["port"], k["uart"]["baud"])).laufen()


if __name__ == "__main__":
    main()
