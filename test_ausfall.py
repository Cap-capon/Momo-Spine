#!/usr/bin/env python3
"""Prüft, was bei Ausfällen passiert (1.3.2 bis 1.3.4), ohne Hardware: echtes PiHardware, Laeufer und Rueckenmark gegen nachgestellten Bus,
Lagesensor und Policy. Läuft ohne pytest: python3 09_code/rueckenmark/test_ausfall.py
Jeder Fall steht für sich; gegen einen älteren Stand laufen lassen: diese Datei, test_gelenke.py und den alten Stand in einen Ordner legen.
"""
import collections
import math
import os
import random
import signal
import socket
import subprocess
import sys
import tempfile
import textwrap
import time
import types

HIER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HIER)
import numpy as np           # noqa: E402
import gelenke as G          # noqa: E402
import rueckenmark as R      # noqa: E402
import test_gelenke as T     # noqa: E402

FEHLER = []
DT = 0.02


def check(name, ok, info=""):
    print(("  ok    " if ok else "  FEHLT ") + name + ("" if ok else f"\n        {info}"))
    if not ok: FEHLER.append(name)


class Servos:
    """Die Servos selbst. Sie behalten Ziel, Steifigkeit und Strom, auch wenn das Programm den Bus neu öffnet."""
    def __init__(s):
        s.pos = {i: T.INIT[n] + 0.1 for n, i in T.IDS.items()}
        s.ziel, s.kp, s.an, s.kaputt, s.lesen_kaputt, s.schreiben_kaputt, s.geschrieben = {}, {}, set(), False, False, False, 0
        s.aus, s.verloren, s.panik, s.offen = 0, 0, 0, 0

    def bus(s):
        if s.kaputt: raise OSError("Bus weg")


class PanicException(BaseException):
    """Wie pyo3 sie aus rustypot wirft: keine Exception."""


class Io:
    def __init__(s, sv): s.sv = sv
    def set_kps(s, ids, k): s.sv.bus(); s.sv.kp.update(zip(ids, k))
    def set_kds(s, ids, k): s.sv.bus()
    def write_goal_position(s, ids, p):                # STS3215: eine Zielposition schaltet das Drehmoment ein
        s.sv.bus()
        if s.sv.panik: s.sv.panik -= 1; raise PanicException("assertion failed")
        if s.sv.schreiben_kaputt: raise OSError("Schreiben")
        s.sv.ziel.update(zip(ids, p)); s.sv.an |= set(ids); s.sv.geschrieben += 1
    def read_present_position(s, ids):
        s.sv.bus()
        if s.sv.lesen_kaputt: raise OSError("keine Antwort")
        return [s.sv.pos[i] for i in ids]
    def read_present_velocity(s, ids): return [0.0] * len(ids)
    def read_present_temperature(s, ids): return [30] * len(ids)
    def enable_torque(s, ids): s.sv.bus(); s.sv.an |= set(ids)
    def disable_torque(s, ids):
        s.sv.bus(); s.sv.aus += 1
        if s.sv.verloren: s.sv.verloren -= 1           # Telegramm geht verloren, der Bus quittiert nicht: kein Fehler
        else: s.sv.an -= set(ids)


class Hwi(T.Hwi):
    def __init__(s, sv):
        super().__init__(); s.io = Io(sv)
    def get_present_positions(s, ignore=()):           # wie die Runtime: Lesefehler → None
        try: return np.array(s.io.read_present_position(list(s.joints.values())))
        except Exception: return None


def rauschen(werte, stufe=0.01):
    """Ein Messwert wie vom BNO055 im Stand: um höchstens ein Digit gestreut, gerundet. Oft gleich dem vorigen."""
    return tuple(round(w + random.choice((-stufe, 0.0, 0.0, stufe)), 4) for w in werte)


class Chip:
    euler = (0.0, 0.0, 0.0)
    kaputt = False
    roh = None                                         # fester Wert (Kreisel, Beschleunigung) statt Rauschen
    gyro = property(lambda s: s.roh[0] if s.roh else rauschen((0.0, 0.0, 0.0), 0.0011))
    acceleration = property(lambda s: s.roh[1] if s.roh else rauschen((0.0, 0.0, 9.8)))

    def __getattribute__(s, n):
        if n == "euler" and object.__getattribute__(s, "kaputt"): raise OSError("i2c")
        return object.__getattribute__(s, n)


class Imu:
    """Wie raw_imu.py: ohne neue Messung gibt get_data dasselbe Objekt noch einmal heraus."""
    def __init__(s): s.imu, s.steht, s.gyro, s.last_imu_data = Chip(), False, 0.0, {"gyro": [0, 0, 0], "accelero": [0, 0, 0]}
    def get_data(s):
        if not s.steht: s.last_imu_data = {"gyro": np.array(s.imu.gyro) + [s.gyro, 0.0, 0.0], "accelero": np.array(s.imu.acceleration)}
        return s.last_imu_data


class RLWalk:
    def get_obs(s):
        imu, pos = s.imu.get_data(), s.hwi.get_present_positions()
        if pos is None: return None
        return np.concatenate([imu["gyro"], imu["accelero"], s.last_commands, pos - s.init_pos, s.last_action, s.last_last_action,
                               s.last_last_last_action, s.motor_targets, s.imitation_phase])


class Policy:
    def __init__(s): s.f, s.obs = None, []
    def infer(s, obs):
        s.obs.append(np.array(obs)); a = 0.2 * np.sin(len(s.obs) / 5 + np.arange(14)) + 0.0 * np.sum(obs)     # NaN am Eingang kommt am Ausgang heraus
        return s.f(a) if s.f else a


def runtime(sv, pol):
    """Die Teile der Runtime, die PiHardware.verbinden beim Neuverbinden importiert."""
    def modul(name, **t):
        m = types.ModuleType(name); m.__dict__.update(t); sys.modules[name] = m
    def neu(*_):
        sv.bus(); sv.offen += 1; return Hwi(sv)
    modul("mini_bdx_runtime"); modul("mini_bdx_runtime.duck_config", DuckConfig=lambda **_: None)
    modul("mini_bdx_runtime.rustypot_position_hwi", HWI=neu)
    modul("mini_bdx_runtime.onnx_infer", OnnxInfer=lambda *_, **__: pol)
    modul("mini_bdx_runtime.poly_reference_motion", PolyReferenceMotion=lambda *_: types.SimpleNamespace(nb_steps_in_period=27))
    class Filter:
        def __init__(s, *_): s.last_action = s.current_action = 0
        def push(s, a): s.current_action = a
        def get_filtered_action(s): s.last_action = 0.5 * s.last_action + 0.5 * s.current_action; return s.last_action
    modul("mini_bdx_runtime.rl_utils", make_action_dict=lambda a, n: dict(zip(n, a)), LowPassActionFilter=Filter)
    modul("v2_rl_walk_mujoco", RLWalk=RLWalk)


class Fall:
    """Momo steht auf und läuft. takte() schickt weiter Befehle, solange funk an ist."""
    def __init__(s, laufen=True, sv=None, **mehr):
        s.sv, s.pol = sv or Servos(), Policy(); runtime(s.sv, s.pol)
        k = {**R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), "laufen_frei": True, "kopf_aktion_null": True, "mitschrift": False, **mehr}      # Mitschrift prüft test_mitschrift.py
        datei = os.path.join(tempfile.mkdtemp(), "g.json"); G.speichern(datei, T.gueltig())
        s.hw = R.PiHardware(dict(k, gelenke=datei))
        s.hw.imu, s.hw.fuesse = Imu(), types.SimpleNamespace(get=lambda: [1, 1])
        s.hw.stop_pin, s.hw.ina = types.SimpleNamespace(value=True), types.SimpleNamespace(lesen=lambda: (12.0, 1.0))
        s.ev, s.ein, s.zeilen, s.t, s.funk, s.mode = [], [], [], 100.0, True, "stand"
        leitung = types.SimpleNamespace(lesen=s._lesen, senden=lambda m: s.ev.append(m) if m["t"] == "event" else None)
        s.rm = R.Rueckenmark(s.hw.k, s.hw, leitung)
        if laufen:
            s.takte(5.0); s.mode = "walk"; s.takte(1.0); s.ev.clear(); s.zeilen.clear()
            assert s.rm.st.modus == "walk" and s.pol.obs, "läuft nicht an"

    def _lesen(s):
        m, s.ein = s.ein + ([{"t": "cmd", "mode": s.mode, "vx": 0.14}] if s.funk else []), []
        return m

    def takte(s, sekunden):
        """Zeile je Takt: (Modus, geschrieben, größter Sprung rad, kleinstes Bein-kp, unter Strom)."""
        for _ in range(round(sekunden / DT)):
            s.t += DT; vorher, n = dict(s.sv.ziel), s.sv.geschrieben
            s.rm.takt(s.t)
            for i in s.sv.an:
                if i in s.sv.ziel: s.sv.pos[i] = s.sv.ziel[i]
            beine = [i for nme, i in T.IDS.items() if nme in G.BEINE]
            s.zeilen.append((s.rm.st.modus, s.sv.geschrieben - n, max([abs(v - vorher.get(i, v)) for i, v in s.sv.ziel.items()] or [0.0]),
                             min([s.sv.kp.get(i, 0) for i in beine]), bool(s.sv.an)))
        return s.rm.st.modus

    def namen(s): return [e.get("name") for e in s.ev]
    def abbruch(s): return [e["grund"] for e in s.ev if e.get("name") == "walk_abgebrochen"]
    def voll(s): return min(z[3] for z in s.zeilen) == 30
    def gehalten(s):
        """Läuft nicht mehr, steht voll steif unter Strom, gesperrt, einmal gemeldet, und „walk“ allein bringt ihn nicht wieder in Gang."""
        modi = [z[0] for z in s.zeilen]
        wechsel = sum(a != b for a, b in zip(modi, modi[1:]))
        return (s.rm.st.modus == "stand" and s.rm.st.sperre == "ausfall" and len(s.abbruch()) == 1 and s.voll()
                and all(z[4] for z in s.zeilen) and wechsel <= 1 and max(z[2] for z in s.zeilen) <= 5.24 / 50 + 1e-9)


def einmal(f, takte=1):
    n = [0]
    def g(a):
        n[0] += 1
        return f(a) if n[0] <= takte else a
    return g


def setze(v, i=3):
    def g(a): a = np.array(a); a[i] = v; return a
    return g


def wirf(a): raise RuntimeError("ORT")


FAELLE = []
def fall(f): FAELLE.append(f); return f


@fall
def l1_stromlos():
    print("L1 Stromlos ist immer stromlos")
    f = Fall(); f.hw.imu.imu.euler = (0.0, 0.0, 80.0); f.takte(0.18); f.sv.kaputt = True; f.takte(0.08); f.sv.kaputt = False; f.takte(0.1)
    check("Busfehler genau beim Abschalten nach dem Sturz: wird wiederholt, bis die Servos stromlos sind", f.rm.st.sperre == "sturz" and not f.sv.an, (f.rm.st.sperre, f.sv.an))
    f = Fall(); f.mode = "torque_off"; f.sv.kaputt = True; f.takte(7.0); f.sv.kaputt = False; f.takte(6.0)
    check("Bus 7 s weg, dabei torque_off: nach dem Neuverbinden stromlos", not f.sv.an, f.sv.an)
    alt = Fall(); neu = Fall(laufen=False, sv=alt.sv); neu.funk = False; neu.takte(0.1)
    check("Programm neu gestartet, Servos noch unter Strom, kein Befehl: stromlos", not alt.sv.an, alt.sv.an)
    alt = Fall(); neu = Fall(laufen=False, sv=alt.sv); neu.hw.gelenke_laden = lambda: None; neu.hw.gel_fehler = ["fehlt"]; neu.takte(0.1)
    check("dasselbe ohne gültige Gelenk-Datei", not alt.sv.an, alt.sv.an)
    f = Fall(); f.sv.aus = 0; f.mode = "torque_off"; f.takte(2.0)
    check("stromlos: höchstens alle 0,5 s ein Telegramm auf dem Bus", f.sv.aus <= 5 and not f.sv.an, f.sv.aus)


@fall
def l1_beenden():
    print("L1 Programmende")
    code = textwrap.dedent("""
        import sys, signal; sys.path.insert(0, %r)
        import rueckenmark as R
        class Hw(R.Attrappe):
            def __init__(s, *_): super().__init__()
            def anwenden(s, *a): print("takt", flush=True)
            def beenden(s): print("stromlos", flush=True)
        R.PiHardware = Hw; R.Leitung = lambda *a, **k: type("L", (), {"lesen": lambda s: [], "senden": lambda s, m: None})()
        sys.argv = ["rueckenmark.py"]; R.main()""" % HIER)
    p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    while "takt" not in p.stdout.readline(): pass
    p.send_signal(signal.SIGTERM); aus, _ = p.communicate(timeout=10)
    check("SIGTERM (systemctl stop, Herunterfahren): Servos werden noch stromlos geschaltet", aus.strip().endswith("stromlos"), aus[-200:])
    f = Fall(); n = [0]; echt = Io.disable_torque
    def zweimal_kaputt(s, ids):
        n[0] += 1
        if n[0] <= 2: raise OSError("Bus")
        echt(s, ids)
    Io.disable_torque = zweimal_kaputt
    try: f.hw.beenden()
    finally: Io.disable_torque = echt
    check("Beenden wiederholt das Abschalten bei Busfehlern", not f.sv.an, f.sv.an)


@fall
def l2_ungueltige_zahlen():
    print("L2 NaN und unendlich aus Policy und Sensor")
    for v in (math.nan, math.inf, -math.inf):
        f = Fall(); f.pol.f = einmal(setze(v)); f.takte(0.02); z1 = f.zeilen[-1]; f.takte(2.0)
        check(f"{v} in einem Takt: ein Takt ohne Ziel, dann normal weiter", z1[1] == 0 and f.rm.st.modus == "walk" and all(z[1] == 1 for z in f.zeilen[1:])
              and np.isfinite(f.pol.obs[-1]).all() and not f.abbruch(), (z1, f.zeilen[-1], f.ev))
        f = Fall(); f.pol.f = setze(v); f.takte(3.0)
        check(f"{v} dauerhaft: nach 5 Takten Stehpose, Sperre, Ereignis", f.gehalten() and [z[1] for z in f.zeilen[:6]] == [0] * 5 + [1], (f.zeilen[:8], f.rm.st.sperre, f.ev))
        f.pol.f = None; f.mode = "stand"; f.takte(2.0); f.mode = "walk"; f.takte(1.0)
        check("danach frei nach stand, Verlauf sauber", f.rm.st.modus == "walk" and np.isfinite(f.pol.obs[-1]).all(), f.ev)
    f = Fall(); f.hw.imu.gyro = math.nan; f.takte(0.02); f.hw.imu.gyro = 0.0; n = len(f.pol.obs); f.takte(1.0)
    check("NaN im Kreisel: kommt nicht bis zur Policy, danach normal weiter", np.isfinite(f.pol.obs[-1]).all() and all(np.isfinite(o).all() for o in f.pol.obs) and len(f.pol.obs) == n + 50
          and f.zeilen[-1][1] == 1, f.zeilen[-1])
    f = Fall(filter_hz=20); f.pol.f = setze(math.nan); f.takte(1.0); f.pol.f = None; filt = f.hw.laeufer.filter
    check("mit Tiefpass: Filter nach dem Abbruch endlich und geleert", np.all(np.isfinite(filt.last_action)) and np.all(np.asarray(filt.last_action) == 0), filt.last_action)


@fall
def l3_policy_haengt():
    print("L3 Policy hängt")
    halt = []
    def haengen(a):
        while not halt: time.sleep(0.01)
        return a
    f = Fall(); f.pol.f = haengen; t0 = time.monotonic()
    # Der alte Stand kommt aus dem Takt nie zurück: nach 3 s freigeben, dann misst die Prüfung die Dauer.
    import threading
    wecker = threading.Timer(3.0, lambda: halt.append(1)); wecker.start()
    f.takte(0.02); dauer = time.monotonic() - t0; f.takte(1.0)
    check("Takt kommt nach der Frist zurück, Stehpose, Sperre, Ereignis", dauer < 1.0 and f.gehalten() and "antwortet" in (f.abbruch() or [""])[0], (round(dauer, 2), f.rm.st.sperre, f.ev))
    f.mode = "stand"; f.takte(0.1); f.mode = "walk"; w = f.takte(0.1)
    check("solange sie hängt, läuft er auch nach einer Freigabe nicht an", w == "stand" and not halt, (w, halt))
    f.hw.imu.imu.euler = (0.0, 0.0, 80.0); f.takte(0.3)
    check("Sturz bei hängender Policy: stromlos", not f.sv.an and not halt, (f.sv.an, halt))
    wecker.cancel(); halt.append(1); time.sleep(0.05); f.hw.imu.imu.euler = (0.0, 0.0, 0.0); f.pol.f = None
    f.mode = "stand"; f.takte(5.0); f.mode = "walk"; w = f.takte(0.5)
    check("antwortet sie wieder: nach stand läuft er", w == "walk", (w, f.ev[-2:]))


@fall
def l4_lagesensor():
    print("L4 Lagesensor fällt aus")
    f = Fall(); f.hw.imu.imu.euler = (0.0, 5.0, 0.0); f.takte(0.1); f.hw.imu.imu.kaputt = True; f.takte(0.1); w = f.rm.st.modus; f.takte(0.5)
    check("keine Lage mehr: nach höchstens 0,26 s Stehpose, Sperre, Ereignis; kurze Lücke egal", w == "walk" and f.gehalten() and f.hw.lage_wert is None
          and [z[0] for z in f.zeilen].index("stand") <= 18, (w, f.rm.st.sperre, f.ev, [z[0] for z in f.zeilen].count("walk")))
    f.hw.imu.imu.kaputt = False; f.mode = "stand"; f.takte(1.0); f.mode = "walk"; w = f.takte(0.5)
    check("Lage wieder da: nach stand läuft er", w == "walk", w)
    f = Fall(); f.hw.imu.steht = True; f.takte(0.1); w = f.rm.st.modus; f.takte(0.5)
    check("Sensor-Thread der Runtime steht (immer dieselben Kreiselwerte): nach 0,2 s Stehpose, Sperre, Ereignis", w == "walk" and f.gehalten(), (w, f.rm.st.sperre, f.ev))


@fall
def l5_gesten():
    print("L5 Gesten und Riesenzahlen")
    for feld, v in (("count", math.inf), ("count", math.nan), ("count", "drei"), ("count", True), ("count", 10 ** 400), ("speed", math.nan), ("speed", "x"), ("speed", [1]), ("speed", 10 ** 400)):
        f = Fall(); anz = len(f.pol.obs); f.ein = [{"t": "gesture", "name": "nod", feld: v}] * 2
        try: f.takte(0.1); fehler = None
        except Exception as e: fehler = repr(e)[:80]
        check(f"Geste mit {feld} = {str(v)[:12]}: verworfen, einmal gemeldet, Takt läuft", fehler is None and len(f.pol.obs) == anz + 5 and f.namen() == ["bad_value"], (fehler, f.ev))
    f = Fall(); f.ein = [{"t": "gesture", "name": "nod", "count": 2, "speed": None}]; f.takte(0.1)
    check("gültige Geste läuft wie bisher", f.rm.st.geste is not None and f.ev == [], f.ev)
    f = Fall(); f.funk = False; f.ein = [{"t": "cmd", "mode": "walk", "vx": 10 ** 400}]
    try: f.takte(0.1); fehler = None
    except Exception as e: fehler = repr(e)[:80]
    check("Befehl mit 400-stelliger Zahl: verworfen statt Ausnahme", fehler is None and f.namen() == ["bad_value"], (fehler, f.ev))


@fall
def l6_policy_ausnahme():
    print("L6 Ausnahme der Policy, Busfehler beim Gehen")
    for titel, g in (("einmal", einmal(wirf)), ("dauerhaft", wirf)):
        f = Fall(); f.pol.f = g; f.takte(8.0)
        check(f"Ausnahme {titel}: geführt in die Stehpose, voll steif, Sperre, ein Ereignis, kein Busfehler",
              f.gehalten() and f.hw.bus_fehler == 0 and f.hw.hwi is not None and f.zeilen[2][1] == 1, (collections.Counter((z[0], z[3]) for z in f.zeilen), f.rm.st.sperre, f.ev, f.hw.bus_fehler))
    f = Fall(herzschlag_auslauf_s=2.0); f.funk = False; f.takte(1.0); w = f.rm.st.modus; f.pol.f = wirf; f.takte(1.0)
    check("Ausnahme im Auslauf nach Funkabriss: ebenso, der Grund wird gemeldet", w == "walk" and f.gehalten() and "ORT" in f.abbruch()[0], (w, f.rm.st.sperre, f.ev))
    f = Fall(); f.sv.schreiben_kaputt = True; f.takte(0.02); f.sv.schreiben_kaputt = False; f.takte(2.0)
    check("ein Busfehler beim Gehen: ein Takt gehalten, läuft voll steif weiter", all(z[0] == "walk" for z in f.zeilen) and f.voll() and f.hw.bus_fehler == 1 and f.zeilen[-1][1] == 1, (collections.Counter((z[0], z[3]) for z in f.zeilen), f.ev))
    f = Fall(); f.sv.kaputt = True; f.takte(1.0); f.sv.kaputt = False; f.takte(8.0)
    check("Bus 1 s weg beim Gehen: neu verbunden ohne weiche Phase, Stehpose, Sperre", f.gehalten() and f.zeilen[-1][1] == 1, (collections.Counter((z[0], z[3]) for z in f.zeilen), f.rm.st.sperre, f.ev))
    f = Fall(); f.sv.kaputt = True; f.takte(1.0); f.sv.kaputt = False; f.sv.an.clear(); f.sv.pos = {i: p + 0.6 for i, p in f.sv.pos.items()}; f.takte(8.0)
    check("Servos waren dabei stromlos und stehen woanders: langsam neu einschalten", f.zeilen[-1][3] == 30 and min(z[3] for z in f.zeilen) == 2 and all(z[0] == "stand" for z in f.zeilen[60:]),
          collections.Counter((z[0], z[3]) for z in f.zeilen))


@fall
def a3_sturz_sperre():
    print("A3 Herzschlag nach dem Sturz")
    f = Fall(); f.hw.imu.imu.euler = (0.0, 0.0, 80.0); f.takte(0.4); f.funk = False; f.takte(1.0); f.hw.imu.imu.euler = (0.0, 0.0, 0.0); f.takte(1.0)
    check("gestürzt, dann Funk weg, dann aufgerichtet: bleibt stromlos", f.rm.st.sperre == "sturz" and not f.sv.an, (f.rm.st.sperre, f.rm.st.modus))


@fall
def a4_stop_leitung():
    print("A4 STOP-Leitung nicht lesbar")
    class Kaputt:
        @property
        def value(s): raise OSError("gpio")
    f = Fall(); f.hw.stop_pin = Kaputt(); f.takte(0.02); w = f.rm.st.modus; f.takte(1.2)
    check("beim Laufen wie STOP: sofort Stehen und Sperre, Fehler gemeldet", w == "stand" and f.rm.st.sperre == "stop" and any(e.get("teil") == "STOP-Leitung" for e in f.ev), (w, f.rm.st.sperre, f.ev))
    f = Fall(); f.hw.stop_pin = types.SimpleNamespace(value=False); f.hw.k["stop_leitung"] = False; f.takte(1.2)
    check("STOP-Leitung im Dashboard aus: aktiver Eingang hält ihn nicht an", f.rm.st.modus == "walk" and f.rm.st.sperre is None, (f.rm.st.modus, f.rm.st.sperre))


@fall
def a6_lesefehler():
    print("A6 Servos nicht lesbar")
    f = Fall(); f.sv.lesen_kaputt = True; f.takte(0.08); w = f.rm.st.modus; f.sv.lesen_kaputt = False; f.takte(0.5)
    check("4 Takte nicht lesbar: hält das Ziel, läuft weiter", w == "walk" and f.rm.st.modus == "walk" and f.ev == [], f.ev)
    f = Fall(); f.sv.lesen_kaputt = True; f.takte(2.0)
    check("dauerhaft nicht lesbar: nach 5 Takten Stehpose, Sperre, Ereignis", f.gehalten(), (f.rm.st.modus, f.rm.st.sperre, f.ev))


@fall
def a7_a8_ziele():
    print("A7 Übergang Stand → Lauf, A8 gemerktes Ziel")
    f = Fall(); f.pol.f = lambda a: np.full(14, 2.0); f.takte(0.5); f.pol.f = None; f.mode = "stand"; f.takte(0.02); f.mode = "walk"; f.zeilen.clear(); f.takte(0.1)
    check("stand für einen Takt, dann walk: kein Ziel springt weiter als 5,24/50 rad", max(z[2] for z in f.zeilen) <= 5.24 / 50 + 1e-9, max(z[2] for z in f.zeilen))
    f = Fall(); f.pol.f = lambda a: np.full(14, 50.0); f.takte(1.0); rl = f.hw.laeufer.rl
    gr = G.grenzen_rad(f.hw.gelenke, G.RUECKENMARK); drin = [gr[n][0] - 1e-9 <= v <= gr[n][1] + 1e-9 for n, v in zip(rl.hwi.joints, rl.motor_targets)]
    check("Policy will hinter die Grenze: gemerkt wird das begrenzte Ziel", all(drin), list(zip(rl.hwi.joints, rl.motor_targets)))


# ------------------------------------------------------------------------------ Runde 3 (1.3.3)

@fall
def r1_ziel_nach_schreibfehler():
    print("R1 Gemerktes Ziel nach Schreibfehlern")
    f = Fall(); f.pol.f = lambda a: np.full(14, 2.0); f.sv.schreiben_kaputt = True; f.takte(0.08); f.sv.schreiben_kaputt = False; f.zeilen.clear(); f.takte(0.2)
    check("4 Takte nicht schreibbar beim Laufen: danach kein Sprung über 5,24/50 rad", f.rm.st.modus == "walk" and max(z[2] for z in f.zeilen) <= 5.24 / 50 + 1e-9, max(z[2] for z in f.zeilen))
    f = Fall(); f.mode = "stand"; f.sv.schreiben_kaputt = True; f.takte(0.08); f.sv.schreiben_kaputt = False; f.zeilen.clear(); f.takte(0.5)
    check("dasselbe im Stehen: kein Sprung über stand_max_rad_s/50", max(z[2] for z in f.zeilen) <= 1.5 / 50 + 1e-9, max(z[2] for z in f.zeilen))


@fall
def r2_abschalten_wiederholen():
    print("R2 Verlorenes Abschalttelegramm")
    f = Fall(); f.sv.verloren = 1; f.mode = "torque_off"; f.takte(0.1); an = bool(f.sv.an); f.takte(0.6)
    check("ein Abschalttelegramm geht ohne Fehler verloren: nach 0,5 s wiederholt", an and not f.sv.an, (an, f.sv.an))
    f = Fall(laufen=False); f.mode = "torque_off"; f.takte(1.0)
    f.ein = [{"t": "werkstatt", "op": "wackeln", "gelenk": "left_knee", "grad": 5, "tempo_grad_s": 5}]; f.takte(0.1); n = f.sv.aus; f.takte(1.4)
    check("Wackeln im Dashboard läuft trotz Wiederholung durch", bool(f.sv.an) and f.sv.aus == n, (f.sv.an, n, f.sv.aus))


@fall
def r3_erst_stromlos_dann_policy():
    print("R3 Nach dem Öffnen des Busses zuerst stromlos, Policy nur stromlos laden")
    alt = Fall(); sv = alt.sv; n = Fall(laufen=False, sv=sv); n.funk = False; an = []
    sys.modules["mini_bdx_runtime.onnx_infer"].OnnxInfer = lambda *_, **__: an.append(bool(sv.an)) or n.pol
    n.takte(0.1)
    check("Neustart mit bestromten Servos: beim Laden der Policy sind sie schon stromlos", an == [False], an)
    f = Fall(laufen=False); laden = sys.modules["mini_bdx_runtime.onnx_infer"]
    def fehlt(*_, **__): an.append(bool(f.sv.an)); raise OSError("Modell fehlt")
    an = []; laden.OnnxInfer = fehlt; f.takte(12.0)
    check("Policy fehlt, er steht: kein Ladeversuch unter Strom, Grund gemeldet", bool(f.sv.an) and an and not any(an) and "stromlos" in f.hw.fehler.get("Laufpolicy", ""), (an, f.hw.fehler))
    laden.OnnxInfer = lambda *_, **__: f.pol
    f.mode = "torque_off"; f.takte(6.0); f.mode = "stand"; f.takte(5.0); f.mode = "walk"
    check("nach torque_off geladen: er läuft", f.takte(0.5) == "walk", (f.rm.st.modus, f.hw.fehler))
    f = Fall(); f.mode = "stand"; f.takte(0.1); l, o = f.hw.laeufer, f.sv.offen; f.sv.kaputt = True; f.takte(3.0); f.sv.kaputt = False; f.takte(1.0)
    check("Bus 3 s weg im Stehen: binnen 1 s wieder verbunden, hält unter Strom, Policy behalten", f.sv.offen == o + 1 and f.hw.hwi is not None and f.hw.laeufer is l and bool(f.sv.an)
          and l.rl.hwi is f.hw.hwi, (f.sv.offen, o, f.hw.laeufer is l, f.sv.an))
    f.mode = "walk"
    check("und läuft danach mit dem neuen Bus", f.takte(0.5) == "walk" and f.zeilen[-1][1] == 1, f.zeilen[-1])


@fall
def r4_watchdog():
    print("R4 systemd-Überwachung und stromlos.py")
    ort = tempfile.mkdtemp(dir="/tmp"); pfad = os.path.join(ort, "n"); s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM); s.bind(pfad); s.settimeout(0.01)
    def post():
        aus = []
        try:
            while True: aus.append(s.recv(100).decode())
        except OSError: return aus
    class Genug(KeyboardInterrupt): pass
    n = [0]; hw = R.Attrappe(); fehler = [False]
    def anwenden(*_):
        n[0] += 1
        if n[0] >= 6: raise Genug
        if fehler[0]: raise RuntimeError("dauerhaft")
    hw.anwenden = anwenden; leitung = types.SimpleNamespace(lesen=lambda: [], senden=lambda m: None)
    os.environ["NOTIFY_SOCKET"] = pfad; os.environ["WATCHDOG_USEC"] = "6000000"
    try:
        try: R.Rueckenmark(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), hw, leitung).laufen()
        except Genug: pass
        normal = post(); n[0], fehler[0] = 0, True
        try: R.Rueckenmark(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), hw, leitung).laufen()
        except Genug: pass
        schlecht = post(); Fall(laufen=False).takte(0.1); laden = post()
    finally: del os.environ["NOTIFY_SOCKET"], os.environ["WATCHDOG_USEC"]
    check("bereit nach dem ersten Takt, dann je Takt ein Lebenszeichen", normal == ["READY=1"] + ["WATCHDOG=1"] * 4, normal)
    check("wirft jeder Takt: kein Lebenszeichen, systemd greift ein", schlecht == [], schlecht)
    check("Laden der Policy: Frist verlängert und danach zurückgestellt", laden == ["WATCHDOG_USEC=60000000", "WATCHDOG=1", "WATCHDOG_USEC=6000000", "WATCHDOG=1"], laden)
    code = textwrap.dedent("""
        import sys, types; sys.path.insert(0, %r)
        n = [0]
        class Io:
            def disable_torque(s, ids): print("aus", sorted(ids))
        def feetech(port, baud):
            n[0] += 1
            if n[0] <= 2: raise BaseException("Panik")
            return Io()
        sys.modules["rustypot"] = types.SimpleNamespace(feetech=feetech)
        import stromlos; r = stromlos.main(); print("rueckenmark" in sys.modules, r)""" % HIER)
    p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    soll = f"aus {sorted(G.BAUPLAN[b][0] for b in G.BEINE)}"
    check("stromlos.py: alle Bein-Servos, dreimal, auch nach zwei Abstürzen des Busses, ohne rueckenmark.py", p.stdout.count(soll) == 3 and p.stdout.strip().endswith("False 0"), (p.stdout, p.stderr[-200:]))
    dienst = open(os.path.join(HIER, "momo-rueckenmark.service"), encoding="utf-8").read()
    check("Dienst: notify, WatchdogSec, TimeoutStopSec, ExecStopPost", all(z in dienst for z in ("Type=notify\n", "WatchdogSec=6\n", "TimeoutStopSec=5\n", "/stromlos.py\n")), dienst)
    skript = open(os.path.join(HIER, "rueckenmark_einrichten.sh"), encoding="utf-8").read()
    soll, ist = skript.split("DATEIEN=(")[1].split(")")[0].split(), skript.split("for d in rueckenmark.py")[1].split(";")[0].split()
    check("Einrichtung kopiert und prüft stromlos.py, beide Listen gleich", "stromlos.py" in soll and soll[1:] + ["vital.py"] == ist, (soll, ist))


@fall
def r5_panik():
    print("R5 PanicException aus rustypot")
    def mit_panik(modus):
        f = Fall(); f.mode = modus; f.takte(0.1); f.zeilen.clear(); f.sv.panik = 1; o, aus = f.sv.offen, f.sv.aus
        try: f.takte(2.0); raus = None
        except BaseException as e: raus = repr(e)
        return f, raus, f.sv.offen - o, f.sv.aus - aus
    for modus in ("stand", "walk"):
        f, raus, o, aus = mit_panik(modus)
        check(f"aus {modus}: Programm läuft weiter, Bus neu geöffnet, Servos bleiben voll steif, macht weiter", raus is None and (o, aus) == (1, 0) and f.voll() and all(z[4] for z in f.zeilen)
              and f.rm.st.modus == modus, (raus, o, aus, min(z[3] for z in f.zeilen), f.rm.st.modus))
    f = Fall(); echt = Io.disable_torque; n = [0]
    def panik_aus(s, ids):
        n[0] += 1
        if n[0] == 1: raise PanicException("assertion failed")
        echt(s, ids)
    Io.disable_torque = panik_aus; f.mode = "torque_off"
    try: f.takte(0.02); dreh = f.hw.dreh; f.takte(1.2); raus = None
    except BaseException as e: raus, dreh = repr(e), None
    finally: Io.disable_torque = echt
    check("genau beim Abschalten: danach stromlos", raus is None and dreh is False and not f.sv.an, (raus, dreh, f.sv.an))
    f = Fall(laufen=False); f.mode = "torque_off"; f.takte(0.5); f.sv.panik = 1; o = f.sv.offen
    f.ein = [{"t": "werkstatt", "op": "wackeln", "gelenk": "left_knee", "grad": 5}]
    try: f.takte(1.5); raus = None
    except BaseException as e: raus = repr(e)
    check("in der Werkstatt: ebenso", raus is None and not f.sv.an and f.sv.offen == o + 1 and "error" in f.namen(), (raus, f.sv.an, f.ev))

    n = [0]; hw = R.Attrappe()
    def anwenden(*_):
        n[0] += 1
        if n[0] == 2: raise PanicException("Panik")
        if n[0] >= 4: raise KeyboardInterrupt
    hw.anwenden = anwenden
    try: R.Rueckenmark(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), hw, types.SimpleNamespace(lesen=lambda: [], senden=lambda m: None)).laufen()
    except BaseException: pass
    check("irgendwo sonst im Takt: die Schleife läuft weiter", n[0] == 4, n)


@fall
def r6_beenden():
    print("R6 Beenden bei gestörtem Bus")
    f = Fall(); f.sv.kaputt = True
    import threading
    w = threading.Timer(0.8, lambda: setattr(f.sv, "kaputt", False)); w.start(); t0 = time.monotonic(); f.hw.beenden(); d = time.monotonic() - t0; w.cancel()
    check("Bus 0,8 s weg beim Beenden: danach noch stromlos", not f.sv.an and d < 2.5, (f.sv.an, round(d, 2)))
    f = Fall(); f.sv.kaputt = True; t0 = time.monotonic(); f.hw.beenden(); d = time.monotonic() - t0
    check("Bus ganz weg: nach rund 2 s trotzdem zu Ende", 1.5 < d < 2.6, round(d, 2))
    f = Fall(); f.hw.bus_verwerfen(); f.hw.beenden()
    check("Bus gerade verworfen, Servos halten: wird neu geöffnet und abgeschaltet", not f.sv.an, f.sv.an)


@fall
def r7_stummer_bus():
    print("R7 Busausfall nach Zeit")
    f = Fall(); f.pol.f = None; echt = Io.write_goal_position
    def langsam(s, ids, p): time.sleep(0.25); raise OSError("Zeitlimit")
    Io.write_goal_position = langsam
    try: f.takte(0.02)
    finally: Io.write_goal_position = echt
    check("ein Schreibversuch hängt 0,25 s und scheitert: Bus gilt sofort als weg", f.hw.hwi is None, f.hw.bus_folge)
    f = Fall(); echt = Io.read_present_position
    def stumm(s, ids): time.sleep(0.25); raise OSError("Zeitlimit")
    Io.read_present_position = stumm
    try: f.takte(0.04)
    finally: Io.read_present_position = echt
    check("Servos antworten 0,25 s nicht: nach einem Takt Stehpose und Sperre, nicht erst nach fünf", f.rm.st.modus == "stand" and f.rm.st.sperre == "ausfall", (f.rm.st.modus, f.rm.st.sperre))


@fall
def r8_fristen():
    print("R8 Fristen der Policy")
    f = Fall(laufen=False); n, an = [0], []
    def erste_langsam(a):
        n[0] += 1; an.append(bool(f.sv.an))
        if n[0] == 1: time.sleep(0.5)
        return a
    f.pol.f = erste_langsam; f.takte(0.02)
    check("erste Rechnung (0,5 s) läuft schon beim Laden, stromlos", an == [False] and f.hw.laeufer is not None, (n, an, f.hw.fehler))
    def haengt(a): time.sleep(0.6); return a
    f.takte(5.0); f.mode = "walk"; f.takte(0.06); f.pol.f = haengt; t0 = time.monotonic(); f.takte(0.02); d = time.monotonic() - t0
    check("danach gilt überall 0,2 s", 0.15 < d < 0.4, round(d, 2))
    class Knapp:                                       # Antwort kommt genau nach Ablauf der ersten Frist
        n = 0
        def wait(s, t): s.n += 1; return s.n > 1
        def is_set(s): return s.n > 1
        def set(s): pass
    echt = R.threading.Event; r = R.Rechner(types.SimpleNamespace(infer=lambda o: o)); R.threading.Event = Knapp
    ein = r.ein; r.ein = types.SimpleNamespace(put=lambda a: a.update(aus=7))
    try: w = r.infer(1)
    except Exception as e: w = repr(e)
    finally: R.threading.Event = echt; r.ein = ein
    check("Frist um, Antwort liegt schon da: gilt", w == 7, w)
    import threading
    f = Fall(); vorher = threading.active_count()
    for i in range(5): f.hw._gelenke_anwenden(); f.hw.laeufer.rl.init_pos = []; f.hw._gelenke_anwenden(); f.hw.dreh = False; f.hw.versucht.clear(); f.hw.verbinden(f.t)
    time.sleep(0.1)
    check("Policy fünfmal neu geladen: kein übriger Thread", threading.active_count() <= vorher and f.hw.laeufer is not None, (vorher, threading.active_count()))


@fall
def r9_nachrichten():
    print("R9 Eine kaputte Nachricht hält den Takt nicht auf")
    kopf = {"t": "kopf", "ist": {n: 10 ** 400 for n in G.HALS}}
    f = Fall(); f.funk = False; f.ein = [kopf, {"t": "cmd", "mode": "torque_off"}]
    try: f.takte(0.1); raus = None
    except Exception as e: raus = repr(e)[:80]
    check("Kopf-Meldung mit 400-stelliger Zahl, dahinter torque_off: wirkt im selben Takt", raus is None and not f.zeilen[0][4] and "bad_value" in f.namen(), (raus, f.ev))
    f = Fall(); f.mode = "torque_off"; f.takte(0.1); f.sv.an.add(23); f.sv.lesen_kaputt = True; f.funk = False; n = f.sv.aus
    f.ein = [{"t": "werkstatt", "op": "lesen"}, {"t": "werkstatt", "op": "stromlos"}]
    try: f.takte(0.1); raus = None
    except Exception as e: raus = repr(e)[:80]
    check("Werkstatt-Lesen mit Busfehler, dahinter stromlos: wirkt, Fehler einmal gemeldet", raus is None and not f.sv.an and f.namen().count("error") == 1, (raus, f.sv.an, f.ev))
    f = Fall(laufen=False); f.mode = "torque_off"; f.takte(0.1); f.funk = False; n = [0]; antworten = []
    f.rm.l.senden = lambda m: antworten.append(m) if m.get("op") == "lesen" else None; echt = Io.read_present_position
    def zaehlen(s, ids): n[0] += 1; return echt(s, ids)
    Io.read_present_position = zaehlen; f.sv.an.add(23)
    f.ein = [{"t": "werkstatt", "op": "lesen"}] * 20 + [{"t": "werkstatt", "op": "stromlos"}] + [{"t": "werkstatt", "op": "lesen"}] * 20
    try: f.takte(0.02)
    finally: Io.read_present_position = echt
    check("40 gestaute Werkstatt-Lesen in einem Takt: eines wird ausgeführt, stromlos dazwischen wirkt", n[0] == 1 and len(antworten) == 1 and not f.sv.an, (n, len(antworten), f.sv.an))
    check("Gelenk-Datei mit 400-stelliger Zahl: ungültig statt Ausnahme", G._zahl(10 ** 400) is False and G._zahl(1.5) and not G._zahl(math.nan))


@fall
def r10_ohne_lage():
    print("R10 Ohne Lagesensor")
    f = Fall(laufen=False); f.hw.imu.imu.kaputt = True; f.takte(3.0)
    check("stand ohne Lage: bleibt stromlos, einmal gemeldet", not f.sv.an and f.rm.st.modus == "torque_off" and f.namen().count("not_upright") == 1, (f.rm.st.modus, f.ev))
    f.hw.imu.imu.kaputt = False; f.takte(3.0)
    check("Lage wieder da: er steht auf", f.rm.st.modus == "stand" and bool(f.sv.an), f.rm.st.modus)
    f.hw.imu.imu.kaputt = True; f.takte(10.0)
    check("Sensor fällt im Stehen aus, Vorgabe: bleibt stehen wie bisher", f.rm.st.modus == "stand" and bool(f.sv.an), f.rm.st.modus)
    f = Fall(laufen=False, lage_weg_stromlos_s=3.0); f.takte(4.0); f.hw.imu.imu.kaputt = True; f.takte(2.8); w = bool(f.sv.an); f.takte(0.7)
    check("lage_weg_stromlos_s = 3: nach 3 s stromlos und bleibt es", w and not f.sv.an and f.rm.st.modus == "torque_off", (w, f.sv.an, f.rm.st.modus))


@fall
def r11_sensor_luegt():
    print("R11 Lagesensor misst nichts mehr, ohne Fehler")
    null, fest = ((0.0,) * 3, (0.0,) * 3), ((0.01, 0.0, 0.02), (0.1, 0.2, 9.7))
    for titel, roh, frist in (("Nullen", null, 0.26), ("eingefroren", fest, 1.1)):
        f = Fall(); f.hw.imu.imu.roh = roh; f.takte(frist)
        check(f"beim Laufen {titel}: nach {frist} s Stehpose, Sperre, Grund", f.rm.st.sperre == "ausfall" and f.abbruch() and "Lagesensor" in f.abbruch()[0], (f.rm.st.modus, f.ev))
        f = Fall(laufen=False); f.hw.imu.imu.roh = roh; f.mode = "torque_off"; f.takte(4.0); f.mode = "stand"; f.takte(2.0)
        check(f"stromlos {titel}: schaltet nicht ein", not f.sv.an and any(e.get("teil") == "Lage" for e in f.ev), (f.rm.st.modus, f.ev))
        f.hw.imu.imu.roh = None; f.takte(2.0)
        check("misst er wieder: steht auf", f.rm.st.modus == "stand", f.rm.st.modus)
    f = Fall(laufen=False); f.takte(60.0); f.mode = "walk"; f.takte(60.0)
    check("120 s Stehen und Laufen mit Rauschen von einem Digit: kein Fehlalarm", f.rm.st.modus == "walk" and f.ev == [], (f.rm.st.modus, f.ev))
    f = Fall(laufen=False); f.takte(4.0); f.hw.imu.imu.roh = fest; f.takte(2.6); w = f.hw.lage_wert is not None and f.ev == []; f.takte(1.9)
    check("im Stand eingefroren: nach 2,6 s noch kein Alarm, nach 4,5 s gemeldet", w and f.hw.lage_wert is None and any(e.get("teil") == "Lage" for e in f.ev), (w, f.hw.lage_wert, f.ev))
    f = Fall(lage_gleich_s=0); f.hw.imu.imu.roh = fest; f.takte(3.0)
    check("lage_gleich_s 0: feste Werte einer Attrappe stören nicht", f.rm.st.modus == "walk" and f.ev == [], f.ev)


@fall
def r12_verstreut_und_nan():
    print("R12 Verstreute Ausfälle, NaN in Ist-Lage und Euler")
    f = Fall(); n = [0]
    def vier_von_fuenf(a): n[0] += 1; return a if n[0] % 5 == 0 else setze(math.nan)(a)
    f.pol.f = vier_von_fuenf; f.takte(0.5)
    check("4 von 5 Takten ungültig: nach 10 schlechten Takten Stehpose, Sperre, Grund", f.rm.st.sperre == "ausfall" and "10 von 50" in (f.abbruch() or [""])[0], (f.rm.st.modus, f.ev))
    f = Fall(); n = [0]
    def jeder_zehnte(a): n[0] += 1; return a if n[0] % 10 else setze(math.nan)(a)
    f.pol.f = jeder_zehnte; f.takte(5.0)
    check("jeder zehnte Takt ungültig: läuft weiter", f.rm.st.modus == "walk" and not f.abbruch(), f.ev)
    f = Fall(laufen=False); f.mode = "torque_off"; f.takte(0.5); f.mode = "stand"; echt = Hwi.get_present_positions
    Hwi.get_present_positions = lambda s, ignore=(): np.full(14, math.nan)
    try: f.takte(1.0); an = bool(f.sv.an)
    finally: Hwi.get_present_positions = echt
    f.takte(4.0)
    check("NaN in der Ist-Lage beim Einschalten: kein Ziel gesendet, danach normal", not an and bool(f.sv.an) and all(math.isfinite(v) for v in f.sv.ziel.values()), (an, f.sv.ziel))
    for v in (math.nan, math.inf):
        f = Fall(); f.hw.imu.imu.euler = (0.0, v, 0.0); f.takte(0.6)
        check(f"Lagesensor liefert {v}: gilt als keine Lage, Stehpose und Sperre", f.hw.lage_wert is None and f.rm.st.sperre == "ausfall", (f.hw.lage_wert, f.rm.st.sperre))


@fall
def r13_beine_spueren():
    print("R13 Beine spüren (1.3.18): Stellung in jeder fünften state-Meldung, selbst lesen nur stromlos und nie langsam wiederholt")
    def mitschreiben(f):
        z = []; f.rm.l.senden = lambda m, z=z: z.append(m) if m["t"] == "state" else None; return z
    f = Fall(laufen=True); zust = mitschreiben(f); f.takte(2.0)
    mit = [m for m in zust if "beine" in m]
    check("Laufen: etwa 4 Meldungen je s mit allen 10 Beinen und Ziel (Lesung der Policy)",
          6 <= len(mit) <= 10 and all(len(m["beine"]) == 10 and len(m.get("beine_ziel") or {}) == 10 and m["beine_alter"] <= 0.6 for m in mit),
          (len(mit), mit[:1]))
    ist, ziel = mit[-1]["beine"], mit[-1]["beine_ziel"]
    check("Laufen: Ist nahe am Ziel, Grad", all(abs(ist[n] - ziel[n]) < 15 for n in ist), (ist, ziel))
    f = Fall(laufen=False); f.takte(5.0); n0 = [0]; echt = Hwi.get_present_positions
    def zaehlen(s_, ignore=()): n0[0] += 1; return echt(s_)
    Hwi.get_present_positions = zaehlen
    try: zust = mitschreiben(f); f.takte(3.0)
    finally: Hwi.get_present_positions = echt
    check("Stand mit Kraft: liest nie selbst (stummer Servo hielte die Reflexe an)", n0[0] == 0, n0[0])
    f = Fall(laufen=False); f.mode = "torque_off"; f.takte(3.0); zust = mitschreiben(f); f.takte(1.0)
    mit = [m for m in zust if m.get("beine")]
    check("stromlos: Stellung ja, Ziel None", mit and all(m["beine_ziel"] is None for m in mit), mit[:1])
    n0[0] = 0
    def langsam(s_, ignore=()): n0[0] += 1; time.sleep(0.05); return echt(s_)
    Hwi.get_present_positions = langsam
    try:
        for _ in range(4): f.hw.bein_ist = None; f.takte(0.75)          # Uhr der Lesung ist echt, der Takt nachgestellt: alt erzwingen
    finally: Hwi.get_present_positions = echt
    check("stromlos: langsames Lesen → einmal, dann bis zum neuen Bus nicht mehr", n0[0] == 1, n0[0])
    f = Fall(laufen=False); f.mode = "torque_off"; f.takte(3.0); n0[0] = 0; Hwi.get_present_positions = zaehlen
    try: f.ein.append({"t": "werkstatt", "op": "lesen"}); f.hw.bein_ist = None; f.takte(1.5)
    finally: Hwi.get_present_positions = echt
    check("Dashboard liest Gelenke: Rückenmark liest nicht zusätzlich selbst", n0[0] == 0, n0[0])

def main():
    for f in FAELLE:
        try: f()
        except Exception as e: check(f.__name__, False, f"Abbruch der Prüfung: {type(e).__name__}: {e}"[:200])
    print(f"\n{'ALLES GRÜN' if not FEHLER else str(len(FEHLER)) + ' FEHLGESCHLAGEN'}")
    sys.exit(1 if FEHLER else 0)


if __name__ == "__main__":
    main()
