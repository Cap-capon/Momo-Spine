#!/usr/bin/env python3
"""Prüft gelenke.py und die Gelenk-Sicherungen im Rückenmark (1.1.0, Hals am Jetson 1.2.0) ohne Hardware. Läuft ohne pytest:
    python3 09_code/rueckenmark/test_gelenke.py
Mit nachgestelltem Servo-Bus (wie HWI der Runtime v2: joints, init_pos, joints_offsets, set_position_all addiert den Versatz).
"""
import os as _os, sys as _sys
if not _os.path.isdir(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "inbetriebnahme")):
    print("übersprungen: braucht Momo-Dashboard als Ordner „inbetriebnahme“ daneben (README, Installation)"); _sys.exit(0)
import importlib.util
import json
import math
import os
import sys
import tempfile
import time
import types

HIER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HIER)
import gelenke as G          # noqa: E402
import rueckenmark as R      # noqa: E402

FEHLER = []


def check(name, ok, info=""):
    print(("  ok    " if ok else "  FEHLT ") + name + ("" if ok else f"\n        {info}"))
    if not ok: FEHLER.append(name)


def gueltig(versatz=None, stehpose=True):
    d = G.leer()
    for n, g in d["gelenke"].items():
        g.update(richtung=1, versatz_grad=(versatz or {}).get(n, 0.0), geprueft={s: True for s in G.SCHRITTE})
        if n in G.ANSCHLAG_BAU: g["anschlag_grad"] = list(G.ANSCHLAG_BAU[n])
    if stehpose:   # Grundstellung der Runtime v2 in Grad
        d["stehpose_grad"] = {n: math.degrees(v) for n, v in INIT.items()}
    return d


INIT = {"left_hip_yaw": 0.002, "left_hip_roll": 0.053, "left_hip_pitch": -0.63, "left_knee": 1.368, "left_ankle": -0.784,
        "neck_pitch": 0.0, "head_pitch": 0.0, "head_yaw": 0, "head_roll": 0, "right_hip_yaw": -0.003, "right_hip_roll": -0.065,
        "right_hip_pitch": 0.635, "right_knee": 1.379, "right_ankle": -0.796}
IDS = dict(zip(G.RUECKENMARK, (20, 21, 22, 23, 24, 30, 31, 32, 33, 10, 11, 12, 13, 14)))


class Io:
    """Servo-Bus der Runtime (rustypot): Positionen roh in rad, 0 = Mitte 2048."""
    def __init__(s, roh):
        s.roh, s.ziel, s.kp, s.an, s.log, s.folgt = dict(roh), {}, {}, set(), [], True
    def set_kps(s, ids, kps): s.kp.update(zip(ids, kps)); s.an |= set(ids); s.log.append(("kp", list(ids), list(kps)))
    def set_kds(s, ids, kds): pass
    def write_goal_position(s, ids, pos):
        for i, p in zip(ids, pos):
            s.ziel[i] = p
            if s.folgt: s.roh[i] = p
        s.log.append(("ziel", list(ids), list(pos)))
    def read_present_position(s, ids): return [s.roh[i] for i in ids]
    def read_present_temperature(s, ids): return [30 for _ in ids]
    def disable_torque(s, ids): s.an -= set(ids); s.log.append(("aus", list(ids)))
    def enable_torque(s, ids): s.an |= set(ids)


class Hwi:
    def __init__(s, roh_grad=None):
        s.joints = dict(IDS); s.init_pos = dict(INIT); s.joints_offsets = {n: 0.0 for n in IDS}
        s.kps, s.low_torque_kps = [32] * 14, [2] * 14
        s.io = Io({IDS[n]: math.radians((roh_grad or {}).get(n, 0.0)) for n in IDS})
        s.duck_config = types.SimpleNamespace(phase_frequency_factor_offset=0.0)
    def set_kps(s, kps): s.kps = kps; s.io.set_kps(list(s.joints.values()), kps)
    def set_kds(s, kds): pass
    def set_position_all(s, d): s.io.write_goal_position([s.joints[n] for n in d], [v + s.joints_offsets[n] for n, v in d.items()])
    def get_present_positions(s): return [p - s.joints_offsets[n] for p, n in zip(s.io.read_present_position(list(s.joints.values())), s.joints)]
    def turn_off(s): s.io.disable_torque(list(s.joints.values()))


def hardware(k, datei, hwi):
    hw = R.PiHardware(dict(k, gelenke=datei))
    hw.hwi, hw.init_orig = hwi, dict(hwi.init_pos)
    hw.versucht = {n: 1e18 for n in ("Servo-Bus", "Fußschalter", "STOP-Leitung", "Lagesensor BNO055", "Strommesser INA226", "Laufpolicy")}
    hw.gelenke_laden()
    return hw


MOMO = {"left_hip_yaw": (1, -6.59, [-20.9, 19.8]), "left_hip_roll": (1, -7.12, [-10.5, 17.3]), "left_hip_pitch": (1, 10.63, [-79.4, 6.7]),
        "left_knee": (-1, 3.34, [-14.4, 105.7]), "left_ankle": (-1, -9.32, [-45.9, 70.3]), "right_hip_yaw": (1, -0.7, [-25.1, 21.8]),
        "right_hip_roll": (1, -0.97, [-30.9, 16.6]), "right_hip_pitch": (1, -2.55, [-14.1, 78.0]), "right_knee": (-1, -11.25, [-17.2, 99.0]),
        "right_ankle": (1, 4.22, [-67.8, 48.2])}


def momo_datei(knoechel_links=1):
    d = gueltig()
    for n, (r, v, a) in MOMO.items():
        if n == "left_ankle" and knoechel_links == 1: r, v, a = 1, -v, [-a[1], -a[0]]
        d["gelenke"][n].update(richtung=r, versatz_grad=v, anschlag_grad=a, grenze_grad=G.grenze_aus_anschlag(n, *a)[0])
    d["stehpose_grad"] = {n: max(G.grenzen_grad(d, [n])[n][0], min(G.grenzen_grad(d, [n])[n][1], w)) for n, w in d["stehpose_grad"].items()}
    return d


def umgedreht(G, d3, check):
    f = G.pruefen(momo_datei(), G.BEINE)
    check("Momos echte Werte: Knie 13 und 23 mit Richtung −1 gültig", f == [], f)
    f = G.pruefen(momo_datei(-1), G.BEINE)
    check("…Knöchel links mit der falschen Antwort: abgelehnt", any("Knöchel links" in x and "passt nicht" in x for x in f), f)
    for n in G.ANSCHLAG_BAU:                           # jede einzelne falsche Antwort muss auffallen, auch beim Knie „+1“
        d = momo_datei(); g = d["gelenke"][n]; a = g["anschlag_grad"]
        g.update(richtung=-g["richtung"], versatz_grad=-g["versatz_grad"], anschlag_grad=[-a[1], -a[0]])
        check(f"…falsche Richtung fällt auf: {n}", any("passt nicht" in x for x in G.pruefen(dict(d, stehpose_grad=None), [n])))
    for n in G.ANSCHLAG_BAU:
        d = momo_datei(); d["gelenke"][n].update(richtung=1, anschlag_grad=None)
        check(f"…ohne gemessene Anschläge auch mit +1 abgelehnt: {n}", any("Anschläge fehlen" in x for x in G.pruefen(dict(d, stehpose_grad=None), [n])))
    d = momo_datei(); d["gelenke"]["left_hip_yaw"].update(richtung=-1)
    check("…Hüfte drehen −1 bleibt abgelehnt (Anschläge beidseitig gleich)", any("nicht belegt" in x for x in G.pruefen(d, ["left_hip_yaw"])))


def umgedreht_am_bus(k):
    """Ganzer Weg bis zum Servo: rechts und links umgedrehte Knie, Rohwinkel wie am gebauten Momo."""
    print("\nUmgedrehte Knie am Servo-Bus (1.3.13)")
    tmp = tempfile.mkdtemp(); datei = os.path.join(tmp, "momo_gelenke.json"); d = momo_datei()
    json.dump(dict(d, stand="t"), open(datei, "w"))
    def bau(hals):
        hwi = Hwi(); io = hwi.io
        hw = R.PiHardware(dict(k, gelenke=datei, hals_am_jetson=hals)); hw.hwi_vorbereiten(hwi); hw.hwi_vorbereiten(hwi)
        hw.hwi, hw.init_orig = hwi, dict(hwi.init_pos); hw.versucht = {n: 1e18 for n in ("Servo-Bus", "Fußschalter", "STOP-Leitung", "Lagesensor BNO055", "Strommesser INA226", "Laufpolicy")}
        hw.gelenke_laden(); return hwi, io, hw
    grad = lambda io, n: math.degrees(io.roh[IDS[n]])
    for hals in (False, True):
        hwi, io, hw = bau(hals); art = "Hals am Jetson" if hals else "alle 14 am Pi"
        check(f"{art}: nur 13 und 23 drehen um, genau eine Schicht", hwi.io.vz == {13: -1, 23: -1} and not isinstance(hwi.io.bus, R.RichtungIO), hwi.io.vz)
        soll = {n: math.radians((lo + hi) / 2) for n, (lo, hi) in G.grenzen_grad(d, G.RUECKENMARK).items()}
        hwi.set_position_all(soll)
        ab = [abs(grad(io, n) - (d["gelenke"][n]["richtung"] * (math.degrees(soll[n]) + d["gelenke"][n]["versatz_grad"]))) for n in G.BEINE]
        check(f"{art}: Servoziel = Richtung · (Gelenk + Versatz), wie in gelenke.py", max(ab) < 1e-6, ab)
        zurueck = dict(zip(hwi.joints, hwi.get_present_positions()))
        check(f"{art}: zurückgelesen steht das Gelenk, wo es hin sollte", max(abs(zurueck[n] - soll[n]) for n in G.BEINE) < 1e-9)
        for n in ("left_knee", "right_knee"):
            vorher = grad(io, n); hwi.set_position_all(dict(soll, **{n: soll[n] + math.radians(5)}))
            check(f"{art}: {n} +5° im Modell = −5° am Servo", abs(grad(io, n) - vorher + 5) < 1e-6, grad(io, n) - vorher)
        io.read_present_velocity = lambda ids: [1.0 for _ in ids]
        v = dict(zip(hwi.joints, hwi.io.read_present_velocity(list(hwi.joints.values()))))
        check(f"{art}: Tempo wechselt mit", all(v[n] == (-1.0 if n.endswith("knee") else 1.0) for n in G.BEINE), v)
    hwi, io, hw = bau(False)
    for n in G.BEINE:                                  # alle Beine liegen irgendwo in der Grenze, dann aufstehen
        lo, hi = G.grenzen_grad(d, [n])[n]; g = d["gelenke"][n]; io.roh[IDS[n]] = math.radians(g["richtung"] * (lo + 0.3 * (hi - lo) + g["versatz_grad"]))
    start = dict(io.roh); hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), 100.0)
    check("Einschalten: kein Servo ruckt", max(abs(io.roh[i] - start[i]) for i in start) < 1e-6, {i: io.roh[i] - start[i] for i in start})
    sprung, alt = 0.0, dict(io.roh); raus = []
    for i in range(1, 700):
        hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), 100.0 + i * 0.02)
        sprung = max(sprung, max(abs(io.roh[s] - alt[s]) for s in alt)); alt = dict(io.roh)
        for n in G.BEINE:
            w = G.gelenk_aus_servo(n, grad(io, n), d); lo, hi = G.grenzen_grad(d, [n])[n]
            if not lo - 1e-6 <= w <= hi + 1e-6: raus.append((n, round(w, 2)))
    tempo = max(k.get("einschalt_max_rad_s", 0.5), k["stand_max_rad_s"]) / k["takt_hz"]
    check("Aufstehen: nie außerhalb der gemessenen Grenzen, nie schneller als erlaubt", not raus and sprung <= tempo + 1e-9, f"{raus[:3]} {sprung} {tempo}")
    ab = {n: round(G.gelenk_aus_servo(n, grad(io, n), d) - d["stehpose_grad"][n], 3) for n in G.BEINE}
    check("Stehpose: jedes Bein-Gelenk steht im Modellwinkel der Stehpose", max(map(abs, ab.values())) < 0.1, ab)
    # Werkstatt spricht mit dem rohen Servo und rechnet die Richtung selbst
    hwi, io, hw = bau(False); g = d["gelenke"]["left_knee"]; io.roh[23] = math.radians(-(70 + g["versatz_grad"]))
    a = hw.werkstatt({"op": "lesen"}, 1.0, "torque_off")[0]
    check("Werkstatt: „lesen“ meldet weiter den rohen Servowinkel", abs(a["servo_grad"]["left_knee"] + 73.34) < 0.01, a["servo_grad"]["left_knee"])
    a = hw.werkstatt({"op": "anfahren", "gelenk": "left_knee", "ziel_grad": 80, "tempo_grad_s": 10}, 1.0, "torque_off")[0]
    tief = 0.0; t = 1.0
    while hw.werk and t < 10: t += 0.02; hw.werkstatt_takt(t); tief = min(tief, grad(io, "left_knee"))
    check("Werkstatt: Probefahrt 70° → 80° fährt den Servo auf −83,3° und zurück", a["ok"] and abs(tief + 83.34) < 0.3 and abs(grad(io, "left_knee") + 73.34) < 0.3, f"{a} {tief} {grad(io, 'left_knee')}")
    # Gegenprobe: ohne die Umkehr müsste die Prüfung rot werden
    hwi, io, hw = bau(False); hwi.io.vz = {}; hwi.set_position_all({n: math.radians(d["stehpose_grad"][n]) for n in G.RUECKENMARK})
    check("Gegenprobe: ohne Umkehr stünde das Knie falsch", abs(G.gelenk_aus_servo("left_knee", grad(io, "left_knee"), d) - d["stehpose_grad"]["left_knee"]) > 90)


def main():
    k_datei = R.lade_konfig(os.path.join(HIER, "rueckenmark.json"))
    k = dict(k_datei, hals_am_jetson=False)          # Prüfungen bis „Spiegel“: alle 14 Servos am Bus des Rückenmarks (Original)
    tmp = tempfile.mkdtemp(); datei = os.path.join(tmp, "momo_gelenke.json")

    print("\ngelenke.py: Datei, Prüfung, Grenzen")
    leer_f = G.pruefen(G.leer(), G.RUECKENMARK)
    check("Neue Datei ist nicht eingerichtet (alle Schritte offen)", len(leer_f) >= 14 and "noch offen" in leer_f[0], leer_f[:2])
    check("Fehlende oder fremde Datei wird erkannt", G.pruefen(None) and G.pruefen({"art": "x"}))
    d = gueltig(); check("Vollständige Datei mit Stehpose der Runtime ist gültig", G.pruefen(d, G.RUECKENMARK) == [], G.pruefen(d, G.RUECKENMARK))
    d2 = gueltig(); d2["gelenke"]["right_knee"]["grenze_grad"] = [50, 95]
    check("Grenze weiter als der Bauplan wird abgelehnt", any("weiter als der Bauplan" in f for f in G.pruefen(d2, ["right_knee"])))
    check("…und grenzen_grad hält trotzdem den Bauplan ein", G.grenzen_grad(d2, ["right_knee"])["right_knee"] == (55, 90))
    d3 = gueltig(); d3["gelenke"]["left_knee"].update(richtung=-1, anschlag_grad=None); d3["gelenke"]["arm_l_1"]["richtung"] = -1
    f3 = G.pruefen(d3)
    check("Richtung −1 an einem Bein ohne Beleg durch die Anschläge abgelehnt, an einem Arm erlaubt",
          any("nicht belegt" in f and "Knie links" in f for f in f3) and not any("Schulter" in f for f in f3), f3)
    umgedreht(G, d3, check)
    d4 = gueltig(); d4["gelenke"]["head_yaw"]["versatz_grad"] = 20
    check("Versatz 20° gilt (16.12.2026: in Software statt Horn umsetzen)", G.pruefen(d4, ["head_yaw"]) == [], G.pruefen(d4, ["head_yaw"]))
    d4["gelenke"]["head_yaw"]["versatz_grad"] = 50
    check("Versatz über 45° wird abgelehnt", any("Versatz" in f for f in G.pruefen(d4, ["head_yaw"])))
    d4 = gueltig(); d4["gelenke"]["antenne_l"]["versatz_grad"] = 45
    check(f"Antenne (Bauplan bis 130°) mit 45° Versatz: abgelehnt, Servo käme über ±{G.SERVO_RAND_GRAD:g}°", any("käme der Servo" in f for f in G.pruefen(d4, ["antenne_l"])), G.pruefen(d4, ["antenne_l"]))
    d = momo_datei(); d["gelenke"]["right_knee"]["versatz_grad"] = -15.2
    lo, hi = G.grenzen_grad(d, ["right_knee"])["right_knee"]
    rt = [abs(G.gelenk_aus_servo("right_knee", G.servo_grad(G.servo_aus_gelenk("right_knee", x, d)), d) - x) for x in (lo, hi)]
    s = [G.servo_grad(x) for x in G.eeprom_grenzen("right_knee", d)]
    check("Knie rechts mit −15,2° (16.12.2026 gemessen): gültig, hin und zurück gleich, Servo weit weg vom Umsprung",
          G.pruefen(dict(d, stehpose_grad=None), ["right_knee"]) == [] and max(rt) < 0.1 and max(map(abs, s)) < 120, f"{rt} {s}")
    d5 = gueltig(); d5["stehpose_grad"]["right_knee"] = 95
    check("Stehpose außerhalb der Grenze wird abgelehnt", any("Stehpose" in f for f in G.pruefen(d5, G.RUECKENMARK)))
    g1, h1 = G.grenze_aus_anschlag("right_knee", 40, 120)
    g2, h2 = G.grenze_aus_anschlag("right_knee", 62, 80)
    check("Anschlag weiter als Bauplan → Bauplan; enger → Anschlag minus 5° mit Hinweis",
          g1 == [55, 90] and h1 == [] and g2 == [67, 75] and len(h2) == 2, f"{g1} {h1} {g2} {h2}")
    v, hv = G.versatz_aus_messung("right_hip_pitch", 3.0, 1); v2, hv2 = G.versatz_aus_messung("right_hip_pitch", 16.0, 1)
    v3, hv3 = G.versatz_aus_messung("right_hip_pitch", 50.0, 1)
    check("Versatz aus der Bezugshaltung: 16° ohne Hinweis, über 45° mit Hinweis", v == 3.0 and hv is None and hv2 is None and hv3 and "45" in hv3, f"{v} {hv} {hv2} {hv3}")
    d6 = gueltig({"right_knee": 4.0}); d6["gelenke"]["arm_r_3"].update(richtung=-1, versatz_grad=-2.0)
    rt = [abs(G.gelenk_aus_servo(n, G.servo_grad(G.servo_aus_gelenk(n, w, d6)), d6) - w) for n, w in (("right_knee", 70), ("arm_r_3", -50))]
    check("Gelenkgrad ↔ Servoposition hin und zurück (auch Richtung −1)", max(rt) < 0.1, rt)
    d6["gelenke"]["right_knee"]["anschlag_grad"] = [56, 91]
    lo, hi = G.eeprom_grenzen("right_knee", d6)
    check("EEPROM-Grenze = Software-Grenze + 3°, aber nie hinter dem Anschlag",
          abs(G.gelenk_aus_servo("right_knee", G.servo_grad(lo), d6) - 56) < 0.1 and abs(G.gelenk_aus_servo("right_knee", G.servo_grad(hi), d6) - 91) < 0.1,
          f"{lo} {hi}")
    # Bauplan = gesten.py und servos_momo.json
    gp = os.path.join(HIER, "..", "..", "05_mockups", "quelle", "animation", "gesten.py")
    sj = os.path.join(HIER, "..", "inbetriebnahme", "servos_momo.json")
    if os.path.isfile(gp) and os.path.isfile(sj):
        spec = importlib.util.spec_from_file_location("gesten_t", gp); GE = importlib.util.module_from_spec(spec); spec.loader.exec_module(GE)
        sv = {s["name"]: s for s in json.load(open(sj, encoding="utf-8"))["servos"]}
        ab = [n for n, b in G.BAUPLAN.items() if tuple(GE.GRENZEN.get(n, ())) != (b[3], b[4]) or sv[n]["id"] != b[0] or tuple(sv[n]["grenzen_software_grad"]) != (b[3], b[4])]
        check("BAUPLAN gleich gesten.py GRENZEN und servos_momo.json (Grenzen und IDs)", ab == [], ab)
    else:
        print("  (gesten.py/servos_momo.json nicht gefunden, Abgleich übersprungen)")
    kopie = os.path.join(HIER, "..", "inbetriebnahme", "gelenke.py")
    if os.path.isfile(kopie):
        check("gelenke.py ist auf Pi-Seite (rueckenmark/) und Jetson-Seite (inbetriebnahme/) gleich (Quelle: rueckenmark/)",
              open(kopie, "rb").read() == open(os.path.join(HIER, "gelenke.py"), "rb").read(), "inbetriebnahme/gelenke.py weicht ab: aus rueckenmark/ kopieren")
    innen = [n for n, b in G.BAUPLAN.items() if not G.MODELL_GRAD[n][0] <= b[3] < b[4] <= G.MODELL_GRAD[n][1]]
    check("Bauplan liegt bei jedem Gelenk innerhalb des mechanischen Bereichs aus dem Modell", innen == [] and set(G.MODELL_GRAD) == set(G.BAUPLAN), innen)
    mx = os.path.join(HIER, "..", "zwilling", "ausgabe", "modell", "momo.xml")
    if os.path.isfile(mx):
        import re
        xml = open(mx, encoding="utf-8").read(); bereich = {}
        for t in re.findall(r"<joint\b[^>]*>", xml):
            nm, rg = re.search(r'name="([^"]+)"', t), re.search(r'range="([^"]+)"', t)
            if nm and rg: bereich[nm.group(1)] = tuple(round(math.degrees(float(v)), 3) for v in rg.group(1).split())
        ab = [n for n, g in G.MODELL_GRAD.items() if bereich.get(G.MODELL_NAME.get(n, n)) != tuple(float(x) for x in g)]
        check("MODELL_GRAD gleich den Gelenkbereichen in momo.xml", ab == [], {n: bereich.get(G.MODELL_NAME.get(n, n)) for n in ab})
    else:
        print("  (momo.xml nicht gefunden, Abgleich mit dem Modell übersprungen)")

    print("\nUngültige Zahlen (NaN, unendlich, Text) werden nie zu einem Ziel")
    gb, kl = G.begrenzen({"right_knee": math.nan, "left_knee": math.inf, "head_yaw": "x", "head_roll": 0.1}, G.grenzen_rad(None, G.RUECKENMARK))
    check("begrenzen: NaN, unendlich und Text fallen heraus (Gelenk behält sein altes Ziel), gültige Werte bleiben",
          set(gb) == {"head_roll"} and set(kl) == {"right_knee", "left_knee", "head_yaw"}, f"{gb} {kl}")
    bs = R.begrenze_schritt({"right_knee": 1.2, "left_knee": 1.3}, {"right_knee": math.nan, "left_knee": 1.31}, 0.05)
    check("begrenze_schritt: Gelenk ohne gültiges Ziel bleibt stehen, keines fällt aus dem Ziel", bs == {"right_knee": 1.2, "left_knee": 1.31}, bs)
    st2 = R.Steuerung(k)
    st2.befehl({"t": "cmd", "mode": "stand", "vx": 0.1}, 0.0); vorher_cmd = (st2.cmd_t, st2.geschw, st2.kopf)
    ev_nan = st2.befehl({"t": "cmd", "mode": "walk", "vx": math.nan}, 1.0)
    ev_inf = st2.befehl({"t": "cmd", "mode": "walk", "head": {"yaw": math.inf}}, 1.1)
    ev_txt = st2.befehl({"t": "cmd", "mode": "walk", "wz": "schnell"}, 1.2)
    ev_bool = st2.befehl({"t": "cmd", "mode": "walk", "vy": True}, 1.3)
    check("Befehl mit NaN/unendlich/Text/Wahrheitswert wird ganz verworfen (kein Herzschlag, kein Moduswechsel), einmal gemeldet",
          (st2.cmd_t, st2.geschw, st2.kopf) == vorher_cmd and st2.wunsch == "stand" and ev_nan and ev_nan[0]["name"] == "bad_value"
          and ev_inf == [] and ev_txt == [] and ev_bool == [], f"{st2.wunsch} {ev_nan} {ev_inf}")
    kb = R.kopf_begrenzen(math.nan, math.inf, -math.inf, math.nan)
    check("kopf_begrenzen: keine Zahl → Mitte (0°), nie an die Grenze", all(abs(v) < 1e-9 for v in kb), kb)

    print("\nRückenmark 1.1.0: ohne Kalibrierung kein Drehmoment")
    st = R.Steuerung(k); st.befehl({"t": "cmd", "mode": "stand"}, 0.0)
    m1, e1 = st.schritt(0.01, False, (0, 0, 0), 80, True, (False, "Knie links: noch offen"))
    m2, e2 = st.schritt(0.02, False, (0, 0, 0), 80, True, (False, "Knie links: noch offen"))
    m3, e3 = st.schritt(0.03, False, (0, 0, 0), 80, True, (True, None))
    check("Steuerung: „stand“ ohne Gelenk-Datei bleibt stromlos, meldet einmal not_calibrated mit Grund; eingerichtet steht er",
          (m1, m2, m3) == ("torque_off", "torque_off", "stand") and e1 == [{"t": "event", "name": "not_calibrated", "grund": "Knie links: noch offen"}]
          and e2 == [] and e3 == [], f"{(m1, m2, m3)} {e1} {e2}")
    hwi = Hwi(); hw = hardware(k, datei, hwi)
    hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), 0.0)
    check("Hardware: ohne Datei nur Abschalten, kein Ziel und keine Kraft (zweite Schranke)", all(e[0] == "aus" for e in hwi.io.log) and not hw.dreh and not hw.eingerichtet()[0], hwi.io.log[:3])

    print("\nEinschalten: Ist-Lage halten, dann langsam in die Stehpose, Versatz aus der Datei")
    roh = {n: math.degrees(v) + (4.0 if n == "right_knee" else 0.0) - 25.0 for n, v in INIT.items()}   # liegt 25° neben der Stehpose
    roh["head_yaw"] = 10.0
    G.speichern(datei, gueltig({"right_knee": 4.0}))
    hwi = Hwi(roh); hw = hardware(k, datei, hwi)
    ok_e = hw.eingerichtet()
    rueck = R.Rueckenmark(k, hw, R.Leitung(geraet=types.SimpleNamespace(in_waiting=0, read=lambda n: b"", write=lambda z: None)))
    t, ziele = 0.0, []
    hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), t)
    erstes = [e for e in hwi.io.log if e[0] == "ziel"][0]
    halten = all(abs(p - hwi.io.roh[i]) < 1e-9 for i, p in zip(erstes[1], erstes[2]))
    kp_wenig = [e for e in hwi.io.log if e[0] == "kp"][0][2] == [2] * 14
    vorher = {n: hwi.io.roh[IDS[n]] for n in IDS}
    while t < 6.0:
        t += 1.0 / k["takt_hz"]; hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), t); ziele.append(dict(hw.ziel))
    schritt_max = max(max(abs(b[n] - a[n]) for n in a) for a, b in zip(ziele, ziele[1:]))
    end_ok = all(abs(hw.ziel[n] - INIT[n]) < 1e-3 for n in INIT)
    knie_roh = hwi.io.ziel[IDS["right_knee"]]
    check("Gelenk-Datei gelesen und gültig", ok_e == (True, None), ok_e)
    check("Einschalten hält zuerst die Ist-Lage mit wenig Kraft (kein Sprung auf init_pos)", halten and kp_wenig, f"{halten} {kp_wenig}")
    check(f"…dann höchstens {k['einschalt_max_rad_s']} rad/s je Gelenk bis in die Stehpose, danach erst normales Tempo",
          schritt_max <= k["einschalt_max_rad_s"] / k["takt_hz"] + 1e-9 and end_ok and not hw.einschalt, f"{schritt_max} {end_ok} {hw.einschalt}")
    check("Der Versatz aus der Datei geht an den Servo (Knie rechts +4°)", abs(knie_roh - (INIT["right_knee"] + math.radians(4))) < 1e-6, knie_roh)
    hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), t + 0.02)

    print("\nGrenzen: jedes Ziel, auch das der Laufpolicy")
    d7 = gueltig(); d7["gelenke"]["right_knee"]["grenze_grad"] = [60, 85]; d7["stehpose_grad"]["right_knee"] = 79
    hw.anwenden("torque_off", (0, 0, 0), (0, 0, 0, 0), t + 0.1)
    G.speichern(datei, d7); os.utime(datei, (1, 1)); hw.gelenke_laden()
    zu_weit = hw._begrenzen({"right_knee": math.radians(95), "left_knee": math.radians(10), "head_yaw": math.radians(-80)})
    check("Begrenzen: Knie rechts auf die gemessene Grenze 85°, Knie links auf den Bauplan 55°, Kopf drehen auf −35°",
          abs(math.degrees(zu_weit["right_knee"]) - 85) < 1e-9 and abs(math.degrees(zu_weit["left_knee"]) - 55) < 1e-9
          and abs(math.degrees(zu_weit["head_yaw"]) + 35) < 1e-9, {n: round(math.degrees(v), 2) for n, v in zu_weit.items()})
    import numpy as np
    mb = types.ModuleType("mini_bdx_runtime"); ru = types.ModuleType("mini_bdx_runtime.rl_utils")
    ru.make_action_dict = lambda a, namen: dict(zip(namen, a))
    sys.modules["mini_bdx_runtime"], sys.modules["mini_bdx_runtime.rl_utils"] = mb, ru

    class RL:
        def get_obs(s): return np.zeros(3)

    class Pol:
        def infer(s, obs): return np.full(14, 10.0)          # will alles 2,5 rad weiter
    L = R.Laeufer(RL, hwi, object(), object(), Pol(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0, begrenzen=hw._begrenzen)
    dl = L.schritt([0.0] * 7)
    gr = G.grenzen_rad(d7, G.RUECKENMARK)
    raus = [n for n, v in dl.items() if not gr[n][0] - 1e-9 <= v <= gr[n][1] + 1e-9]
    check("Laufpolicy: Ziele außerhalb der Grenzen kommen nie am Servo an", raus == [] and abs(dl["right_knee"] - math.radians(85)) < 1e-9, raus)

    class PolNaN:
        def infer(s, obs): a = np.zeros(14); a[3] = np.nan; return a
    zahl_ziele = len([e for e in hwi.io.log if e[0] == "ziel"])
    L2 = R.Laeufer(RL, hwi, object(), object(), PolNaN(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0, begrenzen=hw._begrenzen)
    dn = L2.schritt([0.0] * 7)
    check("Laufpolicy liefert NaN: kein Ziel an die Servos, sie halten das letzte", dn is None and len([e for e in hwi.io.log if e[0] == "ziel"]) == zahl_ziele, dn)

    class PolKopf:
        def infer(s, obs): return np.full(14, 0.8)
    L3 = R.Laeufer(RL, hwi, object(), object(), PolKopf(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0,
                   max_rad_s=5.24, takt_hz=50, kopf_aktion_null=True)
    vorher = np.array(L3.rl.motor_targets, dtype=float)
    L3.schritt([0.0] * 7)
    sprung = np.abs(np.asarray(L3.rl.motor_targets) - vorher)
    check("Tempogrenze: Motorziel wandert je Takt höchstens 5,24/50 rad (wie im Training)", float(sprung.max()) <= 5.24 / 50 + 1e-12, float(sprung.max()))
    check("Momo-Policy: Kopf-Ausgänge 5–8 gehen als 0 in die letzte Aktion, Beine unverändert",
          np.all(L3.rl.last_action[5:9] == 0.0) and np.all(L3.rl.last_action[:5] == 0.8), list(L3.rl.last_action))
    L4 = R.Laeufer(RL, hwi, object(), object(), PolKopf(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0)
    L4.schritt([0.0] * 7)
    check("Ohne Einstellung wie bisher: Kopf-Ausgänge bleiben, keine Tempogrenze", np.all(L4.rl.last_action == 0.8), list(L4.rl.last_action))

    print("\nAktionsverlauf wie im Training (aktion_wie_training)")

    def verlauf(**mehr):
        """→ was die Policy in jedem Takt als letzte, vorletzte und drittletzte Aktion sieht. Takt i gibt i + 1 aus."""
        class RLv:
            def get_obs(s): gesehen.append(tuple(float(x[0]) for x in (s.last_action, s.last_last_action, s.last_last_last_action))); return np.zeros(6)

        class Zaehler:
            def infer(s, obs): s.n = getattr(s, "n", 0) + 1; return np.full(14, float(s.n))
        gesehen = []
        l = R.Laeufer(RLv, hwi, object(), object(), Zaehler(), types.SimpleNamespace(nb_steps_in_period=27), 0.0, 0.0, begrenzen=hw._begrenzen, **mehr)
        ziele = [l.rechnen([0.0] * 7) for _ in range(6)]
        return l, gesehen, ziele

    def training(takte):
        """Nachbau von joystick.py step: Aktion wirkt, Beobachtung, dann weiterschieben."""
        la = lla = llla = 0.0; aus = [(la, lla, llla)]
        for i in range(1, takte): aus.append((la, lla, llla)); la, lla, llla = float(i), la, lla
        return aus
    l_aus, g_aus, z_aus = verlauf()
    l_an, g_an, z_an = verlauf(aktion_wie_training=True)
    check("ab Werk: letzte Aktion sofort sichtbar, wie bisher", g_aus == [(0, 0, 0), (1, 0, 0), (2, 1, 0), (3, 2, 1), (4, 3, 2), (5, 4, 3)], g_aus)
    check("eingeschaltet: genau der Verlauf des Trainings, einen Takt älter", g_an == training(6) and g_an[1:] == g_aus[:-1], (g_an, training(6)))
    check("die Ziele an die Servos hängen nicht am Schalter", z_aus == z_an)
    l_an.zuruecksetzen()
    check("Zurücksetzen leert auch die wartende Aktion", not l_an.aktion_wartet.any() and not l_an.rl.last_action.any())
    l5 = R.Laeufer(RL, hwi, object(), object(), PolKopf(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0, kopf_aktion_null=True, aktion_wie_training=True)
    l5.schritt([0.0] * 7); l5.schritt([0.0] * 7)
    check("Kopf-Ausgänge gehen auch dann als 0 in den Verlauf", np.all(l5.rl.last_action[5:9] == 0.0) and np.all(l5.rl.last_action[:5] == 0.8), list(l5.rl.last_action))

    class PolDannNaN:
        def infer(s, obs): s.n = getattr(s, "n", 0) + 1; return np.full(14, 0.8 if s.n == 1 else np.nan)
    l6 = R.Laeufer(RL, hwi, object(), object(), PolDannNaN(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0, aktion_wie_training=True)
    l6.schritt([0.0] * 7); l6.schritt([0.0] * 7)
    check("Eine ungültige Ausgabe ändert den Verlauf nicht", not l6.rl.last_action.any() and np.all(l6.aktion_wartet == 0.8), list(l6.aktion_wartet))
    q_rm = open(os.path.join(HIER, "rueckenmark.py"), encoding="utf-8").read()
    check("Einstellung kommt aus rueckenmark.json, fehlt sie: aus", 'aktion_wie_training=k.get("aktion_wie_training", False)' in q_rm)

    print("\nLaufpolicy auf einem Kern (1.3.28)")
    ohne = types.SimpleNamespace(); check("Policy ohne ONNX-Sitzung bleibt, wie sie ist", R.policy_sparsam(ohne, "x") is ohne and not vars(ohne))
    try: import onnxruntime as ort
    except ImportError: print("  übersprungen: onnxruntime fehlt")
    else:
        netz = os.path.join(HIER, os.path.basename(R.lade_konfig(os.path.join(HIER, "rueckenmark.json"))["modell"]))
        alt = ort.InferenceSession(netz, providers=["CPUExecutionProvider"]); p = R.policy_sparsam(types.SimpleNamespace(ort_session=alt), netz)
        zufall = np.random.default_rng(1).normal(0, 1, (200, 101)).astype(np.float32); aus = lambda s: np.array([s.run(None, {"obs": x[None]})[0][0] for x in zufall])
        check("andere Sitzung, gleiche Aktionen", p.ort_session is not alt and p.ort_session.get_session_options().intra_op_num_threads == 1 and np.abs(aus(alt) - aus(p.ort_session)).max() < 1e-5,
              np.abs(aus(alt) - aus(p.ort_session)).max())
        p = R.policy_sparsam(types.SimpleNamespace(ort_session=alt), "/gibt/es/nicht.onnx"); check("lässt sich nicht laden: alte Sitzung bleibt", p.ort_session is alt)
    check("wird beim Laden benutzt", "policy_sparsam(OnnxInfer(" in q_rm)

    print("\nSchrittuhr ohne Fahrbefehl anhalten (phase_halten)")

    def uhr(befehle, versatz=0.0, pol=None, l=None, **mehr):
        """→ (Läufer, Phase nach jedem Takt, Phasenwerte in der Beobachtung)."""
        gesehen = []

        class RLu:
            def get_obs(s): gesehen.append(tuple(float(x) for x in s.imitation_phase)); return np.array([0, 0, 0, 0, 0, 9.81])
        if l is None: l = R.Laeufer(RLu, hwi, object(), object(), pol or Pol(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, versatz, begrenzen=hw._begrenzen, **mehr)
        phasen = []
        for b in befehle: l.rechnen(list(b) + [0.1, 0.1, 0.1, 0.1]); phasen.append(float(l.rl.imitation_i))
        return l, phasen, gesehen
    ruhe, vor, w13 = (0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (math.cos(13 / 27 * 2 * math.pi), math.sin(13 / 27 * 2 * math.pi))
    _, p, g = uhr([ruhe] * 60)
    check("ab Werk aus: Uhr läuft auch im Stehen, beginnt wie bisher", p == [float(i % 27) for i in range(1, 61)] and g[0] == (0.0, 0.0), p[:30])
    l, p, g = uhr([ruhe] * 60, phase_halten=13)
    check("an, ohne Fahrbefehl: läuft bis 13 und bleibt dort, auch in der Beobachtung", p[:13] == [float(i) for i in range(1, 14)] and set(p[12:]) == {13.0}
          and g[0] == (0.0, 0.0) and all(np.allclose(x, w13) for x in g[13:]), (p[:15], g[12:15]))
    _, p, _ = uhr([vor] * 5, l=l)
    check("Fahrbefehl: läuft ab 13 weiter", p == [14.0, 15.0, 16.0, 17.0, 18.0], p)
    _, p, _ = uhr([ruhe] * 40, l=l)
    check("Befehl wieder 0: läuft die Periode zu Ende bis 13 und bleibt dort", p[:22] == [float(i % 27) for i in range(19, 41)] and set(p[21:]) == {13.0}, p)
    l.zuruecksetzen(); _, p, _ = uhr([vor] * 3, l=l)
    check("Start mit Fahrbefehl: wie im Training ab 0", p == [1.0, 2.0, 3.0], p)
    _, p, _ = uhr([vor] * 40, phase_halten=13)
    check("mit Fahrbefehl hält sie bei 13 nicht an", p == [float(i % 27) for i in range(1, 41)], p)
    check("Drehen und Seitwärts sind auch Fahrbefehle, 0,01 noch nicht", uhr([ruhe] * 20 + [(0, 0, 0.05)], phase_halten=13)[1][-2:] == [13.0, 14.0]
          and uhr([ruhe] * 20 + [(0, -0.05, 0)], phase_halten=13)[1][-2:] == [13.0, 14.0] and uhr([(0.01, 0, 0)] * 20, phase_halten=13)[1][-2:] == [13.0, 13.0])
    _, p, _ = uhr([vor] * 3 + [ruhe] * 60, versatz=0.3, phase_halten=13)
    check("krumme Schrittweite trifft die Haltephase genau", p[-1] == 13.0 and max(p) <= 13.0, p)
    _, p, _ = uhr([ruhe] * 60, phase_halten=0)
    check("Haltephase 0 ist nicht dasselbe wie aus", set(p) == {0.0}, p)
    check("rueckenmark.json: ab Werk aus, der Wert kommt dort her", R.lade_konfig(os.path.join(HIER, "rueckenmark.json"))["phase_halten"] is None
          and "phase_halten=phase_halten(k)" in q_rm)
    check("Schalter im Dashboard: aus = keine Haltephase, an = 13, eine Zahl in rueckenmark.json geht vor", [R.phase_halten(x) for x in ({}, {"stand_ruhig": False}, {"stand_ruhig": True},
          {"phase_halten": 0, "stand_ruhig": True}, {"phase_halten": None, "stand_ruhig": True})] == [None, None, 13, 0, 13] and R.lade_konfig(os.path.join(HIER, "rueckenmark.json"))["stand_ruhig"] is False)

    print("\nGelenk-Datei nur bei stromlosen Servos neu lesen")
    hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), t + 0.2)
    G.speichern(datei, gueltig({"right_knee": 9.0})); os.utime(datei, (2, 2)); hw.gelenke_laden()
    beim_stehen = hw.gelenke["gelenke"]["right_knee"]["versatz_grad"]
    hw.anwenden("torque_off", (0, 0, 0), (0, 0, 0, 0), t + 0.3); hw.gelenke_laden()
    check("Neue Datei während er steht: erst nach torque_off übernommen", beim_stehen == 0.0 and hw.gelenke["gelenke"]["right_knee"]["versatz_grad"] == 9.0,
          f"{beim_stehen}")

    print("\nWerkstatt (Dashboard): wackeln, blockiert, speichern")
    hwi = Hwi(); os.remove(datei); hw = hardware(k, datei, hwi)
    a_lesen = hw.werkstatt({"op": "lesen"}, 0.0, "torque_off")[0]
    echt, weg, gefragt = hwi.io.read_present_position, {13}, []
    def lies(ids):
        gefragt.append(list(ids))
        if weg & set(ids): raise RuntimeError("Timeout")
        return echt(ids)
    hwi.io.read_present_position = lies; n_log = len(hwi.io.log)
    def erstes(t):
        try: hw.werkstatt({"op": "lesen"}, t, "torque_off"); return False
        except RuntimeError: return True
    check("Stummer Servo: der erste Fehler wird gemeldet", erstes(0.5))
    for i in range(16): a_s = hw.werkstatt({"op": "lesen"}, 1.0 + i * 0.25, "torque_off")[0]
    check("Ein stummer Servo: die 13 anderen liefern Winkel, der stumme wird genannt", a_s["ok"] and a_s["stumm"] == ["right_knee"] and len(a_s["servo_grad"]) == 13, a_s)
    check("Servos einzeln prüfen bewegt nichts und schaltet nichts ein", len(hwi.io.log) == n_log and not hwi.io.an, hwi.io.log[n_log:])
    gefragt.clear(); hw.werk = {"n": "left_knee"}; hw._werk_lesen(hwi, list(G.RUECKENMARK), 99.0); hw.werk = None
    check("Während sich ein Gelenk bewegt, wird kein stummer Servo gefragt", all(13 not in g for g in gefragt), gefragt)
    weg.clear()
    for i in range(3): a_s = hw.werkstatt({"op": "lesen"}, 100.0 + i * 4, "torque_off")[0]
    check("Servo wieder da: alle 14, nichts stumm", len(a_s["servo_grad"]) == 14 and a_s["stumm"] == [] and hw.werk_einzeln is None, a_s)
    weg.update(range(40)); erstes(200.0)
    for i in range(16): a_s = hw.werkstatt({"op": "lesen"}, 201.0 + i * 0.25, "torque_off")[0]
    check("Servo-Strom aus: alle 14 stumm", a_s["ok"] and len(a_s["stumm"]) >= 13 and not a_s["servo_grad"], a_s)
    del hwi.io.read_present_position; hw.werk_einzeln = None
    a_stand = hw.werkstatt({"op": "wackeln", "gelenk": "right_knee"}, 0.0, "stand")[0]
    a_w = hw.werkstatt({"op": "wackeln", "gelenk": "right_knee", "grad": 5, "tempo_grad_s": 10}, 0.0, "torque_off")[0]
    t, ant, maxi = 0.0, [], 0.0
    while not ant and t < 5:
        t += 0.02; ant = hw.werkstatt_takt(t); maxi = max(maxi, hwi.io.roh[13])
    check("lesen liefert die Rohwinkel aller 14 Servos", a_lesen["ok"] and len(a_lesen["servo_grad"]) == 14, a_lesen)
    check("Wackeln nur bei stromlosen Servos", not a_stand["ok"] and "stromlos" in a_stand["grund"], a_stand)
    check("Wackeln: ein Gelenk 5° hin und zurück mit 10°/s und wenig Kraft, danach wieder stromlos",
          a_w["ok"] and ant and ant[0]["ok"] and ant[0]["fertig"] and abs(math.degrees(maxi) - 5) < 0.3 and 13 not in hwi.io.an
          and hwi.io.kp[13] == k["werkstatt_kp"] and abs(t - 1.0) < 0.05, f"{a_w} {ant} {math.degrees(maxi)} {t}")
    hwi.io.folgt = False
    hw.werkstatt({"op": "wackeln", "gelenk": "left_knee", "grad": 8}, 10.0, "torque_off"); t, ant = 10.0, []
    while not ant and t < 15: t += 0.02; ant = hw.werkstatt_takt(t)
    check("Wackeln gegen einen Anschlag: bricht nach 0,3 s ab, Servo stromlos, Grund im Ergebnis",
          ant and not ant[0]["ok"] and "folgt nicht" in ant[0]["grund"] and 23 not in hwi.io.an and t - 10 < 1.0, f"{ant} {t}")
    hwi.io.folgt = True
    d8 = gueltig()
    for n in G.RUECKENMARK[:5]: hw.werkstatt({"op": "gelenk", "name": n, "werte": d8["gelenke"][n]}, 20.0, "torque_off")
    a_halb = hw.werkstatt({"op": "speichern", "stehpose_grad": d8["stehpose_grad"]}, 20.0, "torque_off")[0]
    for n in G.RUECKENMARK[5:]: hw.werkstatt({"op": "gelenk", "name": n, "werte": d8["gelenke"][n]}, 20.0, "torque_off")
    a_ganz = hw.werkstatt({"op": "speichern", "stehpose_grad": d8["stehpose_grad"]}, 20.0, "torque_off")[0]
    check("Speichern: unvollständig abgelehnt (mit Fehlern), vollständig geschrieben und sofort gültig",
          not a_halb["ok"] and a_halb["fehler"] and a_ganz["ok"] and os.path.isfile(datei) and hw.eingerichtet() == (True, None), f"{a_halb} {a_ganz}")


    print("\nWerkstatt: nie über den Bereich aus dem Modell, Probefahrt nur in der Grenze")
    hwi = Hwi({"right_knee": 72.0, "left_knee": 88.0}); hw = hardware(k, os.path.join(tmp, "fehlt.json"), hwi)
    a_flip = hw.werkstatt({"op": "wackeln", "gelenk": "right_knee", "grad": 6}, 0.0, "torque_off")[0]
    t, ant, mini = 0.0, [], 9.9
    while not ant and t < 5: t += 0.02; ant = hw.werkstatt_takt(t); mini = min(mini, hwi.io.roh[13])
    a_ende = hw.werkstatt({"op": "wackeln", "gelenk": "left_knee", "grad": 6}, 10.0, "torque_off")[0]
    a_nan = hw.werkstatt({"op": "wackeln", "gelenk": "head_yaw", "grad": math.nan}, 10.0, "torque_off")[0]
    check("Wackeln am Ende des Bereichs (unkalibriert, ±15° Reserve): dreht in die Gegenrichtung statt darüber",
          a_flip["ok"] and a_flip["grad"] == -6 and abs(math.degrees(mini) - 66) < 0.3 and ant and ant[0]["ok"], f"{a_flip} {math.degrees(mini)}")
    check("Wackeln ganz am Ende: abgelehnt, kein Strom auf dem Servo", not a_ende["ok"] and "Ende" in a_ende["grund"] and 23 not in hwi.io.an, a_ende)
    check("Wackeln mit NaN: abgelehnt", not a_nan["ok"] and "ungültig" in a_nan["grund"], a_nan)
    d9 = gueltig(); d9["gelenke"]["right_knee"]["grenze_grad"] = [60, 85]; d9["stehpose_grad"]["right_knee"] = 79
    G.speichern(datei, d9); hw = hardware(k, datei, hwi)
    hwi.io.roh[13] = math.radians(20)
    a_rein = hw.werkstatt({"op": "anfahren", "gelenk": "right_knee", "ziel_grad": 80}, 20.0, "torque_off")[0]
    hw.werk = None; hwi.io.an.discard(13)
    hwi.io.roh[13] = math.radians(G.ANSCHLAG_BAU["right_knee"][1] + 1)
    a_aus = hw.werkstatt({"op": "anfahren", "gelenk": "right_knee", "ziel_grad": 80}, 20.0, "torque_off")[0]
    hwi.io.roh[13] = math.radians(70)
    a_an = hw.werkstatt({"op": "anfahren", "gelenk": "right_knee", "ziel_grad": 200, "tempo_grad_s": 10}, 20.0, "torque_off")[0]
    t, ant, maxi = 20.0, [], 0.0
    while not ant and t < 30: t += 0.02; ant = hw.werkstatt_takt(t); maxi = max(maxi, hwi.io.roh[13])
    a_stand2 = hw.werkstatt({"op": "anfahren", "gelenk": "right_knee", "ziel_grad": 80}, 40.0, "stand")[0]
    a_nan2 = hw.werkstatt({"op": "anfahren", "gelenk": "right_knee", "ziel_grad": math.inf}, 40.0, "torque_off")[0]
    hw.werk_neu["left_knee"] = {"geprueft": {"richtung": True, "null": True, "grenzen": False}}
    hwi.io.roh[23] = math.radians(70)
    a_offen = hw.werkstatt({"op": "anfahren", "gelenk": "left_knee", "ziel_grad": 80}, 40.0, "torque_off")[0]
    check("Probefahrt: gestrecktes Knie (20°, außerhalb der Grenze, innerhalb der Anschläge) wird hineingeholt", a_rein["ok"] and a_rein["ziel_grad"] == 80, a_rein)
    check("Probefahrt: Gelenk hinter dem gemessenen Anschlag wird nicht angefahren", not a_aus["ok"] and "Anschlag" in a_aus["grund"], a_aus)
    check("Probefahrt: Ziel 200° wird auf die Grenze 85° geholt, fährt hin und zurück, Antwort heißt anfahren",
          a_an["ok"] and a_an["ziel_grad"] == 85 and abs(math.degrees(maxi) - 85) < 0.3 and ant and ant[0]["op"] == "anfahren"
          and ant[0]["fertig"] and abs(math.degrees(hwi.io.roh[13]) - 70) < 0.3 and 13 not in hwi.io.an, f"{a_an} {math.degrees(maxi)} {ant}")
    check("Probefahrt nur stromlos, nicht mit unendlichem Ziel, nicht mit offenem Schritt",
          not a_stand2["ok"] and not a_nan2["ok"] and not a_offen["ok"] and "noch offen" in a_offen["grund"], f"{a_stand2} {a_nan2} {a_offen}")

    print("\nSpiegel fürs Studio (gelenke_live.json)")
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "inbetriebnahme"))
    import gelenke_werkstatt as W

    class FalscheLeitung:
        def __init__(self): self.raus, self.zu = [], False
        def senden(self, m):
            if m.get("t") == "werkstatt" and m.get("op") == "lesen":
                self.raus.append({"t": "werkstatt", "op": "lesen", "ok": True, "servo_grad": {n: 1.5 for n in G.RUECKENMARK}})
        def lesen(self):
            r, self.raus = self.raus, []
            return r
        def schliessen(self): self.zu = True

    lt = tempfile.mkdtemp(); live = os.path.join(lt, "momo", "gelenke_live.json")
    ws = W.Werkstatt(ordner=lt, leitung_fabrik=FalscheLeitung, live=live)
    ws.starten(); zeilen = []; ende = time.time() + 1.6
    while time.time() < ende:
        try:
            with open(live, encoding="utf-8") as f: z = f.read()
            if z and (not zeilen or z != zeilen[-1]): zeilen.append(z)
        except OSError: pass
        time.sleep(0.02)
    rechte = oct(os.stat(live).st_mode & 0o777) if os.path.exists(live) else None
    d = json.loads(zeilen[-1]) if zeilen else {}
    ws.beenden()
    check("Spiegel: eine JSON-Zeile mit t und Gelenkgrad aller 14 Gelenke, etwa 4 Hz, lesbar für alle",
          zeilen and zeilen[-1].count("\n") == 1 and abs(d.get("t", 0) - time.time()) < 3 and len(d.get("gelenk", {})) == 14
          and 4 <= len(zeilen) <= 8 and rechte == "0o644", f"{len(zeilen)} {rechte} {zeilen[-1:]}")
    check("Spiegel: beim Schließen gelöscht, keine tmp-Datei liegen geblieben",
          not os.path.exists(live) and not os.path.exists(live + ".tmp"), os.listdir(os.path.dirname(live)))

    print("\nHals am Jetson (1.2.0, Entscheidung 05.12.2026): Rückenmark stellt nur die 10 Bein-Servos")
    kj = dict(k_datei, hals_am_jetson=True)
    check("rueckenmark.json: Hals am Jetson eingeschaltet (echter Aufbau 05.12.)", k_datei.get("hals_am_jetson") is True, k_datei.get("hals_am_jetson"))
    check("gelenke.py: BEINE = 10 Bein-Gelenke, HALS = Plätze 5–8 der Policy, Bus „hals“",
          len(G.BEINE) == 10 and G.RUECKENMARK[5:9] == G.HALS and all(G.BAUPLAN[n][1] == "hals" for n in G.HALS)
          and all(G.BAUPLAN[n][1] == "beine" for n in G.BEINE), f"{G.BEINE} {G.HALS}")
    dj = gueltig()
    for n in G.HALS: dj["gelenke"][n].update(richtung=None, geprueft={s: False for s in G.SCHRITTE})
    dj["stehpose_grad"] = {n: w for n, w in dj["stehpose_grad"].items() if n not in G.HALS}
    datei_j = os.path.join(tmp, "beine.json"); G.speichern(datei_j, dj)
    hwi = Hwi({"right_knee": 70.0}); hw = R.PiHardware(dict(kj, gelenke=datei_j)); hw.hwi_vorbereiten(hwi)
    hw.hwi, hw.init_orig = hwi, dict(hwi.init_pos)
    hw.versucht = {n: 1e18 for n in ("Servo-Bus", "Fußschalter", "STOP-Leitung", "Lagesensor BNO055", "Strommesser INA226", "Laufpolicy")}
    hw.gelenke_laden()
    check("Nur die 10 Bein-Gelenke müssen eingerichtet sein (Hals und Kopf richtet der Jetson ein)", hw.eingerichtet() == (True, None), hw.eingerichtet())
    check("Mit Hals am Rückenmark (Original) fehlt dieselbe Datei: Hals/Kopf nicht eingerichtet",
          any("Hals nicken" in f for f in G.pruefen(dj, G.RUECKENMARK)), G.pruefen(dj, G.RUECKENMARK)[:2])
    hwi.io.log.clear()
    hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), 100.0)
    ids_alle = {i for e in hwi.io.log for i in e[1]}
    check("Einschalten: Ist-Lage lesbar (14 Werte, Kopf aus der Meldung), Kraft und Ziele nur an die IDs 10–14 und 20–24",
          hw.dreh and ids_alle and not ids_alle & {30, 31, 32, 33} and ids_alle <= set(range(10, 15)) | set(range(20, 25)), f"{hw.dreh} {sorted(ids_alle)} {hw.fehler}")
    for i in range(1, 200): hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), 100.0 + i * 0.02)
    check("Einschalt-Rampe endet, obwohl der Kopf kein Servo am Pi ist", not hw.einschalt, hw.einschalt)
    hwi.io.log.clear(); hw.anwenden("torque_off", (0, 0, 0), (0, 0, 0, 0), 110.0)
    aus = [e for e in hwi.io.log if e[0] == "aus"]
    check("torque_off schaltet nur die Bein-Servos stromlos", aus and set(aus[0][1]) == {IDS[n] for n in G.BEINE}, aus)
    a_l = hw.werkstatt({"op": "lesen"}, 120.0, "torque_off")[0]
    a_wk = hw.werkstatt({"op": "wackeln", "gelenk": "head_yaw", "grad": 5}, 120.0, "torque_off")[0]
    a_an = hw.werkstatt({"op": "anfahren", "gelenk": "neck_pitch", "ziel_grad": 5}, 120.0, "torque_off")[0]
    check("Werkstatt: lesen nur die 10 Bein-Servos (mit Hinweis), Hals/Kopf wackeln und anfahren abgelehnt mit Grund",
          a_l["ok"] and len(a_l["servo_grad"]) == 10 and a_l["hals_am_jetson"] is True and a_l["temp"] and len(a_l["temp"]) == 10
          and not a_wk["ok"] and "Jetson" in a_wk["grund"] and not a_an["ok"] and "Jetson" in a_an["grund"], f"{a_l} {a_wk} {a_an}")
    check("Servo-Temperatur nur von den Bein-Servos", hw.servo_temp_max(1e6) == 30, hw.servo_temp_max(1e6))
    kj_ = hw.kopf_jetson
    e_gut = hw.kopf_melden({"t": "kopf", "ist": {"neck_pitch": 0.1, "head_pitch": -0.2, "head_yaw": 0.3, "head_roll": 9.0}}, 200.0)
    e_gut2 = hw.kopf_melden({"t": "kopf", "ist": {"neck_pitch": 0.12, "head_pitch": -0.2, "head_yaw": 0.3, "head_roll": 0.0}}, 200.1)
    e_nan = hw.kopf_melden({"t": "kopf", "ist": {"neck_pitch": math.nan, "head_pitch": 0, "head_yaw": 0, "head_roll": 0}}, 200.2)
    e_fehlt = hw.kopf_melden({"t": "kopf", "ist": {"neck_pitch": 0.0}}, 200.2)
    pos = hwi.io.read_present_position([IDS[n] for n in G.RUECKENMARK])
    vel = hw.hwi.io.read_present_velocity
    check("Kopf-Meldung: gültige Winkel gelten (auf den Bereich aus dem Modell begrenzt), NaN oder fehlende Werte werden ganz verworfen",
          e_gut == [] and e_gut2 == [] and abs(kj_.ist["neck_pitch"] - 0.12) < 1e-9 and e_nan and e_nan[0]["name"] == "bad_value" and e_fehlt
          and abs(kj_.ist["neck_pitch"] - 0.12) < 1e-9 and abs(kj_.geschw["neck_pitch"] - 0.2) < 1e-6, f"{kj_.ist} {kj_.geschw} {e_nan} {e_fehlt}")
    check("Bus für die Policy: 14 Werte, Kopf an den Plätzen 5–8 = gemeldete Stellung, Beine vom Bus",
          len(pos) == 14 and [round(p, 3) for p in pos[5:9]] == [0.12, -0.2, 0.3, 0.0] and pos[G.RUECKENMARK.index("right_knee")] == hwi.io.io.roh[13], pos)
    hwi.io.read_present_velocity = lambda ids: [0.5 for _ in ids]
    v_frisch = R.BeinIO(hwi.io, {IDS[n]: n for n in G.HALS}, kj_, uhr=lambda: 200.2).read_present_velocity([IDS[n] for n in G.RUECKENMARK])
    v_alt = R.BeinIO(hwi.io, {IDS[n]: n for n in G.HALS}, kj_, uhr=lambda: 205.0).read_present_velocity([IDS[n] for n in G.RUECKENMARK])
    check("Geschwindigkeit des Kopfes nur aus frischer Meldung, sonst 0 (Kopf hält die letzte Stellung); Beine vom Bus",
          abs(v_frisch[5] - 0.2) < 1e-6 and v_alt[5:9] == [0.0] * 4 and v_frisch[0] == 0.5 and v_alt[0] == 0.5, f"{v_frisch} {v_alt}")
    mb = types.ModuleType("mini_bdx_runtime"); ru = types.ModuleType("mini_bdx_runtime.rl_utils")
    ru.make_action_dict = lambda a, namen: {n: float(v) for n, v in zip(namen, a)}
    alt_mod = {n: sys.modules.get(n) for n in ("mini_bdx_runtime", "mini_bdx_runtime.rl_utils")}
    sys.modules["mini_bdx_runtime"], sys.modules["mini_bdx_runtime.rl_utils"] = mb, ru
    try:
        import numpy as np
        class RLj:
            def get_obs(s): s.gesehen = list(s.last_commands); return np.zeros(3)
        class PolNull:
            def infer(s, obs): return np.zeros(14)
        hw.laeufer = R.Laeufer(RLj, hw.hwi, object(), object(), PolNull(), types.SimpleNamespace(nb_steps_in_period=27), 0.25, 0.0, begrenzen=hw._begrenzen)
        hw.k = dict(hw.k, laufen_frei=True)
        for i in range(200): hw.anwenden("stand", (0, 0, 0), (0, 0, 0, 0), 250.0 + i * 0.02)
        hw.war = "walk"
        hwi.io.log.clear(); hw.anwenden("walk", (0.1, 0.0, 0.0), (0, 30, 20, 0), 300.0)
        gesehen = hw.laeufer.rl.gesehen
        ids_w = {i for e in hwi.io.log if e[0] == "ziel" for i in e[1]}
    finally:
        for n, m_ in alt_mod.items():
            if m_ is None: sys.modules.pop(n, None)
            else: sys.modules[n] = m_
    check("Laufen: Kopfbefehl an die Policy = gemeldete Kopfstellung (nicht der Kopf aus dem cmd), Ziele nur an die Bein-Servos",
          [round(x, 3) for x in gesehen[3:]] == [0.12, -0.2, 0.3, 0.0] and ids_w and not ids_w & {30, 31, 32, 33}, f"{gesehen} {sorted(ids_w)}")
    out_j = []
    gj = types.SimpleNamespace(in_waiting=0, read=lambda n: b"", write=lambda z: out_j.append(z))
    rmj = R.Rueckenmark(kj, hw, R.Leitung(geraet=gj))
    rmj.l.puffer = b'{"t":"kopf","ist":{"neck_pitch":0.05,"head_pitch":0,"head_yaw":-0.1,"head_roll":0}}\n'
    rmj.l.g = types.SimpleNamespace(in_waiting=0, read=lambda n: b"", write=lambda z: out_j.append(z))
    rmj.takt(400.0)
    check("Ablauf: Kopf-Meldung über die Leitung gilt, ohne als Herzschlag zu zählen",
          abs(hw.kopf_jetson.ist["head_yaw"] + 0.1) < 1e-9 and rmj.st.cmd_t is None, f"{hw.kopf_jetson.ist} {rmj.st.cmd_t}")
    q = open(os.path.join(HIER, "rueckenmark.py"), encoding="utf-8").read()
    check("Ablauf (Quelle): Meldung „kopf“ geht an kopf_melden und nicht an die Steuerung", 'if m.get("t") == "kopf":' in q and "kopf_melden" in q)

    umgedreht_am_bus(k)

    print("\nAblauf mit Attrappe wie bisher (ohne Gelenk-Prüfung)")
    out = []
    rm = R.Rueckenmark(k, R.Attrappe(), R.Leitung(geraet=types.SimpleNamespace(in_waiting=0, read=lambda n: b"", write=lambda z: out.append(z))))
    rm.l.g = types.SimpleNamespace(in_waiting=0, read=lambda n: b"", write=lambda z: out.append(z))
    rm.st.befehl({"t": "cmd", "mode": "stand"}, 0.0); rm.takt(0.01)
    check("Attrappe kennt keine Gelenk-Datei und steht wie bisher", rm.hw.modi[-1][0] == "stand", rm.hw.modi[-1:])

    print(f"\n{'ALLES GRÜN' if not FEHLER else str(len(FEHLER)) + ' FEHLGESCHLAGEN'}")
    return 1 if FEHLER else 0


if __name__ == "__main__":
    sys.exit(main())
