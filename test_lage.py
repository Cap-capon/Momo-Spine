#!/usr/bin/env python3
"""Prüft den Lagesensor-Teil des Rückenmarks (1.3.0) ohne Hardware: Werkstatt-Befehle lage*, Kalibrierdatei im Format der
Runtime, eigene Einstellungen über rueckenmark.json. Aufruf: python3 test_lage.py"""
import json
import os
import pickle
import sys
import tempfile
import types

HIER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HIER)
import eigene_einstellungen as E   # noqa: E402
import lage as L                   # noqa: E402
import rueckenmark as R            # noqa: E402

FEHLER = []


def check(name, ok, info=""):
    print(("  ok    " if ok else "  FEHLT ") + name + ("" if ok else f"\n        {info}"))
    if not ok: FEHLER.append(name)


class Chip:
    def __init__(self):
        self.calibration_status = (3, 3, 3, 3)
        self.offsets_accelerometer, self.offsets_gyroscope, self.offsets_magnetometer = (-12, 30, -5), (1, -2, 0), (200, -150, 80)
        self.axis_remap = (0, 2, 1, 1, 0, 0)
        self.euler = (90.0, 1.5, -2.0)


class Imu:
    def __init__(self): self.imu = Chip()
    def get_data(self): return {"gyro": [0.01, -0.02, 0.0], "accelero": [0.1, -0.2, 9.79]}


def main():
    tmp = tempfile.mkdtemp()
    k = dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False)
    k["imu_kalibrierung"] = os.path.join(tmp, L.DATEI)
    R.HIER = tmp                                   # momo_einstellungen.json landet im Testordner
    hw = R.PiHardware(k)
    werk = lambda m, modus="torque_off": hw.werkstatt(m, 0.0, modus)[0]

    print("Ohne Sensor")
    r = werk({"t": "werkstatt", "op": "lage"})
    check("ohne BNO055: klare Absage statt Absturz", r["ok"] is False and "Lagesensor fehlt" in r["grund"], r)

    hw.imu = Imu()
    print("Lesen")
    r = werk({"op": "lage"}, "stand")
    check("Lesen geht auch, wenn Momo steht", r["ok"] and r["acc"] == [0.1, -0.2, 9.79] and r["kalib"] == [3, 3, 3, 3], r)
    check("Lesen meldet: noch keine Kalibrierdatei", r["datei"] is False and r["datei_stand"] is None, r)
    check("Lesen nennt die Einbaulage im Chip", r["achsen"] == [0, 2, 1, 1, 0, 0], r)

    print("Kalibrieren")
    for op in ("lage_kalib_speichern", "lage_kalib_laden", "lage_achsen"):
        r = werk({"op": op}, "stand")
        check(f"{op} nur bei stromlosen Servos", r["ok"] is False and "stromlos" in r["grund"], r)
    hw.dreh = True
    r = werk({"op": "lage_kalib_speichern"})
    check("Speichern abgelehnt, solange Drehmoment an ist", r["ok"] is False, r); hw.dreh = False
    hw.imu.imu.calibration_status = (2, 3, 1, 0)
    r = werk({"op": "lage_kalib_speichern"})
    check("Speichern abgelehnt, solange die Beschleunigung nicht 3 zeigt", r["ok"] is False and r["kalib"] == [2, 3, 1, 0], r)
    check("dabei keine Datei geschrieben", not os.path.exists(k["imu_kalibrierung"]))
    hw.imu.imu.calibration_status = (3, 3, 3, 3)
    r = werk({"op": "lage_kalib_speichern"})
    check("Speichern bei 3/3/3 schreibt die Werte zurück", r["ok"] and r["werte"]["offsets_magnetometer"] == [200, -150, 80], r)
    with open(k["imu_kalibrierung"], "rb") as f: d = pickle.load(f)
    check("Datei im Format von calibrate_imu.py (drei Schlüssel, je drei ganze Zahlen)",
          set(d) == set(L.SCHLUESSEL) and d["offsets_accelerometer"] == (-12, 30, -5), d)
    check("Lesen sieht jetzt die Datei", werk({"op": "lage"})["datei"] is True)

    r = werk({"op": "lage_kalib_laden", "werte": {"offsets_accelerometer": [1, 2], "offsets_gyroscope": [0, 0, 0], "offsets_magnetometer": [0, 0, 0]}})
    check("Zurückspielen prüft die Werte", r["ok"] is False, r)
    r = werk({"op": "lage_kalib_laden", "werte": {"offsets_accelerometer": [1, 2, True], "offsets_gyroscope": [0, 0, 0], "offsets_magnetometer": [0, 0, 0]}})
    check("Zurückspielen lehnt Wahrheitswerte ab", r["ok"] is False, r)
    neu = {"offsets_accelerometer": [5, 6, 7], "offsets_gyroscope": [-1, 0, 1], "offsets_magnetometer": [40000, 0, 0]}
    check("Zurückspielen lehnt Werte außerhalb int16 ab", werk({"op": "lage_kalib_laden", "werte": neu})["ok"] is False)
    neu["offsets_magnetometer"] = [9, 8, 7]
    r = werk({"op": "lage_kalib_laden", "werte": neu})
    check("Zurückspielen schreibt Chip und Datei", r["ok"] and hw.imu.imu.offsets_gyroscope == (-1, 0, 1)
          and L.datei_lesen(k["imu_kalibrierung"])[0]["offsets_magnetometer"] == (9, 8, 7), r)

    print("Selbst sichern")
    n = k["imu_kalibrierung"]; os.utime(n, (1, 1)); hw.imu.imu.offsets_gyroscope = (3, 3, 3)
    hw.imu.imu.calibration_status = (0, 3, 2, 0)
    check("Beschleunigung noch nicht fertig: nichts gesichert", not any(hw.kalib_merken(t, "torque_off") for t in range(100, 200)))
    hw.imu.imu.calibration_status = (0, 3, 3, 0)
    check("Momo steht unter Strom: nichts gesichert", not any(hw.kalib_merken(t, "stand") for t in range(200, 300)))
    check("fertig und stromlos: einmal gesichert, ohne Kompass", sum(bool(hw.kalib_merken(t, "torque_off")) for t in range(300, 400)) == 1
          and L.datei_lesen(n)[0]["offsets_gyroscope"] == (3, 3, 3))
    hw.kalib_gemerkt = False; check("am selben Tag nicht noch einmal", not any(hw.kalib_merken(t, "torque_off") for t in range(400, 500)))
    check("Werte für die Kopie nur auf Anfrage", "werte" not in werk({"op": "lage"}) and werk({"op": "lage", "werte": 1})["werte"]["offsets_gyroscope"])

    print("Einbaulage")
    for falsch in ([0, 0, 1, 0, 0, 0], [0, 1, 2, 2, 0, 0], [0, 1, 2], "x", [0, 1, 2, False, 0, 0]):
        r = werk({"op": "lage_achsen", "achsen": falsch})
        check(f"Einbaulage {falsch!r} abgelehnt", r["ok"] is False, r)
    r = werk({"op": "lage_achsen", "achsen": [1, 0, 2, 0, 1, 0]})
    check("gültige Einbaulage geht in den Chip", r["ok"] and hw.imu.imu.axis_remap == (1, 0, 2, 0, 1, 0), r)
    ueber, fehler = E.laden(os.path.join(tmp, E.DATEI))
    check("und in momo_einstellungen.json", ueber == {"bno055_achsen": [1, 0, 2, 0, 1, 0]} and not fehler, (ueber, fehler))
    k2 = E.anwenden(dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False), ueber)
    check("die eigene Einstellung liegt über rueckenmark.json", k2["bno055_achsen"] == [1, 0, 2, 0, 1, 0] and k2["takt_hz"] == k["takt_hz"])

    print("Nullabgleich")
    import math
    schief = [-0.64, -0.43, 10.02]
    check("nur bei stromlosen Servos", werk({"op": "lage_null", "acc": schief}, "stand")["ok"] is False)
    for falsch in (None, [0, 0, 0], [1, 2], [0, 0, float("nan")], [True, 0, 9.8], [3.0, 0, 9.0], [0, 0, -9.8]):
        check(f"{falsch!r} abgelehnt", werk({"op": "lage_null", "acc": falsch})["ok"] is False)
    r = werk({"op": "lage_null", "acc": schief}); m = hw.imu.null
    g = L.drehen(m, schief)
    check("gemessene Schräglage wird genau 0, Betrag bleibt", r["ok"] and abs(g[0]) < 1e-3 and abs(g[1]) < 1e-3 and abs(g[2] - math.hypot(*schief)) < 1e-3, (r, g))
    check("reine Drehung: rechte Winkel, kein Spiegeln", all(abs(sum(m[i][n] * m[j][n] for n in range(3)) - (i == j)) < 1e-9 for i in range(3) for j in range(3))
          and m[0][0] > 0.98 and m[1][1] > 0.98 and m[2][2] > 0.98, m)
    check("steht in den eigenen Einstellungen, Einbaulage bleibt", set(E.laden(os.path.join(tmp, E.DATEI))[0]) == {"bno055_achsen", "lage_null"})
    check("Lesen meldet ihn", werk({"op": "lage"})["null"] == r["null"])
    check("gilt nach dem Neustart", E.anwenden(k, E.laden(os.path.join(tmp, E.DATEI))[0])["lage_null"] == r["null"])
    check("ohne Abgleich bleiben die Werte gleich", L.drehen(None, [1, 2, 3]) == (1, 2, 3))
    check("zurücknehmen", werk({"op": "lage_null", "aus": True})["ok"] and hw.imu.null is None and "lage_null" not in E.laden(os.path.join(tmp, E.DATEI))[0])
    werk({"op": "lage_null", "acc": schief}); werk({"op": "lage_achsen", "achsen": [1, 0, 2, 0, 1, 0]})
    check("neue Einbaulage löscht ihn", hw.imu.null is None and not hw.k["lage_null"] and set(E.laden(os.path.join(tmp, E.DATEI))[0]) == {"bno055_achsen"})

    print("Eigene Einstellungen laden")
    p = os.path.join(tmp, "kaputt.json")
    with open(p, "w") as f: json.dump({"_hinweis": "x", "bno055_achsen": [9, 9, 9, 0, 0, 0], "modell": "x.onnx", "laufen_frei": True}, f)
    ueber, fehler = E.laden(p)
    check("ungültige oder nicht freigegebene Schlüssel werden übergangen und gemeldet", ueber == {"laufen_frei": True} and len(fehler) == 2, (ueber, fehler))
    check("Laufen freigeben ist ein Dashboard-Schalter (17.12.), ab Werk aus", E.SCHEMA["laufen_frei"]["art"] == "schalter" and dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False)["laufen_frei"] is False)
    with open(p, "w") as f: f.write("{kaputt")
    ueber, fehler = E.laden(p)
    check("kaputte Datei: nichts übernommen, Fehler gemeldet", ueber == {} and fehler, fehler)
    check("fehlende Datei: nichts, kein Fehler", E.laden(os.path.join(tmp, "gibtsnicht.json")) == ({}, []))

    einstellungen(tmp)
    steuerung()
    paket()
    herzschlag_auslauf()
    akku_auslauf()

    print("\n" + ("ALLES GRÜN" if not FEHLER else f"{len(FEHLER)} FEHLT: " + "; ".join(FEHLER)))
    sys.exit(1 if FEHLER else 0)


def einstellungen(tmp):
    print("Einstellungen fürs Laufen")
    import shutil
    shutil.copy(os.path.join(HIER, "rueckenmark.json"), tmp)        # R.HIER zeigt auf den Testordner
    k = dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False)
    hw = R.PiHardware(k)
    werk = lambda m, modus="torque_off": hw.werkstatt(dict(m, t="werkstatt"), 0.0, modus)[0]
    r = werk({"op": "einstellungen"}, "walk")
    check("Lesen geht auch beim Laufen", r["ok"] and set(r["schema"]) == set(E.SCHEMA), r.get("grund"))
    check("Vorgabe aus rueckenmark.json", r["vorgabe"]["geschw_grenzen.vx"] == [-0.15, 0.15] and r["vorgabe"]["stick_glaetten"] == 1.0, r["vorgabe"])
    check("Setzen nur bei stromlosen Servos", werk({"op": "einstellungen_setzen", "werte": {"herzschlag_s": 0.6}}, "stand")["ok"] is False)
    check("Neustart nur bei stromlosen Servos", werk({"op": "neustart"}, "stand")["ok"] is False and hw.neustart_bei is None)
    for falsch, warum in (({"laufen_frei": "ja"}, "Laufen freigeben nur als ja/nein"), ({"modell": "x.onnx"}, "Modell nie im Dashboard"),
                          ({"herzschlag_s": 5}, "Herzschlag über der Grenze"), ({"max_motor_rad_s": None}, "Tempogrenze lässt sich nicht abschalten"),
                          ({"max_motor_rad_s": 7.0}, "Tempogrenze fest wie trainiert"), ({"kp": 22}, "kp fest"), ({"kd": 1}, "kd fest"),
                          ({"action_scale": 0.3}, "action_scale fest"), ({"filter_hz": 10}, "Filter fest"), ({"phase_versatz": 0.1}, "Phase fest"),
                          ({"geschw_grenzen.vy": [-0.2, 0.2]}, "vy über dem trainierten ±0,11"),
                          ({"geschw_grenzen.vx": [0.05, 0.2]}, "Tempo-Bereich ohne 0"), ({"aufrecht_grad": 40, "sturz_grad": 30}, "aufrecht ≥ Sturz"),
                          ({"geschw_grenzen.vx": [-0.15, 0.2]}, "vx über 0,15")):
        r = werk({"op": "einstellungen_setzen", "werte": falsch})
        check(f"abgelehnt: {warum}", r["ok"] is False, r)
    check("nach Ablehnungen keine Datei", not os.path.exists(os.path.join(tmp, E.DATEI)) or E.laden(os.path.join(tmp, E.DATEI))[0].keys() <= {"bno055_achsen"})
    r = werk({"op": "einstellungen_setzen", "werte": {"herzschlag_s": 0.7, "stick_glaetten": 0.2, "geschw_grenzen.vx": [-0.1, 0.1]}})
    check("gültige Werte gespeichert", r["ok"] and r["eigen"]["herzschlag_s"] == 0.7, r)
    k2 = E.anwenden(dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False), E.laden(os.path.join(tmp, E.DATEI))[0])
    check("wirksam nach Neustart: Herzschlag, glätten, Tempo vor/zurück, Rest unverändert",
          k2["herzschlag_s"] == 0.7 and k2["stick_glaetten"] == 0.2 and k2["geschw_grenzen"]["vx"] == [-0.1, 0.1] and k2["geschw_grenzen"]["vy"] == [-0.04, 0.04] and k2["kp"] == 30)
    r = werk({"op": "einstellungen"}, "stand")
    check("Lesen meldet: Neustart nötig", r["neu_starten"] is True and r["eigen"]["herzschlag_s"] == 0.7, r)
    r = werk({"op": "einstellungen_setzen", "werte": {"herzschlag_s": {"vorgabe": True}}})
    check("zurück auf Vorgabe löscht nur diesen Schlüssel", r["ok"] and "herzschlag_s" not in r["eigen"] and r["eigen"]["stick_glaetten"] == 0.2, r)
    hand = os.path.join(tempfile.mkdtemp(), E.DATEI)
    with open(hand, "w") as f: json.dump({"kp": 40, "max_motor_rad_s": 7.0, "herzschlag_s": 0.8}, f)
    w, fe = E.laden(hand)
    check("von Hand eingetragene feste Werte gelten nicht", w == {"herzschlag_s": 0.8} and len(fe) == 2, (w, fe))
    print("Schutzschalter gelten sofort (1.3.20)")
    hw.neustart_bei = None
    datei = os.path.join(tmp, E.DATEI)
    vorher = E.laden(datei)[0]; R.EIGEN["werte"] = dict(vorher)
    r = werk({"op": "einstellungen_setzen", "werte": {"hochgehoben_halt": True, "stop_leitung": False, "laufen_frei": True}}, "stand")
    check("im Stehen gesetzt, gilt ohne Neustart", r["ok"] and r["neu_starten"] is False and hw.neustart_bei is None
          and hw.k["hochgehoben_halt"] is True and hw.k["stop_leitung"] is False and hw.k["laufen_frei"] is True, r)
    check("Policy noch nicht geladen: wird gemeldet", r["policy_fehlt"] is True, r)
    g = E.laden(datei)[0]
    check("gespeichert, die übrigen Werte bleiben", g["hochgehoben_halt"] is True and g["stick_glaetten"] == 0.2, g)
    check("Steuerung nutzt dieselben Werte", R.Steuerung(hw.k).k is hw.k)
    check("beim Laufen abgelehnt", werk({"op": "einstellungen_setzen", "werte": {"stop_leitung": True}}, "walk")["ok"] is False and hw.k["stop_leitung"] is False)
    check("gemischt mit anderen Werten: nur stromlos", werk({"op": "einstellungen_setzen", "werte": {"stop_leitung": True, "herzschlag_s": 0.6}}, "stand")["ok"] is False)
    r = werk({"op": "einstellungen_setzen", "werte": {"hochgehoben_halt": {"vorgabe": True}, "stop_leitung": {"vorgabe": True}, "laufen_frei": {"vorgabe": True}}}, "stand")
    check("zurück auf Vorgabe wirkt auch sofort", r["ok"] and hw.k["hochgehoben_halt"] is False and hw.k["stop_leitung"] is True and hw.k["laufen_frei"] is False
          and E.laden(datei)[0] == vorher, (r, hw.k["stop_leitung"]))
    check("Lesen nennt die Sofort-Schalter", werk({"op": "einstellungen"}, "walk")["sofort"] == list(E.SOFORT))
    R.EIGEN["werte"] = {}
    check("Neustart wird vorgemerkt", werk({"op": "neustart"})["ok"] and hw.neustart_bei is not None)

    out = []
    rm = R.Rueckenmark(k, hw, R.Leitung(geraet=types.SimpleNamespace(in_waiting=0, read=lambda n: b"", write=lambda z: out.append(z))))
    hw.verbinden = lambda j: None; hw.neustart_bei = 0.0
    try: rm.takt(1.0); ende = False
    except SystemExit: ende = True
    check("Rückenmark beendet sich stromlos für den Neustart", ende)
    rm.st.modus = "stand"; hw.neustart_bei = 0.0
    try: rm.takt(2.0); ende = False
    except SystemExit: ende = True
    check("…aber nie, solange Drehmoment an ist", not ende or rm.st.modus == "torque_off")

    print("Zustand (Takt, Busfehler, Temperaturen)")
    rm.takte.extend([0.02] * 200 + [0.035, 0.02])
    hw.temps, hw.bus_fehler = {"right_knee": 41, "left_knee": 39}, 2
    out.clear(); rm.l.lesen = lambda: [{"t": "werkstatt", "op": "gesundheit"}]
    try: rm.takt(3.0)
    except SystemExit: pass
    g = [json.loads(z) for z in b"".join(out).split(b"\n") if z and b'"gesundheit"' in z]
    check("Antwort auf gesundheit", len(g) == 1, out[:3])
    check("gesundheit nennt das Paket: nur stehen? (Teststufen 17.12.2026)", len(g) == 1 and isinstance(g[0].get("nur_stehen"), bool) and g[0]["modell"].endswith(".onnx"), g[:1])
    g = g[0] if g else {}
    check("Takt Ist ≈ 50 Hz, größte Abweichung 15 ms, ein verspäteter Takt",
          g.get("takt_soll_hz") == 50 and 49 < g.get("takt_ist_hz", 0) < 50.1 and g.get("abweichung_ms") == 15.0 and g.get("verspaetet") == 1, g)
    check("Temperatur je Bein-Servo und Busfehler", g.get("temp") == {"right_knee": 41, "left_knee": 39} and g.get("bus_fehler") == 2, g)


def steuerung():
    print("Fahrbefehl glätten, Anfahrrampe, hochgehoben")
    k = ohne_sicherheit()
    st = R.Steuerung(k)
    st.befehl({"t": "cmd", "mode": "walk", "vx": 0.15}, 0.0)
    check("ohne Rampe und Glättung: Befehl gilt sofort", st.geschw[0] == 0.15, st.geschw)
    st = R.Steuerung(dict(k, policy_nur_stehen=True))
    st.befehl({"t": "cmd", "mode": "walk", "vx": 0.15, "vy": 0.1, "wz": 0.8}, 0.0)
    check("Policy nur fürs Stehen (gleich53, 17.12.2026): Fahrbefehl zählt als 0, Modus walk bleibt", st.geschw == (0.0, 0.0, 0.0) and st.wunsch == "walk", st.geschw)
    k = dict(k, stick_glaetten=0.2)
    st = R.Steuerung(k); st.schritt(0.0, False, None, 80, True)
    st.befehl({"t": "cmd", "mode": "walk", "vx": 0.15}, 0.0)
    check("glätten: nicht sofort", st.geschw[0] == 0.0, st.geschw)
    st.schritt(0.02, False, None, 80, True)
    check("glätten: erster Takt 20 % des Wegs", abs(st.geschw[0] - 0.03) < 1e-9, st.geschw)
    for i in range(40): st.schritt(0.04 + i * 0.02, False, None, 80, True)
    check("glätten: kommt an", abs(st.geschw[0] - 0.15) < 1e-3, st.geschw)
    k = dict(dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False), anfahr_rampe={"vx": 0.5, "vy": 0, "wz": 0})
    st = R.Steuerung(k); st.schritt(0.0, False, None, 80, True)
    st.befehl({"t": "cmd", "mode": "walk", "vx": 0.15}, 0.0)
    st.schritt(0.02, False, None, 80, True)
    check("Rampe 0,5 m/s²: nach einem Takt 0,01 m/s", abs(st.geschw[0] - 0.01) < 1e-9, st.geschw)
    st.befehl({"t": "cmd", "mode": "walk", "vx": 0.15, "wz": 0.8}, 0.02); st.schritt(0.04, False, None, 80, True)
    check("Rampe nur auf vx: Drehen sofort", st.geschw[2] == 0.8, st.geschw)

    k = dict(dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False), laufen_frei=True, hochgehoben_halt=True, hochgehoben_s=0.5)
    st = R.Steuerung(k)
    t = 0.0
    def takt(mode, fuesse, dt=0.1):
        nonlocal t
        t += dt; st.befehl({"t": "cmd", "mode": mode}, t)
        return st.schritt(t, False, (0.0, 0.0, 0.0), 80, True, None, fuesse)
    takt("stand", [1, 1])
    w, _ = takt("walk", [1, 1])
    check("am Boden: läuft", w == "walk", w)
    w, _ = takt("walk", [0, 0], 0.3)
    check("kurz beide Füße frei (Schritt): läuft weiter", w == "walk", w)
    ev = []
    for _ in range(6): w, e = takt("walk", [0, 0], 0.1); ev += e
    check("hochgehoben: hört auf zu laufen und meldet es", w == "stand" and any(x.get("name") == "picked_up" for x in ev), (w, ev))
    w, _ = takt("walk", [1, 1])
    check("wieder abgesetzt, Knüppel noch vorn: läuft NICHT von selbst los", w == "stand", w)
    takt("stand", [1, 1]); w, _ = takt("walk", [1, 1])
    check("erst nach bewusstem Stehen-Befehl wieder laufen", w == "walk", w)
    k["hochgehoben_halt"] = False; st = R.Steuerung(k); t = 0.0
    takt("stand", [0, 0])
    for _ in range(10): w, _ = takt("walk", [0, 0])
    check("Vorgabe aus: aufgebockt läuft er weiter (Prüfstand)", w == "walk", w)


def ohne_sicherheit():
    """rueckenmark.json ohne Auslauf und Rampe: jede Prüfung schaltet nur ein, was sie braucht."""
    return dict(dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False), herzschlag_auslauf_s=0, akku_auslauf_s=0, anfahr_rampe={"vx": 0, "vy": 0, "wz": 0})


def paket():
    print("Paket in rueckenmark.json")
    k = dict(R.lade_konfig(os.path.join(HIER, "rueckenmark.json")), policy_nur_stehen=False)
    soll = {"herzschlag_auslauf_s": 2.0, "akku_auslauf_s": 2.0, "anfahr_rampe": {"vx": 0.3, "vy": 0.3, "wz": 2.0}, "lage_weg_stromlos_s": None, "kopf_aktion_null": True,
            "max_motor_rad_s": 5.24}
    check("Auslauf, Rampe, Kopf-Ausgänge und Tempogrenze wie entschieden", all(k[n] == w for n, w in soll.items()), {n: k[n] for n in soll})
    check("Aktionsverlauf wie im Training: gehört zum Lauf-Paket knie31l, nicht im Dashboard", k["aktion_wie_training"] is True and "aktion_wie_training" not in E.SCHEMA, k.get("aktion_wie_training"))
    roh = R.lade_konfig(os.path.join(HIER, "rueckenmark.json"))
    check("Lauf-Paket: Gehen erlaubt, Laufen bleibt gesperrt, seitwärts höchstens 0,04", roh["policy_nur_stehen"] is False and roh["laufen_frei"] is False and roh["geschw_grenzen"]["vy"] == [-0.04, 0.04], roh["geschw_grenzen"])
    check("die Policy aus „modell“ liegt im Ordner", os.path.exists(os.path.join(HIER, os.path.basename(k["modell"]))), k["modell"])


def herzschlag_auslauf():
    print("Funkabriss beim Laufen: Auslauf mit Fahrbefehl 0 (herzschlag_auslauf_s)")
    vorgabe = ohne_sicherheit()
    check("nicht im Dashboard einstellbar", E.pruefen("herzschlag_auslauf_s", 2.0)[0] is None and "herzschlag_auslauf_s" not in E.SCHEMA)
    gerade, kipp = (0.0, 0.0, 0.0), (0.0, 1.2, 0.0)

    class Fahrt:
        """Läuft 0,2 s mit vx 0,14, danach kommt kein Befehl mehr (letzter bei t = 0,2 s)."""
        def __init__(s, auslauf=2.0, mode="walk", **mehr):
            s.st = R.Steuerung(dict(vorgabe, laufen_frei=True, herzschlag_auslauf_s=auslauf, **mehr)); s.t, s.ev, s.log = 0.0, [], []
            for _ in range(10):
                s.t += 0.02; s.befehl(mode); s.takt()
        def befehl(s, mode, vx=0.14): s.st.befehl({"t": "cmd", "mode": mode, "vx": vx, "wz": 0.5}, s.t)
        def takt(s, stop=False, lage=gerade, akku=80, moeglich=True, ein=None, fuesse=None, laeuft=None):
            w, e = s.st.schritt(s.t, stop, lage, akku, moeglich, ein, fuesse, laeuft)
            s.ev += [dict(x, zeit=round(s.t, 2)) for x in e]; s.log.append((round(s.t, 2), w, s.st.geschw)); return w
        def still(s, sekunden, **a):
            for _ in range(round(sekunden / 0.02)): s.t += 0.02; w = s.takt(**a)
            return w
        def namen(s): return [x["name"] for x in s.ev]

    f = Fahrt(auslauf=0); f.still(3.0)
    erst = next(z for z, w, _ in f.log if w != "walk")
    check("0: nach 0,5 s sofort Stehen und Sperre, nur heartbeat_lost (wie bisher)",
          0.70 <= erst <= 0.74 and all(w == "stand" for z, w, _ in f.log if z >= erst) and f.st.sperre == "herzschlag" and f.namen() == ["heartbeat_lost"], (erst, f.ev))
    f2 = Fahrt(); f2.st.k.pop("herzschlag_auslauf_s"); f2.still(3.0)
    check("Schlüssel fehlt (ältere rueckenmark.json): wie 0", [(z, w) for z, w, _ in f2.log] == [(z, w) for z, w, _ in f.log] and f2.namen() == f.namen(), f2.ev)
    for unsinn in ("2", float("nan"), -1, True, None):
        f3 = Fahrt(auslauf=unsinn); f3.still(1.0)
        check(f"ungültiger Wert {unsinn!r}: wie 0", f3.log[-1][1] == "stand" and f3.namen() == ["heartbeat_lost"], f3.ev)
    f = Fahrt(auslauf=60); f.still(5.0)
    check("zu großer Wert: höchstens 3 s Auslauf", 3.70 <= next(z for z, w, _ in f.log if w != "walk") <= 3.76, f.ev)

    f = Fahrt(); f.still(3.5)
    lost = next(x["zeit"] for x in f.ev if x["name"] == "heartbeat_lost"); ende = next(z for z, w, _ in f.log if w != "walk")
    check("2 s: läuft nach heartbeat_lost 2 s weiter, dann Stehen und Sperre", abs(ende - lost - 2.0) < 0.03 and f.log[-1][1] == "stand" and f.st.sperre == "herzschlag", (lost, ende, f.st.sperre))
    check("2 s: Fahrbefehl vorher unverändert, im Auslauf ab dem ersten Takt 0",
          all(g == (0.14, 0.0, 0.5) for z, _, g in f.log if z < lost) and all(g == (0.0, 0.0, 0.0) for z, _, g in f.log if z >= lost), f.log[30:40])
    check("2 s: je ein heartbeat_lost und heartbeat_auslauf_ende (nicht abgebrochen)",
          f.namen() == ["heartbeat_lost", "heartbeat_auslauf_ende"] and f.ev[1]["abgebrochen"] is False and f.ev[1]["zeit"] == ende, f.ev)
    f.befehl("walk"); w1 = f.takt(); f.befehl("stand"); f.takt(); f.befehl("walk"); w2 = f.takt()
    check("danach läuft er erst nach einem anderen Befehl als walk wieder", (w1, w2) == ("stand", "walk"), (w1, w2))

    for mehr in ({"anfahr_rampe": {"vx": 0.05, "vy": 0, "wz": 0.1}}, {"stick_glaetten": 0.05}):
        f = Fahrt(**mehr); f.still(3.0); lost = next(x["zeit"] for x in f.ev if x["name"] == "heartbeat_lost")
        check(f"flache Rampe/Glättung {mehr}: Fahrbefehl trotzdem ab dem Erkennungstakt 0",
              any(g[0] > 0 for z, _, g in f.log if z < lost) and all(g == (0.0, 0.0, 0.0) for z, _, g in f.log if z >= lost), f.log[-1])
    f = Fahrt(); f.still(0.5); f.t += 1.5; w = f.takt(); f.still(0.44); w1 = f.log[-1][1]; w2 = f.still(0.1)
    check("hängender Takt 1,5 s bei der Erkennung: Ende bleibt 2,5 s nach dem letzten Befehl", (w, w1, w2) == ("walk", "walk", "stand"), (w, w1, w2, f.ev))
    f = Fahrt(); f.t += 4.0; w = f.takt()
    check("Takt hing länger als der Auslauf: sofort Stehen und Sperre", w == "stand" and f.st.sperre == "herzschlag" and f.namen() == ["heartbeat_lost"], (w, f.ev))

    def im_auslauf(**mehr):
        x = Fahrt(**mehr); assert x.still(1.0) == "walk" and x.st.auslauf_bis is not None; x.t += 0.02; return x
    f = im_auslauf(); w = f.takt(stop=True)
    check("STOP-Leitung im Auslauf: sofort Stehen, Sperre stop", w == "stand" and f.st.sperre == "stop" and "stop_reflex" in f.namen() and f.ev[-1].get("abgebrochen") is True, (w, f.st.sperre, f.ev))
    f = im_auslauf(); w0 = f.still(0.16, lage=kipp); w = f.still(0.06, lage=kipp)
    check("Sturz im Auslauf: nach sturz_halte_s stromlos wie beim Laufen", (w0, w) == ("walk", "torque_off") and f.st.sperre == "sturz" and "fall" in f.namen(), (w0, w, f.ev))
    f = im_auslauf(); w = f.takt(akku=9)
    check("Akku leer im Auslauf: sofort Stehen", w == "stand" and f.st.sperre == "herzschlag", (w, f.st.sperre, f.ev))
    f = im_auslauf(); w = f.takt(moeglich=False); w1 = f.still(0.5); f.befehl("walk"); w2 = f.takt()
    check("Policy/IMU/Bus weg im Auslauf: sofort Stehen; sind sie wieder da, läuft er nicht von selbst weiter",
          (w, w1, w2) == ("stand", "stand", "stand") and f.st.sperre == "ausfall", (w, w1, w2, f.ev))
    f = im_auslauf(); w = f.takt(ein=(False, "Datei fehlt"))
    check("Gelenke nicht eingerichtet im Auslauf: sofort stromlos", w == "torque_off", (w, f.ev))
    f = im_auslauf(hochgehoben_halt=True); w = f.still(0.6, fuesse=[0, 0])
    check("hochgehoben im Auslauf: Stehen und Sperre", w == "stand" and f.st.sperre == "hochgehoben" and "picked_up" in f.namen(), (w, f.st.sperre, f.ev))

    f = im_auslauf(); f.befehl("walk", vx=0.1); w = f.takt(); g = f.st.geschw; f.still(0.3); f.befehl("walk", vx=0.1); f.still(0.42); w1 = f.log[-1][1]
    f.still(0.9); w2 = f.log[-1][1]; f.befehl("walk"); w3 = f.takt(); f.befehl("stand"); f.takt(); f.befehl("walk"); w4 = f.takt()
    check("walk im Auslauf: Fahrbefehl bleibt 0, Auslauf endet trotzdem, Sperre; frei erst nach stand",
          (w, g, w1, w2, w3, w4) == ("walk", (0.0, 0.0, 0.0), "walk", "stand", "stand", "walk"), (w, g, w1, w2, w3, w4, f.ev))
    f = Fahrt(); laufzeit = 0
    for _ in range(10):
        f.befehl("walk"); n = len(f.log); f.still(2.3); laufzeit += sum(w == "walk" for _, w, _ in f.log[n:])
    check("flatternder Funk, ein walk alle 2,3 s: läuft einmal aus, danach gesperrt", laufzeit * 0.02 <= 2.5 and f.st.sperre == "herzschlag", laufzeit * 0.02)
    f = Fahrt(); f.still(0.4); w = [f.still(0.02, laeuft=False) for _ in range(20)]
    check("Policy läuft beim Ausfall noch nicht (Einschalten): kein Auslauf, sofort Stehen und Sperre",
          w[-1] == "stand" and "heartbeat_auslauf_ende" not in f.namen() and f.st.sperre == "herzschlag", (w, f.ev))
    f = im_auslauf(); w = f.takt(laeuft=False)
    check("Policy stellt im Auslauf nicht mehr: sofort Stehen und Sperre", w == "stand" and f.st.sperre == "herzschlag" and f.ev[-1].get("abgebrochen") is True, (w, f.ev))
    f = im_auslauf(); f.befehl("stand"); w = f.takt(); f.befehl("walk"); w1 = f.takt()
    check("stand kommt im Auslauf zurück: sofort Stehen, danach frei", (w, w1) == ("stand", "walk") and f.st.sperre is None, (w, w1, f.ev))
    f = im_auslauf(); f.st.befehl({"t": "cmd", "mode": "walk", "vx": float("nan")}, f.t); w = f.still(1.5)
    check("ungültiger Befehl im Auslauf zählt nicht als Herzschlag", w == "stand" and f.st.sperre == "herzschlag", (w, f.ev))
    f = Fahrt(mode="stand"); w = f.still(3.0)
    check("Ausfall im Stand: steht weiter, keine Sperre, kein Auslauf (unverändert)", w == "stand" and f.st.sperre is None and f.namen() == ["heartbeat_lost"], f.ev)


def akku_auslauf():
    print("Akku leer beim Laufen: Auslauf mit Fahrbefehl 0 (akku_auslauf_s)")
    vorgabe = ohne_sicherheit()
    check("nicht im Dashboard einstellbar", E.pruefen("akku_auslauf_s", 2.0)[0] is None and "akku_auslauf_s" not in E.SCHEMA)

    class Fahrt:
        """Läuft 0,2 s mit vollem Akku. fahr(): der Jetson schickt weiter walk, solange funk an ist."""
        def __init__(s, auslauf=2.0, **mehr):
            s.st = R.Steuerung(dict(vorgabe, laufen_frei=True, akku_auslauf_s=auslauf, **mehr)); s.t, s.ev, s.log = 0.0, [], []
            s.fahr(0.2, akku=80)
        def fahr(s, sekunden=0.02, akku=9, funk=True, mode="walk", stop=False, lage=(0.0, 0.0, 0.0), moeglich=True, fuesse=None, laeuft=None, ausfall=None, ein=None):
            for _ in range(round(sekunden / 0.02)):
                s.t += 0.02
                if funk: s.st.befehl({"t": "cmd", "mode": mode, "vx": 0.14, "wz": 0.5}, s.t)
                w, e = s.st.schritt(s.t, stop, lage, akku, moeglich, ein, fuesse, laeuft, ausfall)
                s.ev += [dict(x, zeit=round(s.t, 2)) for x in e]; s.log.append((round(s.t, 2), w, s.st.geschw))
            return w
        def namen(s): return [x["name"] for x in s.ev]

    f = Fahrt(auslauf=0); w = f.fahr()
    check("0: sofort Stehen ohne Sperre, nur walk_unavailable (wie bisher)", w == "stand" and f.st.sperre is None and f.namen() == ["walk_unavailable"], (w, f.ev))
    f = Fahrt(); f.st.k.pop("akku_auslauf_s"); w = f.fahr()
    check("Schlüssel fehlt: wie 0", w == "stand" and f.st.sperre is None and f.namen() == ["walk_unavailable"], (w, f.ev))
    for unsinn in ("2", float("nan"), -1, True, None):
        f = Fahrt(auslauf=unsinn); check(f"ungültiger Wert {unsinn!r}: wie 0", f.fahr() == "stand" and f.namen() == ["walk_unavailable"], f.ev)
    f = Fahrt(auslauf=60); f.fahr(5.0)
    check("zu großer Wert: höchstens 3 s Auslauf", 3.2 <= next(z for z, w, _ in f.log if w != "walk") <= 3.26, f.ev)

    f = Fahrt(); f.fahr(3.0); ende = next(z for z, w, _ in f.log if w != "walk")
    check("2 s: läuft trotz weiterer walk-Befehle mit Fahrbefehl 0 aus, dann Stehen und Sperre akku",
          abs(ende - 2.22) < 0.03 and all(g == (0.0, 0.0, 0.0) for z, _, g in f.log if 0.2 < z <= ende) and f.log[-1][1] == "stand" and f.st.sperre == "akku", (ende, f.st.sperre, f.log[10:13]))
    check("2 s: erst walk_abgebrochen mit Grund, am Ende akku_auslauf_ende (nicht abgebrochen)",
          f.namen()[:2] == ["walk_abgebrochen", "akku_auslauf_ende"] and "Akku" in f.ev[0]["grund"] and f.ev[1]["abgebrochen"] is False and f.namen().count("akku_auslauf_ende") == 1, f.ev)
    w = f.fahr(1.0, akku=80); f.fahr(mode="stand", akku=80); w1 = f.fahr(akku=80)
    check("Akkuwert erholt sich: läuft nicht von selbst weiter, erst nach einem anderen Befehl", (w, w1) == ("stand", "walk"), (w, w1))
    f = Fahrt(); f.fahr(3.0); f.fahr(mode="stand"); n = len(f.ev); w = f.fahr(0.5)
    check("Akku weiter leer: nach stand kein neues Anlaufen, kein zweiter Auslauf", w == "stand" and [x["name"] for x in f.ev[n:]] == ["walk_unavailable"], (w, f.ev[n:]))
    f = Fahrt(); f.fahr(0.5); w = f.fahr(1.0, akku=80); w1 = f.fahr(0.8, akku=80)
    check("Akkuwert schwankt um die Grenze: der Auslauf endet trotzdem", (w, w1) == ("walk", "stand") and f.st.sperre == "akku", (w, w1))

    f = Fahrt(); w = f.fahr(stop=True)
    check("STOP zugleich mit leerem Akku: sofort Stehen", w == "stand" and f.st.sperre == "stop" and "akku_auslauf_ende" not in f.namen(), (w, f.ev))
    f = Fahrt(); f.fahr(0.4); w = f.fahr(stop=True)
    check("STOP im Auslauf: sofort Stehen, Sperre stop", w == "stand" and f.st.sperre == "stop" and f.ev[-1].get("abgebrochen") is True, (w, f.ev))
    f = Fahrt(hochgehoben_halt=True); f.fahr(0.6, akku=80, fuesse=[0, 0]); w0 = f.log[-1][1]
    g = Fahrt(hochgehoben_halt=True); g.fahr(0.4); g.fahr(0.54, fuesse=[0, 0]); w = g.log[-1][1]
    check("hochgehoben: hält sofort an, auch im Auslauf", (w0, w) == ("stand", "stand") and f.st.sperre == g.st.sperre == "hochgehoben", (w0, w, f.ev, g.ev))
    f = Fahrt(); f.fahr(0.4); w = f.fahr(0.24, lage=(0.0, 1.2, 0.0))
    check("Sturz im Auslauf: stromlos", w == "torque_off" and f.st.sperre == "sturz", (w, f.ev))
    f = Fahrt(); w = f.fahr(ausfall="Policy antwortet nicht")
    check("Policy-Ausfall zugleich mit leerem Akku: sofort Stehen, Sperre ausfall", w == "stand" and f.st.sperre == "ausfall", (w, f.ev))
    f = Fahrt(); f.fahr(0.4); w = f.fahr(moeglich=False)
    check("Lagesensor, Policy oder Bus weg im Auslauf: sofort Stehen", w == "stand" and f.st.sperre == "ausfall", (w, f.ev))
    f = Fahrt(); w = f.fahr(laeuft=False)
    check("Policy läuft noch nicht (Einschalten): kein Auslauf", w == "stand" and "akku_auslauf_ende" not in f.namen(), (w, f.ev))
    f = Fahrt(); f.fahr(0.4); w = f.fahr(mode="stand")
    check("stand im Auslauf: sofort Stehen", w == "stand" and f.st.auslauf_bis is None, (w, f.ev))
    f = Fahrt(); f.fahr(0.4); w = f.fahr(mode="torque_off")
    check("torque_off im Auslauf: sofort stromlos", w == "torque_off" and f.st.auslauf_bis is None, (w, f.ev))
    f = Fahrt()
    for _ in range(5):
        f.fahr(0.5); f.st.befehl({"t": "cmd", "mode": "stand"}, f.t)      # kommt im selben Takt wie das nächste walk an
    check("stand und walk im selben Takt: kein neuer Auslauf", f.log[-1][1] == "stand" and f.namen().count("walk_abgebrochen") == 1, f.ev)
    f.fahr(0.1, mode="stand", akku=80); f.fahr(0.2, akku=80); f.fahr(0.5); n = f.namen().count("walk_abgebrochen")
    check("nächster Lauf mit vollem Akku: läuft bei leerem wieder aus", f.log[-1][1] == "walk" and n == 2, f.ev)
    for grenze in (None, "10", float("nan")):
        f = Fahrt(akku=dict(vorgabe["akku"], laufen_ab_prozent=grenze)); w = f.log[-1][1]; w1 = f.fahr(mode="stand", akku=80); w2 = f.fahr(mode="torque_off", akku=80)
        check(f"ungültige Akkugrenze {grenze!r}: kein Laufen, stand und torque_off gehen", (w, w1, w2) == ("stand", "stand", "torque_off"), (w, w1, w2))
    f = Fahrt(); f.fahr(0.4); w = f.fahr(ein=(False, "Datei fehlt"))
    check("Gelenke nicht eingerichtet im Auslauf: stromlos", w == "torque_off", (w, f.ev))

    f = Fahrt(herzschlag_auslauf_s=2.0); f.fahr(0.4); f.fahr(3.0, funk=False); ende = next(z for z, w, _ in f.log if w != "walk")
    check("Funk reißt im Akku-Auslauf ab: Ende unverändert, kein zweiter Auslauf", abs(ende - 2.22) < 0.03 and f.namen().count("akku_auslauf_ende") == 1
          and "heartbeat_auslauf_ende" not in f.namen() and f.st.sperre == "akku", (ende, f.ev))
    f = Fahrt(herzschlag_auslauf_s=2.0); f.fahr(1.0, akku=80, funk=False); f.fahr(3.0, funk=False); ende = next(z for z, w, _ in f.log if w != "walk")
    check("Akku wird im Funk-Auslauf leer: läuft bis zu dessen Ende, nicht länger", 2.68 <= ende <= 2.74 and f.namen() == ["heartbeat_lost", "heartbeat_auslauf_ende"], (ende, f.ev))
    f = Fahrt(); f.fahr(0.6, akku=80, funk=False); w = f.log[-1][1]
    check("Funk weg ohne Funk-Auslauf: sofort Stehen wie bisher", w == "stand" and f.st.sperre == "herzschlag", (w, f.ev))


if __name__ == "__main__":
    main()
