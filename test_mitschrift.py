#!/usr/bin/env python3
"""Mitschrift der Laufpolicy und Zurücklesen des Sensor-Abgleichs, ohne Hardware. Aufruf: python3 09_code/rueckenmark/test_mitschrift.py"""
import gc
import glob
import json
import math
import os
import sys
import tempfile
import time
import weakref

import numpy as np

import lage as L
import rueckenmark as R
import test_ausfall as A

check, Fall = A.check, A.Fall


def lauf(an=True, **mehr):
    """Stehen, dann Laufen mit frischem Ordner. → (Fall, Ordner)"""
    f = Fall(laufen=False, mitschrift=an, **mehr); f.hw.mitschrift.ordner = o = os.path.join(tempfile.mkdtemp(), "mitschriften")
    f.takte(5.0); f.mode = "walk"; f.takte(1.0)
    return f, o


def lesen(o, f):
    f.hw.mitschrift.warten(5)
    d = sorted(glob.glob(o + "/*.npz"))
    if not d: return None, None
    z = np.load(d[-1]); return z, json.loads(str(z["meta"]))


def inhalt():
    print("Mitschrift")
    check("ab Werk an", R.lade_konfig(os.path.join(A.HIER, "rueckenmark.json"))["mitschrift"] is True)
    f, o = lauf(an=False); f.mode = "stand"; f.takte(0.5); f.hw.mitschrift.warten(1)
    check("aus: kein Puffer, keine Datei", f.hw.mitschrift.puffer is None and not os.path.exists(o))
    f, o = lauf(); ab = len(f.pol.obs); ziele = []
    for _ in range(50): f.takte(0.02); ziele.append(dict(f.hw.ziel))
    check("während des Laufs wird nicht geschrieben", not os.path.exists(o) and f.hw.mitschrift.faden is None)
    n = f.hw.mitschrift.n; f.mode = "stand"; f.takte(0.1); z, m = lesen(o, f)
    check("nach dem Lauf genau eine Datei, jeder Takt eine Zeile", z is not None and len(glob.glob(o + "/*")) == 1 and len(z["t"]) == n == m["zeilen"], (n, m))
    obs = np.array(f.pol.obs[ab:ab + 50], dtype=np.float32)
    check("Eingang der Policy bitgleich mitgeschrieben", np.array_equal(z["obs"][-50:], obs), z["obs"].shape)
    check("Gelenk-Soll ist, was an die Servos ging", np.allclose(z["ziel"][-50:], [[d[g] for g in m["gelenke"]] for d in ziele], atol=1e-6))
    check("Gelenk-Ist, Lage, Zeiten da, stand 0", np.isfinite(z["ist"]).all() and np.isfinite(z["lage"]).all() and (np.diff(z["t"][-50:, :4], axis=1) >= 0).all()
          and (z["stand"][-50:] == 0).all(), z["t"][-1])
    check("Aktion ist die rohe Ausgabe, auch die des Kopfs", np.abs(z["aktion"][-50:, 5:9]).max() > 0.01)
    check("Angaben zum Lauf", m["fw"] == R.FW and m["danach"] == "stand" and m["abbruch"] is None and m["modell"].endswith(".onnx") and m["einstellungen"]["kp"] == 30, m)

    f, o = lauf(); f.takte(31.0); f.mode = "torque_off"; letzte = f.pol.obs[-1]; f.takte(0.1); z, m = lesen(o, f)
    check("langer Lauf: die letzten 30 s in richtiger Reihenfolge", len(z["t"]) == 1500 and m["takte"] > 1550 and (np.diff(z["t"][:, 0]) > 0).all()
          and np.array_equal(z["obs"][-1], np.asarray(letzte, dtype=np.float32)), m)
    f, o = lauf(); f.pol.f = A.wirf; f.takte(0.5); z, m = lesen(o, f)
    check("Policy fällt aus: letzte Zeile mit Eingang, stand 2, Grund dabei", z["stand"][-1] == 2 and np.isfinite(z["obs"][-1]).all() and np.isnan(z["ziel"][-1]).all() and "ORT" in m["abbruch"], m)
    f, o = lauf(); f.hw.imu.imu.euler = (0.0, 0.0, 80.0); f.takte(0.5); z, m = lesen(o, f)
    check("Sturz: gesichert, Servos stromlos", m["danach"] == "torque_off" and not f.sv.an and abs(z["lage"][-1][1]) > 1.3, (m["danach"], z["lage"][-1]))
    f, o = lauf(); f.hw.beenden()
    check("Programmende mitten im Lauf: stromlos und gesichert", not f.sv.an and len(glob.glob(o + "/*.npz")) == 1)


def stehen():
    print("Starre Stehpose und Angaben für den Zwilling")
    f, o = lauf(); f.mode = "stand"; f.takte(0.1); z, m = lesen(o, f); st = z["stand"]
    n = int((st == 3).sum())
    check("Stehen vor dem Lauf steht davor in derselben Datei", n > 100 and (st[:n] == 3).all() and (st[n:] == 0).all(), (n, len(st)))
    check("Soll und Ist da, Policy-Spalten leer", np.isfinite(z["ziel"][:n]).all() and np.isfinite(z["ist"][:n]).all() and np.isnan(z["obs"][:n]).all() and z["obs"].shape[1] == len(f.pol.obs[0]), z["obs"].shape)
    f.takte(2.0); f.mode = "torque_off"; f.takte(0.1); z, m = lesen(o, f)
    check("Stehen danach: eigene Datei beim Stromlosschalten", len(glob.glob(o + "/*.npz")) == 2 and (z["stand"] == 3).all() and m["danach"] == "torque_off", m["danach"])
    check("Grenzen, Versatz, Richtung je Beingelenk", all(g in m["grenzen_rad"] and g in m["versatz_rad"] and m["richtung"][g] in (1, -1) for g in R.G.BEINE) and {"md5_modell", "md5_polynom", "nb_steps_in_period"} <= set(m), m)
    a = Fall(laufen=False); a.takte(6); b = Fall(laufen=False, mitschrift=True); b.hw.mitschrift.ordner = tempfile.mkdtemp(); b.takte(6)
    check("Stehpose gleich mit und ohne", a.zeilen == b.zeilen)
    f = Fall(laufen=False, mitschrift=True); f.takte(5); n = f.hw.bus_fehler
    def stumm(*_a, **_k): raise OSError("stumm")
    f.hw.hwi.get_present_positions = stumm; w = f.takte(0.5)
    check("Lesefehler im Stand: Mitschrift aus, er steht weiter", w == "stand" and "Mitschrift" in f.hw.fehler and f.hw.bus_fehler == n and f.zeilen[-1][4], f.hw.fehler)


def stand_langsam():
    print("Langsames Lesen im Stand (1.3.27)")
    f, o = lauf(); f.mode = "stand"; f.takte(1.0); echt = f.hw.hwi.get_present_positions; plan, n = [], [0]
    def lesen_(*a, **k):
        n[0] += 1
        if plan and (d := plan.pop(0)): time.sleep(d)
        return echt(*a, **k)
    f.hw.hwi.get_present_positions = lesen_
    an = lambda: f.hw.k["mitschrift"] is True and "Mitschrift" not in f.hw.fehler
    def spiel(*dauer): plan[:] = dauer; v = f.hw.mitschrift.n; f.takte(0.02 * len(dauer)); return f.hw.mitschrift.n - v
    check("ein langsamer Takt: ausgelassen, Mitschrift bleibt an", spiel(0, 0.035, 0, 0) == 3 and an(), f.hw.fehler)
    check("vier hintereinander: noch an", spiel(*[0.035] * 4, 0) == 1 and an(), f.hw.fehler)
    check("der gute Takt setzt die Zählung zurück", spiel(*[0.035] * 4, 0) == 1 and an(), f.hw.fehler)
    spiel(*[0.035] * 5)
    check("fünf hintereinander: aus, mit Grund, er steht weiter", f.hw.k["mitschrift"] is False and "zu langsam" in f.hw.fehler.get("Mitschrift", "") and f.zeilen[-1][4]
          and "Mitschrift" in f.rm.gesundheit()["fehler"], f.hw.fehler)
    v = n[0]; f.takte(0.1); check("danach wird nicht mehr mitgelesen", n[0] == v)
    HIER_, R.HIER = R.HIER, tempfile.mkdtemp()
    try:
        f.hw.vorgabe = R.lade_konfig(os.path.join(A.HIER, "rueckenmark.json"))
        r = f.hw._einstellungen({"werte": {"mitschrift": True}}, "einstellungen_setzen", "stand", lambda ok, **x: dict(x, ok=ok))
    finally: R.HIER = HIER_
    check("Schalter wieder an: Meldung weg, schreibt wieder", r["ok"] and an() and spiel(0, 0) == 2, (r, f.hw.fehler))
    spiel(0.12); check("ein sehr langsames Lesen: sofort aus", f.hw.k["mitschrift"] is False)


def bus():
    print("Servoleitung neu öffnen")
    gc.collect(); gc.disable()
    try:
        for lauft in (False, True):
            f = Fall(laufen=lauft); f.takte(3.0); alt = weakref.ref(f.hw.hwi); f.hw.bus_verwerfen()
            check(f"verworfener Bus ist sofort frei ({'laufend' if lauft else 'stehend'})", alt() is None)
            f.takte(1.5); check("…und wieder offen", f.hw.hwi is not None)
    finally: gc.enable()
    f = Fall(laufen=False); f.takte(3.0); z = lambda: f.rm._zustand("stand", None, None, f.t, round)
    check("Zustand meldet die Leitung", z()["bus"] is True); f.hw.bus_verwerfen(); check("…und ihr Fehlen", z()["bus"] is False)
    check("fehlender Teil wird genannt", "Servo-Bus" in f.hw.laufen_fehlt())
    r = f.hw._einstellungen({}, "neustart", "torque_off", lambda ok, **x: dict(x, ok=ok)); check("Neustart geht ohne Bus, auch wenn die Servos noch als an gelten", f.hw.dreh and r["ok"], r)
    f = Fall(laufen=False); f.takte(3.0); r = f.hw._einstellungen({}, "neustart", "torque_off", lambda ok, **x: dict(x, ok=ok)); check("…mit Bus weiter erst nach dem Abschalten", not r["ok"])
    f.hw.laeufer.policy.beenden(); f.hw.laeufer = None; check("ohne Policy steht das da", "Laufpolicy" in f.hw.laufen_fehlt(), f.hw.laufen_fehlt())


def entlastet():
    print("Auskunft beim Laufen ohne Sensor und Servoleitung, fester Takt")
    f = Fall(laufen=False); a = lambda ok, **x: dict(x, ok=ok); f.takte(2.0)
    f.mode = "torque_off"; f.takte(0.2); vor = f.hw.werkstatt({"op": "lesen"}, f.t, "torque_off")[0]["servo_grad"]
    f.mode = "stand"; f.takte(4.0); f.mode = "walk"; f.takte(1.0)
    class Zu:
        def __getattr__(s, n): raise AssertionError("Zugriff auf den Sensor: " + n)
    echt, f.hw.imu.imu = f.hw.imu.imu, Zu(); f.hw.imu.last_imu_data = {"gyro": [0.1, 0.2, 0.3], "accelero": [1.0, 2.0, 9.0], "accelero_roh": [1.5, 2.0, 9.0]}
    r = f.hw._lage({"werte": 1}, "lage", "walk", a); f.hw.imu.imu = echt
    check("lage: aus dem letzten Messwert", r["ok"] and r["acc"] == [1.0, 2.0, 9.0] and r["acc_roh"][0] == 1.5 and r["gyro"] == [0.1, 0.2, 0.3] and len(r["euler"]) == 3, r)
    json.dumps(r); f.hw.imu.last_imu_data = None; check("…auch ohne Messwert keine Ausnahme", f.hw._lage({}, "lage", "walk", a)["acc"] == [None] * 3)
    gelesen = []
    echt = f.hw._werk_lesen; f.hw._werk_lesen = lambda *x: gelesen.append(1) or echt(*x)
    lauf_ = f.hw.werkstatt({"op": "lesen"}, f.t, "walk")[0]; nah = f.hw.werkstatt({"op": "lesen"}, f.t, "stand")[0]
    check("lesen: kein Zugriff, gleiche Winkel wie direkt gelesen", gelesen == [1] and set(lauf_["servo_grad"]) == set(nah["servo_grad"]) == set(vor)
          and max(abs(lauf_["servo_grad"][n] - nah["servo_grad"][n]) for n in vor) < 8, (gelesen, sorted(vor), lauf_, nah))
    f = Fall(laufen=False); beginn, dauer = [], iter([0.0] * 10 + [0.047] + [0.025] + [0.0] * 20)
    def takt(_):
        beginn.append(time.monotonic()); f.rm.st.modus = "walk"
        try: time.sleep(next(dauer))
        except StopIteration: raise KeyboardInterrupt
    f.rm.takt = takt
    try: f.rm.laufen()
    except KeyboardInterrupt: pass
    d = np.diff(beginn) * 1000; g = f.rm.gesundheit()
    check("nach einem zu langen Takt kein Nachholen", d[10] > 46 and d[11] > 24 and d[12:].min() > 12 and abs(np.median(d) - 20) < 1.5, np.round(d, 1))
    check("später Takt beim Laufen gezählt", 1 <= g["lauf_spaet"] <= int((d > 29).sum()) and g["lauf_takte"] >= 30, (g["lauf_spaet"], g["lauf_takte"]))


def nebenher():
    print("Strommesser, Schnittstelle und Temperatur halten den Takt nicht auf (1.3.22)")
    n = [0]
    def zaeh(): n[0] += 1; time.sleep(0.1 if n[0] > 1 else 0); return (12.0, float(n[0]))
    m = R.Nebenher(zaeh, 0.01, alt_s=0.5); t = time.monotonic()
    for _ in range(100): m.lesen()
    check("Lesen wartet nicht auf den Sensor", time.monotonic() - t < 0.02)
    ende = time.monotonic() + 3
    while m.lesen()[1] < 3 and time.monotonic() < ende: time.sleep(0.01)
    check("Werte laufen weiter", m.lesen()[1] >= 3)
    m.wert = (time.monotonic() - 9, (12.0, 1.0)); m.lies = lambda: 1 / 0
    try: m.lesen(); check("alter Wert: Fehler statt Zahl", False)
    except TimeoutError: check("alter Wert: Fehler statt Zahl", True)
    try: R.Nebenher(lambda: 1 / 0, 1); check("kein Sensor: Fehler beim Verbinden", False)
    except ZeroDivisionError: check("kein Sensor: Fehler beim Verbinden", True)
    raus, sys_serial = [], sys.modules.get("serial")
    class Port:
        in_waiting = 0
        def __init__(s, *a, **k): pass
        def write(s, z): time.sleep(0.1); raus.append(json.loads(z)["n"])
    sys.modules["serial"] = type("S", (), {"Serial": Port})
    try: l = R.Leitung("x")
    finally:
        if sys_serial is None: del sys.modules["serial"]
        else: sys.modules["serial"] = sys_serial
    t = time.monotonic()
    for i in range(5): l.senden({"t": "x", "n": i})
    d = time.monotonic() - t; ende = t + 5
    while len(raus) < 5 and time.monotonic() < ende: time.sleep(0.01)
    check("langsame Schnittstelle: Senden kehrt sofort zurück, Reihenfolge bleibt", d < 0.05 and raus == [0, 1, 2, 3, 4], (d, raus))
    for i in range(500): l.senden({"t": "x", "n": i})
    check("volle Warteschlange: verwerfen statt warten", l.raus.qsize() <= 200)
    f = Fall(laufen=False); f.takte(4.0); io, je = f.hw.hwi.io, []
    io.read_present_temperature = lambda ids: je.append(len(ids)) or [30 + i % 3 for i in ids]
    f.mode = "walk"; f.takte(1.0); je.clear(); f.takte(2.5)
    check("Temperatur beim Laufen: je Takt ein Servo, alle in gut 2 s", set(je) == {1} and len(je) >= 10 and set(f.hw.temps) == set(R.G.BEINE), (je, f.hw.temps))
    for i in range(10):
        f.takte(0.02); f.rm._takt_merken(0.045 if i == 3 else 0.02)
    g = f.rm.gesundheit()["takt_teile_ms"]
    check("Zeit je Abschnitt, spät und sonst getrennt", set(g) == {"spaet", "sonst"} and {"Akku", "Lage", "Beobachtung", "Policy", "Schreiben", "Zustand", "Warten"} <= set(g["spaet"]) and 44 < sum(g["spaet"].values()) < 46, g)
    json.dumps(f.rm.gesundheit())


def stoert_nicht():
    print("Die Mitschrift stört den Lauf nicht")
    a, _ = lauf(an=False); b, _ = lauf(); a.takte(1.0); b.takte(1.0)
    check("gleiche Ziele mit und ohne", [z[0] for z in a.zeilen] == [z[0] for z in b.zeilen] and len(a.pol.obs) == len(b.pol.obs), (len(a.pol.obs), len(b.pol.obs)))
    f, o = lauf()
    def kaputt(**_): raise MemoryError("voll")
    f.hw.mitschrift.zeile = kaputt; f.takte(1.0)
    check("Fehler beim Mitschreiben: gemeldet, er läuft weiter", f.rm.st.modus == "walk" and "Mitschrift" in f.hw.fehler and f.zeilen[-1][1] == 1 and not f.abbruch(), (f.hw.fehler, f.ev))
    f, o = lauf(); f.hw.mitschrift.ordner = "/dev/null/geht_nicht"; f.mode = "stand"; f.takte(0.1); f.hw.mitschrift.warten(5); f.mode = "walk"; w = f.takte(1.0)
    check("Karte voll oder gesperrt: er läuft wieder an", w == "walk", w)
    o = tempfile.mkdtemp(); m = R.Mitschrift(o, 50)
    for i in range(R.MITSCHRIFT_DATEIEN + 3): m.zeile(t=[float(i)] * 5); m.sichern({}); m.warten(5); time.sleep(0.002)
    check(f"höchstens {R.MITSCHRIFT_DATEIEN} Dateien, die ältesten gehen", len(os.listdir(o)) == R.MITSCHRIFT_DATEIEN
          and min(float(np.load(p)["t"][0, 0]) for p in glob.glob(o + "/*")) == 3.0, len(os.listdir(o)))


class Chip:
    """BNO055 mit Betriebsart und Registern. taub: so viele Schreibversuche gehen verloren."""
    def __init__(s, taub=0): s.reg, s.mode_, s.taub, s.lesefehler = {n: (0, 0, 0) for n in L.SCHLUESSEL}, 0x0C, taub, False
    mode = property(lambda s: s.mode_, lambda s, w: setattr(s, "mode_", w))
for _n in L.SCHLUESSEL:
    def _les(s, n=_n):
        if s.lesefehler: raise OSError("i2c")
        return s.reg[n]
    def _schr(s, w, n=_n):
        assert s.mode_ == 0, "nicht im Einstellmodus"
        if s.taub: s.taub -= 1
        else: s.reg[n] = w
    setattr(Chip, _n, property(_les, _schr))


def abgleich():
    print("Abgleich beim Start zurücklesen")
    w = {"offsets_accelerometer": (25, -22, -45), "offsets_gyroscope": (1, 0, 0), "offsets_magnetometer": (0, 0, 0)}
    c = Chip(); check("angekommen: keine Meldung", L.offsets_einspielen(c, w) is None and c.reg == w)
    c = Chip(taub=1); check("ein verlorener Schreibversuch: zweiter hilft", L.offsets_einspielen(c, w) is None and c.reg == w)
    f = L.offsets_einspielen(Chip(taub=99), w); check("kommt nie an: Meldung mit Ist und Soll", f and "[0, 0, 0] statt [25, -22, -45]" in f, f)
    c = Chip(); c.lesefehler = True; f = L.offsets_einspielen(c, w); check("Zurücklesen scheitert: Meldung statt Ausnahme", f and "nicht prüfbar" in f and c.reg == w, f)
    c = Chip(); L.offsets_einspielen(c, w); R.chip_misst(c); check("danach misst der Chip wieder", c.mode == R.NDOF)


def takt():
    """Echter 50-Hz-Takt, 24 s, jede halbe Sekunde im Wechsel mit und ohne Mitschrift, damit Schwankungen des Rechners beide gleich treffen.
    Dazwischen wird dreimal gesichert, während der Takt weiterläuft. Auf dem Mac, der Pi ist langsamer."""
    print("Takt mit und ohne Mitschrift")
    f, o = lauf(); dauer, abw, beim_sichern = {True: [], False: []}, {True: [], False: []}, []
    start = vor = time.perf_counter()
    for n in range(1200):
        an = f.hw.k["mitschrift"] = n // 25 % 2 == 0
        if n in (300, 600, 900): f.hw._mitschrift_ende("walk")
        t = time.perf_counter(); f.takte(0.02); d = 1000 * (time.perf_counter() - t)
        dauer[an].append(d)
        if n: abw[an].append(abs(1000 * (t - vor) - 20))
        if n % 300 < 10 and n >= 300: beim_sichern.append(d)
        vor = t; time.sleep(max(0, start + (n + 1) * 0.02 - time.perf_counter()))
    f.hw.mitschrift.warten(5)
    for an in (False, True):
        print(f"        {'mit ' if an else 'ohne'}: Rechenzeit Mitte {np.median(dauer[an]):.3f}, 99 % {np.percentile(dauer[an], 99):.3f}, größte {max(dauer[an]):.3f} ms;"
              f" Abweichung vom Takt 99 % {np.percentile(abw[an], 99):.2f}, größte {max(abw[an]):.2f} ms")
    print(f"        während des Schreibens: größte Rechenzeit {max(beim_sichern):.3f} ms")
    check("Mitschrift kostet in der Mitte unter 0,2 ms je Takt", np.median(dauer[True]) - np.median(dauer[False]) < 0.2)
    check("Schreiben der Datei hält keinen Takt auf", len(glob.glob(o + "/*.npz")) == 3 and max(beim_sichern) < 10, beim_sichern)


if __name__ == "__main__":
    for t in (inhalt, stehen, stand_langsam, bus, entlastet, nebenher, stoert_nicht, abgleich, takt): t()
    print(f"\n{'ALLES GRÜN' if not A.FEHLER else str(len(A.FEHLER)) + ' FEHLGESCHLAGEN'}")
    sys.exit(bool(A.FEHLER))
