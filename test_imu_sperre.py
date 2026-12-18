#!/usr/bin/env python3
"""Stillstand am Lagesensor: Lese-Faden und Haupt-Faden teilen sich den Bus. Runtime-Imu, Bus-Sperre und Umstellen des
Chips sind nachgebaut wie Open_Duck_Mini_Runtime v2, Blinka 10.2 und adafruit_bno055 5.4. Am Mac wechseln sich die Fäden zufällig ab,
am Pi kam der Haupt-Faden minutenlang nicht dran. Das ist hier fest eingebaut (VORRANG_S): frei ist der Bus für ihn erst, wenn der
Lese-Faden eine Pause macht. Mit 1.3.6 kommt „STILLSTAND“. Aufruf: python3 test_imu_sperre.py"""
import sys, threading, time, types
from queue import Queue
import numpy as np

VORRANG_S = 0.002
class Bus:
    def __init__(s): s.an, s.leser_t = False, 0.0
    def try_lock(s):
        leser = "imu_worker" in threading.current_thread().name
        if s.an or not leser and time.monotonic() - s.leser_t < VORRANG_S: return False
        s.an = True; return True
    def unlock(s):
        if "imu_worker" in threading.current_thread().name: s.leser_t = time.monotonic()
        s.an = False
B, REG, FALSCH = Bus(), {"modus": 0x0C, "achsen": None}, []

def zugriff(f):
    while not B.try_lock(): time.sleep(0.0003)
    time.sleep(0.0005)
    try: return f()
    finally: B.unlock()

class Chip:
    calibration_status = (3, 3, 3, 3)
    def modus(s): return zugriff(lambda: REG["modus"])
    def umstellen(s, f):
        m = s.modus()
        if m == 0: FALSCH.append("im Einstellmodus angefangen")
        zugriff(lambda: REG.update(modus=0)); time.sleep(0.02)
        for _ in range(2): zugriff(f)
        zugriff(lambda: REG.update(modus=m))
    def werte(s, w): return (None,) * 3 if s.modus() == 0 else zugriff(lambda: w)
    gyro = property(lambda s: s.werte((.01, .02, .03)))
    acceleration = property(lambda s: s.werte((.1, .2, 9.8)))
    euler = property(lambda s: s.werte((1., 2., 3.)))
    axis_remap = property(lambda s: REG["achsen"], lambda s, w: s.umstellen(lambda: REG.update(achsen=w)))
for n in ("offsets_accelerometer", "offsets_gyroscope", "offsets_magnetometer"):
    def lesen(s, n=n): s.umstellen(lambda: None); return REG.get(n, (1, 2, 3))
    setattr(Chip, n, property(lesen, lambda s, w, n=n: s.umstellen(lambda: REG.update({n: w}))))

class Imu:
    def __init__(s, sampling_freq, upside_down=True):
        s.sampling_freq, s.imu, s.imu_queue, s.last_imu_data = sampling_freq, Chip(), Queue(maxsize=1), {}
        threading.Thread(target=s.imu_worker, daemon=True).start()
    def imu_worker(s):
        while True:
            t = time.time(); g = np.array(s.imu.gyro); a = np.array(s.imu.acceleration)
            if None in (*g, *a): continue              # im Original g.any() is None: am Pi wahr, mit neuerem numpy (Mac) False
            s.imu_queue.put({"gyro": g, "accelero": a}); time.sleep(max(0, 1 / s.sampling_freq - (time.time() - t)))
    def get_data(s):
        try: s.last_imu_data = s.imu_queue.get(False)
        except Exception: pass
        return s.last_imu_data
m = types.ModuleType("mini_bdx_runtime.raw_imu"); m.Imu = Imu
sys.modules["mini_bdx_runtime"] = types.ModuleType("mini_bdx_runtime"); sys.modules["mini_bdx_runtime.raw_imu"] = m

import os, tempfile
import rueckenmark as R
K = R.lade_konfig(); R.HIER = tempfile.mkdtemp(); R.pfad = lambda p: os.path.join(R.HIER, os.path.basename(p))
schlecht = 0
def check(n, ok, x=""):
    global schlecht; schlecht += not ok; print("  ok   " if ok else "  ✗    ", n, "" if ok else x, flush=True)
def in_zeit(f, s=6.0):
    aus = []; t = time.monotonic(); fa = threading.Thread(target=lambda: aus.append(f()), daemon=True); fa.start(); fa.join(s)
    return (aus[0] if aus else None), time.monotonic() - t

hw = R.PiHardware(K)
_, d = in_zeit(lambda: hw.verbinden(time.monotonic()))
check("Verbinden wird fertig", hw.imu is not None, f"hängt seit {d:.1f} s")
if hw.imu is None: print("STILLSTAND", flush=True); os._exit(1)
check("Einbaulage steht im Chip", REG["achsen"] == tuple(hw.k["bno055_achsen"]) and REG["modus"] == 0x0C, REG)
halt = threading.Event()
def seite():                                           # wie die Dashboard-Seite: holt dauernd Werte, der Lese-Faden läuft dadurch ständig
    while not halt.is_set(): hw.imu.get_data(); time.sleep(0.002)
threading.Thread(target=seite, daemon=True).start()
a = lambda ok, **w: {"ok": ok, **w}
for op, mehr in (("lage_achsen", {"achsen": [0, 2, 1, 1, 0, 0]}), ("lage_kalib_speichern", {}),
                 ("lage_kalib_laden", {"werte": {"offsets_accelerometer": [1, 2, 3], "offsets_gyroscope": [1, 2, 3], "offsets_magnetometer": [1, 2, 3]}})):
    for _ in range(10):
        r, d = in_zeit(lambda: hw._lage({"op": op, **mehr}, op, "torque_off", a))
        if not (r and r["ok"]): break
    check(f"{op} bei laufendem Lesen, 10-mal", bool(r and r["ok"]), (r, f"{d:.1f} s"))
halt.set(); time.sleep(0.1)
hw.imu.get_data(); time.sleep(0.1)
check("danach kommen wieder Messwerte", abs(float(hw.imu.get_data()["accelero"][2]) - 9.8) < 0.01)
r, _ = in_zeit(lambda: hw._lage({"op": "lage_null", "acc": [.1, .2, 9.8]}, "lage_null", "torque_off", a)); hw.imu.get_data(); time.sleep(0.1); w = hw.imu.get_data()
check("Nullabgleich dreht, was die Policy liest, Kreisel und Beschleunigung", r["ok"] and abs(w["accelero"][0]) < 1e-3 and abs(w["accelero"][1]) < 1e-3
      and abs(w["gyro"][0] - .0097) < 1e-3 and w["gyro"][0] != .01 and tuple(w["accelero_roh"]) == (.1, .2, 9.8), (r, w))
hw._lage({"op": "lage_null", "aus": True}, "lage_null", "torque_off", a)
time.sleep(0.3); w = hw.imu.get_data(); check("nach einer Pause kommt der neueste Wert, kein alter", time.monotonic() - w["t"] < 0.06, w)
alter = []
for _ in range(100): time.sleep(0.02); w = hw.imu.get_data(); alter.append(time.monotonic() - w["t"])
check("im Takt ist kein Wert älter als 2 Takte", sorted(alter)[94] < 0.04, sorted(alter)[90:])
with hw.imu.bus_sperre:
    r, d = in_zeit(lambda: hw._lage({"op": "lage"}, "lage", "torque_off", a)); check("belegter Bus hält den Takt nicht an", r and not r["ok"] and d < 0.2, (r, d))
hw.lage_wert = None; hw.lage_ok_t = float("-inf"); hw.lage_seit = None; Chip.euler = property(lambda s: (None,) * 3); t0 = time.monotonic()
hw.lage(t0); check("gleich nach dem Verbinden noch keine Meldung", "Lage" not in hw.fehler, hw.fehler)
hw.lage(t0 + 1.2); check("nie Werte geliefert: wird gemeldet", "liefert nichts" in hw.fehler.get("Lage", ""), hw.fehler)
check("der Chip wurde nie mitten im Umstellen umgestellt", not FALSCH and REG["modus"] == 0x0C, FALSCH)
print("ALLES GRÜN" if not schlecht else f"{schlecht} FEHLER", flush=True); os._exit(bool(schlecht))
