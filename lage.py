"""Lagesensor BNO055 im Rückenmark: Kalibrierdatei, Einbaulage, Auskunft für die Dashboard-Seite „Lagesensor“.

Kalibrierdatei wie Open_Duck_Mini_Runtime `scripts/calibrate_imu.py`: `imu_calib_data.pkl` im Arbeitsordner des Rückenmarks,
ein Pickle mit drei Tupeln aus je drei ganzen Zahlen (Register-Einheiten des BNO055). `raw_imu.Imu` der Runtime lädt sie beim
Start und schreibt sie in den Chip; ohne Datei läuft der Sensor unkalibriert. Dieses Modul schreibt dasselbe Format, damit die
Skripte der Runtime weiter passen.

Nur Standardbibliothek: läuft auch auf dem Mac in den Tests.
"""
import math
import os
import pickle
import time

DATEI = "imu_calib_data.pkl"
SCHLUESSEL = ("offsets_accelerometer", "offsets_gyroscope", "offsets_magnetometer")


def _ganz(v):
    return isinstance(v, int) and not isinstance(v, bool) and -32768 <= v <= 32767


def offsets_pruefen(d):
    """→ (dict mit drei Tupeln, None) oder (None, Fehlertext)."""
    if not isinstance(d, dict): return None, "keine Kalibrierwerte"
    aus = {}
    for s in SCHLUESSEL:
        v = d.get(s)
        if not isinstance(v, (list, tuple)) or len(v) != 3 or not all(_ganz(x) for x in v):
            return None, f"{s}: drei ganze Zahlen erwartet"
        aus[s] = tuple(int(x) for x in v)
    return aus, None


def datei_lesen(pfad):
    """→ (Werte, Zeitstempel der Datei) oder (None, None). Eine kaputte Datei gilt als fehlend."""
    try:
        with open(pfad, "rb") as f: d = pickle.load(f)
        w, _ = offsets_pruefen(d)
        return (w, os.path.getmtime(pfad)) if w else (None, None)
    except (OSError, pickle.UnpicklingError, EOFError, AttributeError, ValueError, TypeError):
        return None, None


def datei_schreiben(pfad, d):
    w, f = offsets_pruefen(d)
    if f: raise ValueError(f)
    tmp = pfad + ".tmp"
    with open(tmp, "wb") as fh: pickle.dump(w, fh)
    os.replace(tmp, pfad)
    return w


def achsen_pruefen(a):
    """adafruit axis_remap: (x, y, z, x_vz, y_vz, z_vz), x/y/z eine Vertauschung von 0, 1, 2, Vorzeichen 0 (+) oder 1 (−).
    → Tupel oder None."""
    if not isinstance(a, (list, tuple)) or len(a) != 6 or not all(isinstance(x, int) and not isinstance(x, bool) for x in a): return None
    if sorted(a[:3]) != [0, 1, 2] or any(x not in (0, 1) for x in a[3:]): return None
    return tuple(a)


NULL_MAX_GRAD = 10.0          # mehr ist kein schief sitzender Sensor mehr, dann stand Momo schief


def null_pruefen(v):
    """Nullabgleich: Schwerkraft in Momos Achsen, gemessen bei geradem Rumpf. → (Einheitsvektor, None) oder (None, Fehlertext)."""
    if (not isinstance(v, (list, tuple)) or len(v) != 3
            or not all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)):
        return None, "Nullabgleich: drei Zahlen erwartet"
    b = math.hypot(*v)
    if b < 0.5: return None, "Nullabgleich: keine Schwerkraft gemessen"
    e = [round(x / b, 5) for x in v]
    if math.degrees(math.atan2(math.hypot(e[0], e[1]), e[2])) > NULL_MAX_GRAD:
        return None, f"Momo steht zu schief: höchstens {NULL_MAX_GRAD:.0f}° lassen sich ausgleichen"
    return e, None


def null_matrix(e):
    """Kleinste Drehung, die die gemessene Schwerkraft e senkrecht stellt. Kreisel und Beschleunigung drehen gemeinsam."""
    b = math.hypot(*e)
    p, q, c = e[1] / b, -e[0] / b, e[2] / b
    k = 1.0 / (1.0 + c)
    return ((1 - q * q * k, p * q * k, q), (p * q * k, 1 - p * p * k, -p), (-q, p, 1 - (p * p + q * q) * k))


def drehen(m, v):
    return tuple(v) if m is None else tuple(sum(z[i] * v[i] for i in range(3)) for z in m)


def _zahlen(v, n=3):
    try:
        z = [float(x) for x in v][:n]
        return [round(x, 3) if math.isfinite(x) else None for x in z] if len(z) == n else None
    except (TypeError, ValueError):
        return None


def auskunft(imu, pfad_datei):
    """Messwerte und Kalibrierstand für das Dashboard. imu: raw_imu.Imu der Runtime (imu.imu = adafruit BNO055).
    Beschleunigung m/s², Drehrate rad/s (nach der Einbaulage im Chip), Euler-Winkel des Chips in Grad."""
    d = imu.get_data() or {}
    if getattr(imu, "ohne_werte", False): d = {}                       # get_data liefert sonst den letzten alten Wert weiter
    chip = imu.imu
    status = None
    try: status = [int(x) for x in chip.calibration_status]          # (System, Kreisel, Beschleunigung, Kompass), je 0–3
    except Exception: pass
    euler = None
    try: euler = _zahlen(chip.euler)
    except Exception: pass
    achsen = None
    try: achsen = list(chip.axis_remap)
    except Exception: pass
    w, t = datei_lesen(pfad_datei)
    return {"acc_roh": _zahlen(d.get("accelero_roh", d.get("accelero", ()))), "acc": _zahlen(d.get("accelero", ())), "gyro": _zahlen(d.get("gyro", ())), "euler": euler, "kalib": status,
            "achsen": achsen, "datei": w is not None,
            "datei_stand": None if t is None else time.strftime("%Y-%m-%d %H:%M", time.localtime(t))}


def offsets_lesen(chip):
    """Aktuelle Werte aus dem Chip (adafruit schaltet dafür kurz in den Konfigurationsmodus)."""
    return {s: tuple(int(x) for x in getattr(chip, s)) for s in SCHLUESSEL}


def offsets_schreiben(chip, w):
    for s in SCHLUESSEL: setattr(chip, s, w[s])


def offsets_einspielen(chip, w):
    """Beim Start: schreiben und zurücklesen, alles in einem Zug im Einstellmodus (Datenblatt BNO055 3.10.4). Danach kann der Chip die
    Werte selbst nachstellen, deshalb sagt nur das Lesen an dieser Stelle, ob sie angekommen sind. Der Aufrufer schaltet wieder auf
    Messen. → None oder Fehlertext; ein Fehler beim Zurücklesen legt den Sensor nicht lahm."""
    if hasattr(type(chip), "mode"): chip.mode = 0
    for _ in range(2):
        offsets_schreiben(chip, w)
        try: ist = offsets_lesen(chip)
        except Exception as e: return f"nicht prüfbar: {type(e).__name__}: {e}"[:160]
        falsch = [s for s in SCHLUESSEL if ist[s] != tuple(w[s])]
        if not falsch: return None
    return "kam nicht im Chip an: " + ", ".join(f"{s} {list(ist[s])} statt {list(w[s])}" for s in falsch)
