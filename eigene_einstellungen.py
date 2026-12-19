"""Einstellungen dieses einen Momo, gesetzt im Dashboard: `momo_einstellungen.json` neben rueckenmark.json.

rueckenmark.json kommt bei jedem `rueckenmark_einrichten.sh` neu vom Mac und ist die Vorgabe. Was im Dashboard geändert wird,
steht nur in dieser Datei und liegt Schlüssel für Schlüssel darüber (wie Microduck /var/lib/robot/robotd.toml über
/etc/robot/robotd.toml). Das Einrichtungsskript fasst sie nie an. Zurück auf die Vorgabe heißt: Schlüssel aus der Datei löschen.

Erlaubt sind nur die Schlüssel in SCHEMA, jeder mit Grenzen. Ein ungültiger Eintrag wird beim Laden übergangen und gemeldet,
die übrigen gelten.
"""
import json
import math
import os

import lage

DATEI = "momo_einstellungen.json"

# Grenzen: nie weiter als trainiert. Was die Policy im Training genau so gesehen hat (Aktionsstärke, kp/kd, Filter,
# Tempogrenze, Phase), ist "fest": das Dashboard zeigt es, ändern geht nur in rueckenmark.json auf dem Mac, zusammen mit einer
# dafür trainierten Policy. vy ±0,11 ist der trainierte Bereich.
SCHEMA = {
    "bno055_achsen": {"art": "achsen"},
    "lage_null": {"art": "null"},                      # Nullabgleich, gemessen auf der Seite „Lagesensor“
    "geschw_grenzen.vx": {"art": "bereich", "min": -0.15, "max": 0.15},
    "geschw_grenzen.vy": {"art": "bereich", "min": -0.11, "max": 0.11},
    "geschw_grenzen.wz": {"art": "bereich", "min": -1.0, "max": 1.0},
    "stick_glaetten": {"art": "zahl", "min": 0.05, "max": 1.0},
    "anfahr_rampe.vx": {"art": "zahl", "min": 0.0, "max": 5.0},
    "anfahr_rampe.vy": {"art": "zahl", "min": 0.0, "max": 5.0},
    "anfahr_rampe.wz": {"art": "zahl", "min": 0.0, "max": 10.0},
    "laufen_frei": {"art": "schalter"},
    "hochgehoben_halt": {"art": "schalter"},
    "stop_leitung": {"art": "schalter"},
    "mitschrift": {"art": "schalter"},                 # Messwerte der Laufpolicy festhalten (rueckenmark.Mitschrift), ab Werk an
    "hochgehoben_s": {"art": "zahl", "min": 0.2, "max": 3.0},
    "sturz_grad": {"art": "zahl", "min": 25, "max": 80},
    "aufrecht_grad": {"art": "zahl", "min": 5, "max": 40},
    "sturz_halte_s": {"art": "zahl", "min": 0.05, "max": 1.0},
    "herzschlag_s": {"art": "zahl", "min": 0.2, "max": 2.0},
    "akku.warnungen": {"art": "liste", "anzahl": 3, "min": 5, "max": 60},
    "akku.laufen_ab_prozent": {"art": "zahl", "min": 5, "max": 50},
    "phase_versatz": {"art": "fest"},
    "stand_ruhig": {"art": "schalter"},                # Schrittuhr hält ohne Fahrbefehl an (rueckenmark.phase_halten), ab Werk aus; gilt nach Neustart
    "phase_halten": {"art": "fest"},
    "action_scale": {"art": "fest"},
    "kp": {"art": "fest"},
    "kd": {"art": "fest"},
    "filter_hz": {"art": "fest"},
    "max_motor_rad_s": {"art": "fest"},
    "einschalt_max_rad_s": {"art": "zahl", "min": 0.1, "max": 1.0},
    "werkstatt_kp": {"art": "zahl", "min": 2, "max": 12, "ganz": True},
}


# Schutzschalter, die sofort gelten: ohne Neustart und ohne die Servos stromlos zu machen. Nur Werte, die in jedem Takt neu gelesen werden.
SOFORT = ("laufen_frei", "hochgehoben_halt", "stop_leitung", "mitschrift")


def zusammen_pruefen(k):
    """Regeln über mehrere Schlüssel, auf der fertigen Konfiguration. → [Fehler]."""
    f = []
    if not k.get("aufrecht_grad", 0) < k.get("sturz_grad", 90):
        f.append("„wieder aufrecht“ muss kleiner sein als der Sturzwinkel")
    for n in ("vx", "vy", "wz"):
        b = (k.get("geschw_grenzen") or {}).get(n)
        if b and not b[0] <= 0 <= b[1]: f.append(f"Tempo {n}: der Bereich muss 0 enthalten (stehen)")
    return f


def _zahl(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def pruefen(name, wert):
    """→ (Wert, None) oder (None, Fehlertext)."""
    s = SCHEMA.get(name)
    if s is None: return None, f"{name}: im Dashboard nicht einstellbar"
    art = s["art"]
    if art == "fest": return None, f"{name}: wie trainiert festgelegt, nur in rueckenmark.json änderbar"
    if art == "achsen":
        a = lage.achsen_pruefen(wert)
        return (list(a), None) if a else (None, f"{name}: ungültige Einbaulage")
    if art == "null": return lage.null_pruefen(wert)
    if art == "schalter":
        return (wert, None) if isinstance(wert, bool) else (None, f"{name}: an oder aus erwartet")
    if art == "zahl":
        if wert is None and s.get("leer"): return None, None
        if not _zahl(wert) or not s["min"] <= wert <= s["max"]: return None, f"{name}: Zahl von {s['min']} bis {s['max']} erwartet"
        return (int(wert) if s.get("ganz") else float(wert)), None
    if art == "bereich":
        if (not isinstance(wert, (list, tuple)) or len(wert) != 2 or not all(_zahl(x) for x in wert)
                or not s["min"] <= wert[0] < wert[1] <= s["max"]):
            return None, f"{name}: von/bis zwischen {s['min']} und {s['max']} erwartet"
        return [float(wert[0]), float(wert[1])], None
    if art == "liste":
        if (not isinstance(wert, (list, tuple)) or not 1 <= len(wert) <= s["anzahl"] or not all(_zahl(x) for x in wert)
                or not all(s["min"] <= x <= s["max"] for x in wert)):
            return None, f"{name}: bis zu {s['anzahl']} Zahlen von {s['min']} bis {s['max']} erwartet"
        return sorted((float(x) for x in wert), reverse=True), None
    return None, f"{name}: unbekannte Art {art}"


def laden(pfad):
    """→ (gültige Einträge, [Fehler]). Fehlt die Datei: ({}, [])."""
    try:
        with open(pfad, encoding="utf-8") as f: d = json.load(f)
    except FileNotFoundError:
        return {}, []
    except (OSError, ValueError) as e:
        return {}, [f"{DATEI} nicht lesbar: {type(e).__name__}"]
    if not isinstance(d, dict): return {}, [f"{DATEI}: kein Objekt"]
    aus, fehler = {}, []
    for n, v in d.items():
        if n.startswith("_"): continue
        w, f = pruefen(n, v)
        if f: fehler.append(f)
        else: aus[n] = w
    return aus, fehler


def wert(k, name):
    """Wert eines Schlüssels in der Konfiguration; „a.b“ greift in ein Unterobjekt."""
    for teil in name.split("."):
        if not isinstance(k, dict) or teil not in k: return None
        k = k[teil]
    return k


def anwenden(k, ueber):
    """Konfiguration k mit den eigenen Einstellungen darüber (k bleibt unverändert)."""
    k = json.loads(json.dumps(k))
    for n, v in ueber.items():
        ziel, teile = k, n.split(".")
        for t in teile[:-1]: ziel = ziel.setdefault(t, {})
        ziel[teile[-1]] = v
    return k


def speichern(pfad, ueber):
    tmp = pfad + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(dict({"_hinweis": "Im Dashboard gesetzt, liegt über rueckenmark.json. Von Hand nur, wenn das Dashboard nicht geht."},
                       **ueber), f, ensure_ascii=False, indent=1)
    os.replace(tmp, pfad)
