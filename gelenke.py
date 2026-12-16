#!/usr/bin/env python3
"""Momos Gelenke: Nullstellung, Drehrichtung und Grenzen – eine Datei je Momo (`momo_gelenke.json`).

Angelernt wird im Dashboard
(Seite „Gelenke einrichten“), das Studio zeigt mit. Diese Datei ist die einzige Quelle für Rückenmark (Beine, Hals, Kopf),
Gehirn (Arme, Antennen), EEPROM-Grenzen der Servos, Studio und Training. Dasselbe Modul läuft auf Pi und Jetson
(nur Standardbibliothek).

Winkel heißen hier immer „Gelenkgrad“: wie gesten.py GRENZEN und wie die Runtime des Originals (Bogenmaß dort), also
0 = Bauplan-Nullhaltung. Zusammenhang mit der Servoposition (0…4095, Mitte 2048):
    servo_grad = (schritte − 2048) · 360/4096
    gelenk_grad = richtung · servo_grad − versatz_grad
Die Runtime kennt nur den Versatz (Ziel an den Servo = Gelenk + joints_offsets). Die Richtung rechnet das Rückenmark am Servo-Bus dazu
(RichtungIO, ab 1.3.13). An den Beinen gilt −1 nur, wo die gemessenen Anschläge es belegen: ein falsches Vorzeichen träte das Bein zur falschen Seite.

Sicherheit: Die Bauplan-Grenzen (BAUPLAN, gleich gesten.py GRENZEN) sind gesperrt. Was gemessen wird, kann eine Grenze nur
enger machen, nie weiter. Kopplungsregeln (Hals + Kopf, Antenne/Schulter, …) stehen nicht hier, sondern bleiben im Code
(rueckenmark.kopf_begrenzen, gesten.regelverstoesse).
"""
import json
import math
import os
import time

ART, VERSION = "momo_gelenke", 1
SCHRITTE_JE_GRAD = 4096 / 360.0
RAND_GRAD = 5.0             # Abstand der Software-Grenze zum gemessenen Anschlag
EEPROM_ZUGABE_GRAD = 3.0    # EEPROM-Grenze liegt so weit hinter der Software-Grenze (letzte Schranke), nie hinter dem Anschlag
VERSATZ_MAX_GRAD = 45.0     # Versatz in Software statt Horn umsetzen; Grenze nur gegen Messfehler
UNGEEICHT_RAND_GRAD = 15.0  # ohne Nullstellung: so weit vom Ende des Bereichs bleibt „Bewegen“ weg
SERVO_RAND_GRAD = 170.0     # Servoziel bleibt so weit von 0/4095 weg, nie über die Stelle, an der der Winkel umspringt

BAUPLAN = {
    "right_hip_yaw":   (10, "beine", "Hüfte drehen rechts", -17, 17),
    "right_hip_roll":  (11, "beine", "Hüfte rollen rechts", -12, 5),
    "right_hip_pitch": (12, "beine", "Hüfte nicken rechts", 16, 56),
    "right_knee":      (13, "beine", "Knie rechts", 55, 90),
    "right_ankle":     (14, "beine", "Knöchel rechts", -64, 46),
    "left_hip_yaw":    (20, "beine", "Hüfte drehen links", -17, 17),
    "left_hip_roll":   (21, "beine", "Hüfte rollen links", -5, 12),
    "left_hip_pitch":  (22, "beine", "Hüfte nicken links", -56, -16),
    "left_knee":       (23, "beine", "Knie links", 55, 90),
    "left_ankle":      (24, "beine", "Knöchel links", -64, 46),
    "neck_pitch":      (30, "hals", "Hals nicken", -20, 35),
    "head_pitch":      (31, "hals", "Kopf nicken", -40, 45),
    "head_yaw":        (32, "hals", "Kopf drehen", -35, 35),
    "head_roll":       (33, "hals", "Kopf rollen", -30, 30),
    "antenne_l":       (40, "antennen", "Antenne links", -15, 130),
    "antenne_r":       (41, "antennen", "Antenne rechts", -15, 130),
    "arm_l_1":         (50, "arme", "Schulter vor/zurück links", -120, 30),
    "arm_l_2":         (51, "arme", "Schulter seitlich links", 5, 70),
    "arm_l_3":         (52, "arme", "Ellbogen links", -110, 20),
    "arm_l_4":         (53, "arme", "Handgelenk links", -90, 90),
    "arm_l_5":         (54, "arme", "Greifer links", -90, 0),
    "arm_r_1":         (60, "arme", "Schulter vor/zurück rechts", -120, 30),
    "arm_r_2":         (61, "arme", "Schulter seitlich rechts", 5, 70),
    "arm_r_3":         (62, "arme", "Ellbogen rechts", -110, 20),
    "arm_r_4":         (63, "arme", "Handgelenk rechts", -90, 90),
    "arm_r_5":         (64, "arme", "Greifer rechts", -90, 0),
}
# Reihenfolge der Runtime (HWI.joints): so liegen die 14 Gelenke im Rückenmark
RUECKENMARK = ("left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
               "head_yaw", "head_roll", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle")
HALS = ("neck_pitch", "head_pitch", "head_yaw", "head_roll")      # in RUECKENMARK an den Plätzen 5–8 (Policy), Servos am Jetson
BEINE = tuple(n for n in RUECKENMARK if n not in HALS)            # die 10 Servos am Bus des Rückenmarks
SCHRITTE = ("richtung", "null", "grenzen")       # was je Gelenk bestätigt sein muss
# Mechanischer Bereich je Gelenk aus dem Modell (09_code/zwilling/ausgabe/modell/momo.xml, joint range, in Gelenkgrad;
# ). Weiter darf sich kein Gelenk je drehen,
# auch nicht beim Wackeln im Dashboard. Der Bauplan liegt immer innerhalb (test_gelenke.py prüft beides gegen momo.xml).
# Mechanische Anschläge bei richtiger Richtung: Flächen im Modell gegeneinander gedreht, am gebauten Momo gemessen.
# Hüfte drehen und rollen gehen nach beiden Seiten fast gleich weit, dort sagen die Anschläge nichts über die Richtung.
ANSCHLAG_BAU = {"left_hip_pitch": (-78, 8), "right_hip_pitch": (-12, 78), "left_knee": (-16, 102), "right_knee": (-16, 102),
                "left_ankle": (-70, 47), "right_ankle": (-70, 47)}
MODELL_GRAD = {
    "right_hip_yaw": (-30, 30), "right_hip_roll": (-25, 25), "right_hip_pitch": (-30, 70), "right_knee": (-90, 90),
    "right_ankle": (-90, 90), "left_hip_yaw": (-30, 30), "left_hip_roll": (-25, 25), "left_hip_pitch": (-70, 30),
    "left_knee": (-90, 90), "left_ankle": (-90, 90), "neck_pitch": (-20, 35), "head_pitch": (-40, 45), "head_yaw": (-35, 35),
    "head_roll": (-30, 30), "antenne_l": (-15, 130), "antenne_r": (-15, 130),
    **{f"arm_{s}_{i}": g for s in "lr" for i, g in zip(range(1, 6), ((-120, 30), (5, 70), (-110, 20), (-90, 90), (-90, 0)))},
}
# Modell-Name (MJCF) je Gelenk, wo er anders heißt als hier
MODELL_NAME = {"antenne_l": "left_antenna", "antenne_r": "right_antenna",
               **{f"arm_{s}_{i + 1}": f"{seite}_{n}" for s, seite in (("l", "left"), ("r", "right"))
                  for i, n in enumerate(("shoulder_pitch", "shoulder_roll", "elbow", "wrist_roll", "gripper"))}}


def leer():
    """Neue Datei: alles unbestätigt, Grenzen = Bauplan."""
    return {"art": ART, "version": VERSION, "stand": None, "rand_grad": RAND_GRAD,
            "gelenke": {n: {"id": b[0], "richtung": None, "versatz_grad": 0.0, "referenz_grad": 0.0, "anschlag_grad": None,
                            "grenze_grad": [b[3], b[4]], "geprueft": {s: False for s in SCHRITTE}} for n, b in BAUPLAN.items()},
            "stehpose_grad": None}


def lesen(pfad):
    """Datei lesen. → dict oder None (fehlt, kaputt, falsche Art)."""
    try:
        with open(pfad, encoding="utf-8") as f:
            d = json.load(f)
    except Exception:
        return None
    return d if isinstance(d, dict) and d.get("art") == ART else None


def speichern(pfad, daten):
    """Atomar schreiben; die vorige Fassung bleibt als <pfad>.<Zeitstempel>.bak."""
    daten = dict(daten, stand=time.strftime("%Y-%m-%dT%H:%M:%S"))
    if os.path.exists(pfad):
        try: os.replace(pfad, f"{pfad}.{time.strftime('%Y%m%d-%H%M%S')}.bak")
        except OSError: pass
    tmp = pfad + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(daten, f, ensure_ascii=False, indent=1)
    os.replace(tmp, pfad)
    return daten


def _zahl(x):
    if not isinstance(x, (int, float)) or isinstance(x, bool): return False
    try: return math.isfinite(x)
    except OverflowError: return False                 # Ganzzahl jenseits von float, zum Beispiel 400 Stellen


def anschlag_passt(n, anschlag):
    """Passen die von Hand gemessenen Anschläge zur Richtung? True / False (gespiegelt passen sie deutlich besser) / None (nicht zu sagen)."""
    m = ANSCHLAG_BAU.get(n)
    if m is None or not (isinstance(anschlag, list) and len(anschlag) == 2 and all(_zahl(x) for x in anschlag)): return None
    weg = lambda lo, hi: abs(anschlag[0] - lo) + abs(anschlag[1] - hi)
    so, gespiegelt = weg(*m), weg(-m[1], -m[0])
    return None if abs(so - gespiegelt) < 10.0 else so < gespiegelt


def pruefen(daten, namen=None):
    """Ist die Datei für diese Gelenke vollständig und sicher? → Liste der Fehler (leer = in Ordnung)."""
    if not isinstance(daten, dict) or daten.get("art") != ART:
        return ["keine Gelenk-Datei (momo_gelenke.json fehlt oder ist kaputt)"]
    g_alle, f = daten.get("gelenke") or {}, []
    for n in (namen or BAUPLAN):
        b, g = BAUPLAN.get(n), g_alle.get(n)
        if b is None: f.append(f"{n}: unbekanntes Gelenk"); continue
        if not isinstance(g, dict): f.append(f"{b[2]}: nicht eingerichtet"); continue
        offen = [s for s in SCHRITTE if not (g.get("geprueft") or {}).get(s)]
        if offen: f.append(f"{b[2]}: noch offen: {', '.join(offen)}")
        r = g.get("richtung")
        if r not in (1, -1): f.append(f"{b[2]}: Drehrichtung fehlt")
        elif n in BEINE and anschlag_passt(n, g.get("anschlag_grad")) is False:
            f.append(f"{b[2]}: Richtung passt nicht zu den Anschlägen, bitte noch einmal „Bewegen“ und genau hinschauen")
        elif n in BEINE and r == -1 and not anschlag_passt(n, g.get("anschlag_grad")):
            f.append(f"{b[2]}: Richtung −1 ist durch die Anschläge nicht belegt, bitte noch einmal „Bewegen“ und genau hinschauen")
        elif n in ANSCHLAG_BAU and not anschlag_passt(n, g.get("anschlag_grad")):      # auch +1: ohne Messung führe das Knie sonst auf −78° statt +78°
            f.append(f"{b[2]}: Anschläge fehlen oder sagen nichts über die Richtung, bitte „4 Grenzen“ messen")
        v = g.get("versatz_grad")
        if not _zahl(v) or abs(v) > VERSATZ_MAX_GRAD: f.append(f"{b[2]}: Versatz {v} ungültig (höchstens ±{VERSATZ_MAX_GRAD:g}°)")
        elif r in (1, -1) and max(abs(b[3] + v), abs(b[4] + v)) > SERVO_RAND_GRAD:
            f.append(f"{b[2]}: mit {v:g}° Versatz käme der Servo über ±{SERVO_RAND_GRAD:g}° hinaus")
        gr = g.get("grenze_grad")
        if not (isinstance(gr, list) and len(gr) == 2 and all(_zahl(x) for x in gr) and gr[0] < gr[1]):
            f.append(f"{b[2]}: Grenze fehlt"); continue
        if gr[0] < b[3] - 1e-6 or gr[1] > b[4] + 1e-6:
            f.append(f"{b[2]}: Grenze {gr[0]:g} … {gr[1]:g}° weiter als der Bauplan ({b[3]} … {b[4]}°)")
    sp = daten.get("stehpose_grad")
    if sp is not None and namen and any(n in RUECKENMARK for n in namen):
        for n in (m for m in RUECKENMARK if m in namen):
            w, gr = sp.get(n) if isinstance(sp, dict) else None, (g_alle.get(n) or {}).get("grenze_grad")
            if not _zahl(w): f.append(f"Stehpose: {n} fehlt")
            elif isinstance(gr, list) and len(gr) == 2 and not gr[0] - 1e-6 <= w <= gr[1] + 1e-6:
                f.append(f"Stehpose: {BAUPLAN[n][2]} {w:g}° außerhalb der Grenze")
    return f


def grenzen_grad(daten, namen=None):
    """{name: (unten, oben)} in Gelenkgrad. Ohne gültige Angabe gilt der Bauplan; nie weiter als der Bauplan."""
    g_alle, aus = (daten or {}).get("gelenke") or {}, {}
    for n in (namen or BAUPLAN):
        b = BAUPLAN[n]; gr = (g_alle.get(n) or {}).get("grenze_grad")
        lo, hi = (gr if isinstance(gr, list) and len(gr) == 2 and all(_zahl(x) for x in gr) and gr[0] < gr[1] else (b[3], b[4]))
        aus[n] = (max(b[3], lo), min(b[4], hi))
    return aus


def grenzen_rad(daten, namen=None):
    return {n: (math.radians(lo), math.radians(hi)) for n, (lo, hi) in grenzen_grad(daten, namen).items()}


def versatz_rad(daten, namen=RUECKENMARK):
    """Für die Runtime (HWI.joints_offsets): {name: Versatz in rad}."""
    g = (daten or {}).get("gelenke") or {}
    return {n: math.radians(float((g.get(n) or {}).get("versatz_grad") or 0.0)) for n in namen}


def stehpose_rad(daten):
    sp = (daten or {}).get("stehpose_grad")
    return {n: math.radians(w) for n, w in sp.items() if n in RUECKENMARK and _zahl(w)} if isinstance(sp, dict) else {}


def begrenzen(ziel, grenzen):
    """Zielwinkel (beliebige Einheit, gleiche wie grenzen) in die Grenzen holen. → (neues dict, [begrenzte Namen]).
    Keine Zahl (NaN, unendlich, kein float) fällt ganz heraus: das Gelenk bekommt dann kein neues Ziel und hält das alte,
    statt an die Grenze zu springen."""
    aus, geklemmt = {}, []
    for n, v in ziel.items():
        g = grenzen.get(n)
        try: v = float(v)
        except (TypeError, ValueError): v = math.nan
        if not math.isfinite(v): geklemmt.append(n); continue
        if g is None: aus[n] = v; continue
        w = min(g[1], max(g[0], v))
        if w != v: geklemmt.append(n)
        aus[n] = w
    return aus, geklemmt


# ---------------------------------------------------------------------------------------------------- Messen (Dashboard)

def servo_grad(schritte):
    return (schritte - 2048) / SCHRITTE_JE_GRAD


def gelenk_aus_servo(n, servo_grad_, daten):
    g = ((daten or {}).get("gelenke") or {}).get(n) or {}
    return (g.get("richtung") or 1) * servo_grad_ - float(g.get("versatz_grad") or 0.0)


def richtung_vermutet(n, servo_grad_, daten):
    """Richtung noch nicht beantwortet, Mitte aber gesetzt: Wo der Servo steht, verrät sie. Steht er
    außerhalb des Modellbereichs, kann das Gelenk nur andersherum eingebaut sein. Sonst 1 wie bisher."""
    g = ((daten or {}).get("gelenke") or {}).get(n) or {}
    if g.get("richtung") in (1, -1): return g["richtung"]
    if not (g.get("geprueft") or {}).get("null") or n not in MODELL_GRAD: return 1
    lo, hi, v = *MODELL_GRAD[n], float(g.get("versatz_grad") or 0.0)
    return -1 if not lo <= servo_grad_ - v <= hi and lo <= -servo_grad_ - v <= hi else 1


def servo_aus_gelenk(n, gelenk_grad, daten):
    """Gelenkgrad → Servoposition 0…4095."""
    g = ((daten or {}).get("gelenke") or {}).get(n) or {}
    r = g.get("richtung") or 1
    return int(round(2048 + r * (gelenk_grad + float(g.get("versatz_grad") or 0.0)) * SCHRITTE_JE_GRAD))


def versatz_aus_messung(n, servo_grad_, richtung, referenz_grad=0.0):
    """Gelenk steht in der Bezugshaltung (Bild oder Lehre) bei referenz_grad, der Servo meldet servo_grad_.
    → (versatz_grad, hinweis oder None)."""
    v = richtung * servo_grad_ - referenz_grad
    if abs(v) > VERSATZ_MAX_GRAD:
        return v, f"{BAUPLAN[n][2]}: {v:+.1f}° Versatz ist mehr als ±{VERSATZ_MAX_GRAD:g}°. Steht das Gelenk wirklich wie im Bild? Dann bitte noch einmal."
    return v, None


def grenze_aus_anschlag(n, anschlag_unten, anschlag_oben, rand=RAND_GRAD):
    """Von Hand gemessene Anschläge (Gelenkgrad) → (Grenze [unten, oben], Hinweise). Nie weiter als der Bauplan."""
    b = BAUPLAN[n]; h = []
    lo, hi = max(b[3], anschlag_unten + rand), min(b[4], anschlag_oben - rand)
    if anschlag_unten > b[3] + 0.5: h.append(f"{b[2]}: geht unten nur bis {anschlag_unten:.0f}° (Bauplan {b[3]}°). Klemmt etwas?")
    if anschlag_oben < b[4] - 0.5: h.append(f"{b[2]}: geht oben nur bis {anschlag_oben:.0f}° (Bauplan {b[4]}°). Klemmt etwas?")
    if hi - lo < 5: h.append(f"{b[2]}: Bereich zu klein ({lo:.0f} … {hi:.0f}°), so kann Momo das Gelenk nicht benutzen.")
    return [round(lo, 1), round(hi, 1)], h


def start_bereich(n, daten):
    """Wo ein Gelenk vor der Probefahrt stehen darf: zwischen den gemessenen Anschlägen (2° Abstand), sonst in der Grenze.
    Beine stehen gestreckt außerhalb der Lauf-Grenzen, die Probefahrt soll sie von dort hineinholen."""
    g = ((daten or {}).get("gelenke") or {}).get(n) or {}
    lo, hi = grenzen_grad(daten, [n])[n]
    a = g.get("anschlag_grad")
    if isinstance(a, list) and len(a) == 2 and all(_zahl(x) for x in a) and a[0] < a[1]:
        mlo, mhi = MODELL_GRAD[n]
        return max(min(lo, a[0] + 2.0), mlo), min(max(hi, a[1] - 2.0), mhi)
    return lo - 1.0, hi + 1.0


def eeprom_grenzen(n, daten):
    """Register 9/11 (Min/Max-Winkel) für den Servo: Software-Grenze plus Zugabe, nie hinter dem gemessenen Anschlag.
    → (min_schritte, max_schritte)."""
    g = ((daten or {}).get("gelenke") or {}).get(n) or {}
    lo, hi = grenzen_grad(daten, [n])[n]
    lo, hi = lo - EEPROM_ZUGABE_GRAD, hi + EEPROM_ZUGABE_GRAD
    a = g.get("anschlag_grad")
    if isinstance(a, list) and len(a) == 2 and all(_zahl(x) for x in a):
        lo, hi = max(lo, a[0]), min(hi, a[1])
    s = sorted((servo_aus_gelenk(n, lo, daten), servo_aus_gelenk(n, hi, daten)))
    return max(0, s[0]), min(4095, s[1])
