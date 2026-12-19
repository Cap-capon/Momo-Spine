"""Beinservos einzeln vermessen, Momo hängt im Ständer (Plan: ).

Immer bewegt sich nur ein Gelenk, die anderen neun halten die Stehpose. Die Testbewegung (mitte_und_hub, verlauf, ziele) ist dieselbe
wie in werkzeug/geraet_zwilling/servo_einzeln/ablauf.py, test_servotest.py vergleicht beide Takt für Takt.

Für die Dauer der Messung gibt das Rückenmark die Servoleitung an ServoBus ab: rustypot 0.1.0 liest weder Temperatur noch Register und
wartet bei einem stummen Servo 1 s, so lange wirkte kein Abbruch. ServoBus schreibt nur Zielposition (42) und Drehmoment aus (40)."""
import math
import statistics
import time
from collections import deque

ABSTAND = 3.0                                              # Grad: so weit bleibt jedes Ziel von der eingestellten Grenze weg
GROSS, KLEIN = 8.0, 3.0
F0, F1, SINUS_S, SINUS_A = 0.7, 3.0, 8.0, 250.0             # SINUS_A in Grad/s²: bleibt unter der Beschleunigungsgrenze der Servos, sonst ist die Auswertung zufällig
TEMPO_FAHRT, TEMPO_LANGSAM = 20.0, 10.0
ABSCHNITTE = ("ruhe", "fahrt", "klein", "gross", "sinus", "langsam")

HINTER_GRENZE, KLEMMT_GRAD, KLEMMT_S = 2.0, 4.0, 0.7
FOLGT_TAKTE = 10                                           # so lange am Stück: Nach einem Sprung folgt das Gelenk erst einige Takte später
FOLGT_S, FOLGT_SOLL, FOLGT_IST = 1.5, 4.0, 1.0            # Ziel wandert in 1,5 s über 4°, das Gelenk keine 1°: klemmt, auch wenn der Abstand klein bleibt
START_TEMP, MAX_TEMP, MIN_VOLT = 50, 60, 10.0
TEMP_S = 1.0
STUMM_TAKTE, BODEN_TAKTE = 3, 3
REGISTER = ((16, 8), (41, 9), (62, 2), (80, 7))            # (Adresse, Bytes), nur lesen
WORTE = (16, 18, 46, 48)                                   # Register mit zwei Bytes
R_AUS, R_ZIEL, R_IST = 40, 42, 56


def mitte_und_hub(steh, lo, hi):
    """Mitte so nah an der Stehpose wie möglich, dass der große Sprung mit Abstand in die Grenzen passt."""
    hub = min(GROSS, (hi - lo) / 2 - ABSTAND)
    if hub < KLEIN: raise ValueError(f"zu wenig Platz: {lo:g} bis {hi:g} Grad")
    return min(max(steh, lo + ABSTAND + hub), hi - ABSTAND - hub), hub


def verlauf(steh, lo, hi):
    """→ [(Dauer s, Abschnitt, f(t) = Zielwinkel)] für ein Gelenk, beginnt und endet in der Stehpose"""
    m, a = mitte_und_hub(steh, lo, hi); fest = lambda w: lambda t: w
    fahrt = lambda v, n, tempo, name: (max(abs(n - v) / tempo, 0.02), name, lambda t, d=max(abs(n - v) / tempo, 0.02): v + (n - v) * min(t / d, 1.0))
    k = math.log(F1 / F0) / SINUS_S
    return [(0.5, "ruhe", fest(steh)), fahrt(steh, m, TEMPO_FAHRT, "fahrt"), (0.5, "ruhe", fest(m)),
            *[(0.6, "klein", fest(m + w)) for w in (KLEIN, 0.0, -KLEIN, 0.0)],
            *[(0.8, "gross", fest(m + w)) for w in (a, -a, a, 0.0)],
            (SINUS_S, "sinus", lambda t: m + min(a, SINUS_A / (2 * math.pi * F0 * math.exp(k * t)) ** 2) * math.sin(2 * math.pi * F0 * (math.exp(k * t) - 1) / k)), (0.5, "ruhe", fest(m)),
            *[fahrt(m + v, m + n, TEMPO_LANGSAM, "langsam") for v, n in ((0.0, a), (a, -a), (-a, 0.0))],
            fahrt(m, steh, TEMPO_FAHRT, "fahrt"), (0.5, "ruhe", fest(steh))]


def ziele(steh, grenzen, reihenfolge, takt_hz=50):
    """→ je Takt (Gelenk, Abschnitt, {Gelenk: Zielwinkel})"""
    for g in reihenfolge:
        teile, i, ab = verlauf(steh[g], *grenzen[g]), 0, 0.0
        while True:
            t = i / takt_hz - ab
            while teile and t >= teile[0][0] - 1e-9: ab += teile[0][0]; t -= teile[0][0]; teile.pop(0)
            if not teile: break
            yield g, teile[0][1], dict(steh, **{g: teile[0][2](t)}); i += 1


def register_lesbar(bloecke):
    """{Adresse des Blocks: [Bytes]} → {Register: Wert}"""
    b = {int(a) + i: int(w) for a, ws in bloecke.items() for i, w in enumerate(ws)}
    return {str(r): b[r] | b[r + 1] << 8 if r in WORTE else w for r, w in sorted(b.items()) if r - 1 not in WORTE}


class ServoBus:
    """Feetech-Protokoll (STS3215) direkt auf der Schnittstelle. Winkel in rad wie rustypot: 0 = Mitte 2048."""

    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 1000000, timeout=0.012, write_timeout=0.05)

    def _senden(self, sid, befehl, werte):
        p = [sid, len(werte) + 2, befehl, *werte]
        self.s.reset_input_buffer(); self.s.write(bytes([0xFF, 0xFF, *p, ~sum(p) & 0xFF]))

    def _antworten(self, ids, n):
        """→ {ID: Daten} aller gültigen Antworten mit n Bytes; was dazwischen liegt, wird übersprungen."""
        roh, aus, i = b"", {}, 0
        for _ in range(2):                                 # Störbytes davor verschieben das Ende: den Rest nachlesen
            roh += self.s.read((len(ids) - len(aus)) * (n + 6))
            while i + n + 6 <= len(roh):
                a = roh[i:i + n + 6]
                if a[0] == a[1] == 0xFF and a[2] in ids and a[3] == n + 2 and a[-1] == ~sum(a[2:-1]) & 0xFF: aus[a[2]] = a[5:-1]; i += n + 6
                else: i += 1
            if len(aus) == len(ids): break
        return aus

    def lesen(self, sid, adresse, n):
        for _ in range(3):
            self._senden(sid, 0x02, [adresse, n]); a = self._antworten([sid], n)
            if a: return a[sid]
        return None

    def register(self, sid):
        """→ {Adresse: [Bytes]} oder None, wenn der Servo nicht antwortet."""
        aus = {}
        for a, n in REGISTER:
            w = self.lesen(sid, a, n)
            if w is None: return None
            aus[a] = list(w)
        return aus

    def lesen_alle(self, ids):
        """Alle Servos mit einem Befehl, der erste in ids antwortet zuerst. → {ID: {"pos" rad, "last" %, "volt", "temp" °C, "strom" A}}"""
        def wort(d, i, vz):                                # Bit vz trägt das Vorzeichen
            w = d[i] | d[i + 1] << 8; betrag = w & ((1 << vz) - 1)
            return -betrag if w >> vz & 1 else betrag
        self._senden(0xFE, 0x82, [R_IST, 15, *ids])
        return {i: {"pos": wort(d, 0, 15) * 2 * math.pi / 4096 - math.pi, "last": wort(d, 4, 10) / 10, "volt": d[6] / 10, "temp": d[7], "strom": wort(d, 13, 15) * 0.0065}
                for i, d in self._antworten(ids, 15).items()}

    def _alle_schreiben(self, adresse, werte):
        n = len(next(iter(werte.values())))
        self._senden(0xFE, 0x83, [adresse, n, *[b for i, w in werte.items() for b in (i, *w)]])

    def write_goal_position(self, ids, pos):
        schritte = {i: max(0, min(4095, round((p + math.pi) * 4096 / (2 * math.pi)))) for i, p in zip(ids, pos)}
        self._alle_schreiben(R_ZIEL, {i: (s & 0xFF, s >> 8) for i, s in schritte.items()})

    def disable_torque(self, ids):
        for _ in range(3): self._alle_schreiben(R_AUS, {i: (0,) for i in ids})      # der Bus quittiert nicht

    def schliessen(self): self.s.close()


class Halt(Exception):
    """Abbruch. stromlos: nicht zurückfahren (klemmt oder stumm), alle Servos aus."""
    def __init__(self, grund, stromlos=False): super().__init__(grund); self.stromlos = stromlos


class Vermessung:
    """Ein Durchgang. takt() einmal je Regeltakt; → True, solange er läuft."""

    def __init__(self, bus, ids, steh, grenzen, takt_hz):
        """ids: {Beingelenk: Servo-ID}, steh und grenzen in Gelenkgrad."""
        self.bus, self.ids, self.steh, self.grenzen, self.takt_hz = bus, ids, steh, grenzen, takt_hz
        self.namen, self.offen, self.register, self.ergebnis, self.temps = list(ids), list(ids), {}, {}, {}
        self.gelenk, self.abschnitt, self.plan, self.stumm, self.weit, self.boden, self.grund = None, None, None, 0, {}, 0, None
        self.temp_spur = {n: deque(maxlen=round(TEMP_S * takt_hz)) for n in self.namen}
        self.spur, self.folgt_nicht = [], 0                # (Zeit, Soll, Ist) des Testgelenks in den letzten FOLGT_S
        self.volt, self.volt_vorher, self.begonnen = None, None, False

    def stand(self, laeuft):
        return {"laeuft": laeuft, "gelenk": self.gelenk, "nr": min(len(self.ergebnis) + 1, len(self.namen)), "von": len(self.namen), "ergebnis": dict(self.ergebnis), "grund": self.grund}

    def boden_pruefen(self, fuesse):
        self.boden = self.boden + 1 if fuesse is None or any(fuesse) else 0
        return self.boden >= BODEN_TAKTE

    def register_takt(self):
        """Je Takt ein Servo, damit das Lesen keinen Takt aufhält. → True, wenn noch welche fehlen."""
        n = next((n for n in self.namen if str(self.ids[n]) not in self.register), None)
        if n is None: return False
        b = self.bus.register(self.ids[n])
        if b is None: raise Halt(f"Servo {self.ids[n]} antwortet nicht")
        self.register[str(self.ids[n])] = register_lesbar(b); return True

    def messen(self):
        """→ {ID: Werte} oder None, wenn ein Servo fehlt. Das Testgelenk antwortet zuerst: sein Zeitpunkt liegt am nächsten an t[0]."""
        n = [self.gelenk] * (self.gelenk is not None) + [x for x in self.namen if x != self.gelenk]
        w = self.bus.lesen_alle([self.ids[x] for x in n])
        if len(w) == len(n):
            self.stumm = 0
            for x, s in self.temp_spur.items(): s.append(w[self.ids[x]]["temp"])
            self.temps = {x: statistics.median_low(s) for x, s in self.temp_spur.items()}; return w
        self.stumm += 1
        if self.stumm >= STUMM_TAKTE: raise Halt("Servo antwortet nicht: " + ", ".join(str(self.ids[x]) for x in n if self.ids[x] not in w), stromlos=True)
        return None

    def pruefen(self, jetzt, w, ist, soll, volt):
        """ist, soll: {Beingelenk: Grad}. volt: Akku oder None (dann die Spannung am Servo)."""
        for n in self.namen:
            if abs(soll[n] - ist[n]) <= KLEMMT_GRAD: self.weit.pop(n, None)
            elif jetzt - self.weit.setdefault(n, jetzt) > KLEMMT_S: raise Halt(f"klemmt: {n} steht {abs(soll[n] - ist[n]):.1f}° neben dem Ziel", stromlos=True)
        if self.gelenk is not None:
            self.spur = [x for x in self.spur if jetzt - x[0] <= FOLGT_S] + [(jetzt, soll[self.gelenk], ist[self.gelenk])]
            weg = [max(w) - min(w) for w in list(zip(*self.spur))[1:]]
            self.folgt_nicht = self.folgt_nicht + 1 if weg[0] > FOLGT_SOLL and weg[1] < FOLGT_IST else 0
            if self.folgt_nicht >= FOLGT_TAKTE: raise Halt(f"klemmt: {self.gelenk} folgt dem Ziel nicht", stromlos=True)
            lo, hi = self.grenzen[self.gelenk]
            if not lo - HINTER_GRENZE <= ist[self.gelenk] <= hi + HINTER_GRENZE: raise Halt(f"{self.gelenk} steht hinter seiner Grenze ({ist[self.gelenk]:.1f}°)")
        heiss = max(self.temps, key=self.temps.get); grenze = MAX_TEMP if self.begonnen else START_TEMP - 1
        if self.temps[heiss] > grenze: raise Halt(f"{heiss} ist zu warm ({self.temps[heiss]} °C)")
        v = min(x["volt"] for x in w.values()) if volt is None else volt
        if v < MIN_VOLT: raise Halt(f"Akku zu leer ({v:.1f} V)")
        return v

    def naechstes(self):
        """→ (Gelenk, Abschnitt, {Beingelenk: Zielwinkel Grad}); None nach dem letzten Takt eines Gelenks."""
        self.begonnen = True
        if self.plan is None:
            while self.offen:
                self.gelenk, self.spur, self.folgt_nicht = self.offen.pop(0), [], 0
                try: mitte_und_hub(self.steh[self.gelenk], *self.grenzen[self.gelenk])
                except ValueError as e: self.ergebnis[self.gelenk] = str(e); continue
                self.plan = ziele(self.steh, self.grenzen, [self.gelenk], self.takt_hz); break
            else: self.gelenk = None; return None
        z = next(self.plan, None)
        if z is None: self.plan = None
        return z
