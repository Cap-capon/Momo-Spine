#!/usr/bin/env python3
"""Erstes Bit beim Lesen falsch als 1: ohne SicherLesen springen die Werte um 128, mit nie.
Dazu die Betriebsart (1.3.8): vor 0x3D liegt ein reserviertes Register, ein Zugriff ab dort liefert nur Nullen."""
import struct, sys
import rueckenmark as R

REG = bytearray(256)
REG[0x00], REG[0x3D] = 0xA0, 0x0C
WERTE = {0x08: (-192, 949, -70), 0x14: (-2, 1, 0), 0x1A: (5406, -193, -1513), 0x55: (12, -7, 3)}
for r, w in WERTE.items(): REG[r:r + 6] = struct.pack("<hhh", *w)

class Geraet:
    n = schrieb = 0
    def __enter__(s): return s
    def __exit__(s, *a): return False
    def write(s, b): s.schrieb = bytes(b)
    def write_then_readinto(s, aus, ein, *, out_start=0, out_end=None, in_start=0, in_end=None):
        r, e = aus[out_start], len(ein) if in_end is None else in_end
        ein[in_start:e] = REG[r:r + e - in_start] if r != 0x3C else bytes(e - in_start)
        s.n += 1
        if s.n % 2: ein[in_start] |= 0x80

def lesen(g, r, n=6):                                      # wie adafruit_register.Struct: derselbe Puffer für Register und Antwort
    b = bytearray(1 + n); b[0] = r
    with g as i2c: i2c.write_then_readinto(b, b, out_end=1, in_start=1)
    return bytes(b[1:])

schlecht = 0
def check(n, ok, x=""):
    global schlecht; schlecht += not ok; print("  ok   " if ok else "  ✗    ", n, "" if ok else x)

roh, mit = Geraet(), R.SicherLesen(Geraet())
for r, w in WERTE.items():
    ohne = {struct.unpack("<hhh", lesen(roh, r)) for _ in range(10)}
    gut = {struct.unpack("<hhh", lesen(mit, r)) for _ in range(10)}
    check(f"Register {r:#04x}: mit SicherLesen immer richtig", gut == {w}, gut)
    if r in (0x08, 0x1A): check(f"Register {r:#04x}: ohne SicherLesen springt der erste Wert um 128", len(ohne) == 2 and max(ohne)[0] - min(ohne)[0] == 128, ohne)
check("Kennung des Chips", {lesen(mit, 0, 1)[0] for _ in range(4)} == {0xA0})
check("Betriebsart kommt nie als 0 (Einstellmodus) zurück", {lesen(mit, 0x3D, 1)[0] & 0x0F for _ in range(6)} == {0x0C})

class Chip:
    def __init__(s, stur=False): s.m, s.stur = 0, stur
    mode = property(lambda s: s.m, lambda s, w: None if s.stur else setattr(s, "m", w))
c = Chip(); R.chip_misst(c); check("Im Einstellmodus hängender Chip wird zurück auf Messen gestellt", c.mode == R.NDOF)
try: R.chip_misst(Chip(stur=True)); gemeldet = False
except RuntimeError: gemeldet = True
check("Bleibt er hängen, wird das gemeldet", gemeldet)
with mit as i2c: i2c.write(b"\x3d\x0c")
check("Schreiben unverändert", mit.geraet.schrieb == b"\x3d\x0c")
print("ALLES GRÜN" if not schlecht else f"{schlecht} FEHLER"); sys.exit(bool(schlecht))
