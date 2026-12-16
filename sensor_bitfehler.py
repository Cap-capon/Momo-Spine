"""Auf dem Mac: zählt in einer Messung von sensor_messung.py die Sprünge um 128 Schritte (falsch gelesenes Bit 7). Aufruf: … datei.json"""
import json, struct, sys


def anteil(pfad):
    with open(pfad, encoding="utf-8") as f: v = json.load(f)["verlauf"]
    R, falsch = [struct.unpack("<12h", bytes.fromhex(h)) for _, h in v], 0
    if len(R) < 500: raise ValueError("zu wenige Werte")
    for a, b in zip(R, R[1:]): falsch += any(abs(abs(a[i] - b[i]) - 128) <= 8 or abs(a[i] - b[i]) > 5000 for i in (0, 6, 9))
    return 100 * falsch / (len(R) - 1), len(R)


if __name__ == "__main__":
    p, n = anteil(sys.argv[1]); print(f"{p:.1f} {n}")
