#!/usr/bin/env python3
"""Welche Art, den BNO055 am Pi zu lesen, ist frei von Bitfehlern? Liest nur, schreibt nichts in den Chip. Das Rückenmark darf weiterlaufen:
jeder Zugriff ist eine ungeteilte I2C-Anfrage. Momo muss still stehen. Aufruf auf dem Pi: python3 sensor_messung.py  → JSON auf der Ausgabe.
Grund: Mit 1.3.9 ist die Beschleunigung ruhig, Drehrate x (Register 0x14) und Kurs (0x1A) springen weiter um 128 Schritte."""
import collections, ctypes, fcntl, glob, json, struct, subprocess, time

ADR, N, VERLAUF_S = 0x28, 300, 20.0
FELDER = {"beschleunigung": 0x08, "magnet": 0x0E, "drehrate": 0x14, "lage": 0x1A, "quaternion": 0x20, "linear": 0x28, "schwerkraft": 0x2E}


class Msg(ctypes.Structure): _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16), ("buf", ctypes.POINTER(ctypes.c_uint8))]
class Daten(ctypes.Structure): _fields_ = [("msgs", ctypes.POINTER(Msg)), ("nmsgs", ctypes.c_uint32)]


def lesen(f, reg, n):
    a, e = (ctypes.c_uint8 * 1)(reg), (ctypes.c_uint8 * n)()
    m = (Msg * 2)(Msg(ADR, 0, 1, a), Msg(ADR, 1, n, e))
    fcntl.ioctl(f, 0x0707, Daten(m, 2))                # I2C_RDWR: schreiben und lesen ohne Pause dazwischen
    return bytes(e)


def auswerten(reihe):
    """Je Byte: wie oft weicht es vom häufigsten Wert um genau ein hohes Bit ab (Bit 7 im unteren, Bit 4–7 im oberen Byte)?"""
    aus = []
    for i in range(len(reihe[0])):
        z = collections.Counter(r[i] & (0x80 if i % 2 == 0 else 0xF0) for r in reihe)
        aus.append(len(reihe) - z.most_common(1)[0][1])
    return aus


def kurz(*b):
    try: return subprocess.run(b, capture_output=True, text=True, timeout=5).stdout.strip()[:600]
    except Exception as e: return repr(e)


def messen():
    arten, fehler, t = collections.defaultdict(list), collections.Counter(), collections.Counter()
    with open("/dev/i2c-1", "r+b", buffering=0) as f:
        def hole(name, reg, n, weg):
            t0 = time.perf_counter()
            try: arten[name].append(lesen(f, reg, n)[weg:])
            except OSError as e: fehler[f"{name}: {e.errno}"] += 1
            t[name] += time.perf_counter() - t0
        for _ in range(N):                             # reihum, damit alle Arten dieselbe Lage sehen
            for feld, reg in FELDER.items():
                for vor in (0, 1, 2, 6): hole(f"{feld} vor{vor}", reg - vor, 6 + vor, vor)
            hole("block ab 0x08", 0x08, 45, 0); hole("block ab 0x07", 0x07, 46, 1); hole("block ab 0x00", 0x00, 53, 8)
            time.sleep(0.004)
        einzel = [lesen(f, 0x3D, 1)[0] for _ in range(50)]
        # Zeitverlauf mit rund 100 Hz (Beschleunigung, Kompass, Drehrate, Lage): Schwingt Momo wirklich, oder springen nur einzelne Werte?
        verlauf, t0 = [], time.perf_counter()
        while (jetzt := time.perf_counter() - t0) < VERLAUF_S:
            try: verlauf.append([round(jetzt, 4), lesen(f, 0x07, 25)[1:].hex()])
            except OSError as e: fehler[f"verlauf: {e.errno}"] += 1
    return {"abweichungen": {k: auswerten(v) for k, v in arten.items()}, "beispiele": {k: [struct.unpack(f"<{len(r) // 2}h", r[:len(r) // 2 * 2]) for r in v[:4]] for k, v in arten.items()},
            "ms": {k: round(v / N * 1000, 2) for k, v in t.items()}, "fehler": dict(fehler), "verlauf": verlauf,
            "roh": {k: [r.hex() for r in v] for k, v in arten.items() if k.startswith(("drehrate", "lage", "beschleunigung"))}, "betriebsart": dict(collections.Counter(map(str, einzel)))}


if __name__ == "__main__":
    e = {"n": N, **messen()}
    e["system"] = {"kernel": kurz("uname", "-r"), "i2c": kurz("sh", "-c", "grep -hiE 'i2c' /boot/config.txt /boot/firmware/config.txt 2>/dev/null"),
                   "overlays": kurz("sh", "-c", "ls /boot/overlays/i2c-gpio.dtbo /boot/firmware/overlays/i2c-gpio.dtbo 2>/dev/null"), "busse": glob.glob("/dev/i2c-*"),
                   "takt_hz": kurz("sh", "-c", "od -An -tu1 /sys/class/i2c-adapter/i2c-1/of_node/clock-frequency"), "last": kurz("cat", "/proc/loadavg"),
                   "pakete": kurz("sh", "-c", "ls -d ~/momo/*/lib/python3*/site-packages/*lgpio* ~/.venv*/lib/python3*/site-packages/*gpio* 2>/dev/null; python3 -c 'import lgpio' && echo lgpio")}
    print(json.dumps(e, ensure_ascii=False))
