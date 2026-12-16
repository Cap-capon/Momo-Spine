#!/usr/bin/env python3
"""Schaltet die Bein-Servos stromlos. systemd ruft es nach jedem Ende des Rückenmarks auf (ExecStopPost), auch wenn es hängen blieb,
abstürzte oder abgeschossen wurde: dann halten die Servos sonst ihr letztes Ziel unter Strom und kein Reflex schützt sie.
Absichtlich ohne rueckenmark.py und ohne Gelenk-Datei, damit ein Fehler dort das Abschalten nicht verhindert."""
import json
import os
import sys
import time

BEINE = [20, 21, 22, 23, 24, 10, 11, 12, 13, 14]       # Servo-IDs wie in der Runtime; Hals und Kopf hängen am Jetson
HALS = [30, 31, 32, 33]


def main():
    k = {}
    try:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "rueckenmark.json"), encoding="utf-8") as f: k = json.load(f)
    except Exception as e: print("  Einstellungen nicht lesbar, nehme die Vorgabe:", repr(e)[:120], flush=True)
    ids = BEINE + ([] if k.get("hals_am_jetson", True) else HALS)
    import rustypot
    gesendet, ende = 0, time.monotonic() + 2.0
    while gesendet < 3 and time.monotonic() < ende:    # dreimal: der Bus quittiert nicht, ein Telegramm kann verloren gehen
        try:
            rustypot.feetech(k.get("bus_port", "/dev/ttyACM0"), 1000000).disable_torque(ids); gesendet += 1
        except (SystemExit, KeyboardInterrupt): raise
        except BaseException as e: print("  Servo-Bus:", repr(e)[:120], flush=True)   # rustypot wirft auch PanicException
        time.sleep(0.05)
    print(f"Servos stromlos, {gesendet}-mal gesendet" if gesendet else "Servos NICHT erreicht", flush=True)
    return 0 if gesendet else 1


if __name__ == "__main__":
    sys.exit(main())
