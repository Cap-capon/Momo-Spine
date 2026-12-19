"""Liest Beschleunigungs- und Tempo-Register der zehn Bein-Servos (STS3215), schreibt nie. Läuft auf dem Pi, nur bei angehaltenem
Rückenmark: zwei Programme am selben Servo-Bus stören sich gegenseitig. Ausgabe: JSON."""
import json, sys, time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
BEINE = {20: "left_hip_yaw", 21: "left_hip_roll", 22: "left_hip_pitch", 23: "left_knee", 24: "left_ankle",
         10: "right_hip_yaw", 11: "right_hip_roll", 12: "right_hip_pitch", 13: "right_knee", 14: "right_ankle"}
REGISTER = {"modell": (3, 2), "max_drehmoment": (16, 2), "p": (21, 1), "d": (22, 1), "i": (23, 1), "drehmoment_an": (40, 1),
            "beschleunigung": (41, 1), "tempo": (46, 2), "drehmoment_grenze": (48, 2), "sperre": (55, 1), "spannung_zehntel": (62, 1), "temperatur": (63, 1),
            "reg_80_bis_86": (80, 7)}                        # 85 = Beschleunigungs-Grenze, 86 = Faktor


def lesen(s, sid, reg, n):
    for _ in range(3):
        p = [sid, 4, 0x02, reg, n]                           # 0x02 = Lesen, der einzige Befehl in dieser Datei
        s.reset_input_buffer(); s.write(bytes([0xFF, 0xFF, *p, ~sum(p) & 0xFF]))
        a = s.read(6 + n)
        if len(a) == 6 + n and a[:3] == bytes([0xFF, 0xFF, sid]) and a[-1] == ~sum(a[2:-1]) & 0xFF: return list(a[5:-1])
        time.sleep(0.02)
    return None


def main():
    aus = {"zeit": time.strftime("%Y-%m-%d %H:%M:%S"), "servos": {}}
    with serial.Serial(PORT, 1000000, timeout=0.05) as s:
        for sid, name in BEINE.items():
            z = {"name": name}
            for r, (adr, n) in REGISTER.items():
                w = lesen(s, sid, adr, n)
                z[r] = w if w is None or n > 2 else w[0] if n == 1 else w[0] | w[1] << 8
            z["beschleunigung_max"], z["beschleunigung_faktor"] = z["reg_80_bis_86"][5:] if z["reg_80_bis_86"] else (None, None)
            aus["servos"][sid] = z
    print(json.dumps(aus, indent=1))
    return 0 if all(None not in (z["beschleunigung"], z["beschleunigung_max"]) for z in aus["servos"].values()) else 1


if __name__ == "__main__": sys.exit(main())
