#!/usr/bin/env python3
"""Läuft auf dem Pi (als root): stellt den Anschluss des Lagesensors um.
an: Der I2C-Teil des Pi wartet nicht, wenn der BNO055 den Takt anhält, und liest dann ein Bit falsch. Der Kernel-Treiber i2c-gpio macht den Takt selbst und wartet. Gleiche Pins (GPIO 2
    und 3, dort sitzen die Pull-ups des Pi), gleiche Nummer /dev/i2c-1, deshalb ändert sich für das Rückenmark nichts.
zurueck: alte config.txt wieder hin.   pruefen: antwortet der Sensor auf /dev/i2c-1?
Wirkt nach einem Neustart des Pi."""
import ctypes, fcntl, os, shutil, sys

CONFIG = os.environ.get("MOMO_CONFIG", "/boot/firmware/config.txt"); ALT = CONFIG + ".momo_vor_sensor"
BLOCK = ("\n[all]\n# Momo Lagesensor: Takt per Software, damit der Pi auf den BNO055 wartet\n"
         "dtoverlay=i2c-gpio,bus=1,i2c_gpio_sda=2,i2c_gpio_scl=3,i2c_gpio_delay_us=2\n")


def schreiben(text):
    with open(CONFIG + ".neu", "w", encoding="utf-8") as f: f.write(text); f.flush(); os.fsync(f.fileno())
    os.replace(CONFIG + ".neu", CONFIG); os.sync()


def an():
    with open(CONFIG, encoding="utf-8") as f: t = f.read()
    if "dtoverlay=i2c-gpio,bus=1," in t: return print("schon")
    if not any(os.path.exists(os.path.join(os.path.dirname(CONFIG), "overlays", n)) for n in ("i2c-gpio.dtbo",)): sys.exit("Treiber i2c-gpio fehlt auf dem Pi")
    zeilen, treffer = [], 0
    for z in t.splitlines():
        if z.replace(" ", "").startswith(("dtparam=i2c_arm=on", "dtparam=i2c=on", "dtparam=i2c1=on")): z = "#momo " + z; treffer += 1
        zeilen.append(z)
    if not treffer: sys.exit("config.txt sieht anders aus als erwartet, nichts geändert")
    shutil.copy2(CONFIG, ALT); schreiben("\n".join(zeilen) + "\n" + BLOCK); print("neu")


def zurueck():
    if not os.path.exists(ALT): sys.exit("keine Sicherung da")
    with open(ALT, encoding="utf-8") as f: schreiben(f.read())
    print("zurueck")


def pruefen():
    class Msg(ctypes.Structure): _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16), ("buf", ctypes.POINTER(ctypes.c_uint8))]
    class Daten(ctypes.Structure): _fields_ = [("msgs", ctypes.POINTER(Msg)), ("nmsgs", ctypes.c_uint32)]
    a, e = (ctypes.c_uint8 * 1)(0), (ctypes.c_uint8 * 1)()
    with open("/dev/i2c-1", "r+b", buffering=0) as f: fcntl.ioctl(f, 0x0707, Daten((Msg * 2)(Msg(0x28, 0, 1, a), Msg(0x28, 1, 1, e)), 2))
    with open("/sys/class/i2c-dev/i2c-1/name") as f: name = f.read().strip()
    print(f"sensor {e[0]:#x} an {name}"); sys.exit(0 if e[0] == 0xA0 else 1)


if __name__ == "__main__": {"an": an, "zurueck": zurueck, "pruefen": pruefen}[sys.argv[1]]()
