#!/usr/bin/env python3
"""vital.py – Vitalwerte eines Rechners von Momo: Strom, Speicher, Auslastung, Temperatur, was läuft.

Läuft auf dem Jetson als Teil der Live-Ansicht (momo_blick.py: Seite /vital, Daten /vital.json) und allein auf dem
Rückenmark (Raspberry Pi Zero 2 W):   python3 vital.py --dienst 8081     → http://<pi>:8081/vital.json
Der Jetson holt die Werte des Rückenmarks von der Adresse in MOMO_RUECKENMARK (z. B. http://100.x.y.z:8081) und zeigt
beide nebeneinander. Ohne diese Adresse steht dort „nicht verbunden“.

Gelesen wird nur aus /proc und /sys (keine Zusatzpakete, kein sudo):
  Strom     Jetson: INA3221 auf der Trägerplatine (hwmon „ina3221“: VDD_IN = alles, was das Modul zieht)   # MESSEN am Gerät
            Raspberry Pi: kein Stromsensor an Bord; gemeldet wird nur „Unterspannung ja/nein“ (vcgencmd get_throttled)
  Speicher  /proc/meminfo (belegt = gesamt − verfügbar), Auslagerung
  CPU       /proc/stat (Anteil seit der letzten Messung), GPU: Auslastung aus sysfs (Jetson)
  Wärme     /sys/class/thermal
  Prozesse  /proc/<pid>: die größten nach Arbeitsspeicher, mit CPU-Anteil
  Dienste   systemctl is-active (momo, momo-suche)
  Netz      Adressen (ip), WLAN-Name, Empfang und Verbindungsrate (iw), Durchsatz je Schnittstelle (/sys/class/net)
Verlauf: die letzten 15 Minuten im Arbeitsspeicher (alle 5 s), nichts wird gespeichert.
"""
import glob, hmac, json, os, re, secrets, socket, subprocess, sys, threading, time, urllib.error, urllib.request

TAKT = 5.0
VERLAUF = []                    # [(zeit, watt, ram_mb, cpu_pct, gpu_pct, temp_c)]
STAND = {}
DIENSTE = [d for d in os.environ.get("MOMO_VITAL_DIENSTE", "momo,momo-suche").split(",") if d]
RUECKENMARK = os.environ.get("MOMO_RUECKENMARK", "").rstrip("/")
_alt = {"cpu": None, "proz": {}, "t": 0.0}
HZ = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100


def _lies(pfad, typ=str):
    try:
        with open(pfad) as f: return typ(f.read().strip())
    except (OSError, ValueError):
        return None


def leistung():
    """Stromschienen aus INA3221/INA226 (hwmon). → [{"name", "volt", "ampere", "watt"}], Gesamtleistung zuerst (VDD_IN)."""
    raus = []
    for hw in sorted(glob.glob("/sys/class/hwmon/hwmon*")):
        if not re.match(r"ina", _lies(hw + "/name") or ""): continue
        for lab in sorted(glob.glob(hw + "/in*_label")):
            nr = re.search(r"in(\d+)_label", lab).group(1)
            name, mv, ma = _lies(lab), _lies(f"{hw}/in{nr}_input", float), _lies(f"{hw}/curr{nr}_input", float)
            if not name or mv is None or ma is None or name.lower().startswith("sum"): continue
            raus.append({"name": name, "volt": round(mv / 1000, 2), "ampere": round(ma / 1000, 3), "watt": round(mv * ma / 1e6, 2)})
    raus.sort(key=lambda r: (0 if r["name"].upper() == "VDD_IN" else 1, r["name"]))
    return raus


def unterspannung():
    """Raspberry Pi: Unterspannung/Drosselung laut Firmware. → {"jetzt": bool, "seit_start": bool} oder None."""
    try:
        r = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2).stdout
        w = int(r.strip().split("=")[1], 16)
        return {"jetzt": bool(w & 0x1), "seit_start": bool(w & 0x10000), "gedrosselt": bool(w & 0x4)}
    except Exception:
        return None


MODULE = {"p3767-0000": "Orin NX 16 GB", "p3767-0001": "Orin NX 8 GB", "p3767-0003": "Orin Nano 8 GB",
          "p3767-0004": "Orin Nano 4 GB", "p3767-0005": "Orin Nano 8 GB (Dev-Kit)"}


def modul():
    """Welches Gehirn-Modul steckt, Leistungsmodus, Software-Stand.
    Liest nur Dateien, kein sudo: Gerätebaum, /var/lib/nvpmodel/status + /etc/nvpmodel.conf, /etc/nv_tegra_release, GPU-devfreq."""
    comp = (_lies("/proc/device-tree/compatible") or "").replace("\0", " ")
    nr = next((m for m in MODULE if m in comp), None)
    if not nr and "p3767" not in comp: return None                       # kein Jetson (z. B. Rückenmark)
    raus = {"name": MODULE.get(nr, nr or "Jetson"), "nummer": nr, "super": "super" in comp}
    conf = os.path.realpath("/etc/nvpmodel.conf"); raus["profil"] = os.path.basename(conf) if os.path.exists(conf) else None
    st = _lies("/var/lib/nvpmodel/status") or ""
    m = re.search(r"pmode:(\d+)", st)
    if m:
        pid = int(m.group(1)); raus["modus_id"] = pid
        try:
            namen = dict((int(a), b) for a, b in re.findall(r"POWER_MODEL ID=(\d+) NAME=([A-Za-z0-9_]+)", open(conf).read()))
            raus["modus"] = namen.get(pid)
        except OSError:
            pass
    rel = _lies("/etc/nv_tegra_release") or ""
    m = re.search(r"R(\d+) \(release\), REVISION: ([\d.]+)", rel)
    if m: raus["l4t"] = f"R{m.group(1)}.{m.group(2)}"
    g = (glob.glob("/sys/class/devfreq/*gpu*") or [None])[0]
    if g:
        raus["gpu_max_mhz"] = (_lies(g + "/max_freq", int) or 0) // 1000000 or None
        hw = (_lies(g + "/available_frequencies") or "").split()
        raus["gpu_hw_mhz"] = int(hw[-1]) // 1000000 if hw else None
    raus["cpu_max_mhz"] = (_lies("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq", int) or 0) // 1000 or None
    return raus


def speicher():
    m = {}
    try:
        with open("/proc/meminfo") as f:
            for z in f:
                k, v = z.split(":"); m[k] = int(v.split()[0]) // 1024
    except OSError:
        return {}
    return {"gesamt": m.get("MemTotal", 0), "belegt": m.get("MemTotal", 0) - m.get("MemAvailable", 0), "frei": m.get("MemAvailable", 0),
            "swap_gesamt": m.get("SwapTotal", 0), "swap_belegt": m.get("SwapTotal", 0) - m.get("SwapFree", 0)}


def cpu():
    """Auslastung aller Kerne zusammen seit dem letzten Aufruf, in Prozent."""
    try:
        with open("/proc/stat") as f: w = [int(x) for x in f.readline().split()[1:8]]
    except (OSError, ValueError):
        return None
    alt, _alt["cpu"] = _alt["cpu"], w
    if not alt: return None
    d = [a - b for a, b in zip(w, alt)]; ges = sum(d)
    return round(100 * (ges - d[3] - d[4]) / ges, 1) if ges > 0 else 0.0


def gpu():
    for p in ["/sys/devices/platform/gpu.0/load", "/sys/devices/gpu.0/load"] + glob.glob("/sys/devices/platform/bus@0/*gpu*/load") \
            + glob.glob("/sys/class/devfreq/*gpu*/device/load") + glob.glob("/sys/devices/platform/*gpu*/load"):
        v = _lies(p, int)
        if v is not None: return round(v / 10, 1)                # Jetson meldet 0…1000
    return None


def waerme():
    raus = []
    for z in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
        t, name = _lies(z + "/temp", int), _lies(z + "/type") or os.path.basename(z)
        if t is not None and 0 < t < 150000: raus.append({"name": name.replace("-thermal", "").replace("_thermal", ""), "grad": round(t / 1000, 1)})
    return raus


def platte():
    raus = []
    for ort in ("/", "/opt/momo"):
        try:
            s = os.statvfs(ort); ges = s.f_blocks * s.f_frsize / 1e9; frei = s.f_bavail * s.f_frsize / 1e9
            if not any(abs(r["gesamt"] - round(ges, 1)) < 0.05 for r in raus):
                raus.append({"ort": ort, "gesamt": round(ges, 1), "belegt": round(ges - frei, 1)})
        except OSError:
            pass
    return raus


def prozesse(n=14):
    """Die größten Prozesse nach Arbeitsspeicher. CPU-Anteil seit dem letzten Aufruf (100 % = ein Kern)."""
    jetzt, neu, liste = time.monotonic(), {}, []
    dt = jetzt - _alt["t"] if _alt["t"] else 0.0
    for d in glob.glob("/proc/[0-9]*"):
        pid = d[6:]
        try:
            with open(d + "/stat") as f: st = f.read()
            teil = st[st.rindex(")") + 2:].split()
            ticks, rss = int(teil[11]) + int(teil[12]), int(teil[21]) * os.sysconf("SC_PAGE_SIZE") // (1024 * 1024)
            neu[pid] = ticks
            if rss < 8: continue
            with open(d + "/cmdline", "rb") as f: cmd = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
            name = st[st.index("(") + 1:st.rindex(")")]
            liste.append({"pid": int(pid), "name": name, "befehl": _kurz(cmd) or name, "ram": rss,
                          "cpu": round(100 * (ticks - _alt["proz"].get(pid, ticks)) / HZ / dt, 1) if dt > 0 else 0.0})
        except (OSError, ValueError, IndexError):
            continue
    _alt["proz"], _alt["t"] = neu, jetzt
    liste.sort(key=lambda p: -p["ram"])
    return liste[:n]


def _kurz(cmd):
    """Befehlszeile lesbar kürzen, ohne Geheimnisse: nur Programm und Hauptdatei bzw. Modellname, keine weiteren Argumente."""
    t = cmd.split()
    if not t: return ""
    prog = os.path.basename(t[0])
    if prog.startswith("python") and len(t) > 1:
        ziel = next((x for x in t[1:] if not x.startswith("-")), "")
        return f"python {'-m ' + t[t.index('-m') + 1] if '-m' in t and t.index('-m') + 1 < len(t) else os.path.basename(ziel)}"
    for schalter in ("-m", "--model"):
        if schalter in t and t.index(schalter) + 1 < len(t): return f"{prog} ({os.path.basename(t[t.index(schalter) + 1])})"
    return prog


def dienste():
    raus = []
    for d in DIENSTE:
        try: z = subprocess.run(["systemctl", "is-active", d], capture_output=True, text=True, timeout=3).stdout.strip() or "unbekannt"
        except Exception: z = "unbekannt"
        raus.append({"name": d, "zustand": {"active": "läuft", "inactive": "aus", "failed": "abgestürzt", "activating": "startet"}.get(z, z)})
    return raus


def _aus(befehl, t=2):
    try: return subprocess.run(befehl, capture_output=True, text=True, timeout=t).stdout
    except Exception: return ""


def netz():
    """Netzwerk: Schnittstellen mit Adresse und Durchsatz, WLAN-Name, Empfang, Verbindungsrate.
    → {"schnittstellen": [{name, art, zustand, ip, rx_kbs, tx_kbs}], "wlan": {name, ssid, signal_dbm, guete, rate_mbit, band} | None,
       "rx_kbs", "tx_kbs"}"""
    jetzt, alt = time.monotonic(), _alt.setdefault("netz", {})
    dt = jetzt - alt.get("t", jetzt)
    ips = {}
    for z in _aus(["ip", "-4", "-o", "addr"]).splitlines():
        t = z.split()
        if len(t) >= 4: ips.setdefault(t[1], []).append(t[3].split("/")[0])
    liste, wlan, sum_rx, sum_tx, neu = [], None, 0.0, 0.0, {"t": jetzt}
    try: namen = sorted(os.listdir("/sys/class/net"))
    except OSError: namen = []
    for n in namen:
        if n == "lo": continue
        rx, tx = _lies(f"/sys/class/net/{n}/statistics/rx_bytes", int) or 0, _lies(f"/sys/class/net/{n}/statistics/tx_bytes", int) or 0
        neu[n] = (rx, tx); a = alt.get(n)
        rxk = round((rx - a[0]) / 1024 / dt, 1) if a and dt > 0 else 0.0
        txk = round((tx - a[1]) / 1024 / dt, 1) if a and dt > 0 else 0.0
        ist_wlan = os.path.isdir(f"/sys/class/net/{n}/wireless") or os.path.isdir(f"/sys/class/net/{n}/phy80211")
        art = "WLAN" if ist_wlan else "Tailscale" if n.startswith("tailscale") else "Kabel" if n.startswith(("eth", "en")) else "USB" if n.startswith(("usb", "rndis", "l4tbr")) else "virtuell"
        zustand = _lies(f"/sys/class/net/{n}/operstate") or "?"
        if not ips.get(n) and zustand != "up" and art in ("virtuell", "USB"): continue
        liste.append({"name": n, "art": art, "zustand": {"up": "verbunden", "down": "aus", "unknown": "an"}.get(zustand, zustand),
                      "ip": ", ".join(ips.get(n, [])) or "–", "rx_kbs": rxk, "tx_kbs": txk})
        if art in ("WLAN", "Kabel"): sum_rx += rxk; sum_tx += txk
        if ist_wlan and wlan is None:
            roh = _aus(["iw", "dev", n, "link"])
            g = lambda muster: (re.search(muster, roh) or [None, None])[1]
            ssid, sig, rate, freq = g(r"SSID: (.+)"), g(r"signal: (-?\d+)"), g(r"tx bitrate: ([\d.]+)"), g(r"freq: (\d+)")
            if not ssid: ssid = _aus(["iwgetid", "-r", n]).strip() or None
            if sig is None:
                for z in (_lies("/proc/net/wireless") or "").splitlines():
                    if z.strip().startswith(n + ":"):
                        try: sig = str(int(float(z.split()[3])))
                        except (ValueError, IndexError): pass
            dbm = int(sig) if sig is not None else None
            wlan = {"name": n, "ssid": ssid, "signal_dbm": dbm, "guete": None if dbm is None else max(0, min(100, 2 * (dbm + 100))),
                    "rate_mbit": float(rate) if rate else None, "band": None if not freq else ("2,4 GHz" if int(freq) < 3000 else "5 GHz" if int(freq) < 5900 else "6 GHz")}
    _alt["netz"] = neu
    return {"schnittstellen": liste, "wlan": wlan, "rx_kbs": round(sum_rx, 1), "tx_kbs": round(sum_tx, 1)}


# Auf dem Pi (python3 vital.py --dienst 8081, Dienst momo-vital): nur Grundwerte, ohne Prozesse, Dienste und Netz. Das spart Rechenzeit neben
# der Lauf-Policy und gibt WLAN-Name und Adressen nicht ohne Anmeldung ins Netz.
SCHLANK = False
PI_FELDER = ("modell", "zeit", "laufzeit_s", "leistung", "unterspannung", "speicher", "cpu", "kerne", "waerme", "platte", "last")


def sammeln():
    """Alle Werte jetzt. → dict (auch als JSON für /vital.json)."""
    try: laufzeit = float(open("/proc/uptime").read().split()[0])
    except (OSError, ValueError): laufzeit = 0.0
    modell = (_lies("/proc/device-tree/model") or "").replace("\0", "") or (_lies("/sys/firmware/devicetree/base/model") or "").replace("\0", "")
    le, sp, w = leistung(), speicher(), waerme()
    d = {"rechner": socket.gethostname(), "modell": modell, "zeit": time.strftime("%d.%m.%Y %H:%M:%S"), "laufzeit_s": int(laufzeit),
         "leistung": le, "unterspannung": unterspannung(), "speicher": sp, "cpu": cpu(), "kerne": os.cpu_count(), "gpu": gpu(),
         "waerme": w, "platte": platte(), "modul": modul(),
         "last": [round(x, 2) for x in os.getloadavg()] if hasattr(os, "getloadavg") else None}
    if not SCHLANK: d.update({"prozesse": prozesse(), "dienste": dienste(), "netz": netz()})
    return d


def _lauf():
    while True:
        try:
            d = sammeln()
            watt = d["leistung"][0]["watt"] if d["leistung"] else None
            heiss = max((x["grad"] for x in d["waerme"]), default=None)
            nz = d.get("netz") or {}
            VERLAUF.append((time.strftime("%H:%M:%S"), watt, d["speicher"].get("belegt"), d["cpu"], d["gpu"], heiss,
                            round(nz.get("rx_kbs", 0) + nz.get("tx_kbs", 0), 1)))
            del VERLAUF[:-int(900 / TAKT)]
            d["verlauf"] = [list(v) for v in VERLAUF]
            STAND.clear(); STAND.update(d)
            if RUECKENMARK and time.time() - PI.get("_t", 0.0) >= PI_TAKT:
                if not pi_holen().get("fehlt"): mitschriften_holen()
        except Exception as e:
            print("  Vitalwerte:", repr(e)[:120])
        time.sleep(TAKT)


def starten():
    threading.Thread(target=_lauf, daemon=True).start()
    if os.path.exists("/etc/nv_tegra_release"):        # nur auf dem Jetson: auf dem Pi gehört der Bein-Bus dem Rückenmark
        threading.Thread(target=_akku_lauf, daemon=True).start()


# Schlüssel für vital.json des Pi. Der Pi erzeugt ihn selbst beim ersten
# Start; der Jetson bekommt ihn über die Kabel-Leitung zum Rückenmark (Werkstatt „vital_schluessel“, ab Rückenmark 1.3.17), nie übers Netz.
SCHLUESSEL_DATEI = os.environ.get("MOMO_VITAL_SCHLUESSEL", os.path.join(os.path.dirname(os.path.abspath(__file__)), "vital_schluessel"))
KOPF = "X-Momo-Schluessel"
_VS = [None]


def schluessel(datei=SCHLUESSEL_DATEI):
    """Schlüssel lesen, beim ersten Mal anlegen (nur für den Nutzer lesbar). Gleiche Regel wie rueckenmark.vital_schluessel.
    → str oder None (dann liefert der Dienst nur 401)."""
    for _ in range(2):
        try:
            with open(datei, encoding="utf-8") as f: s = f.read().strip()
            if s: return s
        except FileNotFoundError: pass
        except OSError: return None
        try:
            tmp = f"{datei}.{os.getpid()}"
            fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            try: os.write(fd, secrets.token_hex(32).encode())
            finally: os.close(fd)
            try: os.link(tmp, datei)                   # nur, wenn noch keiner da ist (Rückenmark und vital.py starten zugleich)
            except FileExistsError: pass
            finally: os.unlink(tmp)
        except OSError: return None
    return None


def _schluessel_holen():
    try:
        import bewegung_werkstatt as BW
        a = BW._W[0]._frage({"t": "werkstatt", "op": "vital_schluessel"}) if BW._W else None
        return (a or {}).get("schluessel") or None
    except Exception: return None


def rueckenmark():
    """Werte des Rückenmarks (Raspberry Pi) holen. → dict oder {"fehlt": Grund}."""
    if not RUECKENMARK: return {"fehlt": "Adresse nicht gesetzt (MOMO_RUECKENMARK). Auf dem Raspberry muss „python3 vital.py --dienst 8081“ laufen."}
    for versuch in range(2):
        r_ = urllib.request.Request(RUECKENMARK + "/vital.json", headers={KOPF: _VS[0]} if _VS[0] else {})
        try:
            with urllib.request.urlopen(r_, timeout=2.5) as r: return json.loads(r.read().decode())
        except urllib.error.HTTPError as e:
            if e.code != 401: return {"fehlt": f"Rückenmark antwortet mit Fehler {e.code}"}
            if versuch == 0 and (s := _schluessel_holen()): _VS[0] = s; continue
            return {"fehlt": "Rückenmark verlangt einen Schlüssel, die Leitung zum Rückenmark liefert keinen (Rückenmark älter als 1.3.17 oder Leitung ab)"}
        except Exception as e:
            return {"fehlt": f"nicht erreichbar unter {RUECKENMARK} ({type(e).__name__})"}


def netz_satz():
    """Ein Satz für Momos Lage: in welchem Netz er ist und welche Adressen er hat (für Fragen wie „Welche IP hast du?“)."""
    n = STAND.get("netz") or {}
    w, teile = n.get("wlan"), []
    if w and w.get("ssid"):
        g = w.get("guete")
        teile.append(f"Du bist im WLAN „{w['ssid']}“" + (f", Empfang {w['signal_dbm']} dBm ({'sehr gut' if g >= 70 else 'gut' if g >= 50 else 'mäßig' if g >= 30 else 'schwach'})" if g is not None else "")
                     + (f", Verbindungsrate {w['rate_mbit']:.0f} Megabit pro Sekunde" if w.get("rate_mbit") else "") + ".")
    for x in n.get("schnittstellen", []):
        if x.get("ip") and x["ip"] != "–": teile.append(f"Deine Adresse über {x['art']} ist {x['ip']}.")
    return " ".join(teile)


# ------------------------------------------------------------------ Akku
# Der eigentliche Akkufühler (INA226) hängt am Rückenmark. Solange der nichts liefert, lesen wir die Spannung, die die
# Arm-Servos melden: der 12-V-Bus der Arme hängt direkt am Akku (Anschlussplan S12). Nur lesen (Register 0x3E), nie
# schreiben, nie den Port der Antennen-Steuerung anfassen. Laden oder Netzteil sind so nicht erkennbar (Ladebuchse sitzt
# vor dem INA226, direkt am BMS). 3S Li-Ion: Leerlaufspannung je Zelle wie im Rückenmark.
ZELLE_OCV = [(3.20, 0), (3.40, 5), (3.50, 10), (3.60, 20), (3.70, 35), (3.80, 50), (3.90, 65), (4.00, 80), (4.10, 90), (4.20, 100)]
AKKU_ZELLEN = 3
AKKU_IDS = (1, 50, 51, 52, 53, 54, 60, 61, 62, 63, 64)
AKKU_TAKT = 30.0
AKKU = {}


def akku_prozent(volt, zellen=AKKU_ZELLEN):
    u = volt / zellen
    if u <= ZELLE_OCV[0][0]: return 0
    for (u1, p1), (u2, p2) in zip(ZELLE_OCV, ZELLE_OCV[1:]):
        if u <= u2: return int(round(p1 + (p2 - p1) * (u - u1) / (u2 - u1)))
    return 100


def _servo_spannungen():
    """Spannung je Arm-Servo über alle Bus-Adapter (1a86:55d3) außer dem der Antennen. → {port: {id: volt}}"""
    from serial.tools import list_ports
    from feetech import Bus, R_SPANNUNG
    ant = getattr(sys.modules.get("antennen"), "AKTIV_PORT", None)
    hals = getattr(sys.modules.get("hals"), "AKTIV_PORT", None)     # Hals-Steuerung schreibt 30-mal je Sekunde
    arme_ = sys.modules.get("arme")                                 # Arm-Steuerung schreibt ebenfalls 30-mal je Sekunde:
    arm_p, arm_i = getattr(arme_, "AKTIV_PORT", None), getattr(arme_, "AKTIV", None)   # über ihren Bus lesen, nicht dazwischen
    raus = {}
    for p in sorted(x.device for x in list_ports.comports() if (x.vid, x.pid) == (0x1A86, 0x55D3)):
        if p in (ant, hals): continue
        if arm_p and p == arm_p:
            try: d_ = arm_i.spannungen(AKKU_IDS) if arm_i is not None else {}
            except Exception: d_ = {}
            if d_: raus[p] = d_
            continue
        try: b = Bus(p, timeout=0.02)
        except (SystemExit, Exception): continue
        try:
            for i in AKKU_IDS:
                v = b.lesen_u8(i, R_SPANNUNG)
                if v: raus.setdefault(p, {})[i] = v / 10.0
        except Exception: pass
        finally:
            try: b.s.close()
            except Exception: pass
    return raus


def akku_messen():
    try: sp = _servo_spannungen()
    except Exception as e:
        AKKU.clear(); AKKU.update({"fehlt": f"Servo-Bus nicht lesbar ({type(e).__name__})", "zeit": time.strftime("%H:%M:%S")}); return
    alle = [v for d in sp.values() for v in d.values()]
    d = {"zeit": time.strftime("%H:%M:%S"), "quelle": "Servo-Bus der Arme (Schätzung, ohne Strom)", "busse": {p: max(x.values()) for p, x in sp.items()}}
    if not alle:
        d["fehlt"] = "kein Arm-Servo antwortet, kein Akkuwert"
    elif max(alle) < 9.0:
        d["fehlt"] = f"nur der 6-V-Bus antwortet ({max(alle):.1f} V), daran ist der Akku nicht ablesbar"
    else:
        v = max(alle); d.update({"volt": round(v, 1), "prozent": akku_prozent(v)})
    AKKU.clear(); AKKU.update(d)


AKKU_START_S = 60.0                # erst nach dem Start lesen: beim Start suchen Antennen und Hals ihre Adapter


def _akku_lauf():
    time.sleep(AKKU_START_S)
    while True:
        akku_messen(); time.sleep(AKKU_TAKT)


def akku_uart():
    """Akku aus dem Zustand, den das Rückenmark über den UART schickt. → dict oder None."""
    try:
        import rueckenmark_leitung
        return rueckenmark_leitung.akku_aus_zustand()
    except Exception:
        return None


def akku():
    """Akku für das Dashboard: erst der Zustand des Rückenmarks über den UART (INA226, mit Laden), dann vital.json des Pi,
    sonst der Servo-Bus der Arme."""
    a = akku_uart()
    if a: return a
    rm = rueckenmark() if RUECKENMARK else {}
    if isinstance(rm, dict) and rm.get("akku"): return dict(rm["akku"], quelle="Rückenmark (INA226)")
    return dict(AKKU) if AKKU else {"fehlt": "noch keine Messung"}


PI_TAKT, PI_FRISCH_S = 30.0, 120.0
PI = {}                         # letzte Antwort von vital.json des Pi, "_t" = wann geholt (time.time())


def pi_holen():
    d = rueckenmark()
    PI.clear(); PI.update(d if isinstance(d, dict) else {"fehlt": "keine Antwort"}); PI["_t"] = time.time()
    return PI


# Mitschriften der Laufpolicy (Rückenmark 1.3.21): Der Pi gibt sie mit demselben Schlüssel heraus wie die Vitalwerte, der Jetson holt
# neue von selbst und hebt die letzten auf. Enthalten sind nur Messwerte und Stellbefehle.
MITSCHRIFTEN = os.environ.get("MOMO_MITSCHRIFTEN") or os.path.join("/opt/momo" if os.path.isdir("/opt/momo") else os.path.dirname(os.path.abspath(__file__)), "mitschriften")
MITSCHRIFT_NAME = re.compile(r"lauf_\d{8}_\d{6}_\d{3}\.npz")
MITSCHRIFTEN_MAX = 60


def mitschriften(ordner=None):
    """→ {Name: Größe} der fertigen Dateien."""
    ordner = ordner or MITSCHRIFTEN
    try: return {d: os.path.getsize(os.path.join(ordner, d)) for d in sorted(os.listdir(ordner)) if MITSCHRIFT_NAME.fullmatch(d)}
    except OSError: return {}


def mitschriften_holen():
    """Neue Mitschriften vom Pi holen. → Zahl der geholten. Ein älteres Rückenmark kennt die Adresse nicht: dann passiert nichts."""
    def lade(p):
        with urllib.request.urlopen(urllib.request.Request(RUECKENMARK + p, headers={KOPF: _VS[0] or ""}), timeout=10) as r:
            return r.read(20_000_000)
    n = 0
    try:
        d = json.loads(lade("/mitschriften.json")); da = mitschriften()
        neu = [(str(x), g) for x, g in (d.get("mitschriften") or {}).items() if MITSCHRIFT_NAME.fullmatch(str(x)) and x not in da]
        for name, groesse in sorted(neu):
            b = lade("/mitschriften/" + name)
            if len(b) != groesse: continue                 # abgerissen: beim nächsten Mal noch einmal
            os.makedirs(MITSCHRIFTEN, exist_ok=True); ziel = os.path.join(MITSCHRIFTEN, name)
            with open(ziel + ".tmp", "wb") as f: f.write(b)
            os.replace(ziel + ".tmp", ziel); n += 1
        for name in list(mitschriften())[:-MITSCHRIFTEN_MAX]: os.remove(os.path.join(MITSCHRIFTEN, name))
    except (OSError, ValueError, AttributeError): pass     # nicht erreichbar oder alt
    return n


def waermste(d):
    """Wärmste Stelle eines Rechners aus seinen Vitalwerten. → {"name", "grad"} oder None."""
    w = [x for x in ((d or {}).get("waerme") or []) if isinstance(x, dict) and isinstance(x.get("grad"), (int, float))]
    return max(w, key=lambda x: x["grad"]) if w else None


def pi_frisch(pi=None, jetzt=None):
    """Die Pi-Werte, wenn sie da und höchstens PI_FRISCH_S alt sind, sonst None."""
    pi = PI if pi is None else pi
    jetzt = time.time() if jetzt is None else jetzt
    if not pi or pi.get("fehlt") or jetzt - pi.get("_t", -1e9) > PI_FRISCH_S: return None
    return pi


def _k(x, n=1):
    return f"{x:.{n}f}".replace(".", ",")


def _dauer(s):
    h, m = int(s // 3600), int(s % 3600 // 60)
    return (f"{h} Stunde{'n' if h != 1 else ''} und " if h else "") + f"{m} Minute{'n' if m != 1 else ''}"


def _rechner_teile(d):
    teile, w = [], waermste(d)
    if w: teile.append(f"wärmste Stelle {_k(w['grad'], 0)} °C ({w['name']})")
    if d.get("cpu") is not None: teile.append(f"Prozessor {_k(d['cpu'], 0)} % ausgelastet" + (f" ({d['kerne']} Kerne)" if d.get("kerne") else ""))
    if d.get("gpu") is not None: teile.append(f"Grafikchip {_k(d['gpu'], 0)} % ausgelastet")
    sp = d.get("speicher") or {}
    if sp.get("gesamt"):
        teile.append(f"Arbeitsspeicher {_k(sp['belegt'] / 1024)} von {_k(sp['gesamt'] / 1024)} GB belegt" if sp["gesamt"] >= 2048
                     else f"Arbeitsspeicher {sp['belegt']} von {sp['gesamt']} MB belegt")
    le = d.get("leistung") or []
    if le and le[0].get("watt") is not None: teile.append(f"Leistung {_k(le[0]['watt'])} Watt")
    u = d.get("unterspannung")
    if isinstance(u, dict):
        teile.append("gerade Unterspannung" if u.get("jetzt") else "seit dem Start einmal Unterspannung" if u.get("seit_start") else "Stromversorgung in Ordnung")
        if u.get("gedrosselt"): teile.append("gerade gedrosselt")
    pl = (d.get("platte") or [None])[0]
    if pl and pl.get("gesamt"): teile.append(f"Speicherplatz {_k(pl['belegt'], 0)} von {_k(pl['gesamt'], 0)} GB belegt")
    if d.get("laufzeit_s"): teile.append(f"läuft seit {_dauer(d['laufzeit_s'])}")
    return teile


def selbst_satz(grenzen=None, stand=None, pi=None, akku_=None, jetzt=None):
    """Momos Vitalwerte als Text für seine Lage („Wie warm bist du?“, „Wie voll ist dein Akku?“). grenzen: {"Jetson": °C, "Pi": °C},
    ab wann ihm warm ist. Nur Messwerte, keine Adressen und keine Namen."""
    stand = STAND if stand is None else stand
    akku_ = AKKU if akku_ is None else akku_
    jetzt = time.time() if jetzt is None else jetzt
    p = pi_frisch(PI if pi is None else pi, jetzt)
    s = []
    mod = (stand.get("modul") or {}) if stand else {}
    jn = "Jetson " + mod["name"] if mod.get("name") else "Jetson"
    s.append(f"Dein Gehirn ({jn}{', Leistungsmodus ' + mod['modus'] if mod.get('modus') else ''}): "
             + (", ".join(_rechner_teile(stand)) if stand and not stand.get("fehlt") else "noch keine Messung") + ".")
    if p:
        s.append(f"Dein Rückenmark-Rechner ({p.get('modell') or 'Raspberry Pi'}, steuert Beine und Gleichgewicht): " + (", ".join(_rechner_teile(p)) or "keine Werte") + ".")
    else:
        roh = PI if pi is None else pi
        s.append("Dein Rückenmark-Rechner (Raspberry Pi): gerade keine Werte" + (f" ({roh['fehlt']})" if roh and roh.get("fehlt") else "") + ".")
    a = akku_uart() or {}
    if not a:
        a = (p or {}).get("akku") or {}
        a = dict(a, quelle="Rückenmark") if a else (akku_ or {})
    laden = {True: ", du wirst gerade geladen", False: ", du wirst gerade nicht geladen"}.get(a.get("laedt"), "")
    if a.get("prozent") is not None:
        s.append(f"Akku: {a['prozent']} %" + (f" ({_k(a['volt'])} Volt)" if a.get("volt") is not None else "")
                 + (", geschätzt über die Arm-Servos" if "Servo" in str(a.get("quelle", "")) else "") + laden + ".")
    elif a.get("volt") is not None:
        s.append(f"Akku: {_k(a['volt'])} Volt{laden}.")
    else:
        s.append("Akku: gerade kein Messwert.")
    if grenzen: s.append("Warm ist dir ab " + " und ".join(f"{_k(g, 0)} °C am {n}" for n, g in grenzen.items()) + ".")
    return " ".join(s)


def alles():
    return {"jetson": dict(STAND) if STAND else {"fehlt": "noch keine Messung"}, "rueckenmark": rueckenmark(), "akku": akku()}


SEITE = r"""<!doctype html><html lang="de"><head><meta charset="utf-8"><title>Momo – Vitalwerte</title>
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<script>(function(){var w=null;try{w=localStorage.getItem('momo_design')}catch(e){}if(w==='hell'||w==='dunkel')document.documentElement.dataset.design=w;})();</script>
<style>
:root{--bg:#f2f1ec;--karte:#fcfcfb;--rand:#e4e2db;--text:#0b0b0b;--leise:#52514e;--stumm:#898781;--gitter:#e1e0d9;--achse:#c3c2b7;--akzent:#138f8b;--s1:#2a78d6;--gut:#0ca30c;--warn:#b1621a;--krit:#d03b3b}
@media (prefers-color-scheme:dark){:root:not([data-design=hell]){--bg:#0e1116;--karte:#1a1a19;--rand:#2a303a;--text:#f0efec;--leise:#c3c2b7;--stumm:#898781;--gitter:#2c2c2a;--achse:#383835;--akzent:#4cc9f0;--s1:#3987e5;--warn:#fab219}}
:root[data-design=dunkel]{--bg:#0e1116;--karte:#1a1a19;--rand:#2a303a;--text:#f0efec;--leise:#c3c2b7;--stumm:#898781;--gitter:#2c2c2a;--achse:#383835;--akzent:#4cc9f0;--s1:#3987e5;--warn:#fab219}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.45 system-ui,-apple-system,sans-serif}
header{display:flex;gap:10px;align-items:center;flex-wrap:wrap;padding:12px 16px;border-bottom:1px solid var(--rand)}
h1{font-size:17px;margin:0;font-weight:600}a{color:var(--akzent);text-decoration:none}
.chip{padding:3px 10px;border-radius:99px;background:var(--karte);border:1px solid var(--rand);font-size:13px;color:var(--leise)}.chip.an{color:var(--text);border-color:var(--akzent)}
nav{display:flex;gap:6px;flex-wrap:wrap;margin-left:auto}
main{padding:16px;display:grid;gap:16px}h2{font-size:15px;margin:6px 0 0;font-weight:600}h2 small{font-weight:400;color:var(--leise);font-size:13px;margin-left:8px}
.reihe{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:var(--luecke,16px)}@media(max-width:900px){.reihe{grid-template-columns:repeat(2,minmax(0,1fr))}}
.zwei{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:var(--luecke,16px)}@media(max-width:900px){.zwei{grid-template-columns:1fr}}
.karte{background:var(--karte);border:1px solid var(--rand);border-radius:10px;min-width:0;padding:16px var(--pk,14px);overflow-x:auto}
.karte b.w{display:block;font-size:26px;font-weight:600;font-variant-numeric:tabular-nums}.karte span.n{color:var(--leise);font-size:13px}.karte small{display:block;color:var(--stumm);font-size:12px;margin-top:2px}
.balken{height:6px;border-radius:3px;background:var(--gitter);margin-top:8px;overflow:hidden}.balken i{display:block;height:100%;background:var(--s1);border-radius:3px}
svg{display:block;width:100%;height:auto;margin-top:6px}svg text{font:11px system-ui,sans-serif;fill:var(--stumm)}
table{width:100%;border-collapse:collapse;font-size:13px}th,td{text-align:left;padding:5px 8px;border-bottom:1px solid var(--gitter)}th{color:var(--stumm);font-weight:500}
td.z,th.z{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
.st{display:inline-flex;align-items:center;gap:6px}.st i{width:9px;height:9px;border-radius:50%;display:inline-block}
details.klapp{margin-top:16px}details.klapp>summary{cursor:pointer;font-size:13px;font-weight:600;color:var(--leise);padding:10px var(--pk,14px);border:1px solid var(--rand);border-radius:10px;background:var(--karte)}details.klapp[open]>summary{margin-bottom:0}details.klapp.gross{margin-top:0}details.klapp.gross>summary{font-size:15px;color:var(--text)}details.klapp>summary small{font-weight:400;color:var(--stumm);margin-left:8px}details.klapp>summary:focus-visible{outline:2px solid var(--akzent);outline-offset:2px}
.leer{color:var(--stumm);font-size:13px;padding:6px 0}h3{font-size:13px;font-weight:600;margin:0 0 6px;color:var(--leise)}
</style></head><body>
<header><h1>Momo – Vitalwerte</h1><span class="chip" id="stand">–</span>
</header>
<main><div id="akku" class="reihe" style="margin-bottom:12px"></div><div id="jetson"></div><details class="klapp gross"><summary>Rückenmark (Raspberry Pi) <small id="rm-kurz"></small></summary><div id="rm"></div></details></main>
<script>
const NS='http://www.w3.org/2000/svg',zahl=(n,k=0)=>n==null?'–':n.toLocaleString('de-DE',{minimumFractionDigits:k,maximumFractionDigits:k});
function e(t,k,x){const d=document.createElement(t);if(k)d.className=k;if(x!=null)d.textContent=x;return d;}
function dauer(s){const t=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return (t?t+' T ':'')+h+' h '+m+' min';}
function kachel(wert,name,klein,anteil){const k=e('div','karte');if(wert==='–')k.hidden=true;k.appendChild(e('b','w',wert));k.appendChild(e('span','n',name));if(klein)k.appendChild(e('small','',klein));
 if(anteil!=null){const b=e('div','balken'),i=document.createElement('i');i.style.width=Math.max(0,Math.min(100,anteil))+'%';b.appendChild(i);k.appendChild(b);}return k;}
function linie(titel,werte,zeiten,einheit,k){const box=e('div','karte');box.appendChild(e('h3','',titel));const v=werte.filter(x=>x!=null);
 if(v.length<2){if(!v.length)box.hidden=true;box.appendChild(e('div','leer',v.length?'Verlauf beginnt gerade.':'Kein Messwert auf diesem Rechner.'));return box;}
 const W=innerWidth<700?340:520,H=130,l=44,r=8,o=8,u=20,max=Math.max(...v),min=Math.min(...v),sp=(max-min)||1,ob=max+sp*0.15,un=Math.max(0,min-sp*0.15),sv=document.createElementNS(NS,'svg');sv.setAttribute('viewBox',`0 0 ${W} ${H}`);
 const X=i=>l+(W-l-r)*i/(werte.length-1),Y=x=>o+(H-o-u)*(1-(x-un)/(ob-un));
 [un,(un+ob)/2,ob].forEach((g,i)=>{const y=Y(g),ln=document.createElementNS(NS,'line');ln.setAttribute('x1',l);ln.setAttribute('x2',W-r);ln.setAttribute('y1',y);ln.setAttribute('y2',y);ln.setAttribute('stroke',i?'var(--gitter)':'var(--achse)');sv.appendChild(ln);
  const t=document.createElementNS(NS,'text');t.setAttribute('x',l-6);t.setAttribute('y',y+4);t.setAttribute('text-anchor','end');t.textContent=zahl(g,k);sv.appendChild(t);});
 let d='';werte.forEach((x,i)=>{if(x!=null)d+=(d&&werte[i-1]!=null?'L':'M')+X(i).toFixed(1)+','+Y(x).toFixed(1);});
 const p=document.createElementNS(NS,'path');p.setAttribute('d',d);p.setAttribute('fill','none');p.setAttribute('stroke','var(--s1)');p.setAttribute('stroke-width',2);p.setAttribute('stroke-linejoin','round');sv.appendChild(p);
 [[0,'start'],[werte.length-1,'end']].forEach(([i,a])=>{const t=document.createElementNS(NS,'text');t.setAttribute('x',X(i));t.setAttribute('y',H-5);t.setAttribute('text-anchor',a);t.textContent=zeiten[i];sv.appendChild(t);});
 const ti=document.createElementNS(NS,'title');ti.textContent=titel+': zuletzt '+zahl(v[v.length-1],k)+' '+einheit+', höchstens '+zahl(max,k)+', mindestens '+zahl(min,k);sv.appendChild(ti);
 box.appendChild(sv);box.appendChild(e('small','','zuletzt '+zahl(v[v.length-1],k)+' '+einheit+' · höchstens '+zahl(max,k)+' · mindestens '+zahl(min,k)+' (letzte 15 Minuten)'));return box;}
function tabelle(kopf,zeilen,rechts){const t=document.createElement('table'),h=t.insertRow();kopf.forEach((k,i)=>{const th=document.createElement('th');th.textContent=k;if(rechts.includes(i))th.className='z';h.appendChild(th);});
 zeilen.forEach(z=>{const r=t.insertRow();z.forEach((x,i)=>{const c=r.insertCell();if(x instanceof Node)c.appendChild(x);else c.textContent=x;if(rechts.includes(i))c.className='z';});});return t;}
function zustand(text,gut){const s=e('span','st'),i=document.createElement('i');if(gut===true)i.className='puls';i.style.background=gut===true?'var(--gut)':gut===false?'var(--krit)':'var(--stumm)';s.appendChild(i);s.appendChild(document.createTextNode(text));return s;}
const OFFEN={};function klapp(schluessel,titel,inhalt){const d=document.createElement('details');d.className='klapp';d.open=!!OFFEN[schluessel];d.appendChild(e('summary','',titel));inhalt.forEach(x=>d.appendChild(x));d.addEventListener('toggle',()=>{OFFEN[schluessel]=d.open;});return d;}
function rechner(ziel,titel,d){const Z=document.getElementById(ziel);Z.textContent='';const h=e('h2','',ziel==='rm'?'':titel);Z.appendChild(h);
 if(!d||d.fehlt){const k=e('div','karte');k.style.marginTop='10px';k.appendChild(zustand('nicht verbunden',null));k.appendChild(e('div','leer',d?d.fehlt:'keine Daten'));Z.appendChild(k);return;}
 h.appendChild(e('small','',(d.modell||d.rechner)+' · läuft seit '+dauer(d.laufzeit_s)+' · Stand '+d.zeit));
 const R=e('div','reihe');R.style.marginTop='10px';const L=d.leistung||[],sp=d.speicher||{},heiss=(d.waerme||[]).reduce((a,x)=>!a||x.grad>a.grad?x:a,null);
 const mo=d.modul;if(mo){const gb=sp.gesamt?Math.round(sp.gesamt/1024):null;
  R.appendChild(kachel(mo.name,'Gehirn-Modul',[(mo.modus?'Leistungsmodus '+mo.modus:'Leistungsmodus ?')+(mo.super?' · Super':''),gb!=null?(gb>=12?'16-GB-Betrieb (8k Kontext, Sehen und Reden parallel)':'8-GB-Sparbetrieb'):null,
   (mo.cpu_max_mhz?'CPU bis '+zahl(mo.cpu_max_mhz)+' MHz':null),(mo.gpu_max_mhz?'GPU bis '+zahl(mo.gpu_max_mhz)+(mo.gpu_hw_mhz?' von '+zahl(mo.gpu_hw_mhz):'')+' MHz':null),mo.l4t?'Jetson Linux '+mo.l4t:null].filter(Boolean).join(' · ')));}
 R.appendChild(kachel(zahl(sp.belegt)+' MB','Arbeitsspeicher belegt','von '+zahl(sp.gesamt)+' MB · Auslagerung '+zahl(sp.swap_belegt)+' von '+zahl(sp.swap_gesamt)+' MB',sp.gesamt?100*sp.belegt/sp.gesamt:null));
 R.appendChild(kachel(d.cpu==null?'–':zahl(d.cpu,0)+' %','Prozessor ('+d.kerne+' Kerne)',d.gpu==null?'Grafikprozessor: kein Messwert':'Grafikprozessor '+zahl(d.gpu,0)+' %',d.cpu));
 R.appendChild(kachel(heiss?zahl(heiss.grad,1)+' °C':'–','Wärmste Stelle'+(heiss?' ('+heiss.name+')':''),(d.platte||[]).map(p=>'Speicherplatz '+p.ort+': '+zahl(p.belegt,1)+' von '+zahl(p.gesamt,1)+' GB').join(' · ')));
 const NZ=d.netz||{},wl=NZ.wlan,R2=e('div','reihe');R2.style.marginTop='10px';
 const guete=g=>g==null?'':g>=70?'sehr gut':g>=50?'gut':g>=30?'mäßig':'schwach';
 R.appendChild(kachel(wl&&wl.ssid?wl.ssid:(wl?'nicht verbunden':'–'),'WLAN / Hotspot',wl?((wl.signal_dbm!=null?zahl(wl.signal_dbm)+' dBm · '+guete(wl.guete)+' · ':'')+wl.name+(wl.band?' · '+wl.band:'')):'keine WLAN-Schnittstelle gefunden',wl?wl.guete:null));
 Z.appendChild(R);
 if(L.length)R2.appendChild(kachel(zahl(L[0].watt,1)+' W','Leistung ('+L[0].name+')',zahl(L[0].volt,2)+' V · '+zahl(L[0].ampere,2)+' A'));
 else if(d.unterspannung)R2.appendChild(kachel(d.unterspannung.jetzt?'zu niedrig':'in Ordnung','Versorgungsspannung',(d.unterspannung.seit_start?'seit dem Start gab es Unterspannung':'seit dem Start keine Unterspannung')+' · kein Stromsensor an Bord'));
 else R2.appendChild(kachel('–','Leistung','kein Stromsensor gefunden'));
 R2.appendChild(kachel(wl&&wl.signal_dbm!=null?zahl(wl.signal_dbm)+' dBm':'–','Empfang',wl&&wl.guete!=null?guete(wl.guete)+' ('+zahl(wl.guete)+' %)':'kein Messwert',wl?wl.guete:null));
 R2.appendChild(kachel(wl&&wl.rate_mbit!=null?zahl(wl.rate_mbit,0)+' Mbit/s':'–','Verbindungsrate (Bandbreite der Funkstrecke)','jetzt genutzt: ↓ '+zahl(NZ.rx_kbs,0)+' kB/s · ↑ '+zahl(NZ.tx_kbs,0)+' kB/s'));
 const adr=(NZ.schnittstellen||[]).filter(x=>x.ip&&x.ip!=='–');R2.appendChild(kachel(adr.length?adr[0].ip.split(',')[0]:'–','Adresse im Netz ('+(adr.length?adr[0].art:'–')+')',adr.slice(1).map(x=>x.art+': '+x.ip).join(' · ')||'keine weitere Adresse'));
 const V=d.verlauf||[],zt=V.map(v=>v[0]),G=e('div','zwei');G.style.marginTop='16px';
 G.appendChild(linie('Leistung in Watt',V.map(v=>v[1]),zt,'W',1));G.appendChild(linie('Arbeitsspeicher belegt in MB',V.map(v=>v[2]),zt,'MB',0));
 G.appendChild(linie('Prozessor in Prozent',V.map(v=>v[3]),zt,'%',0));G.appendChild(linie(d.gpu==null?'Wärmste Stelle in °C':'Grafikprozessor in Prozent',V.map(v=>d.gpu==null?v[5]:v[4]),zt,d.gpu==null?'°C':'%',d.gpu==null?1:0));
 G.appendChild(linie('Netzverkehr in kB/s (empfangen + gesendet)',V.map(v=>v[6]),zt,'kB/s',0));
 const nk=e('div','karte');nk.style.marginTop='10px';nk.appendChild(e('h3','','Netz-Schnittstellen'));nk.appendChild(tabelle(['Schnittstelle','Art','Zustand','Adresse','↓ kB/s','↑ kB/s'],(NZ.schnittstellen||[]).map(x=>[x.name,x.art,x.zustand,x.ip,zahl(x.rx_kbs,0),zahl(x.tx_kbs,0)]),[4,5]));
 nk.appendChild(e('small','','Datum und Uhrzeit des Rechners: '+d.zeit));Z.appendChild(G);
 const U=e('div','zwei');U.style.marginTop='10px';
 const p=e('div','karte');p.appendChild(e('h3','','Was läuft (größte Prozesse nach Arbeitsspeicher)'));
 p.appendChild(tabelle(['Programm','Arbeitsspeicher','Prozessor'],(d.prozesse||[]).map(x=>[x.befehl,zahl(x.ram)+' MB',zahl(x.cpu,0)+' %']),[1,2]));p.appendChild(e('small','','100 % Prozessor = ein Kern voll ausgelastet'));U.appendChild(p);
 const q=e('div','karte');q.appendChild(e('h3','','Dienste'));q.appendChild(tabelle(['Dienst','Zustand'],(d.dienste||[]).map(x=>[x.name,zustand(x.zustand,x.zustand==='läuft'?true:x.zustand==='abgestürzt'?false:null)]),[]));
 if(L.length>1){const h3=e('h3','','Stromschienen');h3.style.marginTop='14px';q.appendChild(h3);q.appendChild(tabelle(['Schiene','Spannung','Strom','Leistung'],L.map(x=>[x.name,zahl(x.volt,2)+' V',zahl(x.ampere,2)+' A',zahl(x.watt,2)+' W']),[1,2,3]));}
 if((d.waerme||[]).length){const h3=e('h3','','Temperaturen');h3.style.marginTop='14px';q.appendChild(h3);q.appendChild(tabelle(['Stelle','Temperatur'],d.waerme.map(x=>[x.name,zahl(x.grad,1)+' °C']),[1]));}
 U.appendChild(q);
 Z.appendChild(klapp(ziel+'-netz','Netz und Strom im Einzelnen',[R2,nk]));Z.appendChild(klapp(ziel+'-lauf','Prozesse, Dienste, Temperaturen',[U]));}
function akkuZeigen(a){const Z=document.getElementById('akku');Z.textContent='';if(!a)return;
 const k=a.volt!=null?kachel(zahl(a.prozent)+' %','Akku',zahl(a.volt,1)+' V · '+(a.quelle||'')+' · '+(a.laedt===true?'wird geladen ('+zahl(-a.strom,2)+' A)':a.laedt===false?'wird nicht geladen ('+zahl(a.strom,2)+' A Verbrauch)':'Laden oder Netzteil nicht erkennbar')+' · Stand '+(a.zeit||''),a.prozent)
  :kachel('–','Akku',(a.fehlt||'kein Messwert')+(a.zeit?' · Stand '+a.zeit:''));k.hidden=false;Z.appendChild(k);}
function laden(){fetch('/vital.json').then(r=>{if(r.status===401){location.href='/anmelden';throw 0;}return r.json();}).then(d=>{
 document.getElementById('stand').textContent='aktualisiert '+new Date().toLocaleTimeString('de-DE');akkuZeigen(d.akku);rechner('jetson','Gehirn (Jetson)',d.jetson);rechner('rm','Rückenmark (Raspberry Pi)',d.rueckenmark);document.getElementById('rm-kurz').textContent=(!d.rueckenmark||d.rueckenmark.fehlt)?'nicht verbunden':'verbunden';}).catch(()=>{});}
laden();setInterval(laden,5000);
</script></body></html>""".encode()


if __name__ == "__main__":
    # Allein, z. B. auf dem Rückenmark:  python3 vital.py --dienst 8081   (nur /vital.json und zur Kontrolle /vital)
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    port = int(sys.argv[sys.argv.index("--dienst") + 1]) if "--dienst" in sys.argv else 8081
    if "--dienst" in sys.argv: SCHLANK, TAKT = True, 10.0
    starten()
    SOLL = schluessel()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def do_GET(self):
            if not SOLL or not hmac.compare_digest(self.headers.get(KOPF, "").encode("utf-8", "replace"), SOLL.encode()):     # ohne Schlüssel nichts, auch nicht die Kontrollseite
                b = "Nur für den Jetson von Momo. Die Werte stehen im Dashboard unter Körper.".encode()
                self.send_response(401); self.send_header("Content-Type", "text/plain; charset=utf-8"); self.send_header("Content-Length", str(len(b)))
                self.end_headers(); self.wfile.write(b); return
            if self.path == "/mitschriften.json":
                b, typ = json.dumps({"mitschriften": mitschriften()}).encode(), "application/json; charset=utf-8"
            elif self.path.startswith("/mitschriften/"):
                name = self.path[len("/mitschriften/"):]
                try:
                    if not MITSCHRIFT_NAME.fullmatch(name): raise OSError
                    with open(os.path.join(MITSCHRIFTEN, name), "rb") as f: b, typ = f.read(), "application/octet-stream"
                except OSError: self.send_error(404); return
            elif self.path.startswith("/vital.json"):
                d = {k: STAND[k] for k in PI_FELDER if k in STAND} if "--dienst" in sys.argv else alles()
                if "--dienst" in sys.argv and "seite" in self.path:
                    d = {"jetson": {"fehlt": "Diese Seite läuft auf dem Rückenmark. Die Werte des Gehirns stehen im Dashboard unter Körper."}, "rueckenmark": d, "akku": None}
                b = json.dumps(d, ensure_ascii=False).encode(); typ = "application/json; charset=utf-8"
            else:
                b, typ = SEITE.replace(b"fetch('/vital.json')", b"fetch('/vital.json?seite=1')") if "--dienst" in sys.argv else SEITE, "text/html; charset=utf-8"
            self.send_response(200); self.send_header("Content-Type", typ); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
    print(f"Vitalwerte: http://0.0.0.0:{port}/vital.json")
    ThreadingHTTPServer(("0.0.0.0", port), H).serve_forever()
