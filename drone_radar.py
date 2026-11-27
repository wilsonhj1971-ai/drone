"""
Drone early-warning monitor (Windows).

Sensors (each reports its real status in the GUI; ROUTER = optional OpenWrt
router used as a monitor-mode Wi-Fi sensor):
  1. BLE Remote ID   - TP-Link BT dongle via bleak
  2. Wi-Fi Remote ID - needs monitor mode (usually NOT available on Windows)
  3. HackRF RF bands - detects transmissions from drones WITHOUT Remote ID
                       (needs hackrf_sweep on PATH)

Only real data is displayed (RF bearing radar + Remote ID map; baseline + SNR detection). No bearing/distance is shown, because one
antenna cannot provide it.

pip install bleak scapy
"""
import asyncio
import collections
import math
import shutil
import socket
import statistics
import struct
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

try:
    import winsound
except ImportError:
    winsound = None

from bleak import BleakScanner

# ------------------------------------------------------------------ config
ASTM_UUID = "0000fffa-0000-1000-8000-00805f9b34fb"
ASTM_OUI = b"\xfa\x0b\xbc"

BANDS = {                      # name: (low MHz, high MHz), keep sorted by low
    "433 MHz": (430, 440),
    "900 MHz": (860, 930),
    "1.2 GHz": (1150, 1350),
    "2.4 GHz": (2400, 2500),
    "5.8 GHz": (5650, 5950),
}
THRESH_DB = 10        # dB over baseline = hot bin
MIN_BINS = 3          # hot 1 MHz bins needed in a band
PERSIST = 3           # consecutive sweeps required
BASE_SWEEPS = 40      # baseline learning length (keep area drone-free)
TARGET_TTL = 30       # seconds before a Remote ID target is dropped
SNR_THRESH_DB = 10    # dB above the live noise floor counts as a hot bin
# Detection method per band: "baseline" (ignores steady emitters such as Wi-Fi),
# "snr" (live noise floor, works from the first sweep) or "either".
DETECT_MODE = {n: "either" for n in BANDS}
DETECT_MODE["2.4 GHz"] = "baseline"   # crowded with Wi-Fi: SNR alone would false-alarm
# HackRF gains. More gain = more sensitivity, but a strong nearby transmitter can
# overload the receiver and create fake signals across the band. If you see
# peaks that appear everywhere when one strong signal is near, lower these.
LNA_GAIN = 32         # 0-40 dB, steps of 8   (hackrf_sweep default is 16)
VGA_GAIN = 30         # 0-62 dB, steps of 2   (hackrf_sweep default is 20)
ROUTER_PORT = 9000    # TCP port an OpenWrt router streams captured frames to (0 = off)
WIFI_IFACE = None     # e.g. r"\Device\NPF_{...}"; None = skip Wi-Fi

UA_TYPES = {0: "None", 1: "Aeroplane", 2: "Multirotor", 3: "Gyroplane",
            4: "VTOL", 5: "Ornithopter", 6: "Glider", 7: "Kite",
            8: "Free balloon", 9: "Captive balloon", 10: "Airship",
            11: "Parachute", 12: "Rocket", 13: "Tethered",
            14: "Ground obstacle", 15: "Other"}

# ------------------------------------------------------------ shared state
lock = threading.Lock()
targets = {}                                   # id -> dict
band_state = {n: {"delta": 0.0, "bins": 0, "alert": False} for n in BANDS}
status = {"BLE": "starting", "WIFI": "off", "ROUTER": "off", "HACKRF": "starting"}
relearn = threading.Event()
last_beep = {}
heading_deg = 0.0      # antenna heading, set by the GUI
own_pos = None         # (lat, lon), set by the GUI
BUCKET = 10            # degrees per bearing bucket
NB = 360 // BUCKET
bearing_log = {n: {} for n in BANDS}   # band -> {bucket: (dB, t, t_hold_start)}


def alarm(key, min_gap=20):
    """Rate-limited, non-blocking alarm."""
    now = time.time()
    if now - last_beep.get(key, 0) < min_gap:
        return
    last_beep[key] = now
    if winsound:
        threading.Thread(target=lambda: [winsound.Beep(2000, 200) for _ in range(3)],
                         daemon=True).start()


# ------------------------------------------------------- Remote ID parsing
def cstr(b):
    return b.split(b"\x00")[0].decode("ascii", "replace")


def parse_message(m):
    out = {}
    if len(m) < 25:
        return out
    t = m[0] >> 4
    if t == 0:
        out["uid"] = cstr(m[2:22])
        out["ua"] = UA_TYPES.get(m[1] & 0x0F, "?")
    elif t == 1:
        lat, lon = struct.unpack("<ii", m[5:13])
        out["pos"] = (lat * 1e-7, lon * 1e-7)
        out["alt"] = struct.unpack("<H", m[15:17])[0] * 0.5 - 1000
    elif t == 4:
        lat, lon = struct.unpack("<ii", m[2:10])
        out["op"] = (lat * 1e-7, lon * 1e-7)
    elif t == 5:
        out["opid"] = cstr(m[2:22])
    return out


def parse_pack(d):
    out = {}
    if len(d) >= 3 and d[0] >> 4 == 0xF:
        size, count = d[1], d[2]
        for i in range(count):
            out.update(parse_message(d[3 + i * size: 3 + (i + 1) * size]))
    else:
        out.update(parse_message(d[:25]))
    return out


def register(source, addr, rssi, fields):
    key = f"{source}:{addr}"
    with lock:
        t = targets.setdefault(key, {"source": source, "addr": addr, "info": {},
                                     "first": time.time()})
        t["info"].update(fields)
        t["rssi"] = rssi
        t["seen"] = time.time()
        new = "alerted" not in t
        t["alerted"] = True
    if new:
        alarm(key, 1)


# ------------------------------------------------------------------- BLE
def ble_cb(device, adv):
    data = adv.service_data.get(ASTM_UUID)
    if data and len(data) > 2 and data[0] == 0x0D:
        register("BLE", device.address, adv.rssi, parse_pack(bytes(data[2:])))


async def ble_main():
    while True:
        try:
            async with BleakScanner(ble_cb, scanning_mode="active"):
                status["BLE"] = "scanning"
                while True:
                    await asyncio.sleep(1)
        except Exception as e:
            status["BLE"] = f"ERROR: {e}"
            await asyncio.sleep(3)


def ble_thread():
    asyncio.run(ble_main())


# ----------------------------------------------------------------- Wi-Fi
def wifi_thread():
    if not WIFI_IFACE:
        status["WIFI"] = "off (no monitor mode on Windows)"
        return
    try:
        from scapy.all import sniff, Dot11, Dot11Beacon, Dot11Elt, RadioTap
    except Exception as e:
        status["WIFI"] = f"ERROR: {e}"
        return
    count = [0]

    def handler(pkt):
        count[0] += 1
        if not pkt.haslayer(Dot11Beacon):
            return
        rssi = getattr(pkt[RadioTap], "dBm_AntSignal", None) if pkt.haslayer(RadioTap) else None
        elt = pkt.getlayer(Dot11Elt)
        while elt:
            info = bytes(elt.info)
            if elt.ID == 221 and info[:3] == ASTM_OUI and len(info) > 5 and info[3] == 0x0D:
                register("WIFI", pkt[Dot11].addr2, rssi, parse_pack(info[5:]))
            elt = elt.payload.getlayer(Dot11Elt)

    def watchdog():
        time.sleep(30)
        if count[0] == 0:
            status["WIFI"] = "NO PACKETS - monitor mode not working"
    threading.Thread(target=watchdog, daemon=True).start()
    try:
        status["WIFI"] = "capturing"
        sniff(iface=WIFI_IFACE, prn=handler, store=False)
    except Exception as e:
        status["WIFI"] = f"ERROR: {e}"


# ------------------------------------------------- Router (OpenWrt) sensor
def parse_radiotap(d):
    """Return (radiotap_length, rssi_dBm or None) from a radiotap header."""
    if len(d) < 8:
        return None, None
    hlen = struct.unpack("<H", d[2:4])[0]
    present = struct.unpack("<I", d[4:8])[0]
    off, p = 8, present
    while p & 0x80000000:                      # skip extended present words
        if off + 4 > hlen:
            return hlen, None
        p = struct.unpack("<I", d[off:off + 4])[0]
        off += 4
    rssi = None
    for bit, (align, size) in ((0, (8, 8)), (1, (1, 1)), (2, (1, 1)),
                               (3, (2, 4)), (4, (1, 2)), (5, (1, 1))):
        if present & (1 << bit):
            off = (off + align - 1) & ~(align - 1)
            if bit == 5 and off < hlen:
                rssi = struct.unpack("b", d[off:off + 1])[0]
            off += size
    return hlen, rssi


def process_frame_bytes(d):
    """Radiotap + 802.11 frame -> register Remote ID found in beacon vendor IEs."""
    hlen, rssi = parse_radiotap(d)
    if hlen is None or len(d) < hlen + 36:
        return
    f = d[hlen:]
    if f[0] != 0x80:                           # not a beacon
        return
    addr2 = ":".join(f"{x:02x}" for x in f[10:16])
    i = 36                                     # 24 hdr + 12 fixed params
    while i + 2 <= len(f):
        eid, ln = f[i], f[i + 1]
        info = f[i + 2:i + 2 + ln]
        if eid == 221 and info[:3] == ASTM_OUI and len(info) > 5 and info[3] == 0x0D:
            register("ROUTER", addr2, rssi, parse_pack(info[5:]))
        i += 2 + ln


def read_exact(conn, n):
    buf = b""
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("stream closed")
        buf += chunk
    return buf


def router_thread():
    """Receives a live pcap stream (tcpdump on the router -> TCP) and decodes it."""
    if not ROUTER_PORT:
        status["ROUTER"] = "off"
        return
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        srv.bind(("0.0.0.0", ROUTER_PORT))
        srv.listen(1)
    except OSError as e:
        status["ROUTER"] = f"ERROR: {e}"
        return
    while True:
        status["ROUTER"] = f"waiting on TCP {ROUTER_PORT}"
        conn, addr = srv.accept()
        status["ROUTER"] = f"connected {addr[0]}, no frames yet"
        try:
            hdr = read_exact(conn, 24)
            if hdr[:4] in (b"\xd4\xc3\xb2\xa1", b"\x4d\x3c\xb2\xa1"):
                end = "<"
            elif hdr[:4] in (b"\xa1\xb2\xc3\xd4", b"\xa1\xb2\x3c\x4d"):
                end = ">"
            else:
                raise ValueError("not a pcap stream")
            link = struct.unpack(end + "I", hdr[20:24])[0]
            if link != 127:
                raise ValueError(f"link type {link}, need radiotap (127)")
            n = 0
            while True:
                rec = read_exact(conn, 16)
                incl = struct.unpack(end + "I", rec[8:12])[0]
                if incl > 65535:
                    raise ValueError("corrupt record")
                process_frame_bytes(read_exact(conn, incl))
                n += 1
                status["ROUTER"] = f"connected {addr[0]}, {n} frames"
        except Exception as e:
            status["ROUTER"] = f"disconnected: {e}"
        finally:
            conn.close()


# ---------------------------------------------------------------- HackRF
def record_bearing(band, d):
    """Store RF level against the current antenna heading (10 s max-hold)."""
    with lock:
        b = int(round(heading_deg / BUCKET)) % NB
        now = time.time()
        log = bearing_log[band]
        old = log.get(b)
        if old and now - old[2] < 10:
            d, t_set = max(d, old[0]), old[2]
        else:
            t_set = now
        log[b] = (d, now, t_set)


def band_of(mhz):
    for n, (lo, hi) in BANDS.items():
        if lo <= mhz < hi:
            return n


def hackrf_thread():
    exe = shutil.which("hackrf_sweep")
    if not exe:
        status["HACKRF"] = "NOT FOUND (hackrf_sweep not on PATH)"
        return
    cmd = [exe, "-w", "1000000", "-l", str(LNA_GAIN), "-g", str(VGA_GAIN)]
    for lo, hi in BANDS.values():
        cmd += ["-f", f"{lo}:{hi}"]
    try:
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, text=True)
    except Exception as e:
        status["HACKRF"] = f"ERROR: {e}"
        return

    base_samples = collections.defaultdict(list)   # mhz -> learning samples
    base = {}                                      # mhz -> baseline (median)
    noise = {}                                     # band -> smoothed noise floor
    sweep_pw = collections.defaultdict(dict)       # band -> {mhz: dB} this sweep
    streak = collections.defaultdict(int)
    sweeps, last_low = 0, None
    status["HACKRF"] = "learning baseline (SNR already active)"

    for line in p.stdout:
        if relearn.is_set():
            relearn.clear()
            base_samples.clear(); base.clear(); sweeps = 0
            with lock:
                for lg in bearing_log.values():
                    lg.clear()
            status["HACKRF"] = "learning baseline (SNR already active)"
        f = [x.strip() for x in line.split(",")]
        if len(f) < 7:
            continue
        try:
            f_low, width = int(f[2]), float(f[4])
            powers = list(map(float, f[6:]))
        except ValueError:
            continue

        # hackrf_sweep emits each 20 MHz block out of order (e.g. 2400, 2410, 2405,
        # 2415), so small steps backwards are normal. A new sweep has started only
        # when the frequency falls back by more than one block.
        wrapped = last_low is not None and f_low < last_low - 20_000_000
        if wrapped:                                         # sweep finished
            sweeps += 1
            if sweeps <= BASE_SWEEPS:
                for n in BANDS:
                    for mhz, v in sweep_pw[n].items():
                        base_samples[mhz].append(v)
                if sweeps == BASE_SWEEPS:
                    base.update({k: statistics.median(v) for k, v in base_samples.items()})
                    status["HACKRF"] = "monitoring"

            for n in BANDS:
                pw = sweep_pw[n]
                if not pw:
                    continue
                # --- SNR detector: noise floor = 25th percentile of this band's
                # bins (robust against a signal occupying part of the band),
                # smoothed over sweeps so a sudden wideband signal can't
                # instantly raise its own floor.
                vals = sorted(pw.values())
                floor = vals[int(0.25 * (len(vals) - 1))]
                noise[n] = floor if n not in noise else 0.9 * noise[n] + 0.1 * floor
                s_hot = {m for m, v in pw.items() if v - noise[n] > SNR_THRESH_DB}
                s_peak = max((pw[m] - noise[n] for m in s_hot), default=0.0)
                # --- baseline detector (only once the baseline is learned)
                b_hot = {m for m, v in pw.items() if m in base and v - base[m] > THRESH_DB}
                b_peak = max((pw[m] - base[m] for m in b_hot), default=0.0)

                mode = DETECT_MODE[n]
                hits, peak = set(), 0.0
                if mode in ("baseline", "either"):
                    hits |= b_hot
                    peak = max(peak, b_peak)
                if mode in ("snr", "either"):
                    hits |= s_hot
                    peak = max(peak, s_peak)
                streak[n] = streak[n] + 1 if len(hits) >= MIN_BINS else 0
                alert = streak[n] >= PERSIST
                with lock:
                    was = band_state[n]["alert"]
                    band_state[n] = {"delta": peak, "bins": len(hits), "alert": alert}
                if alert and not was:
                    alarm("band" + n, 10)
                record_bearing(n, peak)
            sweep_pw.clear()
        last_low = f_low if (wrapped or last_low is None) else max(last_low, f_low)

        for i, v in enumerate(powers):
            mhz = round((f_low + i * width) / 1e6)
            b = band_of(mhz)
            if b is not None and v > sweep_pw[b].get(mhz, -1e9):
                sweep_pw[b][mhz] = v
    status["HACKRF"] = "STOPPED (process exited)"


# ------------------------------------------------------------------- GUI
root = tk.Tk()
root.title("DRONE EARLY WARNING")
root.geometry("900x800")
root.configure(bg="#0B0F19")
BG = "#0B0F19"
MODE_TAG = {"baseline": "base", "snr": "SNR", "either": "base+SNR"}

banner = tk.Label(root, text="NO DETECTION", font=("Helvetica", 22, "bold"),
                  fg="#10B981", bg=BG)
banner.pack(pady=(8, 0))
tk.Label(root, text="Remote ID + RF activity only. Silence does NOT guarantee safety "
         "(fiber-optic / silent drones). RF bearing needs a directional antenna.",
         font=("Helvetica", 8), fg="#9CA3AF", bg=BG).pack()
status_lbl = tk.Label(root, font=("Courier", 9), fg="#FFFFFF", bg=BG)
status_lbl.pack(pady=4)

cols = ("src", "id", "info", "rssi", "age")
tree = ttk.Treeview(root, columns=cols, show="headings", height=4)
for c, w in zip(cols, (60, 220, 440, 70, 60)):
    tree.heading(c, text=c.upper())
    tree.column(c, width=w, anchor="w")
tree.pack(fill="x", padx=10)


def small(parent, text):
    return tk.Label(parent, text=text, fg="#9CA3AF", bg=BG, font=("Helvetica", 8))


# ---- controls row 1: own position + band selection
ctl = tk.Frame(root, bg=BG)
ctl.pack(fill="x", padx=10, pady=(6, 0))
small(ctl, "OWN LAT").pack(side="left")
lat_e = tk.Entry(ctl, width=11)
lat_e.pack(side="left", padx=2)
small(ctl, "LON").pack(side="left")
lon_e = tk.Entry(ctl, width=11)
lon_e.pack(side="left", padx=2)
pos_lbl = small(ctl, "position not set (Remote ID map off)")


def set_pos():
    global own_pos
    try:
        la, lo = float(lat_e.get()), float(lon_e.get())
        if not (-90 <= la <= 90 and -180 <= lo <= 180):
            raise ValueError
    except ValueError:
        with lock:
            own_pos = None
        pos_lbl.config(text="invalid position", fg="#EF4444")
        return
    with lock:
        own_pos = (la, lo)
    pos_lbl.config(text="position set", fg="#10B981")


tk.Button(ctl, text="SET", command=set_pos).pack(side="left", padx=4)
pos_lbl.pack(side="left", padx=6)
small(ctl, "RF RADAR BAND").pack(side="left", padx=(20, 2))
band_var = tk.StringVar(value="5.8 GHz")
ttk.Combobox(ctl, textvariable=band_var, values=list(BANDS), width=8,
             state="readonly").pack(side="left")

# ---- controls row 2: antenna heading
hc = tk.Frame(root, bg=BG)
hc.pack(fill="x", padx=10, pady=4)
small(hc, "ANTENNA HEADING (compass, read from a real compass)").pack(side="left")


def set_heading(v):
    global heading_deg
    with lock:
        heading_deg = float(v) % 360


hscale = tk.Scale(hc, from_=0, to=359, orient="horizontal", length=420,
                  command=set_heading, bg=BG, fg="#FFFFFF", highlightthickness=0,
                  troughcolor="#1F2937")
hscale.pack(side="left", padx=8)


def nudge(d):
    v = (hscale.get() + d) % 360
    hscale.set(v)
    set_heading(v)


tk.Button(hc, text="-5\u00b0", command=lambda: nudge(-5)).pack(side="left")
tk.Button(hc, text="+5\u00b0", command=lambda: nudge(5)).pack(side="left", padx=2)
small(hc, "(Left/Right keys also work)").pack(side="left", padx=6)


def key_nudge(d):
    if not isinstance(root.focus_get(), tk.Entry):
        nudge(d)


root.bind("<Left>", lambda e: key_nudge(-5))
root.bind("<Right>", lambda e: key_nudge(5))

# ---- radars
RSZ = 330
CC = RSZ / 2
RR = RSZ / 2 - 30
rf = tk.Frame(root, bg=BG)
rf.pack()
rf_canvas = tk.Canvas(rf, width=RSZ, height=RSZ, bg=BG, highlightthickness=0)
rf_canvas.pack(side="left", padx=8)
id_canvas = tk.Canvas(rf, width=RSZ, height=RSZ, bg=BG, highlightthickness=0)
id_canvas.pack(side="left", padx=8)

bars = tk.Canvas(root, width=860, height=110, bg=BG, highlightthickness=0)
bars.pack(pady=4)
tk.Button(root, text="RE-LEARN RF BASELINE (area must be drone-free)",
          command=relearn.set).pack(pady=2)


def polar(c, brg, r):
    """compass bearing (deg, clockwise from N) + radius -> canvas x,y"""
    a = math.radians(brg)
    return CC + r * math.sin(a), CC - r * math.cos(a)


def draw_frame(c, title, ring_labels):
    c.delete("all")
    c.create_text(CC, 10, text=title, fill="#06B6D4", font=("Helvetica", 9, "bold"))
    for frac, lbl in zip((1 / 3, 2 / 3, 1), ring_labels):
        r = RR * frac
        c.create_oval(CC - r, CC - r, CC + r, CC + r, outline="#1F2937")
        c.create_text(CC + 4, CC - r + 7, text=lbl, fill="#4B5563",
                      font=("Helvetica", 7), anchor="w")
    for b, t in ((0, "N"), (90, "E"), (180, "S"), (270, "W")):
        x0, y0 = polar(c, b, RR)
        c.create_line(CC, CC, x0, y0, fill="#1F2937")
        x1, y1 = polar(c, b, RR + 12)
        c.create_text(x1, y1, text=t, fill="#9CA3AF", font=("Helvetica", 8, "bold"))


def estimate_bearing(samples):
    """samples: [(bucket, delta_db)]. Returns (bearing, peak_db) or None."""
    if len(samples) < 4:
        return None
    peak_b, peak_d = max(samples, key=lambda s: s[1])
    others = [d for b, d in samples if b != peak_b]
    if peak_d < THRESH_DB or peak_d - statistics.median(others) < 6:
        return None
    sx = sy = 0.0
    for b, d in samples:
        diff = min((b - peak_b) % NB, (peak_b - b) % NB)
        if diff <= 1:
            w = 10 ** (d / 10)
            ang = math.radians(b * BUCKET)
            sx += w * math.sin(ang)
            sy += w * math.cos(ang)
    return math.degrees(math.atan2(sx, sy)) % 360, peak_d


def draw_rf_radar(band):
    c = rf_canvas
    draw_frame(c, f"RF BEARING - {band}  (radius = dB above floor)",
               ("13", "27", "40 dB"))
    now = time.time()
    with lock:
        log = dict(bearing_log[band])
        hd = heading_deg
    samples = []
    for b, (d, t, _) in log.items():
        age = now - t
        if age > 180:
            continue
        samples.append((b, d))
        r = max(min(d, 40) / 40 * RR, 3)
        hot, fresh = d >= THRESH_DB, age < 45
        col = ("#EF4444" if fresh else "#7F3B3B") if hot else ("#1E3A5F" if fresh else "#16263d")
        c.create_arc(CC - r, CC - r, CC + r, CC + r,
                     start=90 - (b * BUCKET + BUCKET / 2), extent=BUCKET,
                     fill=col, outline="")
    hx, hy = polar(c, hd, RR)
    c.create_line(CC, CC, hx, hy, fill="#10B981", width=2)
    est = estimate_bearing(samples)
    if est:
        ex, ey = polar(c, est[0], RR)
        c.create_line(CC, CC, ex, ey, fill="#FACC15", width=2, dash=(5, 3))
        c.create_text(CC, RSZ - 14, fill="#FACC15", font=("Helvetica", 9, "bold"),
                      text=f"PEAK ~{est[0]:.0f}\u00b0 (+/-20\u00b0 typical)  {est[1]:.0f} dB")
    else:
        c.create_text(CC, RSZ - 14, fill="#9CA3AF", font=("Helvetica", 8),
                      text=f"BEARING UNKNOWN - {len(samples)}/{NB} headings sampled. "
                           "Rotate slowly, pause ~3s per 10\u00b0")


def draw_id_map():
    c = id_canvas
    with lock:
        p0 = own_pos
        items = [(t["info"].get("uid", t["addr"]), t["info"].get("pos"),
                  t["info"].get("op")) for t in targets.values()]
    if p0 is None:
        draw_frame(c, "REMOTE ID MAP (self-reported GPS)", ("", "", ""))
        c.create_text(CC, CC, fill="#9CA3AF", font=("Helvetica", 9),
                      text="Enter own LAT/LON above\nto enable this map")
        return
    k = 111320.0
    cosl = math.cos(math.radians(p0[0]))
    pts = []
    for uid, pos, op in items:
        for kind, p in (("drone", pos), ("op", op)):
            if p and p != (0.0, 0.0):
                dn, de = (p[0] - p0[0]) * k, (p[1] - p0[1]) * k * cosl
                pts.append((uid, kind, math.hypot(dn, de),
                            math.degrees(math.atan2(de, dn)) % 360))
    maxd = max((p[2] for p in pts), default=0)
    rng = next((r for r in (200, 500, 1000, 2000, 5000, 10000, 20000, 50000)
                if maxd * 1.1 <= r), 100000)
    lab = tuple(f"{rng * f / 1000:.1f} km" if rng >= 1000 else f"{rng * f:.0f} m"
                for f in (1 / 3, 2 / 3, 1))
    draw_frame(c, "REMOTE ID MAP (self-reported GPS, N up)", lab)
    c.create_oval(CC - 3, CC - 3, CC + 3, CC + 3, fill="#10B981", outline="")
    for uid, kind, dist, brg in pts:
        x, y = polar(c, brg, dist / rng * RR)
        if kind == "drone":
            c.create_oval(x - 6, y - 6, x + 6, y + 6, fill="#EF4444", outline="#FFFFFF")
            c.create_text(x, y + 15, fill="#EF4444", font=("Helvetica", 7, "bold"),
                          text=f"{uid[:12]} {dist:.0f}m {brg:.0f}\u00b0")
        else:
            c.create_polygon(x, y - 6, x - 6, y + 5, x + 6, y + 5, fill="#FACC15", outline="")
            c.create_text(x, y + 15, fill="#FACC15", font=("Helvetica", 7), text="operator")


def fmt_info(i):
    parts = []
    if "uid" in i: parts.append(i["uid"])
    if "ua" in i: parts.append(i["ua"])
    if "pos" in i: parts.append("pos %.5f,%.5f" % i["pos"])
    if "alt" in i: parts.append("alt %.0fm" % i["alt"])
    if "op" in i: parts.append("operator %.5f,%.5f" % i["op"])
    return "  ".join(parts) or "(partial data)"


def refresh():
    now = time.time()
    with lock:
        for k in [k for k, t in targets.items() if now - t["seen"] > TARGET_TTL]:
            del targets[k]
        rows = [(t["source"], t["addr"], fmt_info(t["info"]),
                 "n/a" if t.get("rssi") is None else f"{t['rssi']} dBm",
                 f"{now - t['seen']:.0f}s") for t in targets.values()]
        bands = dict(band_state)
    tree.delete(*tree.get_children())
    for r in rows:
        tree.insert("", "end", values=r)

    rf_alert = [n for n, s in bands.items() if s["alert"]]
    if rows or rf_alert:
        what = []
        if rows:
            what.append(f"{len(rows)} REMOTE-ID DRONE(S)")
        if rf_alert:
            what.append("RF: " + ", ".join(rf_alert))
        banner.config(text="WARNING  " + " | ".join(what), fg="#EF4444")
    else:
        banner.config(text="NO DETECTION", fg="#10B981")
    status_lbl.config(text="   ".join(f"{k}: {v}" for k, v in status.items()))

    draw_rf_radar(band_var.get())
    draw_id_map()

    bars.delete("all")
    bars.create_text(10, 8, anchor="w", fill="#06B6D4", font=("Helvetica", 8, "bold"),
                     text="RF ACTIVITY ABOVE BASELINE / NOISE FLOOR, ALL BANDS (dB)")
    w = 860 / len(BANDS)
    for i, (n, s) in enumerate(bands.items()):
        x = i * w + 20
        h = min(s["delta"], 40) * 1.8
        col = "#EF4444" if s["alert"] else "#06B6D4"
        bars.create_rectangle(x, 90 - h, x + w - 50, 90, fill=col, outline="")
        bars.create_text(x + (w - 50) / 2, 102, text=f"{n} [{MODE_TAG[DETECT_MODE[n]]}]", fill="#FFFFFF", font=("Helvetica", 8))
        bars.create_text(x + (w - 50) / 2, max(20, 84 - h),
                         text=f"{s['delta']:.0f} dB / {s['bins']} bins",
                         fill="#9CA3AF", font=("Helvetica", 7))
    root.after(500, refresh)


for fn in (ble_thread, wifi_thread, router_thread, hackrf_thread):
    threading.Thread(target=fn, daemon=True).start()
root.after(500, refresh)
root.mainloop()