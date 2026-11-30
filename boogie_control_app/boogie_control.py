#!/usr/bin/env python3
"""
Boogie Control — PC app for the ESP1 remote (USB cable or Bluetooth LE).

  * 5 virtual buttons that behave exactly like the physical ones (press / release are sent
    to ESP1, so the same tap / double-tap / tap+hold gestures work with the mouse)
  * map with ESP1 (you) and the Boogie (arrow = heading) + trail, Pos1 / Pos2
  * boat speed (big number + 60 s history), mode, armed, battery, GPS, link quality
  * simulate ESP1's GPS position: right-click the map, type coordinates, step N/E/S/W
    or "drive" with a speed and course → test FOLLOW / GOTO without walking around

Install:   pip install tkintermapview pyserial bleak pillow
Run:       python boogie_control.py

ESP1 firmware: ESP1_Remote_v2.ino  (line protocol documented at the top of that file)
"""

import asyncio
import collections
import math
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

import serial
import serial.tools.list_ports
import tkintermapview
from PIL import Image, ImageDraw, ImageTk

try:
    from bleak import BleakClient, BleakScanner
    HAVE_BLE = True
except ImportError:  # app still works over USB
    HAVE_BLE = False

APP_TITLE = "Boogie Control"
BLE_NAME_HINT = "Boogie"
NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # we write
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # ESP1 notifies

# Field order of the "$T" telemetry line (must match sendPcTelemetry() in ESP1)
T_FIELDS = ["lq", "link", "rssi", "snr", "fix", "sim", "lat", "lon", "spd", "crs", "sats", "cmp",
            "b_ok", "fc", "armed", "mode", "b_pos", "b_lat", "b_lon", "b_fix", "b_sats", "b_spd",
            "b_hdg", "b_bat", "thr", "esp3", "up_rssi", "up_snr", "cmd", "cmd_state", "handover"]
T_STRINGS = {"cmd", "cmd_state"}

ROVER_MODES = {0: "MANUAL", 1: "ACRO", 3: "STEERING", 4: "HOLD", 5: "LOITER", 6: "FOLLOW",
               7: "SIMPLE", 8: "DOCK", 9: "CIRCLE", 10: "AUTO", 11: "RTL", 12: "SMART RTL",
               15: "GUIDED", 16: "INITIALISING"}
GPS_FIX = {0: "no GPS", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}

TILE_SERVERS = {
    "OpenStreetMap": ("https://a.tile.openstreetmap.org/{z}/{x}/{y}.png", 19),
    "Satellite (Esri)": ("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
                         "MapServer/tile/{z}/{y}/{x}", 19),
}

# button number, title, gesture help
BUTTONS = [
    (1, "HOLD", "press"),
    (2, "FOLLOW ME", "tap"),
    (3, "GOTO / SAVE", "tap = go P1    2× tap = go P2\ntap+hold = save P1    2× tap+hold = save P2"),
    (4, "RTH", "tap"),
    (5, "ARM / DISARM", "tap, then hold 2 s"),
]


# ───────────────────────────── geometry helpers ─────────────────────────────
def dist_bearing(lat1, lon1, lat2, lon2):
    dn = math.radians(lat2 - lat1)
    de = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2))
    d = math.hypot(dn, de) * 6371000.0
    b = (math.degrees(math.atan2(de, dn)) + 360.0) % 360.0
    return d, b


def move(lat, lon, dist_m, course_deg):
    c = math.radians(course_deg)
    dlat = dist_m * math.cos(c) / 6371000.0
    dlon = dist_m * math.sin(c) / (6371000.0 * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


# ───────────────────────────── transports ─────────────────────────────
class SerialLink:
    """ESP1 over the USB cable (CP2102 → COMx / /dev/ttyUSBx), 115200 baud."""

    def __init__(self, events: queue.Queue):
        self.events = events
        self.ser = None
        self.alive = False
        self.lock = threading.Lock()

    @staticmethod
    def list_ports():
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect(self, port):
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200
        ser.timeout = 0.2
        ser.dtr = False          # don't reset the ESP32 when opening the port
        ser.rts = False
        ser.open()
        self.ser = ser
        self.alive = True
        threading.Thread(target=self._reader, daemon=True).start()
        self.events.put(("status", f"Connected via USB ({port})"))

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                chunk = self.ser.read(512)
            except (serial.SerialException, OSError, TypeError):
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.events.put(("line", line.decode("utf-8", "replace").strip()))
        if self.alive:
            self.alive = False
            self.events.put(("status", "USB connection lost"))
            self.events.put(("disconnected", None))

    def send(self, line):
        if not self.alive:
            return
        with self.lock:
            try:
                self.ser.write((line + "\n").encode())
            except (serial.SerialException, OSError):
                pass

    def close(self):
        self.alive = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass

    @property
    def connected(self):
        return self.alive


class BleLink:
    """ESP1 over Bluetooth LE (Nordic UART service). Bleak runs in its own asyncio thread."""

    def __init__(self, events: queue.Queue):
        self.events = events
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()
        self.client = None
        self.buf = b""
        self.alive = False
        self.write_lock = None

    def _run(self, coro, on_done=None):
        fut = asyncio.run_coroutine_threadsafe(coro, self.loop)
        if on_done:
            fut.add_done_callback(on_done)
        return fut

    def scan(self):
        async def _scan():
            devices = await BleakScanner.discover(timeout=4.0, return_adv=True)
            found = []
            for dev, adv in devices.values():
                name = dev.name or adv.local_name or ""
                uuids = [u.lower() for u in (adv.service_uuids or [])]
                if BLE_NAME_HINT.lower() in name.lower() or NUS_SERVICE in uuids:
                    found.append(f"{name or '?'} [{dev.address}]")
            return found

        def done(fut):
            try:
                self.events.put(("ble_scan", fut.result()))
            except Exception as e:  # noqa: BLE001
                self.events.put(("status", f"BLE scan failed: {e}"))
                self.events.put(("ble_scan", []))
        self._run(_scan(), done)

    def connect(self, address):
        async def _connect():
            self.write_lock = asyncio.Lock()
            self.client = BleakClient(address, disconnected_callback=self._on_disconnect)
            await self.client.connect(timeout=15.0)
            await self.client.start_notify(NUS_TX, self._on_notify)
            self.alive = True

        def done(fut):
            try:
                fut.result()
                self.events.put(("status", f"Connected via Bluetooth ({address})"))
                self.events.put(("connected", None))
            except Exception as e:  # noqa: BLE001
                self.events.put(("status", f"Bluetooth connect failed: {e}"))
                self.events.put(("disconnected", None))
        self._run(_connect(), done)

    def _on_notify(self, _char, data: bytearray):
        self.buf += bytes(data)
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            self.events.put(("line", line.decode("utf-8", "replace").strip()))

    def _on_disconnect(self, _client):
        if self.alive:
            self.alive = False
            self.events.put(("status", "Bluetooth connection lost"))
            self.events.put(("disconnected", None))

    def send(self, line):
        if not self.alive or self.client is None:
            return

        async def _write():
            data = (line + "\n").encode()
            mtu = getattr(self.client, "mtu_size", 23) or 23
            chunk = max(20, min(mtu - 3, 180))
            async with self.write_lock:
                for i in range(0, len(data), chunk):
                    await self.client.write_gatt_char(NUS_RX, data[i:i + chunk], response=True)

        def done(fut):
            if fut.exception():
                self.events.put(("status", f"BLE write failed: {fut.exception()}"))
        self._run(_write(), done)

    def close(self):
        was = self.alive
        self.alive = False
        if self.client is not None and was:
            try:
                self._run(self.client.disconnect()).result(timeout=5)
            except Exception:
                pass

    @property
    def connected(self):
        return self.alive


# ───────────────────────────── map icons ─────────────────────────────
class Icons:
    def __init__(self):
        self.cache = {}

    def boat(self, heading, armed):
        if heading is None or heading < 0:
            key = ("boat-dot", armed)
            if key not in self.cache:
                img = Image.new("RGBA", (26, 26), (0, 0, 0, 0))
                d = ImageDraw.Draw(img)
                d.ellipse((3, 3, 23, 23), fill="#d62828" if armed else "#555555", outline="white", width=3)
                self.cache[key] = ImageTk.PhotoImage(img)
            return self.cache[key]
        a = int(round(heading / 5.0)) * 5 % 360
        key = ("boat", a, armed)
        if key not in self.cache:
            s = 44
            img = Image.new("RGBA", (s, s), (0, 0, 0, 0))
            d = ImageDraw.Draw(img)
            pts = [(22, 2), (36, 38), (22, 30), (8, 38)]          # arrow pointing up (north)
            d.polygon(pts, fill="#d62828" if armed else "#444444", outline="white")
            d.line(pts + [pts[0]], fill="white", width=2)
            img = img.rotate(-a, resample=Image.BICUBIC)          # PIL rotates counter-clockwise
            self.cache[key] = ImageTk.PhotoImage(img)
        return self.cache[key]

    def me(self, sim):
        key = ("me", sim)
        if key not in self.cache:
            img = Image.new("RGBA", (24, 24), (0, 0, 0, 0))
            d = ImageDraw.Draw(img)
            d.ellipse((2, 2, 22, 22), fill="#f77f00" if sim else "#1d70e0", outline="white", width=3)
            self.cache[key] = ImageTk.PhotoImage(img)
        return self.cache[key]


# ───────────────────────────── the app ─────────────────────────────
class BoogieApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(APP_TITLE)
        w = min(1400, self.winfo_screenwidth() - 40)
        h = min(920, self.winfo_screenheight() - 80)
        self.geometry(f"{w}x{h}")
        self.minsize(1100, 700)

        self.events = queue.Queue()
        self.link = None
        self.ble = None
        self.t = {}                       # last telemetry
        self.t_time = 0.0
        self.stored = {1: None, 2: None}  # (lat, lon) or None
        self.speed_hist = collections.deque()
        self.trail = []
        self.trail_path = None
        self.centered = False
        self.icons = Icons()
        self.last_cmd_shown = ("-", "-")

        # simulation state
        self.sim_on = tk.BooleanVar(value=False)
        self.sim_lat = None
        self.sim_lon = None
        self.sim_driving = False
        self.sim_last = time.time()

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(30, self._poll_events)
        self.after(200, self._tick_sim)
        self.after(400, self._tick_keepalive)
        self.after(500, self._tick_stale)

    # ── UI ───────────────────────────────────────────────
    def _build_ui(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Big.TLabel", font=("Segoe UI", 26, "bold"))
        style.configure("Mid.TLabel", font=("Segoe UI", 15, "bold"))
        style.configure("Small.TLabel", font=("Segoe UI", 9))

        # connection bar
        bar = ttk.Frame(self, padding=(8, 6))
        bar.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(bar, text="Connection:").pack(side=tk.LEFT)
        self.transport = ttk.Combobox(bar, state="readonly", width=14,
                                      values=["USB cable"] + (["Bluetooth LE"] if HAVE_BLE else []))
        self.transport.current(1 if HAVE_BLE else 0)          # Bluetooth LE by default
        self.transport.pack(side=tk.LEFT, padx=4)
        self.transport.bind("<<ComboboxSelected>>", lambda e: self.refresh_devices())
        self.device = ttk.Combobox(bar, width=38)
        self.device.pack(side=tk.LEFT, padx=4)
        self.refresh_btn = ttk.Button(bar, text="Refresh", command=self.refresh_devices)
        self.refresh_btn.pack(side=tk.LEFT, padx=2)
        self.connect_btn = ttk.Button(bar, text="Connect", command=self.toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=6)
        self.status = ttk.Label(bar, text="Not connected", foreground="#a00")
        self.status.pack(side=tk.LEFT, padx=10)
        self.tiles = ttk.Combobox(bar, state="readonly", width=16, values=list(TILE_SERVERS))
        self.tiles.set("Satellite (Esri)")
        self.tiles.bind("<<ComboboxSelected>>", self._set_tiles)
        self.tiles.pack(side=tk.RIGHT, padx=4)
        ttk.Label(bar, text="Map:").pack(side=tk.RIGHT)
        self.click_mode = ttk.Combobox(bar, state="readonly", width=20,
                                       values=["Left click: pan only", "Left click: move ESP1",
                                               "Left click: set Pos1", "Left click: set Pos2"])
        self.click_mode.current(0)
        self.click_mode.pack(side=tk.RIGHT, padx=4)
        self.follow_boat = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="Keep boat centered", variable=self.follow_boat).pack(side=tk.RIGHT, padx=8)

        # bottom: buttons + log
        bottom = ttk.Frame(self, padding=(8, 4))
        bottom.pack(side=tk.BOTTOM, fill=tk.X)
        self._build_sim_row(bottom)
        self._build_buttons(bottom)

        # middle: map + sidebar
        mid = ttk.Frame(self)
        mid.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        # scrollable sidebar (small screens)
        holder = ttk.Frame(mid, width=372)
        holder.pack(side=tk.RIGHT, fill=tk.Y)
        holder.pack_propagate(False)
        sc = tk.Canvas(holder, highlightthickness=0, width=356)
        vs = ttk.Scrollbar(holder, orient=tk.VERTICAL, command=sc.yview)
        sc.configure(yscrollcommand=vs.set)
        vs.pack(side=tk.RIGHT, fill=tk.Y)
        sc.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        side = ttk.Frame(sc, padding=(6, 4))
        win = sc.create_window(0, 0, window=side, anchor=tk.NW)
        side.bind("<Configure>", lambda e: sc.configure(scrollregion=sc.bbox("all")))
        sc.bind("<Configure>", lambda e: sc.itemconfigure(win, width=e.width))
        self._build_sidebar(side)

        self.map = tkintermapview.TkinterMapView(mid, corner_radius=0)
        self.map.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.map.set_position(47.3769, 8.5417)   # until the first position arrives
        self.map.set_zoom(15)
        self.map.add_right_click_menu_command("Move simulated ESP1 here", self.sim_move_here, pass_coords=True)
        self.map.add_right_click_menu_command("Set Pos1 here", lambda c: self.set_stored(1, c), pass_coords=True)
        self.map.add_right_click_menu_command("Set Pos2 here", lambda c: self.set_stored(2, c), pass_coords=True)
        # Right-click: tkintermapview binds only one button number on macOS, but the right
        # mouse button is <Button-2> in older Tk and <Button-3> in newer Tk. Bind all variants,
        # plus Ctrl-click for trackpads.
        cv = self.map.canvas
        for seq in ("<Button-2>", "<Button-3>"):
            cv.unbind(seq)
            cv.bind(seq, self.map.mouse_right_click)
        if sys.platform == "darwin":
            cv.bind("<Control-Button-1>", self.map.mouse_right_click)
        self.map.add_left_click_map_command(self.on_map_left_click)
        self._set_tiles()

        self.me_marker = None
        self.boat_marker = None
        self.p_markers = {1: None, 2: None}
        self.refresh_devices()

    def _build_sim_row(self, parent):
        sim = ttk.LabelFrame(parent, text="Simulate ESP1 GPS position  (or right-click the map)", padding=(6, 2))
        sim.pack(fill=tk.X, pady=(0, 4))
        ttk.Checkbutton(sim, text="Simulation ON", variable=self.sim_on,
                        command=self.sim_toggle).pack(side=tk.LEFT)
        ttk.Label(sim, text="   Lat").pack(side=tk.LEFT)
        self.e_lat = ttk.Entry(sim, width=12)
        self.e_lat.pack(side=tk.LEFT, padx=2)
        ttk.Label(sim, text="Lon").pack(side=tk.LEFT)
        self.e_lon = ttk.Entry(sim, width=12)
        self.e_lon.pack(side=tk.LEFT, padx=2)
        ttk.Button(sim, text="Set", width=5, command=self.sim_set_from_entries).pack(side=tk.LEFT, padx=2)

        ttk.Label(sim, text="     Step").pack(side=tk.LEFT)
        self.e_step = ttk.Spinbox(sim, from_=1, to=500, width=5)
        self.e_step.set(10)
        self.e_step.pack(side=tk.LEFT, padx=2)
        ttk.Label(sim, text="m").pack(side=tk.LEFT)
        for txt, crs in [("N", 0), ("S", 180), ("W", 270), ("E", 90)]:
            ttk.Button(sim, text=txt, width=3, command=lambda c=crs: self.sim_step(c)).pack(side=tk.LEFT, padx=1)

        ttk.Label(sim, text="     Move at").pack(side=tk.LEFT)
        self.e_speed = ttk.Spinbox(sim, from_=0.1, to=10, increment=0.1, width=5)
        self.e_speed.set(1.0)
        self.e_speed.pack(side=tk.LEFT, padx=2)
        ttk.Label(sim, text="m/s, course").pack(side=tk.LEFT)
        self.e_course = ttk.Spinbox(sim, from_=0, to=359, increment=5, width=5, wrap=True)
        self.e_course.set(0)
        self.e_course.pack(side=tk.LEFT, padx=2)
        ttk.Label(sim, text="°").pack(side=tk.LEFT)
        self.drive_btn = ttk.Button(sim, text="Start", width=6, command=self.sim_drive_toggle)
        self.drive_btn.pack(side=tk.LEFT, padx=4)

    def _build_buttons(self, parent):
        row = ttk.Frame(parent)
        row.pack(fill=tk.X)
        self.vbuttons = {}
        colors = {1: "#ffd166", 2: "#8ecae6", 3: "#b8e0a8", 4: "#cdb4db", 5: "#f4a3a3"}
        for n, title, helptext in BUTTONS:
            f = ttk.Frame(row, padding=3)
            f.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
            # A Label instead of a Button: macOS ignores button colours, and we need
            # separate press / release events anyway.
            b = tk.Label(f, text=f"{n}  {title}", font=("Helvetica", 16, "bold"), height=2,
                         bg=colors[n], fg="black", relief=tk.RAISED, bd=3, cursor="hand2")
            b.pack(fill=tk.X)
            b.bind("<ButtonPress-1>", lambda e, n=n: self.vbutton(n, True))
            b.bind("<ButtonRelease-1>", lambda e, n=n: self.vbutton(n, False))
            ttk.Label(f, text=helptext, style="Small.TLabel", justify=tk.CENTER).pack()
            self.vbuttons[n] = b

        direct = ttk.Frame(parent)
        direct.pack(fill=tk.X, pady=(2, 2))
        ttk.Label(direct, text="Direct commands (no gestures):").pack(side=tk.LEFT)
        for text, act in [("Go P1", "GOTO1"), ("Go P2", "GOTO2"), ("Save P1 = ESP1 pos", "SAVE1"),
                          ("Save P2 = ESP1 pos", "SAVE2"), ("HOLD", "HOLD"), ("FOLLOW", "FOLLOW"),
                          ("RTH", "RTL"), ("ARM", "ARM"), ("DISARM", "DISARM")]:
            ttk.Button(direct, text=text, command=lambda a=act: self.action(a)).pack(side=tk.LEFT, padx=2)

        logf = ttk.Frame(parent)
        logf.pack(fill=tk.X)
        self.log = tk.Text(logf, height=4, font=("Consolas", 9), state=tk.DISABLED, wrap=tk.NONE)
        sb = ttk.Scrollbar(logf, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side=tk.LEFT, fill=tk.X, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

    def _build_sidebar(self, side):
        # Boat
        boat = ttk.LabelFrame(side, text="Boogie", padding=6)
        boat.pack(fill=tk.X)
        top = ttk.Frame(boat)
        top.pack(fill=tk.X)
        self.l_mode = ttk.Label(top, text="—", style="Mid.TLabel")
        self.l_mode.pack(side=tk.LEFT)
        self.l_armed = tk.Label(top, text="", font=("Segoe UI", 12, "bold"), padx=6)
        self.l_armed.pack(side=tk.RIGHT)
        sp = ttk.Frame(boat)
        sp.pack(fill=tk.X, pady=(4, 0))
        self.l_speed = ttk.Label(sp, text="-- m/s", style="Big.TLabel")
        self.l_speed.pack(side=tk.LEFT)
        self.l_kmh = ttk.Label(sp, text="", style="Mid.TLabel", foreground="#555")
        self.l_kmh.pack(side=tk.RIGHT)
        self.speed_canvas = tk.Canvas(boat, height=70, bg="white", highlightthickness=1,
                                      highlightbackground="#ccc")
        self.speed_canvas.pack(fill=tk.X, pady=4)
        self.boat_rows = {}
        for key, label in [("hdg", "Heading"), ("bat", "Battery"), ("gps", "GPS"), ("thr", "Pedal (ESP3)"),
                           ("dist", "Distance to you"), ("fc", "Flight controller")]:
            r = ttk.Frame(boat)
            r.pack(fill=tk.X)
            ttk.Label(r, text=label + ":").pack(side=tk.LEFT)
            v = ttk.Label(r, text="—")
            v.pack(side=tk.RIGHT)
            self.boat_rows[key] = v

        self.handover_var = tk.BooleanVar(value=False)
        self.handover_hold_until = 0.0
        self.handover_cb = ttk.Checkbutton(boat, text="GX12 throttle when pedal is released",
                                           variable=self.handover_var, command=self.toggle_handover)
        self.handover_cb.pack(anchor=tk.W, pady=(4, 0))

        # ESP1 / link
        rem = ttk.LabelFrame(side, text="Remote (ESP1) & LoRa", padding=6)
        rem.pack(fill=tk.X, pady=(6, 0))
        self.rem_rows = {}
        for key, label in [("gps", "ESP1 GPS"), ("pos", "Position"), ("link", "LoRa link"),
                           ("rssi", "RSSI down / up"), ("cmd", "Last command"), ("p1", "Pos1"), ("p2", "Pos2")]:
            r = ttk.Frame(rem)
            r.pack(fill=tk.X)
            ttk.Label(r, text=label + ":").pack(side=tk.LEFT)
            v = ttk.Label(r, text="—")
            v.pack(side=tk.RIGHT)
            self.rem_rows[key] = v


    # ── logging / status ───────────────────────────────────
    def log_line(self, text):
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, time.strftime("%H:%M:%S  ") + text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 500:
            self.log.delete("1.0", "100.0")
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)

    def set_status(self, text, ok=None):
        color = "#070" if ok else ("#a00" if ok is False else "#333")
        self.status.configure(text=text, foreground=color)

    # ── connection ────────────────────────────────────────
    def is_ble(self):
        return self.transport.get() == "Bluetooth LE"

    def refresh_devices(self):
        if self.is_ble():
            if self.ble is None:
                self.ble = BleLink(self.events)
            self.device.configure(values=[])
            self.device.set("scanning…")
            self.refresh_btn.configure(state=tk.DISABLED)
            self.ble.scan()
        else:
            ports = SerialLink.list_ports()
            self.device.configure(values=ports)
            if ports and self.device.get() not in ports:
                self.device.set(ports[0])
            elif not ports:
                self.device.set("")

    def toggle_connect(self):
        if self.link is not None and self.link.connected:
            self.disconnect()
            return
        target = self.device.get().strip()
        if not target or target.startswith("scanning"):
            messagebox.showwarning(APP_TITLE, "Choose a serial port / Bluetooth device first.")
            return
        if self.is_ble():
            addr = target.split("[")[-1].rstrip("]") if "[" in target else target
            if self.ble is None:
                self.ble = BleLink(self.events)
            self.link = self.ble
            self.set_status(f"Connecting to {addr} …")
            self.connect_btn.configure(state=tk.DISABLED)
            self.ble.connect(addr)
        else:
            link = SerialLink(self.events)
            try:
                link.connect(target)
            except (serial.SerialException, OSError) as e:
                messagebox.showerror(APP_TITLE, f"Cannot open {target}:\n{e}")
                return
            self.link = link
            self._on_connected()

    def _on_connected(self):
        self.connect_btn.configure(text="Disconnect", state=tk.NORMAL)
        self.send("$H")
        if self.sim_on.get():
            self._send_sim()

    def disconnect(self):
        if self.link is not None:
            for n in self.vbuttons:
                self.send(f"$B,{n},0")
            self.link.close()
        self.link = None
        self.connect_btn.configure(text="Connect", state=tk.NORMAL)
        self.set_status("Not connected", False)

    def send(self, line):
        if self.link is not None and self.link.connected:
            self.link.send(line)

    # ── buttons / actions ─────────────────────────────────
    def vbutton(self, n, down):
        if self.link is None or not self.link.connected:
            if down:
                self.log_line("Not connected")
            return
        self.vbuttons[n].configure(relief=tk.SUNKEN if down else tk.RAISED)
        self.send(f"$B,{n},{1 if down else 0}")

    def action(self, act):
        if self.link is None or not self.link.connected:
            self.log_line("Not connected")
            return
        if act == "ARM" and not messagebox.askyesno(APP_TITLE, "Really ARM the Boogie?"):
            return
        self.send(f"$A,{act}")

    def on_map_left_click(self, coords):
        mode = self.click_mode.current()
        if mode == 1:
            self.sim_move_here(coords)
        elif mode in (2, 3):
            self.set_stored(mode - 1, coords)

    def toggle_handover(self):
        want = self.handover_var.get()
        if self.link is None or not self.link.connected:
            self.handover_var.set(not want)
            self.log_line("Not connected")
            return
        if want and not messagebox.askyesno(
                APP_TITLE,
                "When the pedal is released, the GX12 throttle lever controls the motors.\n\n"
                "The GX12 must then always be switched on: without an RC signal and with the pedal "
                "released, the FC triggers its radio failsafe (FS_ACTION, yours: RTL).\n\nEnable?"):
            self.handover_var.set(False)
            return
        self.handover_hold_until = time.time() + 4.0     # don't let old telemetry flip the box back
        self.send("$A,HANDOVER_ON" if want else "$A,HANDOVER_OFF")

    def set_stored(self, n, coords):
        lat, lon = coords
        if self.link is None or not self.link.connected:
            self.log_line("Not connected — Pos not sent to ESP1")
            return
        self.send(f"$W,{n},{lat:.7f},{lon:.7f}")

    # ── simulation ────────────────────────────────────────
    def _sim_start_position(self):
        try:
            return float(self.e_lat.get()), float(self.e_lon.get())
        except ValueError:
            pass
        t = self.t
        if t.get("fix") and not t.get("sim") and t.get("lat"):
            return t["lat"], t["lon"]
        if t.get("b_pos"):
            return move(t["b_lat"], t["b_lon"], 30, 180)
        return self.map.get_position()

    def sim_toggle(self):
        if self.sim_on.get():
            if self.sim_lat is None:
                self.sim_lat, self.sim_lon = self._sim_start_position()
            self._update_sim_entries()
            self._send_sim()
            self.log_line(f"Simulation ON at {self.sim_lat:.6f}, {self.sim_lon:.6f}")
        else:
            self.sim_driving = False
            self.drive_btn.configure(text="Start")
            self.send("$S,OFF")
            self.log_line("Simulation OFF — ESP1 uses its real GPS again")

    def sim_move_here(self, coords):
        self.sim_lat, self.sim_lon = coords
        if not self.sim_on.get():
            self.sim_on.set(True)
            self.sim_toggle()
        else:
            self._update_sim_entries()
            self._send_sim()

    def sim_set_from_entries(self):
        try:
            lat, lon = float(self.e_lat.get()), float(self.e_lon.get())
        except ValueError:
            messagebox.showwarning(APP_TITLE, "Enter latitude and longitude as decimal degrees.")
            return
        self.sim_move_here((lat, lon))

    def sim_step(self, course):
        if not self.sim_on.get():
            self.sim_on.set(True)
            self.sim_toggle()
        try:
            step = float(self.e_step.get())
        except ValueError:
            step = 10.0
        self.sim_lat, self.sim_lon = move(self.sim_lat, self.sim_lon, step, course)
        self._update_sim_entries()
        self._send_sim()

    def sim_drive_toggle(self):
        if not self.sim_on.get():
            self.sim_on.set(True)
            self.sim_toggle()
        self.sim_driving = not self.sim_driving
        self.sim_last = time.time()
        self.drive_btn.configure(text="Stop" if self.sim_driving else "Start")

    def _sim_speed_course(self):
        try:
            spd = max(0.0, float(self.e_speed.get()))
        except ValueError:
            spd = 0.0
        try:
            crs = float(self.e_course.get()) % 360
        except ValueError:
            crs = 0.0
        return spd, crs

    def _update_sim_entries(self):
        for e, v in ((self.e_lat, self.sim_lat), (self.e_lon, self.sim_lon)):
            e.delete(0, tk.END)
            e.insert(0, f"{v:.7f}")

    def _send_sim(self):
        if self.sim_lat is None:
            return
        spd, crs = self._sim_speed_course() if self.sim_driving else (0.0, 0.0)
        self.send(f"$S,{self.sim_lat:.7f},{self.sim_lon:.7f},{spd:.2f},{crs:.1f}")

    def _tick_sim(self):
        now = time.time()
        if self.sim_on.get() and self.sim_lat is not None:
            if self.sim_driving:
                spd, crs = self._sim_speed_course()
                self.sim_lat, self.sim_lon = move(self.sim_lat, self.sim_lon, spd * (now - self.sim_last), crs)
                self._update_sim_entries()
            self._send_sim()                      # 5 Hz, also keeps ESP1's sim velocity fresh
        self.sim_last = now
        self.after(200, self._tick_sim)

    def _tick_keepalive(self):
        self.send("$K")
        self.after(400, self._tick_keepalive)

    # ── incoming data ─────────────────────────────────────
    def _poll_events(self):
        try:
            for _ in range(200):
                kind, data = self.events.get_nowait()
                if kind == "line":
                    self.handle_line(data)
                elif kind == "status":
                    self.set_status(data, ok="Connected" in data)
                    self.log_line(data)
                elif kind == "connected":
                    self._on_connected()
                elif kind == "disconnected":
                    self.link = None
                    self.connect_btn.configure(text="Connect", state=tk.NORMAL)
                    for b in self.vbuttons.values():
                        b.configure(relief=tk.RAISED)
                elif kind == "ble_scan":
                    self.refresh_btn.configure(state=tk.NORMAL)
                    if not self.is_ble():          # user switched to USB meanwhile
                        continue
                    self.device.configure(values=data)
                    self.device.set(data[0] if data else "")
                    self.log_line(f"Bluetooth scan: {len(data)} device(s) found"
                                  + ("" if data else " — is ESP1 powered and not connected elsewhere?"))
        except queue.Empty:
            pass
        self.after(30, self._poll_events)

    def handle_line(self, line):
        if not line.startswith("$") or len(line) < 3:
            return                                   # ESP1 debug output
        kind, _, rest = line[1:].partition(",")
        if kind == "T":
            self.handle_telemetry(rest.split(","))
        elif kind == "E":
            self.log_line(rest)
        elif kind == "P":
            p = rest.split(",")
            if len(p) >= 4:
                n, valid = int(p[0]), p[1] == "1"
                self.stored[n] = (float(p[2]), float(p[3])) if valid else None
                self.update_stored_markers()
        elif kind == "I":
            if not getattr(self, "_hello_seen", False):
                self.log_line(f"ESP1 firmware: {rest}")
                self._hello_seen = True

    def handle_telemetry(self, vals):
        if len(vals) != len(T_FIELDS):
            return
        t = {}
        try:
            for k, v in zip(T_FIELDS, vals):
                t[k] = v if k in T_STRINGS else (float(v) if "." in v else int(v))
        except ValueError:
            return
        self.t = t
        self.t_time = time.time()
        self.update_view()

    # ── view ─────────────────────────────────────────────
    def update_view(self):
        t = self.t
        b_ok = t["b_ok"] == 1
        fc = t["fc"] == 1

        # boat panel
        if not b_ok:
            self.l_mode.configure(text="NO LINK", foreground="#a00")
        elif not fc:
            self.l_mode.configure(text="NO FC", foreground="#a00")
        else:
            self.l_mode.configure(text=ROVER_MODES.get(t["mode"], f"mode {t['mode']}"), foreground="#000")
        if b_ok and fc:
            armed = t["armed"] == 1
            self.l_armed.configure(text="ARMED" if armed else "DISARMED",
                                   bg="#d62828" if armed else "#2a9d8f", fg="white")
        else:
            self.l_armed.configure(text="", bg=self.cget("bg"))

        if t["handover"] in (0, 1) and time.time() > self.handover_hold_until:
            self.handover_var.set(t["handover"] == 1)
        self.handover_cb.configure(state=tk.NORMAL if t["handover"] in (0, 1) else tk.DISABLED)

        if t["b_pos"]:
            spd = t["b_spd"]
            self.l_speed.configure(text=f"{spd:.1f} m/s")
            self.l_kmh.configure(text=f"{spd * 3.6:.1f} km/h  {spd * 1.94384:.1f} kn")
            self.speed_hist.append((time.time(), spd))
        else:
            self.l_speed.configure(text="-- m/s")
            self.l_kmh.configure(text="")
        self.draw_speed_history()

        rows = self.boat_rows
        rows["hdg"].configure(text=f"{t['b_hdg']:.0f}°" if b_ok and t["b_hdg"] >= 0 else "—")
        rows["bat"].configure(text=f"{t['b_bat']:.2f} V" if b_ok and t["b_bat"] > 0 else "—")
        rows["gps"].configure(text=f"{GPS_FIX.get(t['b_fix'], t['b_fix'])}, {t['b_sats']} sats" if b_ok else "—")
        rows["thr"].configure(text=f"{t['thr']} %" if t["esp3"] else "not connected")
        rows["fc"].configure(text=("connected" if fc else "no heartbeat") if b_ok else "—")
        if t["b_pos"] and t["fix"]:
            d, brg = dist_bearing(t["lat"], t["lon"], t["b_lat"], t["b_lon"])
            rows["dist"].configure(text=f"{d:.0f} m  @ {brg:.0f}°")
        else:
            rows["dist"].configure(text="—")

        # remote panel
        rr = self.rem_rows
        if t["sim"]:
            rr["gps"].configure(text="SIMULATED", foreground="#c25700")
        elif t["fix"]:
            rr["gps"].configure(text=f"fix, {t['sats']} sats", foreground="#070")
        else:
            rr["gps"].configure(text=f"no fix ({t['sats']} sats)", foreground="#a00")
        rr["pos"].configure(text=f"{t['lat']:.6f}, {t['lon']:.6f}" if t["fix"] else "—")
        link_txt = {0: "searching…", 1: f"OK  ({t['lq']} %)", 2: "LOST"}.get(t["link"], "?")
        rr["link"].configure(text=link_txt, foreground="#070" if t["link"] == 1 else "#a00")
        rr["rssi"].configure(text=f"{t['rssi']} / {t['up_rssi']} dBm   SNR {t['snr']}" if t["link"] else "—")
        rr["cmd"].configure(text=f"{t['cmd']}  {t['cmd_state']}" if t["cmd"] != "-" else "—")
        for n in (1, 2):
            p = self.stored[n]
            rr[f"p{n}"].configure(text=f"{p[0]:.6f}, {p[1]:.6f}" if p else "not set")

        self.update_map()

    def draw_speed_history(self):
        c = self.speed_canvas
        c.delete("all")
        now = time.time()
        while self.speed_hist and now - self.speed_hist[0][0] > 60:
            self.speed_hist.popleft()
        w = max(c.winfo_width(), 100)
        h = int(c.cget("height"))
        vmax = max([2.0] + [s for _, s in self.speed_hist]) * 1.15
        for frac in (0.5, 1.0):
            y = h - 4 - frac * (h - 14)
            c.create_line(30, y, w, y, fill="#eee")
            c.create_text(2, y, text=f"{vmax * frac:.1f}", anchor=tk.W, fill="#888", font=("Segoe UI", 7))
        if len(self.speed_hist) >= 2:
            pts = []
            for ts, s in self.speed_hist:
                pts += [30 + (w - 32) * (1 - (now - ts) / 60.0), h - 4 - s / vmax * (h - 14)]
            c.create_line(*pts, fill="#1d70e0", width=2)
        c.create_text(w - 4, 2, text="speed, last 60 s (m/s)", anchor=tk.NE, fill="#888", font=("Segoe UI", 7))

    def update_map(self):
        t = self.t
        # ESP1 (you)
        if t["fix"]:
            icon = self.icons.me(t["sim"] == 1)
            label = "You (SIM)" if t["sim"] else "You"
            if self.me_marker is None:
                self.me_marker = self.map.set_marker(t["lat"], t["lon"], text=label, icon=icon,
                                                     text_color="#1d4fa0")
            else:
                self.me_marker.set_position(t["lat"], t["lon"])
                self.me_marker.change_icon(icon)
                if self.me_marker.text != label:
                    self.me_marker.set_text(label)
        elif self.me_marker is not None:
            self.me_marker.delete()
            self.me_marker = None

        # Boat
        if t["b_pos"]:
            lat, lon = t["b_lat"], t["b_lon"]
            icon = self.icons.boat(t["b_hdg"] if t["b_hdg"] >= 0 else None, t["armed"] == 1)
            label = f"Boogie {t['b_spd']:.1f} m/s"
            if self.boat_marker is None:
                self.boat_marker = self.map.set_marker(lat, lon, text=label, icon=icon, text_color="#8b1a1a")
            else:
                self.boat_marker.set_position(lat, lon)
                self.boat_marker.change_icon(icon)
                self.boat_marker.set_text(label)
            if not self.trail or dist_bearing(*self.trail[-1], lat, lon)[0] > 0.7:
                self.trail.append((lat, lon))
                self.trail = self.trail[-600:]
                if len(self.trail) >= 2:
                    if self.trail_path is None:
                        self.trail_path = self.map.set_path(self.trail, color="#d62828", width=2)
                    else:
                        self.trail_path.set_position_list(self.trail)
            if self.follow_boat.get():
                self.map.set_position(lat, lon)

        if not self.centered:
            if t["b_pos"]:
                self.map.set_position(t["b_lat"], t["b_lon"])
                self.centered = True
            elif t["fix"]:
                self.map.set_position(t["lat"], t["lon"])
                self.centered = True

    def update_stored_markers(self):
        for n in (1, 2):
            p = self.stored[n]
            m = self.p_markers[n]
            if p is None:
                if m is not None:
                    m.delete()
                    self.p_markers[n] = None
            elif m is None:
                self.p_markers[n] = self.map.set_marker(p[0], p[1], text=f"Pos{n}",
                                                        marker_color_circle="#1b4332",
                                                        marker_color_outside="#40916c",
                                                        text_color="#1b4332")
            else:
                m.set_position(*p)

    def _tick_stale(self):
        if self.t_time and time.time() - self.t_time > 2.0 and self.link is not None:
            self.set_status("Connected, but no data from ESP1", ok=False)
        elif self.t_time and self.link is not None and self.link.connected:
            self.set_status("Connected — receiving", ok=True)
        self.after(500, self._tick_stale)

    def _set_tiles(self, _e=None):
        url, maxz = TILE_SERVERS[self.tiles.get()]
        self.map.set_tile_server(url, max_zoom=maxz)

    def on_close(self):
        if self.link is not None and self.link.connected:
            if self.sim_on.get():
                self.send("$S,OFF")          # ESP1 goes back to its real GPS
            for n in self.vbuttons:
                self.send(f"$B,{n},0")
            time.sleep(0.2)
            self.link.close()
        self.destroy()


def check_tk():
    """Apple's built-in Python (/usr/bin/python3) ships Tk 8.5, which draws blank windows
    on current macOS. Stop with a clear message instead of showing an empty window."""
    patch = tk.Tcl().eval("info patchlevel")
    print(f"Python {sys.version.split()[0]} ({sys.executable}), Tk {patch}")
    major_minor = tuple(int(x) for x in patch.split(".")[:2])
    if major_minor < (8, 6):
        print("\n*** This Python uses Tk " + patch + ", which is too old: the window would stay blank.\n"
              "*** On macOS install Python from https://www.python.org/downloads/ (includes Tk 8.6)\n"
              "*** or with Homebrew:  brew install python python-tk\n"
              "*** then:  python3.12 -m pip install -r requirements.txt  and run the app with that python.\n"
              "*** (Start anyway with:  --force)")
        if "--force" not in sys.argv:
            sys.exit(1)


if __name__ == "__main__":
    check_tk()
    BoogieApp().mainloop()
