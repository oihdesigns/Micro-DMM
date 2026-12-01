"""
powerwatch_gui.py -- host GUI for OpenLeadDetect_Feather_PowerWatch.

Connect over USB (pick the COM port) or Wi-Fi (type the board's IP, IP:port
or powerwatch.local:8080 into the same box).  Both speak the same line
protocol, so every tab works either way.

Tabs:
  Status    live reading, supply state, own power, alarms, ntfy, trend chart
  Events    the device's event log (loaded with !LOG, then live)
  Settings  alarm conditions, notifications, measurement, network -- built
            from the device's !CFG dump, so new firmware keys appear here
            without changing this file
  Console   raw lines and a command box

Requires: pip install pyserial
"""

import csv
import json
import os
import queue
import socket
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports

SETTINGS_FILE = os.path.join(os.path.expanduser("~"), ".powerwatch_gui.json")
DEFAULT_ADDR = "powerwatch.local:8080"
GROUP_ORDER = ["Alarms", "Notify", "Measure", "Power", "Network", "Device"]

STATE_COLORS = {
    "PRESENT": ("#0b6623", "white", "SUPPLY ON"),
    "OFF": ("#a00000", "white", "NO V - CONNECTED"),
    "OPEN": ("#b35900", "white", "LEAD OPEN"),
    "UNKNOWN": ("#555555", "white", "STARTING"),
}


# ----------------------------------------------------------------------------
#  Transport
# ----------------------------------------------------------------------------
class TcpSerial:
    """Minimal pyserial look-alike over TCP (same idea as Giga_RemoteController)."""

    def __init__(self, host, port=8080, timeout=0.5):
        if ":" in host:
            host, port_str = host.rsplit(":", 1)
            try:
                port = int(port_str)
            except ValueError:
                port = 8080
        self._sock = socket.create_connection((host, int(port)), timeout=8)
        self._sock.settimeout(timeout)
        self._buf = bytearray()
        self.is_open = True

    def write(self, data: bytes) -> int:
        self._sock.sendall(data)
        return len(data)

    def readline(self) -> bytes:
        while b"\n" not in self._buf:
            try:
                chunk = self._sock.recv(4096)
            except socket.timeout:
                return b""
            if not chunk:
                self.is_open = False
                line, self._buf = bytes(self._buf), bytearray()
                return line
            self._buf.extend(chunk)
        idx = self._buf.index(b"\n") + 1
        line = bytes(self._buf[:idx])
        del self._buf[:idx]
        return line

    def close(self):
        self.is_open = False
        try:
            self._sock.close()
        except OSError:
            pass


def is_network_port(port: str) -> bool:
    p = port.strip()
    if p.upper().startswith("COM") or p.startswith("/dev/"):
        return False
    return "." in p or ":" in p


class Link:
    """Owns the connection and a reader thread that feeds a queue."""

    def __init__(self, rx_queue):
        self.q = rx_queue
        self.conn = None
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.thread = None
        self.label = ""

    def open(self, port: str):
        port = port.strip()
        if is_network_port(port):
            self.conn = TcpSerial(port)
            self.label = f"Wi-Fi {port}"
        else:
            self.conn = serial.Serial(port, 115200, timeout=0.2)
            self.conn.dtr = True
            self.label = f"USB {port}"
        self.stop_evt.clear()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        while not self.stop_evt.is_set():
            try:
                raw = self.conn.readline()
            except (OSError, serial.SerialException) as exc:
                self.q.put(("__ERR__", str(exc)))
                return
            if raw:
                self.q.put(("line", raw.decode("utf-8", "replace").rstrip("\r\n")))
            elif not getattr(self.conn, "is_open", True):
                self.q.put(("__ERR__", "connection closed by the device"))
                return

    def send(self, line: str):
        if not self.conn:
            return False
        try:
            with self.lock:
                self.conn.write((line + "\n").encode("utf-8"))
            return True
        except (OSError, serial.SerialException) as exc:
            self.q.put(("__ERR__", str(exc)))
            return False

    def close(self):
        self.stop_evt.set()
        if self.conn:
            try:
                self.conn.close()
            except Exception:
                pass
        self.conn = None


# ----------------------------------------------------------------------------
#  Helpers
# ----------------------------------------------------------------------------
def fmt_dur(s):
    try:
        s = int(float(s))
    except (TypeError, ValueError):
        return "-"
    if s < 60:
        return f"{s}s"
    if s < 3600:
        return f"{s // 60}m {s % 60:02d}s"
    if s < 86400:
        return f"{s // 3600}h {(s // 60) % 60:02d}m"
    return f"{s // 86400}d {(s // 3600) % 24:02d}h"


def fmt_epoch(epoch, up):
    try:
        e = int(epoch)
    except (TypeError, ValueError):
        e = 0
    if e > 0:
        return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(e))
    return f"(boot +{fmt_dur(up)})"


def load_settings():
    try:
        with open(SETTINGS_FILE, "r", encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def save_settings(data):
    try:
        with open(SETTINGS_FILE, "w", encoding="utf-8") as fh:
            json.dump(data, fh, indent=2)
    except OSError:
        pass


# ----------------------------------------------------------------------------
#  GUI
# ----------------------------------------------------------------------------
class PowerWatchGUI:
    HISTORY_S = 15 * 60

    def __init__(self, root):
        self.root = root
        root.title("PowerWatch")
        root.geometry("980x700")
        self.rxq = queue.Queue()
        self.link = Link(self.rxq)
        self.connected = False
        self.prefs = load_settings()

        self.stat = {}
        self.events = {}                 # seq -> tuple
        self.cfg_rows = {}               # key -> dict(group,type,min,max,value)
        self.cfg_help = {}
        self.cfg_widgets = {}            # key -> (var, type)
        self.cfg_pending = False
        self.history = deque()           # (t, value, state)

        self._build_top()
        self.nb = ttk.Notebook(root)
        self.nb.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        self._build_status_tab()
        self._build_events_tab()
        self._build_settings_tab()
        self._build_console_tab()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self.poll_queue)
        self.root.after(1000, self.redraw_chart_tick)

    # ---------------- top bar ----------------
    def _build_top(self):
        bar = ttk.Frame(self.root)
        bar.pack(fill="x", padx=6, pady=6)
        ttk.Label(bar, text="Port / IP:").pack(side="left")
        self.port_var = tk.StringVar(value=self.prefs.get("last_port", DEFAULT_ADDR))
        self.port_box = ttk.Combobox(bar, textvariable=self.port_var, width=28)
        self.port_box.pack(side="left", padx=4)
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(bar, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=6)
        self.conn_label = ttk.Label(bar, text="Not connected", foreground="#888")
        self.conn_label.pack(side="left", padx=8)
        self.refresh_ports()

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        addrs = self.prefs.get("addresses", [])
        values = ports + [a for a in addrs if a not in ports]
        if DEFAULT_ADDR not in values:
            values.append(DEFAULT_ADDR)
        self.port_box["values"] = values

    def toggle_connect(self):
        if self.connected:
            self.disconnect()
            return
        port = self.port_var.get().strip()
        if not port:
            return
        self.conn_label.config(text=f"Connecting to {port}...", foreground="#888")
        self.root.update_idletasks()
        try:
            self.link.open(port)
        except Exception as exc:
            self.conn_label.config(text=f"Failed: {exc}", foreground="#b00")
            return
        self.connected = True
        self.conn_btn.config(text="Disconnect")
        self.conn_label.config(text=f"Connected ({self.link.label})", foreground="#070")
        self.prefs["last_port"] = port
        if is_network_port(port):
            addrs = self.prefs.setdefault("addresses", [])
            if port not in addrs:
                addrs.insert(0, port)
                del addrs[8:]
        save_settings(self.prefs)
        self.events.clear()
        self.ev_tree.delete(*self.ev_tree.get_children())
        for cmd in ("!STREAM,1", "!STATUS", "!CFG", "!LOG"):
            self.link.send(cmd)

    def disconnect(self, reason=None):
        self.link.close()
        self.connected = False
        self.conn_btn.config(text="Connect")
        txt = "Not connected" if not reason else f"Disconnected: {reason}"
        self.conn_label.config(text=txt, foreground="#b00" if reason else "#888")

    def send(self, cmd):
        if not self.connected:
            messagebox.showinfo("PowerWatch", "Not connected.")
            return False
        self.console_add(f">> {cmd}")
        return self.link.send(cmd)

    # ---------------- status tab ----------------
    def _build_status_tab(self):
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Status")

        top = ttk.Frame(tab)
        top.pack(fill="x", padx=8, pady=8)
        self.big_value = tk.Label(top, text="--", font=("Segoe UI", 40, "bold"), fg="#0a7ea4")
        self.big_value.pack(side="left")
        self.state_badge = tk.Label(top, text="NO DATA", font=("Segoe UI", 18, "bold"),
                                    bg="#555", fg="white", padx=16, pady=6)
        self.state_badge.pack(side="left", padx=20)
        self.state_since = ttk.Label(top, text="", font=("Segoe UI", 11))
        self.state_since.pack(side="left")

        self.alarm_bar = tk.Label(tab, text="", font=("Segoe UI", 12, "bold"),
                                  anchor="w", padx=8, pady=4)
        self.alarm_bar.pack(fill="x", padx=8)

        grid = ttk.Frame(tab)
        grid.pack(fill="x", padx=8, pady=6)
        self.fields = {}
        cols = [
            [("Supply", "sup"), ("Kind", "kind"), ("Mean / RMS / peak", "mrp"),
             ("ADC range / samples", "gainn"), ("Over range", "ovr"),
             ("Bridge (avg) / conf", "bridge"), ("Cycles (on events)", "cycles")],
            [("Monitor power", "usb"), ("VBUS", "vbus"), ("Battery", "batt"),
             ("Wi-Fi", "wifi"), ("Address", "addr"), ("Clock", "clock"), ("Uptime", "up")],
            [("Notifications", "ntfy"), ("Queued", "ntfyq"), ("Sent / failed", "ntfyok"),
             ("Last HTTP code", "ntfycode"), ("Firmware", "fw"), ("Name", "name"), ("", None)],
        ]
        for c, col in enumerate(cols):
            frame = ttk.Frame(grid)
            frame.grid(row=0, column=c, sticky="nw", padx=(0, 30))
            for r, (label, key) in enumerate(col):
                if key is None:
                    continue
                ttk.Label(frame, text=label + ":", foreground="#555").grid(row=r, column=0, sticky="w")
                v = ttk.Label(frame, text="-", font=("Segoe UI", 10, "bold"))
                v.grid(row=r, column=1, sticky="w", padx=6, pady=1)
                self.fields[key] = v

        btns = ttk.Frame(tab)
        btns.pack(fill="x", padx=8, pady=4)
        ttk.Button(btns, text="Acknowledge alarms", command=lambda: self.send("!ACK")).pack(side="left")
        ttk.Button(btns, text="Send test notification", command=lambda: self.send("!NTFYTEST")).pack(side="left", padx=6)
        ttk.Button(btns, text="Run bridge test", command=lambda: self.send("!BRIDGE")).pack(side="left")
        ttk.Button(btns, text="Refresh", command=lambda: self.send("!STATUS")).pack(side="left", padx=6)

        ttk.Label(tab, text="Reading, last 15 minutes (shaded: red = supply off, orange = lead open)",
                  foreground="#555").pack(anchor="w", padx=8, pady=(8, 0))
        self.chart = tk.Canvas(tab, height=200, bg="white", highlightthickness=1,
                               highlightbackground="#ccc")
        self.chart.pack(fill="both", expand=True, padx=8, pady=(2, 8))
        self.chart.bind("<Configure>", lambda e: self.redraw_chart())

    def update_status(self, s):
        self.stat = s
        state = s.get("sup", "UNKNOWN")
        bg, fg, text = STATE_COLORS.get(state, STATE_COLORS["UNKNOWN"])
        self.state_badge.config(text=text, bg=bg, fg=fg)
        self.state_since.config(text=f"for {fmt_dur(s.get('since'))}")

        kind = s.get("kind", "-")
        if state == "PRESENT":
            unit = "V AC" if kind == "AC" else "V DC"
            if s.get("ovr") == "1":
                # Past the linear range the reading is only approximate (can be high or low).
                self.big_value.config(text=f"~{float(s.get('sv', 0)):.1f} {unit} (over range)", fg="#c06000")
            else:
                self.big_value.config(text=f"{float(s.get('sv', 0)):.2f} {unit}", fg="#0a7ea4")
        else:
            self.big_value.config(text="0 V", fg="#888")

        alarms = s.get("alarms", "-")
        if alarms and alarms != "-":
            self.alarm_bar.config(text=f"ALARM: {alarms.replace('+', ', ')}", bg="#c00000", fg="white")
        else:
            self.alarm_bar.config(text="No active alarms", bg="#e8f5e9", fg="#1b5e20")

        f = self.fields

        def setf(key, val):
            f[key].config(text=val)

        setf("sup", state)
        setf("kind", kind)
        setf("mrp", f"{s.get('mean', '-')} / {s.get('rms', '-')} / {s.get('peak', '-')} V")
        setf("gainn", f"{s.get('gain', '-')} / {s.get('n', '-')}")
        setf("ovr", "YES - beyond the linear range, reading approximate" if s.get("ovr") == "1" else "no")
        setf("bridge", f"{s.get('bridge', '-')} ({s.get('bavg', '-')}) {s.get('rlabel', '')} / {s.get('conf', '-')}")
        setf("cycles", s.get("cycles", "-"))
        usb = s.get("usb", "-")
        setf("usb", {"1": "USB", "0": "ON BATTERY", "-": "not sensed (set VBUSPIN)"}.get(usb, usb))
        f["usb"].config(foreground="#c00000" if usb == "0" else "")
        setf("vbus", f"{s.get('vbus', '-')} V" if usb != "-" else "-")
        b = s.get("batt", "-1")
        setf("batt", "no gauge" if b.startswith("-") else f"{b}%  ({s.get('bv', '-')} V)")
        wifi = s.get("wifi", "-")
        rssi = s.get("rssi", "0")
        setf("wifi", f"{wifi}" + (f"  {rssi} dBm" if wifi == "STA" else ""))
        setf("addr", f"{s.get('ip', '-')}:{s.get('port', '')}  ({s.get('host', '')}.local)")
        setf("clock", fmt_epoch(s.get("time"), s.get("up")) + ("" if s.get("ntp") == "1" else "  (not synced)"))
        setf("up", fmt_dur(s.get("up")))
        setf("ntfy", "on" if s.get("ntfy") == "1" else "off (no topic)")
        setf("ntfyq", s.get("ntfyq", "-"))
        setf("ntfyok", f"{s.get('ntfyok', '-')} / {s.get('ntfyfail', '-')}")
        setf("ntfycode", s.get("ntfycode", "-"))
        setf("fw", s.get("fw", "-"))
        setf("name", s.get("name", "-"))

        try:
            val = float(s.get("sv", 0)) if state == "PRESENT" else 0.0
        except ValueError:
            val = 0.0
        now = time.time()
        self.history.append((now, val, state))
        while self.history and now - self.history[0][0] > self.HISTORY_S:
            self.history.popleft()

    def redraw_chart_tick(self):
        self.redraw_chart()
        self.root.after(2000, self.redraw_chart_tick)

    def redraw_chart(self):
        c = self.chart
        c.delete("all")
        w = max(c.winfo_width(), 50)
        h = max(c.winfo_height(), 50)
        if len(self.history) < 2:
            c.create_text(w / 2, h / 2, text="waiting for data", fill="#999")
            return
        now = time.time()
        t0 = now - self.HISTORY_S
        vals = [v for _, v, _ in self.history]
        vmin, vmax = min(vals + [0.0]), max(vals + [0.0])
        if vmax - vmin < 1e-6:
            vmax = vmin + 1.0
        pad = (vmax - vmin) * 0.1
        vmin -= pad
        vmax += pad
        left, right, top, bottom = 50, w - 10, 10, h - 20

        def x(t):
            return left + (t - t0) / self.HISTORY_S * (right - left)

        def y(v):
            return bottom - (v - vmin) / (vmax - vmin) * (bottom - top)

        pts = list(self.history)
        for i in range(len(pts) - 1):
            state = pts[i][2]
            if state in ("OFF", "OPEN"):
                color = "#f8d0d0" if state == "OFF" else "#fde3c4"
                c.create_rectangle(x(pts[i][0]), top, x(pts[i + 1][0]), bottom, fill=color, outline="")
        for frac in (0, 0.5, 1):
            v = vmin + frac * (vmax - vmin)
            c.create_line(left, y(v), right, y(v), fill="#eee")
            c.create_text(left - 4, y(v), text=f"{v:.1f}", anchor="e", fill="#666", font=("Segoe UI", 8))
        for name, key in (("low", "VLOW"), ("high", "VHIGH")):
            try:
                lim = float(self.cfg_rows.get(key, {}).get("value", 0))
            except ValueError:
                lim = 0
            if lim > 0 and vmin < lim < vmax:
                c.create_line(left, y(lim), right, y(lim), fill="#d33", dash=(4, 3))
                c.create_text(right, y(lim) - 6, text=f"{name} {lim:g}", anchor="e", fill="#d33",
                              font=("Segoe UI", 8))
        coords = []
        for t, v, _ in pts:
            coords += [x(t), y(v)]
        c.create_line(*coords, fill="#0a7ea4", width=2)
        c.create_text(left, bottom + 10, text="-15 min", anchor="w", fill="#666", font=("Segoe UI", 8))
        c.create_text(right, bottom + 10, text="now", anchor="e", fill="#666", font=("Segoe UI", 8))

    # ---------------- events tab ----------------
    def _build_events_tab(self):
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Events")
        bar = ttk.Frame(tab)
        bar.pack(fill="x", padx=8, pady=6)
        ttk.Button(bar, text="Reload from device", command=self.reload_log).pack(side="left")
        ttk.Button(bar, text="Export CSV...", command=self.export_log).pack(side="left", padx=6)
        ttk.Button(bar, text="Clear device log", command=self.clear_log).pack(side="left")
        self.ev_count = ttk.Label(bar, text="", foreground="#555")
        self.ev_count.pack(side="right")

        cols = ("seq", "time", "type", "text")
        frame = ttk.Frame(tab)
        frame.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self.ev_tree = ttk.Treeview(frame, columns=cols, show="headings")
        for col, width in zip(cols, (60, 160, 80, 600)):
            self.ev_tree.heading(col, text=col.capitalize())
            self.ev_tree.column(col, width=width, anchor="w", stretch=(col == "text"))
        sb = ttk.Scrollbar(frame, orient="vertical", command=self.ev_tree.yview)
        self.ev_tree.configure(yscrollcommand=sb.set)
        self.ev_tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.ev_tree.tag_configure("ALARM", background="#fbd5d5")
        self.ev_tree.tag_configure("CLEAR", background="#d9f2dc")
        self.ev_tree.tag_configure("USB", background="#fff3cd")
        self.ev_tree.tag_configure("BOOT", background="#e3ecfa")

    def add_event(self, parts):
        # $EV,<seq>,<epoch>,<up>,<TYPE>,<a>,<value>,<dur>,<text>
        try:
            seq = int(parts[0])
        except ValueError:
            return
        if seq in self.events:
            return
        epoch, up, etype, a, value, dur, text = parts[1:8]
        self.events[seq] = (seq, epoch, up, etype, a, value, dur, text)
        row = (seq, fmt_epoch(epoch, up), etype, text)
        # keep newest at the top
        children = self.ev_tree.get_children()
        index = 0
        for i, iid in enumerate(children):
            if int(self.ev_tree.set(iid, "seq")) < seq:
                index = i
                break
        else:
            index = len(children)
        self.ev_tree.insert("", index, values=row, tags=(etype,))
        self.ev_count.config(text=f"{len(self.events)} events")

    def reload_log(self):
        self.events.clear()
        self.ev_tree.delete(*self.ev_tree.get_children())
        self.send("!LOG")

    def clear_log(self):
        if messagebox.askyesno("PowerWatch", "Erase the event log on the device?"):
            if self.send("!LOGCLR"):
                self.events.clear()
                self.ev_tree.delete(*self.ev_tree.get_children())

    def export_log(self):
        if not self.events:
            messagebox.showinfo("PowerWatch", "No events to export.")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv",
                                            filetypes=[("CSV", "*.csv")],
                                            initialfile=f"powerwatch_events_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as fh:
            wr = csv.writer(fh)
            wr.writerow(["seq", "local_time", "epoch", "uptime_s", "type", "a", "value", "dur_s", "text"])
            for seq in sorted(self.events):
                s, epoch, up, etype, a, value, dur, text = self.events[seq]
                wr.writerow([s, fmt_epoch(epoch, up), epoch, up, etype, a, value, dur, text])

    # ---------------- settings tab ----------------
    def _build_settings_tab(self):
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Settings")
        bar = ttk.Frame(tab)
        bar.pack(fill="x", padx=8, pady=6)
        ttk.Button(bar, text="Reload", command=lambda: self.send("!CFG")).pack(side="left")
        ttk.Button(bar, text="Apply changes", command=self.apply_settings).pack(side="left", padx=6)
        ttk.Button(bar, text="Save to device flash", command=self.save_settings_dev).pack(side="left")
        ttk.Button(bar, text="Reconnect Wi-Fi", command=self.reconnect_wifi).pack(side="left", padx=6)
        ttk.Button(bar, text="Defaults", command=self.defaults).pack(side="left")
        self.cfg_status = ttk.Label(bar, text="", foreground="#555")
        self.cfg_status.pack(side="left", padx=12)

        outer = ttk.Frame(tab)
        outer.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self.cfg_canvas = tk.Canvas(outer, highlightthickness=0)
        sb = ttk.Scrollbar(outer, orient="vertical", command=self.cfg_canvas.yview)
        self.cfg_inner = ttk.Frame(self.cfg_canvas)
        self.cfg_inner.bind("<Configure>",
                            lambda e: self.cfg_canvas.configure(scrollregion=self.cfg_canvas.bbox("all")))
        self.cfg_canvas.create_window((0, 0), window=self.cfg_inner, anchor="nw")
        self.cfg_canvas.configure(yscrollcommand=sb.set)
        self.cfg_canvas.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.cfg_canvas.bind_all("<MouseWheel>", self._on_wheel)
        ttk.Label(self.cfg_inner, text="Connect to load settings.", foreground="#888").pack(padx=10, pady=10)

    def _on_wheel(self, event):
        if self.nb.index(self.nb.select()) == 2:
            self.cfg_canvas.yview_scroll(int(-event.delta / 120), "units")

    def build_settings_form(self):
        for child in self.cfg_inner.winfo_children():
            child.destroy()
        self.cfg_widgets.clear()
        groups = {}
        for key, row in self.cfg_rows.items():
            groups.setdefault(row["group"], []).append(key)
        order = [g for g in GROUP_ORDER if g in groups] + [g for g in groups if g not in GROUP_ORDER]
        for g in order:
            lf = ttk.LabelFrame(self.cfg_inner, text=g)
            lf.pack(fill="x", padx=4, pady=6, anchor="n")
            for r, key in enumerate(groups[g]):
                row = self.cfg_rows[key]
                typ = row["type"]
                ttk.Label(lf, text=key, font=("Segoe UI", 9, "bold")).grid(row=r, column=0, sticky="nw", padx=6, pady=3)
                if typ == "B":
                    var = tk.IntVar(value=1 if row["value"] == "1" else 0)
                    w = ttk.Checkbutton(lf, variable=var)
                elif typ == "P":
                    var = tk.StringVar(value="")
                    w = ttk.Entry(lf, textvariable=var, width=34, show="*")
                else:
                    var = tk.StringVar(value=row["value"])
                    w = ttk.Entry(lf, textvariable=var, width=34 if typ == "S" else 14)
                w.grid(row=r, column=1, sticky="nw", padx=6, pady=3)
                rng = ""
                if typ in ("F", "I"):
                    rng = f"[{row['min']} .. {row['max']}]"
                elif typ == "P":
                    rng = "(set)" if row["value"] == "***" else "(not set)"
                ttk.Label(lf, text=rng, foreground="#777").grid(row=r, column=2, sticky="nw", padx=4, pady=3)
                ttk.Label(lf, text=self.cfg_help.get(key, ""), foreground="#555",
                          wraplength=470, justify="left").grid(row=r, column=3, sticky="nw", padx=6, pady=3)
                self.cfg_widgets[key] = (var, typ)

    def update_setting_widget(self, key):
        if key not in self.cfg_widgets:
            self.build_settings_form()
            return
        var, typ = self.cfg_widgets[key]
        row = self.cfg_rows[key]
        if typ == "B":
            var.set(1 if row["value"] == "1" else 0)
        elif typ == "P":
            var.set("")
        else:
            var.set(row["value"])

    def changed_settings(self):
        out = []
        for key, (var, typ) in self.cfg_widgets.items():
            dev = self.cfg_rows[key]["value"]
            if typ == "B":
                new = "1" if var.get() else "0"
                if new != dev:
                    out.append((key, new))
            elif typ == "P":
                new = var.get()
                if new:
                    out.append((key, new))
            elif typ in ("F", "I"):
                new = var.get().strip()
                try:
                    if float(new) != float(dev):
                        out.append((key, new))
                except ValueError:
                    messagebox.showerror("PowerWatch", f"{key}: '{new}' is not a number.")
                    return None
            else:
                new = var.get()
                if new != dev:
                    out.append((key, new))
        return out

    def apply_settings(self):
        changes = self.changed_settings()
        if changes is None:
            return
        if not changes:
            self.cfg_status.config(text="No changes.")
            return
        for key, val in changes:
            self.send(f"!SET,{key},{val}")
        self.cfg_pending = True
        net = [k for k, _ in changes if k in ("WIFISSID", "WIFIPASS", "APPASS", "TCPPORT")]
        msg = f"Applied {len(changes)} change(s) - NOT saved yet. Click 'Save to device flash'."
        if net:
            msg += " Network changes need 'Reconnect Wi-Fi'."
        self.cfg_status.config(text=msg, foreground="#b35900")

    def save_settings_dev(self):
        changes = self.changed_settings()
        if changes:
            if messagebox.askyesno("PowerWatch", "There are unapplied edits. Apply them before saving?"):
                self.apply_settings()
        self.send("!SAVE")

    def reconnect_wifi(self):
        if is_network_port(self.port_var.get()):
            if not messagebox.askyesno("PowerWatch",
                                       "You are connected over Wi-Fi. Reconnecting will drop this "
                                       "connection; reconnect to the new address afterwards. Continue?"):
                return
        self.send("!WIFI")

    def defaults(self):
        if messagebox.askyesno("PowerWatch", "Load default settings on the device? (Not saved until you Save.)"):
            self.send("!DEFAULTS")

    # ---------------- console tab ----------------
    def _build_console_tab(self):
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Console")
        self.console = tk.Text(tab, height=20, font=("Consolas", 9), wrap="none")
        sb = ttk.Scrollbar(tab, orient="vertical", command=self.console.yview)
        self.console.configure(yscrollcommand=sb.set)
        bottom = ttk.Frame(tab)
        bottom.pack(side="bottom", fill="x", padx=6, pady=6)
        self.cmd_var = tk.StringVar()
        entry = ttk.Entry(bottom, textvariable=self.cmd_var)
        entry.pack(side="left", fill="x", expand=True)
        entry.bind("<Return>", lambda e: self.send_console())
        ttk.Button(bottom, text="Send", command=self.send_console).pack(side="left", padx=4)
        self.show_stat = tk.BooleanVar(value=False)
        ttk.Checkbutton(bottom, text="Show $STAT lines", variable=self.show_stat).pack(side="left")
        self.console.pack(side="left", fill="both", expand=True, padx=(6, 0), pady=6)
        sb.pack(side="right", fill="y", pady=6)

    def send_console(self):
        cmd = self.cmd_var.get().strip()
        if cmd:
            self.send(cmd)
            self.cmd_var.set("")

    def console_add(self, text):
        self.console.insert("end", text + "\n")
        if int(self.console.index("end-1c").split(".")[0]) > 3000:
            self.console.delete("1.0", "500.0")
        self.console.see("end")

    # ---------------- line handling ----------------
    def handle_line(self, line):
        if line.startswith("$STAT,"):
            if self.show_stat.get():
                self.console_add(line)
            kv = {}
            for part in line[6:].split(","):
                k, _, v = part.partition("=")
                kv[k] = v
            self.update_status(kv)
            return
        self.console_add(line)
        if line.startswith("$EV,"):
            parts = line[4:].split(",", 7)
            if len(parts) == 8:
                self.add_event(parts)
        elif line.startswith("$CFG,"):
            parts = line[5:].split(",", 5)
            if len(parts) == 6:
                group, key, typ, vmin, vmax, value = parts
                known = key in self.cfg_rows
                self.cfg_rows[key] = dict(group=group, type=typ, min=vmin, max=vmax, value=value)
                if known and self.cfg_widgets:
                    self.update_setting_widget(key)
        elif line.startswith("$CFGHELP,"):
            parts = line[9:].split(",", 1)
            if len(parts) == 2:
                self.cfg_help[parts[0]] = parts[1]
        elif line.startswith("$CFGEND"):
            self.build_settings_form()
        elif line.startswith("$OK,SAVE"):
            self.cfg_pending = False
            self.cfg_status.config(text="Saved to device flash.", foreground="#070")
        elif line.startswith("$ERR"):
            self.cfg_status.config(text=line, foreground="#b00")
        elif line.startswith("$BRIDGE,"):
            parts = line.split(",")
            if len(parts) >= 3:
                messagebox.showinfo("Bridge test", f"Bridge reading {parts[1]} V  ({parts[2]})")

    def poll_queue(self):
        try:
            for _ in range(400):
                kind, payload = self.rxq.get_nowait()
                if kind == "line":
                    self.handle_line(payload)
                elif kind == "__ERR__" and self.connected:
                    self.disconnect(payload)
        except queue.Empty:
            pass
        self.root.after(50, self.poll_queue)

    def on_close(self):
        self.link.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    try:
        ttk.Style().theme_use("vista")
    except tk.TclError:
        pass
    PowerWatchGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
