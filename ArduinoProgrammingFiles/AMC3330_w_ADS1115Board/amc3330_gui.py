"""AMC3330 + ADS1115 board viewer, for a XIAO RP2040 running AMC3330_w_ADS1115Board.

    py -3 amc3330_gui.py              (needs pyserial, numpy, matplotlib)

The big readout is the board's own $M statistics (mean over the report window,
computed on the XIAO from every sample).  The default 250 ms window is exactly
15 cycles of 60 Hz, so mains hum averages out of the displayed mean; use 100 ms
(6 cycles at 60 Hz, 5 at 50 Hz) or 200 ms (10 at 50 Hz) for a 50 Hz country.

The Waveform / Spectrum tabs need per-sample streaming (Stream box, on by
default); the Trend tab plots the $M means and works without it.

Volts are "at J6" (the isolated input) for MUX A0-A1.  On any other MUX setting
the board reports the ADC pin voltage instead, and the labels say so.
"""

import csv
import datetime
import math
import queue
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, scrolledtext, ttk

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

import serial
import serial.tools.list_ports

PGA_CHOICES = ["6.144", "4.096", "2.048", "1.024", "0.512", "0.256"]
SPS_CHOICES = ["8", "16", "32", "64", "128", "250", "475", "860"]
MUX_CHOICES = ["A0-A1", "A0-A3", "A1-A3", "A2-A3", "A0", "A1", "A2", "A3"]
MODE_CHOICES = ["SINGLE", "CONT"]
I2C_CHOICES = ["400000", "1000000"]
REPORT_CHOICES = ["100", "200", "250", "500", "1000", "2000"]
WINDOW_CHOICES = ["0.25", "1", "2", "5", "10", "30"]
TREND_CHOICES = ["1", "5", "15", "60"]          # minutes
AMC_LINEAR_IN = 1.0                             # AMC3330 +-1 V linear input

BG = "#f4f4f4"


def fmt_v(v, digits=5):
    """Engineering-ish display for volts."""
    if v is None or not math.isfinite(v):
        return "---"
    a = abs(v)
    if a >= 1:
        return f"{v:+.{max(digits - 1 - int(math.log10(a)), 0)}f} V"
    if a >= 1e-3:
        return f"{v * 1e3:+.{max(digits - 1 - int(math.log10(a * 1e3)), 0)}f} mV"
    return f"{v * 1e6:+.1f} uV"


# ---------------------------------------------------------------------------
class Link:
    """Serial reader thread -> queue of parsed lines."""

    def __init__(self, port, q):
        self.s = serial.Serial(port, 115200, timeout=0.2)
        self.q = q
        self.alive = True
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        buf = b""
        while self.alive:
            try:
                chunk = self.s.read(self.s.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                self.q.put(("#ERR", f"serial error: {e}"))
                break
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            samples = []
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                if line.startswith("$S,"):
                    f = line.split(",")
                    try:
                        samples.append((int(f[1]), int(f[2]), float(f[4])))
                    except (ValueError, IndexError):
                        pass
                else:
                    if samples:
                        self.q.put(("S", samples))
                        samples = []
                    self.q.put(("L", line))
            if samples:
                self.q.put(("S", samples))
        self.alive = False

    def send(self, cmd):
        self.s.write((cmd.strip() + "\n").encode())

    def close(self):
        self.alive = False
        try:
            self.s.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
class App:
    def __init__(self, root):
        self.root = root
        root.title("AMC3330 + ADS1115 isolated input")
        root.minsize(1000, 640)
        root.configure(bg=BG)
        self.q = queue.Queue()
        self.link = None
        self.info = {}
        self.cfg = {}
        # sample ring: t_us (unwrapped), raw, volts
        self.N = 30 * 900
        self.t = np.zeros(self.N)
        self.v = np.zeros(self.N)
        self.n = 0
        self.head = 0
        self.t_wrap = 0
        self.t_last = None
        self.trend = deque(maxlen=60 * 60 * 10)        # (epoch, mean, std, min, max)
        self.last_m = None
        self.log_file = None
        self.log_writer = None
        self.log_kind = None
        self._build()
        # pin the size once laid out, so changing label text never resizes the window
        root.update_idletasks()
        root.geometry(f"{max(root.winfo_reqwidth(), 1280)}x{max(root.winfo_reqheight(), 680)}")
        self.refresh_ports()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(50, self.poll)
        root.after(100, self.redraw)

    # ------------------------------------------------------------------ UI
    def _build(self):
        top = ttk.Frame(self.root, padding=4)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=28)
        self.port_cb.pack(side="left", padx=2)
        ttk.Button(top, text="Rescan", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=6)
        self.status = ttk.Label(top, text="not connected", foreground="#888")
        self.status.pack(side="left", padx=10)

        body = ttk.Frame(self.root)
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body, padding=4)
        left.pack(side="left", fill="y")
        right = ttk.Frame(body, padding=4)
        right.pack(side="left", fill="both", expand=True)

        # --- readout
        ro = ttk.LabelFrame(left, text="Reading", padding=6)
        ro.pack(fill="x")
        self.unit_lbl = ttk.Label(ro, text="mean, volts at J6", foreground="#555")
        self.unit_lbl.pack(anchor="w")
        self.big = tk.Label(ro, text="---", font=("Consolas", 30, "bold"), width=13, anchor="e",
                            bg="#111", fg="#7CFC00")
        self.big.pack(fill="x", pady=2)
        g = ttk.Frame(ro)
        g.pack(fill="x")
        self.ro = {}
        for i, (k, lab) in enumerate([("std", "AC rms (std)"), ("pp", "min / max"), ("sps", "sample rate"),
                                      ("range", "range"), ("flags", "status")]):
            ttk.Label(g, text=lab + ":").grid(row=i, column=0, sticky="w")
            self.ro[k] = ttk.Label(g, text="---", font=("Consolas", 10))
            self.ro[k].grid(row=i, column=1, sticky="w", padx=4)

        # --- settings
        lnb = ttk.Notebook(left)
        lnb.pack(fill="both", expand=True, pady=4)
        st = ttk.Frame(lnb, padding=6)
        lnb.add(st, text="ADC settings")
        self.vars = {}
        rows = [("PGA (+-V at ADC)", "PGA", PGA_CHOICES, "2.048"), ("Data rate (SPS)", "SPS", SPS_CHOICES, "860"),
                ("Input (MUX)", "MUX", MUX_CHOICES, "A0-A1"), ("Mode", "MODE", MODE_CHOICES, "SINGLE"),
                ("I2C clock (Hz)", "I2C", I2C_CHOICES, "400000"), ("Stats window (ms)", "REPORT", REPORT_CHOICES, "250")]
        for i, (lab, key, choices, dflt) in enumerate(rows):
            ttk.Label(st, text=lab).grid(row=i, column=0, sticky="w")
            v = tk.StringVar(value=dflt)
            cb = ttk.Combobox(st, textvariable=v, values=choices, width=10, state="readonly")
            cb.grid(row=i, column=1, sticky="w", pady=1)
            cb.bind("<<ComboboxSelected>>", lambda e, k=key: self.apply(k))
            self.vars[key] = v
        self.range_hint = ttk.Label(st, text="", foreground="#555", wraplength=230, justify="left")
        self.range_hint.grid(row=len(rows), column=0, columnspan=2, sticky="w", pady=(4, 0))
        self.stream_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(st, text="Stream samples (waveform/spectrum)", variable=self.stream_var,
                        command=self.set_stream).grid(row=len(rows) + 1, column=0, columnspan=2, sticky="w")
        self.run_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(st, text="Sampling running", variable=self.run_var,
                        command=lambda: self.send(f"!RUN {int(self.run_var.get())}")).grid(
            row=len(rows) + 2, column=0, columnspan=2, sticky="w")

        # --- calibration
        cal = ttk.Frame(lnb, padding=6)
        lnb.add(cal, text="Calibration")
        ttk.Label(cal, text="v = GAINCAL x nominal + OFFSET", foreground="#555").grid(
            row=10, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.cal_vars = {}
        for i, key in enumerate(["GAINCAL", "OFFSET", "DIVTOP", "DIVBOT", "AMCGAIN"]):
            ttk.Label(cal, text=key).grid(row=i, column=0, sticky="w")
            v = tk.StringVar()
            e = ttk.Entry(cal, textvariable=v, width=12)
            e.grid(row=i, column=1, sticky="w")
            e.bind("<Return>", lambda ev, k=key: self.set_cal(k))
            ttk.Button(cal, text="Set", width=4, command=lambda k=key: self.set_cal(k)).grid(row=i, column=2)
            self.cal_vars[key] = v
        bf = ttk.Frame(cal)
        bf.grid(row=6, column=0, columnspan=3, sticky="w", pady=(4, 0))
        ttk.Button(bf, text="Zero now", command=self.zero).pack(side="left")
        ttk.Button(bf, text="Gain from known V...", command=self.gain_from_known).pack(side="left", padx=2)
        bf2 = ttk.Frame(cal)
        bf2.grid(row=7, column=0, columnspan=3, sticky="w", pady=(2, 0))
        ttk.Button(bf2, text="Save to board", command=lambda: self.send("!SAVE")).pack(side="left")
        ttk.Button(bf2, text="Defaults", command=self.defaults).pack(side="left", padx=2)

        # --- logging
        lg = ttk.Frame(lnb, padding=6)
        lnb.add(lg, text="Log to CSV")
        self.log_what = tk.StringVar(value="stats")
        ttk.Radiobutton(lg, text="stats ($M)", variable=self.log_what, value="stats").grid(row=0, column=0)
        ttk.Radiobutton(lg, text="every sample", variable=self.log_what, value="samples").grid(row=0, column=1)
        self.log_btn = ttk.Button(lg, text="Start log...", command=self.toggle_log)
        self.log_btn.grid(row=1, column=0, columnspan=2, sticky="w", pady=2)
        self.log_lbl = ttk.Label(lg, text="", foreground="#555")
        self.log_lbl.grid(row=2, column=0, columnspan=2, sticky="w")

        # --- plots
        nb = ttk.Notebook(right)
        nb.pack(fill="both", expand=True)
        self.nb = nb
        self.fig_w, self.ax_w, self.cv_w = self._fig(nb, "Waveform")
        self.fig_s, self.ax_s, self.cv_s = self._fig(nb, "Spectrum")
        self.fig_t, self.ax_t, self.cv_t = self._fig(nb, "Trend")
        pc = ttk.Frame(right)
        pc.pack(fill="x")
        ttk.Label(pc, text="Window (s)").pack(side="left")
        self.win_var = tk.StringVar(value="2")
        ttk.Combobox(pc, textvariable=self.win_var, values=WINDOW_CHOICES, width=5, state="readonly").pack(side="left")
        ttk.Label(pc, text="   Trend (min)").pack(side="left")
        self.trend_var = tk.StringVar(value="5")
        ttk.Combobox(pc, textvariable=self.trend_var, values=TREND_CHOICES, width=5, state="readonly").pack(side="left")
        self.autoy = tk.BooleanVar(value=True)
        ttk.Checkbutton(pc, text="Auto Y", variable=self.autoy).pack(side="left", padx=8)
        self.pause = tk.BooleanVar(value=False)
        ttk.Checkbutton(pc, text="Pause plots", variable=self.pause).pack(side="left")
        ttk.Button(pc, text="Clear", command=self.clear).pack(side="left", padx=8)
        self.plot_stats = ttk.Label(pc, text="", font=("Consolas", 9))
        self.plot_stats.pack(side="left", padx=8)

        # --- console
        con = ttk.Frame(right)
        con.pack(fill="x")
        self.console = scrolledtext.ScrolledText(con, height=6, font=("Consolas", 9), state="disabled")
        self.console.pack(fill="x")
        cf = ttk.Frame(con)
        cf.pack(fill="x")
        self.cmd_var = tk.StringVar()
        e = ttk.Entry(cf, textvariable=self.cmd_var)
        e.pack(side="left", fill="x", expand=True)
        e.bind("<Return>", lambda ev: self.send_cmdline())
        ttk.Button(cf, text="Send", command=self.send_cmdline).pack(side="left")
        self.show_m = tk.BooleanVar(value=False)
        ttk.Checkbutton(cf, text="show $M lines", variable=self.show_m).pack(side="left", padx=4)

    def _fig(self, nb, name):
        f = ttk.Frame(nb)
        nb.add(f, text=name)
        fig = Figure(figsize=(7.6, 3.9), dpi=96)
        ax = fig.add_subplot(111)
        fig.subplots_adjust(left=0.09, right=0.98, top=0.95, bottom=0.11)
        cv = FigureCanvasTkAgg(fig, master=f)
        cv.get_tk_widget().pack(fill="both", expand=True)
        return fig, ax, cv

    # ------------------------------------------------------------------ link
    def refresh_ports(self):
        ports = [f"{p.device} - {p.description}" for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if not self.port_var.get() and ports:
            pick = next((p for p in ports if "COM5 " in p + " "), None) or ports[0]
            self.port_var.set(pick)

    def toggle_connect(self):
        if self.link:
            self.link.close()
            self.link = None
            self.conn_btn.config(text="Connect")
            self.status.config(text="not connected", foreground="#888")
            return
        port = self.port_var.get().split(" ")[0]
        try:
            self.link = Link(port, self.q)
        except serial.SerialException as e:
            messagebox.showerror("Connect", str(e))
            return
        self.conn_btn.config(text="Disconnect")
        self.status.config(text=f"connected {port}", foreground="#060")
        self.clear()
        self.root.after(300, self._after_connect)

    def _after_connect(self):
        self.send(f"!STREAM {int(self.stream_var.get())}")
        self.send("!RUN 1")
        self.send("!CFG")
        self.send("!INFO")

    def send(self, cmd):
        if not self.link:
            return
        self.link.send(cmd)
        self.log_console("> " + cmd)

    def send_cmdline(self):
        c = self.cmd_var.get().strip()
        if c:
            if not c.startswith("!"):
                c = "!" + c
            self.send(c)
            self.cmd_var.set("")

    def apply(self, key):
        self.send(f"!SET {key} {self.vars[key].get()}")
        self.clear_samples()

    def set_stream(self):
        self.send(f"!STREAM {int(self.stream_var.get())}")

    def set_cal(self, key):
        val = self.cal_vars[key].get().strip()
        try:
            float(val)
        except ValueError:
            messagebox.showerror("Calibration", f"{key}: '{val}' is not a number")
            return
        self.send(f"!SET {key} {val}")
        self.send("!CFG")

    def zero(self):
        if messagebox.askokcancel("Zero", "Short / drive J6 at 0 V, then OK.\nSets OFFSET so the present input "
                                           "reads 0 V (Save to board to keep it)."):
            self.send("!ZERO")
            self.root.after(1200, lambda: self.send("!CFG"))

    def gain_from_known(self):
        if not self.last_m:
            messagebox.showinfo("Gain", "No reading yet.")
            return
        w = tk.Toplevel(self.root)
        w.title("Gain from a known voltage")
        ttk.Label(w, text="Apply a known DC voltage to J6 (ideally near the top of the range)\n"
                          "and type what a reference meter says it is:", padding=8).pack()
        v = tk.StringVar()
        ttk.Entry(w, textvariable=v, width=14).pack()

        def ok():
            try:
                true_v = float(v.get())
                meas = self.last_m["mean"]
                off = float(self.cfg.get("OFFSET", 0))
                g = float(self.cfg.get("GAINCAL", 1))
                nominal = (meas - off) / g           # reading before calibration
                if abs(nominal) < 1e-3:
                    raise ValueError("reading too close to 0 V")
                newg = (true_v - off) / nominal
                if not 0.5 < newg < 2:
                    raise ValueError(f"gain {newg:.4f} is implausible")
            except ValueError as e:
                messagebox.showerror("Gain", str(e), parent=w)
                return
            self.send(f"!SET GAINCAL {newg:.6f}")
            self.send("!CFG")
            w.destroy()
        ttk.Button(w, text="Set GAINCAL", command=ok).pack(pady=6)

    def defaults(self):
        if messagebox.askokcancel("Defaults", "Restore compiled defaults (calibration too)?\n"
                                              "Not stored until you Save to board."):
            self.send("!DEFAULTS")
            self.send("!CFG")

    # ------------------------------------------------------------------ logging
    def toggle_log(self):
        if self.log_file:
            self.log_file.close()
            self.log_file = None
            self.log_btn.config(text="Start log...")
            self.log_lbl.config(text="stopped")
            return
        name = f"amc3330_{self.log_what.get()}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
        path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile=name,
                                            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        self.log_file = open(path, "w", newline="")
        self.log_writer = csv.writer(self.log_file)
        self.log_kind = self.log_what.get()
        self.log_writer.writerow([f"# {self.info.get('_line', '')}"])
        if self.log_kind == "stats":
            self.log_writer.writerow(["time", "n", "mean_V", "std_V", "min_V", "max_V", "sps", "clip"])
        else:
            self.log_writer.writerow(["t_board_s", "raw", "V"])
        self.log_btn.config(text="Stop log")
        self.log_lbl.config(text=path.split("/")[-1])

    # ------------------------------------------------------------------ incoming
    def log_console(self, s):
        self.console.config(state="normal")
        self.console.insert("end", s + "\n")
        if int(self.console.index("end").split(".")[0]) > 600:
            self.console.delete("1.0", "200.0")
        self.console.see("end")
        self.console.config(state="disabled")

    def poll(self):
        try:
            for _ in range(400):
                kind, data = self.q.get_nowait()
                if kind == "S":
                    self.on_samples(data)
                elif kind == "L":
                    self.on_line(data)
                else:
                    self.log_console(data)
                    self.status.config(text=data, foreground="#a00")
        except queue.Empty:
            pass
        self.root.after(30, self.poll)

    def on_samples(self, samples):
        for t_us, raw, v in samples:
            if self.t_last is not None and t_us < self.t_last - 2**31:
                self.t_wrap += 2**32
            self.t_last = t_us
            self.t[self.head] = (t_us + self.t_wrap) * 1e-6
            self.v[self.head] = v
            self.head = (self.head + 1) % self.N
            self.n = min(self.n + 1, self.N)
            if self.log_file and self.log_kind == "samples":
                self.log_writer.writerow([f"{(t_us + self.t_wrap) * 1e-6:.6f}", raw, f"{v:.7g}"])

    def on_line(self, line):
        if line.startswith("$M,"):
            self.on_m(line)
            if self.show_m.get():
                self.log_console(line)
            return
        self.log_console(line)
        if line.startswith("$INFO,"):
            self.info = {"_line": line}
            for f in line.split(",")[3:]:
                if "=" in f:
                    k, v = f.split("=", 1)
                    self.info[k] = v
            for key, ik in (("PGA", "pga"), ("SPS", "sps"), ("MUX", "mux"), ("MODE", "mode"), ("I2C", "i2c")):
                if ik in self.info:
                    val = self.info[ik]
                    if key == "PGA":
                        val = f"{float(val):.3f}"
                    self.vars[key].set(val)
            self.update_range_hint()
        elif line.startswith("$CFG,"):
            f = line.split(",")
            if len(f) >= 3:
                self.cfg[f[1]] = f[2]
                if f[1] in self.cal_vars:
                    self.cal_vars[f[1]].set(f[2])
                if f[1] == "REPORT":
                    self.vars["REPORT"].set(f[2])
        elif line.startswith("$ERR"):
            self.status.config(text=line, foreground="#a00")

    def is_j6(self):
        return self.info.get("mux", "A0-A1") == "A0-A1"

    def range_v(self):
        """+- usable volts for the present PGA (ADC full scale vs AMC linear limit)."""
        try:
            lsb_in = float(self.info["lsb_in"])
            ratio = float(self.info["ratio"])
            g = float(self.info.get("gaincal", 1))
        except (KeyError, ValueError):
            return None, None
        fs = abs(lsb_in) * 32768
        if not self.is_j6():
            return fs, "ADC full scale"
        amc = AMC_LINEAR_IN / ratio * g
        return (fs, "ADC full scale") if fs < amc else (amc, "AMC3330 linear limit")

    def update_range_hint(self):
        r, why = self.range_v()
        if r is None:
            return
        where = "J6" if self.is_j6() else "the ADC pin"
        self.ro["range"].config(text=f"+-{r:.3g} V ({why})")
        self.unit_lbl.config(text=f"mean, volts at {where}")
        tip = ""
        if self.is_j6() and why.startswith("AMC"):
            tip = "PGA 2.048 covers the whole AMC range with 2-3x finer codes than this setting."
        self.range_hint.config(text=f"Usable: +-{r:.3g} V at {where}. {tip}")

    def on_m(self, line):
        f = line.split(",")
        try:
            n = int(f[1])
            if n == 0:
                return
            mean_raw, std_raw, mn, mx = float(f[2]), float(f[3]), int(f[4]), int(f[5])
            vmean, vstd, sps = float(f[6]), float(f[7]), float(f[8])
            clip, i2cerr, drop = int(f[9]), int(f[10]), int(f[11])
        except (ValueError, IndexError):
            return
        try:
            lsb_in = float(self.info["lsb_in"])
            off = float(self.info.get("offset", 0)) if self.is_j6() else 0.0
            vmin, vmax = mn * lsb_in + off, mx * lsb_in + off
            if lsb_in < 0:
                vmin, vmax = vmax, vmin
        except (KeyError, ValueError):
            vmin = vmax = float("nan")
        self.last_m = dict(mean=vmean, std=vstd, min=vmin, max=vmax, sps=sps)
        self.trend.append((time.time(), vmean, vstd, vmin, vmax))
        self.big.config(text=fmt_v(vmean, 6))
        self.ro["std"].config(text=f"{fmt_v(vstd, 3).lstrip('+')}   ({std_raw:.2f} codes)")
        self.ro["pp"].config(text=f"{fmt_v(vmin, 4)} / {fmt_v(vmax, 4)}")
        self.ro["sps"].config(text=f"{sps:.1f} /s  ({n} per window)")
        flags = []
        r, _ = self.range_v()
        if clip:
            flags.append(f"ADC CLIPPED x{clip}")
        elif r and max(abs(vmin), abs(vmax)) > 0.97 * r:
            flags.append("NEAR LIMIT")
        if i2cerr:
            flags.append(f"I2C errors {i2cerr}")
        if drop:
            flags.append(f"stream drops {drop}")
        self.ro["flags"].config(text=", ".join(flags) or "ok",
                                foreground="#c00" if flags else "#060")
        self.big.config(fg="#ff5050" if clip else "#7CFC00")
        if self.log_file and self.log_kind == "stats":
            self.log_writer.writerow([datetime.datetime.now().isoformat(timespec="milliseconds"), n,
                                      f"{vmean:.7g}", f"{vstd:.4g}", f"{vmin:.6g}", f"{vmax:.6g}",
                                      f"{sps:.2f}", clip])

    # ------------------------------------------------------------------ plots
    def ordered(self):
        if self.n < self.N:
            return self.t[:self.n], self.v[:self.n]
        idx = np.r_[self.head:self.N, 0:self.head]
        return self.t[idx], self.v[idx]

    def clear_samples(self):
        self.n = 0
        self.head = 0

    def clear(self):
        self.clear_samples()
        self.trend.clear()

    def redraw(self):
        try:
            if not self.pause.get():
                tab = self.nb.index(self.nb.select())
                if tab == 0:
                    self.draw_wave()
                elif tab == 1:
                    self.draw_spec()
                else:
                    self.draw_trend()
        except Exception as e:      # keep the GUI alive whatever the data
            self.plot_stats.config(text=f"plot error: {e}")
        self.root.after(150, self.redraw)

    def window(self):
        t, v = self.ordered()
        if len(t) < 2:
            return t, v
        w = float(self.win_var.get())
        m = t >= t[-1] - w
        return t[m], v[m]

    def ylab(self):
        return "V at J6" if self.is_j6() else "V at ADC pin"

    def draw_wave(self):
        t, v = self.window()
        ax = self.ax_w
        ax.clear()
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("time (s)")
        ax.set_ylabel(self.ylab())
        if len(t) > 1:
            ax.plot(t - t[-1], v, lw=0.8, color="#1f77b4")
            if not self.autoy.get():
                r, _ = self.range_v()
                if r:
                    ax.set_ylim(-r, r)
            fs = (len(t) - 1) / (t[-1] - t[0]) if t[-1] > t[0] else 0
            self.plot_stats.config(text=f"window: mean {fmt_v(v.mean(), 5)}  rms noise "
                                        f"{fmt_v(v.std(), 3).lstrip('+')}  p-p {fmt_v(np.ptp(v), 3).lstrip('+')}"
                                        f"  {fs:.1f} S/s")
        elif not self.stream_var.get():
            ax.text(0.5, 0.5, "streaming is off", transform=ax.transAxes, ha="center")
        self.cv_w.draw_idle()

    def draw_spec(self):
        t, v = self.window()
        ax = self.ax_s
        ax.clear()
        ax.grid(True, alpha=0.3, which="both")
        ax.set_xlabel("frequency (Hz)")
        ax.set_ylabel(f"amplitude (V rms, {self.ylab()})")
        if len(t) >= 32 and t[-1] > t[0]:
            fs = (len(t) - 1) / (t[-1] - t[0])
            x = v - v.mean()
            w = np.hanning(len(x))
            spec = np.abs(np.fft.rfft(x * w)) / w.sum() * 2 / math.sqrt(2)
            f = np.fft.rfftfreq(len(x), 1 / fs)
            ax.semilogy(f[1:], np.maximum(spec[1:], 1e-9), lw=0.8, color="#d62728")
            i = int(np.argmax(spec[1:])) + 1
            ax.annotate(f"{f[i]:.1f} Hz: {fmt_v(spec[i], 3).lstrip('+')} rms", (f[i], spec[i]),
                        textcoords="offset points", xytext=(8, -4), fontsize=9)
            self.plot_stats.config(text=f"{len(x)} samples at {fs:.1f} S/s, bin {fs / len(x):.2f} Hz, "
                                        f"Nyquist {fs / 2:.0f} Hz (the ADS1115 does not stop aliasing)")
        else:
            ax.text(0.5, 0.5, "need streamed samples (window >= 32 samples)", transform=ax.transAxes,
                    ha="center")
        self.cv_s.draw_idle()

    def draw_trend(self):
        ax = self.ax_t
        ax.clear()
        ax.grid(True, alpha=0.3)
        ax.set_ylabel(f"mean, {self.ylab()}")
        span = float(self.trend_var.get()) * 60
        now = time.time()
        pts = [p for p in self.trend if p[0] >= now - span]
        if pts:
            a = np.array(pts)
            x = a[:, 0] - now
            ax.fill_between(x, a[:, 3], a[:, 4], color="#1f77b4", alpha=0.15, lw=0, label="min..max")
            ax.plot(x, a[:, 1], lw=1.0, color="#1f77b4", label="mean")
            ax.set_xlim(-span, 0)
            ax.legend(loc="upper left", fontsize=8)
            self.plot_stats.config(text=f"{len(pts)} windows: mean {fmt_v(a[:, 1].mean(), 6)}  "
                                        f"drift (max-min of means) {fmt_v(np.ptp(a[:, 1]), 3).lstrip('+')}")
        ax.set_xlabel("seconds ago")
        self.cv_t.draw_idle()

    # ------------------------------------------------------------------
    def on_close(self):
        if self.log_file:
            self.log_file.close()
        if self.link:
            try:
                self.link.send("!STREAM 0")
            except Exception:
                pass
            self.link.close()
        self.root.destroy()


def main():
    root = tk.Tk()
    try:
        ttk.Style().theme_use("vista")
    except tk.TclError:
        pass
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
