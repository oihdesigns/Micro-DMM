#!/usr/bin/env python3
"""
aw9523_gui.py - experiment panel for the Adafruit AW9523 breakout running
AW9523_Test.ino.

    py -3 aw9523_gui.py            (needs: pip install pyserial)

Features
  * per-pin mode (IN / OUT / LED), output toggle, live input LED, interrupt enable
  * per-pin LED-current slider (0-255), with mA computed from the ISEL range
  * Port 0 push-pull / open-drain, ISEL full-scale current, I2C clock, poll rate
  * bulk controls, effects (breathe / chase / blink / binary count), I2C benchmark
  * raw register read / write / dump, plus a free-form command line and log
"""

import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, scrolledtext

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    raise SystemExit("pyserial is required:  py -3 -m pip install pyserial")

BAUD = 115200
ISEL_LABELS = ["0: 37 mA (Imax)", "1: 27.75 mA (3/4)", "2: 18.5 mA (1/2)", "3: 9.25 mA (1/4)"]
ISEL_MA = [37.0, 27.75, 18.5, 9.25]
MODES = ["IN", "OUT", "LED"]
FX_NAMES = ["OFF", "BREATHE", "CHASE", "BLINK", "COUNT"]

C_ON, C_OFF, C_HIZ = "#2ecc40", "#333333", "#d4a017"
C_INPUT_HI, C_INPUT_LO = "#00e060", "#203020"


def pin_name(p):
    return f"P{p // 8}_{p % 8}"


def dim_reg(p):
    if p < 8:
        return 0x24 + p
    if p < 12:
        return 0x20 + p - 8
    return 0x2C + p - 12


REG_NAMES = {
    0x00: "INPUT P0", 0x01: "INPUT P1", 0x02: "OUTPUT P0", 0x03: "OUTPUT P1",
    0x04: "CONFIG P0 (1=in)", 0x05: "CONFIG P1 (1=in)",
    0x06: "INT P0 (0=en)", 0x07: "INT P1 (0=en)",
    0x10: "ID (0x23)", 0x11: "GCR (b4 PP, b1:0 ISEL)",
    0x12: "LEDMODE P0 (0=LED)", 0x13: "LEDMODE P1 (0=LED)",
}
for _p in range(16):
    REG_NAMES[dim_reg(_p)] = f"DIM {pin_name(_p)} (pin {_p})"


def parse_int(s):
    return int(s.strip(), 0)


class PinRow:
    """Widgets for one AW9523 pin."""

    def __init__(self, app, parent, pin, row):
        self.app, self.pin = app, pin
        self.mode = "IN"
        self.out = False
        self.dim_known = 0
        self.dim_pending = None

        ttk.Label(parent, text=f"{pin:2d}  {pin_name(pin)}", width=9,
                  font=("Consolas", 10)).grid(row=row, column=0, sticky="w")

        self.mode_var = tk.StringVar(value="IN")
        cb = ttk.Combobox(parent, textvariable=self.mode_var, values=MODES,
                          width=5, state="readonly")
        cb.grid(row=row, column=1, padx=2)
        cb.bind("<<ComboboxSelected>>", self._on_mode)

        self.out_btn = tk.Button(parent, text="LOW", width=5, relief="raised",
                                 bg=C_OFF, fg="white", activebackground="#555",
                                 command=self._on_out)
        self.out_btn.grid(row=row, column=2, padx=2, pady=1)

        self.in_canvas = tk.Canvas(parent, width=18, height=18, highlightthickness=0)
        self.in_dot = self.in_canvas.create_oval(3, 3, 16, 16, fill=C_INPUT_LO, outline="#555")
        self.in_canvas.grid(row=row, column=3, padx=4)

        self.int_var = tk.BooleanVar(value=False)
        self.int_chk = ttk.Checkbutton(parent, variable=self.int_var, command=self._on_int)
        self.int_chk.grid(row=row, column=4)

        self.dim_var = tk.DoubleVar(value=0)
        self.dim_scale = ttk.Scale(parent, from_=0, to=255, orient="horizontal",
                                   length=150, variable=self.dim_var, command=self._on_dim)
        self.dim_scale.grid(row=row, column=5, padx=2)
        self.dim_lbl = ttk.Label(parent, text="0", width=13, font=("Consolas", 9))
        self.dim_lbl.grid(row=row, column=6, sticky="w")
        self.dim_var.trace_add("write", lambda *_: self.update_dim_label())

    # ---- user actions
    def _on_mode(self, _evt=None):
        self.app.send(f"!MODE,{self.pin},{self.mode_var.get()}")
        self.app.request_state()

    def _on_out(self):
        self.set_out(not self.out)
        self.app.send(f"!OUT,{self.pin},{1 if self.out else 0}")

    def _on_int(self):
        self.app.send(f"!INTEN,{self.pin},{1 if self.int_var.get() else 0}")

    def _on_dim(self, _val):
        v = int(round(self.dim_var.get()))
        if v == self.dim_known:
            return
        self.dim_known = v
        # coalesce slider motion into at most one command every 40 ms
        if self.dim_pending is None:
            self.dim_pending = self.app.after(40, self._flush_dim)

    def _flush_dim(self):
        self.dim_pending = None
        self.app.send(f"!DIM,{self.pin},{self.dim_known}", quiet=True)

    # ---- display updates
    def set_mode(self, mode):
        self.mode = mode
        self.mode_var.set(mode)
        self.out_btn.config(state="normal" if mode == "OUT" else "disabled")
        self.dim_scale.state(["!disabled"] if mode == "LED" else ["disabled"])
        self.int_chk.state(["!disabled"] if mode == "IN" else ["disabled"])
        self.refresh_out_btn()

    def set_out(self, high):
        self.out = high
        self.refresh_out_btn()

    def refresh_out_btn(self):
        if self.mode != "OUT":
            self.out_btn.config(text="-", bg="#444", disabledforeground="#888")
            return
        hiz = self.out and self.pin < 8 and not self.app.p0_pushpull
        if hiz:
            self.out_btn.config(text="HI-Z", bg=C_HIZ, fg="black")
        elif self.out:
            self.out_btn.config(text="HIGH", bg=C_ON, fg="black")
        else:
            self.out_btn.config(text="LOW", bg=C_OFF, fg="white")

    def set_input(self, level):
        self.in_canvas.itemconfig(self.in_dot, fill=C_INPUT_HI if level else C_INPUT_LO)

    def set_dim(self, v):
        if self.dim_pending is not None:      # user is mid-drag; keep their value
            return
        self.dim_known = v
        self.dim_var.set(v)

    def update_dim_label(self):
        v = int(round(self.dim_var.get()))
        ma = ISEL_MA[self.app.isel] * v / 256.0
        self.dim_lbl.config(text=f"{v:3d} ~{ma:5.2f} mA")


class AW9523Gui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("AW9523 Test Bench")
        self.ser = None
        self.rx_thread = None
        self.rx_alive = False
        self.rxq = queue.Queue()
        self.p0_pushpull = True
        self.isel = 3
        self.int_flash_job = None

        style = ttk.Style(self)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        self._build_connection_bar()
        self._build_device_bar()
        self._build_pins()
        self._build_bulk_and_fx()
        self._build_bottom()

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.refresh_ports()
        self.after(30, self._poll_rx)

    # ================================================================ layout
    def _build_connection_bar(self):
        f = ttk.Frame(self, padding=(6, 6, 6, 0))
        f.grid(row=0, column=0, sticky="ew")
        ttk.Label(f, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(f, textvariable=self.port_var, width=34)
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(f, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(f, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=6)
        self.status_lbl = ttk.Label(f, text="Disconnected", foreground="#a00")
        self.status_lbl.pack(side="left", padx=6)
        self.int_lbl = tk.Label(f, text=" INT ", bg="#444", fg="#999", font=("Consolas", 10, "bold"))
        self.int_lbl.pack(side="right", padx=4)
        self.id_lbl = ttk.Label(f, text="Chip: ?", font=("Consolas", 10))
        self.id_lbl.pack(side="right", padx=10)

    def _build_device_bar(self):
        f = ttk.LabelFrame(self, text="Device", padding=6)
        f.grid(row=1, column=0, sticky="ew", padx=6, pady=4)

        r0 = ttk.Frame(f)
        r0.pack(fill="x")
        ttk.Label(r0, text="Address").pack(side="left")
        self.addr_var = tk.StringVar(value="0x58")
        ttk.Combobox(r0, textvariable=self.addr_var, width=6,
                     values=["0x58", "0x59", "0x5A", "0x5B"]).pack(side="left", padx=3)
        ttk.Button(r0, text="Use", width=5,
                   command=lambda: self._cmd_then_state(f"!ADDR,{self.addr_var.get()}")
                   ).pack(side="left")
        ttk.Button(r0, text="Scan I2C", command=lambda: self.send("!SCAN")).pack(side="left", padx=3)
        ttk.Separator(r0, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Button(r0, text="Init (safe defaults)",
                   command=lambda: self._cmd_then_state("!INIT")).pack(side="left")
        ttk.Button(r0, text="Soft reset (chip defaults)",
                   command=lambda: self._cmd_then_state("!SRST")).pack(side="left", padx=3)
        ttk.Button(r0, text="HW reset",
                   command=lambda: self._cmd_then_state("!HRST")).pack(side="left")
        ttk.Separator(r0, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Button(r0, text="Refresh state", command=self.request_state).pack(side="left")
        ttk.Button(r0, text="Print table", command=lambda: self.send("!SHOW")).pack(side="left", padx=3)

        r1 = ttk.Frame(f)
        r1.pack(fill="x", pady=(6, 0))
        ttk.Label(r1, text="Port 0 drive").pack(side="left")
        self.p0_var = tk.StringVar(value="PP")
        ttk.Radiobutton(r1, text="Push-pull", value="PP", variable=self.p0_var,
                        command=self._on_p0).pack(side="left", padx=2)
        ttk.Radiobutton(r1, text="Open-drain", value="OD", variable=self.p0_var,
                        command=self._on_p0).pack(side="left", padx=2)
        ttk.Separator(r1, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Label(r1, text="LED full scale (ISEL)").pack(side="left")
        self.isel_var = tk.StringVar(value=ISEL_LABELS[3])
        cb = ttk.Combobox(r1, textvariable=self.isel_var, values=ISEL_LABELS,
                          width=17, state="readonly")
        cb.pack(side="left", padx=3)
        cb.bind("<<ComboboxSelected>>", self._on_isel)
        ttk.Separator(r1, orient="vertical").pack(side="left", fill="y", padx=6)

        ttk.Label(r1, text="I2C Hz").pack(side="left")
        self.i2c_var = tk.StringVar(value="400000")
        cb = ttk.Combobox(r1, textvariable=self.i2c_var, width=8,
                          values=["100000", "400000", "1000000"])
        cb.pack(side="left", padx=3)
        cb.bind("<<ComboboxSelected>>", lambda e: self.send(f"!I2C,{self.i2c_var.get()}"))
        cb.bind("<Return>", lambda e: self.send(f"!I2C,{self.i2c_var.get()}"))

        ttk.Label(r1, text="Poll ms").pack(side="left", padx=(8, 0))
        self.poll_var = tk.StringVar(value="20")
        sp = ttk.Spinbox(r1, from_=0, to=5000, increment=10, width=6, textvariable=self.poll_var,
                         command=lambda: self.send(f"!POLL,{self.poll_var.get()}"))
        sp.pack(side="left", padx=3)
        sp.bind("<Return>", lambda e: self.send(f"!POLL,{self.poll_var.get()}"))

        ttk.Label(r1, text="MCU INT pin").pack(side="left", padx=(8, 0))
        self.intpin_var = tk.StringVar(value="-1")
        e = ttk.Entry(r1, textvariable=self.intpin_var, width=4)
        e.pack(side="left", padx=2)
        e.bind("<Return>", lambda ev: self.send(f"!INTPIN,{self.intpin_var.get()}"))
        ttk.Button(r1, text="Set", width=4,
                   command=lambda: self.send(f"!INTPIN,{self.intpin_var.get()}")).pack(side="left")
        ttk.Label(r1, text="RST pin").pack(side="left", padx=(8, 0))
        self.rstpin_var = tk.StringVar(value="-1")
        e = ttk.Entry(r1, textvariable=self.rstpin_var, width=4)
        e.pack(side="left", padx=2)
        e.bind("<Return>", lambda ev: self.send(f"!RSTPIN,{self.rstpin_var.get()}"))
        ttk.Button(r1, text="Set", width=4,
                   command=lambda: self.send(f"!RSTPIN,{self.rstpin_var.get()}")).pack(side="left")

    def _build_pins(self):
        outer = ttk.Frame(self, padding=(6, 0))
        outer.grid(row=2, column=0, sticky="ew")
        self.pins = []
        for port in (0, 1):
            lf = ttk.LabelFrame(outer, text=f"Port {port}  (pins {port * 8}-{port * 8 + 7})",
                                padding=4)
            lf.grid(row=0, column=port, padx=(0, 6) if port == 0 else 0, sticky="n")
            for c, h in enumerate(["Pin", "Mode", "Output", "In", "Int", "LED current (DIM 0-255)"]):
                ttk.Label(lf, text=h, font=("Segoe UI", 9, "bold")).grid(
                    row=0, column=c, columnspan=2 if c == 5 else 1, sticky="w")
            for i in range(8):
                p = port * 8 + i
                self.pins.append(PinRow(self, lf, p, i + 1))
        for row in self.pins:
            row.set_mode("IN")
        self.p0_note = ttk.Label(outer, foreground="#a06000", text="")
        self.p0_note.grid(row=1, column=0, columnspan=2, sticky="w")

    def _build_bulk_and_fx(self):
        f = ttk.LabelFrame(self, text="Bulk / Effects", padding=6)
        f.grid(row=3, column=0, sticky="ew", padx=6, pady=4)

        r0 = ttk.Frame(f)
        r0.pack(fill="x")
        ttk.Label(r0, text="All pins →").pack(side="left")
        for m in MODES:
            ttk.Button(r0, text=m, width=5,
                       command=lambda m=m: self._cmd_then_state(f"!MODEALL,{m}")).pack(side="left", padx=1)
        ttk.Separator(r0, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Label(r0, text="Output latch").pack(side="left")
        ttk.Button(r0, text="All HIGH", command=lambda: self._cmd_then_state("!OUTW,0xFFFF")).pack(side="left", padx=1)
        ttk.Button(r0, text="All LOW", command=lambda: self._cmd_then_state("!OUTW,0")).pack(side="left", padx=1)
        self.outw_var = tk.StringVar(value="0x00FF")
        e = ttk.Entry(r0, textvariable=self.outw_var, width=8)
        e.pack(side="left", padx=(6, 1))
        e.bind("<Return>", lambda ev: self._cmd_then_state(f"!OUTW,{self.outw_var.get()}"))
        ttk.Button(r0, text="Write word",
                   command=lambda: self._cmd_then_state(f"!OUTW,{self.outw_var.get()}")).pack(side="left")
        ttk.Separator(r0, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Label(r0, text="All DIM").pack(side="left")
        self.dimall_var = tk.IntVar(value=32)
        ttk.Spinbox(r0, from_=0, to=255, width=5, textvariable=self.dimall_var).pack(side="left", padx=2)
        ttk.Button(r0, text="Apply",
                   command=lambda: self._cmd_then_state(f"!DIMALL,{self.dimall_var.get()}")).pack(side="left")
        ttk.Separator(r0, orient="vertical").pack(side="left", fill="y", padx=6)
        ttk.Label(r0, text="Interrupts").pack(side="left")
        ttk.Button(r0, text="All on", command=lambda: self._cmd_then_state("!INTALL,1")).pack(side="left", padx=1)
        ttk.Button(r0, text="All off", command=lambda: self._cmd_then_state("!INTALL,0")).pack(side="left", padx=1)

        r1 = ttk.Frame(f)
        r1.pack(fill="x", pady=(6, 0))
        ttk.Label(r1, text="Effect").pack(side="left")
        for name in FX_NAMES:
            ttk.Button(r1, text=name.title(), width=8,
                       command=lambda n=name: self._on_fx(n)).pack(side="left", padx=1)
        ttk.Label(r1, text="period ms").pack(side="left", padx=(6, 0))
        self.fx_period_var = tk.StringVar(value="1000")
        ttk.Spinbox(r1, from_=1, to=60000, increment=50, width=7,
                    textvariable=self.fx_period_var).pack(side="left", padx=3)
        self.fx_lbl = ttk.Label(r1, text="(breathe/chase use LED pins; blink/count use OUT pins)",
                                foreground="#555")
        self.fx_lbl.pack(side="left", padx=6)
        ttk.Button(r1, text="I2C benchmark", command=lambda: self.send("!BENCH")).pack(side="right")
        self.bench_lbl = ttk.Label(r1, text="", font=("Consolas", 9))
        self.bench_lbl.pack(side="right", padx=6)

    def _build_bottom(self):
        f = ttk.Frame(self, padding=(6, 0, 6, 6))
        f.grid(row=4, column=0, sticky="nsew")
        self.rowconfigure(4, weight=1)
        self.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        f.rowconfigure(0, weight=1)

        # ---- registers
        rf = ttk.LabelFrame(f, text="Registers", padding=4)
        rf.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        cols = ("reg", "name", "hex", "bin")
        self.reg_tree = ttk.Treeview(rf, columns=cols, show="headings", height=12)
        for c, w in zip(cols, (48, 205, 40, 95)):
            self.reg_tree.heading(c, text=c.upper())
            self.reg_tree.column(c, width=w, anchor="w")
        for r in sorted(REG_NAMES):
            self.reg_tree.insert("", "end", iid=f"{r:02X}", values=(f"0x{r:02X}", REG_NAMES[r], "", ""))
        sb = ttk.Scrollbar(rf, orient="vertical", command=self.reg_tree.yview)
        self.reg_tree.configure(yscrollcommand=sb.set)
        self.reg_tree.grid(row=0, column=0, columnspan=6, sticky="nsew")
        sb.grid(row=0, column=6, sticky="ns")
        self.reg_tree.bind("<<TreeviewSelect>>", self._on_reg_select)
        rf.rowconfigure(0, weight=1)

        ttk.Label(rf, text="Reg").grid(row=1, column=0, sticky="e", pady=(4, 0))
        self.reg_var = tk.StringVar(value="0x11")
        ttk.Entry(rf, textvariable=self.reg_var, width=6).grid(row=1, column=1, pady=(4, 0))
        ttk.Label(rf, text="Val").grid(row=1, column=2, sticky="e", pady=(4, 0))
        self.val_var = tk.StringVar(value="0x13")
        ttk.Entry(rf, textvariable=self.val_var, width=6).grid(row=1, column=3, pady=(4, 0))
        ttk.Button(rf, text="Read", width=6,
                   command=lambda: self.send(f"!RREG,{self.reg_var.get()}")).grid(row=1, column=4, pady=(4, 0))
        ttk.Button(rf, text="Write", width=6, command=self._on_wreg).grid(row=1, column=5, pady=(4, 0))
        ttk.Button(rf, text="Dump all registers",
                   command=lambda: self.send("!DUMP")).grid(row=2, column=0, columnspan=6, sticky="ew", pady=(4, 0))

        # ---- log
        lf = ttk.LabelFrame(f, text="Log", padding=4)
        lf.grid(row=0, column=1, sticky="nsew")
        lf.rowconfigure(0, weight=1)
        lf.columnconfigure(0, weight=1)
        self.log = scrolledtext.ScrolledText(lf, height=14, width=70, font=("Consolas", 9),
                                             bg="#111", fg="#ccc", insertbackground="#ccc")
        self.log.grid(row=0, column=0, columnspan=4, sticky="nsew")
        self.log.tag_config("tx", foreground="#6cb6ff")
        self.log.tag_config("data", foreground="#7a7a7a")
        self.log.tag_config("err", foreground="#ff6060")
        self.log.tag_config("info", foreground="#e0c060")
        self.cmd_var = tk.StringVar()
        e = ttk.Entry(lf, textvariable=self.cmd_var)
        e.grid(row=1, column=0, sticky="ew", pady=(4, 0))
        e.bind("<Return>", self._on_cmd_entry)
        ttk.Button(lf, text="Send", command=self._on_cmd_entry).grid(row=1, column=1, padx=3, pady=(4, 0))
        ttk.Button(lf, text="Help", command=lambda: self.send("!HELP")).grid(row=1, column=2, pady=(4, 0))
        ttk.Button(lf, text="Clear", command=lambda: self.log.delete("1.0", "end")).grid(row=1, column=3, padx=3, pady=(4, 0))
        self.show_data_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(lf, text="Log $STATE / $IN / $OK lines", variable=self.show_data_var).grid(
            row=2, column=0, sticky="w")

    # ============================================================ connection
    def refresh_ports(self):
        ports = [f"{p.device} - {p.description}" for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def toggle_connect(self):
        if self.ser:
            self.disconnect()
            return
        port = self.port_var.get().split(" - ")[0].strip()
        if not port:
            return
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.05)
        except Exception as e:  # noqa: BLE001
            self.log_line(f"Open {port} failed: {e}", "err")
            self.ser = None
            return
        self.rx_alive = True
        self.rx_thread = threading.Thread(target=self._reader, daemon=True)
        self.rx_thread.start()
        self.conn_btn.config(text="Disconnect")
        self.status_lbl.config(text=f"Connected {port}", foreground="#070")
        self.log_line(f"Connected to {port}", "info")
        # Boards that reset on open print $STATE at boot; ask again anyway.
        self.after(1500, self.request_state)

    def disconnect(self):
        self.rx_alive = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001
                pass
        self.ser = None
        self.conn_btn.config(text="Connect")
        self.status_lbl.config(text="Disconnected", foreground="#a00")

    def _reader(self):
        buf = b""
        ser = self.ser
        while self.rx_alive and ser is not None:
            try:
                data = ser.read(256)
            except Exception as e:  # noqa: BLE001
                if self.rx_alive:
                    self.rxq.put(("disc", str(e)))
                return
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.rxq.put(("line", line.decode("utf-8", "replace").strip("\r")))

    def send(self, cmd, quiet=False):
        if not self.ser:
            self.log_line(f"(not connected) {cmd}", "err")
            return
        try:
            self.ser.write((cmd + "\n").encode())
        except Exception as e:  # noqa: BLE001
            self.log_line(f"Write failed: {e}", "err")
            self.disconnect()
            return
        if not quiet or self.show_data_var.get():
            self.log_line(f"> {cmd}", "tx")

    def request_state(self):
        if self.ser:
            self.send("!STATE", quiet=True)

    def _cmd_then_state(self, cmd):
        self.send(cmd)
        self.request_state()

    # ============================================================ rx handling
    def _poll_rx(self):
        try:
            for _ in range(200):
                kind, payload = self.rxq.get_nowait()
                if kind == "disc":
                    self.log_line(f"Serial error: {payload}", "err")
                    self.disconnect()
                else:
                    self.handle_line(payload)
        except queue.Empty:
            pass
        self.after(30, self._poll_rx)

    def handle_line(self, line):
        if not line:
            return
        if not line.startswith("$"):
            self.log_line(line)
            return
        f = line[1:].split(",")
        tag = f[0]
        try:
            if tag == "STATE":
                self.apply_state(f[1:])
            elif tag in ("IN", "INT"):
                self.apply_inputs(int(f[1], 16))
                if tag == "INT":
                    self.flash_int()
            elif tag == "REG":
                self.apply_reg(int(f[1], 16), f[2])
            elif tag == "SCAN":
                found = f[1:]
                self.log_line("I2C scan: " + (", ".join("0x" + a for a in found) or "nothing found"),
                              "info")
                return
            elif tag == "ADDR":
                ok = f[2] == "23"
                self.id_lbl.config(text=f"Chip: 0x{f[1]}  ID {'0x' + f[2] if f[2] != '--' else 'none'}"
                                        f"{'' if ok else '  (not AW9523!)'}")
                self.addr_var.set("0x" + f[1])
            elif tag == "BENCH":
                w, r = int(f[1]), int(f[2])
                rate = 500000 // w if w else 0
                self.bench_lbl.config(text=f"write {w} us, read {r} us → toggle ≤ {rate} Hz")
            elif tag == "FX":
                self.fx_lbl.config(text=f"running: {f[1]}, {f[2]} ms, pins mask 0x{f[3]}")
                if f[1] == "OFF":
                    self.request_state()
            elif tag == "ERR":
                self.log_line(line, "err")
                return
        except (IndexError, ValueError) as e:
            self.log_line(f"Bad line ({e}): {line}", "err")
            return
        if tag in ("STATE", "IN", "OK") and not self.show_data_var.get():
            return
        self.log_line(line, "data")

    def apply_state(self, f):
        # addr,id,gcr,cfg,led,out,in,inten,dim0..dim15
        addr, chip_id = f[0], f[1]
        gcr, cfg, led, out, inp, ien = (int(x, 16) for x in f[2:8])
        dims = [int(x, 16) for x in f[8:24]]
        ok = chip_id == "23"
        self.id_lbl.config(text=f"Chip: 0x{addr}  ID 0x{chip_id}{'' if ok else '  (not AW9523!)'}")
        self.p0_pushpull = bool(gcr & 0x10)
        self.p0_var.set("PP" if self.p0_pushpull else "OD")
        self.isel = gcr & 0x03
        self.isel_var.set(ISEL_LABELS[self.isel])
        self.p0_note.config(text="" if self.p0_pushpull else
                            "Port 0 is OPEN-DRAIN: a HIGH output on pins 0-7 floats (HI-Z) "
                            "unless something pulls it up.")
        for p, row in enumerate(self.pins):
            m = 1 << p
            mode = "LED" if not (led & m) else ("IN" if cfg & m else "OUT")
            row.set_out(bool(out & m))
            row.set_mode(mode)
            row.int_var.set(not (ien & m))
            row.set_dim(dims[p])
            row.update_dim_label()
        self.apply_inputs(inp)
        # mirror into register table
        for reg, val in ((0x10, int(chip_id, 16)), (0x11, gcr), (0x04, cfg & 0xFF), (0x05, cfg >> 8),
                         (0x12, led & 0xFF), (0x13, led >> 8), (0x02, out & 0xFF), (0x03, out >> 8),
                         (0x00, inp & 0xFF), (0x01, inp >> 8), (0x06, ien & 0xFF), (0x07, ien >> 8)):
            self.apply_reg(reg, f"{val:02X}")

    def apply_inputs(self, word):
        for p, row in enumerate(self.pins):
            row.set_input(word & (1 << p))
        self.apply_reg(0x00, f"{word & 0xFF:02X}")
        self.apply_reg(0x01, f"{word >> 8:02X}")

    def apply_reg(self, reg, hexval):
        iid = f"{reg:02X}"
        name = REG_NAMES.get(reg, "?")
        if hexval == "--":
            vals = (f"0x{reg:02X}", name, "--", "read fail")
        else:
            v = int(hexval, 16)
            vals = (f"0x{reg:02X}", name, f"{v:02X}", f"{v >> 4:04b} {v & 15:04b}")
        if self.reg_tree.exists(iid):
            self.reg_tree.item(iid, values=vals)
        else:
            self.reg_tree.insert("", "end", iid=iid, values=vals)

    def flash_int(self):
        self.int_lbl.config(bg="#e03030", fg="white")
        if self.int_flash_job:
            self.after_cancel(self.int_flash_job)
        self.int_flash_job = self.after(300, lambda: self.int_lbl.config(bg="#444", fg="#999"))

    # ============================================================ callbacks
    def _on_p0(self):
        self._cmd_then_state(f"!P0,{self.p0_var.get()}")

    def _on_isel(self, _evt=None):
        self._cmd_then_state(f"!ISEL,{self.isel_var.get()[0]}")

    def _on_fx(self, name):
        self.send(f"!FX,{name},{self.fx_period_var.get()}")

    def _on_wreg(self):
        try:
            reg, val = parse_int(self.reg_var.get()), parse_int(self.val_var.get())
        except ValueError:
            self.log_line("Reg/Val must be numbers (0x.. hex ok)", "err")
            return
        self._cmd_then_state(f"!WREG,0x{reg:02X},0x{val:02X}")
        self.send(f"!RREG,0x{reg:02X}", quiet=True)

    def _on_reg_select(self, _evt=None):
        sel = self.reg_tree.selection()
        if not sel:
            return
        vals = self.reg_tree.item(sel[0], "values")
        self.reg_var.set(vals[0])
        if vals[2] and vals[2] != "--":
            self.val_var.set("0x" + vals[2])

    def _on_cmd_entry(self, _evt=None):
        cmd = self.cmd_var.get().strip()
        if not cmd:
            return
        if not cmd.startswith("!"):
            cmd = "!" + cmd
        self.send(cmd)
        self.cmd_var.set("")

    def log_line(self, text, tag=None):
        self.log.insert("end", text + "\n", tag)
        if int(self.log.index("end-1c").split(".")[0]) > 3000:
            self.log.delete("1.0", "500.0")
        self.log.see("end")

    def _on_close(self):
        self.disconnect()
        self.destroy()


if __name__ == "__main__":
    AW9523Gui().mainloop()
