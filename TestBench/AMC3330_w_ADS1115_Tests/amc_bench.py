"""amc_bench.py -- shared plumbing for characterizing the AMC3330 + ADS1115 board.

Board  : PCBDesigns/AMC3330_devBoard, read by a XIAO RP2040 running
         ArduinoProgrammingFiles/AMC3330_w_ADS1115Board (fw 1.0).
Source : Rigol DG852 Pro CH1 -> J6 (HighZ load setting; the board is 1.02 Mohm).

Only CH1 of the generator is ever touched.  `Fgen` turns CH1's output off when
it is closed (use it as a context manager), whatever happened in between.
"""

import math
import socket
import time

import numpy as np
import serial

FSR = {0: 6.144, 1: 4.096, 2: 2.048, 3: 1.024, 4: 0.512, 5: 0.256}
SPS = [8, 16, 32, 64, 128, 250, 475, 860]
RATIO = 22e3 / (998e3 + 22e3)      # input divider
AMC_GAIN = 2.0
AMC_CLIP_IN = 1.25                 # AMC3330 input clipping, volts at INP-INN
FGEN_MAX_V = 10.0                  # DG852 into HighZ: +-10 V peak


def j6_fullscale(fsr):
    """Volts at J6 that hit the ADC full scale (ignoring AMC clipping)."""
    return fsr / AMC_GAIN / RATIO


def lsb_j6(fsr):
    return fsr / 32768 / AMC_GAIN / RATIO


# ---------------------------------------------------------------------------
class Board:
    def __init__(self, port="COM5"):
        self.s = serial.Serial(port, 115200, timeout=1.0)
        time.sleep(0.4)
        self.cmd("!REPORT 0")
        self.cmd("!STREAM 0")
        time.sleep(0.2)
        self.s.reset_input_buffer()

    def close(self):
        try:
            self.cmd("!REPORT 250")
        finally:
            self.s.close()

    def cmd(self, c, wait_ok=True, timeout=3.0):
        """Send a command; return the lines up to its $OK/$ERR (or timeout)."""
        self.s.reset_input_buffer()
        self.s.write((c + "\n").encode())
        out = []
        if not wait_ok:
            return out
        # setting commands answer $OK then $INFO; !INFO answers $INFO only
        verb = c.split()[0].upper()
        want = "$INFO" if verb in ("!PGA", "!SPS", "!MUX", "!MODE", "!I2C", "!SET", "!REPORT",
                                   "!DEFAULTS", "!INFO") else "$OK"
        t = time.time()
        while time.time() - t < timeout:
            line = self.s.readline().decode(errors="replace").strip()
            if not line:
                continue
            out.append(line)
            if line.startswith("$ERR"):
                raise RuntimeError(f"{c}: {line}")
            if line.startswith(want):
                return out
        raise TimeoutError(f"no {want} after {c}")

    def setup(self, pga=None, sps=None, mode=None, i2c=None, mux=None):
        if pga is not None:
            self.cmd(f"!PGA {pga}")
        if sps is not None:
            self.cmd(f"!SPS {sps}")
        if mode is not None:
            self.cmd(f"!MODE {mode}")
        if i2c is not None:
            self.cmd(f"!I2C {i2c}")
        if mux is not None:
            self.cmd(f"!MUX {mux}")

    def capture(self, n):
        """-> (t_seconds, raw_codes, header dict).  Timestamps are conversion starts."""
        self.s.reset_input_buffer()
        self.s.write(f"!CAP {int(n)}\n".encode())
        t, r, hdr = [], [], None
        deadline = time.time() + 20 + n * 0.15
        while time.time() < deadline:
            line = self.s.readline().decode(errors="replace").strip()
            if line.startswith("$CAPH"):
                f = line.split(",")
                hdr = dict(n=int(f[1]), fsr=float(f[2]), sps=int(f[3]), mux=int(f[4]), mode=f[5],
                           i2c=int(f[6]), rdy=int(f[7]), lsb=float(f[8]), in_scale=float(f[9]))
            elif line.startswith("$C,"):
                a, b = line[3:].split(",")
                t.append(int(a))
                r.append(int(b))
            elif line.startswith("$CAPE"):
                f = line.split(",")
                hdr["elapsed_us"] = int(f[2])
                hdr["i2c_err"] = int(f[3])
                break
        else:
            raise TimeoutError("capture did not finish")
        return np.array(t, float) * 1e-6, np.array(r, float), hdr

    def osc(self):
        self.s.reset_input_buffer()
        self.s.write(b"!OSC\n")
        rows, fit = [], None
        t = time.time()
        while time.time() - t < 10:
            line = self.s.readline().decode(errors="replace").strip()
            if line.startswith("$OSC,"):
                rows.append(line)
            elif line.startswith("$OSCFIT"):
                f = line.split(",")
                fit = (float(f[1]), float(f[2]))
                break
        return fit, rows


# ---------------------------------------------------------------------------
class Fgen:
    """Minimal DG852 CH1 control.  See vb_drivers.RigolDG800 for the quirks:
    DC is set with APPL:DC (":FUNC DC" is rejected)."""

    def __init__(self, host="192.168.10.3", port=5025, ch=1):
        self.ch = ch
        self.k = socket.create_connection((host, port), timeout=3)
        self.k.settimeout(5)
        self._rx = b""
        idn = self.q("*IDN?")
        if "DG8" not in idn:
            raise RuntimeError(f"unexpected generator: {idn}")
        if self.q(f":OUTP{ch}:LOAD?") and float(self.q(f":OUTP{ch}:LOAD?")) < 1e30:
            self.w(f":OUTP{ch}:LOAD INF")       # board is 1 Mohm: amplitude must be HighZ-true

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()

    def close(self):
        try:
            self.output(False)
        finally:
            self.k.close()

    def w(self, c):
        self.k.sendall((c + "\n").encode())

    def q(self, c):
        self.w(c)
        while b"\n" not in self._rx:
            self._rx += self.k.recv(4096)
        line, self._rx = self._rx.split(b"\n", 1)
        return line.decode().strip()

    def sync(self):
        return self.q("*OPC?")

    def output(self, on):
        self.w(f":OUTP{self.ch} {'ON' if on else 'OFF'}")
        self.sync()

    def dc(self, v):
        if abs(v) > FGEN_MAX_V:
            raise ValueError("DG852 HighZ limit is +-10 V")
        self.w(f":SOUR{self.ch}:APPL:DC DEF,DEF,{v:.6f}")
        self.sync()

    def sine(self, freq, vpp, offset=0.0):
        if vpp / 2 + abs(offset) > FGEN_MAX_V + 1e-9:
            raise ValueError("DG852 HighZ limit is +-10 V")
        # APPL applies amplitude before offset, and the generator clamps the
        # amplitude against the OLD offset (20 Vpp after a 2 V offset came out
        # 16 Vpp).  Zero the offset first, then check what it actually set.
        self.w(f":SOUR{self.ch}:VOLT:OFFS 0")
        self.w(f":SOUR{self.ch}:APPL:SIN {freq:.6f},{vpp:.6f},{offset:.6f},0")
        self.sync()
        got = self.q(f":SOUR{self.ch}:APPL?").strip('"').split(",")
        if abs(float(got[2]) - vpp) > 1e-3 * max(vpp, 1) or abs(float(got[3]) - offset) > 1e-3:
            raise RuntimeError(f"generator set {got}, asked for {vpp} Vpp / {offset} V")

    def freq(self, f):
        self.w(f":SOUR{self.ch}:FREQ {f:.6f}")
        self.sync()


# ---------------------------------------------------------------------------
def sine_fit(t, y, f0, search_ppm=600):
    """4-parameter sine fit (IEEE 1057 style).  The XIAO's crystal and the
    generator's differ by tens of ppm, so the frequency is refined around f0
    by golden-section search on the 3-parameter residual.  Works for f0 above
    the sample rate too (aliased), as long as timestamps are good.
    -> (amplitude_peak, frequency, phase, dc, rms_residual)"""

    def fit3(f):
        w = 2 * np.pi * f * t
        A = np.column_stack([np.sin(w), np.cos(w), np.ones_like(t)])
        c, *_ = np.linalg.lstsq(A, y, rcond=None)
        res = y - A @ c
        return float(np.mean(res ** 2)), c

    lo, hi = f0 * (1 - search_ppm * 1e-6), f0 * (1 + search_ppm * 1e-6)
    # coarse scan first so golden search starts in the right valley
    grid = np.linspace(lo, hi, 61)
    errs = [fit3(f)[0] for f in grid]
    i = int(np.argmin(errs))
    a, b = grid[max(i - 1, 0)], grid[min(i + 1, len(grid) - 1)]
    g = (math.sqrt(5) - 1) / 2
    for _ in range(40):
        c1, c2 = b - g * (b - a), a + g * (b - a)
        if fit3(c1)[0] < fit3(c2)[0]:
            b = c2
        else:
            a = c1
    f = (a + b) / 2
    mse, c = fit3(f)
    amp = math.hypot(c[0], c[1])
    return amp, f, math.atan2(c[1], c[0]), c[2], math.sqrt(mse)
