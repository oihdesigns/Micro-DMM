"""characterize.py -- AMC3330 + ADS1115 board characterization with the DG852.

    py -3 characterize.py all            (everything, ~25 min)
    py -3 characterize.py timing noise dc freq wide
    py -3 characterize.py --port COM5 --out Runs/<name> ...

Setup: DG852 CH1 -> J6 (CH1 is set to HighZ load; CH2 is never touched), the
board on the XIAO RP2040 running AMC3330_w_ADS1115Board fw 1.0.

Tests
  timing  real sample rate per data rate: SINGLE @400 kHz / 1 MHz I2C, CONT paced
  noise   DC 0 V driven input, every PGA x data rate: total rms, rms with the
          mains harmonics fitted out, peak-peak, offset
  dc      DC sweep within each PGA's range: gain, offset, residual from a line
  freq    sine sweep per data rate: amplitude response re a low-frequency
          reference, -3 dB point, comparison with a sinc model
  wide    860 SPS out to 20 kHz: how much an out-of-band signal aliases in

Everything lands in Runs/<timestamp>/ as JSON + CSV + PNG.
"""

import argparse
import csv
import datetime
import json
import math
import os
import sys
import time

import numpy as np

from amc_bench import (AMC_CLIP_IN, AMC_GAIN, FGEN_MAX_V, FSR, RATIO, SPS, Board, Fgen,
                       j6_fullscale, lsb_j6, sine_fit)

HERE = os.path.dirname(os.path.abspath(__file__))
PGAS = [6.144, 4.096, 2.048, 1.024, 0.512, 0.256]
MAINS = 60.0
AMC_LIN_J6 = 1.0 / RATIO          # +-1 V linear at the AMC input -> 46.4 V at J6


def log(*a):
    print(*a, flush=True)


def j6_range(fsr):
    """Usable +- volts at J6 for a PGA: ADC full scale or the AMC's linear range."""
    return min(j6_fullscale(fsr), AMC_LIN_J6)


def actual_fs(t):
    return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 else float("nan")


def mains_fit(t, y, nharm=6):
    """Least-squares fit of DC + mains harmonics (fundamental refined).
    -> (dc, residual array, hum rms)"""
    try:
        _, f1, *_ = sine_fit(t, y, MAINS, search_ppm=1500)
    except Exception:
        f1 = MAINS
    cols = [np.ones_like(t)]
    for k in range(1, nharm + 1):
        w = 2 * np.pi * k * f1 * t
        cols += [np.sin(w), np.cos(w)]
    A = np.column_stack(cols)
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ c
    p = A.shape[1]
    hum = A[:, 1:] @ c[1:]
    dof = max(len(y) - p, 1)
    res_rms = float(np.sqrt(np.sum(res ** 2) / dof))
    return float(c[0]), res_rms, float(np.std(hum))


# ---------------------------------------------------------------------------
def test_timing(b, g, out):
    log("\n=== timing: real sample rates ===")
    if g is not None:
        g.dc(0.0)
        g.output(True)
    rows = []
    fit, osc_rows = b.osc()
    log(f"  ADS1115 oscillator: conversion time = {fit[0]:.4f} x nominal "
        f"(data rate {100 * (1 / fit[0] - 1):+.2f} %), single-shot overhead {fit[1]:.0f} us")
    for mode, i2c in (("SINGLE", 400000), ("SINGLE", 1000000), ("CONT", 400000)):
        b.setup(pga=2.048, mode=mode, i2c=i2c)
        for sps in SPS:
            b.setup(sps=sps)
            n = max(24, min(800, int(sps * 1.5)))
            t, r, h = b.capture(n)
            fs = actual_fs(t)
            dup = int(np.sum(np.diff(r) == 0))
            rows.append(dict(mode=mode, i2c=i2c, sps=sps, actual=fs, ratio=fs / sps,
                             i2c_err=h["i2c_err"], repeats=dup, n=len(r)))
            log(f"  {mode:6s} {i2c // 1000:4d}k  {sps:4d} SPS -> {fs:8.2f} SPS ({100 * fs / sps:5.1f} %)"
                f"  i2c err {h['i2c_err']}  repeated codes {dup}/{len(r) - 1}")
    b.setup(mode="SINGLE", i2c=400000)
    out["timing"] = dict(osc_ratio=fit[0], osc_overhead_us=fit[1], rows=rows)


# ---------------------------------------------------------------------------
def test_noise(b, g, out, rundir):
    if g is None:
        log("\n=== noise: input shorted at J6 (generator not used) ===")
    else:
        log("\n=== noise: DC 0 V driven input ===")
        g.dc(0.0)
        g.output(True)
        time.sleep(0.5)
    rows = []
    b.setup(mode="SINGLE", i2c=400000)
    for pga in PGAS:
        b.setup(pga=pga)
        for sps in SPS:
            b.setup(sps=sps)
            fs_guess = sps * 0.77 if sps == 860 else sps * 0.9
            n = int(max(64, min(2048, fs_guess * 3)))
            t, r, h = b.capture(n)
            lsbv = h["lsb"]                    # volts per code at the ADC
            to_j6 = lsbv / AMC_GAIN / RATIO    # volts per code at J6
            dc, res_rms, hum_rms = mains_fit(t, r)
            tot = float(np.std(r, ddof=1))
            rng = j6_range(pga)
            row = dict(pga=pga, sps=sps, n=len(r), fs=actual_fs(t),
                       mean_codes=float(np.mean(r)), offset_mV_j6=dc * to_j6 * 1e3,
                       rms_codes=tot, rms_uV_adc=tot * lsbv * 1e6, rms_mV_j6=tot * to_j6 * 1e3,
                       floor_codes=res_rms, floor_uV_adc=res_rms * lsbv * 1e6,
                       floor_mV_j6=res_rms * to_j6 * 1e3, hum_mV_j6=hum_rms * to_j6 * 1e3,
                       pp_codes=float(np.ptp(r)), pp_mV_j6=float(np.ptp(r)) * to_j6 * 1e3,
                       range_j6=rng,
                       enob_total=math.log2(2 * rng / (max(tot, 0.289) * to_j6)),
                       enob_floor=math.log2(2 * rng / (max(res_rms, 0.289) * to_j6)),
                       below_1lsb=bool(tot < 0.289))
            rows.append(row)
            log(f"  PGA {pga:5.3f} {sps:4d} SPS: total {tot:7.2f} cnt = {row['rms_mV_j6']:7.3f} mV@J6 | "
                f"hum-free {res_rms:7.2f} cnt = {row['floor_mV_j6']:7.3f} mV ({row['floor_uV_adc']:6.1f} uV@ADC)"
                f" | offset {row['offset_mV_j6']:+7.2f} mV | ENOB {row['enob_total']:.1f}/{row['enob_floor']:.1f}")
    out["noise"] = rows
    write_csv(os.path.join(rundir, "noise.csv"), rows)


# ---------------------------------------------------------------------------
def test_dc(b, g, out, rundir, sps=128, npts=21):
    log(f"\n=== dc: linearity sweeps at {sps} SPS ===")
    b.setup(mode="SINGLE", i2c=400000, sps=sps)
    g.output(True)
    res = []
    for pga in PGAS:
        b.setup(pga=pga)
        vmax = min(FGEN_MAX_V, 0.95 * j6_range(pga))
        sets = np.linspace(-vmax, vmax, npts)
        pts = []
        for v in sets:
            g.dc(float(v))
            time.sleep(0.25)
            t, r, h = b.capture(int(sps * 0.9 * 1.0))   # ~1 s
            dc, res_rms, _ = mains_fit(t, r)
            to_j6 = h["lsb"] / AMC_GAIN / RATIO
            pts.append(dict(set=float(v), codes=dc, meas=dc * to_j6, noise_codes=res_rms,
                            clip=int(np.sum((r >= 32767) | (r <= -32768)))))
        x = np.array([p["set"] for p in pts])
        y = np.array([p["meas"] for p in pts])
        k, c0 = np.polyfit(x, y, 1)
        resid = y - (k * x + c0)
        rng = j6_range(pga)
        d = dict(pga=pga, sps=sps, gain=float(k), gain_err_pct=100 * (k - 1), offset_mV=1e3 * c0,
                 inl_max_mV=float(1e3 * np.max(np.abs(resid))),
                 inl_pct_of_range=float(100 * np.max(np.abs(resid)) / rng),
                 swept=float(vmax), range_j6=rng, points=pts, resid_mV=list(1e3 * resid))
        res.append(d)
        log(f"  PGA {pga:5.3f} (+-{rng:5.1f} V, swept +-{vmax:5.2f} V): gain {k:.5f} ({d['gain_err_pct']:+.3f} %),"
            f" offset {d['offset_mV']:+7.2f} mV, max residual {d['inl_max_mV']:6.2f} mV"
            f" ({d['inl_pct_of_range']:.4f} % of range)")
    g.dc(0.0)
    out["dc"] = res
    with open(os.path.join(rundir, "dc_points.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pga", "set_V", "meas_V", "resid_mV", "codes", "noise_codes", "clip"])
        for d in res:
            for p, rr in zip(d["points"], d["resid_mV"]):
                w.writerow([d["pga"], p["set"], p["meas"], rr, p["codes"], p["noise_codes"], p["clip"]])


# ---------------------------------------------------------------------------
def pick_freq(f, fs, T):
    """Nudge f so its alias is neither near DC nor near fs/2 (sine fit needs a
    resolvable, non-degenerate alias).  -> (f, alias)"""
    for k in range(40):
        fa = abs(f - round(f / fs) * fs)
        if fa > 3.0 / T and abs(fa - fs / 2) > 1.5 / T:
            return f, fa
        f *= 1.013
    return f, fa


def measure_amp(b, g, f, vpp, n, fs_est):
    g.freq(f)
    time.sleep(0.15)
    t, r, h = b.capture(n)
    amp, fz, ph, dc, rr = sine_fit(t, r, f)
    to_j6 = h["lsb"] / AMC_GAIN / RATIO
    return amp * to_j6 * 2, rr, actual_fs(t)   # Vpp at J6


def sinc_model(f, dr, order=1):
    x = np.pi * np.asarray(f) / dr
    s = np.where(x == 0, 1.0, np.sin(x) / np.where(x == 0, 1, x))
    return np.abs(s) ** order


def test_freq(b, g, out, rundir, pga=0.512, vpp=18.0, sps_list=SPS):
    log(f"\n=== freq: amplitude response, PGA {pga}, {vpp} Vpp ===")
    b.setup(mode="SINGLE", i2c=400000, pga=pga)
    res = []
    for sps in sps_list:
        b.setup(sps=sps)
        # actual single-shot sample rate at this setting
        t, _, _ = b.capture(max(16, int(sps * 0.3)))
        fs = actual_fs(t)
        T = 3.0 if sps >= 64 else max(6.0, 48 / fs)
        n = int(max(48, min(2048, fs * T)))
        T = n / fs
        fref = max(sps / 40.0, 2.5 / T)
        g.sine(fref, vpp, 0.0)
        g.output(True)
        time.sleep(0.3)
        ref, rr, _ = measure_amp(b, g, fref, vpp, n, fs)
        freqs = sorted(set(list(np.geomspace(sps / 20, sps * 2.5, 22)) +
                           list(np.linspace(0.3 * sps, 0.6 * sps, 7))))
        pts = [dict(f=fref, fa=fref, vpp=ref, rel=1.0, db=0.0)]
        for f0 in freqs:
            f, fa = pick_freq(f0, fs, T)
            v, rr, _ = measure_amp(b, g, f, vpp, n, fs)
            rel = v / ref
            pts.append(dict(f=f, fa=fa, vpp=v, rel=rel, db=20 * math.log10(max(rel, 1e-6)),
                            resid_codes=rr))
        fr = np.array([p["f"] for p in pts])
        rel = np.array([p["rel"] for p in pts])
        # -3 dB: first crossing of 0.7079 with linear interpolation on log f
        f3 = None
        order = np.argsort(fr)
        fr, rel = fr[order], rel[order]
        for i in range(1, len(fr)):
            if rel[i] < 0.70795 <= rel[i - 1]:
                lf = np.interp(0.70795, [rel[i], rel[i - 1]], [math.log(fr[i]), math.log(fr[i - 1])])
                f3 = math.exp(lf)
                break
        # which sinc order fits best below 1.2 x DR
        m = fr < 1.2 * sps
        best = min((float(np.sum((sinc_model(fr[m], sps, o) - rel[m]) ** 2)), o) for o in (1, 2, 3))
        d = dict(sps=sps, fs_actual=fs, ref_f=fref, ref_vpp=ref, f3db=f3,
                 f3db_over_dr=(f3 / sps) if f3 else None, best_sinc_order=best[1], points=pts)
        res.append(d)
        log(f"  {sps:4d} SPS (samples at {fs:7.2f}/s, ref {ref:6.3f} Vpp @ {fref:.3g} Hz): -3 dB at "
            f"{f3:.3g} Hz = {f3 / sps:.3f} x DR, sinc^{best[1]} fits best" if f3 else
            f"  {sps:4d} SPS: no -3 dB crossing found")
    g.output(False)
    out["freq"] = res
    with open(os.path.join(rundir, "freq_points.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sps", "f_Hz", "alias_Hz", "vpp_j6", "rel", "dB"])
        for d in res:
            for p in d["points"]:
                w.writerow([d["sps"], p["f"], p["fa"], p["vpp"], p["rel"], p["db"]])


def test_wide(b, g, out, rundir, pga=0.512, vpp=18.0, sps=860, fmax=20000):
    log(f"\n=== wide: {sps} SPS response to {fmax} Hz (alias rejection) ===")
    b.setup(mode="SINGLE", i2c=400000, pga=pga, sps=sps)
    t, _, _ = b.capture(200)
    fs = actual_fs(t)
    n = 2048
    T = n / fs
    g.sine(10.0, vpp, 0.0)
    g.output(True)
    time.sleep(0.3)
    ref, _, _ = measure_amp(b, g, 10.0, vpp, n, fs)
    pts = []
    for f0 in np.geomspace(20, fmax, 46):
        f, fa = pick_freq(f0, fs, T)
        v, rr, _ = measure_amp(b, g, f, vpp, n, fs)
        rel = v / ref
        pts.append(dict(f=f, fa=fa, rel=rel, db=20 * math.log10(max(rel, 1e-6)), resid_codes=rr))
        log(f"  {f:9.1f} Hz (alias {fa:6.1f} Hz): {20 * math.log10(max(rel, 1e-6)):7.2f} dB")
    g.output(False)
    out["wide"] = dict(sps=sps, fs_actual=fs, ref_vpp=ref, points=pts)


# ---------------------------------------------------------------------------
def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tests", nargs="+", choices=["all", "timing", "noise", "dc", "freq", "wide"])
    ap.add_argument("--port", default="COM5")
    ap.add_argument("--out", default=None)
    ap.add_argument("--no-fgen", action="store_true",
                    help="don't touch the generator (J6 shorted by hand); timing/noise only")
    a = ap.parse_args()
    tests = ["timing", "noise", "dc", "freq", "wide"] if "all" in a.tests else a.tests
    rundir = a.out or os.path.join(HERE, "Runs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(rundir, exist_ok=True)
    out = dict(started=datetime.datetime.now().isoformat(timespec="seconds"), tests=tests)
    b = Board(a.port)
    info = b.cmd("!INFO")
    out["board_info"] = info[-1]
    if a.no_fgen:
        bad = [t for t in tests if t not in ("timing", "noise")]
        if bad:
            raise SystemExit(f"--no-fgen: {bad} need the generator")
        out["input"] = "J6 shorted at the terminal, generator not used"
        try:
            for name in tests:
                (test_timing(b, None, out) if name == "timing" else test_noise(b, None, out, rundir))
                with open(os.path.join(rundir, "results.json"), "w") as f:
                    json.dump(out, f, indent=1, default=float)
        finally:
            b.setup(pga=2.048, sps=860, mode="SINGLE", i2c=400000)
            b.close()
        log(f"\nresults in {rundir}")
        return
    g = Fgen()
    saved = g.q(":SOUR1:APPL?")
    out["fgen_saved"] = saved
    try:
        for name in tests:
            t0 = time.time()
            if name == "timing":
                test_timing(b, g, out)
            elif name == "noise":
                test_noise(b, g, out, rundir)
            elif name == "dc":
                test_dc(b, g, out, rundir)
            elif name == "freq":
                test_freq(b, g, out, rundir)
            elif name == "wide":
                test_wide(b, g, out, rundir)
            log(f"  ({name} took {time.time() - t0:.0f} s)")
            with open(os.path.join(rundir, "results.json"), "w") as f:
                json.dump(out, f, indent=1, default=float)
    finally:
        g.output(False)
        # put CH1 back the way it was found (output stays off)
        try:
            f = saved.strip('"').split(",")
            if f[0] == "SIN":
                g.sine(float(f[1]), float(f[2]), float(f[3]))
        except Exception as e:
            log("could not restore CH1 settings:", e)
        g.close()
        b.setup(pga=2.048, sps=860, mode="SINGLE", i2c=400000)
        b.close()
    log(f"\nresults in {rundir}")


if __name__ == "__main__":
    main()
