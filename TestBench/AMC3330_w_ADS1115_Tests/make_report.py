"""make_report.py -- plots from characterize.py results.

    py -3 make_report.py Runs/<run1> [Runs/<run2> ...] --out Runs/<dir>

Each run's results.json is merged (later runs override earlier ones per test),
and PNGs are written to --out (default: the last run's folder).
"""

import argparse
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
S1, S2, S3 = "#257de0", "#f47230", "#00b894"
BLUE_RAMP = ["#b6d5f8", "#9dc8f7", "#84b9f3", "#6aabf1", "#519ced", "#338ced", "#2370cd", "#0f4a96"]

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK2, "xtick.color": INK2,
    "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2,
    "legend.frameon": False, "axes.titlesize": 10, "axes.titlecolor": INK,
})


def sinc1(f, dr):
    x = np.pi * np.asarray(f, float) / dr
    with np.errstate(invalid="ignore", divide="ignore"):
        s = np.where(x == 0, 1.0, np.sin(x) / x)
    return np.abs(s)


def db(x):
    return 20 * np.log10(np.maximum(np.asarray(x, float), 1e-6))


def plot_freq(res, out, osc):
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.2))
    for i, d in enumerate(res):
        p = sorted(d["points"], key=lambda q: q["f"])
        f = np.array([q["f"] for q in p])
        r = np.array([q["rel"] for q in p])
        c = BLUE_RAMP[i]
        a.semilogx(f, db(r), color=c, marker="o", ms=3, lw=1.5)
        if d.get("f3db"):
            a.annotate(f"{d['sps']}", (d["f3db"], -3), textcoords="offset points", xytext=(-3, 5),
                       fontsize=8, color=INK)
        b.semilogx(f / d["sps"], db(r), color=c, marker="o", ms=3, lw=1.2,
                   label=f"{d['sps']} SPS" + (f" (-3 dB {d['f3db']:.3g} Hz)" if d.get("f3db") else ""))
    a.axhline(-3, color=INK2, lw=0.8, ls=":")
    a.set_ylim(-40, 3)
    a.set_xlabel("input frequency (Hz)")
    a.set_ylabel("response re low-frequency (dB)")
    a.set_title("Amplitude response, each data rate (label at its -3 dB point)")
    x = np.geomspace(0.04, 3, 600)
    b.semilogx(x, db(sinc1(x, 1 / osc)), color=INK, lw=1, ls="--", label="sinc1 (real DR, osc +1.7 %)")
    b.axhline(-3, color=INK2, lw=0.8, ls=":")
    b.set_ylim(-40, 3)
    b.set_xlabel("frequency / nominal data rate")
    b.set_title("Same, normalized: one filter shape at every rate")
    b.legend(fontsize=7, loc="lower left")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "freq_response.png"), dpi=130)
    plt.close(fig)


def plot_wide(w, out, osc):
    p = sorted(w["points"], key=lambda q: q["f"])
    f = np.array([q["f"] for q in p])
    r = np.array([q["rel"] for q in p])
    fig, ax = plt.subplots(figsize=(8, 4))
    dr = w["sps"] / osc
    x = np.geomspace(f.min(), f.max(), 3000)
    ax.semilogx(x, db(sinc1(x, dr)), color="#b0b0b0", lw=0.8, label="sinc1 model (lobes)")
    env = np.minimum(1.0, dr / (np.pi * x))
    rc = 1 / np.sqrt(1 + (x / 7600) ** 2)
    ax.semilogx(x, db(env), color=INK2, lw=1.2, ls="--", label="sinc1 sidelobe envelope")
    ax.semilogx(x, db(env * rc), color=INK2, lw=1.2, ls=":", label="envelope x 7.6 kHz board RC")
    ax.semilogx(f, db(r), color=S1, marker="o", ms=5, lw=0, label="measured (single frequencies)")
    ax.set_ylim(-60, 3)
    ax.set_xlabel("input frequency (Hz)")
    ax.set_ylabel("aliased response re 10 Hz (dB)")
    ax.set_title(f"{w['sps']} SPS: how strongly out-of-band signals alias in (samples at "
                 f"{w['fs_actual']:.0f}/s)")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "alias_response.png"), dpi=130)
    plt.close(fig)


def plot_noise(rows, out):
    sps = sorted({r["sps"] for r in rows})
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.2))
    rr = sorted([r for r in rows if r["pga"] == 0.256], key=lambda r: r["sps"])
    x = [r["sps"] for r in rr]
    a.loglog(x, [r["rms_mV_j6"] for r in rr], color=S2, marker="o", ms=4, label="total, incl. 60 Hz hum")
    a.loglog(x, [r["floor_mV_j6"] for r in rr], color=S1, marker="o", ms=4, label="hum fitted out")
    for pga, ls in ((2.048, ":"), (1.024, "-.")):
        q = pga / 32768 / 2 / (22 / 1020) * 1e3 / math.sqrt(12)
        a.axhline(q, color=INK2, lw=1, ls=ls)
        a.text(9, q * 1.08, f"quantization at PGA {pga}", fontsize=7.5, color=INK2)
    a.set_xlabel("data rate (SPS)")
    a.set_ylabel("noise, mV rms at J6")
    a.set_title("Noise referred to J6 (PGA 0.256 data: finest codes), DC 0 V driven")
    a.legend(fontsize=8, loc="lower right")
    # floor at the ADC input across PGA settings
    pgas = [6.144, 4.096, 2.048, 1.024, 0.512, 0.256]
    for i, pga in enumerate(pgas):
        rr = sorted([r for r in rows if r["pga"] == pga], key=lambda r: r["sps"])
        y = [r["floor_uV_adc"] if r["floor_codes"] >= 0.289 else np.nan for r in rr]
        b.loglog([r["sps"] for r in rr], y, color=BLUE_RAMP[2 + i], marker="o", ms=3, lw=1.3,
                 label=f"PGA {pga}")
    b.set_xlabel("data rate (SPS)")
    b.set_ylabel("hum-free noise, uV rms at ADC input")
    b.set_title("Finer PGA helps until the AMC3330's own noise dominates\n(points under 1 LSB omitted)")
    b.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "noise.png"), dpi=130)
    plt.close(fig)


def plot_dc(res, out):
    fig, axs = plt.subplots(2, 3, figsize=(11, 5.5), sharex=False)
    for ax, d in zip(axs.flat, res):
        x = [p["set"] for p in d["points"]]
        ax.plot(x, d["resid_mV"], color=S1, marker="o", ms=4, lw=1.5)
        ax.axhline(0, color=INK2, lw=0.8)
        lsb = d["pga"] / 32768 / 2 / (22 / 1020) * 1e3
        ax.set_title(f"PGA {d['pga']}: gain {d['gain_err_pct']:+.3f} %, offset {d['offset_mV']:+.1f} mV\n"
                     f"max residual {d['inl_max_mV']:.2f} mV (1 LSB = {lsb:.2f} mV)", fontsize=8.5)
        ax.set_xlabel("DG852 DC setting (V)")
        ax.set_ylabel("residual from line (mV)")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "dc_linearity.png"), dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out")
    a = ap.parse_args()
    merged = {}
    for r in a.runs:
        with open(os.path.join(r, "results.json")) as f:
            merged.update(json.load(f))
    out = a.out or a.runs[-1]
    os.makedirs(out, exist_ok=True)
    osc = merged.get("timing", {}).get("osc_ratio", 0.9837)
    if "freq" in merged:
        plot_freq(merged["freq"], out, osc)
    if "wide" in merged:
        plot_wide(merged["wide"], out, osc)
    if "noise" in merged:
        plot_noise(merged["noise"], out)
    if "dc" in merged:
        plot_dc(merged["dc"], out)
    with open(os.path.join(out, "merged_results.json"), "w") as f:
        json.dump(merged, f, indent=1)
    print("plots in", out)


if __name__ == "__main__":
    main()
