# AMC3330 + ADS1115 board — characterization (2026-12-16)

Board `PCBDesigns/AMC3330_devBoard`, XIAO RP2040 on COM5 running
`ArduinoProgrammingFiles/AMC3330_w_ADS1115Board` fw 1.0, Rigol DG852 Pro CH1 → J6 (HighZ).
Scope and DMM were not reachable, so everything here is referenced to the DG852.

| File | What |
|---|---|
| `amc_bench.py` | Board (`!CAP` block capture) + DG852 CH1 control + 4-parameter sine fit |
| `characterize.py` | `py -3 characterize.py all` (≈25 min) or `timing noise dc freq wide` |
| `make_report.py` | Plots: `py -3 make_report.py Runs/<a> Runs/<b> --out Runs/<dir>` |
| `Runs/2026-12-16_noise_timing`, `Runs/2026-12-16_dc_freq` | raw results (JSON/CSV, logs) |
| `Runs/2026-12-16_report` | plots + merged JSON |

## Signal chain (from the netlist)
J6 → 499k → [22k across INP–INN] ← 499k ← J6. Ratio 22k/1020k = **0.021569**, Zin 1.02 MΩ.
INN = HGND via FB6. AMC3330 gain 2, linear to ±1 V in = **±46.4 V at J6**. 100 Ω/leg + 10 nF/leg +
100 nF differential → ~7.6 kHz pole. ADS1115 AIN0–AIN1, addr 0x48, ALERT/RDY not connected (R7 far pad open).

## 1. Bandwidth — set entirely by the ADS1115's digital filter
![](Runs/2026-12-16_report/freq_response.png)

| Data rate | 8 | 16 | 32 | 64 | 128 | 250 | 475 | 860 |
|---|---|---|---|---|---|---|---|---|
| −3 dB (Hz) | 3.44 | 7.23 | 14.3 | 28.6 | 57 | 112 | 216 | **400** |
| ÷ DR | 0.431 | 0.452 | 0.448 | 0.447 | 0.445 | 0.449 | 0.456 | 0.465 |

* Every rate is the same **sinc1** (moving-average) filter: −3 dB ≈ 0.45 × DR, first null at DR.
  The AMC3330 and the 7.6 kHz RC are invisible in-band.
* **Aliasing is the weak spot.** Above DR, the response only falls along the sinc1 sidelobe envelope
  (~DR/πf). At 860 SPS a 1.2–1.5 kHz signal comes through at **−10 dB**, 3 kHz at −17 dB, 5 kHz at −22 dB.
  The board's 7.6 kHz RC adds almost nothing there.

![](Runs/2026-12-16_report/alias_response.png)

If aliasing matters, move the AMC→ADC RC pole down near the data rate: R3/R4 1 kΩ with C20 150 nF puts it
at about 530 Hz. Before doing that, check the AMC3330's output-load guidance, and note that more series R
adds a (calibratable) gain error against the ADS1115's input impedance at the low-FSR settings.

## 2. Noise

### 2a. XIAO behind a USB isolator, J6 shorted — the board's real performance
`Runs/2026-12-16_noise_J6shorted_usbiso`, no generator. **No hum at all**: every 60 Hz harmonic fits at
≈ 0.01 mV rms (noise level), and total rms = hum-free rms in every cell.

Total rms, mV at J6:

| PGA \ SPS | 8 | 16 | 32 | 64 | 128 | 250 | 475 | 860 |
|---|---|---|---|---|---|---|---|---|
| 6.144 | <1 LSB | <1 LSB | <1 LSB | <1 LSB | <1 LSB | <1 LSB | 1.83 | 2.50 |
| 4.096 | <1 LSB | <1 LSB | <1 LSB | <1 LSB | <1 LSB | <1 LSB | 1.21 | 1.62 |
| 2.048 | <1 LSB | <1 LSB | <1 LSB | <1 LSB | <1 LSB | 0.42 | 0.70 | 0.90 |
| 1.024 | <1 LSB | <1 LSB | <1 LSB | <1 LSB | 0.24 | 0.37 | 0.51 | 0.61 |
| 0.512 | <1 LSB | <1 LSB | 0.12 | 0.14 | 0.20 | 0.30 | 0.44 | 0.51 |
| 0.256 | 0.09 | 0.09 | 0.10 | 0.12 | 0.17 | 0.27 | 0.42 | 0.50 |

* **Floor: 21.5 µV rms at the ADC at 860 SPS (0.50 mV at J6), 3.9 µV at 8 SPS (0.09 mV at J6).** The
  non-isolated "floor" (35 µV / 0.8 mV, section 2b) also carried broadband noise from the USB ground.
  It scales roughly as √(data rate), as expected for a white floor through a sinc1 filter.
* At PGA 2.048 the noise is now below 1 LSB up to 128 SPS: readings sit on whole codes (1.45 mV steps).
* **Offset +8.85 mV at J6** (PGA 0.256/0.512 averages), ~1.2 mV more than the non-isolated short. The
  ground loop was shifting it.
* Displayed-reading stability (std of 30–40 consecutive `$M` means):

  | setting | window | std | mean |
  |---|---|---|---|
  | PGA 2.048, 860 SPS | 250 ms | 0.068 mV | +8.864 mV |
  | PGA 2.048, 860 SPS | 1 s | 0.038 mV | +8.869 mV |
  | PGA 2.048, 128 SPS | 250 ms | 0.037 mV | +8.721 mV ← quantization bias (no dither left) |
  | PGA 0.512, 860 SPS | 250 ms | 0.039 mV | +8.833 mV |
  | PGA 0.256, 8 SPS | 1 s | 0.037 mV | +8.764 mV |

  PGA 2.048 / 860 SPS / averaged stays the recommended full-range setting. Its 0.62 LSB rms of noise
  still dithers the codes; slower rates at that PGA read up to ~0.15 mV off.

### 2b. Without USB isolation (XIAO on the PC's USB directly)
![](Runs/2026-12-16_report/noise.png)

DC 0 V driven from the DG852. Total rms, mV at J6:

| PGA \ SPS | 8 | 16 | 32 | 64 | 128 | 250 | 475 | 860 |
|---|---|---|---|---|---|---|---|---|
| 6.144 | <1 LSB | <1 LSB | <1 LSB | <1 LSB | 2.52 | 3.10 | 3.54 | 4.07 |
| 4.096 | <1 LSB | <1 LSB | <1 LSB | <1 LSB | 2.03 | 2.82 | 3.39 | 3.66 |
| 2.048 | <1 LSB | 0.48 | 0.54 | 0.64 | 1.83 | 2.66 | 3.12 | 3.41 |
| 1.024 | 0.32 | 0.37 | 0.36 | 0.41 | 1.75 | 2.61 | 3.07 | 3.31 |
| 0.512 | 0.16 | 0.24 | 0.31 | 0.37 | 1.74 | 2.63 | 3.07 | 3.30 |
| 0.256 | 0.14 | 0.21 | 0.31 | 0.35 | 1.78 | 2.60 | 3.07 | 3.27 |

With the 60 Hz harmonics fitted out (intrinsic floor), mV at J6:

| PGA \ SPS | 8 | 16 | 32 | 64 | 128 | 250 | 475 | 860 |
|---|---|---|---|---|---|---|---|---|
| 2.048 | <1 LSB | 0.23 | 0.33 | 0.56 | 0.58 | 0.68 | 0.87 | 1.14 |
| 1.024 | 0.25 | 0.21 | 0.27 | 0.33 | 0.38 | 0.50 | 0.66 | 0.91 |
| 0.512 | 0.11 | 0.16 | 0.17 | 0.25 | 0.31 | 0.47 | 0.61 | 0.81 |
| 0.256 | 0.09 | 0.11 | 0.15 | 0.24 | 0.31 | 0.43 | 0.59 | 0.82 |

(1 LSB at J6: 4.35 / 2.90 / 1.45 / 0.72 / 0.36 / 0.18 mV for PGA 6.144 … 0.256. Full grid in `noise.csv`.)

* Hum-free floor ≈ 35 µV rms at the ADC at 860 SPS, ≈ 4 µV at 8 SPS, the same at PGA ≤ 0.512. With the
  USB isolator it drops to 21.5 µV at 860 SPS (section 2a), so part of this was USB-borne too.
* **60 Hz hum dominates at ≥ 128 SPS: about 3.3 mV rms at J6, 4× the floor.** At ≤ 64 SPS the sinc1 filter
  (60 Hz sits next to the null at 65 Hz) removes most of it.
  With J6 open (output off) it's 23 mV rms of hum.
* **J6 shorted at the terminal (generator not used), rerun 2026-12-16** (`Runs/2026-12-16_noise_J6shorted`):
  the hum got *worse*: 4.8 mV rms at J6 at 860 SPS (3.3 mV with the DG852 driving 0 V). The intrinsic floor
  is unchanged (0.80 mV @ 860, 0.07–0.10 mV @ 8 SPS at PGA 0.256/0.512). So the hum doesn't come in
  through the source or its leads; it couples into the board's isolated side.
  Content at 860 SPS: 60 Hz 3.67 mV, **120 Hz 2.75 mV, 240 Hz 1.18 mV**, 180 Hz 0.41, 300 Hz 0.01, 360 Hz
  0.35 mV rms. Strong even harmonics don't look like plain mains E-field pickup (which is mostly 60 Hz + odd
  harmonics). They point at something rectifier-driven: a nearby supply/charger, or the PC's ground arriving
  over USB and crossing the AMC3330's barrier capacitance.
  **Confirmed source (USB isolator test, section 2a): the PC's ground over USB.** With the XIAO behind an
  isolator the hum disappears completely. The common-mode noise between the PC ground and the isolated
  side was crossing the AMC3330's barrier and showing up as differential. What converts it (the Rv2-only
  HGND connection, or the AMC's own common-mode rejection at these frequencies) wasn't separated. The
  Rv2-jumper test would tell. In use: run the low side from an isolated/floating supply (or a USB isolator)
  whenever the host PC shares a ground with the source.
* **Offset: +7.65 mV at J6 with J6 shorted** (0.17 mV at the AMC input; +8.2 mV with the DG852 at "0 V",
  so the generator adds ~0.5 mV). The same at every PGA → zero it with `!ZERO`.

**Displayed-reading stability** (the board's `$M` mean, DC 0 V, std of 30–40 consecutive readings):

| setting | window | std of readings |
|---|---|---|
| PGA 2.048, 860 SPS SINGLE | 250 ms | 0.089 mV |
| PGA 2.048, 860 SPS CONT | 250 ms | 0.067 mV |
| PGA 2.048, 860 SPS SINGLE | 1 s | 0.042 mV |
| PGA 2.048, 128 SPS | 250 ms | 0.100 mV |
| PGA 2.048, 8 SPS | 1 s | 0.033 mV, **but stuck on whole codes** (read 8.69 vs true ≈ 8.3 mV) |
| PGA 0.256, 860 SPS | 250 ms | 0.053 mV |

So for a DMM-style reading, **PGA 2.048 / 860 SPS / averaged** is the best setting. It covers the full
±46 V range with ~0.1 mV stability. The noise dithers the codes and the 250 ms window spans whole 60 Hz
cycles. Slow rates at coarse PGA are quantization-limited.

## 3. DC accuracy / linearity (128 SPS, DC 0 V… ±10 V)
![](Runs/2026-12-16_report/dc_linearity.png)

| PGA | swept | gain vs DG852 | offset | max residual from line |
|---|---|---|---|---|
| 6.144 | ±10 V | −0.141 % | +8.07 mV | 1.44 mV |
| 4.096 | ±10 V | −0.139 % | +8.07 mV | 1.14 mV |
| 2.048 | ±10 V | −0.142 % | +8.14 mV | 1.26 mV |
| 1.024 | ±10 V | −0.146 % | +8.08 mV | 1.18 mV |
| 0.512 | ±10 V | −0.164 % | +8.04 mV | 1.19 mV |
| 0.256 | ±5.6 V | −0.174 % | +8.23 mV | 0.70 mV |

* The board reads 0.14 % low against the DG852. That's inside the generator's own DC accuracy, so it
  isn't a real gain-error figure. Calibrate GAINCAL against a DMM (GUI: *Gain from known V*).
* PGA-to-PGA gain agrees within 0.035 %, so one GAINCAL serves every range.
* The residual pattern is **identical in every panel** (+1.2 mV spike at −5 V, step near −7 V). That's
  the DG852's DAC/range switching, not the board. Board non-linearity is below ~1 mV over ±10 V (< 0.003 % of the 46 V range).

## 4. Timing
ADS1115 oscillator on this part: conversions take **0.984 × nominal** (data rate +1.7 %).
Single-shot overhead 180 µs.

| set SPS | SINGLE @400k | SINGLE @1 MHz | CONT (paced) |
|---|---|---|---|
| 8 | 8.11 | 8.13 | 8.13 |
| 64 | 63.1 | 63.7 | 65.1 |
| 128 | 122.7 | 125.0 | 130.1 |
| 250 | 231.5 | 239.7 | 254.1 |
| 475 | 414.7 | 444.5 | 482.9 |
| 860 | **666.0** | **762.8** | **874.1** |

Zero I2C errors at 1 MHz with the board's 4.7k pull-ups, but 1 MHz is above the ADS1115's 400 kHz
fast-mode spec. CONT without RDY is paced by the measured period, so a sample can occasionally repeat
or be skipped. Wiring R7's free pad to a XIAO pin (`!SET RDYPIN n`) would fix that and remove polling.
