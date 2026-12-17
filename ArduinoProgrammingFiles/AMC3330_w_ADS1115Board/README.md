# AMC3330 + ADS1115 isolated voltage input — XIAO RP2040 sketch + GUI

Board: `PCBDesigns/AMC3330_devBoard`. Characterization results:
`TestBench/AMC3330_w_ADS1115_Tests/README.md`.

## Files
| File | What |
|---|---|
| `AMC3330_w_ADS1115Board.ino` | XIAO RP2040 firmware (earlephilhower core, `rp2040:rp2040:seeed_xiao_rp2040`), raw Wire, no libraries |
| `amc3330_gui.py` | Viewer: DMM readout, waveform, spectrum, trend, settings, calibration, CSV log. `py -3 amc3330_gui.py` |

## Wiring
Qwiic (J3) or J1 pins 1–4 → XIAO 3V3 / GND / SDA (D4, GPIO6) / SCL (D5, GPIO7). ADS1115 at 0x48 (ADDR pulled down).
ALERT/RDY goes to R7, whose far pad is **not connected**. If you jumper R7 pad 2 to a XIAO pin
and `!SET RDYPIN <gpio>` + `!SAVE`, both modes use the data-ready pulse instead of polling.

## Scaling
`V(J6) = GAINCAL × (V_adc / AMCGAIN / ratio) + OFFSET`, with ratio = DIVBOT / (DIVTOP + DIVBOT) = 22k / 1020k.

| PGA (±V at ADC) | usable ±V at J6 | 1 LSB at J6 |
|---|---|---|
| 6.144 | 46 (AMC limit) | 4.35 mV |
| 4.096 | 46 (AMC limit) | 2.90 mV |
| **2.048** (default) | **46.4** (AMC limit ≈ ADC FS 47.5) | 1.45 mV |
| 1.024 | 23.7 | 0.72 mV |
| 0.512 | 11.9 | 0.36 mV |
| 0.256 | 5.9 | 0.18 mV |

The AMC3330 is linear to ±1 V at its input (±46.4 V at J6) and clips around ±1.25 V (≈ ±58 V),
so PGA 4.096/6.144 only waste codes.

## Sampling modes
* **SINGLE** (default) — one single-shot conversion at a time; the sketch stays off the I2C bus until the
  conversion is ~88 % done, then polls the OS bit. Every sample has a true µs timestamp. Costs throughput:
  at the 860 SPS setting you get ~666 S/s at 400 kHz I2C, ~763 S/s at 1 MHz.
* **CONT** — continuous conversion, reads paced by a timer at the period measured with `!OSC` (run
  automatically the first time). Gets the full rate (this part's oscillator runs 1.7 % fast: 874 S/s at "860"),
  but with no RDY line a sample can occasionally repeat or be skipped as the two clocks drift.

1 MHz I2C worked with zero errors on the bench but is above the ADS1115's 400 kHz fast-mode spec.

## Protocol (USB serial, any baud)
Commands: `!HELP !INFO !CFG !SET <key> <val> !PGA <fsr> !SPS <rate> !MUX <n|A0-A1..A3> !MODE SINGLE|CONT
!RUN 0|1 !STREAM 0|1 !REPORT <ms> !ZERO !CAP <n> !OSC !REGS !SAVE !DEFAULTS`.
Keys: `PGA SPS MUX MODE I2C RDYPIN REPORT DIVTOP DIVBOT AMCGAIN GAINCAL OFFSET` (stored by `!SAVE`).

Data lines:
* `$S,<t_us>,<raw>,<v_adc>,<v_in>` per sample when streaming
* `$M,<n>,<mean_raw>,<std_raw>,<min>,<max>,<v_mean>,<v_std>,<sps>,<clip>,<i2cerr>,<drop>` every REPORT ms
* `!CAP n` → `$CAPH,...` then n × `$C,<dt_us>,<raw>` then `$CAPE,<n>,<elapsed_us>,<i2c_errors>`

The default 250 ms stats window is 15 cycles of 60 Hz, so the displayed mean rejects mains hum
(use 100 or 200 ms for 50 Hz).
