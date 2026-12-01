# OpenLeadDetect_Feather_PowerWatch

Supply watchdog firmware for the Feather voltmeter board (`PCBDesigns/FeatherVoltmeterPCBA`):
an Adafruit ESP32-S3 TFT Feather and an isolated ADS1015 front end with the open-lead bridge.
It watches two things separately:

- **The supply on the leads.** This can be a 120 VAC outlet, a 24 VDC supply, or something that
  switches on and off. The supply reads as **ON**, **No V - Connected** (0 V with the leads still connected;
  `OFF` in the `$STAT` protocol), or
  **LEAD OPEN** (a lead came off). The firmware also reports the reading, AC or DC, and how long
  the supply has been in its current state.
- **Its own power.** The USB/VBUS input is sensed through a divider you add (see below). The
  battery is read through the Feather's MAX17048.

Alarms go into an event log on the device and are pushed to **ntfy** (ntfy.sh or your own server).
`powerwatch_gui.py` connects over **USB or Wi-Fi** with the same line protocol.

**Status: bench-tested over USB on 2026-12-01** with the leads on a bench supply (SPD4323X CH2,
0.2-32 V DC). Tested and working:

- ON/OFF detection, and OFF told apart from LEAD OPEN (the supply's off output reads closed)
- LOST, LOW, HIGH and ONMAX alarms: delays, hysteresis, restore timing and acknowledge
- Dropout handling and cycle counting
- Settings and the event log surviving a reboot
- The GUI over USB, including applying a setting live

Not yet tested:

- ntfy (no topic set yet). Wi-Fi, mDNS, NTP and the GUI over TCP were checked on the home network.
- The open-lead path and AC/mains
- Negative input and over-range
- VBUS sense (the divider isn't fitted)

Accuracy against the supply's readback: gains 4-5 (up to ~30 V) read +0.75 to +1.1 % high with a
~+30 mV offset; gain 3 (32 V) was within 0.05 %. A per-range trim would remove the small step at
the range change.

## Files

| File | What |
|---|---|
| `OpenLeadDetect_Feather_PowerWatch.ino` | Firmware |
| `powerwatch_gui.py` | Host GUI (`pip install pyserial`, then `py powerwatch_gui.py`) |
| `arduino_secrets.example.h` | Template for the optional git-ignored `arduino_secrets.h` (default Wi-Fi) |

## Hardware change: VBUS sense

The PCB leaves the Feather's USB pin unconnected, so the monitor can't tell when it loses its
own power. To add that:

1. Add **100K from the Feather `USB` pin to `A5`**, and **100K from `A5` to `GND`**.
2. Set `VBUSPIN` to 8 and `VBUSDIV` to 2.0, then click Save.

Use **A5**. It is GPIO 8, which is on ADC1. A0–A4 are GPIO 18–14, which are on ADC2, and the
ESP32-S3 can't read ADC2 reliably while Wi-Fi is on. Without the divider, `VBUSPIN` stays at -1
and the USB alarm stays off.

## First-time setup

1. Flash the firmware:
   `arduino-cli compile -b esp32:esp32:adafruit_feather_esp32s3_tft --upload -p COMxx .`
   (The board defaults are fine: TinyUSB, CDC on boot, default partitions.)
2. Wi-Fi: either copy `arduino_secrets.example.h` to `arduino_secrets.h` (git-ignored; the same
   `SECRET_SSID`/`SECRET_PASS` file the other Wi-Fi sketches use) before flashing, which becomes the
   default network, or set it at runtime. A network saved in NVS always wins over the file, and any
   `!SAVE` stores the current values, so after one save, change Wi-Fi with `!SET`.
   To set it at runtime, open the GUI and pick the COM port. In **Settings → Network**, set `WIFISSID` and
   `WIFIPASS`. Set `TZ` too: `EST5EDT,M3.2.0,M11.1.0` for US Eastern, `CST6CDT,...`,
   `MST7MDT,...` or `PST8PDT,...` for the other US zones, or `UTC0`. Then click
   **Apply**, **Save**, and **Reconnect Wi-Fi**.
   With no SSID set, the board runs its own access point instead: `PowerWatch-xxxx`, password
   `powerwatch`, address `192.168.4.1:8080`. You can do this step over Wi-Fi that way too.
3. The screen header shows the board's IP address. In the GUI, type `IP:8080` or
   `<name>.local:8080` into the Port/IP box.
4. In **Settings → Notify**, set `NTFYTOPIC` (alerts) and `NTFYHBTOPIC` (heartbeat). On ntfy.sh,
   anyone who knows a topic can read and post to it, so make both long and random, e.g.
   `pw-7f3k9q2m-garage` and `pw-7f3k9q2m-garage-hb`. Subscribe to both in the ntfy phone app,
   then click **Send test notification** on the Status tab (it goes to both topics).
5. Set the alarm conditions (below), then click **Save**.

## Alarm conditions

| Key | Default | Meaning |
|---|---|---|
| `LOSTEN` / `LOSTMS` | on / 2000 | Supply at 0 V with the leads still connected. For a supply that cycles, set `LOSTMS` to its longest normal off time. |
| `OPENEN` / `OPENMS` | on / 5000 | A lead reads open, so the monitor can no longer see the supply. |
| `VLOW` / `VHIGH` | 0 (off) | Under- and overvoltage, in V DC or V RMS. `LIMMS` sets how long the limit must be crossed; `LIMHYST` sets the margin before the alarm clears. Over-range always counts as high and never as low. |
| `ONMAXS` | 0 (off) | The supply has stayed ON longer than this many seconds. Use it for supplies that are meant to cycle. |
| `USBEN` / `USBMS` | on / 2000 | The monitor lost its own USB power. Needs `VBUSPIN`. |
| `BATTLOW` | 20 % | The monitor's battery is low. |
| `BATTSTEPS` | 75,50,25 | One notification as the battery drops below each level (priority 3 at 75, 4 at 50, 5 at 25 and below). A level re-arms after the battery recharges 3 % above it. The first reading after boot only sets the starting point. Blank = off. |
| `RESTOREMS` | 1000 | A condition must be gone this long before its alarm clears. |
| `NTFYCLEAR` | on | Also notify when an alarm clears, e.g. "supply restored after 16m 39s". |
| `REMINDMIN` | 0 | Repeat an unacknowledged alarm every N minutes. **Acknowledge** (`!ACK`) stops the repeats. |
| `BOOTNTFY` | on | Notify when the monitor starts, which catches unexpected restarts. |
| `NTFYCMDS` | 20 | Seconds between checks of the topics for a "status?" message (0 = off). See below. |
| `NTFYHBTOPIC` / `HBMIN` | blank / 180 | Heartbeat topic and interval (minutes). See below. |

**Two topics:** every alert, clear, start-up and battery notification goes to `NTFYTOPIC` and a
copy goes to `NTFYHBTOPIC`. The heartbeat topic also gets a "*name*: alive" message every `HBMIN`
minutes (default 3 hours, counted from boot): "I'm alive." plus the same status as below. It is
priority 2 (silent) unless an alarm is active. So a quiet alerts topic means all is well, and a
missing heartbeat means the board, its Wi-Fi or its internet is down. Leave `NTFYHBTOPIC` blank
for no heartbeat; leave `NTFYTOPIC` blank to send everything to the heartbeat topic.

**Asking for status:** post `status?` to either topic (type it into the topic in the ntfy app).
The board polls both topics every `NTFYCMDS` seconds and replies on the topic you asked in, with a "*name*: status" notification:
the supply state, reading and how long it has been in that state, the leads (when not ON),
active alarms, monitor power and battery, uptime and Wi-Fi signal. `status`, `Status?` and
`status!` also work. Each request is answered once, and requests more than 15 minutes old (e.g.
sent while the board was offline) are ignored. Keep `NTFYCMDS` at 10 or more on ntfy.sh, which
rate-limits requests. `ntfypoll=` in `$STAT` is the last poll's HTTP code (200 = working).

**LOST clears only when the supply is back ON.** A lead falling off in the middle of an outage
does not count as "restored".

Each notification is stamped with the time of the event. If the internet is down, notifications
wait in a 24-message queue (12 alerts to two topics) and are sent late with their original times. When the queue is full,
the oldest message is dropped.

## How it measures

The measurement core comes from `OpenLeadDetect_Feather_Voltmeter`: the same ADS1015 gains,
autorange thresholds, `VSCALE` (-69.95) and bridge test, with closed when
|bridge reading| < `BRTHR` (1.50 V; the voltmeter used 1.42) and a 0–10 confidence counter.

What's new:

- **Windows.** Voltage is sampled in `WINMS` windows (default 100 ms, a whole number of cycles at
  both 50 and 60 Hz). The ADS1015 runs in continuous mode at 3300 SPS, about 327 samples per window.
- **Presence: DC on the mean, AC on the AC RMS.** The supply counts as present when |mean| >
  `ZEROV` (default 1.0 V) or AC-RMS > `ZEROVAC` (default 5.0 V). Mains pickup is spiky AC that
  averages to about 0, so the DC test ignores it, and the AC threshold sits well above it. Measured
  pickup: 0.6–0.9 V RMS on the leads from a USB adapter, 1.0–1.4 V with open leads, DC average
  < 0.1 V. A supply counts as AC when the AC-RMS exceeds half the |mean|. With `MODE 0`, limits
  use RMS for AC and |mean| for DC; `MODE 1` ignores AC entirely.
- **The range is chosen per window.** If a reading hits the ADC rail, that window is thrown away
  and the next one starts on the widest range.
- **Over-range (measured on 123 VAC, 2026-12-01).** The front end is linear only to about
  **±1.4 V at the ADC (about ±98 V at the leads with `VSCALE` -69.95)**. Past that, one polarity
  clips at +2.50 V and the other's gain *rises* (up to 1.26x) until it flattens at -2.96 V. On
  123.4 VAC (from the 120V monitor) it read **137.7 V RMS, 11.6 % high**. A sine fitted to the
  samples inside ±1.5 V gave 122.0–123.2 V, so `VSCALE` is right and the error is all
  overload. `CLAMPV` is therefore 1.40 (was 2.40). Over-range windows show the RMS marked `~`
  (screen) / "(over range)" (GUI), count as high and never as low.
  **For 120 VAC, raise the divider about 2.5x** (`VSCALE` around -175, recalibrate on DC). That
  puts 132 VAC high line (187 V peak) near 1.07 V at the ADC. The one-sided expansion suggests a
  polarity-dependent path (Q8's body diode via R24, or the D4/D5 rail clamps) worth checking at
  the same time. `!RAW[,gain]` dumps one window of raw counts to see the waveform.
- **Lead test: short pulses averaged over a line cycle.** Each test is the mean of `BRAVGN` (4)
  short bridge pulses on a fixed grid across one `LINEHZ` (60) cycle, so mains pickup cancels.
  Every pulse keeps the voltmeter's ~0.6 ms on-time and the same rest, and the first pulse of each
  batch is thrown away. A long continuous read does NOT work: holding the bridge on for 17 ms read
  a connected outlet as 0.10 against 1.35 for short pulses, because the load charges. Under
  pickup, the 4-pulse test has an SD of 0.03 against 0.16 for one pulse. `BRAVGN 1` = the
  voltmeter's single read with `BRRESTMS` rest.
- **State changes are debounced.** A new state must last `STATEWIN` windows before it is accepted.

## Measured performance (2026-12-01, `VSCALE` -69.95, unit on PC USB)

DG852 Pro CH1 (high-Z setting) on the leads; SPD4323X for DC accuracy; 120V monitor for mains.
Window = 100 ms.

| | Result |
|---|---|
| DC gain | +0.6 % (vs DG852, which is itself about ±1 %) / +0.75–1.1 % (vs SPD4323X readback) |
| DC offset | +0.04 V (closed leads at 0 V). `VOFFSET` -0.04 would remove it |
| DC precision | SD 5 mV per window at 0 V, 10–18 mV from 1 to 10 V |
| AC accuracy, 60 Hz | ±0.8 % from 0.5 to 7 V RMS. Below that, the 0.08 V RMS floor adds in quadrature (0.1 V reads 0.13) |
| AC precision | SD 3–6 mV per window |
| Bandwidth | flat ±0.5 % 5–200 Hz; -1.4 % 400 Hz; -11 % 1 kHz; -3 dB about 1.65 kHz (the ADS1015's own filter, with a null near 3.3 kHz). Above that, signals alias (5 kHz reads 53 %, 10 kHz 7 %). Below about 5 Hz a window holds only part of a cycle and reads as wandering DC |
| Linear range | about ±1.4 V at the ADC = ±98 V at the leads (see Over-range) |
| Noise floor, closed or open, PC USB | DC mean 0.04 V (max 0.065); AC 0.08 V RMS (max 0.09) |
| Noise floor, noisy USB adapter | AC 0.6–0.9 V RMS closed, 1.0–1.4 V RMS open; DC mean < 0.1 V |

**Lead test vs voltage on the leads** (4-pulse test; threshold `BRTHR` 1.50):
- **Closed:** 1.31–1.35 at 0 V (generator, PSU off, outlet).
- **Open:** 1.58 on the generator's cable, about 1.68 earlier on bare leads. Lead or cable capacitance pulls an open reading toward closed.
- **DC on the leads moves it by -0.18 per volt.** -1.0 V reads 1.50, so a **negative DC just below `ZEROV` reads as LEAD OPEN** (seen at -1.0 V with `ZEROV` 1.0). Positive DC moves it toward closed.
- **60 Hz AC up to 3 V RMS barely moves it:** 1.32–1.34, against single-pulse scatter of ±0.9.

**Lowest reliably detected levels.** These used temporary thresholds of `ZEROV` 0.3 / `ZEROVAC` 0.5 on PC USB, with 0 V always reading OFF:
- **DC:** +0.30 V and -0.40 V (the +0.04 offset makes it lopsided; about ±0.3 V with `VOFFSET` -0.04).
- **AC:** 0.55 V RMS.
- **Noisy adapter:** the AC limit rises to about 2–2.5 V RMS, which must clear the open-lead pickup of 1.4 V. DC is unaffected.
- **Recommended:** `ZEROV` 0.3 plus `VOFFSET` -0.04, which also closes the negative-DC "LEAD OPEN" gap (-0.3 V moves the bridge only to 1.38). Set `ZEROVAC` for the power source: 0.5 on clean USB, 2.5 on a noisy adapter, 5 is the safe default.

## Event log

There are 200 events in RAM. The newest 64 are saved to flash, at most every 5 minutes, or
30 seconds after an alarm or a USB loss. A supply that cycles all day therefore doesn't wear the
flash out. The log survives a reboot. The boot event records the reset reason: `brownout` or
`power-on` after an outage usually means the battery ran flat.

## Protocol

Commands start with `!` and data lines with `$`. Human-readable notes are sent alongside them.
The full list is in the sketch header.

The commands are `!STATUS`, `!STREAM`, `!LOG`, `!LOGCLR`, `!CFG`, `!SET,KEY,value` (everything
after the second comma is the value, so passwords and TZ strings may contain commas), `!SAVE`,
`!DEFAULTS`, `!WIFI`, `!NTFYTEST`, `!ACK`, `!BRIDGE` (test as configured, plus a single pulse and
the min/max pulse), `!RAW[,gain]` (one window of raw ADC counts) and `!REBOOT`.

Settings are stored one NVS key each, so a new setting in a later firmware loads its default, and
no migration code is needed.

## To check first on hardware

1. **Retuned 2026-12-01 for a noisy USB adapter.** The adapter couples about 0.6 V RMS of spiky
   noise onto the leads (peaks about 3 V, DC average under 0.06 V), and open leads pick up 1.0–1.4 V
   RMS. The old RMS rule with `ZEROV` 0.3 V read that as a live supply. Presence now uses the mean
   for DC and the AC RMS for AC (see "How it measures"). Under the same noise, single bridge pulses
   spread by about ±0.13 V: closed averages 1.32–1.35 and open about 1.68 (that open value was
   with single reads). `BRTHR` is now **1.50**, near the midpoint, instead of 1.42.
   **Re-check open leads with the 4-pulse test (`!BRIDGE`)**.
   On the quiet bench, closed leads (supply output off) read 1.05-1.34 V and average about 1.30 V, so the margin to 1.42 V is
   thin. Check what open leads read before trusting it. Use `!BRIDGE` and the
   Status tab with the leads open, shorted and on a powered-off supply. It is the voltmeter's
   threshold, but the per-test rest is now fixed rather than whatever the old loop happened to take.
2. `VSCALE`: check against a meter on a DC supply and on the outlet. Note whether the outlet
   reading shows over-range.
3. With the leads open and floating on the noisy adapter, confirm |mean| stays under `ZEROV` and
   the AC RMS under `ZEROVAC`, so that pickup doesn't read as a present supply.
4. VBUS sense: unplug USB and watch for the USB event and alarm. A0–A4 must not be used for it.
5. ntfy delivery from your network: send a test notification, then pull the router's WAN cable
   to check the queue holds the message and sends it once the connection is back.
