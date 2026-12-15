# USB_Breaker rev A — programmable USB disconnect, DUT power monitor, relay controller

Status (2026-12-14): **schematic complete (ERC 0, parity 0). PCB is 4 layers again (F.Cu signal / In1 solid GND /
In2 SYS_3V3 pour + short power and signal runs / B.Cu signal + GND pour), 1.6 mm stackup (7628 prepreg 0.21 mm,
1.065 mm core). DRC 0 errors; 6 connections still open (see "Open routing work").
Firmware compiles (Arduino-Pico 6.0.0). Not fabricated, nothing tested on hardware.**

Spec: `PCB Design Specification USB Breaker.md`.  Everything is generated from `tools/design.py`:

| file | what |
|---|---|
| `tools/design.py` | every part: value, footprint, nets, MPN, LCSC, notes (single source of truth) |
| `tools/make_lib.py` | `USB_Breaker.kicad_sym` (USB2512B, TQ2SA-5V, TPS25530-1) + `USB_Breaker.pretty` (TQ2SA land, split-pad Kelvin 2512, Amphenol 87520 USB-A) |
| `tools/gen_sch.py` | hierarchical schematic (9 sheets, spec section 26 split), `.kicad_pro`, `.kicad_dru` isolation rules |
| `tools/place.py` | manual placement of big parts + greedy auto-placer for passives (cached in `build/place_cache.json`) |
| `tools/isolation.py` | DUT-domain / K4-domain polygons, plane zones, hand-routed isolated tracks, silk |
| `tools/stitch.py` | GND / 3V3 plane vias next to every SMD plane pad |
| `tools/gen_pcb.py` | writes the board (**wipes routing** — after routing use `sync_fields.py` for value changes) |
| `tools/route.py` | SketchRoute over IPC (`kicad-cli api-server`, bp.6) with temporary domain keep-outs |
| `tools/make_bom.py` | `bom.csv` (costed) + `fab/USB_Breaker_BOM_JLC.csv` |
| `firmware/USB_Breaker/` | Arduino-Pico firmware |

Snapshots: `build/USB_Breaker.placed.kicad_pcb` (placed + isolated routing only), `build/USB_Breaker.routed3.kicad_pcb` (current).

---------------------------------------------------------------------------------------------------------------

## 1. Architecture

```
 USB-C (UFP, 5k1 Rd x2) --USBLC6--> USB2512B hub --port 1--> 27R --> RP2040 (CDC, BOOTSEL ROM)
                                                --port 2--> K3 (D+/D-, NC) --> USB-A DUT (isolated domain)
 HOST_VBUS --+
             +--TPS2116 (EXT priority)--> SYS_5V --> AP7361C --> SYS_3V3 (hub, RP2040, INA228, LEDs, J7)
 EXT_5V -----+  (J2, P-FET rev-pol, TVS)       |--> relay coils K1..K4, AUX1..4 (J6)
                                               +--> TPS25530-1 (ILIM, QOD) = DUT_VBUS_PROTECTED
                                                      --> 50 mR Kelvin shunt (INA228) = DUT_VBUS_SENSED
                                                      --> K2 NC --> DUT_VBUS_ISOLATED --> USB-A VBUS
 host GND ----------- K1 pole 1 NC ---------> DUT_GND_ISOLATED
 SHIELD_HOST -------- K1 pole 2 NC ---------> DUT_SHIELD_ISOLATED (USB-A shell)
 GND --- K2 pole 2 NC --- K2_FB (GP23, 10k pull-up)       position feedback, host domain only
 K4: 6 dry contacts --> J5 (NC1 COM1 NO1 NC2 COM2 NO2), floating
```

### Deviations from the spec / preferred parts (and why)

| item | spec | used | reason |
|---|---|---|---|
| port power switch | "protected USB port power switch" | **TPS25530DRVR-1** | adjustable ILIM + *quick output discharge*: K2 is always switched **dry** (switch off, output discharged to <0.6 V, then K2 moves, then soft-start). Avoids hot-switching the DUT's input capacitance on a 1 A signal relay. |
| relays | TQ2-5V | **TQ2SA-5V** (SMD SA terminals) | same relay, JLC can place it; 391 in stock. TQ2 coils are **polarised** (pin 1 = +). |
| 3.3 V regulator | LDO or switcher | AP7361C-33E (SOT-223) | worst-case 0.34 W (see power budget) — fine for SOT-223 on a 4-layer board; avoids switcher noise near the INA228. |
| power source selection | — | TPS2116 priority mux | EXT_5V wins when present (> ~4.3 V), else HOST_VBUS; blocks backfeed both ways; slew-limited output = inrush control. |
| relay position feedback | spare pole of K2 | NC contact to GND, COM to GP23 + 10k | 330 uA wetting current, well above the TQ minimum 10 uA / 10 mV. |

---------------------------------------------------------------------------------------------------------------

## 2. RP2040 GPIO assignment

| GPIO | net | function | GPIO | net | function |
|---|---|---|---|---|---|
| 0 | UART_TX | UART0 TX -> J7 | 15 | AUX2_DRV | AUX2 driver |
| 1 | UART_RX | UART0 RX <- J7 | 16 | AUX3_DRV | AUX3 driver |
| 2 | EXP_SDA | I2C1 SDA -> J7 (4.7k pull-up) | 17 | AUX4_DRV | AUX4 driver |
| 3 | EXP_SCL | I2C1 SCL -> J7 | 18 | BTN_USB | USB TOGGLE button (low = pressed) |
| 4 | INA_SDA | I2C0 SDA, INA228 only (2.2k) | 19 | BTN_RESET | DUT RESET button |
| 5 | INA_SCL | I2C0 SCL | 20 | BTN_AUX | AUX TOGGLE button |
| 6 | HUB_SDA | hub SMBus data / NON_REM1 strap | 21 | LED_CONN | USB CONNECTED LED (green) |
| 7 | HUB_SCL | hub SMBus clock / CFG_SEL0 strap | 22 | LED_ISO | USB ISOLATED LED (red) |
| 8 | HUB_RESET_N | hub reset (10k + 1 uF RC, also pulled by RUN via D4) | 23 | K2_FB | K2 pole-2 feedback (high = K2 moved) |
| 9 | INA_ALERT | INA228 ALERT (conversion ready / limits) | 24 | VBUS_INHIBIT | forces DUT port power off (Q6) |
| 10 | K1_DRV | K1 coil (high = GND+shield OPEN) | 25 | PORT_FAULT_N | TPS25530 FAULT (also hub OCS_N2) |
| 11 | K2_DRV | K2 coil (high = VBUS OPEN) | 26 / ADC0 | EXT_SENSE | EXT_5V / 2 (also gates the ILIM-raise FET) |
| 12 | K3_DRV | K3 coil (high = D+/D- OPEN) | 27 / ADC1 | EXP_GP27 | spare -> J7 |
| 13 | K4_DRV | K4 coil (high = battery NC OPEN) | 28 / ADC2 | EXP_GP28 | spare -> J7 |
| 14 | AUX1_DRV | AUX1 driver | 29 / ADC3 | HUB_SMB_PU | feeds the hub SMBus pull-ups (0 V = straps low) |

All relay / AUX gates: 100R series + 10k pull-down, so every coil is off through reset, boot and blank flash.

---------------------------------------------------------------------------------------------------------------

## 3. Power budget (SYS_5V)

| load | typ | max | note |
|---|---|---|---|
| USB2512B (2 ports, HS) | 60 mA | 75 mA | datasheet supply current 60 mA |
| RP2040 + W25Q16 | 25 mA | 50 mA | 125 MHz + USB; flash write peaks |
| INA228 | 0.6 mA | 1 mA | |
| LEDs (POWER, HUB, CONN/ISO) | 4 mA | 6 mA | ~1.3 mA each |
| pull-ups, dividers | 1 mA | 2 mA | VBUS_DET 25 uA from HOST_VBUS, EXT_SENSE 0.25 mA from EXT |
| J7 3.3 V for expansion | 0 | 100 mA | allowance |
| **SYS_3V3 total** | **~90 mA** | **~235 mA** | LDO drop 1.7 V: 0.15 W typ / 0.40 W max -> ~+24 C on SOT-223 |
| relay coils K1..K4 | 0 | 4 x 28.1 mA = 112 mA | 5 V / 178 R; NC relays: **0 mA while the DUT is connected** |
| AUX LED across K4 | 0 | 1.5 mA | |
| external relays AUX1..4 (J6) | 0 | 4 x 100 mA | see limits below |
| DUT (TPS25530-1 limit) | — | 0.475-0.565 A host-powered / 1.2-1.375 A with EXT | R36 49.9k; R37 33k switched in by Q5 when EXT_5V is present |

**Host-powered (USB 2.0 port, 500 mA):** controller ~90 mA typ (all relays at rest, DUT connected) leaves
~400 mA; with the DUT isolated (3 coils = 84 mA) the controller is ~175 mA.  A DUT drawing > ~350 mA plus
any AUX relay load can exceed a strict 500 mA port.  **Do not treat the 0.5 A current limit as a compliant
500 mA downstream allocation** — it is short-circuit protection.  The hub in its default strap mode reports
itself self-powered (see section 5); select `HUB SMBUS_*` in firmware to have it report bus-powered honestly.

**AUX outputs:** 100 mA per channel electrically (AO3400A, 1N4148W flyback, 2.54 mm header).  Aggregate:
**<= 200 mA from a USB host**, <= 400 mA with EXT 5 V.  Only coils powered from J6 pin 1 (SYS_5V); the
flyback diodes return to SYS_5V, so externally-powered higher-voltage coils are **not** supported.

**EXT 5 V:** regulated 4.75-5.25 V, 2 A recommended.  Q1 blocks reverse polarity, D2 clamps surges, the TPS2116
prevents any path back into HOST_VBUS.  Q5 raises the DUT current limit only while EXT is present.

---------------------------------------------------------------------------------------------------------------

## 4. Current-measurement error budget (50 mR, INA228)

| term | size | after ZERO / CAL GAIN |
|---|---|---|
| quantisation | 1.5625 uA (40.96 mV range), 6.25 uA (163.84 mV range) | — |
| INA228 offset | +-1 uV max = +-20 uA | nulled by ZERO (K2 open, port powered) |
| INA228 offset drift | 10 nV/C = 0.2 uA/C | residual |
| VBUS pin load (Z ~1 Mohm, on the load side of the shunt) | ~5 uA, varies 0.25 uA over 5.0-5.25 V | nulled by ZERO |
| IN+/IN- bias | 2.5 nA | negligible |
| INA228 gain error | 0.05 % max (DS) | CAL GAIN against a reference current |
| shunt tolerance | 0.1 % | CAL GAIN |
| shunt TCR + self heating | 15 ppm/K; 12.5 mW at 0.5 A (~1 K), 85 mW at 1.3 A (~6 K) -> <= 0.01 % | residual |
| Kelvin land | split pads, sense taken at the terminal end; terminal metal is part of the 0.1 % | CAL GAIN |
| thermal EMF (Cu / solder / shunt) | ~1-3 uV with gradients = 20-60 uA | keep the shunt away from the LDO / relay coils; ZERO after warm-up |
| noise (1052 us x 16, 40.96 mV range) | single-digit uA rms (estimate) | averaging |

Expected after ZERO + CAL GAIN: **~0.1 % of reading + ~2-5 uA**.  Targets (0.5 %, 10-100 uA resolution) are
met on paper; **none of this is measured yet**.

Acquisition rates (firmware): precision ~10 SPS (1052 us x 16 avg, I+V+T), logging 100-500 SPS (`STREAM`),
transient `CAPTURE` up to 5 kSPS **current-only** at 400 kHz I2C (each VSHUNT read ~140 us).  Current+voltage
tops out near 3.5 kSPS at 400 kHz (the INA228 is only specified to 400 kHz fast mode / 2.94 MHz HS mode; the
RP2040 I2C cannot do HS mode).  CAPTURE is timer-paced at the ADC conversion period and reports `MISSED=`.
RAM: 12-byte samples, 10240-sample buffer = 120 KB (130 KB total globals of 256 KB).

---------------------------------------------------------------------------------------------------------------

## 5. USB hub configuration and port power

* **Default (no MCU involvement):** CFG_SEL[1:0] = 00 by 100k pull-downs (R14 on SCL/CFG_SEL0, R16 on
  HS_IND/CFG_SEL1), NON_REM[1:0] = 01 (R15 low on SDA, R17 10k high on SUSP_IND) -> port 1 (RP2040) non-removable,
  hub reports a compound device, individual port power + over-current, **self-powered**, HS capable.  A blank
  RP2040 cannot disturb this: its GPIO reset state is pulled-down, and the SMBus pull-ups R19/R20 are fed from
  GP29, so they are also at 0 V.  RESET_N: 10k + 1 uF power-on delay; the RESET button also resets the hub
  (D4), so BOOTSEL recovery always starts from the strap configuration.  -> **BOOTSEL works with blank flash.**
* **High-speed prevention:** the USB2512B *can* disable HS (CONFIG_BYTE_1 bit 5 HS_DISABLE) but only through
  SMBus or EEPROM, not straps.  Firmware option `HUB SMBUS_FS` (or `SMBUS_HS`): at boot, GP29 high (pull-ups
  on -> CFG_SEL0 = 1 -> SMBus mode), pulse RESET_N, write registers 0x00-0x10 (CFG1 with HS_DISABLE and
  SELF/BUS power chosen from EXT presence, NRD = port 1), then USB_ATTACH.  Done once per power cycle (watchdog
  scratch register), so a watchdog reboot does not drop the DUT's USB link.  No circular dependency: the hub only
  waits for the MCU if the MCU itself asked for SMBus mode in that power cycle.
* **Port 2 power:** hub PRTPWR2 -> 1k -> TPS25530 EN (100k pull-down).  GP24 (VBUS_INHIBIT, Q6) can force it
  off — used by the relay sequencer so K2 always switches with no voltage across it.  FAULT -> hub OCS_N2 and
  GP25.  TPS25530-1 latches off on over-current; the hub (or a VBUS_INHIBIT pulse) re-enables it.
* Note on HS through relays: an FS-only DUT (most MCU boards) makes the hub run port 2 at 12 Mbps through its
  transaction translator, so the relay path only ever carries FS.  HS DUTs will try 480 Mbps through ~10 mm of
  relay contact + split routing — **untested; use `HUB SMBUS_FS` if HS is unreliable.**

## 6. Isolation boundary

Domains (separate nets, separate copper on every layer; DRC rule `dut_domain_to_host` = 0.8 mm min):
* **DUT domain** — DUT_GND/VBUS/DP/DM/SHIELD_ISOLATED: USB-A J4, USBLC6 U7 (referenced to DUT GND only),
  C41, R34/C42 (DNP shield-GND options), TP11/TP12, and their tracks.  Layout: a "comb" — block right of the
  relay column + strip above K1 + the two channels between the relays + one peninsula to each NC pad.  Own
  DUT_GND_ISOLATED plane on In1 and B.Cu; host planes pulled back 1.0 mm; In2 (SYS_3V3) has nothing there.
* **K4 floating domain** — 6 contact nets to J5; pole 1 on F.Cu below K4, pole 2 dives to B.Cu under the relay
  body; no copper pour on any layer within 1 mm.
* Host nets reach the relays **only from under the relay bodies** (COM and coil pins); the NC pins are reached
  only from outside.  The NC pad sits between the coil pad and the COM pad (TQ pinout) — 1.54 mm pad gaps.
* Mounting holes are NPTH; ESD, test points, LEDs, voltage sensing are on their own domain side.  The INA228
  senses only upstream of K2.  No capacitor or resistor bridges the boundary.
* **NC relays reconnect the DUT whenever the coils lose power** (MCU reset, flash, USB suspend handling, power
  loss).  This is intentional per the spec.  This is functional low-voltage isolation, **not safety isolation**.

---------------------------------------------------------------------------------------------------------------

## 7. Serial protocol (USB CDC, 115200 nominal)

One command per line, case-insensitive, optional leading `!`.  Replies `$OK,<CMD>[,..]` or `$ERR,<CMD>,<reason>`;
data `$<NAME>,...`; asynchronous `$EVT,...`; human notes start with `#`.

| command | action |
|---|---|
| `ID?` / `VERSION?` / `STATUS` / `HELP` | unique ID / firmware version / commanded states + K2 feedback + power / list |
| `CONNECT` / `DISCONNECT` / `TOGGLE` | staged sequences (settle `SETTLE ms`, default 15 ms) |
| `ISOLATE ms` | full disconnect for ms, reconnect, `$EVT,ISOLATE_DONE` |
| `RESET ms` | VBUS + data off for ms (GND kept), `$EVT,RESET_DONE` |
| `POWERONLY` | GND + VBUS connected, data open |
| `BAT CONNECT` / `BAT DISCONNECT` / `BAT RESET ms` | K4 off / on / timed |
| `HARDRESET ms` | USB isolated and K4 energised for ms, then previous states restored |
| `K1..K4 ON|OFF` | raw coil control (ON = energised = USB contacts OPEN) |
| `AUX1..4 ON|OFF|PULSE ms` | external drivers |
| `READ I|V|P|TEMP`, `ENERGY?`, `CHARGE?`, `ACCUM RESET` | INA228 values (I uses ZERO/CAL) |
| `ZERO [FORCE]` | zero-current offset (requires K2 open), `CAL GAIN <amps>`, `RANGE 40|164`, `AVG n`, `CT code` |
| `STREAM sps [I|IV]` / `STOP` | `$S,t_ms,amps[,volts]` lines, 1-2000 SPS |
| `CAPTURE sps seconds [I|IV]`, `DUMP CSV|BIN` | RAM capture, `$EVT,CAPTURE_DONE,n,MISSED=..` |
| `TRIGGER CONNECT|DISCONNECT|NONE` | auto-capture (5 kSPS, 2 s, current) on the next relay transition |
| `HUB STRAP|SMBUS_HS|SMBUS_FS`, `ALLOW UNCONFIGURED 0|1`, `SAVE`, `DEFAULTS` | settings (flash, CRC32) |

Events: `BOOT` (reset cause), `RELAY`, `BUTTON`, `CONNECTED`, `ISOLATED`, `*_DONE`, `CAPTURE_DONE`,
`FAULT,PORT_OVERCURRENT_OR_REVERSE`, `REFUSED,Kn,POWER`, `WARN,VBUS_NOT_DISCHARGED`.
Coils are refused until USB is configured (or EXT 5 V is present, or `ALLOW UNCONFIGURED 1`); on host suspend
the firmware releases all coils.  Buttons: USB short = toggle, long = isolate; DUT RESET short = 2 s, long =
5 s; AUX short = toggle K4, long = 2 s battery interruption.

---------------------------------------------------------------------------------------------------------------

## 8. Bring-up (assembled board)

1. Before power: ohmmeter J4 shell / pins to host GND — expect continuity on pin 4 and shell (NC relays), none on
   pins 1-3 to GND.  J5: NC1-COM1 and NC2-COM2 short, NO open, nothing to GND.
2. Bench supply 5.0 V, 200 mA limit into J2 (EXT).  Expect ~30-60 mA, TP4 = 3.30 V, POWER LED on.
3. USB-C to a PC.  Hub enumerates (HUB LED on); an RP2 Boot drive appears if the flash is blank.  Try both
   plug orientations and a USB-A-to-C cable.
4. Flash `build/fw/USB_Breaker.ino.uf2` (or BOOTSEL + RESET).  CDC port appears; `STATUS`, `READ V` (~5 V).
5. `DISCONNECT`: CONN off, ISO on, `STATUS` K2FB=1.  Re-check step 1 with the relays open: J4 pins and shell
   must now be open to host GND/VBUS (> 100 Mohm at low voltage).  `CONNECT`.
6. Plug a known DUT, check it enumerates; `ISOLATE 2000`; check `$EVT` sequence.
7. Load 100 mA resistor on the DUT port: `READ I`, `ZERO` (with `DISCONNECT`), `CAL GAIN 0.100` against a DMM.

## 9. Acceptance test plan (summary of spec section 25)

USB: both cable types, both orientations, hub + CDC enumeration, BOOTSEL through the hub with blank flash, DUT
enumeration, 1000x `ISOLATE 500` cycles (count re-enumerations), FS bulk transfer error rate, HS only if
`SMBUS_HS` is used and tested, suspend/resume, host + MCU reset recovery.
Isolation: with all relays open — DUT GND vs host GND, shell vs host GND/shell, VBUS/D+/D- open (low-voltage
megohm / leakage at <= 50 V), NC reconnection on RESET button / power loss.
Power: idle and all-relays-on current, 0.5 A / 1.3 A current limits into a load, short-circuit latch + recovery,
EXT operation, no backfeed into HOST_VBUS (host unplugged, EXT on: measure USB-C VBUS), inrush on hot-plug,
LDO / relay / shunt temperatures, AUX load combinations.
Current: 0, 100 uA, 1, 10, 50, 100, 250, 500 mA (1 A with EXT): zero offset, repeatability, gain, noise, drift,
burden; check that coil current is not in the reading (energise K4 / AUX while measuring); sustained STREAM and
CAPTURE rates with `MISSED=0`.
Aux/GPIO: J5 terminal mapping, K4 contacts open to everything, manual + serial control, AUX1-4 into real
relays, flyback (scope the drain), default states at power-up, UART + I2C on J7.

## 10. Cost (5 boards, estimate)

Parts: **$28.41/board** at LCSC 1-piece prices (`bom.csv`, excl. DNP).  JLC 4-layer 85 x 60 mm PCB x5 ~$30-45;
assembly: ~25 extended parts x $3 loading fee + setup + THT (J2, J4, J5, J6, J7) ~ $110 per order.
**~$55-65 per board for 5** — above the $30-40 target, driven by the INA228 ($6.3), USB2512B ($3), four relays
($7.2), TPS25530 ($1.4) and the per-order extended-part fees (which fall to ~$35-40/board at 20 units).

## 11. Unresolved risks

1. **INA228 is out of stock** at LCSC and DigiKey (2026-12-13).  INA226 / INA238 share the pinout; firmware
   register scaling would change.
2. **Routing incomplete** (6 open connections at the RP2040 fan-out, section 12).
3. USB2512B is NRND with ~45-83 pieces per LCSC code; TPS25530DRVR-1 only 250 in stock.
4. HS (480 Mbps) through the relay path is unverified; impedance across the relay contacts and the split D+/D-
   (pins 2/3 vs 8/9 are 9.6 mm apart) is uncontrolled.
5. Host-powered budget can exceed 500 mA with a heavy DUT + AUX loads (section 3).
6. Board size 85 x 60 mm (spec ~70 x 50) — needed for four 14 x 9 mm relays plus terminals.
7. USB suspend current is not met (hub + MCU + LDO >> 2.5 mA).
8. Footprints for TQ2SA, USB-A 87520 and the split-pad shunt were drawn from the datasheets but not yet
   checked against parts in hand.
9. JLC CPL rotations not verified.

## 12. Open routing work

2026-12-14: the board went 6 -> 4 layers.  The In2/In3 routing was removed, the 3V3 plane moved In4 -> In2, the
stackup was rewritten for the fab's 1.6 mm 4-layer build and the nets were rerouted with `kicad_edit route`.  A rule
area (`In1_GND_plane_no_tracks`) keeps tracks off In1.  The 6-layer state is kept in
`build/USB_Breaker.6layer_9open_20261214.kicad_pcb`.

Rules changed in `USB_Breaker.kicad_dru` (re-running `gen_sch.py` would overwrite them - port the change there first):
`host_to_dut_domain` / `dut_vs_k4` mirror the existing one-directional rules (the router only honours a rule in the
A->B order it is written); `k4_contacts_between_poles` / `k4_vs_dut` now apply only to the K4 contact nets (Isolated
class), not to the host-side K4_COIL / K4_GATE / K4_DRV.

`build/drc.json`: **0 errors, 6 unconnected**, all at the RP2040 (U5), whose pins are boxed in on both outer layers:
QSPI_SD3 (U5.51 -> U6.7), SWCLK (U5.24 -> TP8), HUB_RESET_N (U5.11), EXP_SDA (U5.4), EXP_GP27 / EXP_GP28 (U5.39/40
-> J7).  QSPI_SCLK and SD3 trade places whichever is routed first.  Recommended: move U6 (flash) right against U5's
QSPI pins (51-56) as in the RP2040 reference layout, then rip up and reroute the U5 fan-out; consider swapping
GP27/GP28 to GPIOs on the J7 side if their ADC function is not needed.  Do **not** re-run `gen_pcb.py` (it wipes
routing).
