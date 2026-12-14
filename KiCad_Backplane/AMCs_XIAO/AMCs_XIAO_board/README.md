# AMCs_XIAO_board — isolated V + I instrumentation board with a socketed XIAO

Rev A, Dec 2026. Based on `DualAMCBoard_v2`. The isolated front end is unchanged: an AMC3330 measures voltage, an AMC3301 measures current, and two ADS1115s digitise them. This revision adds:

- a socketed Seeed XIAO,
- a proper power tree,
- **separately gated amplifiers**,
- I2C and UART breakouts, test points, and disconnect points.

| File | What |
|---|---|
| `AMCs_XIAO_board.kicad_pro/.kicad_sch` | Hierarchical schematic: root sheet + `analog.kicad_sch` (v2 front end) + `power.kicad_sch` + `mcu_io.kicad_sch`. **ERC: 0 violations.** |
| `AMCs_XIAO_board.kicad_pcb` | 4-layer board, 124.4 × 47.1 mm. Placed and **fully routed** (finished by hand 2026-12-05/06). **DRC: 0 errors, 0 warnings, 0 unconnected, schematic parity 0** (see §5). |
| `bom.csv` | BOM with design PN, MPN to order, LCSC number and 1-piece cost. |
| `build/AMCs_XIAO_board_schematic.pdf` | Schematic PDF. |
| `fab/` | JLCPCB order files: Gerber zip, JLC BOM, CPL (`tools/make_jlc.py`). See `fab/README.md`. |
| `tools/` | Generators. `design.py` holds the new parts, `build_sch.py` builds the schematic, `build_pcb.py` builds the placed board, `make_bom.py` builds the BOM, `silkfix.py` cleans the silkscreen on the routed board. `tools/src/` holds the frozen v2 sources. **Re-running `build_pcb.py` overwrites the board, including any routing.** |

Rebuild:

```
py -3 tools/build_sch.py
kicad-cli sch export netlist -o build/AMCs_XIAO_board.net AMCs_XIAO_board.kicad_sch
py -3 tools/build_pcb.py
kicad-cli sch export bom --fields "Reference,Value,Footprint,PN,Manufacturer,LCSC,QUANTITY,DNP" --labels "Refs,Value,Footprint,PN,Mfr,LCSC,Qty,DNP" --group-by "Value,Footprint,PN,DNP" -o build/bom_raw.csv AMCs_XIAO_board.kicad_sch
py -3 tools/make_bom.py
```

- The board was saved by Backplane KiCad **bp.13.5**. Older runtimes (bp.6) refuse to open it, so run DRC and exports with the bp.13.5 `kicad-cli`.
- The routed `.kicad_pcb` is now the master copy. Only the BOM steps are safe to re-run.

---

## 1. Power distribution

```
 USB-C on XIAO ──VBUS── XIAO pin 14 ─────────────┐   (XIAO ESP32-S3: pin 14 is VBUS itself, no diode on the module)
                                                 │
 J4.1 EXT_5V_IN ──►|── SS34 (D1) ────────────────┴──── 5V_SYS ── C33 10µ ‖ C34 100n ── TP1
                                                          │
          ┌───────────────── FB7 0R/FB ───────────────────┤
          │                                               └──── FB8 0R/FB ─────────────┐
   U3 TPS7A2033P (EN=IN)                                                  U4 TPS7A2033P (EN=IN)
          │ LDO_ADC                                                                     │ LDO_AMP
          │                    J4.3 EXT_3V3_IN ─ U5 LM66100 (ideal diode) ─ EXT_3V3     │
          │                                                     │                       │
          └──────► JP1 (2×3 shunt header) ◄─────────────────────┴──────────────────────┘
                    1-3  LDO_ADC → 3V3_ADC      2-4  LDO_AMP → 3V3_AMP        (default)
                    3-5  EXT     → 3V3_ADC      4-6  EXT     → 3V3_AMP        (no XIAO / external 3.3 V)
                         │                              │
         3V3_ADC ── TP2  │                    3V3_AMP ── TP3
           ├─ FB9  → VDD_ADC_V → U1 ADS1115 @0x48          ├─ U6 TPS22918 (ON = AMP_V_EN) → 3V3_AMP_V_SW ── TP4 ─ FB11 → VDD_AMC_V → Uv1 AMC3330
           ├─ FB10 → VDD_ADC_I → U2 ADS1115 @0x49          └─ U7 TPS22918 (ON = AMP_I_EN) → 3V3_AMP_I_SW ── TP5 ─ FB12 → VDD_AMC_I → Ui1 AMC3301
           └─ JP5 (SJ, bridged) → I2C_PU → 4.7 k SDA/SCL pull-ups

 XIAO pin 12  3V3_MCU (the XIAO's own regulator) ── TP9 ── only feeds the ALERT pull-ups, the MCU-side I2C pull-ups and the BSS138 gates
```

- **The regulator outputs are never paralleled.** JP1 joins each instrumentation rail to exactly one source.
  - Shunts go on 1-3 + 2-4, or on 3-5 + 4-6.
  - Never mix the two pairs (see §7.1).
- `3V3_MCU` is never tied to `3V3_ADC` or `3V3_AMP`. The only links between the XIAO's rail and the instrumentation rails are the BSS138 I2C isolator, the 1 kΩ series resistors and the open-drain DIAG/ALERT lines.
- Capacitors:
  - LDO outputs: 10 µF.
  - LDO inputs: 1 µF. TPS7A20 needs at least 1 µF on the input. 10 µF was deliberately not used because of the VBUS limit in §7.2.
  - Switched rails: 100 nF. TPS22918 recommends CL > CIN, but the AMCs carry their own 1 µF + 100 nF + 1 nF behind FB11/FB12.
  - Each ADS1115: 100 nF.
- `FB7`–`FB12` are 0 Ω links in 0603 ferrite-bead footprints. Fit BLM18PG121SN1D (C14709) on any branch that turns out noisy. They also serve as current-measurement break points.

### Power budget (5 V side, worst case from datasheets)

| Load | Max | Source |
|---|---|---|
| AMC3330 IDD | 43 mA | AMC3330 DS, 1 mA HLDO load |
| AMC3301 IDD | 42 mA | AMC3301 DS |
| 2 × ADS1115 | 0.4 mA | ADS1115 DS |
| 2 × TPS7A20 Iq | < 0.02 mA | |
| XIAO ESP32-S3 Wi-Fi TX peak | ~340 mA at 3.3 V ≈ 250 mA at 5 V | ESP32-S3 DS; module buck |
| **Total** | **≈ 340 mA peak at 5 V** | fits a 500 mA USB port |

- U4 dissipates (5 − 3.3) V × 85 mA ≈ 0.15 W. That is well inside SOT-23-5 limits and below its 300 mA current limit.
- An external 5 V supply should be rated at least 0.5 A.

## 2. Pin table (verified; changed from the brief)

| XIAO | Net | ESP32-S3 | RA4M1 | RP2040 | ESP32-C6 | Why here |
|---|---|---|---|---|---|---|
| D0 | DIAG_V (in, OD, 47 k pull-up to VDD_AMC_V) | GPIO1 | P014 (no IRQ) | GPIO26 | GPIO0 | Polled. Must not have an IRQ. |
| D1 | ALERT_V (in, 10 k to 3V3_MCU) | GPIO2 | P000 IRQ6 | GPIO27 | GPIO1 | Needs an interrupt on every MCU. |
| D2 | ALERT_I | GPIO3 (strap, see below) | P001 IRQ7 | GPIO28 | GPIO2 | Needs an interrupt. |
| D3 | TRIG (1 k series) | GPIO4 | P002 IRQ2 | GPIO29 | GPIO21 | Needs an interrupt. |
| D4 | SDA (via BSS138) | GPIO5 | P206 | GPIO6 | GPIO22 | Default `Wire` pins on every XIAO. |
| D5 | SCL (via BSS138) | GPIO6 | P100 | GPIO7 | GPIO23 | |
| D6 | UART_TX (1 k) | GPIO43 U0TXD | P302 | GPIO0 | GPIO16 | Default `Serial1`. |
| D7 | UART_RX (1 k) | GPIO44 U0RXD | P301 | GPIO1 | GPIO17 | |
| D8 | AMP_V_EN (1 k, 4.7 k pull-down) | GPIO7 | P111 | GPIO2 | GPIO19 | Not a strapping pin on any of the four. |
| D9 | AMP_I_EN (1 k, 4.7 k pull-down) | GPIO8 | P110 | GPIO4 | GPIO20 | |
| D10 | DIAG_I | GPIO9 | P109 (no IRQ) | GPIO3 | GPIO18 | Polled. |
| 3V3 | 3V3_MCU | | | | | |
| GND | GND | | | | | |
| 5V | 5V_SYS | | | | | |

**What changed from the brief, and why:**
- On the RA4M1, D0 (P014) and D10 (P109) have no external IRQ. So the two ALERT/RDY lines and TRIG, which need edge interrupts, moved to D1/D2/D3 (IRQ6, IRQ7, IRQ2).
- The DIAG lines are slow fault flags, so they moved to the non-IRQ pins.
- Sources: Seeed XIAO RA4M1 pin multiplexing and the NuttX XIAO RA4M1 board page.

**Per-MCU caveats:**
- **ESP32-S3, D2 = GPIO3:** this is a strapping pin (JTAG source select). It is ignored unless the `STRAP_JTAG_SEL` eFuse is burned, which is not the case on stock XIAOs. ALERT_I idles high through 10 k, which would be harmless anyway.
- **ESP32-S3, D6 = GPIO43 (U0TXD):** the ROM bootloader prints its boot log on D6 at every reset, whatever the firmware later does with the pin. Anything listening on J5 sees ~1 kB of 115200-baud text at reset.
- **ESP32-S3, D8 and D9:** may carry the default weak pull-up (~45 kΩ) during reset. Against the 4.7 kΩ pull-down through 1 kΩ, the EN pin then sits at ≤ 0.31 V, below the TPS22918's 0.5 V VIL. **Both amps stay off through reset and boot.**
- **RP2040 and ESP32-C6:** the GPIO numbers come from the Seeed wiki pinouts. Recheck them against the wiki of the exact module before writing firmware. None of the pins used is a strapping pin. On the C6, GPIO8, GPIO9 and GPIO15 are the straps.
- **All MCUs:** **never enable the internal pull-up on D0/D10 (DIAG)**. It would back-power a switched-off AMC through the DIAG pin's ESD diode (§7.1).

### Headers (3.3 V logic only; marked on the silkscreen)

| Header | Pins |
|---|---|
| **J4** PWR IN | 1 EXT_5V_IN · 2 GND · 3 EXT_3V3_IN · 4 GND |
| **J5** UART 3V3 | 1 TX (board → host) · 2 RX · 3 GND · 4 UART_VCC. JP7 solder jumper, open by default: 3V3_MCU or EXT_5V_IN. |
| **J7** MISC | 1 TRIG · 2 AMP_V_EN · 3 AMP_I_EN · 4 ALERT_V · 5 ALERT_I · 6 DIAG_V · 7 DIAG_I · 8 GND |
| **J3** Qwiic/STEMMA-QT | 1 GND · 2 I2C_VCC · 3 SDA · 4 SCL |
| **J2** (v2) | 1 I2C_VCC · 2 GND · 3 SCL · 4 SDA · 5 OutP_v · 6 OutN_v · 7 OutP_I · 8 OutN_I |

- I2C_VCC is selected by solder jumper JP6, open by default: 3V3_MCU or EXT_3V3_IN.
- **I2C_VCC is unpowered until JP6 is closed.**
- With no XIAO fitted, the board is an I2C peripheral:
  1. Feed 3.3 V into J4.3 and set JP1 to EXT.
  2. Drive the I2C bus from J3/J2.
  3. Drive AMP_x_EN from J7, or fit JP2/JP3.

## 3. Amplifier gating

- **Switches:** TPS22918 (U6, U7), one per AMC.
  - VIN: 3V3_AMP. ON: AMP_x_EN. CT: 1 nF. QOD: tied to VOUT.
  - Rise time at 3.3 V with CT = 1 nF: 1.7 ms. Turn-on time: 1.4 ms (DS table 6.6).
  - The QOD pin's quick output discharge pulls the switched rail to 0 V when the switch is off. **A disabled AMC is held discharged, not floating.**
- **Default OFF:** 4.7 kΩ pull-downs R20/R21. The MCU drives through 1 kΩ (R25/R26), so an external driver on J7 can override a high-Z MCU.
- **Manual override:** JP2/JP3 (1×2 headers) tie EN to 3V3_AMP (force ON). With the shunt fitted, an MCU driving low pushes 3.3 V / 1 kΩ = 3.3 mA into its pin. That is harmless, but don't fit a shunt and then expect firmware control.
- **Test points:** TP4 / TP5 on the switched rails.
- **ADCs stay powered:** 3V3_ADC never passes through a switch. While an amp is off, the ADCs, the I2C bus and ALERT/RDY keep working; the ADC simply reads its own input with the AMC outputs at 0 V.
- **Settling after enable:** the AMC needs its internal isolated DC/DC and modulator to start. Budget at least 1 ms (switch) + the AMC start-up time before trusting data. DIAG goes high, meaning OK, once the high side is up. The firmware should wait for DIAG = high and then discard the first ADC conversion.

## 4. ADC channels and I2C

**One ADC per AMC (no cross-wiring).**

| ADC | Address | Input | Pins | ADS1115 MUX[2:0] (config bits 14:12) |
|---|---|---|---|---|
| U1 | 0x48 | Uv1 AMC3330 (voltage) through R3/R4 100 Ω, C20 100 nF differential (C11/C21 to GND are DNP) | AIN0 = OutP_v, AIN1 = OutN_v | `000` (AIN0 − AIN1) |
| U2 | 0x49 | Ui1 AMC3301 (current) through R13/R14 100 Ω, C30 100 nF differential (C29/C31 to GND are DNP) | AIN2 = OutP_I, AIN3 = OutN_I | `011` (AIN2 − AIN3) |

- The unused inputs (U1 AIN2/AIN3, U2 AIN0/AIN1) are no-connect. Never select them; they float.
- Both pairs also go to J2.5–J2.8 and to TP18–TP21 for an external ADC or a scope.


- **Shared bus:**
  - U1 (V) is at **0x48**: its ADDR pin goes to GND through R10 (0 Ω).
  - U2 (I) is at **0x49**: its ADDR pin goes to VDD_ADC_I through R18 (0 Ω).
  - ADS1115 address table: GND = 0x48, VDD = 0x49, SDA = 0x4A, SCL = 0x4B.
- **Configurable addresses:** remove the default strap, then fit one DNP 0 Ω.

  | ADC | Default | Alternatives (DNP 0 Ω) |
  |---|---|---|
  | U1 (ADDR_V) | R10 → GND (0x48) | R32 → VDD (0x49), R33 → SDA (0x4A), R34 → SCL (0x4B) |
  | U2 (ADDR_I) | R18 → VDD (0x49) | R35 → GND (0x48), R36 → SDA (0x4A), R37 → SCL (0x4B) |
- **Pull-ups:** 4.7 kΩ (R8, R9) to 3V3_ADC through solder jumper JP5, bridged by default. Cut JP5 when another master or Qwiic device already pulls up the bus.
- **ALERT/RDY:** separate lines, ALERT_V → D1 and ALERT_I → D2, each through a 0 Ω (R7, R15) with 10 k to 3V3_MCU.
- **MCU isolation:** BSS138 bidirectional switches Q1/Q2.
  - Gate = 3V3_MCU through JP4 (bridged), with 100 k (R31) to GND.
  - With no XIAO, or an unpowered one, the gates sit at 0 V and the FETs are off. The XIAO's pins are then disconnected from the bus, so an external master on J3/J2 can neither back-power the XIAO through its pin ESD diodes nor be loaded by it.
  - Cut JP4 to disconnect a fitted XIAO permanently, for example when an external master owns the bus.
- **Contention:** I2C is open drain, so two masters cannot short each other. They can still corrupt transfers. Run only one master: either the XIAO firmware leaves the bus alone, or JP4 is cut.
- **Parasitic powering:** ADS1115 SDA/SCL/ADDR/ALERT are 5.5 V tolerant with no diode to VDD (ADS1115 DS abs-max). An unpowered ADC therefore does not load or get powered by the bus.

## 5. Placement and routing

**Current state of the board (2026-12-06):**
- Outline: 124.4 × 47.1 mm, 4 layers.
- The isolated v2 front end is kept exactly: same positions, same routing.
- **Fully routed.** The analog pairs, the stitching and most of the power were routed over IPC; the rest was finished by hand.
  - F.Cu: ~1.6 m of track. B.Cu: ~1.0 m. In2.Cu: 79 mm (ALERT_I, LDO_AMP, 3V3_AMP). 199 vias.
- **DRC (bp.13.5, zones refilled, schematic parity on): 0 errors, 0 warnings, 0 unconnected items, parity 0.**
- **ERC:** 0 errors. Opening the schematic in a newer runtime shows `lib_symbol_mismatch` warnings, because the library symbols are newer than the embedded copies. Harmless.

**Layer use as built:**

| Layer | Use |
|---|---|
| F.Cu | Signals, analog pairs, most power. |
| In1.Cu | GND_L2: solid plane, the reference for F.Cu. |
| In2.Cu | GND_L3 plane plus three short power/signal runs (ALERT_I, LDO_AMP, 3V3_AMP). The plane still fills as one piece. |
| B.Cu | GND_BOT pour plus signals. |

- **Next revision:** route signals and power on **In2** and keep **B.Cu** as near-solid GND. In JLC's 1.6 mm 4-layer stackup, In2 sits ~0.2 mm above B.Cu, so B.Cu is In2's natural reference plane. In1/F.Cu are the same tight pair on the other side.
- **Silkscreen:** every visible silk text is ≥ 0.8 mm high with a 0.15 mm stroke. Each header pin has a vertical label above it (J2, J7, J4, J5), with group titles above (I2C 3V3, AMC OUT, PWR IN, UART). The XIAO outline segments that crossed its pads or overhung the edge were moved to F.Fab, in both the board and `AMCs_XIAO.pretty`.
- **Test points:** TP18–TP21 (OutP_v, OutN_v, OutP_I, OutN_I) sit directly above J2.5–J2.8 at y = 118.0 mm.

**Placement:**
- XIAO at the right edge with the USB-C overhanging the edge.
- Headers along the bottom edge: J2, J7, J4, J5.
- Power column (LDOs, JP1, switches, LM66100) between the low-voltage side of the ADCs and the XIAO.
- The isolation barrier is at x = 144.5 mm.

**Routing rules (followed in this layout; keep them for any rework):**
1. **Isolation barrier:**
   - No copper on any layer between the AMC high-side and low-side pin rows.
   - The two high-side areas (HGND of Uv1 and of Ui1) are separate islands; never join them to each other or to GND.
   - The new GND planes (In1 = GND_L2, In2 = GND_L3, B.Cu = GND_BOT) start at the barrier line and only cover the low-voltage side.
   - Keep the barrier gap on In1/In2 as well as the outer layers.
2. **RF:**
   - An antenna keepout (no copper, all layers) covers the XIAO's far end and 4.5 mm beyond.
   - The ESP32-S3 XIAO uses a U.FL antenna; the C6 has an on-board ceramic antenna at that end.
   - Keep the analog parts and the AMC outputs away from the XIAO; route the 5 V/3V3_MCU feed along the bottom.
3. **Analog outputs:**
   - Route each OutP/OutN pair as a tight differential pair from the AMC to its 100 Ω filter (R3/R4 for V, R13/R14 for I) and on to its own ADS1115.
   - Keep them on F.Cu over the In1 GND plane and away from the I2C, UART and 5 V traces.
4. **Power traces:** 5V_SYS and the LDO inputs/outputs at ≥ 0.4 mm. LDO output capacitors within 2 mm of their pins.
5. **Ground returns:**
   - Via-stitch the GND pins of U3/U4/U6/U7/U5 directly into In1.
   - Return the XIAO's GND pin into In1 with ≥ 2 vias.
6. **Mounting holes:**
   - H1 and H2 are plated pad holes from v2, and both sit in the isolated area near the HV terminals. A metal standoff or screw there touches the HV side.
   - Use nylon hardware on H1/H2, or change them to NPTH.

## 6. Power-up, power-down and reset

**Power-up (USB or EXT 5 V):**
1. 5V_SYS rises. The XIAO boots at the same time from VBUS.
2. U3/U4 have EN tied to IN, so they start once VIN > UVLO, with built-in soft-start.
3. 3V3_ADC comes up and the ADS1115s power up in power-down/single-shot mode. They must be configured before converting.
4. 3V3_AMP comes up, but **U6/U7 are held off** by R20/R21 while the XIAO is in reset or boot and its GPIOs are high-Z.
5. Firmware brings D8/D9 high when it wants a channel. The switched rail ramps in about 1.7 ms. Wait for DIAG = high and throw away the first conversion.

**Power-down:**
- Removing 5 V collapses both LDOs. Their active discharge and the TPS22918's QOD pull every rail to 0 V, so nothing is left half-powered.
- Driving AMP_x_EN low drops only that AMC; the ADCs keep running.

**Reset:**
- The XIAO's reset (or ESP32-S3 boot mode) tri-states D8/D9, so **both amps switch off on every MCU reset**. The firmware must re-enable them after boot.
- JP2/JP3 override this for bench work.

**No XIAO, external 3.3 V:**
1. Set JP1 to the EXT pair.
2. Apply 3.3 V to J4.3. U5 passes it, with reverse-current blocking.
3. The amps stay off until J7.2/J7.3 are driven high (> 1.0 V VIH) or JP2/JP3 are fitted.

## 7. Backfeed, inrush, bus contention and noise

### 7.1 Backfeed and parasitic-powering paths checked

| Path | Result |
|---|---|
| EXT_5V → USB host (both connected) | D1 drops ~0.35 V, so VBUS normally wins and D1 is reverse-biased. **Limit:** an EXT supply more than ~0.35 V above the host's VBUS (e.g. 5.25 V EXT vs a 4.75 V port) will push current into the host. If that matters, replace D1 with an ideal diode (e.g. LM66100 on 5 V, or TPS2116 for priority muxing). |
| USB VBUS → J4 EXT input | Blocked by D1 (reverse leakage ≤ 0.5 mA at 40 V, much less at 5 V). |
| EXT_3V3 input reversed or backfed | U5 LM66100 blocks reverse current. |
| LDO output ↔ EXT_3V3 | Impossible: JP1 connects only one source per rail. **Mixing pairs** (ADC on EXT, AMP on LDO, or the reverse) is allowed electrically, but if the ADC rail is unpowered while an AMC is on, the AMC outputs (up to ~2.5 V) drive the ADS1115 input ESD diodes through the 100 Ω filter resistors. Always move both shunts together. |
| Switched-off AMC ← DIAG pull-up | R1/R2 go to the AMC's own switched VDD (TI: "pull-up supply 0..VDD"), so they never back-power it. **An MCU internal pull-up on D0/D10 would** (through the DIAG ESD diode); keep those pins plain inputs. |
| Switched-off AMC ← ADC inputs | The ADS1115 does not drive its inputs, so no path. |
| Unpowered XIAO ← I2C bus | BSS138 isolator is off (gate = 0 V). |
| Unpowered XIAO ← TRIG / UART / EN from headers | Through 1 kΩ series resistors into the pin ESD diodes: a 3.3 V signal injects ≤ ~2.6 mA. The XIAO's 3V3 rail may float up slightly but won't latch. Don't drive these from an external 5 V source. |
| Unpowered XIAO ← ALERT pull-ups | The pull-ups go to 3V3_MCU, which is unpowered too, so no path. |
| Unpowered ADS1115 ← I2C | 5.5 V-tolerant pins, no diode to VDD. |

### 7.2 Inrush

- **VBUS:** the board adds C33 10 µF + C34 0.1 µF + C37/C39 1 µF (LDO inputs) ≈ 12.1 µF, on top of the XIAO's own. That is slightly above USB 2.0's 10 µF attach guideline.
  - Hosts tolerate it in practice: it is a µs-scale pulse limited by cable and host resistance.
  - If a port trips, change C33 to 4.7 µF.
  - This is why the LDO input capacitors are 1 µF rather than the 10 µF in the brief.
- **LDOs:** built-in soft-start into 10 µF.
- **Switched rails:** set by CT = 1 nF. The ~1.2 µF behind each switch charging in 1.7 ms draws only a few mA. The AMC's internal DC/DC start-up current is the real load, and it is limited by the slow ramp.

### 7.3 Noise

- The ESP32 Wi-Fi bursts (~340 mA, ms-scale) appear on 5V_SYS.
- Both instrumentation rails come off their own LDOs (TPS7A20: 65 dB PSRR at 100 kHz), with an optional bead in front (FB7/FB8). 3V3_MCU is never used for analog.
- The AMCs' isolated DC/DC converters are the dominant EMI source. The v2 ferrites FB1–FB6 (Würth 74269244182, TI's recommended part) stay. Keep their placement as drawn.
- The AMC outputs go to J2 unbuffered. TI limits CLOAD to ≤ 500 pF without series resistance, so an external cable longer than ~30 cm needs series resistors at J2.

## 8. Changes found during the datasheet review

1. **Pin map changed** (§2): ALERTs and TRIG moved to IRQ-capable RA4M1 pins.
2. **LDO input capacitors are 1 µF, not 10 µF**, because of the VBUS capacitance limit. TPS7A20 needs only 1 µF minimum on the input.
3. **TPS22918 instead of a generic TPS229xx.**
   - 5.5 V max, 2 A, 52 mΩ, adjustable rise time (CT), quick output discharge (QOD), and 0.5 V VIL / 1.0 V VIH, so it is 3.3 V-logic compatible.
   - QOD is wired to VOUT for the internal discharge.
4. **The EXT 3.3 V input uses an LM66100 ideal diode**, not a plain jumper, so a reversed or backfeeding external supply is blocked.
5. **DIAG pull-ups go to each AMC's switched VDD**, not to 3V3_MCU. Otherwise a gated-off AMC would be powered through DIAG.
6. **The BSS138 I2C isolator was added.** The brief's "board must work with no XIAO" otherwise lets an external master power the XIAO through its SDA/SCL clamps.
7. **AMC parts:**
   - AMC3302 is no longer at LCSC.
   - AMC3301DWER has ~355 in stock; buy early.
   - The design's Uv1 is the automotive AMC3330QDWERQ1 ($14, ~18 in stock); the BOM orders the pin-identical AMC3330DWER ($5.42).
8. **v2 problems carried over unchanged** (not fixed here, so the v2 analog can be compared):
   - *Capacitor value/PN mismatch:* C11, C21, C29 and C31 are drawn as 10 nF, but their PN is a 100 nF part. They are DNP, so decide before fitting.
   - *Divider tolerance:* Rv3 (4.7 k, sets the V-channel divider ratio) was a 1% part in v2. The BOM orders 0.1% thin film to match Rv1/Rv2.
   - *R10:* now 0 Ω (it is U1's ADDR → GND strap).
9. **v2's ADC cross-wiring was removed** (rev A change): v2 fed both AMCs to both ADS1115s. R5/R6/R11/R12 and C23–C28 are deleted, so each ADC now sees only its own AMC (§4).
10. **The ESP32-S3 boot log appears on D6/UART_TX at reset** (see §2).
11. **No indicator LEDs were added.** The rails are observed at TP1–TP9 instead.

## 9. Bring-up procedure

1. **Bare board, unpowered.**
   - Measure 5V_SYS, 3V3_ADC, 3V3_AMP, both switched rails and EXT_3V3 to GND at TP1–TP6. All should read > 1 kΩ.
   - Measure each AMC HGND to GND and to the other HGND. All should read open (> 100 MΩ, if you have an insulation tester).
2. **First power, no XIAO, no AMC enable.**
   - Fit JP1 on 1-3 + 2-4.
   - Feed 5.0 V into J4.1 through a current-limited supply set to 100 mA.
   - Expect: idle current < 5 mA, TP1 ≈ 4.65 V, TP2/TP3 = 3.30 V ± 2%, TP4/TP5 ≈ 0 V.
3. **Gate test.**
   - Short J7.2 to 3V3 (or fit JP2). TP4 → 3.3 V, current rises by ~30 mA, and DIAG_V (TP16) goes high.
   - Remove it. TP4 drops to 0 V within a few ms.
   - Repeat for the I channel with J7.3/JP3, TP5 and TP17.
4. **I2C without the XIAO.**
   - Close JP6 → EXT_3V3_IN, or power a Qwiic host from its own 3.3 V.
   - Scan from J3. Expect 0x48 and 0x49.
   - Confirm that both answer with the amps off (ADCs are always powered).
5. **External-3.3 V mode.**
   - Move JP1 to 3-5 + 4-6. Remove the 5 V supply and feed 3.3 V into J4.3.
   - Repeat steps 3 and 4.
   - Then put JP1 back.
6. **Fit the XIAO** (ESP32-S3) in its sockets, USB only.
   - Check D8/D9 low during boot: TP4/TP5 must stay at 0 V through reset and while the boot button is held.
7. **Firmware smoke test:**
   1. I2C scan.
   2. Set D8 high, wait for DIAG_V = high, read ADC 0x48 with MUX = AIN0 − AIN1 and the inputs shorted (offset).
   3. Repeat with D9 for the I channel: ADC 0x49, MUX = AIN2 − AIN3.
   4. Set the ADS1115 comparator to RDY mode and confirm ALERT_V/ALERT_I edges on D1/D2.
8. **USB + EXT together:** confirm no reverse current into J4. With 5.0 V EXT and a normal USB port, the J4 current should be ~0.
9. **Isolation:** only after steps 1–8, and only with an appropriate HV setup and enclosure, apply the measurement inputs.

## Sources

- Seeed forum: [powering XIAO ESP32S3 from 5V with a diode](https://forum.seeedstudio.com/t/how-to-power-xiao-esp32s3-from-5v-vin-vbus-with-diode/281611); Seeed blog: [Schottky diode to prevent backfeeding](https://www.seeedstudio.com/blog/2025/11/24/designing-a-xiao-expansion-board-using-a-schottky-diode-to-prevent-power-backfeeding/); [XIAO ESP32S3 Sense V1.51 schematic](https://files.seeedstudio.com/wiki/SeeedStudio-XIAO-ESP32S3/new-res/202003753_XIAO%20ESP32S3%20Sense_V1.51_SCH_260611.pdf)
- [Seeed XIAO RA4M1 pin multiplexing](https://wiki.seeedstudio.com/xiao_ra4m1_pin_multiplexing/), [NuttX XIAO RA4M1 board docs](https://nuttx.apache.org/docs/latest/platforms/arm/ra4m1/boards/xiao-ra4m1/index.html), [ESP-IDF ESP32-S3 GPIO](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/gpio.html), Espressif ESP32-S3 datasheet
- TI datasheets: [AMC3330](https://www.ti.com/lit/gpn/AMC3330), AMC3301, ADS1115, TPS7A20, TPS22918, LM66100 (ti.com/lit/ds/symlink/…)
- LCSC prices and stock: JLCPCB catalogue snapshot 2026-12-05
