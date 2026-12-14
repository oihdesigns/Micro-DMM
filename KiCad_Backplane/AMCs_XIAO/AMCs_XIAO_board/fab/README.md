# AMCs_XIAO_board rev A — JLCPCB order files

Generated 2026-12-06 by `py -3 tools/make_jlc.py` (Backplane KiCad bp.13.5). At generation time the board had DRC 0/0/0 and parity 0, and the Backplane manufacturing review passed.

| File | Upload as |
|---|---|
| `AMCs_XIAO_board_gerbers.zip` | PCB: Gerbers (F.Cu, In1, In2, B.Cu, mask, paste, silk, Edge.Cuts) + PTH Excellon drill. There are no NPTH holes. |
| `AMCs_XIAO_board_bom_jlc.csv` | Assembly BOM, **SMD only** (34 lines). |
| `AMCs_XIAO_board_bom_jlc_tht.csv` | Use this one instead if JLC should also fit the 2.54 mm headers J2/J4/J5/J7/JP1–JP3. |
| `AMCs_XIAO_board_cpl_jlc.csv` | Placement (CPL), covers both BOMs. |
| `gerbers/` | The unzipped files, for viewing. |

## PCB options

- 4 layers, 1.6 mm, 124.4 × 47.1 mm. Any JLC 4-layer stackup is fine (no impedance control).
- Min track/space 0.2/0.2 mm, vias 0.6/0.3 mm, min hole 0.3 mm. These are all standard capabilities.
- Surface finish: ENIG is preferred for the 0.5 mm-pitch ADS1115s. Lead-free HASL also works.
- Mark on PCB: "Remove mark" if offered (costs extra), or leave it to JLC. There is free space near the board-name text.

## Assembly

- Top side only. Economic PCBA: all 38 LCSC parts qualify.
- **FB1–FB6 (C7038862, Würth 74269244182): only 22 in stock on 2026-12-06, which is enough for 3 boards.**
  - Order more, or pre-order the part through JLC's parts library.
  - Fallback is BLM15HD182SN1D (C76888), which has higher DCR.
- AMC3301DWER (C2869778): ~305 in stock.
- **Not assembled by JLC:**
  - The XIAO (U8) and its two 1×7 female sockets (PM254V-11-07-H85, C2832270), JP1 shunts, J1/J6 terminal blocks (DNP), and the DNP parts.
  - Solder jumpers JP4/JP5 come bridged in copper. JP6/JP7 come open.
- **Rotations:** the CPL applies the usual KiCad → JLC offsets from Fabrication-Toolkit's table.
  - SOT-23/-5/-6 and SOT-363: +180°.
  - TSSOP-10 and SOIC-16W: +270°.
  - SMA, JST-SH and passives: 0°.
  - THT header positions are moved from pin 1 to the body centre.
  - **Check pin 1 of U1–U7, Ui1, Uv1, Q1/Q2, D1 (cathode bar) and J3 in JLC's placement preview before paying.**
- **Safety:** H1/H2 are plated holes on the high-voltage side. Use nylon hardware there (see the main README §5).
