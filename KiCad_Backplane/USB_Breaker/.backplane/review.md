# Design review

issues · scope save · 2 must change, 2 should, 23 notes

## Must change

- **C6, C45, C46 (CL21A226MAQNNNE) is End of Life** (bom: C6, C45, C46) Source: mouser. Fix: Choose an active alternative.
- **U9 (INA228AIDGSR) is out of stock: 1 needed** (bom: U9) Checked 1797296745. Fix: Choose an alternative in stock (pcbparts jlc_find_alternatives) and update the MPN.

## Should

- **The fab's limits are not in the project's DRC rules** (fab: USB_Breaker.kicad_dru) DRC does not check the board against the fab: tracks, holes, rings and clearances the fab cannot make pass unseen. Fix: Call fab_profile with action "drc" (the Fab panel's Write): it writes the fab's section and keeps every rule of the project's own.
- **U4 (USB2512B-AEZG) is not recommended for new designs (Not Recommended for New Designs)** (bom: U4) Source: mouser. Fix: Choose an active alternative.

## Notes

- **Board setup minimum min_text_height is 0.8 mm, the fab's is 1.0 mm** (fab) Source: https://jlcpcb.com/capabilities/pcb-capabilities, read 2026-12-14. The fab's section in the DRC rules already checks it; raising the board setup's own minimum keeps it if the section is ever removed. Fix: The person applies it from the Fab panel (Apply); an agent names it, never changes the board setup itself.
- **Board setup minimum min_text_thickness is 0.08 mm, the fab's is 0.15 mm** (fab) Source: https://jlcpcb.com/capabilities/pcb-capabilities, read 2026-12-14. The fab's section in the DRC rules already checks it; raising the board setup's own minimum keeps it if the section is ever removed. Fix: The person applies it from the Fab panel (Apply); an agent names it, never changes the board setup itself.
- **No Gerber and drill files in mfg/ yet** (outputs) A buy thread exports them when it orders; nothing to check before. Fix: Export Gerbers and drill files into mfg/<date>/ (kicad-cli pcb export gerbers / drill).
- **D5, D15 (KT-0603G) is an extended part of the fab's stock** (bom: D5, D15) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **D10 (KT-0603B) is an extended part of the fab's stock** (bom: D10) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **J1 (TYPE-C-31-M-12) is an extended part of the fab's stock** (bom: J1) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **J2 (KF350-3.5-2P) is an extended part of the fab's stock** (bom: J2) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **J4 (87520-0010BLF) is an extended part of the fab's stock** (bom: J4) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **J5 (DB125-3.5-6P-GN-S) is an extended part of the fab's stock** (bom: J5) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **J6 (PZ254V-11-06P) is an extended part of the fab's stock** (bom: J6) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **J7 (PZ254V-11-08P) is an extended part of the fab's stock** (bom: J7) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **K1, K2, K3, K4 (TQ2SA-5V) is an extended part of the fab's stock** (bom: K1, K2, K3, K4) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **R42 (PCSR2512BR050M6) is an extended part of the fab's stock** (bom: R42) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U1, U7 (USBLC6-2SC6) is an extended part of the fab's stock** (bom: U1, U7) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U2 (TPS2116DRLR) is an extended part of the fab's stock** (bom: U2) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U3 (AP7361C-33E-13) is an extended part of the fab's stock** (bom: U3) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U4 (USB2512B-AEZG) is an extended part of the fab's stock** (bom: U4) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U5 (RP2040) is an extended part of the fab's stock** (bom: U5) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U6 (W25Q16JVUXIQ) is an extended part of the fab's stock** (bom: U6) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U8 (TPS25530DRVR-1) is an extended part of the fab's stock** (bom: U8) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **U9 (INA228AIDGSR) is an extended part of the fab's stock** (bom: U9) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **Y1 (X322524MOB4SI) is an extended part of the fab's stock** (bom: Y1) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).
- **Y2 (ABM8-272-T3) is an extended part of the fab's stock** (bom: Y2) The fab charges a loading fee per extended part. Fix: A basic or preferred equivalent saves the fee (pcbparts jlc_find_alternatives).

## Not checked

- Fab options and board size: the board has no fab file (<name>.fab.json) to check
- DRC and ERC: run beside the design (the Checks panel); a full review waits for them fresh
- Agent-judged checks (datasheets against footprints): on demand and before an order
