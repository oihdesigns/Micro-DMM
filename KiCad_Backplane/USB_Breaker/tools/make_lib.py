"""Build USB_Breaker.kicad_sym and USB_Breaker.pretty (parts the stock KiCad 10 libraries lack).

Symbols
  USB2512B        Microchip 2-port hub, QFN-36. Pin map verified against DS00001692C fig 3-1 / table 3-1 and the
                  LCSC (C633333) EasyEDA symbol.
  TQ2SA-5V        Panasonic TQ2 single-side-stable DPDT (polarised coil!). Pin functions from the TQ datasheet
                  "Schematic (Top view)": coil 1(+) / 10(-); pole 1 COM 3, NC 2, NO 4; pole 2 COM 8, NC 9, NO 7;
                  pins 5 / 6 are not connected in the single-side-stable type.
  TPS25530-1_DRV  TI TPS25530DRVR-1 (WSON-6 + pad): 1 OUT, 2 ILIM, 3 FAULT#, 4 EN, 5 GND, 6 IN, 7 pad (GND).
Footprints
  Relay_DPDT_Panasonic_TQ2SA    TQ "Suggested mounting pad" SA type: 1.0 x 2.94 mm pads, 2.54 mm pitch,
                                9.56 mm row spacing (centres +/-4.78).
  R_2512_Kelvin_SplitPad        2512 land (KiCad R_2512_6332Metric) with each pad split into a force pad and a
                                small sense pad (0.2 mm gap), bridged only by the resistor terminal.
  USB_A_Amphenol_87520-0010BLF  Amphenol 87520 "recommended type 1" layout: 4 x 0.92 mm pins (2.5/2/2.5 mm),
                                2 x 2.30 mm shell holes 13.14 mm apart, 2.71 mm in front of the pin row; front face
                                10.3 mm in front of the shell holes.  Board edge goes at y = +12.0 (1 mm overhang).
"""
import os
import uuid
import sexp
from sexp import Q

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.abspath(os.path.join(HERE, '..'))
SYM_OUT = os.path.join(PRJ, 'USB_Breaker.kicad_sym')
FP_DIR = os.path.join(PRJ, 'USB_Breaker.pretty')
F = ['effects', ['font', ['size', 1.27, 1.27]]]
FH = ['effects', ['font', ['size', 1.27, 1.27]], ['hide', 'yes']]
NS = uuid.UUID('9a3c1e57-2d4b-4f80-b1e2-7c5d3a9f0b16')
G = 2.54


def prop(k, v, x=0, y=0, hide=False):
    return ['property', Q(k), Q(v), ['at', x, y, 0], FH if hide else F]


def pin(etype, num, name, x, y, ang, length=2.54, hide=False):
    p = ['pin', etype, 'line', ['at', x, y, ang], ['length', length]]
    if hide:
        p.append(['hide', 'yes'])
    return p + [['name', Q(name), F], ['number', Q(num), F]]


def symbol(name, ref, value, fp, ds, desc, box, pins, kw='', graphics=None):
    x0, y0, x1, y1 = box
    s = ['symbol', Q(name), ['exclude_from_sim', 'no'], ['in_bom', 'yes'], ['on_board', 'yes'],
         prop('Reference', ref, x0, y0 + 1.27), prop('Value', value, x0, y1 - 1.27),
         prop('Footprint', fp, 0, y1 - 3.81, True), prop('Datasheet', ds, 0, 0, True),
         prop('Description', desc, 0, 0, True)]
    if kw:
        s.append(prop('ki_keywords', kw, 0, 0, True))
    g = [['rectangle', ['start', x0, y0], ['end', x1, y1], ['stroke', ['width', 0.254], ['type', 'default']],
          ['fill', ['type', 'background']]]] + (graphics or [])
    s.append(['symbol', Q(name + '_0_1')] + g)
    s.append(['symbol', Q(name + '_1_1')] + pins)
    return s


def column(x, y0, ang, items):
    """items: (etype, num, name) or None (gap); returns pins stacked downward from y0 on a 2.54 grid."""
    out = []
    y = y0
    for it in items:
        if it:
            out.append(pin(it[0], it[1], it[2], x, y, ang))
        y -= G
    return out


# ------------------------------------------------------------------------------------------------ USB2512B
L = -17.78
Rx = 17.78
left = [('power_in', '15', 'VDD33'), ('power_in', '23', 'VDD33'), ('power_in', '5', 'VDDA33'),
        ('power_in', '10', 'VDDA33'), ('power_in', '29', 'VDDA33'), ('power_in', '36', 'VDDA33'), None,
        ('passive', '14', 'CRFILT'), ('passive', '34', 'PLLFILT'), ('passive', '35', 'RBIAS'), None,
        ('input', '33', 'XTALIN/CLKIN'), ('output', '32', 'XTALOUT'), None,
        ('bidirectional', '31', 'USBDP_UP'), ('bidirectional', '30', 'USBDM_UP'), ('input', '27', 'VBUS_DET'),
        ('input', '26', 'RESET_N')]
right = [('bidirectional', '2', 'USBDP_DN1/PRT_DIS_P1'), ('bidirectional', '1', 'USBDM_DN1/PRT_DIS_M1'),
         ('bidirectional', '4', 'USBDP_DN2/PRT_DIS_P2'), ('bidirectional', '3', 'USBDM_DN2/PRT_DIS_M2'), None,
         ('output', '12', 'PRTPWR1/BC_EN1'), ('input', '13', 'OCS_N1'), ('output', '16', 'PRTPWR2/BC_EN2'),
         ('input', '17', 'OCS_N2'), None,
         ('bidirectional', '22', 'SDA/SMBDATA/NON_REM1'), ('bidirectional', '24', 'SCL/SMBCLK/CFG_SEL0'),
         ('bidirectional', '25', 'HS_IND/CFG_SEL1'), ('bidirectional', '28', 'SUSP_IND/LOCAL_PWR/NON_REM0'), None,
         ('input', '11', 'TEST')]
pins = column(L - G, 21.59, 0, left) + column(Rx + G, 21.59, 180, right)
pins.append(pin('power_in', '37', 'VSS (EP)', 0, -27.94, 90))
for i, n in enumerate(('6', '7', '8', '9', '18', '19', '20', '21')):
    pins.append(pin('no_connect', n, 'NC', -8.89 + i * G, 25.4, 270, hide=True))
hub = symbol('USB2512B', 'U', 'USB2512B', 'Package_DFN_QFN:QFN-36-1EP_6x6mm_P0.5mm_EP3.7x3.7mm_ThermalVias',
             'https://www.microchip.com/en-us/product/USB2512B',
             'Microchip USB2512B 2-port USB 2.0 hub controller, QFN-36 6x6, exposed pad = VSS',
             (L, 22.86, Rx, -25.4), pins, 'USB hub 2 port')

# ------------------------------------------------------------------------------------------------ TQ2SA-5V
rg = []
# coil box + contact arms (decoration)
rg.append(['rectangle', ['start', -6.35, 2.54], ['end', -3.81, -2.54], ['stroke', ['width', 0.254], ['type', 'default']],
           ['fill', ['type', 'none']]])
rg.append(['polyline', ['pts', ['xy', -5.08, 5.08], ['xy', -5.08, 2.54]], ['stroke', ['width', 0], ['type', 'default']],
           ['fill', ['type', 'none']]])
rg.append(['polyline', ['pts', ['xy', -5.08, -2.54], ['xy', -5.08, -5.08]], ['stroke', ['width', 0], ['type', 'default']],
           ['fill', ['type', 'none']]])
rg.append(['text', Q('+'), ['at', -3.3, 4.2, 0], F])
for yc in (5.08, -5.08):
    rg.append(['polyline', ['pts', ['xy', 3.81, yc], ['xy', 6.35, yc + 1.4]], ['stroke', ['width', 0.254], ['type', 'default']],
               ['fill', ['type', 'none']]])
rg.append(['polyline', ['pts', ['xy', -3.81, 0], ['xy', 5.08, 0]], ['stroke', ['width', 0], ['type', 'dash']],
           ['fill', ['type', 'none']]])
rel_pins = [pin('passive', '1', 'COIL+', -5.08, 10.16, 270, length=5.08),
            pin('passive', '10', 'COIL-', -5.08, -10.16, 90, length=5.08),
            pin('passive', '3', 'COM1', 1.27, 5.08, 0, length=2.54),
            pin('passive', '2', 'NC1', 10.16, 7.62, 180, length=2.54),
            pin('passive', '4', 'NO1', 10.16, 2.54, 180, length=2.54),
            pin('passive', '8', 'COM2', 1.27, -5.08, 0, length=2.54),
            pin('passive', '9', 'NC2', 10.16, -2.54, 180, length=2.54),
            pin('passive', '7', 'NO2', 10.16, -7.62, 180, length=2.54),
            pin('no_connect', '5', 'NC', 0, -10.16, 90, hide=True),
            pin('no_connect', '6', 'NC', 0, -10.16, 90, hide=True)]
rel = symbol('TQ2SA-5V', 'K', 'TQ2SA-5V', 'USB_Breaker:Relay_DPDT_Panasonic_TQ2SA',
             'Panasonic catalog ASCTB14E (TQ relays)',
             'Panasonic TQ2SA-5V DPDT signal relay, single side stable, POLARISED coil (pin 1 = +), 178 ohm 140 mW, '
             '2 A carry / 1 A 30 VDC switch, AgNi+Au contacts, SMD SA terminals',
             (-7.62, 8.89, 7.62, -8.89), rel_pins, 'relay DPDT signal', graphics=rg)

# ------------------------------------------------------------------------------------------------ TPS25530-1 DRV
tps = symbol('TPS25530-1_DRV', 'U', 'TPS25530DRVR-1', 'Package_SON:WSON-6-1EP_2x2mm_P0.65mm_EP1x1.6mm',
             'https://www.ti.com/lit/ds/symlink/tps2553.pdf',
             'TI TPS25530-1 current-limited USB power switch, EN active high, latch-off, quick output discharge, WSON-6',
             (-7.62, 5.08, 7.62, -7.62),
             [pin('power_in', '6', 'IN', -10.16, 2.54, 0), pin('input', '4', 'EN', -10.16, -2.54, 0),
              pin('power_out', '1', 'OUT', 10.16, 2.54, 180), pin('open_collector', '3', '~{FAULT}', 10.16, 0, 180),
              pin('passive', '2', 'ILIM', 10.16, -2.54, 180), pin('power_in', '5', 'GND', 0, -10.16, 90),
              pin('passive', '7', 'PAD', 2.54, -10.16, 90)], 'USB power switch current limit')

root = ['kicad_symbol_lib', ['version', 20241209], ['generator', Q('kicad_symbol_editor')],
        ['generator_version', Q('9.0')], hub, rel, tps]
open(SYM_OUT, 'w', encoding='utf-8', newline='').write(sexp.dump(root) + '\n')
print('wrote', SYM_OUT)


# ================================================================================================ footprints
def u(*k):
    return Q(str(uuid.uuid5(NS, '/'.join(map(str, k)))))


def smd(num, x, y, w, h, shape='roundrect', paste=True):
    layers = [Q('F.Cu'), Q('F.Mask')] + ([Q('F.Paste')] if paste else [])
    p = ['pad', Q(num), 'smd', shape, ['at', x, y], ['size', w, h], ['layers'] + layers]
    if shape == 'roundrect':
        p.append(['roundrect_rratio', 0.25])
    return p + [['uuid', u('pad', num, x, y)]]


def tht(num, x, y, d, drill, shape='circle'):
    return ['pad', Q(num), 'thru_hole', shape, ['at', x, y], ['size', d, d], ['drill', drill],
            ['layers', Q('*.Cu'), Q('*.Mask')], ['remove_unused_layers', 'no'], ['uuid', u('pad', num, x, y)]]


def line(x0, y0, x1, y1, layer, w):
    return ['fp_line', ['start', x0, y0], ['end', x1, y1], ['stroke', ['width', w], ['type', 'solid']],
            ['layer', Q(layer)], ['uuid', u('ln', layer, x0, y0, x1, y1)]]


def rect(x0, y0, x1, y1, layer, w):
    return [line(x0, y0, x1, y0, layer, w), line(x1, y0, x1, y1, layer, w), line(x1, y1, x0, y1, layer, w),
            line(x0, y1, x0, y0, layer, w)]


def fp_head(name, descr, tags, refy, valy, attr='smd'):
    return ['footprint', Q(name), ['version', 20241229], ['generator', Q('pcbnew')], ['generator_version', Q('9.0')],
            ['layer', Q('F.Cu')], ['descr', Q(descr)], ['tags', Q(tags)],
            ['property', Q('Reference'), Q('REF**'), ['at', 0, refy, 0], ['layer', Q('F.SilkS')], ['uuid', u(name, 'ref')],
             ['effects', ['font', ['size', 1, 1], ['thickness', 0.15]]]],
            ['property', Q('Value'), Q(name), ['at', 0, valy, 0], ['layer', Q('F.Fab')], ['uuid', u(name, 'val')],
             ['effects', ['font', ['size', 1, 1], ['thickness', 0.15]]]],
            ['attr'] + ([attr] if attr else [])]


def write_fp(fp):
    fp.append(['embedded_fonts', 'no'])
    os.makedirs(FP_DIR, exist_ok=True)
    open(os.path.join(FP_DIR, fp[1] + '.kicad_mod'), 'w', encoding='utf-8', newline='').write(sexp.dump(fp) + '\n')
    print('wrote', fp[1])


# ---- TQ2SA relay
name = 'Relay_DPDT_Panasonic_TQ2SA'
fp = fp_head(name, 'Panasonic TQ2SA (SA surface-mount terminal) DPDT relay, 14 x 9 mm; land per TQ datasheet '
             '"Suggested mounting pad (Top view)": 1.0 x 2.94 mm pads, 2.54 mm pitch, rows 9.56 mm apart',
             'relay TQ2SA Panasonic DPDT', -7.4, 7.4)
for i in range(5):
    fp.append(smd(str(i + 1), -5.08 + i * G, 4.78, 1.0, 2.94))           # 1..5 bottom row, left to right
    fp.append(smd(str(10 - i), -5.08 + i * G, -4.78, 1.0, 2.94))         # 10..6 top row, left to right
fp += rect(-7.0, -4.5, 7.0, 4.5, 'F.Fab', 0.1)
for xs in (-7.11, 7.11):
    fp.append(line(xs, -3.1, xs, 3.1, 'F.SilkS', 0.12))
fp.append(line(-7.11, -3.1, -6.0, -3.1, 'F.SilkS', 0.12))
fp.append(line(-7.11, 3.1, -6.0, 3.1, 'F.SilkS', 0.12))
fp.append(line(7.11, -3.1, 6.0, -3.1, 'F.SilkS', 0.12))
fp.append(line(7.11, 3.1, 6.0, 3.1, 'F.SilkS', 0.12))
fp.append(['fp_circle', ['center', -6.6, 6.0], ['end', -6.35, 6.0], ['stroke', ['width', 0.2], ['type', 'solid']],
           ['fill', 'yes'], ['layer', Q('F.SilkS')], ['uuid', u(name, 'p1')]])
fp.append(['fp_text', 'user', Q('+'), ['at', -5.08, 2.4, 0], ['layer', Q('F.Fab')], ['uuid', u(name, 'plus')],
           ['effects', ['font', ['size', 0.8, 0.8], ['thickness', 0.12]]]])
fp += rect(-7.35, -6.5, 7.35, 6.5, 'F.CrtYd', 0.05)
write_fp(fp)

# ---- 2512 Kelvin split pad
name = 'R_2512_Kelvin_SplitPad'
fp = fp_head(name, '2512 (6332 metric) 2-terminal shunt on a 4-pad Kelvin land: each R_2512_6332Metric pad split '
             'into a force pad (1/4) and a sense pad (2/3) at the +y end, 0.2 mm gap',
             'resistor shunt kelvin 2512', -2.6, 2.6)
px, pw, ph = 2.9625, 1.225, 3.35
yt, yb = -ph / 2, ph / 2
ys = yb - 0.75                 # force pad from yt to ys-0.2, gap 0.2, sense pad from ys to yb (+y end)
fp.append(smd('1', -px, (yt + ys - 0.2) / 2, pw, ys - 0.2 - yt))
fp.append(smd('2', -px, (ys + yb) / 2, pw, yb - ys))
fp.append(smd('4', px, (yt + ys - 0.2) / 2, pw, ys - 0.2 - yt))
fp.append(smd('3', px, (ys + yb) / 2, pw, yb - ys))
fp += rect(-3.2, -1.6, 3.2, 1.6, 'F.Fab', 0.1)
fp.append(line(-2.0, -1.71, 2.0, -1.71, 'F.SilkS', 0.12))
fp.append(line(-2.0, 1.71, 2.0, 1.71, 'F.SilkS', 0.12))
fp += rect(-3.83, -1.93, 3.83, 1.93, 'F.CrtYd', 0.05)
write_fp(fp)

# ---- USB-A Amphenol 87520-0010BLF
name = 'USB_A_Amphenol_87520-0010BLF'
fp = fp_head(name, 'USB 2.0 type A receptacle, right angle THT, Amphenol 87520-0010BLF, PCB layout "recommend type 1" '
             '(drawing 87520 rev AR). Origin = centre of the pin row; mating face 13.01 mm towards +y; board edge at '
             'y = +12.0 (front overhangs ~1 mm)', 'USB A receptacle Amphenol 87520', -2.2, 14.2, attr='through_hole')
for i, x in enumerate((-3.5, -1.0, 1.0, 3.5)):
    fp.append(tht(str(i + 1), x, 0, 1.5, 0.95, shape='roundrect' if i == 0 else 'circle'))
    if i == 0:
        fp[-1].insert(6, ['roundrect_rratio', 0.2])
for x in (-6.57, 6.57):
    fp.append(tht('SH', x, 2.71, 3.0, 2.3))
fp += rect(-7.25, -0.99, 7.25, 13.01, 'F.Fab', 0.1)
fp.append(line(-7.36, -1.1, 7.36, -1.1, 'F.SilkS', 0.12))
fp.append(line(-7.36, -1.1, -7.36, 0.9, 'F.SilkS', 0.12))
fp.append(line(7.36, -1.1, 7.36, 0.9, 'F.SilkS', 0.12))
fp.append(line(-7.36, 4.5, -7.36, 11.8, 'F.SilkS', 0.12))
fp.append(line(7.36, 4.5, 7.36, 11.8, 'F.SilkS', 0.12))
fp.append(line(-7.5, 12.0, 7.5, 12.0, 'Dwgs.User', 0.1))
fp.append(['fp_text', 'user', Q('PCB EDGE'), ['at', 0, 11.4, 0], ['layer', Q('Dwgs.User')], ['uuid', u(name, 'edge')],
           ['effects', ['font', ['size', 0.6, 0.6], ['thickness', 0.09]]]])
fp += rect(-7.75, -1.5, 7.75, 13.5, 'F.CrtYd', 0.05)
write_fp(fp)
