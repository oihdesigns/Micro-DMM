"""Build AMCs_XIAO_board.kicad_pcb from the DualAMCBoard_v2 board (tools/src snapshot) + the new netlist.

What it does (no IPC needed, so it is repeatable):
  * keeps every v2 footprint, track, via and zone where it was (the isolated front ends are untouched)
  * re-paths v2 footprints into the 'Analog front end' sheet and re-nets every pad from build/<project>.net
  * renames track/via/zone nets 1:1 (old pad set -> new net); the old /VIN copper is deleted because VIN is
    now six nets (VDD_ADC_V/I, VDD_AMC_V/I, I2C_PU, I2C_VCC)
  * moves the U2 (current ADC) cluster -- off-board in v2 -- next to U1 as a copy of U1's arrangement
  * adds the new parts (power, gating, XIAO, interfaces, test pads) at the positions in PLACE
  * new outline, GND planes on In1/In2/B.Cu (low-voltage side only), antenna keepout at the XIAO's far end
ROUTING OF THE NEW PARTS IS NOT DONE HERE (ratsnest only). Run build_sch.py and export the netlist first:
  kicad-cli sch export netlist --format kicadsexpr -o build/AMCs_XIAO_board.net AMCs_XIAO_board.kicad_sch
"""
import copy
import os
import sys
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import sexp  # noqa: E402
from sexp import Q  # noqa: E402
import design  # noqa: E402

PROJECT = 'AMCs_XIAO_board'
SRC = os.path.join(HERE, 'src', 'DualAMCBoard_v2.kicad_pcb')
NET = os.path.join(PRJ, 'build', PROJECT + '.net')
OUT = os.path.join(PRJ, PROJECT + '.kicad_pcb')
FPROOT = 'C:/Program Files/KiCad/10.0/share/kicad/footprints'
NS = uuid.UUID('9a1f3e77-2b4c-4d8e-a1f0-6c2e5b7d9f13')

# board outline (v2 left/top edges kept; extended right for ADC2 + power + XIAO and down for the header row)
X0, Y0, X1, Y1 = 108.204, 77.724, 232.6, 124.8
BARRIER_X = 144.526          # v2's low-side plane started here: everything left of it is isolated / barrier
XC, YC = 222.05, 101.25      # XIAO centre; module end at XC+10.54 = board edge, USB-C overhangs ~2 mm
HDR_Y = 122.3                # bottom-edge header row

DX2 = 14.0                   # U2 cluster = U1 cluster shifted right
U2_FROM_U1 = {'U2': 'U1', 'R11': 'R3', 'R12': 'R4', 'R13': 'R5', 'R14': 'R6', 'C26': 'C11', 'C27': 'C20',
              'C28': 'C21', 'C29': 'C23', 'C30': 'C24', 'C31': 'C25', 'C32': 'C22', 'R15': 'R7', 'R18': 'R10'}

# x, y, rot  (rot = KiCad degrees, CCW). 1xN headers at rot 90 run along +x from pin 1.
PLACE = {
    'H2': (110.49, HDR_Y, 0), 'H3': (229.6, 80.7, 0), 'H4': (229.6, HDR_Y, 0),
    # ---- analog-sheet additions
    'FB12': (151.8, 97.35, 0), 'FB11': (151.8, 99.75, 0),
    'FB9': (166.9, 90.8, 90), 'C48': (162.6, 89.2, 0),
    'FB10': (166.9 + DX2, 90.8, 90), 'C49': (162.6 + DX2, 89.2, 0),
    'R32': (162.4, 104.6, 90), 'R33': (164.2, 104.6, 90), 'R34': (166.0, 104.6, 90),
    'R35': (162.4 + DX2, 104.6, 90), 'R36': (164.2 + DX2, 104.6, 90), 'R37': (166.0 + DX2, 104.6, 90),
    # I2C pull-ups moved next to U2 / the 3V3_ADC source so the current-channel pair has a clear run along the top
    'JP5': (178.5, 80.3, 0), 'R9': (177.3, 84.6, -90), 'R8': (179.7, 84.6, -90),
    # AMC output test pads straight above their J2 pins (J2.5-8) so each output branch is one short drop
    'TP18': (157.66, 118.0, 0), 'TP19': (160.2, 118.0, 0), 'TP20': (162.74, 118.0, 0), 'TP21': (165.28, 118.0, 0),
    'J2': (147.5, HDR_Y, 90),           # I2C + raw AMC outputs, under the AMCs
    # ---- power column: A x~183-191, B x~193-201, C x~203-206
    'U3': (186.4, 82.5, 0), 'C37': (183.2, 82.5, 90), 'C38': (189.7, 82.5, 90), 'FB7': (186.4, 85.8, 0),
    'JP1': (184.4, 89.0, 0), 'C41': (190.6, 89.6, 90), 'C42': (190.6, 93.6, 90),
    'U5': (186.4, 99.0, 0), 'C35': (183.4, 99.0, 90), 'C36': (189.4, 99.0, 90), 'R19': (186.4, 101.8, 0),
    'FB8': (186.4, 104.0, 0),
    'U4': (186.4, 107.0, 0), 'C39': (183.2, 107.0, 90), 'C40': (189.7, 107.0, 90),
    'U6': (196.6, 82.5, 0), 'R20': (193.4, 82.5, 90), 'C44': (199.8, 82.5, 90), 'C43': (196.6, 85.8, 0),
    'JP2': (203.4, 81.2, 0),
    'U7': (196.6, 107.0, 0), 'R21': (193.4, 107.0, 90), 'C46': (199.8, 107.0, 90), 'C45': (196.6, 103.7, 0),
    'JP3': (203.4, 105.8, 0),
    'TP1': (193.0, 90.2, 0), 'TP2': (195.6, 90.2, 0), 'TP3': (198.2, 90.2, 0), 'TP4': (200.8, 90.2, 0),
    'TP5': (193.0, 92.9, 0), 'TP6': (195.6, 92.9, 0), 'TP7': (198.2, 92.9, 0), 'TP8': (200.8, 92.9, 0),
    'JP6': (196.6, 97.6, 0),
    'R25': (205.6, 90.0, 90), 'R26': (205.6, 112.6, 90),
    # ---- bottom-edge headers (digital, right of the analog area)
    'J7': (179.6, HDR_Y, 90), 'J4': (201.2, HDR_Y, 90), 'J5': (212.6, HDR_Y, 90),
    'D1': (222.4, 114.6, 0), 'C33': (229.0, 113.6, 90), 'C34': (229.0, 117.8, 90), 'JP7': (213.4, 114.8, 0),
    # ---- XIAO + MCU-side parts in the strip above it (antenna end x < XC-4 kept clear)
    'U8': (XC, YC, 0),
    'R22': (210.0, 84.6, 90), 'R23': (212.2, 84.6, 90), 'R24': (214.4, 84.6, 90), 'R27': (216.6, 84.6, 90),
    'R28': (218.8, 84.6, 90), 'C47': (221.0, 84.6, 90), 'R29': (223.2, 84.6, 90), 'R30': (225.4, 84.6, 90),
    'Q1': (212.6, 89.0, 0), 'Q2': (217.2, 89.0, 0), 'R31': (221.0, 89.0, 90), 'JP4': (224.6, 89.0, 0),
    'TP9': (206.8, 80.0, 0), 'TP10': (209.4, 80.0, 0), 'TP11': (212.0, 80.0, 0), 'TP12': (214.6, 80.0, 0),
    'TP13': (217.2, 80.0, 0), 'TP14': (219.8, 80.0, 0), 'TP15': (222.4, 80.0, 0), 'TP16': (225.0, 80.0, 0),
    'TP17': (227.6, 85.6, 0),
}
SILK_REF_PREFIX = ('U', 'J', 'D', 'Q')       # other new refs go to F.Fab to keep the silk readable


def uid(*k):
    return Q(str(uuid.uuid5(NS, '/'.join(map(str, k)))))


def f(n, k):
    return [c for c in n if isinstance(c, list) and c and c[0] == k]


def f1(n, k):
    r = f(n, k)
    return r[0] if r else None


def ref_of(fp):
    return str([p for p in f(fp, 'property') if p[1] == 'Reference'][0][2])


# --------------------------------------------------------------------------- netlist
def load_net():
    t = sexp.parse(open(NET, encoding='utf-8').read())[0]
    comps = {}
    for c in f(f1(t, 'components'), 'comp'):
        ref = str(f1(c, 'ref')[1])
        sp = f1(c, 'sheetpath')
        comps[ref] = dict(value=str(f1(c, 'value')[1]), fp=str(f1(c, 'footprint')[1]),
                          path=str(f1(sp, 'tstamps')[1]) + str(f1(c, 'tstamps')[1]),
                          sheetname=str(f1(sp, 'names')[1]),
                          sheetfile={'/Analog front end/': 'analog.kicad_sch', '/Power/': 'power.kicad_sch',
                                     '/MCU and interfaces/': 'mcu_io.kicad_sch'}[str(f1(sp, 'names')[1])],
                          fields={str(f1(x, 'name')[1]): (str(x[2]) if len(x) > 2 else '')
                                  for x in f(f1(c, 'fields') or [], 'field')},
                          dnp=any(isinstance(x, list) and x[0] == 'property' and str(f1(x, 'name')[1]) == 'dnp'
                                  for x in c))
    pin_net = {}
    for n in f(f1(t, 'nets'), 'net'):
        name = str(f1(n, 'name')[1])
        for nd in f(n, 'node'):
            pin_net[(str(f1(nd, 'ref')[1]), str(f1(nd, 'pin')[1]))] = name
    return comps, pin_net


# --------------------------------------------------------------------------- footprints
def load_fp(fpid):
    lib, name = fpid.split(':')
    if lib == 'AMCs_XIAO':
        path = os.path.join(PRJ, 'AMCs_XIAO.pretty', name + '.kicad_mod')
    else:
        path = os.path.join(FPROOT, lib + '.pretty', name + '.kicad_mod')
    return sexp.parse(open(path, encoding='utf-8').read())[0]


def set_pad_net(pad, net):
    for sub in list(pad):
        if isinstance(sub, list) and sub and sub[0] == 'net':
            pad.remove(sub)
    if net:
        i = pad.index(f1(pad, 'uuid')) if f1(pad, 'uuid') else len(pad)
        pad.insert(i, ['net', Q(net)])


def new_fp(ref, comp, pin_net, x, y, rot):
    part = design.PARTS.get(ref, {})
    lib = copy.deepcopy(load_fp(comp['fp']))
    out = ['footprint', Q(comp['fp']), ['layer', Q('F.Cu')], ['uuid', uid(ref, 'fp')], ['at', x, y] + ([rot] if rot else [])]
    props, rest = [], []
    for e in lib[2:]:
        if not isinstance(e, list) or e[0] in ('version', 'generator', 'generator_version', 'layer'):
            continue
        if e[0] == 'property':
            if e[1] in ('Datasheet', 'Description', 'KiLib_Generator'):
                continue
            if e[1] == 'Reference':
                e[2] = Q(ref)
                if not ref.startswith(SILK_REF_PREFIX) or ref.startswith('TP'):
                    lay = f1(e, 'layer')
                    lay[1] = Q('F.Fab')
            if e[1] == 'Value':
                e[2] = Q(comp['value'])
            at = f1(e, 'at')
            while len(at) < 4:
                at.append(0)
            at[3] = rot
            if f1(e, 'uuid') is None:
                e.insert(4, ['uuid', uid(ref, 'prop', e[1])])
            props.append(e)
            continue
        if e[0] == 'pad':
            at = f1(e, 'at')
            ang = ((float(at[3]) if len(at) > 3 else 0.0) + rot) % 360
            if len(at) > 3:
                at[3] = ang
            elif ang:
                at.append(ang)
            for sub in list(e):
                if isinstance(sub, list) and sub[0] == 'uuid':
                    e.remove(sub)
            e.append(['uuid', uid(ref, 'pad', e[1], sexp.dump(at))])
            set_pad_net(e, pin_net.get((ref, str(e[1]))))
        if e[0] in ('fp_line', 'fp_rect', 'fp_circle', 'fp_arc', 'fp_poly', 'fp_text') and f1(e, 'uuid') is None:
            e.append(['uuid', uid(ref, e[0], sexp.dump(e)[:200])])
        rest.append(e)

    def hp(name, val):
        return ['property', Q(name), Q(val), ['at', 0, 0, rot], ['layer', Q('F.Fab')], ['hide', 'yes'],
                ['uuid', uid(ref, 'p', name)], ['effects', ['font', ['size', 1, 1], ['thickness', 0.15]]]]
    props.append(hp('Datasheet', comp['fields'].get('Datasheet', '')))
    props.append(hp('Description', comp['fields'].get('Description', '')))
    for k, v in comp['fields'].items():
        if k not in ('Footprint', 'Datasheet', 'Description') and v:
            props.append(hp(k, v))
    tail = [['path', Q(comp['path'])], ['sheetname', Q(comp['sheetname'])], ['sheetfile', Q(comp['sheetfile'])]]
    res = out + props + tail + rest
    if comp['dnp']:
        a = f1(res, 'attr')
        if a is None:
            res.append(['attr', 'smd', 'dnp'])
        elif 'dnp' not in a:
            a.append('dnp')
    return res


def move_fp(fp, x, y, rot):
    at = f1(fp, 'at')
    old = float(at[3]) if len(at) > 3 else 0.0
    at[1:] = [x, y] + ([rot] if rot else [])
    d = rot - old
    for e in fp:
        if isinstance(e, list) and e and e[0] in ('pad', 'property', 'fp_text'):
            a = f1(e, 'at')
            if a is None:
                continue
            if e[0] == 'pad':
                ang = ((float(a[3]) if len(a) > 3 else 0.0) + d) % 360
                if len(a) > 3:
                    a[3] = ang
                elif ang:
                    a.append(ang)
            else:
                while len(a) < 4:
                    a.append(0)
                a[3] = (float(a[3]) + d) % 360


# --------------------------------------------------------------------------- board items
def rect_pts(x0, y0, x1, y1):
    return ['pts', ['xy', x0, y0], ['xy', x1, y0], ['xy', x1, y1], ['xy', x0, y1]]


def zone(net, layer, pts, name, prio=0):
    return ['zone', ['net', Q(net)], ['layer', Q(layer)], ['uuid', uid('zone', name, layer)], ['name', Q(name)],
            ['hatch', 'edge', 0.5], ['priority', prio], ['connect_pads', ['clearance', 0.3]], ['min_thickness', 0.25],
            ['filled_areas_thickness', 'no'], ['fill', 'yes', ['thermal_gap', 0.35], ['thermal_bridge_width', 0.4]],
            ['polygon', pts]]


def keepout(name, pts, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')):
    return ['zone', ['net', Q('')], ['layers'] + [Q(l) for l in layers], ['uuid', uid('keepout', name)],
            ['name', Q(name)], ['hatch', 'edge', 0.5], ['connect_pads', ['clearance', 0]], ['min_thickness', 0.25],
            ['filled_areas_thickness', 'no'],
            ['keepout', ['tracks', 'not_allowed'], ['vias', 'not_allowed'], ['pads', 'allowed'],
             ['copperpour', 'not_allowed'], ['footprints', 'allowed']],
            ['fill', ['thermal_gap', 0.5], ['thermal_bridge_width', 0.5]], ['polygon', pts]]


def gtext(s, x, y, size=0.8, layer='F.SilkS', ang=0, bold=False, just=None):
    eff = ['effects', ['font', ['size', size, size], ['thickness', 0.15 if not bold else 0.2]] + ([['bold', 'yes']] if bold else [])]
    if just:
        eff.append(['justify', just])
    return ['gr_text', Q(s), ['at', x, y, ang], ['layer', Q(layer)], ['uuid', uid('txt', s, x, y)], eff]


SILK = [  # text, x, y, size, rot, justify -- as placed by tools/silkfix.py on the routed board (2026-12-06)
    ('I2C 3V3', 151.31, 117.60, 0.8, 0, None),
    ('AMC OUT', 161.47, 116.40, 0.8, 0, None),
    ('LDO', 185.67, 87.00, 0.8, 0, None),
    ('EXT', 185.67, 96.05, 0.8, 0, None),
    ('3.3V LOGIC ONLY', 188.50, 115.80, 0.8, 0, None),
    ('PWR IN', 205.01, 117.60, 0.8, 0, None),
    ('UART', 216.41, 117.60, 0.8, 0, None),
    ('VCC', 147.50, 120.75, 0.8, 90, 'left'),
    ('GND', 150.04, 120.75, 0.8, 90, 'left'),
    ('SCL', 152.58, 120.75, 0.8, 90, 'left'),
    ('SDA', 155.12, 120.75, 0.8, 90, 'left'),
    ('V+', 157.66, 120.75, 0.8, 90, 'left'),
    ('V-', 160.20, 120.75, 0.8, 90, 'left'),
    ('I+', 162.74, 120.75, 0.8, 90, 'left'),
    ('I-', 165.28, 120.75, 0.8, 90, 'left'),
    ('TRIG', 179.60, 120.75, 0.8, 90, 'left'),
    ('V_EN', 182.14, 120.75, 0.8, 90, 'left'),
    ('I_EN', 184.68, 120.75, 0.8, 90, 'left'),
    ('RDY_V', 187.22, 120.75, 0.8, 90, 'left'),
    ('RDY_I', 189.76, 120.75, 0.8, 90, 'left'),
    ('DIAG_V', 192.30, 120.75, 0.8, 90, 'left'),
    ('DIAG_I', 194.84, 120.75, 0.8, 90, 'left'),
    ('GND', 197.38, 120.75, 0.8, 90, 'left'),
    ('5V', 201.20, 120.75, 0.8, 90, 'left'),
    ('GND', 203.74, 120.75, 0.8, 90, 'left'),
    ('3V3', 206.28, 120.75, 0.8, 90, 'left'),
    ('GND', 208.82, 120.75, 0.8, 90, 'left'),
    ('TX', 212.60, 120.75, 0.8, 90, 'left'),
    ('RX', 215.14, 120.75, 0.8, 90, 'left'),
    ('GND', 217.68, 120.75, 0.8, 90, 'left'),
    ('VCC', 220.22, 120.75, 0.8, 90, 'left'),
    ('V ON', 205.60, 82.47, 0.8, 90, None),
    ('I ON', 205.60, 107.07, 0.8, 90, None),
    ('USB-C', 231.30, 101.25, 0.8, 90, None),
    ('AMCs_XIAO_board rev A', 168.00, 112.50, 1.0, 0, None),
]


def build():
    comps, pin_net = load_net()
    t = sexp.parse(open(SRC, encoding='utf-8').read())[0]
    fps_all = {ref_of(fp): fp for fp in f(t, 'footprint')}

    for r2, r1 in U2_FROM_U1.items():       # U2 cluster positions from U1's (some never made it into v2's board)
        a = f1(fps_all[r1], 'at')
        PLACE.setdefault(r2, (float(a[1]) + DX2, float(a[2]), float(a[3]) if len(a) > 3 else 0.0))

    # old net -> new net via pads
    old_to_new = {}
    fps = {ref_of(fp): fp for fp in f(t, 'footprint')}
    for ref, fp in fps.items():
        for pad in f(fp, 'pad'):
            n = f1(pad, 'net')
            if n is None:
                continue
            old_to_new.setdefault(str(n[1]), set()).add(pin_net.get((ref, str(pad[1]))))
    rename = {o: next(iter(s)) for o, s in old_to_new.items() if len(s) == 1 and None not in s}
    split = {o for o, s in old_to_new.items() if o not in rename}
    print('split / dropped nets:', split)

    out = []
    for e in t:
        if not isinstance(e, list):
            out.append(e)
            continue
        k = e[0]
        if k == 'footprint':
            ref = ref_of(e)
            if ref not in comps:
                print('dropping footprint', ref)
                continue
            c = comps[ref]
            f1(e, 'path')[1] = Q(c['path'])
            f1(e, 'sheetname')[1] = Q(c['sheetname'])
            f1(e, 'sheetfile')[1] = Q(c['sheetfile'])
            for p in f(e, 'property'):
                if p[1] == 'Value':
                    p[2] = Q(c['value'])
                if p[1] == 'PN' and c['fields'].get('PN'):
                    p[2] = Q(c['fields']['PN'])
            for pad in f(e, 'pad'):
                set_pad_net(pad, pin_net.get((ref, str(pad[1]))))
            if ref in PLACE:
                move_fp(e, *PLACE[ref])
            out.append(e)
            continue
        if k in ('segment', 'arc', 'via'):
            n = str(f1(e, 'net')[1])
            if n in split or '/Out' in rename.get(n, ''):   # v2's AMC-output routing was unfinished: route fresh
                continue
            if n in rename:
                f1(e, 'net')[1] = Q(rename[n])
            out.append(e)
            continue
        if k == 'zone':
            n = f1(e, 'net')
            if n is not None and str(n[1]) in split:
                continue
            if n is not None and str(n[1]) in rename:
                n[1] = Q(rename[str(n[1])])
                nn = f1(e, 'net_name')
                if nn:
                    nn[1] = Q(rename[str(nn[1])] if str(nn[1]) in rename else nn[1])
            lay = f1(e, 'layer')
            if lay is not None and str(lay[1]) == 'In1.Cu':
                continue          # replaced by the full-width plane below
            out.append(e)
            continue
        if k == 'gr_rect' and str(f1(e, 'layer')[1]) == 'Edge.Cuts':
            f1(e, 'end')[1:] = [X1, Y1]
            out.append(e)
            continue
        if k == 'gr_text':
            at = f1(e, 'at')
            x, y = float(at[1]), float(at[2])
            if x > 167 or not (X0 < x < X1 and Y0 < y < Y1):   # v2's J2 pin labels ("VIN", "+", "Diff") -- J2 moved
                continue
        if k == 'title_block':
            e = ['title_block', ['title', Q('AMCs_XIAO_board - isolated V/I with socketed XIAO')], ['date', Q('2026-12-05')],
                 ['rev', Q('A')], ['company', Q('OIH Designs')]]
        out.append(e)

    have = {ref_of(e) for e in out if isinstance(e, list) and e[0] == 'footprint'}
    missing = [r for r in comps if r not in have]
    nomove = [r for r in missing if r not in PLACE]
    assert not nomove, 'no placement for %s' % nomove
    new = [new_fp(r, comps[r], pin_net, *PLACE[r]) for r in sorted(missing)]

    m = 0.5
    lv = rect_pts(BARRIER_X, Y0 + m, X1 - m, Y1 - m)
    extra = [zone('GND', 'In1.Cu', lv, 'GND_L2'), zone('GND', 'In2.Cu', lv, 'GND_L3'),
             zone('GND', 'B.Cu', lv, 'GND_BOT'),
             keepout('XIAO antenna end (C6 chip antenna / RF) - no copper', rect_pts(XC - 15.0, YC - 6.2, XC - 4.0, YC + 6.2)),
             ]
    extra += [gtext(s, x, y, size, ang=r, just=j) for (s, x, y, size, r, j) in SILK]
    # insert new footprints before the first non-footprint board item that follows the footprints
    idx = max(i for i, e in enumerate(out) if isinstance(e, list) and e[0] == 'footprint') + 1
    out = out[:idx] + new + out[idx:]
    idx = max(i for i, e in enumerate(out) if isinstance(e, list) and e[0] == 'zone') + 1 \
        if any(isinstance(e, list) and e[0] == 'zone' for e in out) else len(out) - 1
    out = out[:idx] + extra + out[idx:]
    with open(OUT, 'w', encoding='utf-8', newline='') as fh:
        fh.write(sexp.dump(out) + '\n')
    print('wrote', OUT, 'new footprints:', len(new))


if __name__ == '__main__':
    build()
