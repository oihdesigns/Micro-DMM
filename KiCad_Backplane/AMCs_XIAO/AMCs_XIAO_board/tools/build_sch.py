"""Build the AMCs_XIAO_board hierarchical schematic.

  AMCs_XIAO_board.kicad_sch   root: three sheet symbols + design notes
  analog.kicad_sch            the user's DualAMCBoard_v2 sheet (tools/src snapshot), VIN/Gnd split onto the new
                              rails, ALERT/DIAG/ADDR exported, plus supply-branch beads / ADDR options / test pads
  power.kicad_sch             5 V in, LDOs, instrumentation-power select, AMC load switches
  mcu_io.kicad_sch            XIAO socket, I2C isolator + pull-ups, UART / MISC headers, test pads

New parts come from design.py. Generated sheets put a label exactly on every connected pin end (no wires);
nets used on more than one sheet are global labels. UUIDs are stable (uuid5), so re-running is safe.
"""
import copy
import json
import os
import re
import sys
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import sexp  # noqa: E402
from sexp import Q  # noqa: E402
import design  # noqa: E402

PROJECT = 'AMCs_XIAO_board'
SRC_SCH = os.path.join(HERE, 'src', 'DualAMCBoard_v2.kicad_sch')
SRC_PRO = os.path.join(HERE, 'src', 'DualAMCBoard_v2.kicad_pro')
STOCK = 'C:/Program Files/KiCad/10.0/share/kicad/symbols'
PRJ_LIB = os.path.join(PRJ, 'AMCs_XIAO.kicad_sym')
NS = uuid.UUID('3c0f8a52-7d1e-4b6a-9e2f-5a4d1c7b9e01')
G = 2.54


def U(*k):
    return str(uuid.uuid5(NS, '/'.join(map(str, k))))


ROOT_UUID = U('root')
SHEETS = [  # key, sheet name, file, page
    ('analog', 'Analog front end', 'analog.kicad_sch', '2'),
    ('power', 'Power', 'power.kicad_sch', '3'),
    ('mcu', 'MCU and interfaces', 'mcu_io.kicad_sch', '4'),
]
SHEET_UUID = {k: U('sheet', k) for k, *_ in SHEETS}


def inst_path(key):
    return '/%s/%s' % (ROOT_UUID, SHEET_UUID[key])


# --------------------------------------------------------------------------- symbol libraries
_libs = {}


def _lib(libname):
    if libname not in _libs:
        path = PRJ_LIB if libname == 'AMCs_XIAO' else os.path.join(STOCK, libname + '.kicad_sym')
        t = sexp.parse(open(path, encoding='utf-8').read())[0]
        _libs[libname] = {s[1]: s for s in sexp.find(t, 'symbol')}
    return _libs[libname]


def _rename_units(sym, old, new):
    for e in sym:
        if isinstance(e, list) and e and e[0] == 'symbol' and isinstance(e[1], str) and e[1].startswith(old + '_'):
            e[1] = Q(new + e[1][len(old):])


def flat(libname, name):
    lib = _lib(libname)
    s = copy.deepcopy(lib[name])
    ext = sexp.find1(s, 'extends')
    if ext:
        parent = flat(libname, ext[1])
        _rename_units(parent, ext[1], name)
        cprops = {p[1]: p for p in sexp.find(s, 'property')}
        out = []
        for e in parent:
            if isinstance(e, list) and e and e[0] == 'property' and e[1] in cprops:
                out.append(cprops.pop(e[1]))
            else:
                out.append(e)
        idx = max(i for i, e in enumerate(out) if isinstance(e, list) and e and e[0] == 'property')
        for p in cprops.values():
            idx += 1
            out.insert(idx, p)
        s = out
    s[1] = Q(name)
    return s


def get_sym(lib_id):
    libname, name = lib_id.split(':')
    s = flat(libname, name)
    s[1] = Q(lib_id)
    return s


def set_prop(sym, name, value):
    for p in sexp.find(sym, 'property'):
        if p[1] == name:
            p[2] = Q(value)
            return
    raise KeyError(name)


def pins(sym):
    res = []
    for sub in sexp.find(sym, 'symbol'):
        parts = sub[1].split('_')
        unit = int(parts[-2])
        for p in sexp.find(sub, 'pin'):
            at = sexp.find1(p, 'at')
            hidden = 'hide' in p or any(isinstance(e, list) and e[:2] == ['hide', 'yes'] for e in p)
            res.append((unit, str(sexp.find1(p, 'number')[1]), str(sexp.find1(p, 'name')[1]), p[1],
                        float(at[1]), float(at[2]), int(float(at[3])), hidden))
    return res


def prop(sym, name):
    for p in sexp.find(sym, 'property'):
        if p[1] == name:
            return str(p[2])
    return ''


# --------------------------------------------------------------------------- project symbol library
def _pin(etype, x, y, ang, name, num, length=2.54, hidden=False):
    n = ['pin', etype, 'line', ['at', x, y, ang], ['length', length]]
    if hidden:
        n.append(['hide', 'yes'])
    n += [['name', Q(name), ['effects', ['font', ['size', 1.27, 1.27]]]],
          ['number', Q(num), ['effects', ['font', ['size', 1.27, 1.27]]]]]
    return n


def _props(ref, value, fp, ds, desc, refy, valy):
    hid = ['effects', ['font', ['size', 1.27, 1.27]], ['hide', 'yes']]
    return [['property', Q('Reference'), Q(ref), ['at', 0, refy, 0], ['effects', ['font', ['size', 1.27, 1.27]]]],
            ['property', Q('Value'), Q(value), ['at', 0, valy, 0], ['effects', ['font', ['size', 1.27, 1.27]]]],
            ['property', Q('Footprint'), Q(fp), ['at', 0, 0, 0], hid],
            ['property', Q('Datasheet'), Q(ds), ['at', 0, 0, 0], hid],
            ['property', Q('Description'), Q(desc), ['at', 0, 0, 0], hid]]


def _set_pin_type(sym, name, etype):
    n = 0
    for sub in sexp.find(sym, 'symbol'):
        for p in sexp.find(sub, 'pin'):
            if str(sexp.find1(p, 'name')[1]) == name:
                p[1] = etype
                n += 1
    assert n, name


def build_project_lib():
    syms = []
    # TPS7A2033PDBV: identical DBV pinout to the stock TLV75533PDBV (1 IN, 2 GND, 3 EN, 4 NC, 5 OUT)
    s = flat('Regulator_Linear', 'TLV75533PDBV')
    _rename_units(s, 'TLV75533PDBV', 'TPS7A2033PDBV')
    s[1] = Q('TPS7A2033PDBV')
    set_prop(s, 'Value', 'TPS7A2033PDBV')
    set_prop(s, 'Datasheet', 'https://www.ti.com/lit/ds/symlink/tps7a20.pdf')
    set_prop(s, 'Description', '300 mA ultra-low-noise LDO, fixed 3.3 V, active output discharge (P), SOT-23-5 '
             '(DBV pinout verified vs SBVS338H Fig. 4-4)')
    s = [e for e in s if not (isinstance(e, list) and e and e[0] == 'property' and e[1] == 'ki_fp_filters')]
    syms.append(s)
    # TPS22918DBV: same pinout as the stock TPS22917DBV (1 VIN 2 GND 3 ON 4 CT 5 QOD 6 VOUT), SLVSD76C
    s = flat('Power_Management', 'TPS22917DBV')
    _rename_units(s, 'TPS22917DBV', 'TPS22918DBV')
    s[1] = Q('TPS22918DBV')
    set_prop(s, 'Value', 'TPS22918DBV')
    set_prop(s, 'Datasheet', 'https://www.ti.com/lit/ds/symlink/tps22918.pdf')
    set_prop(s, 'Description', '5.5 V 2 A 52 mOhm load switch, adjustable rise time (CT) and quick output discharge '
             '(QOD), SOT-23-6 (pinout verified vs SLVSD76C)')
    _set_pin_type(s, 'QOD', 'passive')   # QOD is tied to VOUT (TI option 2); open_collector vs power_out is a false ERC error
    syms.append(s)
    # LM66100DCK with ST as passive: ST is tied to GND when unused (datasheet pin table)
    s = flat('Power_Management', 'LM66100DCK')
    s[1] = Q('LM66100DCK')
    _set_pin_type(s, 'ST', 'passive')
    syms.append(s)
    # Seeed XIAO (any variant), physical pin numbers 1..14
    left = ['D0/A0', 'D1/A1', 'D2/A2', 'D3/A3', 'D4/SDA', 'D5/SCL', 'D6/TX']
    right = {8: 'D7/RX', 9: 'D8/SCK', 10: 'D9/MISO', 11: 'D10/MOSI', 12: '3V3', 13: 'GND', 14: '5V/VBUS'}
    body = ['symbol', Q('XIAO_0_1'),
            ['rectangle', ['start', -10.16, 10.16], ['end', 10.16, -10.16],
             ['stroke', ['width', 0.254], ['type', 'default']], ['fill', ['type', 'background']]]]
    pins1 = ['symbol', Q('XIAO_1_1')]
    for i, n in enumerate(left):
        pins1.append(_pin('bidirectional', -12.7, 7.62 - i * G, 0, n, str(i + 1)))
    for num, n in right.items():
        y = 7.62 - (14 - num) * G
        et = {12: 'power_out', 13: 'power_in', 14: 'power_in'}.get(num, 'bidirectional')
        pins1.append(_pin(et, 12.7, y, 180, n, str(num)))
    x = ['symbol', Q('XIAO'), ['pin_names', ['offset', 1.016]], ['exclude_from_sim', 'no'], ['in_bom', 'yes'],
         ['on_board', 'yes']]
    x += _props('U', 'XIAO', 'AMCs_XIAO:XIAO-DIP-Socketed', 'https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/',
                'Seeed Studio XIAO module (ESP32-S3 / ESP32-C6 / RP2040 / RA4M1 ...), socketed. Pin 14 is USB VBUS '
                'directly (no diode on the XIAO) -- feed it only through an OR-ing diode.', 12.7, -12.7)
    x += [body, pins1]
    syms.append(x)
    lib = ['kicad_symbol_lib', ['version', 20241209], ['generator', Q('build_sch.py')],
           ['generator_version', Q('10.0')]] + syms
    with open(PRJ_LIB, 'w', encoding='utf-8', newline='') as f:
        f.write(sexp.dump(lib) + '\n')
    _libs.pop('AMCs_XIAO', None)


# --------------------------------------------------------------------------- sheet writer
FONT = ['effects', ['font', ['size', 1.27, 1.27]]]


def pin_end(x, y, rot, mirror, px, py):
    """Library pin point -> sheet coordinates (KiCad: mirror in lib space, then rotate CCW, then flip y)."""
    if mirror == 'y':
        px = -px
    elif mirror == 'x':
        py = -py
    import math
    a = math.radians(rot)
    rx = px * math.cos(a) - py * math.sin(a)
    ry = px * math.sin(a) + py * math.cos(a)
    return round(x + rx, 4), round(y - ry, 4)


def pin_dir(rot, mirror, pang):
    a = pang
    if mirror == 'y':
        a = (180 - a) % 360
    elif mirror == 'x':
        a = (-a) % 360
    return (a + rot) % 360


class Sheet:
    def __init__(self, key, global_nets):
        self.key = key
        self.items = []
        self.lib_syms = {}
        self.glob = global_nets

    def sym(self, lib_id):
        if lib_id not in self.lib_syms:
            self.lib_syms[lib_id] = get_sym(lib_id)
        return self.lib_syms[lib_id]

    def label(self, net, x, y, ang):
        """Label whose connection point is (x, y); ang = direction the text runs away from the pin."""
        just = 'left' if ang in (0, 90) else 'right'
        if net in self.glob:
            self.items.append(['global_label', Q(net), ['shape', 'passive'], ['at', x, y, ang],
                               ['fields_autoplaced', 'yes'], ['effects', ['font', ['size', 1.27, 1.27]], ['justify', just]],
                               ['uuid', Q(U(self.key, 'glbl', net, x, y))],
                               ['property', Q('Intersheetrefs'), Q('${INTERSHEET_REFS}'), ['at', x, y, ang],
                                ['effects', ['font', ['size', 1.27, 1.27]], ['hide', 'yes']]]])
        else:
            self.items.append(['label', Q(net), ['at', x, y, ang], ['fields_autoplaced', 'yes'],
                               ['effects', ['font', ['size', 1.27, 1.27]], ['justify', just, 'bottom']],
                               ['uuid', Q(U(self.key, 'lbl', net, x, y))]])

    def noconnect(self, x, y):
        self.items.append(['no_connect', ['at', x, y], ['uuid', Q(U(self.key, 'nc', x, y))]])

    def text(self, s, x, y, size=1.5, bold=True):
        f = ['font', ['size', size, size]] + ([['bold', 'yes']] if bold else [])
        self.items.append(['text', Q(s), ['exclude_from_sim', 'no'], ['at', x, y, 0],
                           ['effects', f, ['justify', 'left', 'bottom']], ['uuid', Q(U(self.key, 'txt', s, x, y))]])

    def rect(self, x0, y0, x1, y1):
        self.items.append(['rectangle', ['start', x0, y0], ['end', x1, y1],
                           ['stroke', ['width', 0.254], ['type', 'dash']], ['fill', ['type', 'none']],
                           ['uuid', Q(U(self.key, 'rect', x0, y0))]])

    def symbol(self, ref, lib_id, x, y, value, fp, fields, dnp, pins_nets, ref_vis=True, rot=0):
        sym = self.sym(lib_id)
        is_power = ref.startswith('#')
        pl = [p for p in pins(sym) if p[0] in (0, 1)]
        xs = [p[4] for p in pl] or [0]
        ys = [p[5] for p in pl] or [0]
        if lib_id.startswith(('Device:', 'Connector:TestPoint', 'Jumper:')):
            rx, ry, vx, vy = x + 2.54, y - 1.27, x + 2.54, y + 1.27
            if lib_id.startswith('Jumper:'):
                rx, ry, vx, vy = x - 2.54, y - 3.81, x - 2.54, y + 2.54
        elif lib_id.startswith('Connector'):
            rx, ry = x - 2.54, y - max(ys) - 2.54
            vx, vy = x - 2.54, y - min(ys) + 2.54
        else:
            rx, ry = x + min(xs) + 2.54, y - max(ys) - 3.81
            vx, vy = x + min(xs) + 2.54, y - min(ys) + 3.81

        def P(name, val, px, py, hide):
            e = ['effects', ['font', ['size', 1.27, 1.27]], ['justify', 'left']]
            if hide:
                e.append(['hide', 'yes'])
            return ['property', Q(name), Q(val), ['at', round(px / 1.27) * 1.27, round(py / 1.27) * 1.27, 0], e]
        props = [P('Reference', ref, rx, ry, not ref_vis), P('Value', value, vx, vy, is_power),
                 P('Footprint', fp or prop(sym, 'Footprint'), x, y, True),
                 P('Datasheet', prop(sym, 'Datasheet') or '~', x, y, True),
                 P('Description', fields.get('desc') or prop(sym, 'Description'), x, y, True)]
        for k, fk in (('pn', 'PN'), ('mfr', 'Manufacturer'), ('lcsc', 'LCSC')):
            if fields.get(k):
                props.append(P(fk, fields[k], x, y, True))
        node = ['symbol', ['lib_id', Q(lib_id)], ['at', x, y, rot], ['unit', 1], ['exclude_from_sim', 'no'],
                ['in_bom', 'no' if is_power or lib_id.startswith(('Connector:TestPoint', 'Jumper:')) else 'yes'],
                ['on_board', 'no' if is_power else 'yes'],
                ['dnp', 'yes' if dnp else 'no'], ['uuid', Q(U(self.key, 'sym', ref))]] + props
        for p in pins(sym):
            node.append(['pin', Q(p[1]), ['uuid', Q(U(self.key, 'pin', ref, p[1]))]])
        node.append(['instances', ['project', Q(PROJECT), ['path', Q(inst_path(self.key)), ['reference', Q(ref)],
                                                         ['unit', 1]]]])
        self.items.append(node)
        for (u, num, name, etype, px, py, ang, hidden) in pl:
            ex, ey = pin_end(x, y, rot, None, px, py)
            net = pins_nets.get(num)
            if net is None:
                if etype != 'no_connect' and not hidden and not is_power:
                    self.noconnect(ex, ey)
                continue
            self.label(net, ex, ey, (pin_dir(rot, None, ang) + 180) % 360)

    def bbox(self, lib_id):
        ps = [p for p in pins(self.sym(lib_id)) if p[0] in (0, 1)]
        xs = [p[4] for p in ps] or [0]
        ys = [p[5] for p in ps] or [0]
        return min(xs), max(xs), min(ys), max(ys)

    def place_block(self, title, parts, ox, oy, width):
        """Big parts in a row (with room for labels), then small 2-pin parts in rows. Returns height."""
        def refkey(r):
            m = re.match(r'([A-Z#]+)(\d+)', r)
            return (m.group(1), int(m.group(2)))
        big = [r for r in parts if not design.PARTS[r]['lib'].startswith(('Device:', 'Connector:TestPoint'))]
        small = [r for r in parts if r not in big]
        big.sort(key=refkey)
        small.sort(key=refkey)
        self.text(title, ox + 2, oy + 4)
        x, y, row_h = ox + 22, oy + 12, 0
        for r in big:
            p = design.PARTS[r]
            x0, x1, y0, y1 = self.bbox(p['lib'])
            w = (x1 - x0) + 44
            if x + w > ox + width and x > ox + 22:
                x, y, row_h = ox + 22, y + row_h + 14, 0
            cx = round((x - x0) / G) * G
            cy = round((y + y1 + 6) / G) * G
            self.symbol(r, p['lib'], cx, cy, p['value'], p['fp'], p, p['dnp'], p['pins'])
            x += w
            row_h = max(row_h, (y1 - y0) + 14)
        if big:
            y += row_h + 12
        x = ox + 10
        step = 22.86
        for r in small:
            if x + step > ox + width:
                x, y = ox + 10, y + 24
            p = design.PARTS[r]
            cx, cy = round(x / G) * G, round((y + 10) / G) * G
            self.symbol(r, p['lib'], cx, cy, p['value'], p['fp'], p, p['dnp'], p['pins'])
            x += step
        if small:
            y += 24
        h = y - oy + 4
        self.rect(ox, oy, ox + width, oy + h)
        return h

    def flags(self, nets, ox, oy):
        self.text('PWR_FLAG (rails fed through jumpers / beads / connectors)', ox + 2, oy + 4, size=1.27)
        for i, n in enumerate(nets):
            cx = round((ox + 12 + (i % 8) * 24) / G) * G
            cy = round((oy + 16 + (i // 8) * 18) / G) * G
            self.symbol('#FLG%s%02d' % (self.key[0].upper(), i + 1), 'power:PWR_FLAG', cx, cy, 'PWR_FLAG', '', {},
                        False, {'1': n}, ref_vis=False)
        return 16 + 18 * ((len(nets) + 7) // 8)

    def write(self, path, title, paper='A3', extra=None, file_uuid=None):
        root = ['kicad_sch', ['version', 20250114], ['generator', Q('eeschema')], ['generator_version', Q('10.0')],
                ['uuid', Q(file_uuid or U('file', self.key))], ['paper', Q(paper)],
                ['title_block', ['title', Q(title)], ['date', Q('2026-12-05')], ['rev', Q('A')],
                 ['company', Q('OIH Designs')],
                 ['comment', 1, Q('AMCs_XIAO_board - generated by tools/build_sch.py')]],
                ['lib_symbols'] + list(self.lib_syms.values())]
        root += (extra or []) + self.items
        if self.key == 'root':
            root.append(['sheet_instances', ['path', Q('/'), ['page', Q('1')]]])
        root.append(['embedded_fonts', 'no'])
        with open(path, 'w', encoding='utf-8', newline='') as f:
            f.write(sexp.dump(root) + '\n')


# --------------------------------------------------------------------------- analog sheet (edit of v2)
# label occurrence index (1-based, VIN/Gnd/SDA/SCL labels in file order) -> new net; found by renaming each
# label uniquely and exporting a netlist (all v2 labels sit on exactly one pin group).
VIN_MAP = {3: 'VDD_AMC_V', 24: 'VDD_AMC_V', 39: 'VDD_AMC_V',        # R2 DIAG pull-up, Uv1.12, C17/C18
           19: 'VDD_AMC_I', 25: 'VDD_AMC_I', 22: 'VDD_AMC_I',       # R1 DIAG pull-up, Ui1.12, C8/C9
           44: 'VDD_ADC_V', 36: 'VDD_ADC_V',                        # U1.8, C22
           5: 'VDD_ADC_I', 23: 'VDD_ADC_I', 20: 'VDD_ADC_I',        # U2.8, C32, R18 (ADDR->VDD = 0x49)
           30: 'I2C_PU',                                            # R8/R9 4.7k bus pull-ups (JP5)
           21: 'I2C_VCC', 34: 'I2C_VCC'}                            # J3 Qwiic pin 2, J2 pin 1


# v2 fed BOTH AMCs into BOTH ADCs; rev A dedicates U1 to the voltage AMC and U2 to the current AMC
CROSS_PARTS = {'R5', 'R6', 'C23', 'C24', 'C25', 'R11', 'R12', 'C26', 'C27', 'C28'}
CROSS_LABELS = {('OutP_I', (196.85, 109.22)), ('OutN_I', (196.85, 116.84)),
                ('OutP_v', (191.77, 21.59)), ('OutN_v', (190.5, 29.21))}
UNUSED_AIN = (('U1', '6'), ('U1', '7'), ('U2', '4'), ('U2', '5'))   # ADS1115 DS: unused inputs may float


def pin_numbers(sym):
    return [p[1] for p in pins(sym)]


def prune_wires(items, pin_pts, extra=()):
    """Remove wires that end in nothing (repeat until stable) and junctions left with < 3 connections."""
    def key(x, y):
        return (round(float(x), 2), round(float(y), 2))
    anchors = {key(*p) for p in pin_pts}
    for e in list(items) + list(extra):
        if isinstance(e, list) and e[0] in ('label', 'global_label', 'hierarchical_label', 'no_connect'):
            at = sexp.find1(e, 'at')
            anchors.add(key(at[1], at[2]))

    def ends(w):
        pts = sexp.find1(w, 'pts')
        return [key(x[1], x[2]) for x in pts[1:]]

    def on_seg(p, a, b):
        if p in (a, b):
            return False
        if a[0] == b[0] == p[0]:
            return min(a[1], b[1]) < p[1] < max(a[1], b[1])
        if a[1] == b[1] == p[1]:
            return min(a[0], b[0]) < p[0] < max(a[0], b[0])
        return False
    wires = [e for e in items if isinstance(e, list) and e[0] == 'wire']
    while True:
        segs = [ends(w) for w in wires]
        drop = []
        for i, (a, b) in enumerate(segs):
            for p in (a, b):
                if p in anchors:
                    continue
                if any(p in segs[j] or on_seg(p, *segs[j]) for j in range(len(segs)) if j != i):
                    continue
                drop.append(i)
                break
        if not drop:
            break
        wires = [w for i, w in enumerate(wires) if i not in drop]
    segs = [ends(w) for w in wires]
    keep_w = {id(w) for w in wires}
    out = []
    for e in items:
        if isinstance(e, list) and e[0] == 'wire' and id(e) not in keep_w:
            continue
        if isinstance(e, list) and e[0] == 'junction':
            at = sexp.find1(e, 'at')
            p = key(at[1], at[2])
            n = sum((p in sg) + 2 * on_seg(p, *sg) for sg in segs) + (p in anchors)
            if n < 3:
                continue
        out.append(e)
    return out


def drop_orphan_labels(items, wires_from, pin_pts):
    """Labels left touching neither a wire nor a pin (their wire went with a removed part)."""
    def key(x, y):
        return (round(float(x), 2), round(float(y), 2))
    pts = {key(*p) for p in pin_pts}
    segs = []
    for w in wires_from:
        if isinstance(w, list) and w[0] == 'wire':
            xy = sexp.find1(w, 'pts')[1:]
            a, b = key(xy[0][1], xy[0][2]), key(xy[1][1], xy[1][2])
            segs.append((a, b))
            pts.update((a, b))

    def touches(p):
        if p in pts:
            return True
        for a, b in segs:
            if (a[0] == b[0] == p[0] and min(a[1], b[1]) <= p[1] <= max(a[1], b[1])) or                (a[1] == b[1] == p[1] and min(a[0], b[0]) <= p[0] <= max(a[0], b[0])):
                return True
        return False
    res = []
    for e in items:
        if isinstance(e, list) and e[0] in ('label', 'global_label'):
            at = sexp.find1(e, 'at')
            if not touches(key(at[1], at[2])):
                print('dropped orphan label', e[1], at[1:3])
                continue
        res.append(e)
    return res


def edit_analog(glob):
    t = sexp.parse(open(SRC_SCH, encoding='utf-8').read())[0]
    sh = Sheet('analog', glob)
    libsyms = sexp.find1(t, 'lib_symbols')
    for s in sexp.find(libsyms, 'symbol'):
        sh.lib_syms[str(s[1])] = s
    out = []
    k = 0
    inst = {}
    for e in t:
        if not isinstance(e, list):
            out.append(e)
            continue
        if e[0] == 'label' and e[1] in ('VIN', 'Gnd', 'SDA', 'SCL'):
            k += 1
            net = {'Gnd': 'GND', 'SDA': 'SDA', 'SCL': 'SCL'}.get(str(e[1])) or VIN_MAP[k]
            at = sexp.find1(e, 'at')
            sh.label(net, float(at[1]), float(at[2]), int(float(at[3])))
            sh.items[-1][sh.items[-1].index(sexp.find1(sh.items[-1], 'uuid'))] = sexp.find1(e, 'uuid')
            continue
        if e[0] == 'no_connect':
            at = sexp.find1(e, 'at')
            pos = (float(at[1]), float(at[2]))
            if pos == (256.54, 92.71):
                sh.label('ALERT_V', pos[0], pos[1], 0)       # R7 pin 2 (U1 = voltage ADC, 0x48)
                continue
            if pos == (256.54, 31.75):
                sh.label('ALERT_I', pos[0], pos[1], 0)       # R15 pin 2 (U2 = current ADC, 0x49)
                continue
        if e[0] == 'paper':
            e = ['paper', Q('A3')]
        if e[0] == 'uuid':
            e = ['uuid', Q(U('file', 'analog'))]
        if e[0] in ('sheet_instances', 'lib_symbols'):
            continue
        if e[0] in ('label',) and (str(e[1]), tuple(float(v) for v in sexp.find1(e, 'at')[1:3])) in CROSS_LABELS:
            continue
        if e[0] == 'symbol':
            ref = [p[2] for p in sexp.find(e, 'property') if p[1] == 'Reference'][0]
            if ref in CROSS_PARTS:
                continue
            ins = sexp.find1(e, 'instances')
            ins[1:] = [['project', Q(PROJECT), ['path', Q(inst_path('analog')), ['reference', Q(ref)], ['unit', 1]]]]
            if ref == 'R10':
                set_prop(e, 'Value', '0')
                set_prop(e, 'PN', '0805W8F0000T5E')
            if ref in ('C11', 'C21', 'C23', 'C25', 'C26', 'C28', 'C29', 'C31'):
                pass  # value/PN mismatch reported in README, left as drawn
            at = sexp.find1(e, 'at')
            m = sexp.find1(e, 'mirror')
            inst[ref] = (float(at[1]), float(at[2]), int(float(at[3])), str(m[1]) if m else None,
                         str(sexp.find1(e, 'lib_id')[1]))
        out.append(e)

    def end(ref, num):
        x, y, rot, mir, lid = inst[ref]
        for p in pins(sh.lib_syms[lid]):
            if p[1] == num:
                return pin_end(x, y, rot, mir, p[4], p[5]) + ((pin_dir(rot, mir, p[6]) + 180) % 360,)
        raise KeyError((ref, num))
    for ref, num, net in (('Uv1', '14', 'DIAG_V'), ('Ui1', '14', 'DIAG_I'),
                          ('U1', '1', 'ADDR_V'), ('U2', '1', 'ADDR_I'), ('J3', 'MP', 'GND')):
        ex, ey, ang = end(ref, num)
        sh.label(net, ex, ey, ang)

    pin_pts = [end(r, n)[:2] for r in inst for n in pin_numbers(sh.lib_syms[inst[r][4]])]
    out[:] = prune_wires(out, pin_pts, sh.items)
    out[:] = drop_orphan_labels(out, out, pin_pts)
    sh.items[:] = drop_orphan_labels(sh.items, out, pin_pts)
    for ref, num in UNUSED_AIN:
        ex, ey, _ = end(ref, num)
        sh.noconnect(ex, ey)

    # new parts in the free band below the v2 drawing
    parts = [r for r, p in design.PARTS.items() if p['sheet'] == 'analog']
    for keys, title, x, y, w in (
            (('branch', 'tp'), 'SUPPLY BRANCHES (0R/ferrite per IC - remove to disconnect an AMC), ADC HF decoupling, '
                               'AMC OUTPUT TEST PADS', 25, 168, 245),
            (('addr',), 'ADS1115 ADDRESS OPTIONS (fit ONE per ADC; R10 = GND -> 0x48, R18 = VDD -> 0x49)', 25, 214, 150)):
        sh.place_block(title, [r for r in parts if design.PARTS[r]['block'] in keys], x, y, w)
    notes = [
        'Copied from PCBDesigns/DualAMCBoard_v2 (2026-12-05).  Changes: VIN split -> VDD_ADC_V/I (via FB9/FB10 from 3V3_ADC) and',
        'VDD_AMC_V/I (via FB11/FB12 from the gated 3V3_AMP_V_SW / 3V3_AMP_I_SW); DIAG pull-ups R1/R2 now go to their own AMC VDD',
        '(TI: DIAG pull-up supply 0..VDD); ALERT/RDY exported through R7/R15; R10 4.7k -> 0R; J2/J3 VCC = I2C_VCC (JP6); J3 shield -> GND.',
        'U1 (0x48) = voltage ADC -> read AIN0-AIN1 (MUX 000).  U2 (0x49) = current ADC -> read AIN2-AIN3 (MUX 011).  The v2 cross',
        'paths (R5/R6/C23-C25 on U1, R11/R12/C26-C28 on U2) are removed: each ADC sees only its own AMC; unused AINs left open (TI).',
    ]
    for i, s in enumerate(notes):
        sh.text(s, 182, 219 + i * 4.2, size=1.27, bold=False)
    flag_nets = ['VDD_ADC_V', 'VDD_ADC_I', 'VDD_AMC_V', 'VDD_AMC_I']
    sh.flags(flag_nets, 182, 240)
    out_items = [e for e in out if not (isinstance(e, list) and e[0] in ('embedded_fonts',))]
    # header: everything up to (and incl.) paper; then lib_symbols; then the rest
    head = [e for e in out_items if not isinstance(e, list) or e[0] in ('version', 'generator', 'generator_version',
                                                                         'uuid', 'paper', 'title_block')]
    body = [e for e in out_items if isinstance(e, list) and e not in head]
    root = head[:1] + [x for x in head[1:] if isinstance(x, list)]
    root.append(['title_block', ['title', Q('Analog front end (DualAMCBoard_v2)')], ['date', Q('2026-12-05')],
                 ['rev', Q('A')], ['company', Q('OIH Designs')]])
    root.append(['lib_symbols'] + list(sh.lib_syms.values()))
    root += body + sh.items + [['embedded_fonts', 'no']]
    with open(os.path.join(PRJ, 'analog.kicad_sch'), 'w', encoding='utf-8', newline='') as f:
        f.write(sexp.dump(root) + '\n')


# --------------------------------------------------------------------------- generated sheets
BLOCKS = {
    'power': [
        ('in', 'INPUTS  - J4: EXT 5 V (SS34 OR-ing into XIAO VBUS/5V_SYS) and EXT 3.3 V (LM66100 ideal diode)', 0),
        ('ldo', 'TWO TPS7A2033P LDOs FROM 5V_SYS  (3V3_ADC low-noise, 3V3_AMP for the AMCs)', 0),
        ('sel', 'INSTRUMENTATION POWER SELECT  (JP1 shunts: 1-3 & 2-4 = LDOs, 3-5 & 4-6 = EXT 3.3 V; never both)', 1),
        ('gateV', 'AMC3330 (VOLTAGE) SUPPLY GATE  - D8 -> AMP_V_EN, default OFF', 1),
        ('gateI', 'AMC3301/3302 (CURRENT) SUPPLY GATE  - D9 -> AMP_I_EN, default OFF', 1),
        ('tp', 'POWER RAIL TEST PADS', 0),
    ],
    'mcu': [
        ('xiao', 'XIAO (socketed, USB-C to board edge)  - verified pin map, see README', 0),
        ('i2c', 'I2C: BSS138 isolator (MCU side) + bus pull-up / power jumpers', 1),
        ('uart', 'UART HEADER (3.3 V logic)', 0),
        ('misc', 'MISC HEADER (3.3 V logic): trigger, amp enables, ALERT/RDY, DIAG', 1),
        ('tp', 'SIGNAL TEST PADS', 0),
    ],
}

TITLES = {'power': 'Power: 5 V input, LDOs, instrumentation power select, AMC load switches',
          'mcu': 'MCU (Seeed XIAO) and external interfaces'}

FLAGS = {'power': ['GND', '5V_SYS', 'EXT_5V_IN', 'EXT_3V3_IN', '5V_LDO_ADC', '5V_LDO_AMP', '3V3_ADC', '3V3_AMP'],
         'mcu': []}


def build_generated(key, glob):
    sh = Sheet(key, glob)
    cols = [[15, 30], [215, 30]]
    colw = 190
    for bk, title, ci in BLOCKS[key]:
        prt = [r for r, p in design.PARTS.items() if p['sheet'] == key and p['block'] == bk]
        if not prt:
            continue
        ox, oy = cols[ci]
        h = sh.place_block(title, prt, ox, oy, colw)
        cols[ci][1] = oy + h + 8
    if FLAGS[key]:
        ci = 0 if cols[0][1] < cols[1][1] else 1
        h = sh.flags(FLAGS[key], cols[ci][0], cols[ci][1])
        cols[ci][1] += h + 6
    bottom = max(c[1] for c in cols)
    sh.write(os.path.join(PRJ, dict((k, f) for k, _, f, _ in SHEETS)[key]), TITLES[key],
             paper='A3' if bottom < 262 else 'A2')
    return max(c[1] for c in cols)


ROOT_NOTES = [
    'AMCs_XIAO_board rev A - isolated V + I measurement board, Seeed XIAO (ESP32-S3 default) socketed.  See README.md for',
    'the power-distribution diagram, verified pin map, BOM, layout rules, sequencing, backfeed analysis and bring-up.',
    '',
    'POWER: 5V_SYS = XIAO pin 14 (= USB VBUS, no diode on the XIAO) OR EXT 5 V through SS34.  Two TPS7A2033P LDOs from 5V_SYS:',
    '   3V3_ADC (both ADS1115) and 3V3_AMP -> TPS22918 load switches -> 3V3_AMP_V_SW / 3V3_AMP_I_SW (one per AMC).',
    '   3V3_MCU = the XIAO\'s own 3.3 V (SGM6029 buck on the S3, 600 mA) - feeds only pull-ups / isolator gates.',
    '   JP1 selects LDOs or EXT 3.3 V (LM66100 ideal diode) for BOTH instrumentation rails; outputs are never paralleled.',
    'GATING: D8 -> AMP_V_EN, D9 -> AMP_I_EN (1k series), 4.7k pull-downs = OFF through reset/boot.  JP2/JP3 force ON.',
    'XIAO PINS: D0 DIAG_V  D1 ALERT_V  D2 ALERT_I  D3 TRIG  D4 SDA  D5 SCL  D6 TX  D7 RX  D8 AMP_V_EN  D9 AMP_I_EN  D10 DIAG_I',
    '   (changed from the brief: ALERTs on D1/D2 and TRIG on D3 because RA4M1 D0=P014 and D10=P109 have no IRQ).',
    'I2C: both ADS1115 on one bus; BSS138 isolator disconnects an unpowered / absent XIAO (JP4 cut = always disconnected).',
    '   4.7k bus pull-ups to 3V3_ADC via JP5.  ADS1115 SDA/SCL/ADDR/ALERT are 5.5 V-tolerant, never clamp to VDD.',
    'ISOLATION: the AMC high sides (HGND of Ui1 and of Uv1) are separate floating nets - never join them to GND or each other.',
]


def build_root():
    sh = Sheet('root', set())
    extra = []
    x0, y0 = 30, 40
    for i, (key, name, fname, page) in enumerate(SHEETS):
        x, y = x0 + i * 80, y0
        w, h = 60, 30
        extra.append(['sheet', ['at', x, y], ['size', w, h], ['exclude_from_sim', 'no'], ['in_bom', 'yes'],
                      ['on_board', 'yes'], ['dnp', 'no'], ['fields_autoplaced', 'yes'],
                      ['stroke', ['width', 0.1524], ['type', 'solid']], ['fill', ['color', 0, 0, 0, 0.0]],
                      ['uuid', Q(SHEET_UUID[key])],
                      ['property', Q('Sheetname'), Q(name), ['at', x, y - 0.7116, 0],
                       ['effects', ['font', ['size', 1.27, 1.27]], ['justify', 'left', 'bottom']]],
                      ['property', Q('Sheetfile'), Q(fname), ['at', x, y + h + 0.5846, 0],
                       ['effects', ['font', ['size', 1.27, 1.27]], ['justify', 'left', 'top']]],
                      ['instances', ['project', Q(PROJECT), ['path', Q('/' + ROOT_UUID), ['page', Q(page)]]]]])
    for i, s in enumerate(ROOT_NOTES):
        sh.text(s, 30, 90 + i * 5, size=1.5, bold=(i == 0))
    sh.write(os.path.join(PRJ, PROJECT + '.kicad_sch'), 'AMCs_XIAO_board - isolated V/I meter, XIAO MCU + power',
             paper='A3', extra=extra, file_uuid=ROOT_UUID)


def write_project_files():
    pro = json.load(open(SRC_PRO, encoding='utf-8'))
    pro['meta']['filename'] = PROJECT + '.kicad_pro'
    pro['sheets'] = [[ROOT_UUID, 'Root']] + [[SHEET_UUID[k], n] for k, n, *_ in SHEETS]
    # low-side supply nets get 0.4 mm tracks (Default stays 0.2 mm / 0.2 mm clearance)
    ns = pro['net_settings']
    dflt = [c for c in ns['classes'] if c['name'] == 'Default'][0]
    pwr = dict(dflt, name='Power', track_width=0.4, priority=0, pcb_color='rgba(0, 0, 0, 0.000)')
    ns['classes'] = [dflt, pwr]
    ns['netclass_patterns'] = [{'netclass': 'Power', 'pattern': pat} for pat in
                               ('5V_SYS', 'EXT_5V_IN', '*5V_LDO_*', '*/LDO_*', '3V3_*', '*/3V3_*', 'EXT_3V3*', '*/EXT_3V3',
                                '*VDD_ADC_*', '*VDD_AMC_*', '*I2C_VCC', '*UART_VCC')]
    s = json.dumps(pro, indent=2)
    s = s.replace('DualAMCBoard_v2', PROJECT)
    open(os.path.join(PRJ, PROJECT + '.kicad_pro'), 'w', encoding='utf-8', newline='\n').write(s + '\n')
    open(os.path.join(PRJ, 'sym-lib-table'), 'w', newline='\n').write(
        '(sym_lib_table\n\t(version 7)\n\t(lib (name "AMCs_XIAO")(type "KiCad")(uri "${KIPRJMOD}/AMCs_XIAO.kicad_sym")'
        '(options "")(descr "AMCs_XIAO_board project symbols"))\n)\n')
    open(os.path.join(PRJ, 'fp-lib-table'), 'w', newline='\n').write(
        '(fp_lib_table\n\t(version 7)\n\t(lib (name "AMCs_XIAO")(type "KiCad")(uri "${KIPRJMOD}/AMCs_XIAO.pretty")'
        '(options "")(descr "AMCs_XIAO_board project footprints (XIAO socket)"))\n)\n')
    bp = os.path.join(PRJ, '.backplane.json')
    cfg = json.load(open(bp)) if os.path.exists(bp) else {}
    cfg['project'] = PROJECT + '.kicad_pro'
    json.dump(cfg, open(bp, 'w'), indent=2)


def global_nets():
    """Nets that appear on more than one sheet (analog nets are given explicitly)."""
    analog = {'GND', 'SDA', 'SCL', 'I2C_VCC', 'I2C_PU', 'ALERT_V', 'ALERT_I', 'DIAG_V', 'DIAG_I'}
    per = {'analog': set(analog)}
    for r, p in design.PARTS.items():
        per.setdefault(p['sheet'], set()).update(p['pins'].values())
    g = set()
    keys = list(per)
    for i, a in enumerate(keys):
        for b in keys[i + 1:]:
            g |= per[a] & per[b]
    return g | {'GND'}


if __name__ == '__main__':
    build_project_lib()
    glob = global_nets()
    edit_analog(glob)
    for k in ('power', 'mcu'):
        build_generated(k, glob)
    build_root()
    write_project_files()
    print('global nets:', sorted(glob))
