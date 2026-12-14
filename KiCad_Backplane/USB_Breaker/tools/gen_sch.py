"""Generate the USB_Breaker hierarchical schematic + project files from design.py.

  USB_Breaker.kicad_sch   root: one sheet symbol per functional section (spec section 26) + design notes
  <section>.kicad_sch     generated: a global label exactly on every connected pin end (no wires), no-connect
                          flags on unused pins, titled dashed blocks, PWR_FLAGs where a rail has no driver.

All labels are global labels, so every net name is the plain design.py name on every sheet and in the PCB.
UUIDs are uuid5-stable, so re-running regenerates identical files.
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

PROJECT = 'USB_Breaker'
STOCK = 'C:/Program Files/KiCad/10.0/share/kicad/symbols'
PRJ_LIB = os.path.join(PRJ, 'USB_Breaker.kicad_sym')
TEMPLATE_PRO = os.path.join(PRJ, '..', 'AMCs_XIAO', 'AMCs_XIAO_board', 'AMCs_XIAO_board.kicad_pro')
NS = uuid.UUID('5d8e2b71-0c3a-4e9f-8b16-2f4a7c9d1e33')
G = 2.54
DATE = '2026-12-13'


def U(*k):
    return str(uuid.uuid5(NS, '/'.join(map(str, k))))


ROOT_UUID = U('root')
SHEETS = [  # key, sheet name, file, title
    ('host', 'USB-C host interface', 'host.kicad_sch', 'USB-C host interface (UFP), upstream ESD'),
    ('power', 'Power management', 'power.kicad_sch', 'Power: EXT 5 V input, TPS2116 mux, 3.3 V LDO'),
    ('hub', 'USB hub', 'hub.kicad_sch', 'USB2512B hub: strap configuration, optional SMBus'),
    ('mcu', 'RP2040 controller', 'mcu.kicad_sch', 'RP2040 minimal design, flash, BOOTSEL / RESET, SWD'),
    ('relays', 'USB relay bank', 'relays.kicad_sch', 'USB relay bank K1-K3, drivers, DUT USB-A (isolated domain)'),
    ('meas', 'INA228 measurement', 'meas.kicad_sch', 'DUT port power switch, 50 mR shunt, INA228'),
    ('aux', 'Aux relay and drivers', 'aux.kicad_sch', 'Auxiliary relay K4 + external relay drivers AUX1-4'),
    ('ui', 'Buttons and indicators', 'ui.kicad_sch', 'Buttons and indicators'),
    ('exp', 'Expansion and debug', 'exp.kicad_sch', 'Expansion header (HOST REFERENCED), mounting'),
]
SHEET_UUID = {k: U('sheet', k) for k, *_ in SHEETS}
BLOCKS = {
    'host': [('conn', 'J1 USB-C (sink: 5.1k Rd on CC1 and CC2), USBLC6 ESD, VBUS TVS', 0)],
    'power': [('ext', 'EXT 5 V: reverse-polarity P-FET, TVS, presence divider', 0),
              ('mux', 'TPS2116 priority mux: EXT_5V (VIN1) else HOST_VBUS (VIN2) -> SYS_5V', 1),
              ('ldo', 'SYS_3V3: AP7361C-33E 1 A LDO, POWER LED', 1), ('tp', 'Test points', 0)],
    'hub': [('hub', 'USB2512B: port 1 = RP2040, port 2 = relay bank / USB-A', 0),
            ('cfg', 'Straps: CFG_SEL=00 default (no MCU needed); GP29 high at reset -> SMBus mode', 1),
            ('tp', 'Test points', 1)],
    'mcu': [('mcu', 'RP2040 + W25Q16JV + 12 MHz', 0), ('dec', 'RP2040 decoupling', 1),
            ('usb', 'USB 27R terminations (RP2040 <-> hub port 1)', 1), ('boot', 'BOOTSEL / RESET / SWD', 1),
            ('tp', 'Test points', 1)],
    'relays': [('k1', 'K1: GND + shield (NC = connected)', 0), ('k2', 'K2: VBUS + position feedback', 0),
               ('k3', 'K3: D+ / D-', 1), ('dut', 'DUT USB-A: ISOLATED DOMAIN (nothing here touches host GND)', 1),
               ('tp', 'Test points', 1)],
    'meas': [('sw', 'DUT port power: TPS25530-1 (ILIM 0.5 A host / 1.3 A EXT), hub + MCU enable', 0),
             ('ina', 'Kelvin shunt + INA228 (I2C0 0x40)', 1), ('tp', 'Test points', 1)],
    'aux': [('k4', 'K4 auxiliary relay -> J5 (floating dry contacts)', 0),
            ('ext', 'External relay drivers AUX1-4 -> J6', 1), ('tp', 'Test points', 0)],
    'ui': [('btn', 'Buttons (firmware debounced)', 0), ('led', 'Indicators (commanded state, NOT verified isolation)', 1)],
    'exp': [('exp', 'J7 expansion: HOST REFERENCED, 3.3 V only', 0), ('tp', 'Test points', 0),
            ('mech', 'M3 mounting holes (NPTH)', 1)],
}


# --------------------------------------------------------------------------- symbol libraries
_libs = {}


def _lib(libname):
    if libname not in _libs:
        path = PRJ_LIB if libname == PROJECT else os.path.join(STOCK, libname + '.kicad_sym')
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


def pins(sym):
    res = []
    for sub in sexp.find(sym, 'symbol'):
        unit = int(sub[1].split('_')[-2])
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


# --------------------------------------------------------------------------- sheet writer
class Sheet:
    def __init__(self, key):
        self.key = key
        self.items = []
        self.lib_syms = {}

    def sym(self, lib_id):
        if lib_id not in self.lib_syms:
            self.lib_syms[lib_id] = get_sym(lib_id)
        return self.lib_syms[lib_id]

    def label(self, net, x, y, ang):
        just = 'left' if ang in (0, 90) else 'right'
        self.items.append(['global_label', Q(net), ['shape', 'passive'], ['at', x, y, ang],
                           ['fields_autoplaced', 'yes'], ['effects', ['font', ['size', 1.27, 1.27]], ['justify', just]],
                           ['uuid', Q(U(self.key, 'glbl', net, x, y))],
                           ['property', Q('Intersheetrefs'), Q('${INTERSHEET_REFS}'), ['at', x, y, ang],
                            ['effects', ['font', ['size', 1.27, 1.27]], ['hide', 'yes']]]])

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

    def symbol(self, ref, lib_id, x, y, value, fp, fields, dnp, pins_nets, ref_vis=True):
        sym = self.sym(lib_id)
        is_power = ref.startswith('#')
        pl = [p for p in pins(sym) if p[0] in (0, 1)]
        xs = [p[4] for p in pl] or [0]
        ys = [p[5] for p in pl] or [0]
        if lib_id.startswith(('Device:', 'Connector:TestPoint', 'Switch:', 'Mechanical:')):
            rx, ry, vx, vy = x + 2.54, y - 1.27, x + 2.54, y + 1.27
        elif lib_id.startswith(('Connector', )):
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
        for k, fk in (('pn', 'MPN'), ('mfr', 'Manufacturer'), ('lcsc', 'LCSC')):
            if fields.get(k):
                props.append(P(fk, fields[k], x, y, True))
        excl = is_power or lib_id.startswith(('Connector:TestPoint', 'Mechanical:'))
        node = ['symbol', ['lib_id', Q(lib_id)], ['at', x, y, 0], ['unit', 1], ['exclude_from_sim', 'no'],
                ['in_bom', 'no' if excl else 'yes'], ['on_board', 'no' if is_power else 'yes'],
                ['dnp', 'yes' if dnp else 'no'], ['uuid', Q(sym_uuid(self.key, ref))]] + props
        for p in pins(sym):
            node.append(['pin', Q(p[1]), ['uuid', Q(U(self.key, 'pin', ref, p[1]))]])
        node.append(['instances', ['project', Q(PROJECT), ['path', Q('/%s/%s' % (ROOT_UUID, SHEET_UUID[self.key])),
                                                         ['reference', Q(ref)], ['unit', 1]]]])
        self.items.append(node)
        done = set()
        for (u, num, name, etype, px, py, ang, hidden) in pl:
            ex, ey = round(x + px, 4), round(y - py, 4)
            net = pins_nets.get(num)
            if (ex, ey) in done:
                continue           # stacked pins: one label
            if net is None:
                if etype != 'no_connect' and not hidden and not is_power:
                    self.noconnect(ex, ey)
                continue
            if hidden and not is_power:
                continue
            done.add((ex, ey))
            self.label(net, ex, ey, (ang + 180) % 360)

    def bbox(self, lib_id):
        ps = [p for p in pins(self.sym(lib_id)) if p[0] in (0, 1) and not p[7]]
        xs = [p[4] for p in ps] or [0]
        ys = [p[5] for p in ps] or [0]
        return min(xs), max(xs), min(ys), max(ys)

    def place_block(self, title, parts, ox, oy, width):
        def refkey(r):
            m = re.match(r'([A-Z#]+)(\d+)', r)
            return (m.group(1), int(m.group(2)))
        small_libs = ('Device:', 'Connector:TestPoint', 'Switch:', 'Mechanical:')
        big = sorted([r for r in parts if not design.PARTS[r]['lib'].startswith(small_libs)], key=refkey)
        small = sorted([r for r in parts if r not in big], key=refkey)
        self.text(title, ox + 2, oy + 4)
        x, y, row_h = ox + 30, oy + 12, 0
        for r in big:
            p = design.PARTS[r]
            x0, x1, y0, y1 = self.bbox(p['lib'])
            w = (x1 - x0) + 62
            if x + w > ox + width and x > ox + 30:
                x, y, row_h = ox + 30, y + row_h + 14, 0
            cx = round((x - x0) / G) * G
            cy = round((y + y1 + 6) / G) * G
            self.symbol(r, p['lib'], cx, cy, p['value'], p['fp'], p, p['dnp'], p['pins'])
            x += w
            row_h = max(row_h, (y1 - y0) + 14)
        if big:
            y += row_h + 12
        x = ox + 8
        step = 27.94
        for r in small:
            if x + step > ox + width:
                x, y = ox + 8, y + 24
            p = design.PARTS[r]
            cx, cy = round((x + 8) / G) * G, round((y + 10) / G) * G
            self.symbol(r, p['lib'], cx, cy, p['value'], p['fp'], p, p['dnp'], p['pins'])
            x += step
        if small:
            y += 24
        h = y - oy + 4
        self.rect(ox, oy, ox + width, oy + h)
        return h

    def flags(self, nets, ox, oy):
        self.text('PWR_FLAG (rails fed through connectors / passive devices)', ox + 2, oy + 4, size=1.27)
        for i, n in enumerate(nets):
            cx = round((ox + 14 + (i % 6) * 30) / G) * G
            cy = round((oy + 16 + (i // 6) * 16) / G) * G
            self.symbol('#FLG%s%02d' % (self.key.upper(), i + 1), 'power:PWR_FLAG', cx, cy, 'PWR_FLAG', '', {},
                        False, {'1': n}, ref_vis=False)
        return 16 + 16 * ((len(nets) + 5) // 6)

    def write(self, path, title, paper='A3', extra=None, file_uuid=None, notes=None):
        root = ['kicad_sch', ['version', 20250114], ['generator', Q('eeschema')], ['generator_version', Q('10.0')],
                ['uuid', Q(file_uuid or U('file', self.key))], ['paper', Q(paper)],
                ['title_block', ['title', Q(title)], ['date', Q(DATE)], ['rev', Q('A')], ['company', Q('OIH Designs')],
                 ['comment', 1, Q('USB_Breaker - generated by tools/gen_sch.py from tools/design.py')]],
                ['lib_symbols'] + list(self.lib_syms.values())]
        root += (extra or []) + self.items
        if self.key == 'root':
            root.append(['sheet_instances', ['path', Q('/'), ['page', Q('1')]]])
        root.append(['embedded_fonts', 'no'])
        with open(path, 'w', encoding='utf-8', newline='') as f:
            f.write(sexp.dump(root) + '\n')


def sym_uuid(key, ref):
    return U(key, 'sym', ref)


def flag_nets():
    """Nets with a power input pin but no power output pin, per sheet of first appearance."""
    drive = {}
    first = {}
    for ref, p in design.PARTS.items():
        sym = get_sym(p['lib'])
        types = {pp[1]: pp[3] for pp in pins(sym)}
        for pn, net in p['pins'].items():
            drive.setdefault(net, set()).add(types.get(pn, 'passive'))
            first.setdefault(net, p['sheet'])
    need = sorted(n for n, t in drive.items() if 'power_in' in t and 'power_out' not in t)
    per = {}
    for n in need:
        per.setdefault(first[n], []).append(n)
    return per


SHEET_NOTES = {
    'relays': ['Relays are NON-LATCHING, NC = DUT CONNECTED. Coil OFF (reset, boot, blank flash, power loss) = connected.',
               'Sequencing (firmware): connect = K1 (GND+shield) -> 15 ms -> K2 (VBUS, port switch held off by VBUS_INHIBIT)',
               '-> 15 ms -> release VBUS_INHIBIT (soft start) -> 15 ms -> K3 (D+/D-).  Disconnect = reverse order.',
               'K2 is closed and opened DRY: the TPS25530 output is off and quick-discharged before K2 moves.'],
    'meas': ['Kelvin: SENSE_P / SENSE_N are separate traces from the split sense pads of R42, routed as a pair to U9.',
             'Nothing but INA228 VBUS (~1 Mohm) loads DUT_VBUS_SENSED between the shunt and K2 (offset nulled by ZERO with K2 open).'],
    'hub': ['RESET_N is held 10 ms by R13/C22, can be pulled low by GP8, and by RUN through D4.',
            'Blank RP2040: GPIO pull-downs keep GP29 = 0 V so HUB_SDA/HUB_SCL straps read 0 -> CFG_SEL = 00 (internal default).',
            'Firmware SMBus option: GP29 high, pulse RESET_N, write config (e.g. HS_DISABLE), send USB_ATTACH.'],
}


def build_sheet(key, flags_per):
    sh = Sheet(key)
    cols = [[15, 30], [215, 30]]
    colw = 190
    for bk, title, ci in BLOCKS[key]:
        prt = [r for r, p in design.PARTS.items() if p['sheet'] == key and p['block'] == bk]
        if not prt:
            continue
        ox, oy = cols[ci]
        h = sh.place_block(title, prt, ox, oy, colw)
        cols[ci][1] = oy + h + 8
    leftover = [r for r, p in design.PARTS.items() if p['sheet'] == key and p['block'] not in [b for b, *_ in BLOCKS[key]]]
    assert not leftover, (key, leftover)
    if flags_per.get(key):
        ci = 0 if cols[0][1] <= cols[1][1] else 1
        h = sh.flags(flags_per[key], cols[ci][0], cols[ci][1])
        cols[ci][1] += h + 6
    ci = 0 if cols[0][1] <= cols[1][1] else 1
    for i, t in enumerate(SHEET_NOTES.get(key, [])):
        sh.text(t, cols[ci][0] + 2, cols[ci][1] + 6 + i * 4.5, size=1.27, bold=False)
    bottom = max(c[1] for c in cols) + 5 * len(SHEET_NOTES.get(key, []))
    fname, title = [(f, t) for k, n, f, t in SHEETS if k == key][0]
    sh.write(os.path.join(PRJ, fname), 'USB_Breaker - ' + title, paper='A3' if bottom < 262 else 'A2')
    return bottom


ROOT_NOTES = [
    'USB_Breaker rev A - programmable USB disconnect, DUT power monitor and relay controller (4-layer, JLCPCB).',
    'Host USB-C -> USB2512B hub: port 1 = on-board RP2040 (CDC), port 2 -> K1/K2/K3 NC contacts -> USB-A DUT port.',
    'DUT VBUS: SYS_5V -> TPS25530-1 (DUT_VBUS_PROTECTED) -> 50 mR shunt (DUT_VBUS_SENSED, INA228) -> K2 -> DUT_VBUS_ISOLATED.',
    'Isolation: every *_ISOLATED net and every K4_* contact net is a separate copper domain; see README "Isolation boundary".',
    'NC relays: the DUT is CONNECTED whenever coils are unpowered (reset, boot, blank flash, USB suspend, power loss).',
    'Power: SYS_5V = EXT_5V (priority) else HOST_VBUS via TPS2116; SYS_3V3 = AP7361C LDO.  Not a safety isolation device.',
    'RP2040 GPIO map, power budget, error budget, hub configuration, protocol and bring-up: README.md.',
]


def build_root():
    sh = Sheet('root')
    extra = []
    for i, (key, name, fname, title) in enumerate(SHEETS):
        x, y = 25 + (i % 5) * 75, 35 + (i // 5) * 45
        w, h = 60, 25
        extra.append(['sheet', ['at', x, y], ['size', w, h], ['exclude_from_sim', 'no'], ['in_bom', 'yes'],
                      ['on_board', 'yes'], ['dnp', 'no'], ['fields_autoplaced', 'yes'],
                      ['stroke', ['width', 0.1524], ['type', 'solid']], ['fill', ['color', 0, 0, 0, 0.0]],
                      ['uuid', Q(SHEET_UUID[key])],
                      ['property', Q('Sheetname'), Q(name), ['at', x, y - 0.7116, 0],
                       ['effects', ['font', ['size', 1.27, 1.27]], ['justify', 'left', 'bottom']]],
                      ['property', Q('Sheetfile'), Q(fname), ['at', x, y + h + 0.5846, 0],
                       ['effects', ['font', ['size', 1.27, 1.27]], ['justify', 'left', 'top']]],
                      ['instances', ['project', Q(PROJECT), ['path', Q('/' + ROOT_UUID), ['page', Q(str(i + 2))]]]]])
    for i, s in enumerate(ROOT_NOTES):
        sh.text(s, 25, 140 + i * 6, size=1.6, bold=(i == 0))
    sh.write(os.path.join(PRJ, PROJECT + '.kicad_sch'), 'USB_Breaker - USB disconnect / power monitor / relay controller',
             paper='A3', extra=extra, file_uuid=ROOT_UUID)


DRU = '''(version 1)
# Isolation boundary (spec section 19): DUT-domain and K4 floating copper keep >= 0.8 mm from everything else
(rule "dut_domain_to_host"
    (condition "A.NetClass == 'Isolated' && B.NetClass != 'Isolated' && B.Type != 'NPTH'")
    (constraint clearance (min 0.8mm)))
(rule "k4_contacts_between_poles"
    (condition "A.NetName == 'K4_*' && B.NetName == 'K4_*' && A.NetName != B.NetName")
    (constraint clearance (min 0.5mm)))
(rule "k4_vs_dut"
    (condition "A.NetName == 'K4_*' && B.NetName == '*_ISOLATED'")
    (constraint clearance (min 1.5mm)))
'''


def write_project_files():
    pro = json.load(open(TEMPLATE_PRO, encoding='utf-8'))
    pro['meta']['filename'] = PROJECT + '.kicad_pro'
    pro['sheets'] = [[ROOT_UUID, 'Root']] + [[SHEET_UUID[k], n] for k, n, *_ in SHEETS]
    ds = pro['board']['design_settings']
    ds['rules']['min_track_width'] = 0.127
    ds['rules']['min_clearance'] = 0.127
    ds['rules']['min_via_diameter'] = 0.45
    ds['rules']['min_through_hole_diameter'] = 0.2
    ds['rules']['min_copper_edge_clearance'] = 0.3
    ds['track_widths'] = [0.0, 0.15, 0.2, 0.28, 0.4, 0.6, 1.0]
    ds['via_dimensions'] = [{'diameter': 0.0, 'drill': 0.0}, {'diameter': 0.5, 'drill': 0.25},
                            {'diameter': 0.6, 'drill': 0.3}, {'diameter': 0.8, 'drill': 0.4}]
    ds['diff_pair_dimensions'] = [{'gap': 0.0, 'via_gap': 0.0, 'width': 0.0}, {'gap': 0.17, 'via_gap': 0.25, 'width': 0.28}]
    ns = pro['net_settings']
    dflt = [c for c in ns['classes'] if c['name'] == 'Default'][0]
    dflt.update(track_width=0.2, clearance=0.15, via_diameter=0.5, via_drill=0.25)
    pwr = dict(dflt, name='Power', track_width=0.5, clearance=0.2, via_diameter=0.6, via_drill=0.3, priority=1)
    usb = dict(dflt, name='USB', track_width=0.28, clearance=0.15, diff_pair_width=0.28, diff_pair_gap=0.17, priority=0)
    iso = dict(dflt, name='Isolated', track_width=0.4, clearance=0.2, via_diameter=0.6, via_drill=0.3, priority=2)
    ns['classes'] = [dflt, pwr, usb, iso]
    ns['netclass_patterns'] = (
        [{'netclass': 'Power', 'pattern': p} for p in ('HOST_VBUS', 'EXT_IN', 'EXT_5V', 'SYS_5V',
                                                         'DUT_VBUS_PROTECTED', 'DUT_VBUS_SENSED', 'K?_COIL',
                                                         'AUX?_OUT')] +
        [{'netclass': 'USB', 'pattern': p} for p in ('USB_UP_D?', 'USB_DN?_D?', 'RP_USB_D?')] +
        [{'netclass': 'Isolated', 'pattern': p} for p in ('*_ISOLATED', 'K4_NC?', 'K4_NO?', 'K4_COM?')])
    s = json.dumps(pro, indent=2).replace('AMCs_XIAO_board', PROJECT)
    open(os.path.join(PRJ, PROJECT + '.kicad_pro'), 'w', encoding='utf-8', newline='\n').write(s + '\n')
    open(os.path.join(PRJ, 'sym-lib-table'), 'w', newline='\n').write(
        '(sym_lib_table\n\t(version 7)\n\t(lib (name "USB_Breaker")(type "KiCad")(uri "${KIPRJMOD}/USB_Breaker.kicad_sym")'
        '(options "")(descr "USB_Breaker project symbols"))\n)\n')
    open(os.path.join(PRJ, 'fp-lib-table'), 'w', newline='\n').write(
        '(fp_lib_table\n\t(version 7)\n\t(lib (name "USB_Breaker")(type "KiCad")(uri "${KIPRJMOD}/USB_Breaker.pretty")'
        '(options "")(descr "USB_Breaker project footprints"))\n)\n')
    open(os.path.join(PRJ, PROJECT + '.kicad_dru'), 'w', newline='\n').write(DRU)
    bp = os.path.join(PRJ, '.backplane.json')
    cfg = json.load(open(bp)) if os.path.exists(bp) else {}
    cfg['project'] = PROJECT + '.kicad_pro'
    json.dump(cfg, open(bp, 'w'), indent=2)


if __name__ == '__main__':
    fl = flag_nets()
    for k, *_ in SHEETS:
        b = build_sheet(k, fl)
        print('%-7s bottom %.0f' % (k, b))
    build_root()
    write_project_files()
    print('PWR_FLAG nets:', fl)
