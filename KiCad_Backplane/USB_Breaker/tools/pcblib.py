"""Shared PCB helpers: footprint loading, placed pad geometry, s-expression item builders."""
import copy
import math
import os
import sys
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.abspath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import sexp  # noqa: E402
from sexp import Q  # noqa: E402
import design  # noqa: E402

FPROOT = 'C:/Program Files/KiCad/10.0/share/kicad/footprints'
NS = uuid.UUID('c3e1a7f0-6b2d-4a95-8e14-0d7f5b3c9a21')
_fp_cache = {}


def uid(*k):
    return Q(str(uuid.uuid5(NS, '/'.join(map(str, k)))))


def load_fp(fpid):
    if fpid not in _fp_cache:
        lib, name = fpid.split(':')
        if lib == 'USB_Breaker':
            path = os.path.join(PRJ, 'USB_Breaker.pretty', name + '.kicad_mod')
        else:
            path = os.path.join(FPROOT, lib + '.pretty', name + '.kicad_mod')
        _fp_cache[fpid] = sexp.parse(open(path, encoding='utf-8').read())[0]
    return copy.deepcopy(_fp_cache[fpid])


def rot(dx, dy, a):
    r = math.radians(a)
    return dx * math.cos(r) + dy * math.sin(r), -dx * math.sin(r) + dy * math.cos(r)


def pads_of(ref, P):
    """[(num, x, y, w, h, kind, drill)] absolute; w/h rotated for 90-degree multiples."""
    part = design.PARTS[ref]
    x, y, a = P[ref]
    fp = load_fp(part['fp'])
    out = []
    for p in sexp.find(fp, 'pad'):
        at = sexp.find1(p, 'at')
        sz = sexp.find1(p, 'size')
        dx, dy = float(at[1]), float(at[2])
        rx, ry = rot(dx, dy, a)
        w, h = float(sz[1]), float(sz[2])
        pa = (float(at[3]) if len(at) > 3 else 0) + a
        if round(pa) % 180 == 90:
            w, h = h, w
        dr = sexp.find1(p, 'drill')
        drill = 0
        if dr:
            vals = [float(v) for v in dr[1:] if not isinstance(v, list) and v != 'oval']
            drill = max(vals) if vals else 0
        out.append((str(p[1]), round(x + rx, 4), round(y + ry, 4), w, h, p[2], drill))
    return out


def pad_xy(ref, num, P):
    for (n, x, y, *_r) in pads_of(ref, P):
        if n == num:
            return x, y
    raise KeyError((ref, num))


def courtyard(ref, P):
    """Axis-aligned courtyard box (x0, y0, x1, y1) in board coordinates."""
    part = design.PARTS[ref]
    x, y, a = P[ref]
    fp = load_fp(part['fp'])
    xs, ys = [], []
    for e in fp:
        if isinstance(e, list) and e and e[0] in ('fp_line', 'fp_rect', 'fp_poly', 'fp_circle'):
            lay = sexp.find1(e, 'layer')
            if not lay or 'CrtYd' not in str(lay[1]):
                continue
            pts = []
            if e[0] == 'fp_circle':
                c = sexp.find1(e, 'center')
                en = sexp.find1(e, 'end')
                cx, cy = float(c[1]), float(c[2])
                rr = math.hypot(float(en[1]) - cx, float(en[2]) - cy)
                pts += [(cx - rr, cy - rr), (cx + rr, cy + rr), (cx - rr, cy + rr), (cx + rr, cy - rr)]
            for k in ('start', 'end') if e[0] != 'fp_circle' else ():
                s = sexp.find1(e, k)
                if s:
                    pts.append((float(s[1]), float(s[2])))
            ptl = sexp.find1(e, 'pts')
            if ptl:
                pts += [(float(q[1]), float(q[2])) for q in sexp.find(ptl, 'xy')]
            for (px, py) in pts:
                rx, ry = rot(px, py, a)
                xs.append(x + rx)
                ys.append(y + ry)
    if not xs:
        pp = pads_of(ref, P)
        if not pp:
            return (x - 1.6, y - 1.6, x + 1.6, y + 1.6)
        xs = [q[1] - q[3] / 2 for q in pp] + [q[1] + q[3] / 2 for q in pp]
        ys = [q[2] - q[4] / 2 for q in pp] + [q[2] + q[4] / 2 for q in pp]
    return (min(xs), min(ys), max(xs), max(ys))


def seg(x0, y0, x1, y1, w, layer, code, tag=''):
    return ['segment', ['start', round(x0, 4), round(y0, 4)], ['end', round(x1, 4), round(y1, 4)], ['width', w],
            ['layer', Q(layer)], ['net', code], ['uuid', uid('seg', tag, layer, x0, y0, x1, y1)]]


def via(x, y, code, size=0.6, drill=0.3, tag=''):
    return ['via', ['at', round(x, 4), round(y, 4)], ['size', size], ['drill', drill], ['layers', Q('F.Cu'), Q('B.Cu')],
            ['net', code], ['uuid', uid('via', tag, x, y)]]


def poly_pts(coords):
    return ['pts'] + [['xy', round(x, 4), round(y, 4)] for (x, y) in coords]


def zone(net, code, layers, coords_list, prio=0, solid=True, name=None, clearance=0.25, min_th=0.2, tag=''):
    """coords_list: list of rings (outer polygons); each becomes a separate (polygon) entry."""
    z = ['zone', ['net', code], ['net_name', Q(net)], ['layers'] + [Q(l) for l in layers],
         ['uuid', uid('zone', net, tag, *layers)]]
    if name:
        z.append(['name', Q(name)])
    z += [['hatch', 'edge', 0.5], ['priority', prio],
          ['connect_pads'] + (['yes'] if solid else []) + [['clearance', clearance]], ['min_thickness', min_th],
          ['filled_areas_thickness', 'no'], ['fill', 'yes', ['thermal_gap', 0.3], ['thermal_bridge_width', 0.4]]]
    for c in coords_list:
        z.append(['polygon', poly_pts(c)])
    return z


def keepout(name, layers, coords, tracks=False, vias=False, pads=False, pours=True, footprints=False):
    return ['zone', ['net', 0], ['net_name', Q('')], ['layers'] + [Q(l) for l in layers], ['uuid', uid('ko', name)],
            ['name', Q(name)], ['hatch', 'edge', 0.5], ['connect_pads', ['clearance', 0]], ['min_thickness', 0.25],
            ['filled_areas_thickness', 'no'],
            ['keepout', ['tracks', 'not_allowed' if tracks else 'allowed'], ['vias', 'not_allowed' if vias else 'allowed'],
             ['pads', 'not_allowed' if pads else 'allowed'], ['copperpour', 'not_allowed' if pours else 'allowed'],
             ['footprints', 'not_allowed' if footprints else 'allowed']],
            ['placement', ['enabled', 'no'], ['sheetname', Q('')]],
            ['fill', ['thermal_gap', 0.5], ['thermal_bridge_width', 0.5]],
            ['polygon', poly_pts(coords)]]


def gtext(s, x, y, size=1.0, layer='F.SilkS', ang=0, bold=False, just=None, mirror=False):
    f = ['font', ['size', size, size], ['thickness', round(size * (0.2 if bold else 0.15), 3)]]
    j = ([just] if just else []) + (['mirror'] if mirror else [])
    eff = ['effects', f] + ([['justify'] + j] if j else [])
    return ['gr_text', Q(s), ['at', x, y, ang], ['layer', Q(layer)], ['uuid', uid('txt', s, x, y, layer)], eff]


def gline(x0, y0, x1, y1, layer='F.SilkS', w=0.15):
    return ['gr_line', ['start', x0, y0], ['end', x1, y1], ['stroke', ['width', w], ['type', 'default']],
            ['layer', Q(layer)], ['uuid', uid('ln', layer, x0, y0, x1, y1)]]


def grect(x0, y0, x1, y1, layer='F.SilkS', w=0.15):
    return ['gr_rect', ['start', x0, y0], ['end', x1, y1], ['stroke', ['width', w], ['type', 'default']],
            ['fill', 'no'], ['layer', Q(layer)], ['uuid', uid('rect', layer, x0, y0, x1, y1)]]
