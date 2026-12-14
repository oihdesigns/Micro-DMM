"""Read copper geometry from the live USB_Breaker.kicad_pcb (KiCad 10.99 bp.13.5 format: footprint
(transform (translate) (rotate)), pad `at` footprint-local with an absolute angle, nets by name).

    items = load()          # list of dict(kind, net, layers, geom, ref, pad, x, y, w, h)
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sexp  # noqa: E402
from shapely.geometry import Point, LineString, box  # noqa: E402
from shapely import affinity  # noqa: E402

PCB = os.path.join(HERE, '..', 'USB_Breaker.kicad_pcb')
COPPER = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')


def rot(dx, dy, a):
    r = math.radians(a)
    return dx * math.cos(r) + dy * math.sin(r), -dx * math.sin(r) + dy * math.cos(r)


def _layers(node):
    lay = sexp.find1(node, 'layers')
    if not lay:
        l1 = sexp.find1(node, 'layer')
        return [str(l1[1])] if l1 else []
    out = []
    for l in lay[1:]:
        l = str(l)
        if l in ('*.Cu', 'F&B.Cu'):
            out += list(COPPER)
        elif l in COPPER:
            out.append(l)
    return out


def _net(node):
    n = sexp.find1(node, 'net')
    if not n or len(n) < 2:
        return ''
    return str(n[-1]) if not str(n[1]).lstrip('-').isdigit() or len(n) > 2 else str(n[1])


def load(path=PCB):
    t = sexp.parse(open(path, encoding='utf-8').read())[0]
    items = []
    for fp in sexp.find(t, 'footprint'):
        tr = sexp.find1(fp, 'transform')
        if tr:
            tx, ty = float(sexp.find1(tr, 'translate')[1]), float(sexp.find1(tr, 'translate')[2])
            ra = float((sexp.find1(tr, 'rotate') or [0, 0])[1])
        else:
            at = sexp.find1(fp, 'at')
            tx, ty, ra = float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0
        ref = ''
        for pr in sexp.find(fp, 'property'):
            if pr[1] == 'Reference':
                ref = str(pr[2])
        for pad in sexp.find(fp, 'pad'):
            at = sexp.find1(pad, 'at')
            sz = sexp.find1(pad, 'size')
            lx, ly = float(at[1]), float(at[2])
            pa = float(at[3]) if len(at) > 3 else ra
            rx, ry = rot(lx, ly, ra)
            x, y = tx + rx, ty + ry
            w, h = float(sz[1]), float(sz[2])
            shape = str(pad[3])
            if shape == 'circle':
                g = Point(x, y).buffer(w / 2)
            else:
                g = affinity.rotate(box(x - w / 2, y - h / 2, x + w / 2, y + h / 2), -pa, origin=(x, y))
            kind = str(pad[2])
            lays = _layers(pad)
            if kind in ('thru_hole', 'np_thru_hole'):
                dr = sexp.find1(pad, 'drill')
                d = max([float(v) for v in dr[1:] if not isinstance(v, list) and v != 'oval'] or [0])
                if kind == 'np_thru_hole':
                    g = Point(x, y).buffer(max(w, h, d) / 2)
                lays = list(COPPER)
                g = g.buffer(0.15)    # hole-to-hole margin for new vias
            items.append(dict(kind='pad', ptype=kind, net=_net(pad), layers=lays, geom=g, ref=ref,
                              pad=str(pad[1]), x=x, y=y, w=w, h=h, angle=pa, fx=tx, fy=ty))
    for s in sexp.find(t, 'segment'):
        st, en = sexp.find1(s, 'start'), sexp.find1(s, 'end')
        w = float(sexp.find1(s, 'width')[1])
        items.append(dict(kind='track', net=_net(s), layers=_layers(s),
                          geom=LineString([(float(st[1]), float(st[2])), (float(en[1]), float(en[2]))]).buffer(w / 2)))
    for v in sexp.find(t, 'via'):
        at = sexp.find1(v, 'at')
        size = float(sexp.find1(v, 'size')[1])
        items.append(dict(kind='via', net=_net(v), layers=list(COPPER), x=float(at[1]), y=float(at[2]),
                          geom=Point(float(at[1]), float(at[2])).buffer(size / 2)))
    return items
