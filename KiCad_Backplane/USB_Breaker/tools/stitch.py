"""Plane vias: one via (+ short stub) next to every SMD pad on a plane net, placed before signal routing.

GND -> In1 + B.Cu host planes, SYS_3V3 -> In2 plane.  (DUT_GND_ISOLATED vias are placed by isolation.py.)
Candidates are tried on rings around the pad; a via is accepted when it clears every other-net pad / track / via by
CLR, stays out of the domain keep-out (iso + K4 grown) and off the board edge.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from shapely.geometry import Point, box, LineString  # noqa: E402
from shapely.strtree import STRtree  # noqa: E402
import design  # noqa: E402
import isolation  # noqa: E402
from pcblib import pads_of, seg, via  # noqa: E402
from place import P, X0, Y0, W, H  # noqa: E402

PLANE_NETS = {'GND': 0.45, 'SYS_3V3': 0.45}    # net -> via size (drill 0.2)
CLR = 0.17
TO_EP = {('U5', '19'), ('U4', '11')}            # QFN GND pins tied straight into the exposed pad
NO_VIA = {'J2', 'J4', 'J5', 'J6', 'J7', 'J3', 'H1', 'H2', 'H3', 'H4'}


def obstacles(fixed_items):
    geoms, nets = [], []
    for ref in design.PARTS:
        part = design.PARTS[ref]
        for (num, x, y, w, h, kind, drill) in pads_of(ref, P):
            net = part['pins'].get(num, '#nc' if kind != 'np_thru_hole' else '#npth')
            if kind in ('thru_hole', 'np_thru_hole'):
                g = Point(x, y).buffer(max(w, h, drill) / 2)
            else:
                g = box(x - w / 2, y - h / 2, x + w / 2, y + h / 2)
            geoms.append(g)
            nets.append(net)
    for it in fixed_items:
        if it[0] == 'segment':
            s = [e for e in it if isinstance(e, list)]
            st = [e for e in s if e[0] == 'start'][0]
            en = [e for e in s if e[0] == 'end'][0]
            w = [e for e in s if e[0] == 'width'][0][1]
            geoms.append(LineString([(st[1], st[2]), (en[1], en[2])]).buffer(w / 2))
            nets.append('#fixed')
        elif it[0] == 'via':
            at = [e for e in it if isinstance(e, list) and e[0] == 'at'][0]
            sz = [e for e in it if isinstance(e, list) and e[0] == 'size'][0][1]
            geoms.append(Point(at[1], at[2]).buffer(sz / 2))
            nets.append('#fixed')
    return geoms, nets


def plane_vias(nc, fixed_items):
    geoms, nets = obstacles(fixed_items)
    keep = isolation.route_keepout_polygon().buffer(0.3)
    board_in = box(X0 + 0.8, Y0 + 0.8, X0 + W - 0.8, Y0 + H - 0.8)
    tree = STRtree(geoms)
    added = []
    items = []
    fails = []
    for ref in sorted(design.PARTS):
        if ref in NO_VIA:
            continue
        part = design.PARTS[ref]
        for (num, x, y, w, h, kind, drill) in pads_of(ref, P):
            net = part['pins'].get(num)
            if kind != 'smd' or net not in PLANE_NETS:
                continue
            if ref in ('U4', 'U5') and num in ('37', '57'):
                continue                    # exposed pads: thermal vias are in the footprint
            if ref == 'U8' and num == '7':  # WSON exposed pad without footprint vias: one via in the pad
                items.append(via(x, y, nc[net], 0.45, 0.2, tag='epvia' + ref))
                continue
            if (ref, num) in TO_EP:
                ep = [q for q in pads_of(ref, P) if q[0] in ('37', '57')][0]
                end = (ep[1], y) if w > h else (x, ep[2])
                items.append(seg(x, y, end[0], end[1], 0.2, 'F.Cu', nc[net], tag='ep' + ref + num))
                continue
            size = PLANE_NETS[net]
            ok = None
            fx, fy = P[ref][0], P[ref][1]
            cands = []
            if ref in ('U4', 'U5', 'U9', 'U6', 'U2', 'U8', 'U1', 'U7'):
                # fine-pitch IC: straight out of the pin end, then small lateral offsets
                ux, uy = (math.copysign(1, x - fx), 0) if w > h else (0, math.copysign(1, y - fy))
                half = max(w, h) / 2
                for d in (0.3, 0.45, 0.6, 0.8, 1.0, 1.3, 1.6, 2.0):
                    for lat in (0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6):
                        cands.append((x + ux * (half + d + size / 2) - uy * lat, y + uy * (half + d + size / 2) + ux * lat))
            for dist in (0.35, 0.55, 0.8, 1.1, 1.5, 2.0):
                for k in range(16):
                    a = 2 * math.pi * k / 16
                    cands.append((x + math.cos(a) * (w / 2 + dist), y + math.sin(a) * (h / 2 + dist)))
            for (vx, vy) in cands:
                if True:
                    c = Point(vx, vy).buffer(size / 2 + CLR)
                    stub = LineString([(x, y), (vx, vy)]).buffer(0.1 + CLR)
                    if not board_in.contains(Point(vx, vy)) or c.intersects(keep):
                        continue
                    bad = False
                    for i in tree.query(c.union(stub)):
                        if nets[i] == net:
                            continue
                        g = geoms[i]
                        if g.intersects(c) or (g.intersects(stub) and not g.contains(Point(x, y))):
                            bad = True
                            break
                    if not bad:
                        for (ax, ay, an, asz) in added:
                            if math.hypot(ax - vx, ay - vy) < (asz + size) / 2 + CLR and an != net:
                                bad = True
                                break
                            if an != net and LineString([(x, y), (vx, vy)]).distance(Point(ax, ay)) < asz / 2 + 0.15 + CLR:
                                bad = True
                                break
                    if not bad:
                        ok = (vx, vy)
                        break
            if not ok:
                fails.append((ref, num, net))
                continue
            vx, vy = ok
            added.append((vx, vy, net, size))
            items.append(seg(x, y, vx, vy, 0.2, 'F.Cu', nc[net], tag='stitch' + ref + num))
            items.append(via(vx, vy, nc[net], size, 0.2, tag='stitch' + ref + num))
            # the new copper becomes an obstacle for later pads
            geoms.append(Point(vx, vy).buffer(size / 2))
            nets.append(net)
            geoms.append(LineString([(x, y), (vx, vy)]).buffer(0.15))
            nets.append(net)
            tree = STRtree(geoms)
    return items, fails
