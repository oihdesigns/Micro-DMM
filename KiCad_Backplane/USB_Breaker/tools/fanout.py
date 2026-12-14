"""Plane fan-out over IPC: every SMD pad on GND or SYS_3V3 gets its own short stub + via to the plane.

Plane nets are never routed pad-to-pad (the user's rule).  Targets = SMD plane pads with no same-net via / THT pad
inside their own pad copper or within 0.05 mm of a same-net stub that ends on one.  QFN GND pins next to the
exposed pad (U5.19, U4.11) are tied straight into the EP instead of getting a via.

  fanout.py [--dry]     needs the api-server with the board open; commits + saves
"""
import copy
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from shapely.geometry import Point, LineString  # noqa: E402
from shapely.strtree import STRtree  # noqa: E402
import boardgeo  # noqa: E402
from place import X0, Y0, W, H  # noqa: E402

PLANES = ('GND', 'SYS_3V3')
VIA_D, VIA_DRILL, STUB_W, CLR = 0.45, 0.2, 0.15, 0.13
TO_EP = {('U5', '19'): 'U5', ('U4', '11'): 'U4'}
SKIP_REFS = ('H',)
VIA_IN_PAD = {('U8', '7')}          # WSON exposed pad: via in the thermal pad


def connected_to_plane(p, items):
    """True if a same-net via / THT pad touches the pad's copper (directly or through one track)."""
    g = p['geom']
    for it in items:
        if it['net'] != p['net'] or it is p:
            continue
        if (it['kind'] == 'via' or it.get('ptype') == 'thru_hole') and it['geom'].intersects(g.buffer(0.02)):
            return True
    for tr in items:
        if tr['kind'] != 'track' or tr['net'] != p['net'] or not tr['geom'].intersects(g.buffer(0.02)):
            continue
        for it in items:
            if it['net'] == p['net'] and (it['kind'] == 'via' or it.get('ptype') == 'thru_hole') and \
                    it['geom'].intersects(tr['geom'].buffer(0.02)):
                return True
    return False


def plan(items):
    targets = [p for p in items if p['kind'] == 'pad' and p['ptype'] == 'smd' and p['net'] in PLANES and
               not p['ref'].startswith(SKIP_REFS) and not (p['pad'] in ('37', '57') and p['ref'] in ('U4', 'U5')) and
               not (p['ref'] == 'J1' and p['pad'].startswith(('A1', 'B1')) and False)]
    todo = [p for p in targets if not connected_to_plane(p, items)]
    geoms = [it['geom'] for it in items]
    tree = STRtree(geoms)
    added = []          # (geom, net)
    out, fails = [], []
    for p in todo:
        x, y = p['x'], p['y']
        cx, cy = p['fx'], p['fy']
        long_axis = (1, 0) if p['w'] * abs(math.cos(math.radians(p['angle']))) + \
            p['h'] * abs(math.sin(math.radians(p['angle']))) >= \
            p['w'] * abs(math.sin(math.radians(p['angle']))) + p['h'] * abs(math.cos(math.radians(p['angle']))) else (0, 1)
        if (p['ref'], p['pad']) in VIA_IN_PAD:
            out.append(('via', (x, y), None, p['net']))
            out.append(('track', (x, y), (x, y + 0.001), p['net']))
            continue
        if (p['ref'], p['pad']) in TO_EP:
            ep = [it for it in items if it['kind'] == 'pad' and it['ref'] == p['ref'] and it['pad'] in ('37', '57')
                  and it['ptype'] == 'smd'][0]
            ex, ey = ep['x'], ep['y']
            if long_axis == (1, 0):
                end = (ex, y)
            else:
                end = (x, ey)
            out.append(('track', (x, y), end, p['net']))
            continue
        dx, dy = x - cx, y - cy
        if long_axis == (1, 0):
            dirs = [(math.copysign(1, dx or 1), 0), (0, 1), (0, -1), (-math.copysign(1, dx or 1), 0)]
            half = max(p['w'], p['h']) / 2
        else:
            dirs = [(0, math.copysign(1, dy or 1)), (1, 0), (-1, 0), (0, -math.copysign(1, dy or 1))]
            half = max(p['w'], p['h']) / 2
        ok = None
        for (ux, uy) in dirs:
            for d in (0.1, 0.25, 0.35, 0.5, 0.7, 0.9, 1.2, 1.5, 1.9, 2.4):
                for lat in (0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8):
                    ext = (half if (ux, uy) in ((1, 0), (-1, 0)) and long_axis == (1, 0) or
                           (ux, uy) in ((0, 1), (0, -1)) and long_axis == (0, 1) else min(p['w'], p['h']) / 2)
                    vx = x + ux * (ext + d + VIA_D / 2) + (-uy) * lat
                    vy = y + uy * (ext + d + VIA_D / 2) + ux * lat
                    vg = Point(vx, vy).buffer(VIA_D / 2 + CLR)
                    sg = LineString([(x, y), (vx, vy)]).buffer(STUB_W / 2 + CLR)
                    bad = False
                    for i in tree.query(vg.union(sg)):
                        it = items[i]
                        if it['net'] == p['net']:
                            continue
                        if it['geom'].intersects(vg):
                            bad = True
                            break
                        if 'F.Cu' in it['layers'] and it['geom'].intersects(sg):
                            bad = True
                            break
                    if not bad:
                        for (g, n) in added:
                            if n != p['net'] and (g.intersects(vg) or g.intersects(sg)):
                                bad = True
                                break
                    if not bad and not (X0 + 0.6 < vx < X0 + W - 0.6 and Y0 + 0.6 < vy < Y0 + H - 0.6):
                        bad = True
                    if not bad:
                        ok = (vx, vy)
                        break
                if ok:
                    break
            if ok:
                break
        if not ok:
            fails.append((p['ref'], p['pad'], p['net']))
            continue
        vx, vy = ok
        out.append(('track', (x, y), (vx, vy), p['net']))
        out.append(('via', (vx, vy), None, p['net']))
        added.append((Point(vx, vy).buffer(VIA_D / 2), p['net']))
        added.append((LineString([(x, y), (vx, vy)]).buffer(STUB_W / 2), p['net']))
    return out, fails, len(todo)


def nm(v):
    return str(int(round(v * 1e6)))


def apply(ops):
    import kipc
    from route import DOC, commit
    c = kipc.Client()
    tmpl = [v for v in c.call('kiapi.common.commands.GetItems', {'header': {'document': DOC},
                                                              'types': ['KOT_PCB_VIA']})['items']][0]
    new = []
    for kind, a, b, net in ops:
        if kind == 'track':
            new.append({'@type': 'type.googleapis.com/kiapi.board.types.Track',
                        'start': {'x_nm': nm(a[0]), 'y_nm': nm(a[1])}, 'end': {'x_nm': nm(b[0]), 'y_nm': nm(b[1])},
                        'width': {'value_nm': nm(STUB_W)}, 'layer': 'BL_F_Cu', 'net': {'name': net}})
        else:
            v = copy.deepcopy(tmpl)
            for k in ('id', 'parent'):
                v.pop(k, None)
            v['position'] = {'x_nm': nm(a[0]), 'y_nm': nm(a[1])}
            v['net'] = {'name': net}
            v['pad_stack']['drill']['diameter'] = {'x_nm': nm(VIA_DRILL), 'y_nm': nm(VIA_DRILL)}
            for cl in v['pad_stack']['copper_layers']:
                cl['size'] = {'x_nm': nm(VIA_D), 'y_nm': nm(VIA_D)}
            new.append(v)
    commit(c, lambda: c.call('kiapi.common.commands.CreateItems', {'header': {'document': DOC}, 'items': new}),
           'plane fan-out')
    c.call('kiapi.common.commands.SaveDocument', {'document': DOC})


if __name__ == '__main__':
    items = boardgeo.load()
    ops, fails, n = plan(items)
    print('plane pads without a via:', n, '-> new vias:', sum(1 for o in ops if o[0] == 'via'),
          'EP ties:', sum(1 for o in ops if o[0] == 'track') - sum(1 for o in ops if o[0] == 'via'), 'failed:', fails)
    if '--dry' not in sys.argv and ops:
        apply(ops)
        print('committed + saved')
