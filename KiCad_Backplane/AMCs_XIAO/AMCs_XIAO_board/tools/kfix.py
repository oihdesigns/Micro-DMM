"""Small IPC helpers for hand fixes on the open board.

  kfix.py delvia X Y              delete the via at (X, Y) mm and any track ending on it
  kfix.py join REF:PAD X Y [L]    SketchRoute a pad to the copper (track/via/pad) of its net nearest (X, Y)
  kfix.py net NAME [L]            SketchRoute all pads of NAME (L = F or B, default F)
  kfix.py deltracks NET [x0 y0 x1 y1]   delete a net's tracks+vias (optionally only inside a box)
"""
import math
import sys
import kipc
from route import DOC, commit, tmp_keepout

NM = 1e6


def mm(p):
    return int(p.get('x_nm', 0)) / NM, int(p.get('y_nm', 0)) / NM


def items(c, t):
    return c.call('kiapi.common.commands.GetItems', {'header': {'document': DOC}, 'types': [t]}).get('items', [])


def ref_map(c):
    return {f['id']['value']: f['reference_field']['text']['text'].get('text', '') for f in items(c, 'KOT_PCB_FOOTPRINT')}


def find_pad(c, refpad):
    ref, num = refpad.split(':')
    refs = ref_map(c)
    return [p for p in items(c, 'KOT_PCB_PAD') if refs.get(p['parent']['value']) == ref and p['number'] == num][0]


def delvia(c, x, y):
    vias = [v for v in items(c, 'KOT_PCB_VIA') if math.hypot(mm(v['position'])[0] - x, mm(v['position'])[1] - y) < 0.05]
    assert len(vias) == 1, vias
    v = vias[0]
    vx, vy = mm(v['position'])
    ids = [v['id']]
    for t in items(c, 'KOT_PCB_TRACE'):
        if t.get('net', {}).get('name') != v['net']['name']:
            continue
        for e in (t['start'], t['end']):
            if math.hypot(mm(e)[0] - vx, mm(e)[1] - vy) < 0.01:
                ids.append(t['id'])
    commit(c, lambda: c.call('kiapi.common.commands.DeleteItems', {'header': {'document': DOC}, 'item_ids': ids}),
           'delete via')
    print('deleted', len(ids), 'items at', (x, y))


def sketch(c, ids, layer, ms=15000):
    r = commit(c, lambda: c.call('kiapi.backplane.SketchRoute', {
        'board': DOC, 'items': ids, 'preferred_layer': layer, 'corner_mode': 'SRCM_MITERED_45',
        'time_limit_ms': ms}), 'sketch')
    print({k: r.get(k) for k in ('connections', 'routed', 'failed', 'vias')})


def join(c, refpad, x, y, layer):
    p = find_pad(c, refpad)
    net = p['net']['name']
    best = None
    for kind in ('KOT_PCB_TRACE', 'KOT_PCB_VIA', 'KOT_PCB_PAD'):
        for it in items(c, kind):
            if it.get('net', {}).get('name') != net or it['id'] == p['id']:
                continue
            pts = [mm(it['start']), mm(it['end'])] if kind == 'KOT_PCB_TRACE' else [mm(it['position'])]
            d = min(math.hypot(a - x, b - y) for a, b in pts)
            if best is None or d < best[0]:
                best = (d, it['id'])
    print('join', refpad, net, 'to item at d=%.2f' % best[0])
    sketch(c, [p['id'], best[1]], layer)


def deltracks(c, net, box=None):
    ids = []
    for kind in ('KOT_PCB_TRACE', 'KOT_PCB_VIA'):
        for it in items(c, kind):
            if it.get('net', {}).get('name') != net:
                continue
            pts = [mm(it['start']), mm(it['end'])] if kind == 'KOT_PCB_TRACE' else [mm(it['position'])]
            if box and not all(box[0] <= a <= box[2] and box[1] <= b <= box[3] for a, b in pts):
                continue
            ids.append(it['id'])
    if ids:
        commit(c, lambda: c.call('kiapi.common.commands.DeleteItems', {'header': {'document': DOC}, 'item_ids': ids}),
               'delete ' + net)
    print('deleted', len(ids), 'items of', net)


def main(a):
    c = kipc.Client()
    L = {'F': 'BL_F_Cu', 'B': 'BL_B_Cu'}
    if a[0] == 'delvia':
        delvia(c, float(a[1]), float(a[2]))
        return
    if a[0] == 'deltracks':
        deltracks(c, a[1], tuple(map(float, a[2:6])) if len(a) >= 6 else None)
        return
    tmp_keepout(c, True)
    try:
        if a[0] == 'join':
            join(c, a[1], float(a[2]), float(a[3]), L[a[4] if len(a) > 4 else 'F'])
        elif a[0] == 'net':
            pads = [p['id'] for p in items(c, 'KOT_PCB_PAD') if p.get('net', {}).get('name') == a[1]]
            sketch(c, pads, L[a[2] if len(a) > 2 else 'F'])
    finally:
        tmp_keepout(c, False)


if __name__ == '__main__':
    main(sys.argv[1:])
