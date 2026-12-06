"""SketchRoute a bundle of pad-to-pad connections, optionally along a guide polyline.

  sk.py [--B] [--novia] [--guide x,y;x,y;...] REF:PAD REF:PAD [REF:PAD ...]
Pads are passed as the item list (KiCad routes the ratsnest between them, per net).  Inner-plane track keepout is
put up for the call.  One commit; not saved (route.py save / kfix save does that).
"""
import sys
import kipc
from route import DOC, commit, tmp_keepout
from kfix import items, ref_map


def pad_ids(c, specs):
    refs = ref_map(c)
    pads = items(c, 'KOT_PCB_PAD')
    out = []
    from route import pads_by_net
    bynet = None
    for s in specs:
        if s.startswith('net='):          # whole net: pads + existing copper
            bynet = bynet or pads_by_net(c)
            out += bynet[s[4:]]
            continue
        ref, num = s.split(':')
        m = [p['id'] for p in pads if refs.get(p['parent']['value']) == ref and p['number'] == num]
        assert m, s
        out.append(m[0])
    return out


def run(c, specs, layer='BL_F_Cu', guide=None, novia=False, ms=15000):
    msg = {'board': DOC, 'items': pad_ids(c, specs), 'preferred_layer': layer, 'corner_mode': 'SRCM_MITERED_45',
           'time_limit_ms': ms, 'disallow_vias': novia}
    if guide:
        msg['guide'] = {'nodes': [{'point': {'x_nm': str(int(x * 1e6)), 'y_nm': str(int(y * 1e6))}} for x, y in guide]}
    r = commit(c, lambda: c.call('kiapi.backplane.SketchRoute', msg), 'sk ' + ' '.join(specs))
    res = {k: r.get(k) for k in ('connections', 'routed', 'failed', 'vias', 'timed_out') if r.get(k)}
    print(' '.join(specs), res, flush=True)
    return res


def main(a):
    layer = 'BL_B_Cu' if '--B' in a else 'BL_F_Cu'
    novia = '--novia' in a
    guide = None
    specs = []
    i = 0
    while i < len(a):
        if a[i] == '--guide':
            guide = [tuple(map(float, p.split(','))) for p in a[i + 1].split(';')]
            i += 2
            continue
        if not a[i].startswith('--'):
            specs.append(a[i])
        i += 1
    c = kipc.Client()
    tmp_keepout(c, True)
    try:
        run(c, specs, layer, guide, novia)
    finally:
        tmp_keepout(c, False)


if __name__ == '__main__':
    main(sys.argv[1:])
