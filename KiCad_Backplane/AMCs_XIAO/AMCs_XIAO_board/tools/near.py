"""near.py X Y [R]  -- list copper (pads, tracks, vias) within R mm (default 1.6) of a point."""
import math, sys
import kipc
from kfix import items, mm, ref_map


def seg_d(px, py, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    L = vx * vx + vy * vy
    t = 0 if L == 0 else max(0, min(1, ((px - a[0]) * vx + (py - a[1]) * vy) / L))
    return math.hypot(px - a[0] - t * vx, py - a[1] - t * vy)


def main(x, y, r):
    c = kipc.Client()
    refs = ref_map(c)
    for p in items(c, 'KOT_PCB_PAD'):
        px, py = mm(p['position'])
        if math.hypot(px - x, py - y) < r + 1:
            cl = p['pad_stack']['copper_layers'][0]
            print('PAD %s:%s %-22s (%.3f,%.3f) size %s rot %s' % (refs[p['parent']['value']], p['number'],
                  p.get('net', {}).get('name', '')[-22:], px, py, [round(v, 2) for v in mm(cl['size'])],
                  p['pad_stack'].get('angle', {}).get('value_degrees', 0)))
    for t in items(c, 'KOT_PCB_TRACE'):
        a, b = mm(t['start']), mm(t['end'])
        if seg_d(x, y, a, b) < r:
            print('TRK %-4s %-22s (%.3f,%.3f)-(%.3f,%.3f) w%.2f' % (t['layer'][3:], t.get('net', {}).get('name', '')[-22:],
                  a[0], a[1], b[0], b[1], int(t['width']['value_nm']) / 1e6))
    for v in items(c, 'KOT_PCB_VIA'):
        a = mm(v['position'])
        if math.hypot(a[0] - x, a[1] - y) < r:
            print('VIA %-22s (%.3f,%.3f)' % (v.get('net', {}).get('name', '')[-22:], a[0], a[1]))


if __name__ == '__main__':
    main(float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 1.6)
