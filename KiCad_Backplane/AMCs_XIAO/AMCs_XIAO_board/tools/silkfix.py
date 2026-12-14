"""Silkscreen clean-up for AMCs_XIAO_board.kicad_pcb (edits the routed board in place; keeps copper untouched).

  py -3 tools/silkfix.py            all passes, then `kicad-cli pcb upgrade --force` to restore KiCad's own formatting
  py -3 tools/silkfix.py --again R1 C2 'gr:TEXT'   re-place only these texts (after a DRC run still flags them)

1. Deletes the v2 leftovers '+'/'Diff' at J2.7 and the old 0.5 mm legends; re-adds the legends at 0.8 mm (per-pin labels).
2. Brings every visible silk text up to >= 0.8 mm height / 0.15 mm stroke.
3. Moves XIAO (U8) outline segments that run over its pads or past the board edge to F.Fab.
4. Moves any silk text that hits a pad, other silk or the edge to the nearest free spot (model in silkgeo.py).
"""
import math
import re
import subprocess
import sys
import uuid
import sexp
from sexp import Q
import silkgeo as G

PCB = 'AMCs_XIAO_board.kicad_pcb'
KCLI = r'C:/Program Files/KiCad/backplane-kicad-windows-x86_64-10.99.0-bp.13.5/bin/kicad-cli.exe'
MIN_H, TH = 0.8, 0.15
PAD_M, SILK_M, TXT_M, EDGE_M = 0.08, 0.04, 0.08, 0.3

OLD_LEGENDS = {'I2C 3V3: VCC GND SCL SDA | AMC OUT V+ V- I+ I-', 'TRG V_EN I_EN RDY_V RDY_I DG_V DG_I GND',
               'PWR IN: 5V GND 3V3 GND', 'UART: TX RX GND VCC', 'LDO', 'EXT', 'INST PWR', 'V ON', 'I ON',
               '3.3V LOGIC ONLY', 'USB-C', 'AMCs_XIAO_board rev A', 'Diff'}
STALE = [('+', 162.306, 122.555), ('Diff', 162.56, 120.015)]

HDR_Y = 122.3
J2X = [147.5 + 2.54 * i for i in range(8)]
J7X = [179.6 + 2.54 * i for i in range(8)]
J4X = [201.2 + 2.54 * i for i in range(4)]
J5X = [212.6 + 2.54 * i for i in range(4)]

# (text, preferred x, y, allowed angles, justify, search radius, size)
V = (90,)   # header pin labels read bottom-to-top, starting just above the header outline


def pins(names, xs):
    return [(n, x, 120.75, V, 'left', 0.25, 0.8) for n, x in zip(names, xs)]


LEGENDS = (
    pins(['VCC', 'GND', 'SCL', 'SDA', 'V+', 'V-', 'I+', 'I-'], J2X)
    + pins(['TRIG', 'V_EN', 'I_EN', 'RDY_V', 'RDY_I', 'DIAG_V', 'DIAG_I', 'GND'], J7X)
    + pins(['5V', 'GND', '3V3', 'GND'], J4X)
    + pins(['TX', 'RX', 'GND', 'VCC'], J5X)
    + [('I2C 3V3', (J2X[1] + J2X[2]) / 2, 117.6, (0,), None, 1.0, 0.8),
       ('AMC OUT', (J2X[5] + J2X[6]) / 2, 116.5, (0,), None, 1.0, 0.8),
       ('PWR IN', (J4X[1] + J4X[2]) / 2, 117.6, (0,), None, 1.5, 0.8),
       ('UART', (J5X[1] + J5X[2]) / 2, 117.6, (0,), None, 1.5, 0.8),
       ('3.3V LOGIC ONLY', 188.5, 115.8, (0,), None, 3.0, 0.8),
       ('LDO', 185.67, 87.7, (0,), None, 1.5, 0.8),
       ('EXT', 185.67, 95.45, (0,), None, 1.5, 0.8),
       ('V ON', 205.6, 82.47, (90, 0), None, 2.0, 0.8),
       ('I ON', 205.6, 107.07, (90, 0), None, 2.0, 0.8),
       ('USB-C', 231.3, 101.25, (90,), None, 0.8, 0.8),
       ('AMCs_XIAO_board rev A', 168.0, 112.5, (0,), None, 6.0, 1.0)])


def tid():
    return Q(str(uuid.uuid4()))


def gr_text(s, x, y, ang, size, just=None):
    eff = ['effects', ['font', ['size', size, size], ['thickness', TH]]]
    if just:
        eff.append(['justify', just])
    return ['gr_text', Q(s), ['at', x, y, ang] if ang else ['at', x, y], ['layer', Q('F.SilkS')], ['uuid', tid()], eff]


def set_font(node, size, th):
    fo = G.f1(G.f1(node, 'effects'), 'font')
    sz = G.f1(fo, 'size')
    sz[1], sz[2] = size, size
    t = G.f1(fo, 'thickness')
    if t is None:
        fo.append(['thickness', th])
    else:
        t[1] = th


class Placer:
    def __init__(self, B):
        self.B = B
        self.pads = B.pads()
        self.segs = B.silk_segs()
        self.boxes = []          # (owner-id, box) of texts that stay put

    def free(self, box, me=None):
        if not G.inside_board(box, EDGE_M):
            return False
        for _, _, b in self.pads:
            if G.box_hit(box, b, PAD_M):
                return False
        for _, (p, q, w), _ in self.segs:
            if G.seg_hits_box(p, q, w, box, SILK_M):
                return False
        for k, b in self.boxes:
            if k is not me and G.box_hit(box, b, TXT_M):
                return False
        return True

    def hits(self, d):
        return not self.free(d['box'], id(d['node']))

    def find(self, s, x, y, angs, just, size, R, me=None, step=0.1):
        """Nearest free anchor to (x, y) within R mm (spiral over a grid)."""
        best = None
        n = int(R / step)
        cands = sorted(((i * step) ** 2 + (j * step) ** 2, i, j) for i in range(-n, n + 1) for j in range(-n, n + 1)
                       if (i * step) ** 2 + (j * step) ** 2 <= R * R + 1e-9)
        for d2, i, j in cands:
            for a in angs:
                bx = G.text_box(s, x + i * step, y + j * step, a, size, TH, [just] if just else [])
                if self.free(bx, me):
                    return round(x + i * step, 3), round(y + j * step, 3), a, bx
        return best


def fp_center(fp):
    """Courtyard centre and half-size in board coords (falls back to the origin)."""
    xs, ys = [], []
    for g in fp:
        if isinstance(g, list) and g[0] in ('fp_rect', 'fp_line', 'fp_poly', 'fp_circle') and G.layer(g) == 'F.CrtYd':
            for p, q, _ in G.graphic_segs(g, lambda x, y, f=fp: G.to_board(f, x, y)):
                xs += [p[0], q[0]]
                ys += [p[1], q[1]]
    if not xs:
        x, y, _ = G.fp_xform(fp)
        return x, y, 1.0, 1.0
    return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (max(xs) - min(xs)) / 2, (max(ys) - min(ys)) / 2


def move_ref(d, X, Y, ang):
    lx, ly = G.to_local(d['fp'], X, Y)
    at = G.f1(d['node'], 'at')
    at[1:] = [round(lx, 4), round(ly, 4), ang]


def drc_flags(path):
    """Run DRC (no zone refill) and return {key: [violation types]} for movable silk texts."""
    import json
    subprocess.run([KCLI, 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', 'build/drc_silk.json', path],
                   capture_output=True)
    d = json.load(open('build/drc_silk.json', encoding='utf-8'))
    out = {}
    other = []
    for v in d['violations']:
        if not v['type'].startswith('silk') and v['type'] not in ('text_height', 'text_thickness'):
            continue
        keys = []
        for it in v['items']:
            m = re.match(r"Reference field of (\S+)", it['description'])
            if m:
                keys.append(m.group(1))
                continue
            m = re.match(r"PCB text '(.*)' on F\.Silk", it['description'])
            if m:
                keys.append('gr:' + m.group(1))
        # prefer moving a reference over a board text (legends have fixed homes)
        refs = [k for k in keys if not k.startswith('gr:')]
        pick = refs[-1:] if refs else keys[-1:]
        if not pick:
            other.append(v['type'] + ': ' + ' | '.join(i['description'] for i in v['items']))
        for k in pick:
            out.setdefault(k, []).append(v['type'])
    return out, other


def place_movers(tree, keys, log, first):
    B = G.Board(tree)
    P = Placer(B)
    texts = B.texts()

    def key(d):
        return d['owner'] if d['kind'] == 'Reference' else 'gr:' + d['text']
    movers = [d for d in texts if key(d) in keys]
    mv = {id(d['node']) for d in movers}
    P.boxes = [(id(d['node']), d['box']) for d in texts if id(d['node']) not in mv]
    for d in sorted(movers, key=lambda d: (d['kind'] != 'Reference', d['owner'] or '')):
        s, size = d['text'], d['size']
        just = d['just'][0] if d['just'] else None
        if d['kind'] == 'Reference':
            cx, cy, hx, hy = fp_center(d['fp'])
            w = 0.84 * len(s) * size + TH
            h = size + TH
            seeds = [(cx, cy - hy - h / 2, (0,)), (cx, cy + hy + h / 2, (0,)),
                     (cx - hx - h / 2, cy, (90,)), (cx + hx + h / 2, cy, (90,)),
                     (cx - hx - w / 2, cy, (0,)), (cx + hx + w / 2, cy, (0,))]
            best = None
            r = P.find(s, d['x'], d['y'], (0, 90), None, size, 0.5 if first else 1.0, id(d['node']))
            if r:
                best = (0, r)
            for sx, sy, angs in seeds:
                if best:
                    break
                r = P.find(s, sx, sy, angs, None, size, 0.5, id(d['node']))
                if r and (best is None or math.hypot(r[0] - cx, r[1] - cy) < best[0]):
                    best = (math.hypot(r[0] - cx, r[1] - cy), r)
            if best is None:
                r = P.find(s, d['x'], d['y'], (0, 90), None, size, 2.0, id(d['node']))
                best = (0, r) if r else None
            if best is None:
                G.f1(d['node'], 'layer')[1] = Q('F.Fab')
                log.append('%-5s no room on silk -> F.Fab' % s)
                continue
            X, Y, a, bx = best[1]
            move_ref(d, X, Y, a)
            log.append('%-5s (%.2f,%.2f) -> (%.2f,%.2f) %d' % (s, d['x'], d['y'], X, Y, a))
        else:
            r = P.find(s, d['x'], d['y'], tuple(dict.fromkeys((int(d['ang']), 0, 90))), just, size, 1.5,
                       id(d['node']))
            if r is None:
                log.append('gr_text %r: no free spot nearby, left in place' % s)
                continue
            X, Y, a, bx = r
            G.f1(d['node'], 'at')[1:] = [X, Y] + ([a] if a else [])
            log.append('text %r (%.2f,%.2f) -> (%.2f,%.2f) %d' % (s, d['x'], d['y'], X, Y, a))
        P.boxes.append((id(d['node']), bx))


def write(tree):
    open(PCB, 'w', encoding='utf-8', newline='\n').write(sexp.dump(tree) + '\n')
    subprocess.run([KCLI, 'pcb', 'upgrade', '--force', PCB], check=True, capture_output=True)


def main(argv):
    tree = sexp.parse(open(PCB, encoding='utf-8').read())[0]
    log = []
    if '--again' not in argv:
        keep = []
        for e in tree:
            if isinstance(e, list) and e[0] == 'gr_text' and G.layer(e) == 'F.SilkS':
                s = str(e[1])
                at = G.f1(e, 'at')
                if any(s == t and abs(float(at[1]) - x) < 0.05 and abs(float(at[2]) - y) < 0.05 for t, x, y in STALE):
                    log.append('deleted stale %r at %s,%s' % (s, at[1], at[2]))
                    continue
                if s in OLD_LEGENDS:
                    continue
            keep.append(e)
        tree[:] = keep
        B = G.Board(tree)
        n = 0
        for d in B.texts():
            if d['size'] < MIN_H - 1e-6 or d['th'] < 0.12:
                set_font(d['node'], max(d['size'], MIN_H), TH)
                n += 1
        log.append('resized %d texts to >= %.1f mm / %.2f stroke' % (n, MIN_H, TH))
        u8 = [f for f in B.fps if G.ref_of(f) == 'U8'][0]
        pads = [b for r, _, b in B.pads() if r == 'U8']
        moved = 0
        for g in u8:
            if isinstance(g, list) and g[0] in ('fp_line', 'fp_arc', 'fp_circle', 'fp_rect') and G.layer(g) == 'F.SilkS':
                segs = G.graphic_segs(g, lambda x, y: G.to_board(u8, x, y))
                over_pad = any(G.seg_hits_box(p, q, w, b, 0.05) for p, q, w in segs for b in pads)
                past_edge = any(max(p[0], q[0]) + w / 2 > G.X1 - 0.2 for p, q, w in segs)
                if over_pad or past_edge:
                    G.f1(g, 'layer')[1] = Q('F.Fab')
                    moved += 1
        log.append('U8: %d silk items -> F.Fab' % moved)
        # legends go in first (fixed homes); texts already on the board count as obstacles
        P = Placer(G.Board(tree))
        P.boxes = [(id(d['node']), d['box']) for d in G.Board(tree).texts()]
        P.gr_ids = {id(d['node']) for d in G.Board(tree).texts() if d['kind'] == 'gr_text'}
        for s, x, y, angs, just, R, size in LEGENDS:
            P.boxes_saved = list(P.boxes)
            # ignore reference fields when placing legends: those move out of the way afterwards
            P.boxes = [kb for kb in P.boxes if kb[0] in P.__dict__.get('legend_ids', set()) or kb[0] in P.__dict__.get('gr_ids', set())]
            r = P.find(s, x, y, angs, just, size, R)
            P.boxes = P.boxes_saved
            if r is None:
                log.append('LEGEND %r: no free spot within %.1f mm of (%.2f, %.2f) - placed at home' % (s, R, x, y))
                r = (x, y, angs[0], G.text_box(s, x, y, angs[0], size, TH, [just] if just else []))
            X, Y, a, bx = r
            node = gr_text(s, X, Y, a, size, just)
            tree.append(node)
            P.boxes.append((id(node), bx))
            P.__dict__.setdefault('legend_ids', set()).add(id(node))
            log.append('legend %r at (%.2f, %.2f) %d' % (s, X, Y, a))
        write(tree)
    for it in range(4):
        flags, other = drc_flags(PCB)
        log.append('--- DRC pass %d: %d texts flagged %s' % (it, len(flags), sorted(flags)))
        if other:
            log += ['    unhandled: ' + o for o in other]
        if not flags:
            break
        tree = sexp.parse(open(PCB, encoding='utf-8').read())[0]
        global PAD_M, SILK_M, TXT_M
        if it:      # the model said free but DRC disagreed: widen the margins for the stragglers
            PAD_M, SILK_M, TXT_M = PAD_M + 0.1, SILK_M + 0.15, TXT_M + 0.1
        place_movers(tree, set(flags), log, it == 0)
        write(tree)
    print('\n'.join(log))


if __name__ == '__main__':
    main(sys.argv[1:])
