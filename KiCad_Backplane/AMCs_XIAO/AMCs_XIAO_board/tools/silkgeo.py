"""Silkscreen geometry model of a .kicad_pcb (bp.13.5 format: footprint `transform`, footprint-local text/pad `at`).

Used by silkfix.py to find free spots for reference fields and legends.  Approximations:
  text ink box = (0.84 * chars * size + stroke) x (size + stroke), measured from KiCad's stroke font (build/cal);
  pads = axis-aligned box of the rotated pad;  silk graphics = stroked segments (arcs/circles sampled).
"""
import math
import sexp

X0, Y0, X1, Y1 = 108.204, 77.724, 232.6, 124.8


def f1(x, k):
    return sexp.find1(x, k)


def num(v):
    return float(v)


def rot(x, y, a):
    """KiCad rotation (y down, +angle = CCW on screen)."""
    r = math.radians(a)
    c, s = math.cos(r), math.sin(r)
    return x * c + y * s, -x * s + y * c


def fp_xform(fp):
    t = f1(fp, 'transform')
    if t is not None:
        tr = f1(t, 'translate')
        ro = f1(t, 'rotate')
        return num(tr[1]), num(tr[2]), num(ro[1]) if ro is not None else 0.0
    at = f1(fp, 'at')
    return num(at[1]), num(at[2]), num(at[3]) if len(at) > 3 else 0.0


def to_board(fp, x, y):
    ox, oy, a = fp_xform(fp)
    dx, dy = rot(x, y, a)
    return ox + dx, oy + dy


def to_local(fp, X, Y):
    ox, oy, a = fp_xform(fp)
    return rot(X - ox, Y - oy, -a)


def ref_of(fp):
    for p in sexp.find(fp, 'property'):
        if p[1] == 'Reference':
            return str(p[2])
    return '?'


def layer(e):
    l = f1(e, 'layer')
    return str(l[1]) if l is not None else None


def hidden(e):
    h = f1(e, 'hide')
    if h is not None and (len(h) == 1 or h[1] == 'yes'):
        return True
    eff = f1(e, 'effects')
    if eff is not None:
        h = f1(eff, 'hide')
        if h is not None and (len(h) == 1 or h[1] == 'yes'):
            return True
        if 'hide' in eff:
            return True
    return 'hide' in e


def font(e):
    eff = f1(e, 'effects')
    fo = f1(eff, 'font')
    sz = f1(fo, 'size')
    th = f1(fo, 'thickness')
    j = f1(eff, 'justify')
    return num(sz[1]), (num(th[1]) if th is not None else 0.15), ([str(v) for v in j[1:]] if j is not None else [])


def text_box(s, x, y, ang, size, thick, just=()):
    """Axis-aligned ink box (x0, y0, x1, y1) of a stroke-font text anchored at (x, y)."""
    w = 0.84 * len(s) * size + thick
    h = size + thick
    if 'left' in just:
        u0, u1 = 0.2 * size, 0.2 * size + w
    elif 'right' in just:
        u0, u1 = -w - 0.2 * size, -0.2 * size
    else:
        u0, u1 = -w / 2, w / 2
    v0, v1 = -h / 2, h / 2
    pts = [rot(u, v, ang) for u in (u0, u1) for v in (v0, v1)]
    xs = [x + p[0] for p in pts]
    ys = [y + p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


def _arc_pts(a, m, b, n=12):
    (ax, ay), (mx, my), (bx, by) = a, m, b
    d = 2 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    if abs(d) < 1e-9:
        return [a, b]
    ux = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay) + (bx * bx + by * by) * (ay - my)) / d
    uy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx) + (bx * bx + by * by) * (mx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    t0, tm, t1 = (math.atan2(p[1] - uy, p[0] - ux) for p in (a, m, b))

    def between(t0, t, t1):  # going ccw from t0 to t1 passes t?
        return (t - t0) % (2 * math.pi) <= (t1 - t0) % (2 * math.pi)
    span = (t1 - t0) % (2 * math.pi)
    if not between(t0, tm, t1):
        span -= 2 * math.pi
    return [(ux + r * math.cos(t0 + span * i / n), uy + r * math.sin(t0 + span * i / n)) for i in range(n + 1)]


def graphic_segs(g, xf):
    """Segments (in board coords via xf) of a gr_/fp_ graphic: list of ((x,y),(x,y),width)."""
    k = g[0][3:] if g[0].startswith('fp_') else g[0][3:]
    st = f1(g, 'stroke')
    w = num(f1(st, 'width')[1]) if st is not None and f1(st, 'width') is not None else (
        num(f1(g, 'width')[1]) if f1(g, 'width') is not None else 0.12)

    def P(e):
        return xf(num(e[1]), num(e[2]))
    pts = []
    if k == 'line':
        pts = [[P(f1(g, 'start')), P(f1(g, 'end'))]]
    elif k == 'rect':
        s, e = f1(g, 'start'), f1(g, 'end')
        x0, y0, x1, y1 = num(s[1]), num(s[2]), num(e[1]), num(e[2])
        c = [xf(x0, y0), xf(x1, y0), xf(x1, y1), xf(x0, y1), xf(x0, y0)]
        pts = [c]
    elif k == 'circle':
        c, e = f1(g, 'center'), f1(g, 'end')
        cx, cy = num(c[1]), num(c[2])
        r = math.hypot(num(e[1]) - cx, num(e[2]) - cy)
        pts = [[xf(cx + r * math.cos(2 * math.pi * i / 24), cy + r * math.sin(2 * math.pi * i / 24)) for i in range(25)]]
    elif k == 'arc':
        a = (num(f1(g, 'start')[1]), num(f1(g, 'start')[2]))
        m = (num(f1(g, 'mid')[1]), num(f1(g, 'mid')[2]))
        b = (num(f1(g, 'end')[1]), num(f1(g, 'end')[2]))
        pts = [[xf(*p) for p in _arc_pts(a, m, b)]]
    elif k == 'poly':
        ps = f1(g, 'pts')
        c = [xf(num(p[1]), num(p[2])) for p in ps if isinstance(p, list) and p[0] == 'xy']
        pts = [c + c[:1]]
    out = []
    for c in pts:
        for i in range(len(c) - 1):
            out.append((c[i], c[i + 1], w))
    return out


def pad_box(fp, pad):
    at = f1(pad, 'at')
    cx, cy = to_board(fp, num(at[1]), num(at[2]))
    pa = num(at[3]) if len(at) > 3 else 0.0
    sz = f1(pad, 'size')
    w, h = num(sz[1]), num(sz[2])
    pts = [rot(u, v, pa) for u in (-w / 2, w / 2) for v in (-h / 2, h / 2)]
    return (cx + min(p[0] for p in pts), cy + min(p[1] for p in pts), cx + max(p[0] for p in pts),
            cy + max(p[1] for p in pts))


def pad_on_front(pad):
    ls = f1(pad, 'layers')
    ls = [str(v) for v in ls[1:]] if ls is not None else []
    return any(l in ('F.Cu', '*.Cu', 'F&B.Cu', 'F.Mask', '*.Mask') for l in ls) or pad[2] == 'np_thru_hole'


class Board:
    def __init__(self, tree):
        self.t = tree
        self.fps = sexp.find(tree, 'footprint')

    def pads(self):
        out = []
        for fp in self.fps:
            r = ref_of(fp)
            for p in sexp.find(fp, 'pad'):
                if pad_on_front(p):
                    out.append((r, str(p[1]), pad_box(fp, p)))
        return out

    def silk_segs(self):
        """(owner, seg) for every F.SilkS graphic: owner = footprint ref or None for board graphics."""
        out = []
        for fp in self.fps:
            r = ref_of(fp)
            xf = (lambda f: lambda x, y: to_board(f, x, y))(fp)
            for g in fp:
                if isinstance(g, list) and g[0] in ('fp_line', 'fp_rect', 'fp_circle', 'fp_arc', 'fp_poly') \
                        and layer(g) == 'F.SilkS':
                    out += [(r, s, g) for s in graphic_segs(g, xf)]
        for g in self.t:
            if isinstance(g, list) and g[0] in ('gr_line', 'gr_rect', 'gr_circle', 'gr_arc', 'gr_poly') \
                    and layer(g) == 'F.SilkS':
                out += [(None, s, g) for s in graphic_segs(g, lambda x, y: (x, y))]
        return out

    def texts(self):
        """Visible F.SilkS texts: dicts with owner, kind, node, text, box."""
        out = []
        for fp in self.fps:
            r = ref_of(fp)
            for p in fp:
                if not (isinstance(p, list) and p[0] in ('property', 'fp_text')):
                    continue
                if layer(p) != 'F.SilkS' or hidden(p):
                    continue
                s = str(p[2])
                if p[0] == 'property' and p[1] == 'Reference':
                    s = r
                at = f1(p, 'at')
                x, y = to_board(fp, num(at[1]), num(at[2]))
                ang = num(at[3]) if len(at) > 3 else 0.0
                size, th, j = font(p)
                out.append(dict(owner=r, kind=str(p[1]) if p[0] == 'property' else 'fp_text', node=p, fp=fp,
                                text=s, x=x, y=y, ang=ang, size=size, th=th, just=j,
                                box=text_box(s, x, y, ang, size, th, j)))
        for g in self.t:
            if isinstance(g, list) and g[0] == 'gr_text' and layer(g) == 'F.SilkS':
                at = f1(g, 'at')
                x, y = num(at[1]), num(at[2])
                ang = num(at[3]) if len(at) > 3 else 0.0
                size, th, j = font(g)
                out.append(dict(owner=None, kind='gr_text', node=g, fp=None, text=str(g[1]), x=x, y=y, ang=ang,
                                size=size, th=th, just=j, box=text_box(str(g[1]), x, y, ang, size, th, j)))
        return out


def box_hit(a, b, m=0.0):
    return a[0] - m < b[2] and b[0] - m < a[2] and a[1] - m < b[3] and b[1] - m < a[3]


def seg_hits_box(p, q, w, b, m=0.0):
    """Stroked segment p-q (width w) vs box b, with margin m (Liang-Barsky on the inflated box)."""
    e = w / 2 + m
    x0, y0, x1, y1 = b[0] - e, b[1] - e, b[2] + e, b[3] + e
    dx, dy = q[0] - p[0], q[1] - p[1]
    t0, t1 = 0.0, 1.0
    for pp, qq in ((-dx, p[0] - x0), (dx, x1 - p[0]), (-dy, p[1] - y0), (dy, y1 - p[1])):
        if pp == 0:
            if qq < 0:
                return False
        else:
            t = qq / pp
            if pp < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


def inside_board(b, m=0.3):
    return b[0] >= X0 + m and b[1] >= Y0 + m and b[2] <= X1 - m and b[3] <= Y1 - m
