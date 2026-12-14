"""Isolation geometry for USB_Breaker: domain polygons, plane zones, hand-routed isolated / floating tracks, silk.

DUT domain (all *_ISOLATED nets): a "comb" -- the block right of the relay column that holds the USB-A port, a strip
above K1, the two channels between the relays and one peninsula reaching each relay NC pad (K1 pin 2 / 9, K3 pin 2 /
9, K2 pin 2).  Host nets reach the relays only from under the relay bodies (COM and coil pins), never from outside.

K4 floating domain (K4_NC/COM/NO nets): the K4 contact pads, their tracks and J5.  No copper pour on any layer.

Host planes (In1 GND, In2 SYS_3V3, B.Cu GND) are the board minus both domains grown by GAP_MM.
The DUT domain has its own DUT_GND_ISOLATED plane on In1 and B.Cu (reference for the isolated D+/D-).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from shapely.geometry import box, Polygon, MultiPolygon  # noqa: E402
from shapely.ops import unary_union  # noqa: E402
from pcblib import seg, via, zone, gtext, gline, pad_xy  # noqa: E402
from place import P, X0, Y0, W, H, RX  # noqa: E402

GAP_MM = 1.0          # host plane pull-back from either domain (all layers)
BOARD = box(X0, Y0, X0 + W, Y0 + H)
EDGE_IN = 0.35        # planes stay this far from the board edge


def _k(ref):
    return P[ref][1]


def iso_polygon():
    k1, k3, k2 = _k('K1'), _k('K3'), _k('K2')
    xl, xr = RX + 1.3, RX + 6.3            # channel span (left end just past COM pads, right end past coil pads)
    px0, px1 = RX + 1.6, RX + 3.5          # NC-pad peninsula
    parts = [
        box(xr, Y0, X0 + W, k2 - 6.0),                     # main block (USB-A, DUT ESD, test points)
        box(xl, Y0, xr, k1 - 4.78 - 1.47 - 0.85),          # strip above K1
        box(px0, k1 - 7.1, px1, k1 - 2.7),                 # K1 pin 2 peninsula
        box(xl, k1 + 6.25 + 0.5, xr, k3 - 6.25 - 0.5),     # channel K1 / K3
        box(px0, k1 + 2.7, px1, k1 + 6.8),                 # K1 pin 9
        box(px0, k3 - 6.8, px1, k3 - 2.7),                 # K3 pin 2
        box(xl, k3 + 6.25 + 0.5, xr, k2 - 6.25 - 0.5),     # channel K3 / K2
        box(px0, k3 + 2.7, px1, k3 + 6.8),                 # K3 pin 9
        box(px0, k2 - 6.8, px1, k2 - 2.7),                 # K2 pin 2
    ]
    return unary_union(parts).intersection(BOARD)


def k4_polygon():
    kx, ky = P['K4'][0], P['K4'][1]
    jy = P['J5'][1]
    parts = [box(kx - 3.8, ky - 6.6, kx + 4.6, ky + 7.0),        # contact pads 2..4 / 7..9 + vias (not coil pads)
             box(P['J5'][0] - 3.5, ky + 7.0, P['J5'][0] + 21.1, Y0 + H)]
    return unary_union(parts).intersection(BOARD)


def host_polygon():
    keep = unary_union([iso_polygon().buffer(GAP_MM, join_style=2), k4_polygon().buffer(GAP_MM, join_style=2)])
    return BOARD.buffer(-EDGE_IN, join_style=2).difference(keep)


def rings(geom):
    if geom.is_empty:
        return []
    geoms = list(geom.geoms) if isinstance(geom, MultiPolygon) else [geom]
    out = []
    for g in geoms:
        g = g.simplify(0.01)
        out.append([(round(x, 3), round(y, 3)) for (x, y) in list(g.exterior.coords)[:-1]])
        if g.interiors:
            raise ValueError('holes not supported in zone outline')
    return out


def zone_items(nc):
    items = []
    iso = iso_polygon().buffer(-0.2, join_style=2).intersection(BOARD.buffer(-EDGE_IN, join_style=2))
    host = host_polygon()
    items.append(zone('DUT_GND_ISOLATED', nc['DUT_GND_ISOLATED'], ['In1.Cu', 'B.Cu'], rings(iso), prio=2,
                      clearance=0.3, name='DUT_GND_PLANE', tag='iso'))
    items.append(zone('GND', nc['GND'], ['In1.Cu'], rings(host), prio=0, clearance=0.2, name='HOST_GND_In1', tag='in1'))
    items.append(zone('GND', nc['GND'], ['B.Cu'], rings(host), prio=0, clearance=0.25, name='HOST_GND_B', tag='b'))
    items.append(zone('SYS_3V3', nc['SYS_3V3'], ['In4.Cu'], rings(host), prio=0, clearance=0.25, name='SYS_3V3_In4',
                      tag='in4'))
    return items


def route_keepout_polygon():
    """Area the host-net autorouter must not enter (domains grown by 0.45 mm)."""
    return unary_union([iso_polygon().buffer(0.45, join_style=2), k4_polygon().buffer(0.45, join_style=2)])


# ---------------------------------------------------------------------------------------------- fixed tracks
def fixed_tracks(nc):
    """Hand-routed DUT-domain and K4 floating-domain copper.  Returns pcb items."""
    T = []
    V = []

    def path(net, w, pts, layer='F.Cu'):
        for a, b in zip(pts, pts[1:]):
            T.append(seg(a[0], a[1], b[0], b[1], w, layer, nc[net], tag=net))

    def v(net, x, y, size=0.6, drill=0.3):
        V.append(via(x, y, nc[net], size, drill, tag=net))

    k1, k3, k2 = _k('K1'), _k('K3'), _k('K2')
    ncx = RX + 2.54                     # NC pad column
    xr = RX + 7.0                       # vertical run just right of the coil pads (inside the main block)
    j = {n: pad_xy('J4', n, P) for n in ('1', '2', '3', '4')}
    u7 = {n: pad_xy('U7', n, P) for n in ('1', '2', '3', '4', '5', '6')}

    # K1 pin 2: DUT GND -> up into the top strip, via to the In1/B.Cu DUT_GND plane, on to J4 pin 4
    y_top = k1 - 4.78 - 1.47 - 1.4
    path('DUT_GND_ISOLATED', 0.6, [(ncx, k1 - 4.78), (ncx, y_top), (xr + 1.5, y_top)])
    v('DUT_GND_ISOLATED', ncx + 1.6, y_top)
    v('DUT_GND_ISOLATED', xr + 1.5, y_top)
    v('DUT_GND_ISOLATED', ncx, y_top - 1.2)
    # K1 pin 9: shield -> channel K1/K3 -> both J4 shell pads (+ R34 / C42 shield-GND options)
    jx, jy = P['J4'][0], P['J4'][1]
    sh1 = (jx + 2.71, jy - 6.57)
    sh2 = (jx + 2.71, jy + 6.57)
    y_sh = k1 + 4.78 + 1.47 + 1.15
    path('DUT_SHIELD_ISOLATED', 0.5, [(ncx, k1 + 4.78), (ncx, y_sh), (sh1[0] - 2.6, y_sh), (sh1[0], sh1[1] - 2.6 + 0.0),
                                      sh1])
    r34 = pad_xy('R34', '1', P)
    c42 = pad_xy('C42', '1', P)
    path('DUT_SHIELD_ISOLATED', 0.4, [(sh1[0], sh1[1] - 2.6), (r34[0], sh1[1] - 2.6), r34, c42])
    path('DUT_SHIELD_ISOLATED', 0.5, [sh1, (sh1[0] + 2.6, sh1[1] + 2.6), (sh1[0] + 2.6, sh2[1] - 2.6), sh2])
    # K3 pin 2: D+ -> channel K1/K3 -> down the right-hand run -> U7 pin 1 -> pin 6 -> J4 pin 3
    y_dp = k3 - 4.78 - 1.47 - 1.15
    path('DUT_DP_ISOLATED', 0.25, [(ncx, k3 - 4.78), (ncx, y_dp), (xr, y_dp), (xr, u7['1'][1] - 0.8),
                                   (xr + 0.8, u7['1'][1]), u7['1'], u7['6'], (j['3'][0] - 1.6, u7['6'][1]),
                                   (j['3'][0] - 1.6 + 0.05, j['3'][1]), j['3']])
    # K3 pin 9: D- -> channel K3/K2 -> up the right-hand run -> U7 pin 3 -> pin 4 -> J4 pin 2
    y_dm = k3 + 4.78 + 1.47 + 1.15
    path('DUT_DM_ISOLATED', 0.25, [(ncx, k3 + 4.78), (ncx, y_dm), (xr, y_dm), (xr, u7['3'][1] + 0.8),
                                   (xr + 0.8, u7['3'][1]), u7['3'], u7['4'], (j['2'][0] - 1.6, u7['4'][1]),
                                   (j['2'][0] - 1.6 + 0.05, j['2'][1]), j['2']])
    # K2 pin 2: DUT VBUS -> channel K3/K2 -> J4 pin 1 (wide), C41, U7 pin 5 via B.Cu
    y_vb = k2 - 4.78 - 1.47 - 1.25
    xv = j['1'][0] - 2.5
    path('DUT_VBUS_ISOLATED', 0.6, [(ncx, k2 - 4.78), (ncx, y_vb), (xv, y_vb), (xv, j['1'][1]), j['1']])
    c41 = pad_xy('C41', '1', P)
    path('DUT_VBUS_ISOLATED', 0.5, [(c41[0], y_vb), c41])
    path('DUT_VBUS_ISOLATED', 0.3, [u7['5'], (u7['5'][0] + 1.2, u7['5'][1])])
    v('DUT_VBUS_ISOLATED', u7['5'][0] + 1.2, u7['5'][1], 0.5, 0.25)
    path('DUT_VBUS_ISOLATED', 0.4, [(u7['5'][0] + 1.2, u7['5'][1]), (u7['5'][0] + 1.2, j['1'][1] - 0.9),
                                    (j['1'][0] - 0.9, j['1'][1] - 0.9), j['1']], layer='B.Cu')
    tp12 = pad_xy('TP12', '1', P)
    path('DUT_VBUS_ISOLATED', 0.4, [(tp12[0], y_vb), tp12])
    # DUT GND stitching vias next to U7 pin 2, C41 pin 2, R34 / C42 pin 2 and TP11
    u72 = u7['2']
    path('DUT_GND_ISOLATED', 0.3, [u72, (u72[0] - 0.9, u72[1])])
    v('DUT_GND_ISOLATED', u72[0] - 0.9, u72[1], 0.5, 0.25)
    c412 = pad_xy('C41', '2', P)
    path('DUT_GND_ISOLATED', 0.4, [c412, (c412[0] + 0.9, c412[1])])
    v('DUT_GND_ISOLATED', c412[0] + 0.9, c412[1], 0.5, 0.25)
    for ref in ('R34', 'C42'):
        q = pad_xy(ref, '2', P)
        path('DUT_GND_ISOLATED', 0.4, [q, (q[0], q[1] - 0.9)])
        v('DUT_GND_ISOLATED', q[0], q[1] - 0.9, 0.5, 0.25)
    tp11 = pad_xy('TP11', '1', P)
    path('DUT_GND_ISOLATED', 0.3, [tp11, (tp11[0], tp11[1] + 1.4)])
    v('DUT_GND_ISOLATED', tp11[0], tp11[1] + 1.4, 0.5, 0.25)
    for (x, y) in ((xr + 3.5, Y0 + 2.0), (X0 + W - 2.0, j['4'][1] - 6), (xr + 3.0, k3), (X0 + W - 2.5, k2 - 8.5)):
        v('DUT_GND_ISOLATED', x, y, 0.5, 0.25)

    # ---------------- K4 floating contacts -> J5 (pole 1 on F.Cu below the relay, pole 2 on B.Cu under it)
    kx, ky = P['K4'][0], P['K4'][1]
    jp = {n: pad_xy('J5', n, P) for n in '123456'}
    yb = ky + 4.78 + 1.47                    # bottom-row pad outer edge
    for net, px, yrun, jn in (('K4_NC1', kx - 2.54, yb + 1.35, '1'), ('K4_COM1', kx, yb + 2.55, '2'),
                              ('K4_NO1', kx + 2.54, yb + 3.75, '3')):
        path(net, 0.4, [(px, ky + 4.78), (px, yrun), (jp[jn][0], yrun), jp[jn]])
    for i, (net, px, jn) in enumerate((('K4_NC2', kx - 2.54, '4'), ('K4_COM2', kx, '5'), ('K4_NO2', kx + 2.54, '6'))):
        vy = ky - 4.78 + 1.47 + 1.1
        path(net, 0.4, [(px, ky - 4.78), (px, vy)])
        v(net, px, vy)
        jx, jy = jp[jn]
        dy = jx - px
        path(net, 0.4, [(px, vy), (px, jy - 1.9 - dy), (jx, jy - 1.9), (jx, jy)], layer='B.Cu')
    return T + V


def silk_items():
    it = []
    iso = iso_polygon()
    # boundary drawn on F.SilkS (outline of the main block + label), K4 area outline on F.Fab-like silk
    xr0 = RX + 6.3
    it.append(gtext('ISOLATED DUT DOMAIN', X0 + W - 6.2, P['J4'][1] - 9.4, 0.7, bold=True))
    it.append(gtext('NC = CONNECTED', X0 + W - 6.2, P['J4'][1] + 9.6, 0.7))
    it.append(gtext('USB-A DUT', X0 + W - 2.4, P['J4'][1], 0.9, ang=90, bold=True))
    it.append(gtext('USB-C HOST', X0 + 1.6, P['J1'][1], 0.8, ang=90, bold=True))
    jx, jy = pad_xy('J2', '1', P)
    it.append(gtext('+5V', jx + 3.2, jy, 0.7, bold=True))
    jx, jy = pad_xy('J2', '2', P)
    it.append(gtext('GND', jx + 3.2, jy, 0.7, bold=True))
    it.append(gtext('EXT 5V IN', X0 + 1.6, P['J2'][1] + 1.75, 0.7, ang=90))
    for n, lab in zip('123456', ('NC1', 'COM1', 'NO1', 'NC2', 'COM2', 'NO2')):
        x, y = pad_xy('J5', n, P)
        it.append(gtext(lab, x, y - 2.0, 0.65, bold=True))
    it.append(gtext('K4 FLOATING CONTACTS <=30VDC 1A', P['J5'][0] + 8.75, Y0 + H - 0.9, 0.6))
    for n, lab in zip('123456', ('+5V', 'AUX1', 'AUX2', 'AUX3', 'AUX4', 'GND')):
        x, y = pad_xy('J6', n, P)
        it.append(gtext(lab, x, y + 2.0, 0.55, ang=90, just='right'))
    it.append(gtext('AUX OUT open-drain 100mA ea', P['J6'][0] + 6.35, Y0 + 0.75, 0.55))
    for n, lab in zip('12345678', ('3V3', 'TX', 'RX', 'SDA', 'SCL', 'GP27', 'GP28', 'GND')):
        x, y = pad_xy('J7', n, P)
        it.append(gtext(lab, x, y + 2.0, 0.55, ang=90, just='right'))
    it.append(gtext('HOST REFERENCED - 3.3V ONLY, NOT 5V TOLERANT', P['J7'][0] + 8.9, Y0 + 0.75, 0.55))
    for ref, lab in (('SW3', 'USB TOGGLE'), ('SW4', 'DUT RESET'), ('SW5', 'AUX TOGGLE')):
        x, y = P[ref][0], P[ref][1]
        it.append(gtext(lab, x, y - 3.6, 0.6, bold=True))
    for ref, lab in (('D15', 'CONN'), ('D16', 'ISOL')):
        x, y = P[ref][0], P[ref][1]
        it.append(gtext(lab, x, y - 3.0, 0.55))
    it.append(gtext('USB_Breaker rev A', X0 + 30, Y0 + H - 0.9, 0.7, bold=True, layer='B.SilkS', mirror=True))
    it.append(gtext('Not a safety isolation device. NC relays reconnect the DUT on power loss.', X0 + W / 2,
                    Y0 + H - 2.6, 0.6, layer='B.SilkS', mirror=True))
    # domain outlines (silk) -- iso main block left edge and K4 area
    it.append(gline(xr0 + 0.2, Y0 + 0.3, xr0 + 0.2, P['K2'][1] - 6.0, 'F.SilkS', 0.12))
    return it
