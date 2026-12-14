"""USB_Breaker placement: ref -> (x, y, rotation).  Board (100,100)-(195,165), 95 x 65 mm (grown from 85 x 60 on 2026-12-13 for routing room).

Big parts are placed by hand (MANUAL).  Every other part is auto-placed next to the pad it serves (its HINT, or
the first big-part pad sharing a non-rail net) by a greedy spiral search that never overlaps courtyards, keeps
host parts out of the isolated DUT region / K4 floating region and keeps DUT parts inside theirs.

Floor plan
  left edge     J1 USB-C (y 112), J2 EXT 5 V terminal (y 126-130)
  top edge      J7 expansion header, J6 AUX relay header (+ AUX1-4 drivers below it)
  centre        USB2512B (U4) beside J1, RP2040 (U5) + flash + crystal, power mux / LDO left
  right         relay column K1 (GND/shield, y 114), K3 (D+/D-, y 130), K2 (VBUS, y 146) rotated 180 deg so the
                NC pins face the USB-A port (J4, right edge, front +x).  Right of / between the relay NC pads is
                the isolated DUT domain.
  bottom-left   K4 + J5 terminal (floating contacts)
  bottom-right  user buttons SW3-5 + CONNECTED / ISOLATED LEDs; shunt + INA228 + port switch left of K2
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design  # noqa: E402
from pcblib import courtyard, pads_of  # noqa: E402

X0, Y0, W, H = 100.0, 100.0, 95.0, 65.0
RX = 168.0
MANUAL = {
    'H1': (103.3, 103.3, 0), 'H2': (191.5, 103.5, 0), 'H3': (103.3, 161.7, 0), 'H4': (191.5, 151.0, 0),
    'J1': (103.2, 113.0, 270), 'J2': (104.0, 128.0, 270),
    'J7': (110.0, 102.6, 90), 'J6': (136.0, 102.6, 90),
    'U1': (111.4, 113.0, 180), 'U4': (122.0, 113.0, 90), 'Y1': (115.6, 119.8, 0),
    'U2': (115.0, 127.5, 0), 'Q1': (110.8, 131.2, 270), 'U3': (104.8, 141.6, 90),
    'U5': (140.0, 125.0, 0), 'U6': (132.0, 118.0, 90), 'Y2': (139.0, 134.8, 0),
    'SW1': (129.5, 132.8, 0), 'SW2': (152.0, 133.5, 90), 'J3': (150.0, 118.0, 90),
    'K1': (RX, 114.5, 180), 'K3': (RX, 131.5, 180), 'K2': (RX, 148.5, 180),
    'J4': (183.0, 132.5, 90), 'U7': (178.2, 132.5, 0),
    'U8': (145.0, 151.5, 180), 'R42': (154.5, 150.0, 0), 'U9': (154.5, 156.2, 90),
    'K4': (120.4, 148.0, 0), 'J5': (111.5, 161.0, 0),
    'SW3': (165.6, 161.6, 0), 'SW4': (174.6, 161.6, 0), 'SW5': (183.6, 161.6, 0),
}
# small parts that need an exact spot
MANUAL.update({
    'D15': (170.1, 162.4, 90), 'D16': (179.1, 162.4, 90),
    'C41': (177.4, 138.1, 0), 'R34': (188.6, 122.5, 90), 'C42': (190.4, 122.5, 90),
    'TP11': (186.6, 104.4, 0), 'TP12': (176.6, 141.95, 0),
    'R43': (152.0, 153.8, 90), 'R44': (157.0, 153.8, 90),
})

# preferred anchor pad for parts whose only nets are rails (decoupling) or that should hug a specific pin
HINT = {
    'R22': ('U5', '47'), 'R23': ('U5', '46'), 'C11': ('U4', '5'), 'C12': ('U4', '10'), 'C13': ('U4', '29'), 'C14': ('U4', '36'), 'C15': ('U4', '15'),
    'C16': ('U4', '23'), 'C17': ('U4', '29'), 'C18': ('U4', '14'), 'C19': ('U4', '34'),
    'C26': ('U5', '1'), 'C27': ('U5', '10'), 'C28': ('U5', '22'), 'C29': ('U5', '33'), 'C30': ('U5', '42'),
    'C31': ('U5', '49'), 'C32': ('U5', '23'), 'C33': ('U5', '50'), 'C34': ('U5', '45'), 'C35': ('U5', '44'),
    'C36': ('U5', '48'), 'C37': ('U5', '43'), 'C38': ('U5', '1'), 'C23': ('U6', '8'),
    'C1': ('J1', 'A4'), 'C2': ('J1', 'B9'), 'D1': ('J1', 'A9'), 'R3': ('J1', 'SH'), 'TP1': ('J1', 'A4'),
    'C4': ('U2', '3'), 'C5': ('U2', '6'), 'C6': ('U2', '2'), 'C7': ('U2', '7'),
    'C8': ('U3', '1'), 'C9': ('U3', '3'), 'C10': ('U3', '3'), 'C3': ('Q1', '2'), 'D2': ('Q1', '2'),
    'C39': ('K3', '1'), 'C40': ('K1', '1'), 'C43': ('U8', '6'), 'C44': ('U8', '6'), 'C49': ('U9', '6'),
    'C45': ('U8', '1'), 'C46': ('U8', '1'), 'C47': ('U8', '1'), 'C50': ('J6', '1'),
    'TP3': ('U2', '2'), 'TP4': ('U3', '3'), 'TP5': ('U3', '2'), 'TP6': ('SW5', '2'), 'TP2': ('Q1', '2'),
    'R31': ('K2', '8'), 'TP16': ('K2', '8'),
    'R50': ('K4', '1'), 'D10': ('K4', '1'),
    'R9': ('U3', '3'), 'D3': ('U3', '3'),
    'R62': ('SW3', '1'), 'R63': ('SW4', '1'),
    'TP13': ('R27', '1'), 'TP14': ('R29', '1'), 'TP15': ('R32', '1'), 'TP23': ('R48', '1'),
    'TP19': ('U9', '4'), 'TP20': ('U9', '5'), 'TP21': ('U9', '3'), 'TP17': ('R43', '1'), 'TP18': ('R44', '1'),
    'TP8': ('J3', '1'), 'TP9': ('J3', '3'), 'TP10': ('SW2', '1'), 'TP7': ('C22', '1'), 'TP22': ('C47', '1'),
    'TP24': ('J7', '2'), 'TP25': ('J7', '3'), 'TP6': ('SW5', '2'),
}
# driver groups: anchor at the relay coil (-) pad, or at the AUX connector pin
DRIVER_ANCHOR = {'K1_COIL': ('K1', '6'), 'K2_COIL': ('K2', '6'), 'K3_COIL': ('K3', '6'), 'K4_COIL': ('K4', '10'),
                 'AUX1_OUT': ('J6', '2'), 'AUX2_OUT': ('J6', '3'), 'AUX3_OUT': ('J6', '4'), 'AUX4_OUT': ('J6', '5')}
RAILS = {'GND', 'SYS_3V3', 'SYS_5V', 'HOST_VBUS', 'EXT_5V', 'DUT_GND_ISOLATED'}

ISO_RECT = (169.3, 100.0, 195.0, 141.5)           # isolated DUT region (coarse, for placement only)
K4_RECT = (107.4, 139.5, 132.0, 165.0)
HOST_FORBID = (169.3, 100.0, 195.0, 158.0)     # right of the relay NC pads: DUT domain + relay ends            # floating K4 contact region (coarse)
ISO_PARTS = {'J4', 'U7', 'C41', 'R34', 'C42', 'TP11', 'TP12'}
K4_PARTS = {'K4', 'J5'}
GAP = 0.2
RING = {'U4': 1.7, 'U5': 1.9, 'U6': 0.6, 'U9': 0.6, 'U2': 0.6, 'U8': 0.6}    # fan-out clearance kept free


def _overlap(a, b, gap=GAP):
    return not (a[2] + gap <= b[0] or b[2] + gap <= a[0] or a[3] + gap <= b[1] or b[3] + gap <= a[1])


def _inside(box, rect):
    return box[0] >= rect[0] and box[1] >= rect[1] and box[2] <= rect[2] and box[3] <= rect[3]


def _touches(box, rect):
    return _overlap(box, rect, 0.0)


def target_of(ref, P):
    if ref in HINT:
        b, pin = HINT[ref]
        for (n, x, y, *_r) in pads_of(b, P):
            if n == pin:
                return x, y
    nets = [n for n in design.PARTS[ref]['pins'].values() if n not in RAILS]
    mcu_nets = set(design.PARTS['U5']['pins'].values())
    nets.sort(key=lambda n: (n not in DRIVER_ANCHOR, n in mcu_nets))
    for n in nets:
        if n in DRIVER_ANCHOR:
            b, pin = DRIVER_ANCHOR[n]
            for (pn, x, y, *_r) in pads_of(b, P):
                if pn == pin:
                    return x, y
    for n in nets:
        for b in P:
            if b == ref:
                continue
            for pn, net in design.PARTS[b]['pins'].items():
                if net == n:
                    for (q, x, y, *_r) in pads_of(b, P):
                        if q == pn:
                            return x, y
    return None


def autoplace(P):
    order = [r for r in design.PARTS if r not in P]
    # parts attached to something already placed first; drivers (gate R) after their FET
    pending = list(order)
    boxes = {r: courtyard(r, P) for r in P}
    progress = True
    fails = []
    while pending and progress:
        progress = False
        for ref in list(pending):
            t = target_of(ref, P)
            if t is None:
                continue
            pending.remove(ref)
            progress = True
            spot = _search(ref, t, P, boxes)
            if spot is None:
                fails.append(ref)
                continue
            P[ref] = spot
            boxes[ref] = courtyard(ref, P)
    return fails + pending


def _search(ref, t, P, boxes):
    tx, ty = t
    iso = ref in ISO_PARTS
    best = None
    for rr in range(0, 64):
        r = rr * 0.35
        n = max(1, int(2 * math.pi * r / 0.35))
        cands = []
        for k in range(n):
            a = 2 * math.pi * k / n
            cands.append((tx + r * math.cos(a), ty + r * math.sin(a)))
        for (x, y) in cands:
            x, y = round(x / 0.05) * 0.05, round(y / 0.05) * 0.05
            for rot in (0, 90):
                P[ref] = (x, y, rot)
                bx = courtyard(ref, P)
                if bx[0] < X0 + 0.3 or bx[1] < Y0 + 0.3 or bx[2] > X0 + W - 0.3 or bx[3] > Y0 + H - 0.3:
                    continue
                if iso and not _inside(bx, ISO_RECT):
                    continue
                if not iso and (_touches(bx, ISO_RECT) or _touches(bx, HOST_FORBID)):
                    continue
                if _touches(bx, K4_RECT):
                    continue
                if any(_overlap(bx, b) for b in boxes.values()):
                    continue
                if any(rr_ in boxes and _overlap(bx, boxes[rr_], RING[rr_]) for rr_ in RING):
                    continue
                # prefer the pad nearest the target: distance from target to closest pad of this part
                d = min(math.hypot(px - tx, py - ty) for (_n, px, py, *_q) in pads_of(ref, P))
                if best is None or d < best[0]:
                    best = (d, (x, y, rot))
        if best is not None and rr * 0.35 > best[0] + 0.7:
            break
    if ref in P:
        del P[ref]
    return best[1] if best else None


def _cached():
    import hashlib
    import json
    src = open(os.path.join(HERE, 'place.py'), encoding='utf-8').read() + json.dumps(
        {r: [p['fp'], sorted(p['pins'].items())] for r, p in design.PARTS.items()}, sort_keys=True)
    h = hashlib.sha1(src.encode()).hexdigest()
    cache = os.path.join(HERE, '..', 'build', 'place_cache.json')
    if os.path.exists(cache):
        c = json.load(open(cache))
        if c.get('hash') == h:
            return {k: tuple(v) for k, v in c['P'].items()}, c['failed']
    p = dict(MANUAL)
    failed = autoplace(p)
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    json.dump({'hash': h, 'P': p, 'failed': failed}, open(cache, 'w'))
    return p, failed


P, FAILED = _cached()

if __name__ == '__main__':
    print(len(P), 'placed; failed:', FAILED)
