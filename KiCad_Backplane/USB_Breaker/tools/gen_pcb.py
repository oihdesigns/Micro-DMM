"""Generate USB_Breaker.kicad_pcb: placement (place.py), nets, outline, isolation zones, fixed isolated-domain
tracks.  Routing of the host domain is done afterwards over IPC (route.py) -- re-running this script WIPES it.

Stackup (6 layers, JLC06161H-like): F.Cu parts/signals | In1 GND (+ DUT GND) | In2 signals | In3 signals |
In4 SYS_3V3 plane | B.Cu signals + GND (+ DUT GND).  Domains, each on its own copper (see isolation.py for the polygons):
  host      GND / SYS_5V / SYS_3V3 / everything else
  DUT       DUT_GND_ISOLATED plane on In1 (+ B.Cu) under the USB-A port and the isolated traces
  K4        floating contacts: no pour on any layer
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sexp  # noqa: E402
from sexp import Q  # noqa: E402
import design  # noqa: E402
import gen_sch  # noqa: E402
from pcblib import load_fp, uid, gtext, grect, pads_of, courtyard  # noqa: E402
from place import P, X0, Y0, W, H  # noqa: E402

PRJ = os.path.abspath(os.path.join(HERE, '..'))
OUT = os.path.join(PRJ, 'USB_Breaker.kicad_pcb')
SHEET_FILE = {k: f for k, n, f, t in gen_sch.SHEETS}
SHEET_NAME = {k: n for k, n, f, t in gen_sch.SHEETS}
SILK_REF = ('J', 'U', 'K', 'SW', 'Q', 'Y', 'D', 'TP')


_UNC = None


def unconnected_nets():
    """(ref, pad) -> 'unconnected-(REF-PIN-PadN)' for symbol pins left open, exactly as eeschema names them."""
    global _UNC
    if _UNC is None:
        _UNC = {}
        for ref, part in design.PARTS.items():
            if part['lib'].startswith('Mechanical:'):
                continue
            sym = gen_sch.get_sym(part['lib'])
            for (u, num, name, etype, *_r) in gen_sch.pins(sym):
                if num not in part['pins']:
                    _UNC[(ref, num)] = 'unconnected-(%s-%s-Pad%s)' % (ref, name.replace('/', '{slash}'), num)
    return _UNC


def netcodes():
    names = sorted(design.nets()) + sorted(set(unconnected_nets().values()))
    return {n: i + 1 for i, n in enumerate(names)}


def place(ref, nc):
    part = design.PARTS[ref]
    x, y, a = P[ref]
    fp = load_fp(part['fp'])
    out = ['footprint', Q(part['fp'])]
    body = []
    for e in fp[2:]:
        if not isinstance(e, list):
            continue
        k = e[0]
        if k in ('version', 'generator', 'generator_version', 'layer'):
            continue
        if k == 'property':
            if e[1] in ('Datasheet', 'Description'):
                continue
            if e[1] == 'Reference':
                e[2] = Q(ref)
                lay = sexp.find1(e, 'layer')
                if lay and (not ref.startswith(SILK_REF) or ref.startswith(('TP', 'D')) and False):
                    lay[1] = Q('F.Fab')
                eff = sexp.find1(e, 'effects')
                fnt = sexp.find1(eff, 'font') if eff else None
                if fnt:
                    for sub in fnt:
                        if isinstance(sub, list) and sub[0] == 'size':
                            sub[1], sub[2] = 0.7, 0.7
                        if isinstance(sub, list) and sub[0] == 'thickness':
                            sub[1] = 0.12
            elif e[1] == 'Value':
                e[2] = Q(part['value'])
            at = sexp.find1(e, 'at')
            if at is not None:
                while len(at) < 4:
                    at.append(0)
                at[3] = (float(at[3]) + a) % 360
            if sexp.find1(e, 'uuid') is None:
                e.insert(3, ['uuid', uid(ref, 'prop', e[1])])
        if k == 'fp_text':
            at = sexp.find1(e, 'at')
            if at is not None:
                while len(at) < 4:
                    at.append(0)
                at[3] = (float(at[3]) + a) % 360
        if k == 'pad':
            at = sexp.find1(e, 'at')
            ang = ((float(at[3]) if len(at) > 3 else 0.0) + a) % 360
            if len(at) > 3:
                at[3] = ang
            elif ang:
                at.append(ang)
            num = str(e[1])
            net = part['pins'].get(num) or unconnected_nets().get((ref, num))
            for sub in list(e):
                if isinstance(sub, list) and sub and sub[0] in ('net', 'uuid'):
                    e.remove(sub)
            if net:
                e.append(['net', nc[net], Q(net)])
            e.append(['uuid', uid(ref, 'pad', num, sexp.dump(at))])
        body.append(e)
    out += [['layer', Q('F.Cu')], ['uuid', uid(ref, 'fp')], ['at', x, y] + ([a] if a else [])]
    key = part['sheet']
    tail = [['path', Q('/%s/%s' % (gen_sch.SHEET_UUID[key], gen_sch.sym_uuid(key, ref)))],
            ['sheetname', Q('/%s/' % SHEET_NAME[key])], ['sheetfile', Q(SHEET_FILE[key])]]
    attrs = []
    if part['dnp']:
        attrs.append('dnp')
    if part['lib'].startswith(('Connector:TestPoint', 'Mechanical:')):
        attrs.append('exclude_from_bom')
    sym = gen_sch.get_sym(part['lib'])
    desc = part['desc'] or gen_sch.prop(sym, 'Description')
    ds = gen_sch.prop(sym, 'Datasheet')
    ds = '' if ds == '~' else ds
    props = [['property', Q('Datasheet'), Q(ds), ['at', 0, 0, 0], ['layer', Q('F.Fab')], ['hide', 'yes'],
              ['uuid', uid(ref, 'ds')], ['effects', ['font', ['size', 1, 1], ['thickness', 0.15]]]],
             ['property', Q('Description'), Q(desc), ['at', 0, 0, 0], ['layer', Q('F.Fab')], ['hide', 'yes'],
              ['uuid', uid(ref, 'desc')], ['effects', ['font', ['size', 1, 1], ['thickness', 0.15]]]]]
    for k2, f2 in (('pn', 'MPN'), ('mfr', 'Manufacturer'), ('lcsc', 'LCSC')):
        if part[k2]:
            props.append(['property', Q(f2), Q(part[k2]), ['at', 0, 0, 0], ['layer', Q('F.Fab')], ['hide', 'yes'],
                          ['uuid', uid(ref, f2)], ['effects', ['font', ['size', 1, 1], ['thickness', 0.15]]]])
    lib_props = [b for b in body if b[0] == 'property']
    rest = []
    for b in body:
        if b[0] == 'property':
            continue
        if b[0] == 'attr' and attrs:
            b = list(b) + [x for x in attrs if x not in b]
        rest.append(b)
    return out + lib_props + props + tail + rest


HEADER = r'''(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")
 (general (thickness 1.6) (legacy_teardrops no))
 (paper "A4")
 (title_block (title "USB_Breaker") (date "2026-12-13") (rev "A") (company "OIH Designs") (comment 1 "Programmable USB disconnect, DUT power monitor, relay controller"))
 (layers
  (0 "F.Cu" signal) (4 "In1.Cu" power) (6 "In2.Cu" signal) (8 "In3.Cu" signal) (10 "In4.Cu" power) (2 "B.Cu" signal)
  (9 "F.Adhes" user "F.Adhesive") (11 "B.Adhes" user "B.Adhesive") (13 "F.Paste" user) (15 "B.Paste" user)
  (5 "F.SilkS" user "F.Silkscreen") (7 "B.SilkS" user "B.Silkscreen") (1 "F.Mask" user) (3 "B.Mask" user)
  (17 "Dwgs.User" user "User.Drawings") (19 "Cmts.User" user "User.Comments") (21 "Eco1.User" user "User.Eco1")
  (23 "Eco2.User" user "User.Eco2") (25 "Edge.Cuts" user) (27 "Margin" user) (31 "F.CrtYd" user "F.Courtyard")
  (29 "B.CrtYd" user "B.Courtyard") (35 "F.Fab" user) (33 "B.Fab" user))
 (setup
  (stackup
   (layer "F.SilkS" (type "Top Silk Screen")) (layer "F.Paste" (type "Top Solder Paste"))
   (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01)) (layer "F.Cu" (type "copper") (thickness 0.035))
   (layer "dielectric 1" (type "prepreg") (thickness 0.0764) (material "FR4") (epsilon_r 4.1) (loss_tangent 0.02))
   (layer "In1.Cu" (type "copper") (thickness 0.0152))
   (layer "dielectric 2" (type "core") (thickness 0.3) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
   (layer "In2.Cu" (type "copper") (thickness 0.0152))
   (layer "dielectric 3" (type "prepreg") (thickness 0.4724) (material "FR4") (epsilon_r 4.4) (loss_tangent 0.02))
   (layer "In3.Cu" (type "copper") (thickness 0.0152))
   (layer "dielectric 4" (type "core") (thickness 0.3) (material "FR4") (epsilon_r 4.6) (loss_tangent 0.02))
   (layer "In4.Cu" (type "copper") (thickness 0.0152))
   (layer "dielectric 5" (type "prepreg") (thickness 0.0764) (material "FR4") (epsilon_r 4.1) (loss_tangent 0.02))
   (layer "B.Cu" (type "copper") (thickness 0.035)) (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
   (layer "B.Paste" (type "Bottom Solder Paste")) (layer "B.SilkS" (type "Bottom Silk Screen"))
   (copper_finish "HAL lead-free") (dielectric_constraints no))
  (pad_to_mask_clearance 0)
  (allow_soldermask_bridges_in_footprints no)
  (tenting front back))
'''


def check_placement():
    """Courtyard overlaps and off-board parts (quick geometric pre-DRC)."""
    boxes = {r: courtyard(r, P) for r in design.PARTS}
    probs = []
    refs = sorted(boxes)
    for i, a in enumerate(refs):
        ax0, ay0, ax1, ay1 = boxes[a]
        if ax0 < X0 - 2 or ay0 < Y0 - 0.2 or ax1 > X0 + W + 2 or ay1 > Y0 + H + 0.2:
            if a not in ('J1', 'J2', 'J4', 'J5'):
                probs.append(('OFFBOARD', a, tuple(round(v, 2) for v in boxes[a])))
        for b in refs[i + 1:]:
            bx0, by0, bx1, by1 = boxes[b]
            ox = min(ax1, bx1) - max(ax0, bx0)
            oy = min(ay1, by1) - max(ay0, by0)
            if ox > 0.02 and oy > 0.02:
                probs.append(('OVERLAP', a, b, round(ox, 2), round(oy, 2)))
    return probs


def build(extra_items=None, zones=True):
    nc = netcodes()
    missing = [r for r in design.PARTS if r not in P]
    assert not missing, 'unplaced: %s' % missing
    items = []
    for ref in sorted(design.PARTS, key=lambda r: (r.rstrip('0123456789'), int(''.join(c for c in r if c.isdigit()) or 0))):
        items.append(place(ref, nc))
    items.append(['gr_rect', ['start', X0, Y0], ['end', X0 + W, Y0 + H], ['stroke', ['width', 0.1], ['type', 'default']],
                  ['fill', 'no'], ['layer', Q('Edge.Cuts')], ['uuid', uid('edge')]])
    if zones:
        import isolation
        import stitch
        items += isolation.zone_items(nc)
        fixed = isolation.fixed_tracks(nc)
        items += fixed
        sv, sfail = stitch.plane_vias(nc, fixed)
        items += sv
        print('plane vias:', len(sv) // 2, 'failed:', sfail)
        items += isolation.silk_items()
    items += extra_items or []
    txt = HEADER
    txt += ' (net 0 "")\n' + ''.join(' (net %d "%s")\n' % (c, n) for n, c in sorted(nc.items(), key=lambda t: t[1]))
    txt += ''.join(' ' + sexp.dump(it, 1) + '\n' for it in items)
    txt += ' (embedded_fonts no)\n)\n'
    with open(OUT, 'w', encoding='utf-8', newline='') as f:
        f.write(txt)
    return len(items)


if __name__ == '__main__':
    probs = check_placement()
    for p in probs:
        print(*p)
    n = build(zones='--nozones' not in sys.argv)
    print('wrote', OUT, n, 'items;', len(probs), 'placement problems')
