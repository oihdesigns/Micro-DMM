"""Print pads (num, type, at, size, drill) of stock footprints.  usage: fpdump.py Lib:Name ..."""
import sys, os, sexp
FP = 'C:/Program Files/KiCad/10.0/share/kicad/footprints'
for fid in sys.argv[1:]:
    lib, name = fid.split(':')
    p = os.path.join(FP, lib + '.pretty', name + '.kicad_mod')
    if not os.path.exists(p):
        p = os.path.join(os.path.dirname(__file__), '..', lib + '.pretty', name + '.kicad_mod')
    t = sexp.parse(open(p, encoding='utf-8').read())[0]
    print('==', fid)
    for pad in sexp.find(t, 'pad'):
        at = sexp.find1(pad, 'at'); sz = sexp.find1(pad, 'size'); dr = sexp.find1(pad, 'drill')
        print('  %-4s %-12s %-8s at=%s size=%s drill=%s' % (pad[1], pad[2], pad[3], at[1:], sz[1:], dr[1:] if dr else ''))
    for k in ('fp_line', 'fp_rect'):
        pass
    cy = [e for e in t if isinstance(e, list) and e and e[0] in ('fp_line', 'fp_rect', 'fp_poly') and any(isinstance(x, list) and x[0] == 'layer' and 'CrtYd' in str(x[1]) for x in e)]
    xs, ys = [], []
    for e in cy:
        for x in e:
            if isinstance(x, list) and x[0] in ('start', 'end'):
                xs.append(float(x[1])); ys.append(float(x[2]))
    if xs: print('  courtyard x %.2f..%.2f y %.2f..%.2f' % (min(xs), max(xs), min(ys), max(ys)))
