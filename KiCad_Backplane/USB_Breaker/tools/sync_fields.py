"""Copy Value / MPN / Manufacturer / LCSC / Description from design.py into the (routed) board without touching
copper -- use this instead of gen_pcb.py after routing (gen_pcb wipes the routing)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sexp  # noqa: E402
from sexp import Q  # noqa: E402
import design  # noqa: E402
import gen_sch  # noqa: E402

p = os.path.join(HERE, '..', 'USB_Breaker.kicad_pcb')
t = sexp.parse(open(p, encoding='utf-8').read())[0]
n = 0
for fp in sexp.find(t, 'footprint'):
    props = {str(e[1]): e for e in sexp.find(fp, 'property')}
    ref = str(props['Reference'][2])
    part = design.PARTS.get(ref)
    if not part:
        continue
    desc = part['desc'] or gen_sch.prop(gen_sch.get_sym(part['lib']), 'Description')
    for k, v in (('Value', part['value']), ('MPN', part['pn']), ('Manufacturer', part['mfr']), ('LCSC', part['lcsc']),
                 ('Description', desc)):
        if k in props and str(props[k][2]) != v:
            props[k][2] = Q(v)
            n += 1
open(p, 'w', encoding='utf-8', newline='').write(sexp.dump(t) + '\n')
print('updated', n, 'fields')
