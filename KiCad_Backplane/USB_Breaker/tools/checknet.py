"""Compare the exported schematic netlist (build/net.net) with design.py pin-by-pin."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sexp, design
t = sexp.parse(open(os.path.join(HERE, '..', 'build', 'net.net'), encoding='utf-8').read())[0]
got = {}
for n in sexp.find(sexp.find1(t, 'nets'), 'net'):
    name = str(sexp.find1(n, 'name')[1]).lstrip('/')
    for nd in sexp.find(n, 'node'):
        got[(str(sexp.find1(nd, 'ref')[1]), str(sexp.find1(nd, 'pin')[1]))] = name
bad = 0
for ref, p in design.PARTS.items():
    for pin, net in p['pins'].items():
        g = got.get((ref, pin))
        if g != net:
            bad += 1
            print('MISMATCH', ref, pin, 'want', net, 'got', g)
extra = [(k, v) for k, v in got.items() if k[0] in design.PARTS and k[1] not in design.PARTS[k[0]]['pins']
         and not v.startswith('unconnected-')]
print('mismatches:', bad, ' unexpected connected pins:', extra[:20])
