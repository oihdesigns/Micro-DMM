#!/bin/sh
# tools/drc.sh [types...] -- DRC (refill zones) + parity summary; run from anywhere
cd "$(dirname "$0")/.."
K="/c/Program Files/KiCad/backplane-kicad-windows-x86_64-10.99.0-bp.13.5/bin/kicad-cli.exe"
"$K" pcb drc --refill-zones --schematic-parity --format json --severity-all -o build/drc.json USB_Breaker.kicad_pcb 2>&1 | grep -v -i fontconfig | tail -2
py -3 - "$@" <<'PY'
import json, sys
from collections import Counter
d = json.load(open('build/drc.json'))
c = Counter()
for k in ('violations', 'unconnected_items', 'schematic_parity'):
    for v in d.get(k, []):
        c[(k, v['severity'], v['type'])] += 1
for k, v in sorted(c.items()): print(k, v)
show = set(sys.argv[1:])
for v in d['violations']:
    if v['type'] in show:
        print(v['type'], ' | '.join(i['description'][:70] + ' @%.2f,%.2f' % (i['pos']['x'], i['pos']['y']) for i in v['items']))
for v in d.get('schematic_parity', [])[:20]:
    print('PARITY', v['type'], v['description'][:80], [i['description'][:60] for i in v['items']])
PY
