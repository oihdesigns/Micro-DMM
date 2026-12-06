#!/bin/sh
# tools/drc.sh -- DRC + schematic parity summary (run from the project root)
K="/c/Users/Nick/AppData/Local/Programs/Backplane-KiCad/10.99.0-bp.6/bin/kicad-cli.exe"
"$K" pcb drc --refill-zones --schematic-parity --format json --severity-all -o build/drc.json AMCs_XIAO_board.kicad_pcb 2>&1 | grep -v -i fontconfig
py -3 - "$@" <<'PY'
import json, sys
from collections import Counter
d = json.load(open('build/drc.json'))
c = Counter()
for k in ('violations', 'unconnected_items', 'schematic_parity'):
    for v in d.get(k, []):
        c[(k, v['severity'], v['type'])] += 1
for k, v in sorted(c.items()): print(k, v)
show = set(sys.argv[1:]) or {'courtyards_overlap', 'clearance', 'shorting_items', 'copper_edge_clearance', 'hole_clearance', 'items_not_allowed'}
for v in d['violations']:
    if v['type'] in show:
        print(v['type'], ' | '.join(i['description'][:60] for i in v['items']))
for v in d.get('schematic_parity', [])[:30]:
    print('PARITY', v['type'], v['description'][:80], [i['description'][:60] for i in v['items']])
PY
