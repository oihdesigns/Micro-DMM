"""Route DRC 'unconnected_items' pairs directly (item UUIDs from build/drc.json).
  drcjoin.py [--B] [--novia] SUBSTR [SUBSTR ...]   (only pairs whose description contains a SUBSTR; 'ALL' = every pair)
Run tools/drc.sh first.  Saves at the end."""
import json, os, sys
import kipc
from route import DOC, commit, tmp_keepout, save

HERE = os.path.dirname(os.path.abspath(__file__))


def main(a):
    layer = 'BL_B_Cu' if '--B' in a else 'BL_F_Cu'
    keys = [x for x in a if not x.startswith('--')]
    d = json.load(open(os.path.join(HERE, '..', 'build', 'drc.json')))
    c = kipc.Client()
    tmp_keepout(c, True)
    try:
        for u in d['unconnected_items']:
            desc = u['items'][0]['description']
            if 'ALL' not in keys and not any(k in desc for k in keys):
                continue
            ids = [{'value': i['uuid']} for i in u['items']]
            try:
                r = commit(c, lambda: c.call('kiapi.backplane.SketchRoute', {
                    'board': DOC, 'items': ids, 'preferred_layer': layer, 'corner_mode': 'SRCM_MITERED_45',
                    'time_limit_ms': 15000, 'disallow_vias': '--novia' in a}), 'join')
            except kipc.ApiError as e:
                r = {'error': str(e)}
            print(desc[:60], {k: r.get(k) for k in ('connections', 'routed', 'failed', 'vias', 'error') if r.get(k)}, flush=True)
    finally:
        tmp_keepout(c, False)
        save(c)


if __name__ == '__main__':
    main(sys.argv[1:])
