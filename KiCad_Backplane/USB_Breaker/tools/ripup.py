"""Delete all tracks / vias of the given nets (plane nets GND / SYS_3V3 and the isolated domains are refused)."""
import sys
import kipc
from route import DOC, commit, PLANE_NETS, DOMAIN_NETS
nets = set(a for a in sys.argv[1:] if not a.startswith('--')) - PLANE_NETS - DOMAIN_NETS
c = kipc.Client()
ids = []
for typ in ('KOT_PCB_TRACE', 'KOT_PCB_VIA', 'KOT_PCB_ARC'):
    for it in c.call('kiapi.common.commands.GetItems', {'header': {'document': DOC}, 'types': [typ]}).get('items', []):
        if it.get('net', {}).get('name') in nets:
            ids.append(it['id'])
commit(c, lambda: c.call('kiapi.common.commands.DeleteItems', {'header': {'document': DOC}, 'item_ids': ids}), 'rip-up')
c.call('kiapi.common.commands.SaveDocument', {'document': DOC})
print('ripped', len(ids), 'items on', len(nets), 'nets')
