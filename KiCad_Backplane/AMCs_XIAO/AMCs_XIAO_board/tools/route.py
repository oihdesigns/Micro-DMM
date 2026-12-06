"""Route AMCs_XIAO_board's low-voltage side with Backplane SketchRoute over IPC.

Run against `kicad-cli api-server --socket <kipc.SOCKET>` with the board open, after stitch_planes.py.
  route.py              full pass: temp inner-layer track keepout, ORDER on F.Cu, failures again on B.Cu
  route.py NET [NET..]  just those nets (add --back for B.Cu, --slow for 20 s per net)
Every net is one commit; the board is saved at the end.  build_pcb.py regenerates the board and WIPES this.
"""
import sys
import json
import kipc

DOC = {'type': 'DOCTYPE_PCB', 'board_filename': 'AMCs_XIAO_board.kicad_pcb'}
AF = '/Analog front end/'
MC = '/MCU and interfaces/'
PW = '/Power/'
ORDER = [
    # sensitive analog: AMC outputs -> 100R -> ADS1115 (short, keep first so they get the direct paths)
    AF + 'OutP_v', AF + 'OutN_v', 'Net-(U1-AIN0)', 'Net-(U1-AIN1)',
    AF + 'OutP_I', AF + 'OutN_I', 'Net-(U2-AIN2)', 'Net-(U2-AIN3)',
    AF + 'VDD_ADC_V', AF + 'VDD_ADC_I', AF + 'VDD_AMC_V', AF + 'VDD_AMC_I',
    AF + 'ADDR_V', AF + 'ADDR_I', 'Net-(U1-ALERT{slash}RDY)', 'Net-(U2-ALERT{slash}RDY)',
    # power tree
    'EXT_5V_IN', '5V_SYS', PW + '5V_LDO_ADC', PW + '5V_LDO_AMP', PW + 'LDO_ADC', PW + 'LDO_AMP',
    'EXT_3V3_IN', PW + 'EXT_3V3', PW + 'LM_CE', '3V3_ADC', PW + '3V3_AMP',
    PW + 'CT_V', PW + 'CT_I', '3V3_AMP_V_SW', '3V3_AMP_I_SW',
    # I2C
    'SDA', 'SCL', 'I2C_PU', 'I2C_VCC', MC + 'I2C_ISO_G', MC + 'SDA_MCU', MC + 'SCL_MCU', MC + '3V3_MCU',
    # MCU signals
    'AMP_V_EN', 'AMP_I_EN', MC + 'EN_V_MCU', MC + 'EN_I_MCU', 'ALERT_V', 'ALERT_I', 'DIAG_V', 'DIAG_I',
    MC + 'TRIG', MC + 'TRIG_MCU', MC + 'UART_TX', MC + 'UART_RX', MC + 'TX_MCU', MC + 'RX_MCU', MC + 'UART_VCC',
]
SKIP = {'GND'}


def pt(x, y):
    return {'point': {'x_nm': str(int(x * 1e6)), 'y_nm': str(int(y * 1e6))}}


def commit(c, fn, msg):
    cm = c.call('kiapi.common.commands.BeginCommit', {'header': {'document': DOC}})
    try:
        r = fn()
    except kipc.ApiError:
        c.call('kiapi.common.commands.EndCommit', {'id': cm['id'], 'action': 'CMA_DROP', 'header': {'document': DOC}})
        raise
    c.call('kiapi.common.commands.EndCommit', {'id': cm['id'], 'action': 'CMA_COMMIT', 'message': msg,
                                              'header': {'document': DOC}})
    return r


def pads_by_net(c, copper=True):
    """net -> item ids: pads, plus existing tracks/vias (so ratsnest edges that end on copper are routable)."""
    kinds = ['KOT_PCB_PAD'] + (['KOT_PCB_TRACE', 'KOT_PCB_VIA'] if copper else [])
    bynet = {}
    for k in kinds:
        for p in c.call('kiapi.common.commands.GetItems', {'header': {'document': DOC}, 'types': [k]}).get('items', []):
            n = p.get('net', {}).get('name', '')
            if n and not n.startswith('unconnected-'):
                bynet.setdefault(n, []).append(p['id'])
    return bynet


def route(c, nets, layer, time_ms):
    bynet = pads_by_net(c)
    report = {}
    for n in nets:
        if n not in bynet or len(bynet[n]) < 2:   # (bynet includes copper)
            print('skip', n)
            continue
        try:
            r = commit(c, lambda: c.call('kiapi.backplane.SketchRoute', {
                'board': DOC, 'items': bynet[n], 'preferred_layer': layer,
                'corner_mode': 'SRCM_MITERED_45', 'time_limit_ms': time_ms}), 'route ' + n)
        except kipc.ApiError as e:
            r = {'error': str(e)}
        report[n] = {k: r.get(k) for k in ('connections', 'routed', 'failed', 'vias', 'timed_out', 'error') if r.get(k)}
        print('%-34s %s' % (n, report[n]), flush=True)
    return {n: r for n, r in report.items()
            if r.get('failed') or r.get('error') or (r.get('routed') or 0) < (r.get('connections') or 0)}


def tmp_keepout(c, on):
    zones = c.call('kiapi.common.commands.GetItems', {'header': {'document': DOC}, 'types': ['KOT_PCB_ZONE']}).get('items', [])
    old = [z['id'] for z in zones if z.get('name') == 'TMP_NO_INNER_TRACKS']
    if old:
        commit(c, lambda: c.call('kiapi.common.commands.DeleteItems', {'header': {'document': DOC}, 'item_ids': old}),
               'drop tmp keepout')
    if on:
        commit(c, lambda: c.call('kiapi.common.commands.CreateItems', {'header': {'document': DOC}, 'items': [{
            '@type': 'type.googleapis.com/kiapi.board.types.Zone', 'type': 'ZT_RULE_AREA',
            'layers': ['BL_In1_Cu', 'BL_In2_Cu'], 'name': 'TMP_NO_INNER_TRACKS',
            'outline': {'polygons': [{'outline': {'nodes': [pt(100, 70), pt(240, 70), pt(240, 130), pt(100, 130)],
                                                  'closed': True}}]},
            'rule_area_settings': {'keepout_copper': False, 'keepout_vias': False, 'keepout_tracks': True}}]}),
            'tmp keepout')


def save(c):
    c.call('kiapi.board.commands.RefillZones', {'board': DOC})
    c.call('kiapi.common.commands.SaveDocument', {'document': DOC})
    print('saved')


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    c = kipc.Client()
    tmp_keepout(c, True)
    try:
        if args:
            bad = route(c, args, 'BL_B_Cu' if '--back' in sys.argv else 'BL_F_Cu',
                        20000 if '--slow' in sys.argv else 6000)
        else:
            nets = ORDER + sorted(set(pads_by_net(c)) - set(ORDER) - SKIP - {n for n in pads_by_net(c) if 'HGND' in n})
            bad = route(c, ORDER, 'BL_F_Cu', 6000)
            if bad:
                print('---- retry on B.Cu')
                bad = route(c, list(bad), 'BL_B_Cu', 15000)
    finally:
        tmp_keepout(c, False)
        save(c)
    print('FAILED/PARTIAL:', json.dumps(bad, indent=0))


if __name__ == '__main__':
    main()
