"""Stage 3: power tree + local supplies (after route_analog.py and stitch_planes.py)."""
import kipc
from route import route, tmp_keepout, save, AF, PW

NETS = ['EXT_5V_IN', '5V_SYS', PW + '5V_LDO_ADC', PW + '5V_LDO_AMP', PW + 'LDO_ADC', PW + 'LDO_AMP',
        'EXT_3V3_IN', PW + 'EXT_3V3', PW + 'LM_CE', '3V3_ADC', PW + '3V3_AMP',
        PW + 'CT_V', PW + 'CT_I', '3V3_AMP_V_SW', '3V3_AMP_I_SW',
        AF + 'VDD_ADC_V', AF + 'VDD_ADC_I', AF + 'VDD_AMC_V', AF + 'VDD_AMC_I']


def main():
    c = kipc.Client()
    tmp_keepout(c, True)
    try:
        bad = route(c, NETS, 'BL_F_Cu', 8000)
        if bad:
            print('---- retry on B.Cu')
            bad = route(c, list(bad), 'BL_B_Cu', 15000)
        print('power failures:', bad)
    finally:
        tmp_keepout(c, False)
        save(c)


if __name__ == '__main__':
    main()
