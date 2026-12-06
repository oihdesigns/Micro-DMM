"""Stage 4: I2C, ADC straps/ALERT, MCU signals (after route_power.py)."""
import kipc
from route import route, tmp_keepout, save, AF, MC

NETS = [AF + 'ADDR_V', AF + 'ADDR_I', 'Net-(U1-ALERT{slash}RDY)', 'Net-(U2-ALERT{slash}RDY)',
        'SDA', 'SCL', 'I2C_PU', 'I2C_VCC', MC + 'I2C_ISO_G', MC + 'SDA_MCU', MC + 'SCL_MCU', MC + '3V3_MCU',
        'AMP_V_EN', 'AMP_I_EN', MC + 'EN_V_MCU', MC + 'EN_I_MCU', 'ALERT_V', 'ALERT_I', 'DIAG_V', 'DIAG_I',
        MC + 'TRIG', MC + 'TRIG_MCU', MC + 'UART_TX', MC + 'UART_RX', MC + 'TX_MCU', MC + 'RX_MCU', MC + 'UART_VCC']


def main():
    c = kipc.Client()
    tmp_keepout(c, True)
    try:
        bad = route(c, NETS, 'BL_F_Cu', 8000)
        if bad:
            print('---- retry on B.Cu')
            bad = route(c, list(bad), 'BL_B_Cu', 20000)
        print('failures:', bad)
    finally:
        tmp_keepout(c, False)
        save(c)


if __name__ == '__main__':
    main()
