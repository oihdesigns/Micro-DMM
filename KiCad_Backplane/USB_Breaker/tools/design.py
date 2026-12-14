"""USB_Breaker rev A -- every part as data (the single source of truth for gen_sch.py / gen_pcb.py / make_bom.py).

Each part: ref -> dict(lib, value, fp, pins{pin number: net}, sheet, block, pn, mfr, lcsc, desc, dnp).
Pins absent from `pins` get a no-connect flag on the schematic.

Net naming follows the spec (section 13): HOST_VBUS, EXT_5V, SYS_5V, SYS_3V3, DUT_VBUS_PROTECTED,
DUT_VBUS_SENSED, DUT_VBUS_ISOLATED.  Every net whose name ends in _ISOLATED is in the DUT domain, every K4_*
contact net is floating; nothing else may touch them (see README "Isolation boundary").
"""

PRJ = 'USB_Breaker'
R06 = 'Resistor_SMD:R_0603_1608Metric'
R04 = 'Resistor_SMD:R_0402_1005Metric'
C06 = 'Capacitor_SMD:C_0603_1608Metric'
C04 = 'Capacitor_SMD:C_0402_1005Metric'
C08 = 'Capacitor_SMD:C_0805_2012Metric'
LED06 = 'LED_SMD:LED_0603_1608Metric'
SOD123 = 'Diode_SMD:D_SOD-123'
SOD323 = 'Diode_SMD:D_SOD-323'
SOD123F = 'Diode_SMD:D_SOD-123F'
SOT23 = 'Package_TO_SOT_SMD:SOT-23'
SOT236 = 'Package_TO_SOT_SMD:SOT-23-6'
TPAD = 'TestPoint:TestPoint_Pad_D1.0mm'
BTN = 'Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A'
RELAY_FP = PRJ + ':Relay_DPDT_Panasonic_TQ2SA'
HOLE = 'MountingHole:MountingHole_3.2mm_M3'

# (kind, value) -> (manufacturer, MPN, LCSC, footprint).  All JLCPCB basic parts unless noted in README BOM.
PASSIVE = {
    ('R', '0'): ('UNI-ROYAL', '0603WAF0000T5E', 'C21189', R06),
    ('R', '10'): ('UNI-ROYAL', '0603WAF100JT5E', 'C22859', R06),
    ('R', '27'): ('UNI-ROYAL', '0603WAF270JT5E', 'C25190', R06),
    ('R', '100'): ('UNI-ROYAL', '0603WAF1000T5E', 'C22775', R06),
    ('R', '1k'): ('UNI-ROYAL', '0603WAF1001T5E', 'C21190', R06),
    ('R', '2k'): ('UNI-ROYAL', '0603WAF2001T5E', 'C22975', R06),
    ('R', '2.2k'): ('UNI-ROYAL', '0603WAF2201T5E', 'C4190', R06),
    ('R', '4.7k'): ('UNI-ROYAL', '0603WAF4701T5E', 'C23162', R06),
    ('R', '5.1k'): ('UNI-ROYAL', '0603WAF5101T5E', 'C23186', R06),
    ('R', '10k'): ('UNI-ROYAL', '0603WAF1002T5E', 'C25804', R06),
    ('R', '12k'): ('UNI-ROYAL', '0603WAF1202T5E', 'C22790', R06),
    ('R', '20k'): ('UNI-ROYAL', '0603WAF2002T5E', 'C4184', R06),
    ('R', '33k'): ('UNI-ROYAL', '0603WAF3302T5E', 'C4216', R06),
    ('R', '47k'): ('UNI-ROYAL', '0603WAF4702T5E', 'C25819', R06),
    ('R', '49.9k'): ('UNI-ROYAL', '0603WAF4992T5E', 'C23184', R06),
    ('R', '100k'): ('UNI-ROYAL', '0603WAF1003T5E', 'C25803', R06),
    ('C', '15pF'): ('Samsung', 'CL10C150JB8NNNC', 'C1644', C06),
    ('C', '22pF'): ('Samsung', 'CL10C220JB8NNNC', 'C1653', C06),
    ('C', '4.7nF'): ('FH', '0603B472K500NT', 'C53987', C06),
    ('C', '100nF'): ('YAGEO', 'CC0603KRX7R9BB104', 'C14663', C06),
    ('C', '100nF/0402'): ('Samsung', 'CL05B104KO5NNNC', 'C1525', C04),
    ('C', '1uF'): ('Samsung', 'CL10A105KB8NNNC', 'C15849', C06),
    ('C', '4.7uF'): ('Samsung', 'CL10A475KO8NNNC', 'C19666', C06),
    ('C', '10uF'): ('Samsung', 'CL21A106KAYNNNE', 'C15850', C08),
    ('C', '22uF'): ('Samsung', 'CL21A226MAQNNNE', 'C45783', C08),
}

PARTS = {}


def add(ref, lib, value, fp, pins, sheet, block, mpn='', mfr='', lcsc='', desc='', dnp=False):
    assert ref not in PARTS, ref
    PARTS[ref] = dict(lib=lib, value=value, fp=fp, pins=dict(pins), sheet=sheet, block=block,
                      pn=mpn, mfr=mfr, lcsc=lcsc, desc=desc, dnp=dnp)


def R(ref, value, a, b, sheet, block, desc='', dnp=False):
    mfr, mpn, lcsc, fp = PASSIVE[('R', value)]
    add(ref, 'Device:R_Small', value, fp, {'1': a, '2': b}, sheet, block, mpn, mfr, lcsc, desc, dnp)


def C(ref, value, a, b, sheet, block, desc='', dnp=False):
    mfr, mpn, lcsc, fp = PASSIVE[('C', value)]
    add(ref, 'Device:C_Small', value.split('/')[0], fp, {'1': a, '2': b}, sheet, block, mpn, mfr, lcsc, desc, dnp)


def TP(ref, net, sheet, block='tp', label=None):
    add(ref, 'Connector:TestPoint', label or net, TPAD, {'1': net}, sheet, block, desc='SMD test pad D1.0 mm')


def LED(ref, color, a, k, sheet, block, desc):
    info = {'green': ('Hubei KENTO', 'KT-0603G', 'C12624'), 'red': ('Hubei KENTO', 'KT-0603R', 'C2286'),
            'yellow': ('NationStar', 'NCD0603Y2', 'C89811'), 'blue': ('Hubei KENTO', 'KT-0603B', 'C2288')}[color]
    add(ref, 'Device:LED_Small', color.upper(), LED06, {'2': a, '1': k}, sheet, block, info[1], info[0], info[2], desc)


def NFET(ref, g, d, s, sheet, block, desc=''):
    add(ref, 'Transistor_FET:AO3400A', 'AO3400A', SOT23, {'1': g, '2': s, '3': d}, sheet, block,
        'AO3400A', 'Alpha & Omega', 'C20917', desc)


def FLYBACK(ref, anode, cathode, sheet, block, desc='flyback diode, cathode to SYS_5V'):
    add(ref, 'Device:D_Small', '1N4148W', SOD123, {'2': anode, '1': cathode}, sheet, block,
        '1N4148W', 'ST(Semtech)', 'C81598', desc)


def driver(n, gpio, drain, sheet, block, what):
    """Low-side AO3400A driver: GPIO -> 100R -> gate, 10k gate pull-down, 1N4148W flyback to SYS_5V."""
    q, rg, rpd, d = n
    gate = gpio.replace('_DRV', '_GATE')
    R(rg, '100', gpio, gate, sheet, block, 'gate series resistor (' + what + ')')
    R(rpd, '10k', gate, 'GND', sheet, block, 'gate pull-down: driver OFF through reset / boot / blank flash')
    NFET(q, gate, drain, 'GND', sheet, block, what + ' low-side driver')
    FLYBACK(d, drain, 'SYS_5V', sheet, block)


def relay(ref, coil_lo, c1, nc1, no1, c2, nc2, no2, sheet, block, desc):
    pins = {'1': 'SYS_5V', '10': coil_lo}
    for num, net in (('3', c1), ('2', nc1), ('4', no1), ('8', c2), ('9', nc2), ('7', no2)):
        if net:
            pins[num] = net
    add(ref, PRJ + ':TQ2SA-5V', 'TQ2SA-5V', RELAY_FP, pins, sheet, block, 'TQ2SA-5V', 'Panasonic', 'C2858038', desc)


# =====================================================================================================  USB-C host
S = 'host'
add('J1', 'Connector:USB_C_Receptacle_USB2.0_16P', 'USB-C HOST', 'Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12',
    {'A1': 'GND', 'A12': 'GND', 'B1': 'GND', 'B12': 'GND', 'A4': 'HOST_VBUS', 'A9': 'HOST_VBUS', 'B4': 'HOST_VBUS',
     'B9': 'HOST_VBUS', 'A5': 'CC1', 'B5': 'CC2', 'A6': 'USB_UP_DP', 'B6': 'USB_UP_DP', 'A7': 'USB_UP_DM',
     'B7': 'USB_UP_DM', 'SH': 'SHIELD_HOST'}, S, 'conn', 'TYPE-C-31-M-12', 'Korean Hroparts', 'C165948',
    'USB 2.0 Type-C receptacle, UFP (sink) only; both D+/D- pairs joined at the connector')
R('R1', '5.1k', 'CC1', 'GND', S, 'conn', 'CC1 Rd: UFP advertisement (USB Type-C spec), independent per CC pin')
R('R2', '5.1k', 'CC2', 'GND', S, 'conn', 'CC2 Rd')
add('U1', 'Power_Protection:USBLC6-2SC6', 'USBLC6-2SC6', SOT236,
    {'1': 'USB_UP_DP', '6': 'USB_UP_DP', '3': 'USB_UP_DM', '4': 'USB_UP_DM', '2': 'GND', '5': 'HOST_VBUS'}, S, 'conn',
    'USBLC6-2SC6', 'UMW', 'C2687116', 'upstream USB ESD (host domain), 3.5 pF line capacitance, next to J1')
add('D1', 'Device:D_Zener_Small', 'SMF5.0A', SOD123F, {'1': 'HOST_VBUS', '2': 'GND'}, S, 'conn', 'SMF5.0A',
    'hongjiacheng', 'C19077497', 'HOST_VBUS surge/ESD clamp, unidirectional TVS, cathode (pad 1) to VBUS')
C('C1', '4.7uF', 'HOST_VBUS', 'GND', S, 'conn', 'VBUS input cap; total on HOST_VBUS kept < 10 uF (USB inrush)')
C('C2', '100nF', 'HOST_VBUS', 'GND', S, 'conn')
R('R3', '0', 'SHIELD_HOST', 'GND', S, 'conn', 'host-side shield to host GND (swap for 1M || 4.7 nF if wanted)')

# =====================================================================================================  power
S = 'power'
add('J2', 'Connector_Generic:Conn_01x02', 'EXT 5V IN', 'TerminalBlock_4Ucon:TerminalBlock_4Ucon_1x02_P3.50mm_Horizontal',
    {'1': 'EXT_IN', '2': 'GND'}, S, 'ext', 'KF350-3.5-2P', 'Cixi Kefa', 'C474892',
    'optional regulated +5 V input (pin 1 = +5 V, pin 2 = GND); THT, hand-solder or JLC THT assembly')
add('Q1', 'Transistor_FET:AO3401A', 'AO3401A', SOT23, {'1': 'EXT_PFET_G', '2': 'EXT_5V', '3': 'EXT_IN'}, S, 'ext',
    'AO3401A', 'Alpha & Omega', 'C15127', 'reverse-polarity P-FET: drain = input, source = EXT_5V, gate to GND')
R('R4', '10k', 'EXT_PFET_G', 'GND', S, 'ext', 'P-FET gate to GND (Vgs = -VEXT when correctly connected)')
add('D2', 'Device:D_Zener_Small', 'SMF5.0A', SOD123F, {'1': 'EXT_5V', '2': 'GND'}, S, 'ext', 'SMF5.0A', 'hongjiacheng',
    'C19077497', 'EXT_5V surge clamp')
C('C3', '10uF', 'EXT_5V', 'GND', S, 'ext')
R('R5', '10k', 'EXT_5V', 'EXT_SENSE', S, 'ext', 'EXT_SENSE = EXT_5V / 2: RP2040 ADC0 and the ILIM-select FET gate')
R('R6', '10k', 'EXT_SENSE', 'GND', S, 'ext', 'low impedance so a blank RP2040 pull-down (~50k) cannot hide EXT')
R('R7', '33k', 'EXT_5V', 'EXT_PR1', S, 'mux', 'TPS2116 PR1 divider: EXT selected above ~4.3 V (VREF 1.0 V)')
R('R8', '10k', 'EXT_PR1', 'GND', S, 'mux')
add('U2', 'Power_Management:TPS2116DRL', 'TPS2116DRLR', 'Package_TO_SOT_SMD:SOT-583-8',
    {'1': 'GND', '2': 'SYS_5V', '7': 'SYS_5V', '3': 'EXT_5V', '4': 'EXT_PR1', '5': 'EXT_5V', '6': 'HOST_VBUS'},
    S, 'mux', 'TPS2116DRLR', 'Texas Instruments', 'C3235557',
    'power mux, priority mode (MODE = VIN1): EXT_5V wins when present, else HOST_VBUS; blocks backfeed both ways; '
    'controlled output slew limits inrush')
C('C4', '1uF', 'EXT_5V', 'GND', S, 'mux', 'VIN1 local')
C('C5', '1uF', 'HOST_VBUS', 'GND', S, 'mux', 'VIN2 local')
C('C6', '22uF', 'SYS_5V', 'GND', S, 'mux', 'SYS_5V bulk (behind the TPS2116 slew-rate limit, so not seen by the host)')
C('C7', '100nF', 'SYS_5V', 'GND', S, 'mux')
add('U3', 'Regulator_Linear:AP7361C-33E', 'AP7361C-33E', 'Package_TO_SOT_SMD:SOT-223-3_TabPin2',
    {'1': 'SYS_5V', '2': 'GND', '3': 'SYS_3V3'}, S, 'ldo', 'AP7361C-33E-13', 'Diodes Inc', 'C500795',
    '1 A LDO, 360 mV dropout @1 A; SOT-223 tab = GND for heat (see README thermal calc)')
C('C8', '10uF', 'SYS_5V', 'GND', S, 'ldo', 'LDO input')
C('C9', '10uF', 'SYS_3V3', 'GND', S, 'ldo', 'LDO output (>= 2.2 uF required)')
C('C10', '100nF', 'SYS_3V3', 'GND', S, 'ldo')
R('R9', '1k', 'SYS_3V3', 'LED_PWR_A', S, 'ldo', 'POWER LED ~1.3 mA')
LED('D3', 'yellow', 'LED_PWR_A', 'GND', S, 'ldo', 'POWER: SYS_3V3 present')
TP('TP1', 'HOST_VBUS', S)
TP('TP2', 'EXT_5V', S)
TP('TP3', 'SYS_5V', S)
TP('TP4', 'SYS_3V3', S)
TP('TP5', 'GND', S)
TP('TP6', 'GND', S)

# =====================================================================================================  hub
S = 'hub'
add('U4', PRJ + ':USB2512B', 'USB2512B', 'Package_DFN_QFN:QFN-36-1EP_6x6mm_P0.5mm_EP3.7x3.7mm_ThermalVias',
    {'1': 'USB_DN1_DM', '2': 'USB_DN1_DP', '3': 'USB_DN2_DM', '4': 'USB_DN2_DP',
     '5': 'SYS_3V3', '10': 'SYS_3V3', '29': 'SYS_3V3', '36': 'SYS_3V3', '15': 'SYS_3V3', '23': 'SYS_3V3',
     '11': 'GND', '13': 'SYS_3V3', '14': 'HUB_CRFILT', '16': 'PRTPWR2', '17': 'PORT_FAULT_N',
     '22': 'HUB_SDA', '24': 'HUB_SCL', '25': 'HUB_CFG_SEL1', '26': 'HUB_RESET_N', '27': 'HUB_VBUS_DET',
     '28': 'HUB_SUSP_IND', '30': 'USB_UP_DM', '31': 'USB_UP_DP', '32': 'HUB_XO', '33': 'HUB_XI',
     '34': 'HUB_PLLFILT', '35': 'HUB_RBIAS', '37': 'GND'}, S, 'hub', 'USB2512B-AEZG', 'Microchip', 'C633333',
    '2-port USB 2.0 hub. Default strap config (CFG_SEL=00): no MCU needed. Port 1 = RP2040 (non-removable), '
    'port 2 = relay-switched USB-A. Optional SMBus config by the RP2040 (CFG_SEL0 high at reset) for HS_DISABLE.')
for i, ref in enumerate(('C11', 'C12', 'C13', 'C14')):
    C(ref, '100nF/0402', 'SYS_3V3', 'GND', S, 'hub', 'VDDA33 pin %s' % ('5', '10', '29', '36')[i])
C('C15', '100nF/0402', 'SYS_3V3', 'GND', S, 'hub', 'VDD33 pin 15')
C('C16', '100nF/0402', 'SYS_3V3', 'GND', S, 'hub', 'VDD33 pin 23')
C('C17', '1uF', 'SYS_3V3', 'GND', S, 'hub', 'shared VDDA33 bulk (checklist 1.0 uF)')
C('C18', '100nF/0402', 'HUB_CRFILT', 'GND', S, 'hub', 'core regulator filter (datasheet: up to 0.1 uF)')
C('C19', '100nF/0402', 'HUB_PLLFILT', 'GND', S, 'hub', 'PLL regulator filter (datasheet: up to 0.1 uF)')
R('R10', '12k', 'HUB_RBIAS', 'GND', S, 'hub', 'RBIAS 12.0k 1% (mandatory value)')
add('Y1', 'Device:Crystal_GND24', '24MHz', 'Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm',
    {'1': 'HUB_XI', '3': 'HUB_XO', '2': 'GND', '4': 'GND'}, S, 'hub', 'X322524MOB4SI', 'YXC', 'C70590',
    '24 MHz, CL 12 pF, +/-20 ppm (hub needs +/-350 ppm)')
C('C20', '22pF', 'HUB_XI', 'GND', S, 'hub', 'CL = (22+3)/2 = 12.5 pF')
C('C21', '22pF', 'HUB_XO', 'GND', S, 'hub')
R('R11', '100k', 'HOST_VBUS', 'HUB_VBUS_DET', S, 'cfg', 'VBUS_DET 2:1 divider (checklist fig 5-1)')
R('R12', '100k', 'HUB_VBUS_DET', 'GND', S, 'cfg')
R('R13', '10k', 'SYS_3V3', 'HUB_RESET_N', S, 'cfg', 'RESET_N pull-up (checklist fig 7-1: 10k + 1 uF power-on RC)')
C('C22', '1uF', 'HUB_RESET_N', 'GND', S, 'cfg', 'RESET_N power-on delay ~10 ms')
add('D4', 'Device:D_Schottky_Small', '1N5819WS', SOD323, {'2': 'HUB_RESET_N', '1': 'RUN'}, S, 'cfg', '1N5819WS',
    'Hottech', 'C191023', 'RUN button / RUN low also resets the hub, so BOOTSEL recovery always starts from the '
    'strap (no-MCU) configuration')
R('R14', '100k', 'HUB_SCL', 'GND', S, 'cfg', 'CFG_SEL0 strap = 0 (checklist: 100k pull-down)')
R('R15', '100k', 'HUB_SDA', 'GND', S, 'cfg', 'NON_REM1 strap = 0')
R('R16', '100k', 'HUB_CFG_SEL1', 'GND', S, 'cfg', 'CFG_SEL1 strap = 0 -> CFG_SEL 00 (default) or 01 (SMBus)')
R('R17', '10k', 'SYS_3V3', 'HUB_SUSP_IND', S, 'cfg', 'NON_REM0 strap = 1 -> NON_REM 01: port 1 non-removable')
R('R18', '1k', 'SYS_3V3', 'LED_HUB_A', S, 'cfg', 'HUB LED (active low when NON_REM0 strapped high)')
LED('D5', 'green', 'LED_HUB_A', 'HUB_SUSP_IND', S, 'cfg', 'HUB: lit when the hub is configured and not suspended')
R('R19', '4.7k', 'HUB_SMB_PU', 'HUB_SDA', S, 'cfg', 'SMBus pull-ups fed from GP29: 0 V (blank MCU) keeps straps low')
R('R20', '4.7k', 'HUB_SMB_PU', 'HUB_SCL', S, 'cfg', 'firmware drives GP29 high to select SMBus mode + pull the bus up')
TP('TP7', 'HUB_RESET_N', S)

# =====================================================================================================  MCU
S = 'mcu'
GP = {0: 'UART_TX', 1: 'UART_RX', 2: 'EXP_SDA', 3: 'EXP_SCL', 4: 'INA_SDA', 5: 'INA_SCL', 6: 'HUB_SDA', 7: 'HUB_SCL',
      8: 'HUB_RESET_N', 9: 'INA_ALERT', 10: 'K1_DRV', 11: 'K2_DRV', 12: 'K3_DRV', 13: 'K4_DRV', 14: 'AUX1_DRV',
      15: 'AUX2_DRV', 16: 'AUX3_DRV', 17: 'AUX4_DRV', 18: 'BTN_USB', 19: 'BTN_RESET', 20: 'BTN_AUX', 21: 'LED_CONN',
      22: 'LED_ISO', 23: 'K2_FB', 24: 'VBUS_INHIBIT', 25: 'PORT_FAULT_N', 26: 'EXT_SENSE', 27: 'EXP_GP27',
      28: 'EXP_GP28', 29: 'HUB_SMB_PU'}
RP_GPIO_PIN = {0: 2, 1: 3, 2: 4, 3: 5, 4: 6, 5: 7, 6: 8, 7: 9, 8: 11, 9: 12, 10: 13, 11: 14, 12: 15, 13: 16, 14: 17,
               15: 18, 16: 27, 17: 28, 18: 29, 19: 30, 20: 31, 21: 32, 22: 34, 23: 35, 24: 36, 25: 37, 26: 38,
               27: 39, 28: 40, 29: 41}
rp = {str(RP_GPIO_PIN[g]): n for g, n in GP.items()}
rp.update({'1': 'SYS_3V3', '10': 'SYS_3V3', '22': 'SYS_3V3', '33': 'SYS_3V3', '42': 'SYS_3V3', '49': 'SYS_3V3',
           '43': 'SYS_3V3', '44': 'SYS_3V3', '48': 'SYS_3V3', '23': 'RP_1V1', '50': 'RP_1V1', '45': 'RP_1V1',
           '19': 'GND', '57': 'GND', '20': 'RP_XIN', '21': 'RP_XOUT', '24': 'SWCLK', '25': 'SWDIO', '26': 'RUN',
           '46': 'RP_USB_DM', '47': 'RP_USB_DP', '51': 'QSPI_SD3', '52': 'QSPI_SCLK', '53': 'QSPI_SD0',
           '54': 'QSPI_SD2', '55': 'QSPI_SD1', '56': 'QSPI_SS'})
add('U5', 'MCU_RaspberryPi:RP2040', 'RP2040', 'Package_DFN_QFN:QFN-56-1EP_7x7mm_P0.4mm_EP3.2x3.2mm_ThermalVias', rp,
    S, 'mcu', 'RP2040', 'Raspberry Pi', 'C2040', 'Minimal-design RP2040 (hardware-design-with-rp2040 ch. 2)')
add('U6', 'Memory_Flash:W25Q16JVSS', 'W25Q16JVUXIQ', 'Package_SON:Winbond_USON-8-1EP_3x2mm_P0.5mm_EP0.2x1.6mm',
    {'1': 'QSPI_SS', '2': 'QSPI_SD1', '3': 'QSPI_SD2', '4': 'GND', '5': 'QSPI_SD0', '6': 'QSPI_SCLK',
     '7': 'QSPI_SD3', '8': 'SYS_3V3'}, S, 'mcu', 'W25Q16JVUXIQ', 'Winbond', 'C2843335',
    '2 MB QSPI flash, USON-8 2x3 (same pin numbers as SOIC-8; EP not connected per Winbond)')
C('C23', '100nF/0402', 'SYS_3V3', 'GND', S, 'mcu', 'flash VCC')
add('Y2', 'Device:Crystal_GND24', '12MHz', 'Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm',
    {'1': 'RP_XIN', '3': 'RP_XOUT_C', '2': 'GND', '4': 'GND'}, S, 'mcu', 'ABM8-272-T3', 'Abracon', 'C20625731',
    'the crystal the RP2040 design guide was validated with (CL 10 pF)')
R('R21', '1k', 'RP_XOUT', 'RP_XOUT_C', S, 'mcu', 'XOUT series R (design guide)')
C('C24', '15pF', 'RP_XIN', 'GND', S, 'mcu', 'design guide value for ABM8-272-T3')
C('C25', '15pF', 'RP_XOUT_C', 'GND', S, 'mcu')
for i, ref in enumerate(('C26', 'C27', 'C28', 'C29', 'C30', 'C31')):
    C(ref, '100nF/0402', 'SYS_3V3', 'GND', S, 'dec', 'IOVDD pin %s' % (1, 10, 22, 33, 42, 49)[i])
C('C32', '100nF/0402', 'RP_1V1', 'GND', S, 'dec', 'DVDD pin 23')
C('C33', '100nF/0402', 'RP_1V1', 'GND', S, 'dec', 'DVDD pin 50')
C('C34', '1uF', 'RP_1V1', 'GND', S, 'dec', 'VREG_VOUT (design guide 1 uF)')
C('C35', '1uF', 'SYS_3V3', 'GND', S, 'dec', 'VREG_VIN (design guide 1 uF)')
C('C36', '100nF/0402', 'SYS_3V3', 'GND', S, 'dec', 'USB_VDD pin 48')
C('C37', '100nF/0402', 'SYS_3V3', 'GND', S, 'dec', 'ADC_AVDD pin 43')
C('C38', '10uF', 'SYS_3V3', 'GND', S, 'dec', 'local 3V3 bulk')
R('R22', '27', 'RP_USB_DP', 'USB_DN1_DP', S, 'usb', 'USB series termination (design guide 27R, at the RP2040)')
R('R23', '27', 'RP_USB_DM', 'USB_DN1_DM', S, 'usb', 'USB series termination')
R('R24', '10k', 'SYS_3V3', 'QSPI_SS', S, 'boot', 'flash CS pull-up')
R('R25', '1k', 'QSPI_SS', 'BOOTSEL_BTN', S, 'boot', 'BOOTSEL button series R (design guide)')
add('SW1', 'Switch:SW_Push', 'BOOTSEL', BTN, {'1': 'BOOTSEL_BTN', '2': 'GND'}, S, 'boot', 'TS-1187A-B-A-B',
    'XKB', 'C318884', 'hold while tapping RESET for the USB ROM bootloader')
R('R26', '10k', 'SYS_3V3', 'RUN', S, 'boot', 'RUN pull-up')
add('SW2', 'Switch:SW_Push', 'RESET', BTN, {'1': 'RUN', '2': 'GND'}, S, 'boot', 'TS-1187A-B-A-B', 'XKB', 'C318884',
    'RP2040 RUN -> GND (also resets the hub through D4)')
add('J3', 'Connector_Generic:Conn_01x03', 'SWD', 'Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical',
    {'1': 'SWCLK', '2': 'GND', '3': 'SWDIO'}, S, 'boot', '', '', '', 'SWD pads (Pico order SWCLK/GND/SWDIO), not fitted',
    dnp=True)
TP('TP8', 'SWCLK', S)
TP('TP9', 'SWDIO', S)
TP('TP10', 'RUN', S)

# =====================================================================================================  USB relay bank
S = 'relays'
relay('K1', 'K1_COIL', 'GND', 'DUT_GND_ISOLATED', None, 'SHIELD_HOST', 'DUT_SHIELD_ISOLATED', None, S, 'k1',
      'K1: pole 1 = DUT GND, pole 2 = DUT shield (NC = connected)')
driver(('Q2', 'R27', 'R28', 'D6'), 'K1_DRV', 'K1_COIL', S, 'k1', 'K1')
relay('K2', 'K2_COIL', 'DUT_VBUS_SENSED', 'DUT_VBUS_ISOLATED', None, 'K2_FB', 'GND', None, S, 'k2',
      'K2: pole 1 = DUT VBUS, pole 2 = position feedback (NC to GND)')
driver(('Q3', 'R29', 'R30', 'D7'), 'K2_DRV', 'K2_COIL', S, 'k2', 'K2')
R('R31', '10k', 'SYS_3V3', 'K2_FB', S, 'k2', 'feedback pull-up: 330 uA wetting current (relay min 10 uA / 10 mV)')
relay('K3', 'K3_COIL', 'USB_DN2_DP', 'DUT_DP_ISOLATED', None, 'USB_DN2_DM', 'DUT_DM_ISOLATED', None, S, 'k3',
      'K3: pole 1 = D+, pole 2 = D-')
driver(('Q4', 'R32', 'R33', 'D8'), 'K3_DRV', 'K3_COIL', S, 'k3', 'K3')
C('C39', '10uF', 'SYS_5V', 'GND', S, 'k3', 'relay-bank SYS_5V bulk')
C('C40', '100nF', 'SYS_5V', 'GND', S, 'k3')
add('J4', 'Connector:USB_A', 'USB-A DUT', PRJ + ':USB_A_Amphenol_87520-0010BLF',
    {'1': 'DUT_VBUS_ISOLATED', '2': 'DUT_DM_ISOLATED', '3': 'DUT_DP_ISOLATED', '4': 'DUT_GND_ISOLATED',
     'SH': 'DUT_SHIELD_ISOLATED'}, S, 'dut', '87520-0010BLF', 'Amphenol ICC', 'C599115',
    'DUT port: every conductor (incl. shell) is in the isolated domain; THT (hand-solder or JLC THT)')
add('U7', 'Power_Protection:USBLC6-2SC6', 'USBLC6-2SC6', SOT236,
    {'1': 'DUT_DP_ISOLATED', '6': 'DUT_DP_ISOLATED', '3': 'DUT_DM_ISOLATED', '4': 'DUT_DM_ISOLATED',
     '2': 'DUT_GND_ISOLATED', '5': 'DUT_VBUS_ISOLATED'}, S, 'dut', 'USBLC6-2SC6', 'UMW', 'C2687116',
    'DUT-side ESD, referenced ONLY to the isolated DUT domain')
C('C41', '1uF', 'DUT_VBUS_ISOLATED', 'DUT_GND_ISOLATED', S, 'dut', 'DUT-domain VBUS decoupling (isolated side)')
R('R34', '0', 'DUT_SHIELD_ISOLATED', 'DUT_GND_ISOLATED', S, 'dut', 'optional DUT shield-GND bond (DUT domain only)',
  dnp=True)
C('C42', '4.7nF', 'DUT_SHIELD_ISOLATED', 'DUT_GND_ISOLATED', S, 'dut', 'optional DUT shield-GND RC (DUT domain only)',
  dnp=True)
TP('TP11', 'DUT_GND_ISOLATED', S, label='DUT_GND')
TP('TP12', 'DUT_VBUS_ISOLATED', S, label='DUT_VBUS')
TP('TP13', 'K1_DRV', S)
TP('TP14', 'K2_DRV', S)
TP('TP15', 'K3_DRV', S)
TP('TP16', 'K2_FB', S)

# =====================================================================================================  measurement
S = 'meas'
add('U8', PRJ + ':TPS25530-1_DRV', 'TPS25530DRVR-1', 'Package_SON:WSON-6-1EP_2x2mm_P0.65mm_EP1x1.6mm',
    {'1': 'DUT_VBUS_PROTECTED', '2': 'PORT_ILIM', '3': 'PORT_FAULT_N', '4': 'PORT_EN', '5': 'GND', '6': 'SYS_5V',
     '7': 'GND'}, S, 'sw', 'TPS25530DRVR-1', 'Texas Instruments', 'C56335870',
    'DUT port power switch: adjustable current limit, latch-off, quick output discharge (so K2 always switches dry)')
C('C43', '1uF', 'SYS_5V', 'GND', S, 'sw', 'switch input')
C('C44', '100nF', 'SYS_5V', 'GND', S, 'sw')
R('R36', '49.9k', 'PORT_ILIM', 'GND', S, 'sw', 'ILIM 49.9k: 0.475-0.565 A limit while host-powered (TPS2553 DS table)')
R('R37', '33k', 'PORT_ILIM', 'ILIM_HI', S, 'sw', '49.9k || 33k = 19.9k: 1.2-1.375 A limit when EXT_5V is present')
NFET('Q5', 'EXT_SENSE', 'ILIM_HI', 'GND', S, 'sw', 'raises the DUT current limit only while EXT_5V is present')
R('R38', '1k', 'PRTPWR2', 'PORT_EN', S, 'sw', 'hub PRTPWR2 -> switch EN (series R lets Q6 override)')
R('R39', '100k', 'PORT_EN', 'GND', S, 'sw', 'EN default low (also BC_EN2 strap = 0)')
NFET('Q6', 'VBUS_INHIBIT', 'PORT_EN', 'GND', S, 'sw', 'RP2040 can force DUT port power OFF (dry relay switching)')
R('R40', '100k', 'VBUS_INHIBIT', 'GND', S, 'sw', 'inhibit default off -> the hub alone controls port power')
R('R41', '10k', 'SYS_3V3', 'PORT_FAULT_N', S, 'sw', 'FAULT open-drain pull-up (hub OCS_N2 + RP2040 GP25)')
C('C45', '22uF', 'DUT_VBUS_PROTECTED', 'GND', S, 'sw', 'port bulk, upstream of the shunt')
C('C46', '22uF', 'DUT_VBUS_PROTECTED', 'GND', S, 'sw', 'port bulk')
C('C47', '100nF', 'DUT_VBUS_PROTECTED', 'GND', S, 'sw')
add('R42', 'Device:R_Shunt', '50mR 0.1%', PRJ + ':R_2512_Kelvin_SplitPad',
    {'1': 'DUT_VBUS_PROTECTED', '2': 'SENSE_P', '3': 'SENSE_N', '4': 'DUT_VBUS_SENSED'}, S, 'ina',
    'PCSR2512BR050M6', 'RESI', 'C23067427', '50 mOhm 0.1 % 15 ppm/K 1 W 2512; split-pad Kelvin land')
R('R43', '0', 'SENSE_P', 'INA_INP', S, 'ina', 'optional input filter R (TI: <= 10 ohm); 0R fitted')
R('R44', '0', 'SENSE_N', 'INA_INN', S, 'ina', 'optional input filter R')
C('C48', '100nF', 'INA_INP', 'INA_INN', S, 'ina', 'optional differential filter cap', dnp=True)
add('U9', 'Sensor_Energy:INA228', 'INA228', 'Package_SO:TSSOP-10_3x3mm_P0.5mm',
    {'1': 'GND', '2': 'GND', '3': 'INA_ALERT', '4': 'INA_SDA', '5': 'INA_SCL', '6': 'SYS_3V3', '7': 'GND',
     '8': 'SENSE_N', '9': 'INA_INN', '10': 'INA_INP'}, S, 'ina', 'INA228AIDGSR', 'Texas Instruments', 'C2887910',
    '20-bit power monitor, I2C 0x40 (A0 = A1 = GND). VBUS senses the load side of the shunt. '
    'NOTE: 0 stock at LCSC/DigiKey on 2026-12-13; INA226 / INA238 are pin-compatible fall-backs')
C('C49', '100nF', 'SYS_3V3', 'GND', S, 'ina', 'INA228 VS')
R('R45', '2.2k', 'SYS_3V3', 'INA_SDA', S, 'ina', 'INA bus pull-up (400 kHz - 1 MHz)')
R('R46', '2.2k', 'SYS_3V3', 'INA_SCL', S, 'ina')
R('R47', '10k', 'SYS_3V3', 'INA_ALERT', S, 'ina', 'ALERT open-drain pull-up')
TP('TP17', 'SENSE_P', S)
TP('TP18', 'SENSE_N', S)
TP('TP19', 'INA_SDA', S)
TP('TP20', 'INA_SCL', S)
TP('TP21', 'INA_ALERT', S)
TP('TP22', 'DUT_VBUS_PROTECTED', S, label='VBUS_PROT')

# =====================================================================================================  aux relay K4
S = 'aux'
relay('K4', 'K4_COIL', 'K4_COM1', 'K4_NC1', 'K4_NO1', 'K4_COM2', 'K4_NC2', 'K4_NO2', S, 'k4',
      'K4 auxiliary relay: all six contacts floating, brought out to J5')
driver(('Q7', 'R48', 'R49', 'D9'), 'K4_DRV', 'K4_COIL', S, 'k4', 'K4')
R('R50', '2k', 'SYS_5V', 'LED_AUX_A', S, 'k4', 'AUX LED across the coil: shows coil energised (~1 mA)')
LED('D10', 'blue', 'LED_AUX_A', 'K4_COIL', S, 'k4', 'AUX: K4 coil energised')
add('J5', 'Connector_Generic:Conn_01x06', 'K4 CONTACTS', 'TerminalBlock_4Ucon:TerminalBlock_4Ucon_1x06_P3.50mm_Horizontal',
    {'1': 'K4_NC1', '2': 'K4_COM1', '3': 'K4_NO1', '4': 'K4_NC2', '5': 'K4_COM2', '6': 'K4_NO2'}, S, 'k4',
    'DB125-3.5-6P-GN-S', 'DORABO', 'C5290323', 'NC1 COM1 NO1 NC2 COM2 NO2 -- dry contacts, <= 30 VDC, 1 A')
TP('TP23', 'K4_DRV', S)

# --------------------------------------------------------------------------- external relay drivers
for n, (q, rg, rpd, d) in enumerate((('Q8', 'R51', 'R52', 'D11'), ('Q9', 'R53', 'R54', 'D12'),
                                     ('Q10', 'R55', 'R56', 'D13'), ('Q11', 'R57', 'R58', 'D14')), 1):
    driver((q, rg, rpd, d), 'AUX%d_DRV' % n, 'AUX%d_OUT' % n, S, 'ext', 'AUX%d' % n)
add('J6', 'Connector_Generic:Conn_01x06', 'AUX RELAYS', 'Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical',
    {'1': 'SYS_5V', '2': 'AUX1_OUT', '3': 'AUX2_OUT', '4': 'AUX3_OUT', '5': 'AUX4_OUT', '6': 'GND'}, S, 'ext',
    'PZ254V-11-06P', 'XFCN', 'C492405', '+5V, AUX1..4 open-drain (100 mA each, 300 mA total), GND')
C('C50', '10uF', 'SYS_5V', 'GND', S, 'ext', 'AUX connector SYS_5V bulk')

# =====================================================================================================  UI
S = 'ui'
for ref, rref, net, name in (('SW3', 'R59', 'BTN_USB', 'USB TOGGLE'), ('SW4', 'R60', 'BTN_RESET', 'DUT RESET'),
                             ('SW5', 'R61', 'BTN_AUX', 'AUX TOGGLE')):
    add(ref, 'Switch:SW_Push', name, BTN, {'1': net, '2': 'GND'}, S, 'btn', 'TS-1187A-B-A-B', 'XKB', 'C318884',
        name + ' button (active low)')
    R(rref, '10k', 'SYS_3V3', net, S, 'btn', name + ' pull-up')
R('R62', '1k', 'LED_CONN', 'LED_CONN_A', S, 'led', 'CONNECTED LED ~1.3 mA')
LED('D15', 'green', 'LED_CONN_A', 'GND', S, 'led', 'USB CONNECTED: relays commanded closed')
R('R63', '1k', 'LED_ISO', 'LED_ISO_A', S, 'led', 'ISOLATED LED ~1.5 mA')
LED('D16', 'red', 'LED_ISO_A', 'GND', S, 'led', 'USB ISOLATED: relays commanded open')

# =====================================================================================================  expansion
S = 'exp'
add('J7', 'Connector_Generic:Conn_01x08', 'EXPANSION', 'Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical',
    {'1': 'SYS_3V3', '2': 'UART_TX', '3': 'UART_RX', '4': 'EXP_SDA', '5': 'EXP_SCL', '6': 'EXP_GP27',
     '7': 'EXP_GP28', '8': 'GND'}, S, 'exp', 'PZ254V-11-08P', 'XFCN', 'C492407',
    'HOST REFERENCED, 3.3 V logic, NOT 5 V tolerant')
R('R64', '4.7k', 'SYS_3V3', 'EXP_SDA', S, 'exp', 'expansion I2C pull-up (I2C1, separate from the INA228 bus)')
R('R65', '4.7k', 'SYS_3V3', 'EXP_SCL', S, 'exp')
TP('TP24', 'UART_TX', S)
TP('TP25', 'UART_RX', S)
for i, ref in enumerate(('H1', 'H2', 'H3', 'H4')):
    add(ref, 'Mechanical:MountingHole', 'M3', HOLE, {}, S, 'mech', desc='M3 NPTH (no copper: cannot bridge domains)')


def nets():
    s = set()
    for p in PARTS.values():
        s.update(p['pins'].values())
    return s


if __name__ == '__main__':
    import collections
    cnt = collections.Counter()
    for p in PARTS.values():
        for n in p['pins'].values():
            cnt[n] += 1
    single = sorted(n for n, c in cnt.items() if c < 2)
    print(len(PARTS), 'parts,', len(cnt), 'nets; single-pin nets:', single)
