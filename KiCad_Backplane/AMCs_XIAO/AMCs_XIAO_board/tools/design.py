"""AMCs_XIAO_board -- the NEW parts (power, gating, MCU, interfaces) as data.

The analog front end (AMC3330 + AMC3301/3302, 2x ADS1115, RC filters) is NOT described here: it is the
user's hand-drawn DualAMCBoard_v2 sheet, copied into analog.kicad_sch by build_sch.py with its VIN/Gnd
labels split onto the new rails (see build_sch.ANALOG_LABEL_MAP).

Each part: ref -> dict(lib, value, fp, pins{pin number: net}, pn, mfr, lcsc, dnp, sheet, block, desc).
Pins absent from `pins` get a no-connect flag.
"""

R06 = 'Resistor_SMD:R_0603_1608Metric_Pad0.98x0.95mm_HandSolder'
C06 = 'Capacitor_SMD:C_0603_1608Metric_Pad1.08x0.95mm_HandSolder'
C08 = 'Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder'
L06 = 'Inductor_SMD:L_0603_1608Metric_Pad1.05x0.95mm_HandSolder'
SOT235 = 'Package_TO_SOT_SMD:SOT-23-5'
SOT236 = 'Package_TO_SOT_SMD:SOT-23-6'
SC706 = 'Package_TO_SOT_SMD:SOT-363_SC-70-6'
SOT23 = 'Package_TO_SOT_SMD:SOT-23'
SMA = 'Diode_SMD:D_SMA_Handsoldering'
H1x2 = 'Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical'
H1x4 = 'Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical'
H1x8 = 'Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical'
H2x3 = 'Connector_PinHeader_2.54mm:PinHeader_2x03_P2.54mm_Vertical'
SJ2B = 'Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm'
SJ3O = 'Jumper:SolderJumper-3_P1.3mm_Open_RoundedPad1.0x1.5mm_NumberLabels'
TPAD = 'TestPoint:TestPoint_Pad_D1.5mm'
XIAO_FP = 'AMCs_XIAO:XIAO-DIP-Socketed'

# (value, mfr, mpn, lcsc) for the passives used below -- all JLCPCB basic parts except where noted
PASSIVE = {
    ('R', '0'): ('UNI-ROYAL', '0603WAF0000T5E', 'C21189'),
    ('R', '1k'): ('UNI-ROYAL', '0603WAF1001T5E', 'C21190'),
    ('R', '4.7k'): ('UNI-ROYAL', '0603WAF4701T5E', 'C23162'),
    ('R', '10k'): ('UNI-ROYAL', '0603WAF1002T5E', 'C25804'),
    ('R', '100k'): ('UNI-ROYAL', '0603WAF1003T5E', 'C25803'),
    ('C', '1nF'): ('Samsung', 'CL10B102KB8NNNC', 'C1588'),
    ('C', '100nF'): ('YAGEO', 'CC0603KRX7R9BB104', 'C14663'),
    ('C', '1uF'): ('Samsung', 'CL10A105KB8NNNC', 'C15849'),
    ('C', '10uF'): ('Samsung', 'CL21A106KAYNNNE', 'C15850'),
    ('FB', '0R'): ('UNI-ROYAL', '0603WAF0000T5E', 'C21189'),
}

PARTS = {}


def add(ref, lib, value, fp, pins, sheet, block, mpn='', mfr='', lcsc='', desc='', dnp=False):
    assert ref not in PARTS, ref
    PARTS[ref] = dict(lib=lib, value=value, fp=fp, pins=dict(pins), sheet=sheet, block=block,
                      pn=mpn, mfr=mfr, lcsc=lcsc, desc=desc, dnp=dnp)


def R(ref, value, a, b, sheet, block, desc='', dnp=False):
    mfr, mpn, lcsc = PASSIVE[('R', value)]
    add(ref, 'Device:R_Small_US', value, R06, {'1': a, '2': b}, sheet, block, mpn, mfr, lcsc, desc, dnp)


def C(ref, value, a, b, sheet, block, desc='', dnp=False):
    mfr, mpn, lcsc = PASSIVE[('C', value)]
    add(ref, 'Device:C_Small', value, C08 if value == '10uF' else C06, {'1': a, '2': b}, sheet, block,
        mpn, mfr, lcsc, desc, dnp)


def FB(ref, a, b, sheet, block, desc):
    mfr, mpn, lcsc = PASSIVE[('FB', '0R')]
    add(ref, 'Device:FerriteBead_Small', '0R (FB opt.)', L06, {'1': a, '2': b}, sheet, block, mpn, mfr, lcsc,
        desc + ' -- fit 0 ohm first; BLM18PG121SN1D (C14709) if a bead is wanted')


def TP(ref, net, sheet, block):
    add(ref, 'Connector:TestPoint', net, TPAD, {'1': net}, sheet, block, desc='SMD test pad')


# ---------------------------------------------------------------- POWER sheet
S = 'power'
add('J4', 'Connector_Generic:Conn_01x04', 'PWR IN', H1x4,
    {'1': 'EXT_5V_IN', '2': 'GND', '3': 'EXT_3V3_IN', '4': 'GND'}, S, 'in',
    'B-2100S04P-A110', 'Ckmtw', 'C124378', '1: +5 V in (regulated)  2: GND  3: +3.3 V instrumentation in  4: GND')
add('D1', 'Device:D_Schottky', 'SS34', SMA, {'1': '5V_SYS', '2': 'EXT_5V_IN'}, S, 'in',
    'SS34', 'MDD', 'C8678', 'EXT 5 V -> 5V_SYS OR-ing diode: blocks USB VBUS backfeed into the external supply, '
    'reverse-polarity protection, and keeps EXT ~0.35 V below VBUS so USB wins when both are present')
C('C33', '10uF', '5V_SYS', 'GND', S, 'in', 'bulk at XIAO pin 14 (ESP32 TX peaks); keep total VBUS C ~13 uF (USB inrush)')
C('C34', '100nF', '5V_SYS', 'GND', S, 'in')
add('U5', 'AMCs_XIAO:LM66100DCK', 'LM66100DCK', SC706,
    {'1': 'EXT_3V3_IN', '2': 'GND', '3': 'LM_CE', '5': 'GND', '6': 'EXT_3V3'}, S, 'in',
    'LM66100DCKR', 'Texas Instruments', 'C2869734',
    'ideal diode on the external 3.3 V input: reverse-polarity + always-on reverse-current blocking (CE->VOUT)')
R('R19', '10k', 'LM_CE', 'EXT_3V3', S, 'in', 'RCE: LM66100 CE to VOUT (RCB mode), limits CE current on a negative input')
C('C35', '1uF', 'EXT_3V3_IN', 'GND', S, 'in')
C('C36', '1uF', 'EXT_3V3', 'GND', S, 'in')

FB('FB7', '5V_SYS', '5V_LDO_ADC', S, 'ldo', 'ADC LDO input branch')
FB('FB8', '5V_SYS', '5V_LDO_AMP', S, 'ldo', 'AMP LDO input branch')
add('U3', 'AMCs_XIAO:TPS7A2033PDBV', 'TPS7A2033PDBVR', SOT235,
    {'1': '5V_LDO_ADC', '2': 'GND', '3': '5V_LDO_ADC', '5': 'LDO_ADC'}, S, 'ldo',
    'TPS7A2033PDBVR', 'Texas Instruments', 'C2862740', '3V3_ADC low-noise LDO (7 uVrms, 300 mA, active discharge)')
C('C37', '1uF', '5V_LDO_ADC', 'GND', S, 'ldo', 'LDO input (datasheet nominal 1 uF; see README for why not 10 uF)')
C('C38', '10uF', 'LDO_ADC', 'GND', S, 'ldo', 'LDO output (stable 1-200 uF)')
add('U4', 'AMCs_XIAO:TPS7A2033PDBV', 'TPS7A2033PDBVR', SOT235,
    {'1': '5V_LDO_AMP', '2': 'GND', '3': '5V_LDO_AMP', '5': 'LDO_AMP'}, S, 'ldo',
    'TPS7A2033PDBVR', 'Texas Instruments', 'C2862740', '3V3_AMP LDO for both AMCs (2 x 43 mA max)')
C('C39', '1uF', '5V_LDO_AMP', 'GND', S, 'ldo')
C('C40', '10uF', 'LDO_AMP', 'GND', S, 'ldo')

add('JP1', 'Connector_Generic:Conn_02x03_Odd_Even', 'INST PWR SEL', H2x3,
    {'1': 'LDO_ADC', '2': 'LDO_AMP', '3': '3V3_ADC', '4': '3V3_AMP', '5': 'EXT_3V3', '6': 'EXT_3V3'}, S, 'sel',
    'TSW-103-07-G-D (or any 2x3 2.54 mm)', '', '',
    'Shunts 1-3 + 2-4 = on-board LDOs (default).  3-5 + 4-6 = external 3.3 V.  One shunt per column only.')
C('C41', '1uF', '3V3_ADC', 'GND', S, 'sel', 'holds 3V3_ADC when fed from EXT')
C('C42', '1uF', '3V3_AMP', 'GND', S, 'sel', 'TPS22918 VIN capacitors (both switches)')

for ch, ref_u, ref_ct, ref_pd, ref_jp, ref_co in (('V', 'U6', 'C43', 'R20', 'JP2', 'C44'),
                                                  ('I', 'U7', 'C45', 'R21', 'JP3', 'C46')):
    sw = '3V3_AMP_%s_SW' % ch
    en = 'AMP_%s_EN' % ch
    add(ref_u, 'AMCs_XIAO:TPS22918DBV', 'TPS22918DBVR', SOT236,
        {'1': '3V3_AMP', '2': 'GND', '3': en, '4': 'CT_' + ch, '5': sw, '6': sw}, S, 'gate' + ch,
        'TPS22918DBVR', 'Texas Instruments', 'C131941',
        'AMC %s supply load switch: 53 mOhm, 2 A, CT slew, QOD tied to VOUT' % ('voltage' if ch == 'V' else 'current'))
    C(ref_ct, '1nF', 'CT_' + ch, 'GND', S, 'gate' + ch, 'CT = 1 nF -> tR ~1.7 ms at 3.3 V')
    R(ref_pd, '4.7k', en, 'GND', S, 'gate' + ch, 'default OFF; holds ON < 0.31 V even against a 45k MCU pull-up')
    add(ref_jp, 'Connector_Generic:Conn_01x02', '%s ON' % ch, H1x2, {'1': en, '2': '3V3_AMP'}, S, 'gate' + ch,
        '', '', '', 'Fit a shunt to force this AMC on without an MCU (MCU drive is isolated by 1k)')
    C(ref_co, '100nF', sw, 'GND', S, 'gate' + ch, 'switch output (CL)')

TP('TP1', '5V_SYS', S, 'tp')
TP('TP2', '3V3_ADC', S, 'tp')
TP('TP3', '3V3_AMP', S, 'tp')
TP('TP4', '3V3_AMP_V_SW', S, 'tp')
TP('TP5', '3V3_AMP_I_SW', S, 'tp')
TP('TP6', 'EXT_3V3', S, 'tp')
TP('TP7', 'GND', S, 'tp')
TP('TP8', 'GND', S, 'tp')

# ---------------------------------------------------------------- MCU / IO sheet
S = 'mcu'
add('U8', 'AMCs_XIAO:XIAO', 'XIAO ESP32-S3 (socketed)', XIAO_FP,
    {'1': 'DIAG_V', '2': 'ALERT_V', '3': 'ALERT_I', '4': 'TRIG_MCU', '5': 'SDA_MCU', '6': 'SCL_MCU',
     '7': 'TX_MCU', '8': 'RX_MCU', '9': 'EN_V_MCU', '10': 'EN_I_MCU', '11': 'DIAG_I',
     '12': '3V3_MCU', '13': 'GND', '14': '5V_SYS'}, S, 'xiao',
    '113991114 (XIAO ESP32S3)', 'Seeed Studio', '',
    'Customer-fitted module on 2x 1x07 2.54 mm female headers (not assembled by the fab). '
    'RA4M1/RP2040/ESP32-C6 compatible pinout.')
for ref, a, b, d in (('R22', 'TRIG_MCU', 'TRIG', 'trigger series R'),
                     ('R23', 'TX_MCU', 'UART_TX', 'UART TX series R (limits backfeed into an unpowered MCU)'),
                     ('R24', 'RX_MCU', 'UART_RX', 'UART RX series R'),
                     ('R25', 'EN_V_MCU', 'AMP_V_EN', 'EN series R: lets JP2 / an external host override the MCU'),
                     ('R26', 'EN_I_MCU', 'AMP_I_EN', 'EN series R: lets JP3 / an external host override the MCU')):
    R(ref, '1k', a, b, S, 'xiao', d)
R('R27', '10k', 'ALERT_V', '3V3_MCU', S, 'xiao', 'ALERT/RDY pull-up (open drain, MCU rail)')
R('R28', '10k', 'ALERT_I', '3V3_MCU', S, 'xiao', 'ALERT/RDY pull-up (open drain, MCU rail)')
C('C47', '100nF', '3V3_MCU', 'GND', S, 'xiao')

add('Q1', 'Transistor_FET:BSS138', 'BSS138', SOT23, {'1': 'I2C_ISO_G', '2': 'SDA_MCU', '3': 'SDA'}, S, 'i2c',
    'BSS138', 'onsemi', 'C52895', 'SDA isolator: off when 3V3_MCU is absent (unpowered/removed XIAO cannot clamp the bus)')
add('Q2', 'Transistor_FET:BSS138', 'BSS138', SOT23, {'1': 'I2C_ISO_G', '2': 'SCL_MCU', '3': 'SCL'}, S, 'i2c',
    'BSS138', 'onsemi', 'C52895', 'SCL isolator')
R('R29', '10k', 'SDA_MCU', '3V3_MCU', S, 'i2c', 'MCU-side pull-up (required by the FET isolator)')
R('R30', '10k', 'SCL_MCU', '3V3_MCU', S, 'i2c', 'MCU-side pull-up')
add('JP4', 'Jumper:SolderJumper_2_Bridged', 'MCU<->I2C', SJ2B, {'1': '3V3_MCU', '2': 'I2C_ISO_G'}, S, 'i2c',
    desc='Cut to disconnect the on-board MCU from the I2C bus (external host only)')
R('R31', '100k', 'I2C_ISO_G', 'GND', S, 'i2c', 'holds the isolator off when JP4 is cut or the XIAO is absent')
add('JP5', 'Jumper:SolderJumper_2_Bridged', 'I2C PU', SJ2B, {'1': '3V3_ADC', '2': 'I2C_PU'}, S, 'i2c',
    desc='Cut to remove the on-board 4.7k bus pull-ups (R8/R9)')
add('JP6', 'Jumper:SolderJumper_3_Open', 'I2C VCC', SJ3O, {'1': '3V3_MCU', '2': 'I2C_VCC', '3': 'EXT_3V3_IN'}, S, 'i2c',
    desc='I2C header/Qwiic power: 1-2 = board supplies 3V3_MCU OUT; 2-3 = host supplies 3.3 V IN (via LM66100); open = none')
add('J5', 'Connector_Generic:Conn_01x04', 'UART 3V3', H1x4,
    {'1': 'UART_TX', '2': 'UART_RX', '3': 'GND', '4': 'UART_VCC'}, S, 'uart',
    'B-2100S04P-A110', 'Ckmtw', 'C124378', '1: TX (out)  2: RX (in)  3: GND  4: VCC (JP7) -- 3.3 V logic')
add('JP7', 'Jumper:SolderJumper_3_Open', 'UART VCC', SJ3O, {'1': '3V3_MCU', '2': 'UART_VCC', '3': 'EXT_5V_IN'}, S, 'uart',
    desc='UART pin 4: 1-2 = 3V3_MCU OUT; 2-3 = 5 V IN from the other MCU (through D1); open = none')
add('J7', 'Connector_Generic:Conn_01x08', 'MISC', H1x8,
    {'1': 'TRIG', '2': 'AMP_V_EN', '3': 'AMP_I_EN', '4': 'ALERT_V', '5': 'ALERT_I', '6': 'DIAG_V', '7': 'DIAG_I',
     '8': 'GND'}, S, 'misc', 'TSW-108-07-G-S (or any 1x8 2.54 mm)', '', '', '3.3 V logic only')
TP('TP9', '3V3_MCU', S, 'tp')
TP('TP10', 'SDA', S, 'tp')
TP('TP11', 'SCL', S, 'tp')
TP('TP12', 'UART_TX', S, 'tp')
TP('TP13', 'UART_RX', S, 'tp')
TP('TP14', 'ALERT_V', S, 'tp')
TP('TP15', 'ALERT_I', S, 'tp')
TP('TP16', 'DIAG_V', S, 'tp')
TP('TP17', 'DIAG_I', S, 'tp')

# ---------------------------------------------------------------- additions on the ANALOG sheet
S = 'analog'
FB('FB9', '3V3_ADC', 'VDD_ADC_V', S, 'branch', 'U1 (voltage ADC) supply branch')
FB('FB10', '3V3_ADC', 'VDD_ADC_I', S, 'branch', 'U2 (current ADC) supply branch')
FB('FB11', '3V3_AMP_V_SW', 'VDD_AMC_V', S, 'branch', 'Uv1 AMC3330 VDD branch (remove to disconnect)')
FB('FB12', '3V3_AMP_I_SW', 'VDD_AMC_I', S, 'branch', 'Ui1 AMC3301 VDD branch (remove to disconnect)')
C('C48', '100nF', 'VDD_ADC_V', 'GND', S, 'branch', 'U1 HF decoupling (next to pin 8)')
C('C49', '100nF', 'VDD_ADC_I', 'GND', S, 'branch', 'U2 HF decoupling (next to pin 8)')
R('R32', '0', 'ADDR_V', 'VDD_ADC_V', S, 'addr', 'U1 ADDR=VDD -> 0x49', dnp=True)
R('R33', '0', 'ADDR_V', 'SDA', S, 'addr', 'U1 ADDR=SDA -> 0x4A', dnp=True)
R('R34', '0', 'ADDR_V', 'SCL', S, 'addr', 'U1 ADDR=SCL -> 0x4B', dnp=True)
R('R35', '0', 'ADDR_I', 'GND', S, 'addr', 'U2 ADDR=GND -> 0x48', dnp=True)
R('R36', '0', 'ADDR_I', 'SDA', S, 'addr', 'U2 ADDR=SDA -> 0x4A', dnp=True)
R('R37', '0', 'ADDR_I', 'SCL', S, 'addr', 'U2 ADDR=SCL -> 0x4B', dnp=True)
TP('TP18', 'OutP_v', S, 'tp')
TP('TP19', 'OutN_v', S, 'tp')
TP('TP20', 'OutP_I', S, 'tp')
TP('TP21', 'OutN_I', S, 'tp')
