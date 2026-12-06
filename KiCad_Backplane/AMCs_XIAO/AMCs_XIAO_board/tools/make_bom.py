"""Build bom.csv (MPN + LCSC + cost) from the schematic BOM export.

    kicad-cli sch export bom ... -o build/bom_raw.csv AMCs_XIAO_board.kicad_sch
    py -3 tools/make_bom.py

Prices are LCSC 1-piece prices from the JLCPCB catalogue snapshot of 2026-12-05.
The new (v3) parts already carry their LCSC number in the schematic; v2 parts only
had a manufacturer PN, so ORDER below gives the LCSC part to order for them.  Where
the original PN is not stocked at LCSC the substitute is named and the reason given.
"""
import csv, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# first ref of a group -> (order MPN, LCSC, unit price USD, note)
ORDER = {
    'C1':  ('C0603C104K5RACAUTO', 'C129621', 0.0116, ''),
    'C2':  ('CL10B105KA8NNNC', 'C29936', 0.0097, 'sub for CGA3E1X7R1E105K080AC (not at LCSC): same 1uF 25V X7R 0603'),
    'C3':  ('C0603C102K5RACTU', 'C2167129', 0.0146, ''),
    'C5':  ('1206N104J500CT', 'C170182', 0.1584, 'sub for CGA5L2NP01H104J160AA: 100nF 50V C0G 1206'),
    'C6':  ('12065C102KAT2A', 'C597498', 0.0923, ''),
    'C9':  ('CL31B105KBHNNNE', 'C1848', 0.0497, 'sub for 12063C105KAT2A: 1uF 50V X7R 1206 (basic part)'),
    'C10': ('GRM2195C1H103JA01D', 'C97905', 0.0475, 'sub for C0805X103JCRAC3316: 10nF 50V C0G 0805'),
    'C11': ('', '', 0.0, 'DNP. NOTE v2 value 10nF but v2 PN is a 100nF part - decide before fitting'),
    'FB1': ('74269244182', 'C7038862', 0.153, 'TI-recommended bead; only ~22 at LCSC - buy early. Fallback BLM15HD182SN1D C76888 (higher DCR)'),
    'J1':  ('', '', 0.0, 'DNP terminal blocks (v2 PN TBJ05-02-1-G-G)'),
    'J2':  ('PZ254V-11-08P', 'C492407', 0.0533, 'raw AMC outputs - see README cable-load note'),
    'J3':  ('SM04B-SRSS-TB(LF)(SN)', 'C160404', 0.2149, 'Qwiic / STEMMA-QT'),
    'J7':  ('PZ254V-11-08P', 'C492407', 0.0533, ''),
    'JP1': ('PZ254V-12-6P', 'C492420', 0.0431, '+2 shunts (any 2.54 mm jumper)'),
    'JP2': ('PZ254V-11-02P', 'C492401', 0.0169, 'shunt only to force V amp on'),
    'JP3': ('PZ254V-11-02P', 'C492401', 0.0169, 'shunt only to force I amp on'),
    'R1':  ('0805W8F4702T5E', 'C17713', 0.0036, 'sub for AA0805FR-0747KL'),
    'R3':  ('0805W8F1000T5E', 'C17408', 0.0032, ''),
    'R7':  ('0805W8F0000T5E', 'C17477', 0.0026, ''),
    'R8':  ('RT0805BRD074K7L', 'C865532', 0.0433, 'R8/R9 are the I2C pull-ups; Rv3 sets the V divider ratio, so one 0.1% thin-film part covers all three (v2 PN 560112120002 is 1%)'),
    'R10': ('0805W8F0000T5E', 'C17477', 0.0026, '0R in v3'),
    'Ri2': ('TC0525B100JT5G', 'C2989110', 0.032, 'sub for CRT0805ABY-10R0ELF: 10R 0.1% 25ppm'),
    'Ri3': ('WSL2010R0100FEA18', 'C844898', 0.3581, 'sub for TLRP2H20WR010FTE: 10 mOhm 1% 2010 1 W'),
    'Rv1': ('RT0805BRD07499KL', 'C706243', 0.0592, 'sub for ERA-6AED4993V: 499k 0.1% 25ppm, 150 V each (~107 V each at 213 V FS)'),
    'U1':  ('ADS1115IDGSR', 'C37593', 1.2203, ''),
    'Ui1': ('AMC3301DWER', 'C2869778', 6.1242, 'only ~355 at LCSC (AMC3302 is gone) - buy early'),
    'Uv1': ('AMC3330DWER', 'C2999368', 5.4232, 'design shows AMC3330QDWERQ1 (C5214212, $14, ~18 stock); commercial grade is pin-identical'),
}
# XIAO and its sockets are customer-fitted, listed for completeness
EXTRA = [
    ('U8 socket', '1x7 female header 8.5 mm', 'PM254V-11-07-H85', 'C2832270', 2, 0.0893, 'customer-fitted: XIAO sockets'),
    ('U8', 'XIAO ESP32S3 (or RA4M1 / RP2040 / ESP32-C6)', '113991114', '', 1, 0.0, 'customer-fitted; not priced (buy from Seeed)'),
    ('JP1-JP3', '2.54 mm shunt', 'any', '', 2, 0.02, '2 for JP1 (set as a pair); JP2/JP3 normally empty'),
]


def main():
    src = os.path.join(ROOT, 'build', 'bom_raw.csv')
    rows = list(csv.DictReader(open(src, encoding='utf-8')))
    out = []
    total = 0.0
    for r in rows:
        first = r['Refs'].split(',')[0].split('-')[0]
        if first == 'U8':
            continue  # customer-fitted, listed in EXTRA
        qty = int(r['Qty'])
        dnp = r['DNP'].strip() != ''
        mpn, lcsc, price, note = r['PN'].strip(), r['LCSC'].strip(), None, ''
        if first in ORDER:
            o = ORDER[first]
            if o[0]:
                mpn, lcsc, price = o[0], o[1], o[2]
            note = o[3]
        if price is None:
            price = PRICES.get(lcsc)
        if price is None and not dnp:
            sys.exit('no price for %s (%s)' % (r['Refs'], lcsc))
        ext = 0.0 if dnp else qty * (price or 0)
        total += ext
        out.append([r['Refs'], r['Value'], r['Footprint'].split(':')[-1], r['PN'].strip(), mpn,
                    lcsc, qty, 'DNP' if dnp else '', '%.4f' % (price or 0), '%.3f' % ext, note])
    for refs, val, mpn, lcsc, qty, price, note in EXTRA:
        out.append([refs, val, '', '', mpn, lcsc, qty, '', '%.4f' % price, '%.3f' % (qty * price), note])
        if lcsc:
            total += qty * price
    dst = os.path.join(ROOT, 'bom.csv')
    with open(dst, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['Refs', 'Value', 'Footprint', 'Design PN', 'Order MPN', 'LCSC', 'Qty', 'DNP',
                    'Unit USD (1 pc)', 'Ext USD', 'Note'])
        w.writerows(out)
        w.writerow([])
        w.writerow(['TOTAL (fitted, LCSC parts, excl. XIAO)', '', '', '', '', '', '', '', '', '%.2f' % total, 'LCSC 1-pc prices 2026-12-05'])
    print('wrote', dst, 'total $%.2f' % total)


# prices for the v3 parts that carry an LCSC number in the schematic
PRICES = {
    'C15850': 0.0222, 'C14663': 0.0051, 'C15849': 0.0087, 'C1588': 0.0054, 'C8678': 0.0344,
    'C21189': 0.0020, 'C124378': 0.0508, 'C52895': 0.0715, 'C25804': 0.0017, 'C23162': 0.0016,
    'C21190': 0.0015, 'C25803': 0.0020, 'C2862740': 0.2084, 'C2869734': 0.1989, 'C131941': 0.3409,
}

if __name__ == '__main__':
    main()
