"""Write bom.csv (costed, grouped) and fab/USB_Breaker_BOM_JLC.csv from design.py.

Unit prices: LCSC 1-piece prices seen on 2026-12-13 (jlc_search / jlc_get_parts).  Re-check before ordering.
"""
import csv
import os
import sys
from collections import OrderedDict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design  # noqa: E402

PRJ = os.path.abspath(os.path.join(HERE, '..'))
PRICE = {  # LCSC -> USD each (1+ price), assembly class notes
    'C2040': 1.085, 'C2843335': 1.472, 'C633333': 2.950, 'C2887910': 6.343, 'C2858038': 1.794, 'C20917': 0.078,
    'C15127': 0.079, 'C81598': 0.012, 'C2687116': 0.048, 'C165948': 0.187, 'C3235557': 0.376, 'C56335870': 1.431,
    'C500795': 1.207, 'C20625731': 0.396, 'C70590': 0.092, 'C23067427': 2.279, 'C599115': 0.686, 'C5290323': 0.565,
    'C474892': 0.119, 'C492405': 0.044, 'C492407': 0.053, 'C318884': 0.020, 'C12624': 0.012, 'C2286': 0.008,
    'C89811': 0.020, 'C2288': 0.011, 'C19077497': 0.028, 'C191023': 0.011, 'C45783': 0.073, 'C15850': 0.022,
    'C19666': 0.014, 'C15849': 0.009, 'C14663': 0.005, 'C1525': 0.002, 'C1644': 0.011, 'C1653': 0.008,
    'C53987': 0.004,
}
THT = {'J2', 'J4', 'J5', 'J6', 'J7', 'J3'}


def rows():
    groups = OrderedDict()
    for ref in sorted(design.PARTS, key=lambda r: (r.rstrip('0123456789'), int(''.join(c for c in r if c.isdigit()) or 0))):
        p = design.PARTS[ref]
        if p['lib'].startswith(('Connector:TestPoint', 'Mechanical:')):
            continue
        key = (p['value'], p['fp'], p['lcsc'], p['pn'], p['dnp'])
        groups.setdefault(key, []).append(ref)
    return groups


def main():
    groups = rows()
    total = 0.0
    os.makedirs(os.path.join(PRJ, 'fab'), exist_ok=True)
    with open(os.path.join(PRJ, 'bom.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['Qty', 'Designators', 'Value', 'MPN', 'Manufacturer', 'LCSC', 'Footprint', 'Unit USD', 'Ext USD',
                    'Assembly', 'Notes'])
        for (val, fp, lcsc, pn, dnp), refs in groups.items():
            p = design.PARTS[refs[0]]
            unit = PRICE.get(lcsc, 0.002 if p['lib'].startswith('Device:R') else 0.0)
            ext = 0.0 if dnp else unit * len(refs)
            total += ext
            asm = 'DNP' if dnp else ('THT (hand / JLC THT)' if refs[0] in THT else 'SMT')
            note = ''
            if lcsc == 'C2887910':
                note = 'OUT OF STOCK at LCSC + DigiKey 2026-12-13; INA226/INA238 are pin-compatible fall-backs'
            if lcsc == 'C633333':
                note = 'NRND, ~74 in stock (alt codes C626658 / C626661 / C633335)'
            if lcsc == 'C56335870':
                note = '250 in stock; TPS2553DBVR (SOT-23-6, no QOD) is NOT footprint compatible'
            w.writerow([len(refs), ' '.join(refs), val, pn, p['mfr'], lcsc, fp.split(':')[1], '%.3f' % unit,
                        '%.3f' % ext, asm, note])
        w.writerow([])
        w.writerow(['', 'TOTAL parts (1 board, LCSC 1+ prices, excl. DNP)', '', '', '', '', '', '', '%.2f' % total])
    with open(os.path.join(PRJ, 'fab', 'USB_Breaker_BOM_JLC.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['Comment', 'Designator', 'Footprint', 'LCSC Part #'])
        for (val, fp, lcsc, pn, dnp), refs in groups.items():
            if dnp or not lcsc:
                continue
            w.writerow([pn or val, ','.join(refs), fp.split(':')[1], lcsc])
    print('bom.csv written; parts total $%.2f per board' % total)


if __name__ == '__main__':
    main()
