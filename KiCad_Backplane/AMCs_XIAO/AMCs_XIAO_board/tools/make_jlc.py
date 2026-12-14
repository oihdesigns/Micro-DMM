"""JLCPCB fab + assembly outputs for AMCs_XIAO_board -> fab/.

  py -3 tools/make_jlc.py

  fab/AMCs_XIAO_board_gerbers.zip   Gerbers (4 Cu, mask, paste, silk, edge) + Excellon drill - upload as the PCB
  fab/AMCs_XIAO_board_bom_jlc.csv   SMD-only assembly BOM (Comment, Designator, Footprint, LCSC Part #)
  fab/AMCs_XIAO_board_bom_jlc_tht.csv   same + the 2.54 mm headers, if JLC should fit those too
  fab/AMCs_XIAO_board_cpl_jlc.csv   placement (Designator, Mid X, Mid Y, Layer, Rotation) for every part in either BOM

Rotations get the KiCad -> JLC offsets from Fabrication-Toolkit's transformations.csv (first match wins).  THT headers
have their origin on pin 1, so their placement point is moved to the pad-pattern centre.  Built with the bp.13.5 CLI.
"""
import csv
import os
import re
import shutil
import subprocess
import zipfile
import sexp
import silkgeo as G

KCLI = r'C:/Program Files/KiCad/backplane-kicad-windows-x86_64-10.99.0-bp.13.5/bin/kicad-cli.exe'
PCB = 'AMCs_XIAO_board.kicad_pcb'
NAME = 'AMCs_XIAO_board'
OUT = 'fab'
LAYERS = 'F.Cu,In1.Cu,In2.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.SilkS,B.SilkS,Edge.Cuts'
THT = {'J2', 'J4', 'J5', 'J7', 'JP1', 'JP2', 'JP3'}
ROT = [(r'^SOT-23', 180), (r'^SOT-363', 180), (r'^TSSOP-', 270), (r'^SOIC-', 270), (r'^VSSOP-10_', 270),
       (r'^MSOP-', 270)]


def run(*a):
    r = subprocess.run([KCLI] + list(a), capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(r.stdout + r.stderr)
    return r.stdout


def expand(refs):
    out = []
    for p in refs.split(','):
        m = re.match(r'^([A-Za-z]+)(\d+)-[A-Za-z]*(\d+)$', p.strip())
        if m:
            out += ['%s%d' % (m.group(1), i) for i in range(int(m.group(2)), int(m.group(3)) + 1)]
        elif p.strip():
            out.append(p.strip())
    return out


def gerbers():
    g = os.path.join(OUT, 'gerbers')
    shutil.rmtree(g, ignore_errors=True)
    os.makedirs(g)
    run('pcb', 'export', 'gerbers', '--layers', LAYERS, '--no-x2', '--no-netlist', '--subtract-soldermask',
        '--check-zones', '-o', g + '/', PCB)
    run('pcb', 'export', 'drill', '--format', 'excellon', '--excellon-units', 'mm', '--excellon-zeros-format', 'decimal',
        '--excellon-oval-format', 'alternate', '--excellon-separate-th', '--generate-map', '--map-format', 'gerberx2',
        '-o', g + '/', PCB)
    npth = os.path.join(g, NAME + '-NPTH.drl')
    if not any(l.startswith('X') for l in open(npth)):     # board has no NPTH holes: drop the empty files
        os.remove(npth)
        os.remove(os.path.join(g, NAME + '-NPTH-drl_map.gbr'))
    z = os.path.join(OUT, NAME + '_gerbers.zip')
    with zipfile.ZipFile(z, 'w', zipfile.ZIP_DEFLATED) as f:
        for n in sorted(os.listdir(g)):
            f.write(os.path.join(g, n), n)
    return z, sorted(os.listdir(g))


def boms():
    smd, tht = [], []
    for r in csv.DictReader(open('bom.csv', encoding='utf-8')):
        if not r.get('LCSC') or r.get('DNP') or not r['Refs'] or r['Refs'].startswith(('TOTAL', 'U8', 'JP1-JP3')):
            continue
        refs = expand(r['Refs'])
        row = {'Comment': r['Order MPN'] or r['Value'], 'Designator': ','.join(refs), 'Footprint': r['Footprint'],
               'LCSC Part #': r['LCSC']}
        (tht if set(refs) & THT else smd).append(row)
    for fn, rows in (('_bom_jlc.csv', smd), ('_bom_jlc_tht.csv', smd + tht)):
        with open(os.path.join(OUT, NAME + fn), 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, ['Comment', 'Designator', 'Footprint', 'LCSC Part #'])
            w.writeheader()
            w.writerows(rows)
    return {d for r in smd + tht for d in r['Designator'].split(',')}, len(smd), len(tht)


def cpl(wanted):
    tree = sexp.parse(open(PCB, encoding='utf-8').read())[0]
    B = G.Board(tree)
    pads = {}
    for r, _, b in B.pads():
        pads.setdefault(r, []).append(b)
    rows, seen = [], set()
    for fp in B.fps:
        ref = G.ref_of(fp)
        if ref not in wanted:
            continue
        x, y, a = G.fp_xform(fp)
        if ref in THT:      # pin-1 origin -> body centre
            bs = pads[ref]
            x = (min(b[0] for b in bs) + max(b[2] for b in bs)) / 2
            y = (min(b[1] for b in bs) + max(b[3] for b in bs)) / 2
        lib = str(fp[1]).split(':')[-1]
        corr = next((c for p, c in ROT if re.match(p, lib)), 0)
        assert G.f1(fp, 'layer')[1] == 'F.Cu', ref
        rows.append({'Designator': ref, 'Mid X': '%.4fmm' % x, 'Mid Y': '%.4fmm' % -y, 'Layer': 'Top',
                     'Rotation': '%g' % ((a + corr) % 360)})
        seen.add(ref)
    missing = wanted - seen
    assert not missing, missing
    rows.sort(key=lambda r: (re.sub(r'\d', '', r['Designator']), int(re.sub(r'\D', '', r['Designator']) or 0)))
    with open(os.path.join(OUT, NAME + '_cpl_jlc.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, ['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'])
        w.writeheader()
        w.writerows(rows)
    return rows


def check_against_kicad(rows):
    """Cross-check SMD positions with KiCad's own position export (same Y convention JLC reads)."""
    p = os.path.join('build', 'pos_kicad.csv')
    run('pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'front', '-o', p, PCB)
    k = {r['Ref']: r for r in csv.DictReader(open(p, encoding='utf-8'))}
    worst = 0.0
    for r in rows:
        if r['Designator'] in THT or r['Designator'] not in k:
            continue
        kk = k[r['Designator']]
        worst = max(worst, abs(float(r['Mid X'][:-2]) - float(kk['PosX'])), abs(float(r['Mid Y'][:-2]) - float(kk['PosY'])))
    return worst


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    z, files = gerbers()
    wanted, ns, nt = boms()
    rows = cpl(wanted)
    print('gerber zip:', z, files)
    print('BOM lines: %d SMD + %d THT; CPL parts: %d' % (ns, nt, len(rows)))
    print('max SMD position diff vs KiCad pos export: %.4f mm' % check_against_kicad(rows))
