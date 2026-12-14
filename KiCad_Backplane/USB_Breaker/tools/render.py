"""Render the board to build/<name>.png.
usage: render.py name LAYERS [dpi] [x0 y0 x1 y1]   (crop window in board mm)"""
import os, subprocess, sys
import fitz
K = 'C:/Program Files/KiCad/backplane-kicad-windows-x86_64-10.99.0-bp.13.5/bin/kicad-cli.exe'
PRJ = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from place import X0 as BX0, Y0 as BY0, W as BW, H as BH
name, layers = sys.argv[1], sys.argv[2]
dpi = int(sys.argv[3]) if len(sys.argv) > 3 else 200
svg = os.path.join(PRJ, 'build', name + '.svg')
pcb = os.environ.get('PCB', os.path.join(PRJ, 'USB_Breaker.kicad_pcb'))
cmd = [K, 'pcb', 'export', 'svg', '--mode-single', '--exclude-drawing-sheet', '--fit-page-to-board', '-l', layers, '-o', svg, pcb]
r = subprocess.run(cmd, capture_output=True, text=True)
if r.returncode:
    print(r.stdout, r.stderr)
d = fitz.open(svg)
pg = d[0]
clip = None
if len(sys.argv) > 7:
    x0, y0, x1, y1 = map(float, sys.argv[4:8])
    R = pg.rect
    sx, sy = R.width / BW, R.height / BH
    clip = fitz.Rect((x0 - BX0) * sx, (y0 - BY0) * sy, (x1 - BX0) * sx, (y1 - BY0) * sy)
pg.get_pixmap(dpi=dpi, clip=clip).save(os.path.join(PRJ, 'build', name + '.png'))
print(os.path.join(PRJ, 'build', name + '.png'))
