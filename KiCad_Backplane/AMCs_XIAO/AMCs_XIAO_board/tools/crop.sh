#!/bin/sh
# tools/crop.sh out.png x0 y0 x1 y1 [layers] [dpi]   -- render a board region (mm), zone fills stripped
K="/c/Program Files/KiCad/backplane-kicad-windows-x86_64-10.99.0-bp.13.5/bin/kicad-cli.exe"
L=${6:-F.Cu,B.Cu,F.Fab,Edge.Cuts}
py -3 -c "
import sys; sys.path.insert(0,'tools'); import sexp
t=sexp.parse(open('AMCs_XIAO_board.kicad_pcb',encoding='utf-8').read())[0]
for z in [e for e in t if isinstance(e,list) and e[0]=='zone']:
    z[:]=[x for x in z if not (isinstance(x,list) and x[0]=='filled_polygon')]
open('build/nofill.kicad_pcb','w',encoding='utf-8').write(sexp.dump(t))"
"$K" pcb export svg --mode-single --page-size-mode 2 --exclude-drawing-sheet -l "$L" -o build/crop.svg build/nofill.kicad_pcb >/dev/null 2>&1
py -3 -c "
import fitz,sys
x0,y0,x1,y1=map(float,sys.argv[2:6])
d=fitz.open('build/crop.svg'); p=d[0]; r=p.rect
X0,Y0,X1,Y1=108.204,77.724,232.6,124.8
sx=r.width/(X1-X0); sy=r.height/(Y1-Y0)
p.get_pixmap(dpi=int(sys.argv[6]),clip=fitz.Rect((x0-X0)*sx,(y0-Y0)*sy,(x1-X0)*sx,(y1-Y0)*sy)).save(sys.argv[1])" "$1" "$2" "$3" "$4" "$5" "${7:-300}"
