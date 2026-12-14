# usage: py render.py board.kicad_pcb out.png layers [x0 y0 x1 y1 (board mm)] [dpi]
import sys, subprocess, fitz, os, tempfile
K=r"C:/Users/Nick/AppData/Local/Programs/Backplane-KiCad/10.99.0-bp.6/bin/kicad-cli.exe"
pcb,out,layers=sys.argv[1:4]
d=tempfile.mkdtemp()
pdf=os.path.join(d,'b.pdf')
subprocess.run([K,'pcb','export','pdf',pcb,'-o',pdf,'-l',layers,'--mode-single','--drill-shape-opt','2'],check=True,capture_output=True)
doc=fitz.open(pdf); p=doc[0]
dpi=int(sys.argv[8]) if len(sys.argv)>8 else 300
clip=None
if len(sys.argv)>=8:
    x0,y0,x1,y1=map(float,sys.argv[4:8]); s=72/25.4
    clip=fitz.Rect(x0*s,y0*s,x1*s,y1*s)
pix=p.get_pixmap(dpi=dpi,clip=clip); pix.save(out); print(out,pix.width,pix.height)
