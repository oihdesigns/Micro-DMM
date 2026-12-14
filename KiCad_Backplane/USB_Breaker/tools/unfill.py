"""Strip zone fills from USB_Breaker.kicad_pcb (fills block SketchRoute; KiCad refills on DRC/save)."""
import os, sexp
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'USB_Breaker.kicad_pcb')
t = sexp.parse(open(p, encoding='utf-8').read())[0]
n = 0
for z in sexp.find(t, 'zone'):
    for f in sexp.find(z, 'filled_polygon'):
        z.remove(f); n += 1
open(p, 'w', encoding='utf-8', newline='').write(sexp.dump(t) + '\n')
print('removed', n, 'fill polygons')
