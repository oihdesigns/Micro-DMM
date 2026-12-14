import re, uuid, sys, math
sys.path.insert(0,'build/tools'); from pcbq import blocks, fp_pads
U=lambda: str(uuid.uuid4())
FPF=r'C:/Program Files/KiCad/10.0/share/kicad/footprints/Resistor_SMD.pretty/R_Array_Convex_4x0603.kicad_mod'
src,dst=sys.argv[1],sys.argv[2]
t=open(src,encoding='utf8').read()
oldpads={(p[0],p[1]):p for p in fp_pads(t) if p[0] in ('RN1','RN2','RN3')}
mod=open(FPF,encoding='utf8').read().strip()
mod=re.sub(r'\n\t\((version|generator|generator_version) [^\n]*','',mod)
mod=re.sub(r'\n\t\(property "KiLib_Generator"[\s\S]*?\n\t\)','',mod)
newpads={}
for ref in ('RN1','RN2','RN3'):
    for a,b,s in blocks(t,'footprint '):
        if f'"Reference" "{ref}"' in s: break
    at=re.search(r'\n\t\t\(at ([\-\d\.]+) ([\-\d\.]+)(?: ([\-\d\.]+))?\)',s); x,y,rot=float(at.group(1)),float(at.group(2)),float(at.group(3) or 0)
    fuuid=re.search(r'\n\t\t\(uuid "([^"]*)"\)',s).group(1)
    keep=re.search(r'\n\t\t\(path [^\n]*\n\t\t\(sheetname [^\n]*\n\t\t\(sheetfile [^\n]*',s).group(0)
    lc=re.search(r'\n\t\t\(property "LCSC"[\s\S]*?\n\t\t\)',s).group(0).replace('C872348','C1980')
    desc=re.search(r'\n\t\t\(property "Description"[\s\S]*?\n\t\t\)',s).group(0)
    nets={m.group(1):m.group(2) for m in re.finditer(r'\(pad "([^"]*)"[\s\S]*?\(net "([^"]*)"\)',s)}
    m=mod.replace('(footprint "R_Array_Convex_4x0603"',f'(footprint "Resistor_SMD:R_Array_Convex_4x0603"\n\t(uuid "{fuuid}")\n\t(at {x:g} {y:g} {rot:g})',1)
    m=m.replace('"REF**"',f'"{ref}"',1)
    m=re.sub(r'\(property "Value" "[^"]*"','(property "Value" "4.7k"',m,1)
    m=re.sub(r'(\n\t\t\(at [\-\d\.]+ [\-\d\.]+) ?([\-\d\.]*)\)',lambda mm: f'{mm.group(1)} {(float(mm.group(2) or 0)+rot)%360:g})',m)
    def padnet(mm):
        q=mm.group(0); num=re.search(r'\(pad "([^"]*)"',q).group(1)
        return q[:-1].rstrip()+f'\n\t\t(net "{nets[num]}")\n\t\t(uuid "{U()}")\n\t)'
    m=re.sub(r'\n\t\(pad "[^"]*"[\s\S]*?\n\t\)',padnet,m)
    k=m.find('\n\t(attr')
    extra=(desc+lc+keep).replace('\n\t\t','\n\t')
    m=m[:k]+extra+m[k:]
    m='\t'+m.replace('\n','\n\t')
    t=t[:a]+m+t[b:]
newp={(p[0],p[1]):p for p in fp_pads(t) if p[0] in ('RN1','RN2','RN3')}
# stubs
stubs=[]
for a,b,s in blocks(t,'segment'):
    if '"F.Cu"' not in s: continue
    net=re.search(r'\(net "([^"]*)"\)',s).group(1); w=float(re.search(r'\(width ([\d\.]+)\)',s).group(1))
    for m in re.finditer(r'\((start|end) ([\-\d\.]+) ([\-\d\.]+)\)',s):
        ex,ey=float(m.group(2)),float(m.group(3))
        for k,p in oldpads.items():
            if p[7]==net and abs(ex-p[3])<=0.46 and abs(ey-p[4])<=0.46:
                n=newp[k]; stubs.append((ex,ey,n[3],n[4],net,min(w,0.2)))
stubs=sorted(set((round(a,4),round(b,4),round(c,4),round(d,4),n,w) for a,b,c,d,n,w in stubs))
# chain same-net pads within each array (power rows)
for ref in ('RN1','RN2','RN3'):
    byn={}
    for (r,num),q in newp.items():
        if r==ref and not q[7].startswith('unconnected'): byn.setdefault(q[7],[]).append(q)
    for net,qs in byn.items():
        if len(qs)<2: continue
        qs.sort(key=lambda q:(q[3],q[4]))
        for q1,q2 in zip(qs,qs[1:]): stubs.append((q1[3],q1[4],q2[3],q2[4],net,0.2))
print('stubs',len(stubs))
for st in stubs: print('  ',st)
seg=''.join(f'\t(segment\n\t\t(start {a:.4f} {b:.4f})\n\t\t(end {c:.4f} {d:.4f})\n\t\t(width {w})\n\t\t(layer "F.Cu")\n\t\t(net "{n}")\n\t\t(uuid "{U()}")\n\t)\n' for a,b,c,d,n,w in stubs)
k=t.find('\n\t(segment'); t=t[:k+1]+seg+t[k+1:]
open(dst,'w',encoding='utf8',newline='\n').write(t)
