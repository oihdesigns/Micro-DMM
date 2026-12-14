import sys,re,uuid; sys.path.insert(0,'build/tools'); from pcbq import *
f=sys.argv[1]; t=load(f)
def key(x,y): return (round(float(x),3),round(float(y),3))
def segkey(s):
    m=re.search(r'\(start ([\-\d\.]+) ([\-\d\.]+)\)\s*\(end ([\-\d\.]+) ([\-\d\.]+)\)',s)
    return frozenset([key(m.group(1),m.group(2)),key(m.group(3),m.group(4))])
DEL_SEG=[ # (x1,y1,x2,y2)
 (87.577129,135.303129,87.577129,134.672871),(87.577129,134.672871,87.822871,134.427129),(87.822871,134.427129,97.536,134.427129),
 (91.288,129.262,91.288,128.514),(91.288,128.514,91.44,128.362),(91.288,129.262,91.548,128.662),
 (92.608,129.262,92.608,128.972),(92.608,128.972,93.218,128.362),(92.608,129.262,92.348,128.662),(92.608,128.972,92.348,128.662),
 (89.948,129.262,89.948,129.318),(89.948,129.318,91.04,130.41),(89.948,129.318,90.748,128.662),(89.948,129.262,90.748,128.662),
 (89.948,126.262,92.608,126.262),(92.608,126.262,93.407129,127.061129),(93.407129,127.061129,95.824,127.061129),(92.608,126.262,92.348,126.862),
]
DEL_VIA=[(91.44,128.362),(93.218,128.362)]
dk={frozenset([key(a,b),key(c,d)]) for a,b,c,d in DEL_SEG}
cut=[]
for a,b,s in blocks(t,'segment'):
    if segkey(s) in dk: cut.append((a,b)); dk.discard(segkey(s)) if False else None
for a,b,s in blocks(t,'via'):
    m=re.search(r'\(at ([\-\d\.]+) ([\-\d\.]+)\)',s)
    if key(m.group(1),m.group(2)) in {key(*v) for v in DEL_VIA}: cut.append((a,b))
print('deleting',len(cut),'of',len(DEL_SEG)+len(DEL_VIA),'(dups ok)')
found={segkey(s) for a,b,s in blocks(t,'segment')}
missing=[d for d in DEL_SEG if frozenset([key(d[0],d[1]),key(d[2],d[3])]) not in found]
print('not found:',missing)
for a,b in sorted(cut,reverse=True): t=t[:a]+t[b:]
U=lambda: str(uuid.uuid4())
def seg(x1,y1,x2,y2,net,layer='F.Cu',w=0.2): return f'\t(segment\n\t\t(start {x1} {y1})\n\t\t(end {x2} {y2})\n\t\t(width {w})\n\t\t(layer "{layer}")\n\t\t(net "{net}")\n\t\t(uuid "{U()}")\n\t)\n'
def via(x,y,net): return f'\t(via\n\t\t(at {x} {y})\n\t\t(size 0.6)\n\t\t(drill 0.3)\n\t\t(layers "F.Cu" "B.Cu")\n\t\t(net "{net}")\n\t\t(uuid "{U()}")\n\t)\n'
n='/D6T Module/SDA_D6T'
new =seg(88.377,134.703,88.377,133.803,n)+seg(88.377,133.803,91.6,133.803,n)+seg(91.6,133.803,92.224129,134.427129,n)+seg(92.224129,134.427129,97.536,134.427129,n)
new+=seg(91.548,128.662,91.548,129.75,'/SDA_0')+via(91.548,129.75,'/SDA_0')+seg(91.548,129.75,91.44,128.362,'/SDA_0','B.Cu')
new+=seg(92.348,128.662,92.85,129.75,'/SCL_0')+via(92.85,129.75,'/SCL_0')+seg(92.85,129.75,93.218,128.362,'/SCL_0','B.Cu')
new+=seg(90.748,128.662,90.748,130.41,'Net-(RN3A-R1.1)')+seg(90.748,130.41,91.04,130.41,'Net-(RN3A-R1.1)')
new+=seg(92.348,126.862,92.348,126.06,'/+3v3')+seg(92.348,126.06,93.9,126.06,'/+3v3')+seg(93.9,126.06,94.9,127.061129,'/+3v3')+seg(94.9,127.061129,95.824,127.061129,'/+3v3')
k=t.find('\n\t(segment'); t=t[:k+1]+new+t[k+1:]
open(f,'w',encoding='utf8',newline='\n').write(t)
