import sys,re,uuid; sys.path.insert(0,'build/tools'); from pcbq import *
f=sys.argv[1]; t=load(f)
bad=[(a,b) for a,b,s in blocks(t,'segment') if '(net "")' in s]
for a,b in reversed(bad): t=t[:a]+t[b:].lstrip('\n\t').join(['','']) if False else t[:a]+t[b:]
print('removed',len(bad))
newp=[p for p in fp_pads(t) if p[0] in ('RN1','RN2','RN3')]
seg=''
for ref in ('RN1','RN2','RN3'):
    byn={}
    for q in newp:
        if q[0]==ref and q[7] and not q[7].startswith('unconnected'): byn.setdefault(q[7],[]).append(q)
    for net,qs in byn.items():
        if len(qs)<2: continue
        qs.sort(key=lambda q:(q[3],q[4]))
        for q1,q2 in zip(qs,qs[1:]):
            seg+=f'\t(segment\n\t\t(start {q1[3]} {q1[4]})\n\t\t(end {q2[3]} {q2[4]})\n\t\t(width 0.2)\n\t\t(layer "F.Cu")\n\t\t(net "{net}")\n\t\t(uuid "{uuid.uuid4()}")\n\t)\n'
            print(ref,net,q1[1],q2[1])
k=t.find('\n\t(segment'); t=t[:k+1]+seg+t[k+1:]
open(f,'w',encoding='utf8',newline='\n').write(t)
