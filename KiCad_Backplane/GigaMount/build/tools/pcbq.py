import re,sys,math
def load(fn): return open(fn,encoding='utf8').read()
def blocks(t,head):
    # top-level blocks starting with "\n\t(head"
    out=[];i=0
    pat='\n\t('+head
    while True:
        i=t.find(pat,i)
        if i<0: break
        d=0;j=i+1
        while True:
            c=t[j]
            if c=='(': d+=1
            elif c==')':
                d-=1
                if d==0: break
            j+=1
        out.append((i+1,j+1,t[i+1:j+1])); i=j
    return out
def fp_pads(t):
    res=[]
    for a,b,s in blocks(t,'footprint '):
        ref=re.search(r'\(property "Reference" "([^"]*)"',s).group(1)
        at=re.search(r'\n\t\t\(at ([\-\d\.]+) ([\-\d\.]+)(?: ([\-\d\.]+))?\)',s)
        x,y=float(at.group(1)),float(at.group(2)); r=float(at.group(3) or 0)
        for m in re.finditer(r'\(pad "([^"]*)" (\w+) (\w+)\s*\(at ([\-\d\.]+) ([\-\d\.]+)(?: ([\-\d\.]+))?\)\s*\(size ([\d\.]+) ([\d\.]+)\)',s):
            px,py=float(m.group(4)),float(m.group(5)); th=math.radians(r)
            gx=x+px*math.cos(th)+py*math.sin(th); gy=y-px*math.sin(th)+py*math.cos(th)
            seg=s[m.start():m.start()+1500]
            net=re.search(r'\(net "([^"]*)"\)',seg[:seg.find('(uuid')+60] if '(uuid' in seg else seg)
            res.append((ref,m.group(1),m.group(2),round(gx,3),round(gy,3),float(m.group(7)),float(m.group(8)),net.group(1) if net else ''))
    return res
