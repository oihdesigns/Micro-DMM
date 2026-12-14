import re, uuid, sys
sys.path.insert(0,'build/tools'); from pcbq import blocks
U=lambda: str(uuid.uuid4())
FP=r'C:/Program Files/KiCad/10.0/share/kicad/footprints'
src,dst=sys.argv[1],sys.argv[2]
t=open(src,encoding='utf8').read()
sch=open('HVPulseControlBoard.kicad_sch',encoding='utf8').read()
def symuuid(ref):
    i=sch.find(f'(property "Reference" "{ref}"'); j=sch.rfind('\n\t(symbol\n',0,i)
    return re.search(r'\n\t\t\(uuid "([^"]*)"\)',sch[j:i]).group(1)
LCSC={'R7':'C17477','R8':'C17477','R9':'C17477','R12':'C17477','R13':'C17477','R14':'C17477','R15':'C17477','R16':'C17477','R17':'C17477',
 'R10':'C17513','R11':'C17513','C3':'C49678','RN1':'C872348','RN2':'C872348','RN3':'C872348','U4':'C130026',
 'J14':'C2915641','J15':'C2915641','J16':'C2915641','J8':'C2915639','BZ1':'C96222','J11':'C2718488','J5':'C40877',
 'J9':'C2937625','J10':'C2937625','J4':'C492407','J1':'C2915641','J2':'C2915641','J3':'C2915641','J6':'C2915641','J7':'C2915641',
 'Q1':'C20917','D1':'C81598','R18':'C17408','R19':'C149504'}
# 1. nets
for old in ['/+5v','/D6T Module/+5v','/D6T Module1/+5v','/D6T Module2/+5v','/D6T Module3/+5v','/AS7343 Sensor/+5v']:
    n=t.count(f'(net "{old}")'); t=t.replace(f'(net "{old}")','(net "+5v")'); print('net',old,n)
# 2. BZ1 pad nets
for a,b,s in blocks(t,'footprint '):
    if '"Reference" "BZ1"' in s:
        s2=re.sub(r'(\(pad "1"[\s\S]*?)\(net "/Alarm_Buzzer"\)',r'\1(net "/+3v3")',s,1)
        s2=re.sub(r'(\(pad "2"[\s\S]*?)\(net "GND"\)',r'\1(net "/BUZ_DRV")',s2,1)
        assert s2.count('/+3v3')==1 and s2.count('/BUZ_DRV')==1
        t=t[:a]+s2+t[b:]; break
# 3. delete diagonal buzzer segment
for a,b,s in blocks(t,'segment'):
    if '37c903d0-32b5-4726-a700-a8c1236a1f99' in s:
        t=t[:a]+t[b:].lstrip('\n'); print('deleted diagonal'); break
# 4. LCSC props on existing footprints
def lcsc_prop(val,rot):
    return (f'\t\t(property "LCSC" "{val}"\n\t\t\t(at 0 0 {rot})\n\t\t\t(layer "F.Fab")\n\t\t\t(hide yes)\n\t\t\t(uuid "{U()}")\n'
            '\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n')
out=[];pos=0;n=0
for a,b,s in blocks(t,'footprint '):
    ref=re.search(r'\(property "Reference" "([^"]*)"',s).group(1)
    if ref in LCSC and '(property "LCSC"' not in s:
        rot=(re.search(r'\n\t\t\(at [\-\d\.]+ [\-\d\.]+(?: ([\-\d\.]+))?\)',s).group(1) or '0')
        k=s.find('\n\t\t(path ')
        if k<0: k=s.find('\n\t\t(attr')
        s=s[:k+1]+lcsc_prop(LCSC[ref],rot)+s[k+1:]; n+=1
    out+= [t[pos:a],s]; pos=b
out.append(t[pos:]); t=''.join(out); print('lcsc props',n)
# 5. new footprints
def from_mod(lib,name,ref,val,x,y,rot,nets,desc):
    m=open(f'{FP}/{lib}.pretty/{name}.kicad_mod',encoding='utf8').read().strip()
    m=re.sub(r'\n\t\((version|generator|generator_version) [^\n]*','',m)
    m=m.replace(f'(footprint "{name}"',f'(footprint "{lib}:{name}"\n\t(uuid "{U()}")\n\t(at {x} {y}{" "+str(rot) if rot else ""})',1)
    m=m.replace('"REF**"',f'"{ref}"',1)
    m=re.sub(r'\(property "Value" "[^"]*"',f'(property "Value" "{val}"',m,1)
    m=re.sub(r'\n\t\(property "KiLib_Generator"[\s\S]*?\n\t\)','',m)
    if rot:
        m=re.sub(r'(\n\t\t\(at [\-\d\.]+ [\-\d\.]+) ?([\-\d\.]*)\)',lambda mm: f'{mm.group(1)} {(float(mm.group(2) or 0)+rot)%360:g})',m)
    # pad nets
    def padnet(mm):
        s=mm.group(0); num=re.search(r'\(pad "([^"]*)"',s).group(1)
        return s[:-1].rstrip()+f'\n\t\t(net "{nets[num]}")\n\t\t(uuid "{U()}")\n\t)'
    m=re.sub(r'\n\t\(pad "[^"]*"[\s\S]*?\n\t\)',padnet,m)
    k=m.find('\n\t(attr')
    m=m[:k]+f'\n\t(property "Description" "{desc}"\n\t\t(at 0 0 {rot})\n\t\t(layer "F.Fab")\n\t\t(hide yes)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n\t\t)\n\t)\n'+lcsc_prop(LCSC[ref],rot).replace('\n\t\t','\n\t').replace('\t\t(property','\t(property',1).rstrip('\n')+ \
        f'\n\t(path "/{symuuid(ref)}")\n\t(sheetname "/")\n\t(sheetfile "HVPulseControlBoard.kicad_sch")'+m[k:]
    return '\t'+m.replace('\n','\n\t')+'\n'
def from_r10(ref,val,x,y,rot,n1,n2,desc):
    for a,b,s in blocks(t,'footprint '):
        if '"Reference" "R10"' in s: break
    s=re.sub(r'\(uuid "[^"]*"\)',lambda mm: f'(uuid "{U()}")',s)
    s=s.replace('(at 148.082 99.06 90)',f'(at {x} {y} {rot})',1)
    s=s.replace('"R10"',f'"{ref}"').replace('(property "Value" "1k"',f'(property "Value" "{val}"')
    s=s.replace('"Resistor, small US symbol"',f'"{desc}"').replace('"C17513"',f'"{LCSC[ref]}"')
    s=re.sub(r'\(path "[^"]*"\)',f'(path "/{symuuid(ref)}")',s)
    s=s.replace('(net "Net-(U2-86_IOT4A)")',f'(net "{n1}")').replace('(net "/Serial_TangNano_RX")',f'(net "{n2}")')
    s=re.sub(r'(\(at [\-\d\.]+ [\-\d\.]+) 90\)',lambda mm: f'{mm.group(1)} {rot})' if rot else f'{mm.group(1)})',s)
    s=s.replace(f'(at {x} {y} {rot})',f'(at {x} {y} {rot})') 
    return '\t'+s+'\n'
new =from_mod('Package_TO_SOT_SMD','SOT-23','Q1','AO3400A',148,33.274,180,{'1':'Net-(Q1-G)','2':'GND','3':'/BUZ_DRV'},'N-MOSFET buzzer driver')
new+=from_mod('Diode_SMD','D_SOD-123','D1','1N4148W',144.5,29.5,0,{'1':'/+3v3','2':'/BUZ_DRV'},'Flyback diode')
new+=from_r10('R18','100',152.0875,37.5,90,'/Alarm_Buzzer','Net-(Q1-G)','Gate resistor')
new+=from_r10('R19','100k',153,34.224,0,'Net-(Q1-G)','GND','Gate pull-down')
# 6. tracks & vias
def seg(x1,y1,x2,y2,net,w=0.25): return f'\t(segment\n\t\t(start {x1} {y1})\n\t\t(end {x2} {y2})\n\t\t(width {w})\n\t\t(layer "F.Cu")\n\t\t(net "{net}")\n\t\t(uuid "{U()}")\n\t)\n'
def via(x,y,net): return f'\t(via\n\t\t(at {x} {y})\n\t\t(size 0.6)\n\t\t(drill 0.3)\n\t\t(layers "F.Cu" "B.Cu")\n\t\t(net "{net}")\n\t\t(uuid "{U()}")\n\t)\n'
new+=seg(122.682,41.92,152.0875,41.92,'/Alarm_Buzzer')+seg(152.0875,41.92,152.0875,38.4125,'/Alarm_Buzzer')
new+=seg(148.9375,34.224,152.0875,34.224,'Net-(Q1-G)')+seg(152.0875,34.224,152.0875,36.5875,'Net-(Q1-G)')
new+=seg(148.9375,32.324,150.6,32.324,'GND',0.4)+via(150.6,32.324,'GND')
new+=seg(153.9125,34.224,155.4,34.224,'GND',0.4)+via(155.4,34.224,'GND')
new+=seg(138.928,33.274,147.0625,33.274,'/BUZ_DRV',0.5)+seg(146.15,29.5,146.15,33.274,'/BUZ_DRV',0.4)
new+=seg(142.85,29.5,142.85,27.6,'/+3v3',0.4)+via(142.85,27.6,'/+3v3')
k=t.find('\n\t(segment'); assert k>0
t=t[:k+1]+new+t[k+1:]
open(dst,'w',encoding='utf8',newline='\n').write(t); print('wrote',dst)
