import re, uuid, sys
U=lambda: str(uuid.uuid4())
ROOT='3dcdd869-cfda-463a-9059-b42d27545924'
LIB=r'C:/Program Files/KiCad/10.0/share/kicad/symbols'
LCSC={'R7':'C17477','R8':'C17477','R9':'C17477','R12':'C17477','R13':'C17477','R14':'C17477','R15':'C17477','R16':'C17477','R17':'C17477',
 'R10':'C17513','R11':'C17513','C3':'C49678','RN1':'C872348','RN2':'C872348','RN3':'C872348','U4':'C130026',
 'J14':'C2915641','J15':'C2915641','J16':'C2915641','J8':'C2915639','BZ1':'C96222','J11':'C2718488','J5':'C40877',
 'J9':'C2937625','J10':'C2937625','J4':'C492407','J1':'C2915641','J7':'C2915641'}  # J1 = shared D6T sheet symbol (J1/J2/J3/J6)

def blk(t,i):
    d=0;j=i
    while True:
        c=t[j]
        if c=='(': d+=1
        elif c==')':
            d-=1
            if d==0: return j+1
        j+=1

def to_global(t):
    def rep(m):
        x,y,a=m.group(1),m.group(2),m.group(3); just=m.group(4).split()[0]
        return (f'(global_label "+5v"\n\t\t(shape passive)\n\t\t(at {x} {y} {a})\n\t\t(fields_autoplaced yes)\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n\t\t\t(justify {just})\n\t\t)\n\t\t(uuid "{m.group(5)}")\n'
                f'\t\t(property "Intersheetrefs" "${{INTERSHEET_REFS}}"\n\t\t\t(at {x} {y} 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t\t(justify {just})\n\t\t\t\t(hide yes)\n\t\t\t)\n\t\t)\n\t)')
    t,n=re.subn(r'\(label "\+5v"\s*\(at ([\d\.\-]+) ([\d\.\-]+) ([\d\.\-]+)\)\s*\(effects\s*\(font\s*\(size 1\.27 1\.27\)\s*\)\s*\(justify ([^)]*)\)\s*\)\s*\(uuid "([^"]*)"\)\s*\)',rep,t)
    return t,n

def prop(name,val,x,y,a=0,hide=True,just=None):
    h='\t\t\t(hide yes)\n' if hide else ''
    j=f'\t\t\t\t(justify {just})\n' if just else ''
    return (f'\t\t(property "{name}" "{val}"\n\t\t\t(at {x} {y} {a})\n{h}\t\t\t(show_name no)\n\t\t\t(do_not_autoplace no)\n'
            f'\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n{j}\t\t\t)\n\t\t)\n')

def add_lcsc(t):
    out=[];pos=0;n=0
    for m in re.finditer(r"\n\t\(symbol\n\t\t\((?:lib_name|lib_id)",t):
        i=m.start()+1; j=blk(t,i); s=t[i:j]
        ref=re.search(r'\(property "Reference" "([^"]*)"',s).group(1)
        s=s.replace('(property "LCSC Part"','(property "LCSC"')
        if ref in LCSC and '(property "LCSC"' not in s:
            at=re.search(r'\n\t\t\(at ([\d\.\-]+) ([\d\.\-]+)',s)
            k=s.find('\n\t\t(pin ')
            if k<0: k=s.find('\n\t\t(instances')
            s=s[:k+1]+prop('LCSC',LCSC[ref],at.group(1),at.group(2))+s[k+1:]; n+=1
        elif ref in LCSC:
            s=re.sub(r'(\(property "LCSC" ")[^"]*"',lambda mm: mm.group(1)+LCSC[ref]+'"',s); n+=1
        out.append(t[pos:i]); out.append(s); pos=j
    out.append(t[pos:]); return ''.join(out),n

def libsym(lib,name):
    t=open(f'{LIB}/{lib}.kicad_sym',encoding='utf8').read()
    i=t.find(f'\n\t(symbol "{name}"')+1; s=t[i:blk(t,i)]
    s=s.replace(f'(symbol "{name}"',f'(symbol "{lib}:{name}"',1)
    return '\t'+s.replace('\n','\n\t')

def sym(lib_id,ref,val,fp,x,y,rot,pins,desc,lcsc,refxy,valxy,just='left',ds=''):
    p=''.join(f'\t\t(pin "{n}"\n\t\t\t(uuid "{U()}")\n\t\t)\n' for n in pins)
    return (f'\t(symbol\n\t\t(lib_id "{lib_id}")\n\t\t(at {x} {y} {rot})\n\t\t(unit 1)\n\t\t(body_style 1)\n\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n\t\t(in_pos_files yes)\n\t\t(dnp no)\n\t\t(uuid "{U()}")\n'
        +prop('Reference',ref,*refxy,hide=False,just=just)+prop('Value',val,*valxy,hide=False,just=just)
        +prop('Footprint',fp,x,y)+prop('Datasheet',ds,x,y)+prop('Description',desc,x,y)+prop('LCSC',lcsc,x,y)
        +p+f'\t\t(instances\n\t\t\t(project "HVPulseControlBoard"\n\t\t\t\t(path "/{ROOT}"\n\t\t\t\t\t(reference "{ref}")\n\t\t\t\t\t(unit 1)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n\t)\n')

def wire(a,b,c,d): return f'\t(wire\n\t\t(pts\n\t\t\t(xy {a} {b}) (xy {c} {d})\n\t\t)\n\t\t(stroke\n\t\t\t(width 0)\n\t\t\t(type default)\n\t\t)\n\t\t(uuid "{U()}")\n\t)\n'
def label(n,x,y,a,just): return f'\t(label "{n}"\n\t\t(at {x} {y} {a})\n\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n\t\t\t(justify {just})\n\t\t)\n\t\t(uuid "{U()}")\n\t)\n'
def junction(x,y): return f'\t(junction\n\t\t(at {x} {y})\n\t\t(diameter 0)\n\t\t(color 0 0 0 0)\n\t\t(uuid "{U()}")\n\t)\n'
_pwr=[30]
def gnd(x,y):
    _pwr[0]+=1; r=f'#PWR0{_pwr[0]}'
    return (f'\t(symbol\n\t\t(lib_id "power:GND")\n\t\t(at {x} {y} 0)\n\t\t(unit 1)\n\t\t(body_style 1)\n\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n\t\t(in_pos_files yes)\n\t\t(dnp no)\n\t\t(uuid "{U()}")\n'
        +prop('Reference',r,x,y+6.35)+prop('Value','GND',x,y+3.81,hide=False)+prop('Footprint','',x,y)+prop('Datasheet','',x,y)+prop('Description','Power symbol creates a global label with name "GND" , ground',x,y)
        +f'\t\t(pin "1"\n\t\t\t(uuid "{U()}")\n\t\t)\n\t\t(instances\n\t\t\t(project "HVPulseControlBoard"\n\t\t\t\t(path "/{ROOT}"\n\t\t\t\t\t(reference "{r}")\n\t\t\t\t\t(unit 1)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n\t)\n')

# ---- sub-sheets
for f in ['AS7343.kicad_sch','D6T_Module.kicad_sch']:
    t=open(f,encoding='utf8').read(); t,n=to_global(t); t,m=add_lcsc(t)
    open(f,'w',encoding='utf8',newline='\n').write(t); print(f,'global labels',n,'lcsc',m)

# ---- root
f='HVPulseControlBoard.kicad_sch'; t=open(f,encoding='utf8').read()
assert '"#PWR031"' not in t and '"Q1"' not in t
t,n=to_global(t); print('root global labels',n)
t,m=add_lcsc(t); print('root lcsc',m)
t=t.replace('(property "LCSC Part"','(property "LCSC"')
# BZ1 pin1 label Alarm_Buzzer -> +3v3
old='(label "Alarm_Buzzer"\n\t\t(at 96.52 128.27 180)'; assert old in t
t=t.replace(old,'(label "+3v3"\n\t\t(at 96.52 128.27 180)')
# remove GND symbol #PWR019 at BZ1 pin2, put BUZ_DRV label at wire end
i=t.find('(property "Reference" "#PWR019"'); j=t.rfind('\n\t(symbol\n',0,i)+1; k=blk(t,j)
assert '(at 88.9 133.35 0)' in t[j:k]; t=t[:j]+t[k:].lstrip('\n')
new=label('BUZ_DRV',88.9,133.35,180,'right bottom')
# buzzer driver
new+=sym('Transistor_FET:Q_NMOS_GSD','Q1','AO3400A','Package_TO_SOT_SMD:SOT-23',68.58,139.7,0,['1','2','3'],
         'N-MOSFET 30V 5.7A SOT-23, buzzer low-side switch','C20917',(73.66,138.43),(73.66,140.97),ds='http://www.aosmd.com/pdfs/datasheet/AO3400A.pdf')
new+=sym('Device:R_Small_US','R18','100','Resistor_SMD:R_0805_2012Metric',58.42,139.7,90,['1','2'],'Gate resistor','C17408',(58.42,135.89,0),(58.42,137.16,0),just=None)
new+=sym('Device:R_Small_US','R19','100k','Resistor_SMD:R_0805_2012Metric',62.23,142.24,0,['1','2'],'Gate pull-down','C149504',(52.07,142.24),(52.07,144.78))
new+=sym('Device:D_Small','D1','1N4148W','Diode_SMD:D_SOD-123',76.2,129.54,270,['1','2'],'Flyback diode across buzzer','C81598',(78.74,128.27),(78.74,130.81))
new+=wire(60.96,139.7,62.23,139.7)+wire(62.23,139.7,63.5,139.7)+junction(62.23,139.7)
new+=wire(71.12,134.62,71.12,132.08)+wire(71.12,132.08,76.2,132.08)
new+=label('Alarm_Buzzer',55.88,139.7,180,'right bottom')+label('BUZ_DRV',71.12,132.08,180,'right bottom')+label('+3v3',76.2,127.0,90,'left bottom')
new+=gnd(62.23,144.78)+gnd(71.12,144.78)
k=t.rfind('\n\t(sheet_instances'); assert k>0
t=t[:k+1]+new+t[k+1:]
# lib symbols
k=t.find('\n\t(lib_symbols\n')+len('\n\t(lib_symbols\n'); add=''
for lib,name in [('Transistor_FET','Q_NMOS_GSD'),('Device','D_Small')]:
    if f'(symbol "{lib}:{name}"' not in t: add+=libsym(lib,name)+'\n'
t=t[:k]+add+t[k:]
open(f,'w',encoding='utf8',newline='\n').write(t); print('root written')
