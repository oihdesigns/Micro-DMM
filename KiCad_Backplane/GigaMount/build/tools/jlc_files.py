import csv,re,sys
sys.path.insert(0,'build/tools'); from pcbq import blocks
t=open('HVPulseControlBoard.kicad_pcb',encoding='utf8').read()
lcsc={}
for a,b,s in blocks(t,'footprint '):
    r=re.search(r'\(property "Reference" "([^"]*)"',s).group(1); m=re.search(r'\(property "LCSC" "([^"]*)"',s)
    lcsc[r]=m.group(1) if m else ''
ROT=[(r'^SOT-23',180),(r'^R_Array_Convex_',270)]   # KiCad stock -> JLC/EasyEDA orientation
rows=list(csv.DictReader(open('build/pos.csv',encoding='utf8')))
cpl=[];bom={}
for r in rows:
    corr=next((c for p,c in ROT if re.search(p,r['Package'])),0)
    rot=(float(r['Rot'])+corr)%360
    cpl.append([r['Ref'],f"{float(r['PosX']):.4f}mm",f"{float(r['PosY']):.4f}mm",'Top',f"{rot:g}"])
    assert lcsc[r['Ref']], r['Ref']
    k=(r['Val'],r['Package'],lcsc[r['Ref']]); bom.setdefault(k,[]).append(r['Ref'])
nat=lambda s:[int(x) if x.isdigit() else x for x in re.split(r'(\d+)',s)]
with open('production/HVPulseControlBoard_CPL_JLC.csv','w',newline='',encoding='utf8') as f:
    w=csv.writer(f); w.writerow(['Designator','Mid X','Mid Y','Layer','Rotation']); w.writerows(sorted(cpl,key=lambda x:nat(x[0])))
with open('production/HVPulseControlBoard_BOM_JLC.csv','w',newline='',encoding='utf8') as f:
    w=csv.writer(f); w.writerow(['Comment','Designator','Footprint','LCSC Part #','Quantity'])
    for (v,p,l),refs in sorted(bom.items(),key=lambda kv:nat(kv[1][0])): w.writerow([v,','.join(sorted(refs,key=nat)),p,l,len(refs)])
print(open('production/HVPulseControlBoard_BOM_JLC.csv').read()); print(open('production/HVPulseControlBoard_CPL_JLC.csv').read())
