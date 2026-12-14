import sys, sexp
STOCK='C:/Program Files/KiCad/10.0/share/kicad/symbols'
for lid in sys.argv[1:]:
    lib,name=lid.split(':')
    t=sexp.parse(open(STOCK+'/'+lib+'.kicad_sym',encoding='utf-8').read())[0]
    syms={s[1]:s for s in sexp.find(t,'symbol')}
    s=syms[name]
    ext=sexp.find1(s,'extends')
    if ext: print(lid,'extends',ext[1]); s=syms[ext[1]]
    fp=[p[2] for p in sexp.find(syms[name],'property') if p[1]=='Footprint']
    print('==',lid,fp)
    out=[]
    for sub in sexp.find(s,'symbol'):
        for p in sexp.find(sub,'pin'):
            out.append((str(sexp.find1(p,'number')[1]),str(sexp.find1(p,'name')[1]),p[1]))
    out.sort(key=lambda x:(len(x[0]),x[0]))
    print(' '.join('%s:%s(%s)'%(a,b,c[:3]) for a,b,c in out))
