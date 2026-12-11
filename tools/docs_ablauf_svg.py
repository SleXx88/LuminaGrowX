# Zeichnet docs/img/ablauf.svg aus dem Standard-Ablauf neu, nach jeder Änderung an data/grow_ablauf.json:
#   python tools/docs_ablauf_svg.py data/grow_ablauf.json docs/img/ablauf.svg
import json,sys
ph=json.load(open(sys.argv[1],encoding='utf-8'))
W,H=1000,680; L,R=86,28; PW=W-L-R
ACC='#1e9a52'; TXT='#13201a'; MUT='#55685f'; GRID='#e3eae5'; BG='#ffffff'; PH=['#f4f8f5','#ffffff','#f4f8f5']
F='font-family="system-ui,-apple-system,Segoe UI,Roboto,Helvetica Neue,Arial,sans-serif"'
D0,D1=1,ph[-1]['dayEnd']
X=lambda d:L+(d-D0)/(D1-D0)*PW
def val(p,a,b,d):
    s,e=p['dayStart'],p['dayEnd']
    return p[a]+(p[b]-p[a])*((d-s)/(e-s) if e>s else 0)
def vpd(p,d):
    n=p.get('vpdRampDays',0)
    if n and 'vpdMinStart' in p:
        t=min(1,(d-p['dayStart'])/n)
        return p['vpdMinStart']+(p['vpdMin']-p['vpdMinStart'])*t, p['vpdMaxStart']+(p['vpdMax']-p['vpdMaxStart'])*t
    return p['vpdMin'],p['vpdMax']
names={'Seedling':'Keimling','Vegetative':'Wachstum','Flowering':'Blüte'}
o=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" aria-label="Standard-Ablauf: LED-Leistung, Abstand und VPD-Zielband über 90 Tage">',
   f'<rect width="{W}" height="{H}" rx="20" fill="{BG}"/>']
TOP=96
panels=[('LED-Leistung','%',0,100,[0,25,50,75,100],TOP+24,150),
        ('Abstand LED zur Pflanze','mm',0,150,[0,50,100,150],TOP+214,130),
        ('VPD-Zielband','kPa',0.2,1.6,[0.4,0.8,1.2,1.6],TOP+384,150)]
# Phasen-Hintergrund und Kopf
for i,p in enumerate(ph):
    x0,x1=X(p['dayStart']-(0 if i==0 else 0.5)),X(p['dayEnd']+(0 if i==len(ph)-1 else 0.5))
    o.append(f'<rect x="{x0:.1f}" y="{TOP-70}" width="{x1-x0:.1f}" height="{H-TOP+36}" fill="{PH[i]}"/>')
    narrow=x1-x0<120
    o.append(f'<text x="{(x0+x1)/2:.1f}" y="{TOP-44}" {F} font-size="{13 if narrow else 15}" font-weight="700" fill="{TXT}" text-anchor="middle">{names[p["phase"]]}</text>')
    sub=f'{p["dayStart"]}–{p["dayEnd"]} · {p["lightHours"]} h' if narrow else f'Tag {p["dayStart"]}–{p["dayEnd"]} · {p["lightHours"]} h Licht'
    o.append(f'<text x="{(x0+x1)/2:.1f}" y="{TOP-26}" {F} font-size="{11 if narrow else 12.5}" fill="{MUT}" text-anchor="middle">{sub}</text>')
def yv(v,lo,hi,y,h): return y+h-(v-lo)/(hi-lo)*h
for title,unit,lo,hi,ticks,y,h in panels:
    o.append(f'<text x="{L}" y="{y-8}" {F} font-size="13.5" font-weight="600" fill="{TXT}">{title} <tspan fill="{MUT}" font-weight="400">({unit})</tspan></text>')
    for t in ticks:
        yy=yv(t,lo,hi,y+10,h-10)
        o.append(f'<path d="M{L} {yy:.1f}H{W-R}" stroke="{GRID}"/>')
        o.append(f'<text x="{L-10}" y="{yy+4:.1f}" {F} font-size="12" fill="{MUT}" text-anchor="end">{str(t).replace(".",",")}</text>')
    y0=y+10; hh=h-10
    if unit=='kPa':
        up=[];dn=[]
        for p in ph:
            for d in range(p['dayStart'],p['dayEnd']+1):
                a,b=vpd(p,d); up.append((X(d),yv(b,lo,hi,y0,hh))); dn.append((X(d),yv(a,lo,hi,y0,hh)))
        # Sprünge zwischen Phasen sichtbar lassen: pro Phase eigene Fläche
        k=0
        for p in ph:
            n=p['dayEnd']-p['dayStart']+1
            u=up[k:k+n]; d_=dn[k:k+n]; k+=n
            pts=' '.join(f'{a:.1f},{b:.1f}' for a,b in u+d_[::-1])
            o.append(f'<polygon points="{pts}" fill="{ACC}" fill-opacity=".18" stroke="none"/>')
            o.append('<polyline points="'+' '.join(f'{a:.1f},{b:.1f}' for a,b in u)+f'" fill="none" stroke="{ACC}" stroke-width="2"/>')
            o.append('<polyline points="'+' '.join(f'{a:.1f},{b:.1f}' for a,b in d_)+f'" fill="none" stroke="{ACC}" stroke-width="2"/>')
        for p in ph:
            a,b=vpd(p,p['dayEnd']); xm=X((p['dayStart']+p['dayEnd'])/2)
            lab=f'{a:.2f}–{b:.2f}'.replace('.',',')
            o.append(f'<text x="{xm:.1f}" y="{yv(b,lo,hi,y0,hh)-8:.1f}" {F} font-size="12" fill="{TXT}" text-anchor="middle">{lab}</text>')
        fp=ph[-1]
        if fp.get('vpdRampDays'):
            xa,xb=X(fp['dayStart']),X(fp['dayStart']+fp['vpdRampDays'])
            o.append(f'<text x="{(xa+xb)/2:.1f}" y="{yv(lo+0.12,lo,hi,y0,hh):.1f}" {F} font-size="11.5" fill="{MUT}" text-anchor="middle">Rampe {fp["vpdRampDays"]} Tage</text>')
    else:
        a,b=('ledStart','ledEnd') if unit=='%' else ('distStart','distEnd')
        for p in ph:
            x0,x1=X(p['dayStart']),X(p['dayEnd'])
            v0,v1=p[a],p[b]
            o.append(f'<path d="M{x0:.1f} {yv(v0,lo,hi,y0,hh):.1f}L{x1:.1f} {yv(v1,lo,hi,y0,hh):.1f}" stroke="{ACC}" stroke-width="2.5" stroke-linecap="round"/>')
            o.append(f'<circle cx="{x1:.1f}" cy="{yv(v1,lo,hi,y0,hh):.1f}" r="4" fill="{ACC}" stroke="{BG}" stroke-width="2"/>')
            o.append(f'<text x="{x1-6:.1f}" y="{yv(v1,lo,hi,y0,hh)-10:.1f}" {F} font-size="12" fill="{TXT}" text-anchor="end">{v1:g}{" %" if unit=="%" else " mm"}</text>')
# Tagesachse
ay=H-34
for d in [1,7,24,30,45,60,75,90]:
    o.append(f'<text x="{X(d):.1f}" y="{ay+18}" {F} font-size="12" fill="{MUT}" text-anchor="middle">{d}</text>')
o.append(f'<text x="{W-R}" y="{ay-2}" {F} font-size="12" fill="{MUT}" text-anchor="end">Grow-Tag</text>')
o.append('</svg>')
open(sys.argv[2],'w',encoding='utf-8').write('\n'.join(o))
