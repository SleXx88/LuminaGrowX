# Zeichnet docs/img/aufbau.svg (Sensoren, Steuerung, Aktoren, Netzwerk). Pins wie in include/lumina_config.h:
#   python tools/docs_aufbau_svg.py docs/img/aufbau.svg
import sys
from xml.sax.saxutils import escape as e
W,H=1000,740
ACC='#1e9a52'; TXT='#13201a'; MUT='#55685f'; LINE='#c9d6cd'; CARD='#ffffff'; BG='#f3f6f4'; SOFT='#e8f4ec'; INFO='#2563eb'
F='font-family="system-ui,-apple-system,Segoe UI,Roboto,Helvetica Neue,Arial,sans-serif"'
M='font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace"'
o=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" aria-label="Aufbau der LisaPro: Sensoren, Steuerung, Aktoren und Netzwerk">',
   f'<rect width="{W}" height="{H}" rx="20" fill="{BG}"/>']
def box(x,y,w,h,title,sub,pin,anchor):
    o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{CARD}" stroke="{LINE}"/>')
    o.append(f'<text x="{x+14}" y="{y+23}" {F} font-size="15" font-weight="600" fill="{TXT}">{e(title)}</text>')
    o.append(f'<text x="{x+14}" y="{y+42}" {F} font-size="12.5" fill="{MUT}">{e(sub)}</text>')
    if pin: o.append(f'<text x="{x+w-12}" y="{y+23}" {M} font-size="11.5" fill="{ACC}" text-anchor="end">{e(pin)}</text>')
def head(x,y,t,anchor='start'):
    o.append(f'<text x="{x}" y="{y}" {F} font-size="13" font-weight="700" letter-spacing="1" fill="{MUT}" text-anchor="{anchor}">{e(t.upper())}</text>')
ins=[('SHT41 innen','Temperatur und Luftfeuchte in der Box','GPIO 8/9'),
     ('SHT41 außen','Raumluft vor dem Zuluft-Einlass','GPIO 21/47'),
     ('VL53L0X','Abstand LED zur Pflanzenspitze','GPIO 14'),
     ('DS3231','Echtzeituhr, läuft ohne WLAN weiter','GPIO 21/47'),
     ('Türschalter','Tür offen oder zu','GPIO 5'),
     ('Schwimmerschalter','Wasserstand im Tank','GPIO 40'),
     ('Lüfter-Tacho','Drehzahl beider Abluftlüfter','GPIO 15/16'),
     ('Taster','Hotspot und Werksreset','GPIO 6')]
outs=[('LED-Treiber','0–10 V über DAC GP8211','GPIO 8/9'),
      ('Schrittmotor','TMC2209, fährt die LED hoch und runter','GPIO 10–13'),
      ('Abluftlüfter 1 und 2','4-Pin-PWM, 25 kHz','GPIO 2, 7'),
      ('Umluftlüfter an der LED','An/Aus, mit LC-Filter regelbar','GPIO 1'),
      ('Luftpumpe','Sauerstoff für das Wasser','GPIO 41'),
      ('Vernebler','optional, erhöht die Feuchte','GPIO 4'),
      ('Status-LED','WS2812B auf der Platine','GPIO 48')]
LX,RX,BW,BH,ST,Y0=24,676,300,54,64,62
head(LX,44,'Sensoren und Eingänge'); head(RX+BW,44,'Aktoren','end')
for i,(t,s,p) in enumerate(ins): box(LX,Y0+i*ST,BW,BH,t,s,p,'l')
for i,(t,s,p) in enumerate(outs): box(RX,Y0+i*ST,BW,BH,t,s,p,'r')
# Steuerung
CX,CY,CW,CH=380,170,240,300
bx=LX+BW+28; rx=RX-28
o.append(f'<path d="M{bx} {Y0+BH/2} V{Y0+7*ST+BH/2}" stroke="{LINE}" stroke-width="2" fill="none"/>')
for i in range(len(ins)): o.append(f'<path d="M{LX+BW} {Y0+i*ST+BH/2} H{bx}" stroke="{LINE}" stroke-width="2"/>')
o.append(f'<path d="M{rx} {Y0+BH/2} V{Y0+6*ST+BH/2}" stroke="{LINE}" stroke-width="2" fill="none"/>')
for i in range(len(outs)): o.append(f'<path d="M{rx} {Y0+i*ST+BH/2} H{RX}" stroke="{LINE}" stroke-width="2"/>')
o.append(f'<path d="M{bx} {CY+CH/2} H{CX}" stroke="{ACC}" stroke-width="2.5" marker-end="url(#a)"/>')
o.append(f'<path d="M{CX+CW} {CY+CH/2} H{rx}" stroke="{ACC}" stroke-width="2.5" marker-end="url(#a)"/>')
o.insert(2,f'<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="{ACC}"/></marker></defs>')
o.append(f'<rect x="{CX}" y="{CY}" width="{CW}" height="{CH}" rx="16" fill="{SOFT}" stroke="{ACC}" stroke-width="2"/>')
o.append(f'<text x="{CX+CW/2}" y="{CY+36}" {F} font-size="20" font-weight="700" fill="{TXT}" text-anchor="middle">ESP32-S3</text>')
o.append(f'<text x="{CX+CW/2}" y="{CY+57}" {F} font-size="12.5" fill="{MUT}" text-anchor="middle">16 MB Flash · 8 MB PSRAM</text>')
for i,t in enumerate(['VPD- und Abluftregelung','Licht nach Phase und Tag','Abstand LED zur Pflanze','Pflanzenhöhe und Blüte','Trocknung nach der Ernte','Grow-Log und Diagnose']):
    y=CY+96+i*30
    o.append(f'<circle cx="{CX+26}" cy="{y-5}" r="3.5" fill="{ACC}"/>')
    o.append(f'<text x="{CX+40}" y="{y}" {F} font-size="14" fill="{TXT}">{e(t)}</text>')
# Netzwerk
NY=640; nets=[('Browser','Weboberfläche, auch als Hotspot'),('Home Assistant','MQTT mit Auto-Discovery'),('GitHub','Online-Updates aus den Releases'),('WhatsApp','Hinweise über CallMeBot')]
NW=222; gap=(W-48-4*NW)/3
o.append(f'<path d="M{CX+CW/2} {CY+CH} V{NY-28}" stroke="{INFO}" stroke-width="2.5"/>')
x0=24+NW/2; x3=24+3*(NW+gap)+NW/2
o.append(f'<path d="M{x0} {NY-28} H{x3}" stroke="{INFO}" stroke-width="2.5" fill="none"/>')
o.append(f'<rect x="{CX+CW/2-36}" y="{NY-42}" width="72" height="26" rx="13" fill="{INFO}"/>')
o.append(f'<text x="{CX+CW/2}" y="{NY-24}" {F} font-size="13" font-weight="700" fill="#fff" text-anchor="middle">WLAN</text>')
for i,(t,s) in enumerate(nets):
    x=24+i*(NW+gap)
    o.append(f'<path d="M{x+NW/2} {NY-28} V{NY}" stroke="{INFO}" stroke-width="2.5"/>')
    o.append(f'<rect x="{x}" y="{NY}" width="{NW}" height="{BH+6}" rx="10" fill="{CARD}" stroke="{LINE}"/>')
    o.append(f'<text x="{x+NW/2}" y="{NY+25}" {F} font-size="15" font-weight="600" fill="{TXT}" text-anchor="middle">{e(t)}</text>')
    o.append(f'<text x="{x+NW/2}" y="{NY+45}" {F} font-size="12.5" fill="{MUT}" text-anchor="middle">{e(s)}</text>')
o.append('</svg>')
open(sys.argv[1],'w',encoding='utf-8').write('\n'.join(o))
