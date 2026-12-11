# Hardware

Die LisaPro ist ein schmaler Schrank mit einer höhenverstellbaren LED-Platte, zwei Abluftlüftern oben und einem passiven Lufteinlass unten. Gesteuert wird alles von einem ESP32-S3 auf einer eigenen Platine.

![Aufbau: Sensoren, Steuerung, Aktoren und Netzwerk](img/aufbau.svg)

## Die Box

<img src="img/growbox_light.svg" alt="Schnitt durch die Growbox" width="360" align="right">

- **Gehäuse:** 80 oder 100 cm hoch, innen 760 bzw. 960 mm. Die Größe wählt man im Einrichtungsassistenten.
- **LED:** Die LED-Platte hängt an einer Spindel und fährt mit einem Schrittmotor bis etwa 440 mm nach unten. In der obersten Stellung liegt ihre Unterkante 35 mm unter der Decke.
- **Abluft:** Oben sitzen zwei 4-Pin-PWM-Lüfter. Sie saugen die Luft nach draußen und laufen abwechselnd oder gemeinsam.
- **Zuluft:** Frische Luft strömt passiv durch eine Öffnung unten nach.
- **Umluft:** Ein Lüfter an der LED bewegt die Luft an den Blättern.
- **Sensoren:** Ein Klimasensor misst in der Box, ein zweiter die Raumluft draußen. Der Abstandssensor sitzt unter der LED.
- **Topf:** Voreingestellt ist ein Kratky-Topf mit 230 mm Höhe. Andere Töpfe trägt man unter *Grow › Pflanze & Topf* ein.

<br clear="right">

## Sensoren

| Bauteil | Aufgabe | Anschluss | I2C-Adresse |
|---|---|---|---|
| SHT41 innen | Temperatur und Luftfeuchte in der Box | I2C-Bus 1 (GPIO 8/9) | 0x44 |
| SHT41 außen | Temperatur und Luftfeuchte der Raumluft | I2C-Bus 2 (GPIO 21/47) | 0x44 |
| VL53L0X | Abstand LED zur Pflanzenspitze, 50–250 mm | I2C-Bus 2, XSHUT an GPIO 14 | 0x29 |
| DS3231 | Echtzeituhr mit Batterie | I2C-Bus 2 | 0x68 |
| Türschalter | Tür offen oder geschlossen | GPIO 5 | – |
| Schwimmerschalter | Wasserstand im Tank | GPIO 40 | – |
| Lüfter-Tacho | Drehzahl der beiden Abluftlüfter | GPIO 15, 16 | – |

Der Abstandssensor ist nur eingeschaltet, wenn die Box misst, sonst schläft er über die XSHUT-Leitung. Die beiden SHT41 haben dieselbe feste Adresse und hängen deshalb an getrennten Bussen.

## Aktoren

| Bauteil | Aufgabe | Anschluss |
|---|---|---|
| LED-Treiber | Dimmung über 0–10 V aus dem DAC GP8211 (I2C 0x58) | I2C-Bus 1 |
| Schrittmotor mit TMC2209 | Höhe der LED | STEP 12, DIR 11, EN 10, DIAG 13, UART 17/18 |
| Abluftlüfter 1 und 2 | Abluft, PWM mit 25 kHz | GPIO 2 und 7 |
| Umluftlüfter | Luftbewegung an der LED | GPIO 1 |
| Luftpumpe | Sauerstoff für die Nährlösung | GPIO 41 |
| Vernebler | erhöht die Feuchte, optional | GPIO 4 |
| Status-LED | WS2812B auf der Platine | GPIO 48 |

Der Umluftlüfter hängt an einem MOSFET. Ohne das LC-Filter-Addon kann er nur an oder aus sein. Mit dem Filter wird die Spannung geglättet und der Lüfter lässt sich stufenlos regeln.

Die komplette Pinbelegung steht in [GPIO_Belegung.md](GPIO_Belegung.md).

## Steuerung

- ESP32-S3 mit 16 MB Flash und 8 MB PSRAM
- Speicheraufteilung: zwei Firmware-Bereiche mit je 2 MB, damit Updates über WLAN möglich sind, und rund 11,9 MB Dateisystem für Weboberfläche und Logs
- Einstellungen liegen im NVS-Speicher und überstehen Updates
- Ein Taster an GPIO 6 öffnet beim Einschalten den Hotspot, wenn man ihn 5 Sekunden hält. Nach 10 Sekunden setzt er die Box auf Werkseinstellungen zurück.

## Erster Start

Nach dem ersten Einschalten öffnet die Box einen offenen Hotspot namens `LisaPro-Setup-XXXX`. Die letzten vier Zeichen stammen aus der MAC-Adresse. Verbindet man sich mit dem Hotspot, erreicht man die Box unter `http://192.168.4.1`. Dort führt ein Assistent durch die Einrichtung:

1. Gehäusegröße und Gerätename
2. Uhrzeit
3. Test aller drei Lüfter
4. LED
5. Abstandssensor kalibrieren
6. Referenz- und Testfahrt der LED
7. Tür und Wasserstand
8. Luftpumpe und Vernebler
9. WLAN, auf Wunsch auch überspringen

Danach startet die Box neu und verbindet sich mit dem WLAN. Der Hotspot schließt sich 10 Sekunden nach der Verbindung. Im Heimnetz ist die Box unter ihrer IP-Adresse und unter `http://lisapro-xxxx.local` erreichbar. Ein Passwort gibt es bewusst nicht, die Box soll im eigenen Netz frei erreichbar sein.

Ohne WLAN regelt die Box genauso. Es fehlen dann nur Online-Updates, die Internetzeit und Home Assistant.
