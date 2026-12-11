# Home Assistant

Die LisaPro meldet sich per MQTT bei Home Assistant an und legt ihre Sensoren dort selbst an (MQTT-Discovery). Man muss nichts von Hand konfigurieren.

## Einrichten

1. In Home Assistant einen MQTT-Broker betreiben, zum Beispiel das Add-on *Mosquitto*, und die MQTT-Integration hinzufügen.
2. In der Weboberfläche der Box unter *Einstellungen › Home Assistant* MQTT einschalten und Server, Port (meist 1883), Benutzer und Passwort eintragen.
3. Nach wenigen Sekunden erscheint die Box unter ihrem Gerätenamen als Gerät vom Modell **LuminaGrowX**.

Die Box sendet ihren Zustand alle 2 Sekunden als JSON an `lumina/<ID>/state`. Ob sie online ist, steht in `lumina/<ID>/status`. Die ID wird aus der Chipnummer gebildet und ändert sich nicht.

## Was in Home Assistant ankommt

### Klima

| Entität | Bedeutung |
|---|---|
| Temperatur, Luftfeuchtigkeit | Klima in der Box |
| Leaf VPD | VPD am Blatt, nach diesem Wert regelt die Box |
| Air VPD | VPD aus der Lufttemperatur, zum Vergleich |
| Blatttemperatur, Blatt-Offset | geschätzte Blatttemperatur und Unterschied zur Luft |
| Taupunkt | Taupunkt in der Box |
| Temp Außen, RH Außen | Raumluft |

### Licht und Lüfter

| Entität | Bedeutung |
|---|---|
| Licht, LED Beleuchtung | aktuelle LED-Leistung und ob sie an ist |
| LED Tagessoll (Ablauf) | Leistung laut Standard-Ablauf für heute |
| LED Tagessoll (angepasst) | Tagessoll mit LED-Anpassung und Legal-Mode |
| **LED-Anpassung** | einstellbar von −30 bis +10 % |
| Abluftlüfter 1 und 2 | Leistung in % und Drehzahl |
| Umluftlüfter | Leistung in % |
| Pumpe (Luft), Vernebler | an oder aus |

### Pflanze und LED-Höhe

| Entität | Bedeutung |
|---|---|
| Wuchshöhe | Pflanzenhöhe ohne Tagesschwankung. Steigt mit dem Wachstum und sinkt nur nach einem Rückschnitt. Am besten für Verlaufsdiagramme. |
| Pflanzenhöhe | geglättete Höhe, folgt auch der Tagesschwankung |
| Pflanzenhöhe (Roh) | letzter Messwert ohne Filter, Diagnose |
| Abstand | Abstand LED zur Pflanze |
| Lampen Höhe | Position der LED |
| Motor fährt, Referenzfahrt, Motor bestromt, Motor UART OK | Zustand des Schrittmotors |

### Grow und Trocknung

| Entität | Bedeutung |
|---|---|
| Phase, Tag, Gesamttage, Sorte | Stand des Grows |
| Tür, Wasserstand niedrig | Türschalter und Schwimmer |
| Trocknung aktiv, Trocknungstag, Trocknungszustand | Stand der Trocknung |
| Gleichgewichtsfeuchte (ERH), Trocknung bereit | Ergebnis des nächtlichen Feuchte-Checks |
| Trocknung Ziel-Feuchte, Nächster Frischluft-Puls, Trocknung aktiver Lüfter | Details der Trocknung |

### System

| Entität | Bedeutung |
|---|---|
| Firmware-Update | zeigt neue Versionen und installiert sie auf Knopfdruck |
| System Status, Modul: … | Zustand der Box und jedes Sensors |
| WLAN Signal, IP Adresse, Laufzeit, Chip Temperatur | Netzwerk und Gerät |
| Neustart-Grund, Diagnose-Ereignisse | für die Fehlersuche |

## Aus Home Assistant steuern

Zwei Dinge lassen sich aus Home Assistant heraus ändern:

- **LED-Anpassung:** Der Wert wird sofort übernommen, gespeichert und gilt auch in der Weboberfläche.
- **Firmware-Update:** Über die Update-Entität installiert die Box die neueste Version aus GitHub.

Alles andere stellt man in der Weboberfläche ein. Die Box führt Befehle aus Home Assistant erst in ihrer Hauptschleife aus, damit sie nicht mitten in eine Regelung oder Motorfahrt geraten.
