# LuminaGrowX

Firmware und Weboberfläche für die **LisaPro**, eine kleine automatische Growbox. Ein ESP32-S3 steuert Licht, Abluft, Umluft und die Höhe der LED und führt eine Pflanze vom Keimling bis zur Ernte. Danach trocknet die Box die Ernte auch.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/img/growbox_dark.svg">
    <img src="docs/img/growbox_light.svg" alt="Die LisaPro im Schnitt: zwei Abluftlüfter oben, die LED mit Umluftlüfter an der Spindel, darunter die Pflanze im Topf und der Zuluft-Einlass" width="380">
  </picture>
</p>

Die Abbildung ist die Growbox-Ansicht aus der Weboberfläche. Dort bewegt sie sich mit: Die LED fährt, die Lüfter drehen, und Temperatur, Feuchte und Abstand stehen live daneben.

## Was die Box macht

- **Grow-Ablauf:** Drei Phasen, Keimling, Wachstum und Blüte. Jede hat ihre eigene Lichtdauer, Lichtstärke, ihren LED-Abstand und ihr Klimaziel. Die LED wird von Tag zu Tag etwas heller. Wer mehr Kontrolle will, stellt im Profi-Modus alles selbst ein.
- **Klima:** Die Box regelt auf den VPD am Blatt, nicht nur auf die Luftfeuchte. Die Abluft läuft nur so viel wie nötig und darf auch ganz stehen. Feuchte-Grenzen und ein Mindestabstand zum Taupunkt schützen vor Schimmel.
- **LED-Abstand:** Ein Abstandssensor misst die Pflanzenspitze, ein Schrittmotor fährt die LED nach. Näher als 50 mm kommt sie der Pflanze nie.
- **Blüte nach Höhe:** Erreicht die Pflanze 13 cm (Indica) bzw. 10 cm (Sativa), stellt die Box von selbst auf Blüte um.
- **Trocknung:** Nach der Ernte trocknet die Box langsam im Dunkeln. Jede Nacht prüft sie, ob die Blüten fertig sind.
- **Weboberfläche:** Läuft im Browser auf Handy und PC, hell und dunkel, und funktioniert auch ohne Internet über den Hotspot der Box.
- **Home Assistant:** Über 60 Sensoren kommen per MQTT automatisch in Home Assistant an.
- **Updates:** Neue Versionen holt sich die Box selbst von GitHub.

Wie das alles im Einzelnen funktioniert, steht in [docs/Funktionen.md](docs/Funktionen.md).

## Weboberfläche

<p>
  <img src="docs/img/ui_uebersicht.png" alt="Übersicht mit Grow-Stand, Growbox-Ansicht und Klima" width="68%">
  &nbsp;
  <img src="docs/img/ui_mobil.png" alt="Übersicht auf dem Handy" width="26%">
</p>

| Seite | Inhalt |
|---|---|
| Übersicht | Grow-Stand, Growbox-Ansicht, Klima, VPD-Diagramm, Klimaverlauf über 24 Stunden oder 7 Tage, Start und Stopp von Grow und Trocknung |
| Grow | Pflanze und Topf, Licht und Phasen, Tür-Aktionen, Silent-Modus, Trocknung |
| Einstellungen | WLAN, Home Assistant, WhatsApp-Benachrichtigung, Uhrzeit, Hardware und Kalibrierung, Logs, Wartung |
| System | Firmware, Sensoren, Speicher, Netzwerk |
| Update | Online-Update oder Paket hochladen |

<img src="docs/img/ui_grow.png" alt="Seite Grow mit Pflanze, Topf und Standard-Ablauf" width="68%">

## Der Standard-Ablauf

![LED, Abstand und VPD-Ziel über 90 Tage](docs/img/ablauf.svg)

In der Blüte steigt das VPD-Ziel in den ersten 14 Tagen langsam an. So ändert sich das Klima beim Phasenwechsel nicht schlagartig. Die Werte stehen in [`data/grow_ablauf.json`](data/grow_ablauf.json).

## Hardware

![Sensoren, Steuerung, Aktoren und Netzwerk](docs/img/aufbau.svg)

| | |
|---|---|
| Steuerung | ESP32-S3, 16 MB Flash, 8 MB PSRAM |
| Klima | 2 × SHT41, innen und außen |
| Abstand | VL53L0X, 50–250 mm |
| Uhr | DS3231 mit Batterie |
| LED | Dimmung 0–10 V über DAC GP8211, Höhe per Schrittmotor mit TMC2209 |
| Lüfter | 2 × Abluft mit PWM und Drehzahl, 1 × Umluft an der LED |
| Zubehör | Luftpumpe, Vernebler (optional), Türschalter, Schwimmerschalter |

Mehr zu Aufbau und Sensoren in [docs/Hardware.md](docs/Hardware.md), die Pins in [docs/GPIO_Belegung.md](docs/GPIO_Belegung.md).

## Inbetriebnahme

1. Box einschalten. Sie öffnet den Hotspot `LisaPro-Setup-XXXX`.
2. Mit dem Hotspot verbinden und `http://192.168.4.1` öffnen.
3. Der Assistent führt durch Gehäusegröße, Uhrzeit, Lüftertest, Kalibrierung des Abstandssensors, Referenzfahrt der LED und das WLAN.
4. Nach dem Neustart ist die Box im Heimnetz unter `http://lisapro-xxxx.local` oder ihrer IP-Adresse erreichbar.

Ein Konto, eine App oder eine Cloud braucht die Box nicht. Die Einrichtung im Detail steht in [docs/Hardware.md](docs/Hardware.md#erster-start), Home Assistant in [docs/Home_Assistant.md](docs/Home_Assistant.md) und Updates in [docs/OTA.md](docs/OTA.md).

## Dokumentation

| Datei | Inhalt |
|---|---|
| [docs/Funktionen.md](docs/Funktionen.md) | Grow-Ablauf, Klimaregelung, LED-Abstand, Pflanzenhöhe, Trocknung, Logs |
| [docs/Hardware.md](docs/Hardware.md) | Box, Sensoren, Aktoren, erster Start |
| [docs/GPIO_Belegung.md](docs/GPIO_Belegung.md) | Pinbelegung und I2C-Busse |
| [docs/Home_Assistant.md](docs/Home_Assistant.md) | MQTT einrichten, alle Entitäten |
| [docs/OTA.md](docs/OTA.md) | Updates, Factory-Image, Releases |
| [CHANGELOG.md](CHANGELOG.md) | Änderungen je Version |

## Entwicklung

Die Firmware entsteht mit PlatformIO und dem Arduino-Framework. So wird ein neuer Windows-Rechner eingerichtet, VS Code ist dafür nicht nötig.

**1. Programme installieren** (PowerShell, danach neu öffnen):

```powershell
winget install --id Git.Git -e
winget install --id GitHub.cli -e
winget install --id Python.Python.3.12 -e
irm https://claude.ai/install.ps1 | iex   # Claude Code
```

**2. PlatformIO installieren** und in den Suchpfad aufnehmen (danach PowerShell neu öffnen):

```powershell
irm https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py -OutFile "$env:TEMP\get-platformio.py"
python "$env:TEMP\get-platformio.py"
[Environment]::SetEnvironmentVariable('Path', [Environment]::GetEnvironmentVariable('Path','User') + ";$env:USERPROFILE\.platformio\penv\Scripts", 'User')
```

**3. Bei GitHub anmelden** (HTTPS, Anmeldung im Browser) und den Namen für Commits festlegen. Das Repository ist öffentlich, daher am besten die anonyme Adresse aus *GitHub › Settings › Emails* verwenden:

```powershell
gh auth login
git config --global user.name "Dein Name"
git config --global user.email "<anonyme GitHub-Adresse>"
```

**4. Projekt holen und bauen:**

```powershell
git clone https://github.com/SleXx88/LuminaGrowX.git
cd LuminaGrowX
pio run
```

Der erste Build lädt Plattform und Bibliotheken herunter und dauert einige Minuten.

| Aufgabe | Befehl |
|---|---|
| Firmware bauen | `pio run` |
| Dateisystem bauen | `pio run -t buildfs` |
| Per USB flashen (immer beides) | `pio run -t upload` und `pio run -t uploadfs` |
| Serieller Monitor | `pio device monitor` |
| Update-Paket für die Box | `make_update.bat` |
| Factory-Image | `make_factory.bat` |
| Release veröffentlichen | `publish_release.bat` |

`uploadfs` überschreibt das Dateisystem samt Logs. Für eine Box im Betrieb das Update-Paket über die Seite *Update* hochladen.

### Projektstruktur

```
src/main.cpp          Start, Initialisierung der Hardware, Hauptschleife
lib/plant_ctrl/       Regelung: Licht, VPD, Abluft, LED-Abstand, Trocknung
lib/web_ctrl/         Webserver, API, Grow-Stand, Logs, Updates
lib/mqtt_ctrl/        MQTT und Home-Assistant-Discovery
lib/grow_process/     Standard-Ablauf aus grow_ablauf.json
lib/vpd_calc/         VPD, Taupunkt, Blatt-VPD
lib/*_ctrl/           Treiber für Lüfter, LED-DAC, SHT41, ToF, RTC, Schrittmotor, WLAN
include/              Pins und Regelparameter (lumina_config.h), Version
data/                 Weboberfläche und Standard-Ablauf, landet im Dateisystem
tools/                Build-Skripte für Update-Paket, Factory-Image und Release
docs/                 Diese Dokumentation
```

Die Weboberfläche kommt ohne externe Bibliotheken aus, damit sie auch im Hotspot ohne Internet läuft. Beim Bauen werden ihre Dateien gzip-komprimiert, die Quellen in `data/` bleiben lesbar.

Regeln und Hintergründe für Änderungen am Code stehen in [CLAUDE.md](CLAUDE.md).

## Lizenz

LuminaGrowX ist kostenlose Software. Die private Nutzung ist ausdrücklich erlaubt. Kommerzielle Verwertung, Dekompilierung oder die Weitergabe veränderter Versionen sind ohne vorherige Zustimmung nicht gestattet.

Die verwendeten Bibliotheken (ESPAsyncWebServer, AsyncTCP, ArduinoJson, PubSubClient, Adafruit NeoPixel) stehen unter ihren eigenen Open-Source-Lizenzen.

## Kontakt

- Fragen, Fehler und Wünsche: [Issues auf GitHub](https://github.com/SleXx88/LuminaGrowX/issues)
- Hardware: [MutualGarden.de](https://mutualgarden.de)
