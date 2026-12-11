# LuminaGrowX – Projektwissen für Claude Code

Firmware und Weboberfläche für eine automatische Growbox (LisaPro): ESP32-S3 (16 MB Flash, 8 MB PSRAM), PlatformIO mit Arduino-Framework. Regelt VPD, Licht, LED-Abstand und Abluft je Wachstumsphase und kann nach der Ernte trocknen.

Antworten, Code-Kommentare und UI-Texte auf Deutsch.

## Befehle
Einrichtung eines neuen Rechners: `README.md`, Abschnitt „Entwicklung“. Ist `pio` nicht im PATH, liegt es unter `~/.platformio/penv/Scripts/pio.exe` (Windows) bzw. `~/.platformio/penv/bin/pio`.

| Zweck | Befehl |
|---|---|
| Firmware bauen | `pio run` |
| Dateisystem-Image bauen | `pio run -t buildfs` |
| Flashen per USB – immer beides | `pio run -t upload` und `pio run -t uploadfs` |
| Serieller Monitor | `pio device monitor` |
| Update-Paket `release/LuminaGrowX_Update.tar` | `powershell -ExecutionPolicy Bypass -File tools/make_tar.ps1` |
| Factory-Image `release/LuminaGrowX_Factory.bin` | `powershell -ExecutionPolicy Bypass -File tools/make_factory_bin.ps1` |

- Die `.bat`-Dateien im Hauptordner rufen dieselben Skripte zum Doppelklicken auf und warten am Ende auf einen Tastendruck.
- `uploadfs` und das Factory-Image überschreiben das gesamte Dateisystem samt Logs, das Factory-Image auch alle Einstellungen. Für eine Box im Betrieb das Update-Paket über `/update` hochladen.
- Es gibt keine automatischen Tests. Nach Änderungen mindestens `pio run`, bei UI-Änderungen zusätzlich `pio run -t buildfs` ausführen und die Seiten im Browser prüfen.

## Git, Issues und Releases
- An diesem Repo wird von mehreren Rechnern gearbeitet: vor Änderungen `git fetch` und den Stand mit `origin/main` vergleichen.
- **Das Repo ist öffentlich.** Keine Schlüssel, Passwörter oder persönlichen Daten committen und keine Schlüssel in die Firmware einkompilieren, denn die Firmware liegt in den Releases.
- Issues über `gh issue` bearbeiten. Im Commit mit `Fixes #<Nummer>` verweisen, dann schließt GitHub das Issue beim Push auf `main`.
- `CHANGELOG.md` wird erst beim Release ergänzt, nicht bei jeder Änderung. Grundlage ist `git log <letzter Tag>..HEAD`. Die Weboberfläche zeigt den Text an, daher für Nutzer verständlich schreiben.

Release veröffentlichen, nur auf ausdrücklichen Wunsch (die Box bietet es danach als Update an):
1. Neue Version in `include/version.h` (`Vx.y.z`), Abschnitt `## [Vx.y.z] - JJJJ-MM-TT` oben in `CHANGELOG.md`.
2. Update-Paket bauen und vom Nutzer auf der Box testen lassen.
3. Alles committen und pushen; der Tag entsteht auf dem Stand von `origin/main`.
4. `powershell -ExecutionPolicy Bypass -File tools/publish_release.ps1` baut beide Dateien und legt das Release mit den Hinweisen aus `CHANGELOG.md` an.

Einzelheiten zum Update-Ablauf: `docs/OTA.md`. Pinbelegung: `docs/GPIO_Belegung.md`.

## Dokumentation
- Für Nutzer: `README.md`, `docs/Funktionen.md`, `docs/Hardware.md`, `docs/Home_Assistant.md`. Menschlich schreiben, ohne Emojis. Ändert sich ein Verhalten, Pin oder eine MQTT-Entität, die betroffene Seite mit anpassen.
- Grafiken liegen in `docs/img/`. `ablauf.svg` nach Änderungen an `data/grow_ablauf.json` mit `python tools/docs_ablauf_svg.py data/grow_ablauf.json docs/img/ablauf.svg` neu erzeugen, `aufbau.svg` bei geänderten Pins mit `tools/docs_aufbau_svg.py`.
- `growbox_*.svg` und die Screenshots stammen aus der echten Weboberfläche (Übersicht, Karte „Growbox“). Bei sichtbaren Änderungen an `boxView()` neu exportieren.

## Grow-Prozess
- **Standard-Ablauf:** `data/grow_ablauf.json`. LED und Abstand werden linear über die Phasentage interpoliert.
- **Profi-Modus:** ersetzt den Standard-Ablauf durch 16 eigene Parameter je Phase. Das UI hält die Phasentage lückenlos: `dayEnd` verschiebt die folgenden Phasen, `dayStart` korrigiert die vorherigen.
- **VPD-Rampe (optional, beide Modi):** `vpdMinStart/vpdMaxStart` → `vpdMin/vpdMax` über `vpdRampDays` ab Phasenbeginn (`vpd_calc::rampVpdBand`), 0 Tage = aus. Im Profi-Modus endet sie spätestens mit der Phase (UI und API begrenzen).
- `PhaseModeSettings` nur am Ende erweitern: Der NVS-Blob wird über das unveränderte Präfix migriert.
- **Anfahrt der LED:** Grow-Start, Alterskorrektur, Wechsel des Profi-Modus und Schließen der Tür lösen sie sofort aus. Auslöser setzen nur `pendingApproach_`, damit Webserver und Hauptschleife sich nicht auf dem I2C-Bus stören.

## Hardware
- **ToF (VL53L0X):** wird über XSHUT (Pin 14) nur bei Bedarf eingeschaltet. `lastTofMm()` liefert den letzten Wert ohne Buszugriff, auch wenn der Sensor schläft.
- **Messbereich des ToF:** 50–250 mm ab LED-Fläche. Anzeige, API und Log nennen immer den Abstand ab LED-Fläche, intern wird mit dem Sensorabstand gerechnet (10 mm weniger). Weiter weg trifft der 25°-Kegel Erde und Topf. Pflanzenhöhe, Höhenverlauf und Blüte-Automatik nutzen nur Werte aus diesem Bereich (`measuredPlantHeight_(true)`), der Rohwert im Grow-Log ist ungefiltert.
- **LED-Position je Box (`led_adj_mm`, ±30 mm):** gleicht Toleranzen beim Zusammenbau aus, ermittelt aus dem gemessenen Abstand LED-Fläche → Topfrand. Gilt für Messfahrt, Pflanzenhöhe und Growbox-Ansicht. `LED_TOP_GAP_MM` nicht wegen einer einzelnen Box ändern.
- **Messfahrt (`PlantCtrl::scanTick_`):** Der Nutzer gibt die Pflanzenhöhe ein, die LED fährt 250 → 60 mm ab, der echte Abstand kommt aus der Motorposition. Abwärts nur per Jog mit Totmann-Schaltung, `moveTo` nur nach oben.
- **Abstandskorrektur (`tof_fit.h`):** zwei mm-Werte bei 50 und 250 mm echtem Abstand, linear dazwischen, nach dem Offset angewandt. Schmale Spitzen brauchen auch bei 50 mm eine Korrektur (gemessen: rund 35 mm zu weit). Der Wert bei 50 mm darf nie positiv sein, sonst käme die LED zu nah an die Pflanze.
- **Kalibrier-Log (`/led_calib.csv`):** sammelt alle Messfahrten über viele Grows, um daraus feste Korrekturwerte abzuleiten. Nie automatisch löschen oder rotieren.
- **Sicherheit:** Der Abstand zwischen LED und Pflanze darf nie unter 50 mm fallen (`plant::SAFE_DIST_MM`).
- **Dauerfahrt der LED (Jog):** Totmann-Schaltung. Der Schritt-Timer stoppt den Motor selbst, wenn 500 ms lang keine neue Abstandsmessung kommt (`jogKeepAlive()`), auch bei blockierter Hauptschleife.
- **Fristen mit `millis()`:** `msPending()` bzw. Differenzen verwenden, nie `now < until`. Der Zähler läuft nach 49,7 Tagen über, ein Grow dauert länger.
- **Ausfall der Klimasensoren im Grow:** 30 s werden überbrückt. Fehlt nur der Innensensor, läuft die Abluft mit 100 % und der Vernebler bleibt aus, Licht, Tür und LED-Abstand laufen weiter. Fehlen beide, gehen LED und Lüfter aus.
- **Wasserstand (Pin 40):** Gewarnt wird erst, wenn der Schwimmerschalter einmal „OK“ gemeldet hat. Ohne Schalter zieht der Pullup den Eingang dauerhaft auf „zu niedrig“.
- **Umluft-Lüfter (`fan3`):** gilt global für alle Phasen (Standard 50 %). Nur mit LC-Filter-Addon regelbar: 2 s Starthilfe mit 50 %, danach werden 1–100 % auf 20–100 % PWM abgebildet. Ohne Addon nur An/Aus (`applyCircFan_`).
- **Hotspot:** nur für die Ersteinrichtung und als Notzugang. Er schließt sich 10 s nach der WLAN-Verbindung, im Assistenten erst beim Neustart nach „Abschließen“. Die Box braucht keinen Passwortschutz, sie soll im eigenen WLAN frei erreichbar sein.
- **Nichts Blockierendes in der Hauptschleife und in HTTP-Handlern:** MQTT, Update-Suche, Benachrichtigung und Telemetrie laufen in eigenen Tasks. MQTT-Befehle werden nur in der Hauptschleife ausgeführt.
- **Internet-Prüfung:** gilt erst nach 3 Fehlversuchen in Folge als offline (Timeout 3 s).

## Vorgaben für die VPD-/Lüfter-Regelung (`lib/plant_ctrl`)
Kleine Box (~160 l) mit passivem Einlass und hoher Totzeit. Abluft kann den VPD nur erhöhen, nie aktiv senken.
- **Lüfter aus ist ein gültiger Regelzustand.** Schon minimale Dauerabluft kann die Box übertrocknen; „Lüfter immer minimal laufen lassen“ ist keine Lösung.
- Unnötiges Ein/Aus-Takten vermeiden: Jeder Start erzeugt durch den Kickstart einen Luftpuls und damit eine VPD-Spitze.
- Beide Abluftlüfter teilen sich die Last (leiser als einer mit hoher Drehzahl). Beim Zuschalten des zweiten darf kein Luftsprung entstehen.
- Der führende Lüfter wechselt einmal pro Kalendertag, gespeichert in NVS.
- Der Vernebler spielt in der Basisregelung keine Rolle (nicht jede Box hat einen).
- Der I-Anteil wird absichtlich nur alle 60 s bewertet und im Totband gehalten, nicht abgebaut. Das Totband liegt asymmetrisch oberhalb des Solls. Beides behebt ein Sägezahn-Schwingen; nicht ohne Messdaten ändern.
- In der Wachstumsphase begrenzt der RH-Cap von 65 % den VPD zusätzlich (Humidity-Priority). Das ist so gewollt.
- In der Blüte liegt der RH-Cap bei 62 %, damit er nicht gegen das VPD-Zielband arbeitet. Mit 55 % hielt er die Abluft dauerhaft an und trocknete die Box über die VPD-Obergrenze hinaus. Der Schimmelschutz kommt in der Blüte vom Taupunktabstand (7 °C).
- Bei Regelproblemen zuerst prüfen, ob Lüfterschwankungen mit echten VPD-/RH-Schwankungen zusammenfallen oder nur vom Regler selbst kommen.

## Vorgaben für die Trocknung
- Mindestdrehzahl der Abluft 5 % wie im Grow.
- Kein automatischer Stopp: Die Box hält die Bedingungen und meldet, dass die Ernte fertig ist. Maßgeblich ist der tägliche Feuchte-Check (ERH ≤ 62 %), nicht die Tageszahl.

## Weboberfläche (`data/`)
- **Seiten:** `/` Übersicht (Live, Start/Stopp von Grow und Trocknung), `/grow` (Pflanze & Topf, Licht & Phasen, Tür-Aktionen, Silent, Trocknungs-Parameter), `/settings` (WLAN, MQTT, Benachrichtigung, Uhrzeit, Hardware, Logs, Wartung), `/info` (System), `/update`, `/setup` (Assistent).
- **Gemeinsame Basis:** `app.css` (Design-System, hell/dunkel) und `app.js` (`window.LGX`: Navigation, Live-Status per WebSocket mit Polling-Rückfall, `api/post/run`, `toast`, `modal/confirm`, `validate`, `track`, `chart`). Jede Seite definiert nur `window.pageInit`. Keine externen Abhängigkeiten, die Oberfläche muss im Hotspot-Modus offline laufen.
- **Eingaben:** Grenzen stehen als `min/max/step` im HTML (±-Tasten über `data-step`), Querprüfungen über `el._check`. Der Server prüft dieselben Grenzen noch einmal. `LGX.track(card, saveBtn)` aktiviert Speichern nur bei Änderungen und verhindert, dass Live-Updates Eingaben überschreiben. Unumkehrbare Aktionen immer über `LGX.confirm`.
- **Licht-Zeitplan:** Gewählt wird nur die Startzeit. Ende = Start + `lightHours` (Profi-Modus) bzw. Lichtdauer aus dem Standard-Ablauf.
- **Growbox-Ansicht (Übersicht):** maßstäbliches SVG (1 Einheit = 1 mm) in `boxView()` in `index.html`. Maße wie in `calcPlantHeight_` (innen 960/760 mm, LED-Unterkante 35 mm + Fahrweg unter der Decke); beides zusammen ändern.
- **Klimaverlauf (Übersicht):** kommt aus dem Grow-Log im Dateisystem (`/api/logs/grow_data?tail=<Bytes>`) und übersteht Neustarts. Werden die Spalten in `writeLogLine_` geändert, `loadHist()` in `index.html` anpassen.
- **Auslieferung:** Assets werden beim Bauen gzip-komprimiert (`tools/pio_web_gzip.py` für das Image, `tools/make_tar.ps1` für das Update-Paket), die Quellen in `data/` bleiben lesbar. Der Server liefert `<datei>.gz` mit ETag aus. Liegen `x` und `x.gz` nebeneinander, entfernt die Firmware die veraltete Variante.
- Neue Seiten und Assets brauchen eine eigene Route in `WebCtrl::setupRoutes_()`. Kein `serveStatic`, damit Logs und Konfiguration nicht öffentlich abrufbar sind.
