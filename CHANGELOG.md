# Changelog - LuminaGrowX LisaPro

Alle wichtigen Änderungen und Features der automatisierten Growbox-Steuerung.

## [V1.3.6] - 2026-12-12
### Neue Funktionen
*   **Wuchshöhe für Home Assistant:** Die gemessene Pflanzenhöhe schwankt im Tagesverlauf um 10 bis 15 mm, weil die Spitzen nach Licht aus hängen und sich die Pflanze nachts streckt. Der neue Wert „Wuchshöhe“ folgt der Höhe nur in der Lichtphase und hält nachts. Er steigt mit dem Wachstum und sinkt nur bei einem Rückschnitt, zum Beispiel nach dem Toppen. Ein Neustart lässt den Wert nicht mehr springen. Die bisherige Pflanzenhöhe bleibt erhalten.
*   **LED-Anpassung:** Unter Grow › Licht & Phasen lässt sich die Lichtstärke des Standard-Ablaufs um -30 bis +10 % gegenüber dem Tagessoll anpassen. Der Ablauf bleibt erhalten, die Box rechnet jeden Tag vom neuen Tagessoll aus. Der Wert ist auch in Home Assistant einstellbar, dazu kommen zwei Sensoren für das LED-Tagessoll laut Ablauf und nach der Anpassung.
*   **Sanfter Übergang in die Blüte:** Startet die Blüte automatisch über die Pflanzenhöhe, springt die LED nicht mehr auf den Startwert der Blüte. Sie behält die aktuelle Leistung und steigt von dort bis zum Ende der Blüte an.
*   **Abstandsmessung per Messfahrt kalibrieren:** Du gibst die echte Pflanzenhöhe ein, die LED fährt von 250 bis 60 mm über der Pflanze ab und vergleicht den Sensor mit der Motorposition. Daraus entstehen zwei Korrekturwerte bei 50 und 250 mm. Ein bisher eingestellter Korrekturfaktor wird übernommen. Zusätzlich lässt sich die LED-Position je Box abgleichen.
*   **Growbox-Ansicht:** Die Übersicht zeigt die Box maßstäblich mit LED-Position, Pflanze, Lüftern, Luftstrom, Sensoren und Tür in Echtzeit.
*   **Klimaverlauf:** Temperatur, Feuchte und VPD der letzten 24 Stunden oder 7 Tage, auch nach einem Neustart.
*   **Warnungen:** Die Übersicht meldet ausgefallene Sensoren, zu niedrigen Wasserstand und eine überschrittene Grow-Dauer.

### Verbesserungen
*   **VPD in der Blüte:** Die Feuchte-Grenze in der Blüte liegt jetzt bei 62 % statt 55 %. Mit 55 % hielt sie die Abluft dauerhaft an, die Box trocknete aus und der VPD lag über dem Zielbereich. Der Schimmelschutz bleibt über den Mindestabstand von 7 °C zum Taupunkt erhalten.
*   **Ausfall der Klimasensoren:** Kurze Aussetzer bis 30 Sekunden werden überbrückt. Fehlt der Innensensor, läuft die Abluft voll und der Vernebler bleibt aus. Fehlen beide Sensoren, gehen LED und Lüfter aus.
*   **Sicherheit der LED-Fahrt:** Die manuelle Dauerfahrt stoppt von selbst, sobald keine Abstandsmessung mehr kommt. Der Mindestabstand von 50 mm zur Pflanze gilt in jeder Lage, während eines Grows ist die manuelle Fahrt gesperrt.
*   **Pflanzenhöhe:** Höhe, Höhenverlauf und Blüte-Automatik nutzen nur noch Messungen bis 250 mm Abstand. Weiter weg trifft der Sensor Erde und Topf.
*   **Netzwerk:** MQTT, Update-Suche, Benachrichtigungen und Statistik laufen im Hintergrund und bremsen Regelung und Weboberfläche nicht mehr aus. Der Hotspot schließt sich 10 Sekunden nach der WLAN-Verbindung. Die anonyme Nutzungsstatistik lässt sich abschalten.
*   **Langer Betrieb:** Zeitabläufe funktionieren auch nach mehr als 49 Tagen ohne Neustart richtig.

## [V1.3.5] - 2026-12-07
### Neue Funktionen
*   **Neue Weboberfläche:** Komplett überarbeitet für Smartphone und Desktop, mit hellem und dunklem Design. Die Übersicht zeigt Status, Klima und Geräte. Pflanze, Licht & Phasen, Tür-Aktionen, Silent-Modus und Trocknungs-Parameter liegen jetzt auf der neuen Seite „Grow“. LC-Filter und Gehäusehöhe stehen unter Einstellungen › Hardware.
*   **Schutz vor Fehleingaben:** Alle Werte haben feste Grenzen, abhängige Werte werden automatisch angepasst, und vor dem Löschen, Beenden oder Zurücksetzen wird nachgefragt. Kurze Hilfetexte erklären die wichtigsten Begriffe.
*   **Schnellere Ladezeiten:** Die Weboberfläche wird komprimiert ausgeliefert und vom Browser zwischengespeichert.
*   **VPD-Rampe innerhalb einer Phase:** Das VPD-Ziel kann jetzt – wie LED und Abstand – ab Phasenbeginn über eine einstellbare Anzahl Tage vom Start-Band auf das Ziel-Band angehoben werden, statt beim Phasenwechsel hart zu springen. Normalmodus: optionale Felder `vpdMinStart`, `vpdMaxStart`, `vpdRampDays` in `grow_ablauf.json` (Blüte: 0,9–1,2 → 1,0–1,35 kPa über 14 Tage). Profi-Modus: Schalter „VPD sanft anpassen“ je Phase unter Grow › Licht & Phasen. Gespeicherte Profi-Einstellungen älterer Firmware werden beim Update übernommen.
*   **Weitere Änderungen seit V1.3.4:** Trocknungsmodus, Grow-Log mit Rotation und Speicherverwaltung, Diagnose-Log, Nacht-Absenkung des VPD-Ziels je Phase, Vernebler-Steuerung, ToF-Kalibrierung LED–Pflanze sowie mehrere Anpassungen der VPD-/Abluft-Regelung.

### Fehlerbehebungen
*   **Leaf-VPD nachts zu niedrig:** Der Höhen-Gradient im Blatt-Offset (`ΔH × 0.03`) wird jetzt mit der LED-Leistung skaliert (`ΔH × 0.03 × P_led`). Die Schichtung in der Box entsteht durch die LED-Abwärme; bei LED aus ist die Luft homogen. Bisher wurde der Leaf-VPD nachts um ca. 0,1 kPa zu niedrig ausgewiesen, wodurch die Abluft unnötig hochregelte.
*   **Updates:** Nach einem fehlgeschlagenen Online-Update blieb die Regelung bis zum Neustart pausiert, und ein abgebrochener Datei-Upload blockierte weitere Updates. Beides ist behoben. Online-Updates kommen jetzt ohne Zugangsschlüssel direkt aus dem öffentlichen GitHub-Repository, und ältere Versionen werden nicht mehr als Update angeboten.
*   **Uhrzeit:** Das Setzen der Uhrzeit im Inbetriebnahme-Assistenten schlug fehl, und eine manuell gesetzte Uhrzeit wirkte erst nach einem Neustart.
*   **WLAN:** Ein leeres Passwortfeld löschte das gespeicherte WLAN-Passwort.
*   **Live-Anzeige:** Nach einem Verbindungsabbruch verbindet sich die Oberfläche jetzt automatisch neu.
*   **Build:** PlatformIO-Plattform fest auf `espressif32 @ 6.13.0` (Arduino-Core 2.0.17) gesetzt. Neuere Plattformen bringen Arduino-Core 3.x mit, mit dem die Firmware nicht kompiliert.

## [V1.3.4] - 2026-05-20
### Neue Funktionen
*   **Blatttemperatur Entität für Home Assistant hinzugefügt:** Die Blatttemperatur wird jetzt an Home Assistant übertragen und kann das Monitoring erleichtern.
*   **Softwareanpassung wegen neuer Hardware:** Aufgrund der Umstellung auf neue Abluftlüfter und die damit einhergehenden hardwaretechnischen Eigenschaften wurde das PWM-Mapping angepasst.
*   **Abluftlüfter auf 0% einstellbar:** Abluftlüfter werden im Growprozess abgeschaltet, wenn der minimale Abluftparameter (in %) eingestellt wurde. Das Setzen auf 0% war vorher im Profi-Modus nicht möglich.
*   **Bug im Regelprozess der Abluftlüfter behoben:** Der Regelprozess hielt die Abluftlüfter durch Hysterese am Laufen (~0,1 % PWM und nicht 0 % PWM) ohne Abluftbedarf.
*   **Bugs in der Grow-Pause behoben:** Bei einem pausierten Grow (z. B. wenn die Tür offen war) bekam der Umluftlüfter kurze Spannungsimpulse innerhalb des Regelzyklus, dies äußerte sich durch leises Klicken des Lüfters. Ebenso konnte ein Flackern der LED wahrgenommen werden. Grund dafür war ein Overwrite der Aktorenparameter im Pause-Modus aus dem laufenden Grow.
*   **Bugs im Inbetriebnahme-Assistenten behoben:** Es wurden Fehler behoben, bei denen in der Ersteinrichtung diverse Checkboxen automatisch aktiviert wurden, ohne dass diese jemals angeklickt worden waren. Ebenfalls werden Sensoranzeigen regelmäßig aktualisiert. Dies vereinfacht die Fehleranalyse beim Sensorikanschluss.
*   **Bugs im Netzwerkstack behoben:** Eine Funktion wurde doppelt aufgerufen (MQTT + WebSocket). Dies verursachte unnötige Heap-Allokationen. Ebenso wurde ein aktiver WiFi-Watchdog hinzugefügt. Auslöser waren vermutlich DHCP-Lease-Abläufe.

## [V1.3.3] - 2026-04-11
### Neue Funktionen
*   **Geänderter Grow-Ablauf:** Anpassungen der Steuerungsparameter für den Automatik-Betrieb.

## [V1.3.2] - 2026-04-09
### Neue Funktionen
*   **RTC Datum & Uhrzeit in den Einstellungen:** Im Tab „System" gibt es jetzt einen neuen Abschnitt „Datum und Uhrzeit". Dort wird die aktuelle RTC-Zeit angezeigt und kann auf zwei Wegen gesetzt werden: automatisch per NTP-Zeitserver (erfordert aktive WLAN-Verbindung) oder manuell über eine Datums-/Uhrzeiteingabe (lokale Zeit, z. B. MEZ/MESZ). Die Anzeige lässt sich per Refresh-Button jederzeit aktualisieren.

## [V1.3.1] - 2026-04-06
### Neue Funktionen
*   **Leaf-VPD statt Air-VPD:** Die VPD-Berechnung verwendet ab sofort die geschätzte Blattoberflächentemperatur statt der reinen Lufttemperatur. Dafür wird ein Temperatur-Offset für das Blatt berechnet, der LED-Strahlungswärme (inkl. LED-eigener Downwash-Lüfter), aktive Transpirationskühlung sowie den thermischen Gradienten zwischen Sensor und Pflanzenspitze berücksichtigt. Die verwendete Formel: `T_leaf = T_air + (P_led × 1.8) − transpCooling + (ΔH × 0.03)`.
*   **Umluft-Lüfter in Leaf-VPD integriert:** Der Umluft-Lüfter (LED) beeinflusst die Transpirationskühlung und wird jetzt direkt in der Leaf-VPD-Berechnung berücksichtigt. Ohne aktive Umluft bleibt die feuchte Grenzschicht um das Blatt erhalten und die Transpiration sinkt stark — das Blatt ist deutlich wärmer. Die Transpirationskühlung wird lüfterabhängig berechnet: `transpCooling = 0.5 + (f3Pct / 100) × 2.0`, von −0.5 °C (Lüfter aus) bis −2.5 °C (Vollast). Funktioniert sowohl für PWM-Regelung (mit LC-Filter) als auch für reinen An/Aus-Betrieb.
*   **Air-VPD parallel verfügbar:** Der klassische Air-VPD (ohne Blatt-Offset) wird weiterhin berechnet und separat über MQTT (`vpd_air_kpa`) und in der Grow-Daten-Log-Datei ausgegeben — zum direkten Vergleich mit dem Leaf-VPD.
*   **LC-Filter-Addon für Umluft-Lüfter (LED):** Im Einstellungs-Tab „Phasen" und „Silent-Modus" kann jetzt konfiguriert werden, ob der Umluft-Lüfter an der LED ein LC-Filter-Addon besitzt. Mit Addon: PWM-Regelung von 0–100 %. Ohne Addon: der MOSFET schaltet nur An (100 %) oder Aus (0 %), da ohne LC-Filter keine stabile PWM-Steuerung der Versorgungsspannung möglich ist. Die Einstellung ist in beiden Tabs synchronisiert.

### MQTT
*   **Neue Entitäten:** `vpd_air_kpa` (Air-VPD), `vpd_leaf_offset_c` (Blatt-Temperatur-Offset, Kategorie Diagnose). Der bisherige `vpd_kpa` entspricht jetzt dem Leaf-VPD.
*   **VPD-Entität umbenannt:** `vpd_kpa` heißt in Home Assistant jetzt „Leaf VPD" zur klaren Unterscheidung vom Air-VPD.

### Grow-Daten-Log
*   **Log-Datei vergrößert:** Die LisaPro schreibt jetzt alle 10 Minuten in die Grow-Daten Log Datei. Die Log Datei wurde auf eine maximale Größe von 1953 KB erweitert.
*   **Erweiterte Spalten:** Die Log-Datei enthält jetzt zusätzlich `VPD_Air_kPa`, `VPD_Leaf_Offset_C` (Blatt-Offset) und `Canopy_cm` (geschätzte Canopy-Höhe vom Boden). Die bisherige `VPD_kPa`-Spalte heißt jetzt `VPD_Leaf_kPa`.
*   **Infotext korrigiert:** Der Beschreibungstext unter dem Log enthält jetzt alle aktuellen Spalten und weist korrekt auf alle Auslöser (Grow-Start/-Stop, Tür, Beschnitt, Erste Messung) hin.

### Info-Seite
*   **VPD-Anzeige im Klima-Bereich erweitert:** Neben dem Leaf-VPD werden jetzt auch Air-VPD und der Blatt-Temperatur-Offset direkt in der Info-Seite im Klima-Bereich angezeigt.

## [V1.3.0] - 2026-04-05
### Neue Funktionen
*   **Automatische Blüteauslösung per Pflanzenhöhe:** Die LisaPro kann im normalen Modus (ohne Profi-Modus) die Blütephase jetzt automatisch einleiten, sobald deine Pflanze eine bestimmte Höhe erreicht hat — **INDICA ab 13 cm, SATIVA ab 10 cm**. Du musst nichts manuell umstellen.
*   **Sofortiger Wechsel bei Grow-Start:** Wenn du den Grow startest und die Pflanze bereits größer als der Schwellenwert ist, erkennt die LisaPro das direkt nach der ersten Abstandsmessung (Anfahrt) und wechselt **sofort** in die Blütephase — ohne Wartezeit.
*   **Wechsel um Mitternacht im laufenden Grow:** Wird die Pflanzenhöhe erst während des laufenden Grows überschritten (nach 3 aufeinanderfolgenden Messungen ca. alle 3 Minuten), erscheint ein Hinweis wie „Heute wurde die Blütephase ausgelöst. Um 00:00 Uhr wechseln wir in die Blütephase." Der sanfte Übergang um Mitternacht verhindert einen harten Phasenwechsel mitten im Tag.
*   **Automatische Altersanpassung:** Wenn die Blüte per Höhe ausgelöst wird, passt die LisaPro das Pflanzenalter automatisch so an, dass der erste Tag der Blütephase korrekt als Tag 24 angezeigt wird — unabhängig davon, wie alt die Pflanze tatsächlich in der Growbox ist.
*   **Pflanzentyp & Cannabis-Einstellungen:** Im Tab „Sorte" gibt es jetzt neue Optionen: Du kannst zwischen **INDICA** und **SATIVA** wählen, um den richtigen Höhen-Schwellenwert zu setzen.
*   **Legal-Mode (50g):** Eine neue Checkbox im Tab „Sorte" aktiviert den Legal-Mode. Ist dieser aktiv, begrenzt die LisaPro ab Tag 16 der Blüte die LED-Leistung automatisch auf maximal 70 % — das soll sicherstellen, dass die Ernte 50 g nicht überschreitet.

### Benutzeroberfläche (UI)
*   **Statusanzeige beim Grow-Start:** Direkt nach dem Drücken von „START" erscheint kurz der Hinweis „Grow startet … Pflanzenhöhe wird ermittelt", solange die LisaPro noch die erste Abstandsmessung durchführt. Danach wechselt die Anzeige automatisch auf die erkannte Phase.
*   **Blüte-Benachrichtigung:** Wird die Blüte durch die Pflanzenhöhe ausgelöst, erscheint eine gut sichtbare orange Meldebox im Dashboard mit dem genauen Auslösedatum und der Uhrzeit des geplanten Phasenwechsels.
*   **Profi-Modus Sperrhinweis:** Wenn der Profi-Modus aktiv ist, werden die Cannabis-Einstellungen (INDICA/SATIVA, Legal-Mode) sichtbar aber ausgegraut dargestellt. Ein roter Hinweistext erklärt, wie man den Profi-Modus deaktivieren kann.
*   **Profi-Modus Sperre bei laufendem Grow:** Der Profi-Modus-Schalter kann nicht mehr verändert werden, solange ein Grow läuft. Ein roter Hinweis über dem Schalter macht darauf aufmerksam.
*   **Verbesserte Speichern-Buttons:** Alle Tabs (Topf, Sorte, Alter, Tür-Aktionen, Silent-Modus, Phasen) verwenden jetzt einheitlich die grüne Erfolgs- bzw. rote Fehlerrückmeldung beim Speichern — auch bei Buttons mit farbiger Klasse (z. B. „primary") wurde ein Darstellungsfehler behoben, der dazu führte, dass der Button rot statt grün wurde.
*   **Tag-Nummerierung korrigiert:** Die Phasen in der `grow_ablauf.json` werden jetzt 1-basiert gelesen. „Tag 24" in der Einstellung entspricht jetzt tatsächlich dem angezeigten „Tag 24" — der frühere Versatz von einem Tag wurde behoben.

### Pflanzenhöhe & Messung
*   **Geglättete Pflanzenhöhe:** Der angezeigte Höhenwert schwankte bisher durch Pflanzenbewegungen und Sensor-Ungenauigkeiten um bis zu 8 mm. Ab sofort wird die Pflanzenhöhe durch einen Glättungsfilter (EMA) beruhigt — kleine zufällige Ausschläge verschwinden, echter Wachstum bleibt sichtbar. Der ungefilterte Rohwert wird zur Diagnose weiterhin separat angezeigt (in Home Assistant als eigene Entität „Pflanzenhöhe (Roh)").
*   **Beschnitt automatisch erkannt:** Wird die Tür geöffnet und nach dem Schließen ist die Pflanze um mehr als 15 mm kleiner (z. B. nach einem Rückschnitt), erkennt die LisaPro das automatisch. Der Glättungsfilter springt sofort auf den neuen Wert — kein langes Einpendeln mehr.
*   **Wachstums-Trend wird gespeichert:** Die LisaPro speichert täglich den durchschnittlichen Höhenwert des Tages dauerhaft auf dem Gerät. So kann der Wachstumsverlauf des gesamten Grows nachvollzogen werden — auch nach einem Neustart geht diese Information nicht verloren.

### Grow-Daten-Log
*   **Automatisches Datenprotokoll:** Die LisaPro schreibt jetzt alle 15 Minuten automatisch eine Zeile in ein Protokoll — mit Datum, Uhrzeit, Grow-Tag, Phase, Temperatur, Luftfeuchtigkeit, VPD, Taupunkt, LED-Leistung, Lüfter-Stufen, Pflanzenhöhe und mehr.
*   **Als Excel-Datei herunterladen:** Das Protokoll kann jederzeit als `.csv`-Datei heruntergeladen und direkt in Microsoft Excel oder LibreOffice Calc geöffnet werden — alle Zahlen erscheinen korrekt als Zahlen (kein Datumsproblem durch deutsches Zahlenformat).
*   **Wichtige Ereignisse werden sofort eingetragen:** Bestimmte Ereignisse landen unabhängig vom 15-Minuten-Takt sofort im Log: Grow-Start, Grow-Stop, Tür geöffnet, Tür geschlossen, erste Pflanzenhöhen-Messung und erkannter Beschnitt.
*   **Automatisches Aufräumen:** Das Log wächst maximal auf ca. 870 KB an (entspricht rund 80–90 Grow-Tagen). Wird diese Grenze überschritten, löscht die LisaPro automatisch die ältesten Einträge — der Speicher auf dem Gerät läuft nie voll.
*   **Neuer Reiter „Logs" in den Einstellungen:** Unter Einstellungen → Logs findest du eine Übersicht über das Grow-Daten-Log mit aktueller Dateigröße, Anzahl der Einträge sowie Buttons zum Herunterladen und Löschen.

### Netzwerk & Stabilität
*   **WLAN-Verbindungsabbrüche behoben:** Ein Fehler wurde behoben, bei dem die LisaPro nach einem kurzen WLAN-Ausfall (z. B. Router-Neustart oder kurze Funkstörung) zwar automatisch wieder ins Netzwerk einbucht, aber danach weder über den Namen (`lisapro.local`) noch zuverlässig über die IP-Adresse erreichbar war — bis zum nächsten Neustart der Box. Die LisaPro erkennt jetzt Verbindungsabbrüche und -wiederherstellungen selbstständig und startet den Netzwerkdienst (mDNS) automatisch neu. Sowohl der direkte Zugriff über die IP-Adresse als auch über den Namen (`lisapro.local`) stehen danach sofort wieder zur Verfügung.

## [V1.2.2] - 2026-04-01
### Neue Funktionen
*   **Pflanzenhöhe:** Die LisaPro berechnet nun automatisch die aktuelle Höhe deiner Pflanze und zeigt sie auf der Info-Seite an. Dafür werden die Position des LED-Panels, der ToF-Abstandssensor sowie die eingestellte Topfgröße und der Substratversatz berücksichtigt. Die Pflanzenhöhe wird auch an Home Assistant übermittelt (wenn MQTT aktiv ist).
*   **Topf-Konfiguration:** Im Grow-Bereich gibt es jetzt den neuen Tab **„Topf"**. Dort kannst du aus einer Liste gängiger Topfgrößen wählen oder eine eigene Höhe eintragen. Zusätzlich lässt sich angeben, wie weit das Substrat unter dem Topfrand liegt — das sorgt für eine noch präzisere Pflanzenhöhen-Berechnung. Änderungen sind nur möglich, wenn der Grow pausiert oder die Tür offen ist.
*   **Sorte:** Die Sortenbezeichnung (Strain) hat jetzt einen eigenen Tab **„Sorte"** im Grow-Bereich mit eigenem Speichern-Button. Das Textfeld wurde aus dem Hauptbereich herausgelöst.
*   **Pflanzen-Alter:** Der neue Tab **„Pflanzen-Alter"** ersetzt das frühere „Start-Tag"-Feld. Hier kannst du vor dem Growstart angeben, wie alt deine Pflanze bereits ist — zum Beispiel wenn sie in einem anderen Topf vorgezogen wurde. Während der laufende Grow den Tag täglich hochzählt, kannst du das Alter hier auch nachträglich korrigieren. Die Bearbeitung ist nur möglich, wenn die Regelung pausiert oder der Grow noch nicht gestartet ist. Das Pflanzen-Alter startet den Grow **nicht** — das passiert ausschließlich über den START-Button.
*   **Hinweistext vor dem Start:** Solange der Grow noch nicht läuft oder pausiert ist, erscheint ein kurzer Hinweis, alle Parameter (Sorte, Topf, Alter) in den Tabs zu prüfen, bevor der Grow gestartet wird.

### Benutzeroberfläche (UI)
*   **Tab-Reihenfolge im Grow-Bereich:** Die Tabs sind jetzt logisch geordnet: Topf → Sorte → Pflanzen-Alter → Tür-Aktionen → Silent-Modus → Phasen.
*   **Visuelle Speicher-Rückmeldung:** Alle Speichern-Buttons zeigen nach dem Klick für 2 Sekunden eine farbige Rückmeldung — **grün „✓ Gespeichert"** bei Erfolg oder **rot „✗ Fehler"** wenn etwas schiefgelaufen ist. Die störenden Browser-Dialoge (Alert-Boxen) wurden damit vollständig entfernt.
*   **Topfauswahl-Bug behoben:** Nach dem Speichern von „Benutzerdefiniert" als Topfgröße springt das Dropdown nicht mehr automatisch auf einen anderen Eintrag zurück. Das System merkt sich jetzt zuverlässig, ob eine individuelle Höhe eingetragen war — auch nach einem Seitenneuladen.
*   **MQTT-Entitäten-Übersicht vervollständigt:** In den Einstellungen unter „Home Assistant Entitäten" sind jetzt alle 44 Entitäten vollständig aufgeführt — darunter Pflanzenhöhe, beide Lüfter (Abluft und Umluft), VPD, Taupunkt, Sorte, Stepper-Status, Modul-Gesundheitsstatus, WLAN-Status und mehr. Jeder Eintrag zeigt zusätzlich den vollständigen HA-Entitätsnamen (z. B. `sensor.lisapro1_pflanzenhohe`), der per Klick in die Zwischenablage kopiert werden kann.

### Update-System & Stabilität
*   **Bug beim Annähern der Pflanze:** Ein Fehler wurde behoben, bei dem das Annähern an die Pflanze und beim Erreichen der maximalen physischen Fahrlänge der Stepper versuchte weiter zu fahren.

## [V1.2.1] - 2026-04-01
### Design & Benutzeroberfläche (UI)
*   **UI-Bug für schmale Smartphones behoben:** Ein Skalierungsfehler sorgte dafür, dass auf einem schmalen Smartphone-Bildschirm der Header nicht vollumfänglich sichtbar war.
*   **UI-Bug im Footer:** Ein Skalierungsfehler sorgte dafür, dass der Footer von der Navigationsleiste in der mobilen Ansicht überdeckt wurde.
*   **UI-Bug im Header:** Ein Grafikartefakt (Frame) sorgte dafür, dass der Header von einem blauen Frame ummantelt wurde.

### Update-System & Stabilität
*   **Bug in den Tür-Aktionen behoben:** Ein Fehler wurde behoben, bei dem die Checkbox "LED-Panel anheben (10cm)" aktiviert war und die LED nach dem Schließen der Tür nicht mehr in die ursprüngliche Position gefahren ist.
*   **mDNS und IP:** Der Netzwerkzugriff auf das LisaPro-Dashboard erfolgt jetzt sekundär über mDNS (z. B. lisapro.local), da dieser Punkt abhängig vom eingesetzten Router des Users ist. Primär wird jetzt der direkte Zugriff über die IP-Adresse im Inbetriebnahme-Assistenten erfolgen. **Hinweis:** Es wird empfohlen, die konsistente Erreichbarkeit über eine statische IP-Adressvergabe sicherzustellen.
*   **Inbetriebnahme-Assistent:** Der Aufbau der WLAN-Verbindung erfolgt jetzt direkt in Schritt 13.

## [V1.2.0] - 2026-03-31
### Design & Benutzeroberfläche (UI)
*   **Komplettes UI-Redesign:** Die gesamte Weboberfläche wurde umfassend überarbeitet, angepasst und optisch verschönert. Das neue Design sorgt für ein noch intuitiveres, moderneres und angenehmeres Bediengefühl.

### Update-System & Stabilität
*   **Zuverlässigere Update-Anzeige:** Ein Fehler wurde behoben, bei dem fälschlicherweise ständig ein neues Update signalisiert wurde, nur weil sich die Groß- und Kleinschreibung der Version unterschied (z.B. "v1.1.0" vs. "V1.1.0").
*   **Schnellerer & stabilerer Firmware-Upload:** Der Upload-Prozess für manuelle Updates wurde tiefgreifend optimiert. Die System-Datei wird nun in einem durchgehenden Rutsch verarbeitet, anstatt sie bei jedem kleinen Datenpaket (Chunk) neu zu öffnen und zu schließen. Das verhindert Verbindungsabbrüche und macht den Upload spürbar schneller.
*   **Sicherer Update-Start:** Ein seltener Timing-Fehler ("Race Condition") beim Starten der Installation wurde behoben. Der Update-Prozess läuft nun absolut sauber und ohne Überschneidungen an.
*   **Bessere Datenkommunikation:** Ein technischer Fehler im Hintergrund (falsches Format beim "Content-Type") wurde korrigiert, was die allgemeine Zuverlässigkeit der Datenübertragung zwischen Browser und Box verbessert.

## [V1.1.0] - 2026-03-24
### Performance & Regelungs-Optimierung
*   **Keine Einbrüche mehr:** Der periodische Abfall der Lüfterleistung auf 35% wurde behoben. Die Steuerung pausiert nun nur noch bei echten Phasenwechseln, nicht mehr bei der minütlichen Hintergrund-Synchronisation.
*   **Kraftvollere Regelung:** Das Limit für den "Schwung" (Integral-Anteil) des Reglers wurde massiv erhöht (von 25% auf 85%). Der Lüfter kann nun den vollen Bereich bis 100% ausnutzen, um Zielwerte schnell zu erreichen.
*   **Schnellere Krisen-Reaktion:** Bei extrem hoher Luftfeuchtigkeit reagiert das System nun doppelt so stark. Der Lüfter schaltet sofort auf maximale Leistung, um Schimmelbildung effektiv zu verhindern.
*   **Flüssigerer Loop:** Alle blockierenden Vorgänge (Abstandsmessung und Internet-Prüfung) wurden in den Hintergrund verlagert. Die Regelung läuft nun absolut verzögerungsfrei.
*   **Zügigere Annäherung:** Die LED fährt nun deutlich schneller zur Pflanze herab und bremst sanft ab, sobald sie sich dem Ziel nähert.
*   **Temperatur-Leitplanke:** Die automatische Drosselung des Lüfters bei niedrigen Temperaturen kann nun bei Bedarf deaktiviert werden, um maximale Entfeuchtung zu priorisieren.

### Besseres Bediengefühl & Stabilere Einstellungen
*   **Live-Abstand im Setup:** In Schritt 9 des Inbetriebnahme-Assistenten wird der Abstand zur Pflanze nun sekündlich aktualisiert. Die Anzeige bleibt nicht mehr auf alten Werten hängen.
*   **Automatisches Licht im Setup:** Sobald du den Assistenten startest, schaltet sich die LED automatisch auf 10% ein, damit du sofort etwas siehst. Auch beim manuellen Aus- und Einschalten im Setup wird die Helligkeit nun sicherheitshalber auf 10% begrenzt.
*   **Flüssigerer LED-Lift:** Die LED fährt nun deutlich zügiger und gleichmäßiger nach unten. Das nervöse "Zittern" oder langsame Ruckeln kurz vor dem Ziel wurde durch eine intelligentere Filterung der Messwerte behoben.
*   **Abstands-Fix:** Wenn du im Profi-Modus den Abstand deiner Lampe einstellst, merkt sich die Box den Wert jetzt sofort. Vorher ist er manchmal wieder auf 100mm zurückgesprungen – das ist nun behoben.
*   **Kein Datenverlust mehr:** Alle Änderungen an LED-Leistung, Abstand oder Klima-Werten werden jetzt in dem Moment gespeichert, in dem du sie eintippst. So gehen keine Einstellungen mehr verloren, wenn sich die Anzeige im Hintergrund aktualisiert.
*   **Präzisere Steuerung:** Du kannst deine Zielwerte jetzt noch genauer einstellen (z.B. für die Luftfeuchtigkeit/VPD) und die Lampen bei Bedarf auch komplett auf 0% dimmen.
*   **Sicheres Speichern:** Auch die Licht-Zeiten und die Pumpe werden nun zuverlässiger übernommen, damit deine Phasen-Planung immer exakt so läuft, wie du es eingestellt hast.
*   **Hardware-Initialisierung:** Ein Fehler wurde korrigiert, durch den der Motor und der Abstandssensor während der allerersten Inbetriebnahme manchmal nicht reagiert haben.

## [V1.0.9] - 2026-03-01
### Update-System & Internet-Stabilität
*   **Update-UI Synchronisierung:** Manuelle Update-Prüfungen aktualisieren nun sofort das Status-Badge auf der Startseite und die MQTT-Entitäten in Home Assistant.
*   **Robuste Internet-Prüfung:** Die Erkennung der Internetverbindung wurde unempfindlicher gegenüber sporadischen Paketverlusten gemacht (3-fache Bestätigung vor Statuswechsel zu Offline).
*   **Konnektivitäts-Optimierung:** Erhöhung des Timeouts auf **5 Sekunden** sowie Einführung einer Fallback-URL (`gstatic.com`), um Fehlalarme bei DNS-Verzögerungen oder Server-Latenzen zu vermeiden.
*   **Live-Update Hostname:** Namensänderungen des Geräts werden nun sofort für mDNS und den internen Hostnamen übernommen, ohne dass ein Neustart erforderlich ist.

### Inbetriebnahme-Assistent (Setup)
*   **Wizard Redesign:** Vollständig neu strukturiertes Schritt-für-Schritt Inbetriebnahme-Verfahren (14 Schritte) im modernen Design. Fokus auf geführte Sicherheit durch einen neuen Vorbereitungs-Check (Schritt 1) zur Prüfung aller Steckverbindungen.
*   **mDNS-konforme Eingabe:** Der Gerätename wird nun bereits während der Eingabe auf mDNS-Kompatibilität geprüft (Filter für Sonderzeichen/Leerzeichen), um Netzwerkprobleme zu vermeiden.
*   **Gehäuse-Auswahl:** Integration der Gehäusegröße (80cm/100cm) als integraler Bestandteil des Setups.
*   **Dynamische URL-Vorschau:** Der finale Link in Schritt 14 wird nun farblich hervorgehoben und passt sich in Echtzeit dem vergebenen Namen an (inkl. automatischer Kleinschreibung für mDNS).
*   **Footer & Rechtliches:** Der Setup-Wizard verfügt nun über den konsistenten Marken-Footer der Hauptseite inklusive Zugriff auf Lizenzen und Haftungshinweise.

## [V1.0.8] - 2026-02-26
### Profi-Modus, Globale Umluft & UI-Stabilität

Dieses Release führt den leistungsfähigen Profi-Modus für maximale Kontrolle ein, zentralisiert die Umluftsteuerung und verbessert die Zuverlässigkeit des User-Interfaces massiv.

#### 🚀 Profi-Modus & Prozesssteuerung
*   **Vollständiger Profi-Modus:** Manuelle Konfiguration von 13 Rampen-Parametern pro Phase (Start/End-Werte für LED, Abstand, VPD, etc.). Dieser Modus übersteuert die `grow_ablauf.json` vollständig.
*   **Kaskadierende Zeitpläne:** Das UI verknüpft Phasen nun intelligent. Änderungen an einem End-Tag verschieben automatisch alle nachfolgenden Phasen, um Lücken oder Überschneidungen zu vermeiden.
*   **Persistenter Modus:** Der Status des Profi-Modus wird im NVS gespeichert und bleibt über Neustarts hinweg erhalten.
*   **Optimierte Interpolation:** Der Controller berechnet nun alle Sollwerte tagesgenau durch lineare Interpolation zwischen den eingestellten Start- und Endwerten der aktuellen Phase.

#### 🌬️ Umluft & Lüfter-Logik
*   **Zentralisierte Umluft:** Der LED-Lüfter (`fan3`) wird nun über eine globale Einstellung gesteuert, anstatt redundant in jeder Phase definiert zu werden.
*   **Kickstart-Funktion:** Sicherer Anlauf des Umluftlüfters durch eine 2-sekündige 50% PWM-Starthilfe beim Einschalten.
*   **Sicheres Scaling:** Der Benutzerbereich (1-100%) wird intern auf 20-100% PWM skaliert. Dies garantiert, dass der Lüfter niemals in einem zu schwachen Bereich betrieben wird, in dem er stehenbleiben könnte.
*   **Erhöhter Default:** Der Standardwert für die Umluft wurde auf 50% angehoben.

#### 🎨 Web-Interface (UI/UX)
*   **Eingabe-Stabilität:** Neue Schutz-Logik (`profiUserChange`, `growDayUserChange`) verhindert das Überspringen/Zurücksetzen von Werten während der Eingabe durch automatische Hintergrund-Updates.
*   **Intelligenter Licht-Zeitplan:** Nur noch die Startzeit (`Licht AN`) muss gewählt werden. Die Endzeit wird basierend auf der Phasendauer automatisch berechnet und dezent im UI angezeigt.
*   **Informations-Design:** Das rote Warn-Icon für Grow-Nachrichten wurde durch ein blaues Glühbirnen-Symbol ersetzt, um hilfreiche Tipps von Fehlermeldungen abzugrenzen.
*   **Fix Zeit-Picker:** Korrektur des Klick-Bereichs beim Uhren-Symbol durch optimierte CSS-Breiten und Ausrichtung.
*   **Taupunkt-Anzeige:** Der berechnete Taupunkt wird nun zuverlässig im Live-Status und auf der Info-Seite angezeigt.

#### 🔧 Stabilität & Sicherheit
*   **ToF-Reporting Fix:** Der Abstandswert wird nun aus dem Systemspeicher gelesen, was lückenlose Daten für MQTT und die Info-Seite ermöglicht, auch wenn der Sensor im Stromsparmodus ist.
*   **Bus-Synchronisierung:** Vollständige Thread-Safety für I2C-Aufrufe durch Flag-basierte Triggerung der Abstandsregelung.
*   **Hardware-Schutz:** Der minimale LED-Abstand ist hardwareseitig auf 50mm begrenzt und wird bereits bei der Eingabe im UI erzwungen.

## [V1.0.7] - 2026-02-20
### MQTT Standardisierung & Home Assistant Integration

Dieses Release optimiert die MQTT-Kommunikation nach modernen Home Assistant Standards und verbessert die Benutzererfahrung im Dashboard.

#### 🌐 MQTT & Smart Home
*   **Namens-Fix:** Doppeltes Präfix im Entitätsnamen entfernt (Behebung des "LisaPro-LisaPro" Namensschemas).
*   **HA Standards:** Unterstützung für `has_entity_name: true` zur sauberen Gruppierung von Entitäten unter dem Gerätenamen.
*   **Verfügbarkeits-Status:** Implementierung von Last Will and Testament (LWT). Das Gerät wird nun korrekt als `online` oder `offline` in Home Assistant angezeigt.
*   **Entitäts-Kategorien:** Zuweisung technischer Sensoren zur Kategorie `diagnostic` für ein übersichtlicheres Standard-Dashboard.
*   **Statistik-Support:** Einführung von State Classes (`measurement` und `total_increasing`) für Langzeit-Statistiken von Temperatur, Luftfeuchtigkeit und Energieverbrauch (falls vorhanden).
*   **Native Update Entität:** Implementierung einer `update` Entität für Home Assistant. Firmware-Updates können nun direkt über das HA-Dashboard per Knopfdruck ("Installieren") gestartet werden.
*   **Anzeige-Präzision:** Hinzufügen von `suggested_display_precision` für eine einheitliche und saubere Darstellung der Messwerte.

## [V1.0.6] - 2026-02-19
### Hardware-Erkennung, LED-Signalisierung & Hostname-Anpassung

Verbesserung der Systemstabilität bei fehlender Hardware, visuelles Feedback für den AP-Modus und Identifizierung im Netzwerk.

#### 🚀 Neue Features
*   **Intelligente Hardware-Erkennung (TMC2209):** Das System erkennt nun beim Start automatisch, ob ein Stepper-Controller angeschlossen ist. Fehlende Hardware führt nicht mehr zum "Hängenbleiben" des Boot-Vorgangs.
*   **Visuelles AP-Feedback:** Wird der Access Point manuell über den Reset-Button gestartet (5s halten), signalisiert die Status-LED dies nun durch **blaues Blinken** (500ms Takt).
*   **Eindeutiger Hostname:** Das Gerät meldet sich nun standardmäßig mit `LisaPro-[MAC]` (z.B. `LisaPro-A1B2`) beim Router an, anstatt des generischen Namens `ESP32`.
*   **Konfigurierbarer Hostname:** Der Name für mDNS und DHCP kann nun in den **Einstellungen** individuell angepasst werden.
*   **mDNS Zugriff:** Die Box ist im Browser nun über `http://LisaPro-[MAC].local` (bzw. den gewählten Namen) erreichbar.

#### 🔧 Verbesserungen
*   **Performance-Optimierung (Status-Abfragen):** Die Abfrage des Systemstatus blockiert den Haupt-Loop nicht mehr durch unnötige UART-Abfragen, wenn kein Stepper-Controller erkannt wurde.
*   **Sicherheits-Guards:** Homing-Routinen und automatische Abstandsregelung werden bei fehlender Hardware sofort übersprungen, um Endlosschleifen zu vermeiden.
*   **Web-Konfiguration:** Der Standardwert für den "Seed-Namen" wurde auf ein leeres Feld gesetzt, um das Speichern irrelevanter Standarddaten ("Northern Lights") während der Erstinbetriebnahme zu vermeiden.
*   **Dynamische Links:** Erfolgsmeldungen im Web-Interface zeigen nun automatisch den korrekten Link zum Gerät an, basierend auf dem gewählten Hostnamen.
*   **Setup-Flow:** Der Inbetriebnahme-Assistent erkennt den konfigurierten Namen und bietet am Ende den passenden Link zur Weiterleitung an.

## [V1.0.5] - 2026-02-19
### Performance-Optimierung & Erweiterte Tür-Logik

Dieses Release fokussiert sich auf die Stabilisierung der Regelstrategie, eine intelligentere Reaktion auf Tür-Interaktionen und die Behebung kritischer Anlauf-Probleme der Lüfter.

#### 🔧 Bugs behoben
*   **Sofortige Annäherung:** Triggert jetzt eine sofortige LED-Annäherung, wenn ein Grow gestartet wird (neu oder nach Boot) oder wenn die Tür geschlossen wird (nur während eines aktiven Grows).
*   **Tür-Zustandserkennung:** Korrektur der Anzeige/Erkennung des Türzustands, wenn der Grow gestoppt oder pausiert ist.
*   **Erhöhte Entprellzeit:** Die Zeitspanne, die der Tür-Pin stabil bleiben muss, bevor ein Zustandswechsel akzeptiert wird, wurde von 50 ms auf **200 ms** erhöht.
*   **Lüfter-Anlauf Fix:** Behebung eines Fehlers, bei dem die Abluft-Lüfter (FAN1 & 2) beim Start der Regelung bei 0% PWM blieben, obwohl ein "Lüfter Min (Tag/Nacht)" Wert hinterlegt war.

#### 📈 Regelstrategie verbessert
*   **Stabilität des Regeltakts:** Die Steuerung wurde auf eine feste Frequenz gedrosselt. Dies verhindert "Einfrieren" der Berechnungen durch die extrem hohe Taktrate des Prozessors.
*   **Anlauf-Blockade gelöst:** Entfernung einer minimalen Schwelle, die verhinderte, dass Lüfter ihren sanften Anlauf aus dem Stillstand heraus starten konnten.
*   **Intelligente Priorisierung:** Neusortierung der Sicherheitsfunktionen (z. B. bei extremer Feuchtigkeit/Hitze). Der jeweils höchste Leistungsbedarf gewinnt nun automatisch, ohne gegenseitige Blockade.
*   **Permanenter Klima-Abgleich:** Das System prüft nun kontinuierlich, ob Außenluft tatsächlich zur Verbesserung des Innenklimas beitragen kann, bevor die Lüfterleistung unnötig erhöht wird.
*   **Verstärkte Reaktionskraft:** Die grundlegende Reaktion auf Abweichungen wurde spürbarer eingestellt, sodass das System früher und entschlossener eingreift.
*   **Dynamische Anpassung:** Erhöhung der Geschwindigkeit, mit der Lüfter ihre Drehzahl ändern dürfen, für eine lebendigere Regelung.

#### ✨ Neuerungen
*   **Automatisches Parken:** Das LED-Panel fährt nun automatisch nach oben, sobald der Grow gestoppt wird.
*   **Interaktive Tür-Maßnahmen:** Neue Optionen beim Öffnen der Tür:
    *   Regelung pausieren.
    *   Beleuchtung EIN (Arbeitslicht 10%, auch bei inaktiver Regelung).
    *   Pumpe AUS.
    *   LED-Panel anheben (10cm) für besseren Zugriff.

---

## [V1.0.4] - 2026-02-17
### Erweiterte Pumpen- & Lüftersteuerung

Dieses Release führt phasenabhängige Einstellungen für die Luftpumpe und den LED-Umluftlüfter ein und optimiert die Stabilität der Web-Oberfläche.

#### 🚀 Kernfunktionen & Features
*   **Pumpensteuerung (Luft):** Die Luftpumpe kann nun individuell pro Phase (Keimling, Wachstum, Blüte) im Zeitplan aktiviert oder deaktiviert werden.
*   **Umluft-Lüfter (LED) implementiert:** Der Lüfter an Klemme LOAD1 (`fan3`) kann nun phasenweit geregelt werden. 
    *   *⚠️ ACHTUNG:* Der Betrieb an Klemme LOAD1 erfordert zwingend einen passenden LC-Filter.
*   **Optimierter Silent-Modus:** Der Silent-Modus wurde um dedizierte Einstellungen für den Umluft-Lüfter sowie eine Freigabe-Option für die Pumpe erweitert.

#### 🎨 Web-Interface (UI/UX)
*   **Live Status Redesign:** Vollständig überarbeitete Startseite mit logischer Gruppierung (Klima, Aktoren, Raum, System).
*   **Verbesserte Statusanzeigen:** Neue Live-Anzeige für Umluft-Lüfter und detaillierter Status für den Silent-Modus (Aktiv, Standby, Deaktiviert).
*   **Eingabevalidierung:** Absicherung aller Einstellungsfelder gegen ungültige Werte (0-100%, Min <= Max).
*   **Stabilitäts-Fix:** Behebung von Fehlern beim Speichern großer Konfigurations-JSONs durch optimiertes Buffering im Backend.

#### 🔧 Fehlerbehebungen & Optimierungen
*   **Fan 2 Parallelregelung:** Lüfter 2 wird nun korrekt angesteuert und läuft in der VPD-Regelung parallel zu Lüfter 1.
*   **Begriffsanpassung:** Konsistente Umbenennung von "Bewässerung" in **"Pumpe (Luft)"** im gesamten System.

---

## [V1.0.3] - 2026-02-14
### Optimierte Abstandsregelung & Sicherheit (ToF)

Dieses Release verbessert die Zuverlässigkeit der LED-Positionierung und schützt die Hardware vor Fehlfunktionen des Distanzsensors.

#### 🛡 Sicherheit & ToF-Sensorik
*   **Sicherheits-Stopp bei Sensorfehlern:** Die LED-Fahrt zur Pflanze wird nun sofort unterbrochen, wenn der ToF-Sensor ungültige Werte (z. B. -1 für "Out of Range") liefert. Dies verhindert unkontrollierte Bewegungen bei Sensorausfall.
*   **Fehler-Diagnose:** Tritt während einer aktiven Anpassung oder beim Startup ein Sensorfehler auf, wird dies nun explizit als ERROR in der seriellen Konsole ausgegeben.
*   **Erweitertes Startup-Zeitfenster:** Das Timeout für die sanfte Annäherung beim Systemstart wurde von 30 auf **40 Sekunden** erhöht, um auch bei großen Distanzen oder langsameren P-Regelungs-Geschwindigkeiten sicher das Ziel zu erreichen.

#### 🔧 Sensorik & Hardware
*   **Tür-Entprellung:** Die Erkennung des Türzustands wurde durch eine 50ms Software-Entprellung stabilisiert, was Fehlauslösungen durch mechanische Schwingungen oder elektrische Störungen verhindert.

#### 🌐 MQTT & Update-System
*   **MQTT-Stabilität:** Der MQTT-Sendepuffer wurde auf 3072 Bytes erhöht, um auch bei umfangreichen Status-JSONs Datenverlust zu vermeiden.
*   **Update-Status Fix:** Der binäre Update-Sensor in Home Assistant wurde repariert (Key-Flattener & Template-Optimierung).
*   **Automatischer Update-Check:** Die LisaPro prüft nun alle **6 Stunden** (statt täglich) auf neue Firmware-Versionen, sobald eine Internetverbindung besteht.

---

## [V1.0.2] - 2026-02-12
### System-Monitoring & Update-Fixes

Dieses Release behebt Probleme beim Update-Vorgang und erweitert das System-Monitoring um interne Chip-Diagnosen.

#### 🔧 Update-System & Stabilität
*   **Update-UI Refresh Fix:** Die Update-Seite erkennt nun zuverlässig den Neustart des Geräts (via Uptime-Check), auch wenn die Firmware-Version nach einem fehlerhaften Flash-Versuch gleich geblieben ist.
*   **Log-Filterung:** Doppelte Einträge im Update-Log ("Spam") werden nun unterdrückt.
*   **Robustes Firmware-Handling:** Der Update-Prozess im Backend prüft nun strikt die Integrität der geschriebenen Daten (`Update.end()` Prüfung).
*   **Build-Automation:** Das Skript `make_tar.ps1` erzwingt nun immer einen Neu-Build der Firmware, um sicherzustellen, dass Versionsänderungen garantiert im Paket landen.

#### 📊 Monitoring & MQTT
*   **Interne Chip-Temperatur:** Integration des internen ESP32-S3 Temperatursensors zur Überwachung der System-Gesundheit.
*   **Info-Seite:** Anzeige der Chip-Temperatur auf der `/info` Seite hinzugefügt.
*   **MQTT-Fix:** Der Binär-Sensor für verfügbare Updates in Home Assistant (`update_verfugbar`) wurde repariert und zeigt nun korrekt den Status an.
*   **MQTT-Erweiterung:** Neuer Sensor für die Chip-Temperatur via MQTT hinzugefügt.

---

## [V1.0.1] - 2026-02-12
### Web-UI Redesign & Stabilitäts-Updates

Dieses Update konzentriert sich auf die Verbesserung der Benutzererfahrung im Web-Interface und eine robustere Netzwerk-Konfiguration.

#### 🎨 Web-Interface (UI/UX)
*   **Modernisierte Update-Seite:** Neues Design mit Fortschrittsbalken, Echtzeit-Log-Fenster und automatischer Anzeige der Versions-Highlights direkt aus dem lokalen Changelog.
*   **Optimierte Einstellungen:** Layout für Desktop-Nutzung verbessert (Grid-System). Buttons ohne Unterstreichungen für einen saubereren Look.
*   **Interaktiver Inbetriebnahme-Assistent:** Der Reset des Setups erfolgt nun über einen Bestätigungs-Dialog mit klarer Funktions-Übersicht (WLAN-Reset, Kalibrierung von ToF/RTC).
*   **Begriffs-Korrektur:** Alle Referenzen auf nicht vorhandene Hardware (Waage) im Setup entfernt.

#### 🔧 System & Netzwerk
*   **AP-Persistence:** Im Setup-Modus bleibt der Access Point nun dauerhaft aktiv, auch wenn eine Verbindung zum Heim-WLAN besteht. Dies verhindert den Verbindungsverlust während der Einrichtung.
*   **Changelog-Integration:** Die `CHANGELOG.md` wird nun automatisch auf den ESP32 synchronisiert und ist direkt über das Web-Interface (`/CHANGELOG.md`) abrufbar.
*   **API-Fixes:** Mehrere Kompilierfehler und Scope-Probleme in der Web-Steuerung (`web_ctrl.cpp`) behoben.

#### 🛠 Build & Automation
*   **Build-Skripte:** Automatischer Export des Changelogs in die Daten-Ordner (`data/` und `www/`) vor dem Packen des Release-Tars oder Factory-Bins integriert.

---

## [V1.0.0] - 2026-02-11
### Initial Stable Release - LisaPro Edition

Dies ist das erste stabile Release der LuminaGrowX LisaPro Firmware. Dieses Release markiert den Übergang von der Testphase zur produktiven Nutzung mit einem vollständigen Funktionsumfang für die automatisierte Pflanzenzucht.

#### 🚀 Kernfunktionen (Core Features)
*   **Intelligente VPD-Steuerung:** Vollautomatisierte Regelung des Vapor Pressure Deficit (VPD) basierend auf dem aktuellen Wachstumsstadium. Unterstützung für Keimung (Seedling), Vegetationsphase und Blütephase mit individuellen Zielwerten.
*   **Präzise LED-Höhenverstellung:** Integration von TMC2209 Stepper-Treibern über UART. Ermöglicht flüsterleisen Betrieb (StealthChop) und präzise Positionierung der Beleuchtung. 
    *   *Spezial-Fix:* Eigens entwickelte `TMCTiny` Library zur Behebung von CRC-Kommunikationsfehlern.
    *   *Sicherheit:* Automatisches Homing (Referenzfahrt) und Schutz vor mechanischer Überlastung.
*   **Fortschrittliches Licht-Management:** 0-10V LED-Dimmen via GP8211 DAC. Unterstützung für sanfte Übergänge (Fading) sowie Sonnenaufgangs- und Sonnenuntergangs-Simulationen.
*   **Klima-Sensorik:** Dual-SHT41 Support für präzise Temperatur- und Luftfeuchtigkeitsmessung im Innen- und Außenbereich der Box.
*   **Abstandsmessung:** VL53L0X Time-of-Flight (ToF) Sensor zur Überwachung des Abstands zwischen Canopy (Pflanzendecke) und Lichtquelle.

#### 🌐 Konnektivität & Interface
*   **Modernes Web-UI:** Komplett neues Frontend im "Glasmorphismus"-Design basierend auf Pico CSS. Optimiert für Desktop und mobile Endgeräte.
*   **Echtzeit-Überwachung:** Status-Updates via WebSockets für verzögerungsfreie Anzeige von Sensordaten und Aktuator-Zuständen.
*   **WhatsApp Benachrichtigungen:** Integration von CallMeBot. Erhalte Statusberichte und Warnungen bei Grenzwertüberschreitungen direkt auf dein Smartphone.
*   **MQTT Integration:** Vollständige Unterstützung für Smart-Home-Systeme (wie Home Assistant). Übertragung aller Sensordaten und Steuerung wichtiger Funktionen via MQTT.
*   **Interaktives Setup:** Geführter Erst-Einrichtungsassistent (Captive Portal), der WLAN, Zeit (RTC) und Hardware-Komponenten kalibriert.

#### 🛠 System & Wartung
*   **Duales Update-System:**
    *   **OTA Update (.tar):** Einfaches Einspielen von Firmware- und Web-Assets über das Web-Interface ohne Datenverlust.
    *   **Factory Image (.bin):** Bereitstellung eines Single-Binary-Images für die Erstinstallation via Web-Flasher (USB).
*   **NVS Configuration:** Alle Einstellungen (Phasenpläne, Netzwerkdaten, Kalibrierwerte) werden sicher im nicht-flüchtigen Speicher (NVS) des ESP32-S3 abgelegt.
*   **Health Monitoring:** Kontinuierliche Überprüfung aller Hardware-Module (I2C-Busse, Sensoren, Aktuatoren) mit Fehlermeldungen im Web-Interface.
*   **RTC-Management:** Unterstützung für DS3231/DS1307 Echtzeituhren mit automatischer Synchronisierung via Internetzeit (SNTP).

#### 🔌 Hardware-Belegung (ESP32-S3)
*   **UART Stepper:** TX=17, RX=18 (TMC2209).
*   **I2C Busse:** Haupt-Bus (SDA=1, SCL=2), Zweiter Bus (SDA=19, SCL=20).
*   **Lüfter:** PWM-Steuerung für bis zu 3 Lüfterinstanzen (Abluft, Umluft).
*   **Eingänge:** Digitale Überwachung für Tür-Kontakt und Wasserstandssensor.

---
*Hinweis: Für ein Update von einer Vorversion laden Sie bitte die `LuminaGrowX_Update.tar` über die [Update Seite](http://luminagrowx.local/update) hoch.*
