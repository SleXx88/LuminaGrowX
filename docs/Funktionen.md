# Was die Software macht

Die LisaPro führt eine Pflanze vom Keimling bis zur Ernte und trocknet sie danach. Licht, Abstand der LED, Abluft und Umluft stellt sie selbst ein. Man startet einen Grow, gibt Sorte und Topf an und schaut ab und zu nach. Alles Weitere regelt die Box. Diese Seite erklärt, was dabei im Hintergrund passiert.

## Der Grow-Ablauf

Ein Grow besteht aus drei Phasen. Für jede Phase gibt der Standard-Ablaufplan Lichtstärke, Lichtdauer, Abstand der LED zur Pflanze und das Ziel für den VPD vor. LED und Abstand steigen innerhalb einer Phase jeden Tag ein Stück, die Box rechnet den Tageswert linear zwischen Anfang und Ende der Phase aus.

![Standard-Ablauf: LED, Abstand und VPD über 90 Tage](img/ablauf.svg)

| Phase | Tage | Licht | LED | Abstand | VPD-Ziel |
|---|---|---|---|---|---|
| Keimling | 1–6 | 18 h | 15 % | 50 mm | 0,40–0,70 kPa |
| Wachstum | 7–23 | 18 h | 22 → 52 % | 80 → 100 mm | 0,80–1,00 kPa |
| Blüte | 24–90 | 12 h | 52 → 92 % | 100 → 120 mm | 0,90–1,20 → 1,00–1,35 kPa |

Der Ablauf steht in [`data/grow_ablauf.json`](../data/grow_ablauf.json). In der Weboberfläche wählt man nur die Uhrzeit, zu der das Licht angeht. Das Ende ergibt sich aus der Lichtdauer der Phase. Morgens und abends dimmt die LED 20 Minuten lang hoch bzw. herunter.

Nachts senkt die Box das VPD-Ziel etwas ab, weil die Pflanze ohne Licht weniger verdunstet: im Keimling um 0,10 kPa, im Wachstum um 0,22 kPa und in der Blüte um 0,08 kPa.

In der Blüte steigt das VPD-Ziel in den ersten 14 Tagen langsam von 0,90–1,20 auf 1,00–1,35 kPa. So springt das Klima beim Phasenwechsel nicht.

### LED-Anpassung

Wem die Lichtstärke des Ablaufs zu viel oder zu wenig ist, der kann sie unter *Grow › Licht & Phasen* zwischen −30 % und +10 % anpassen. Die Anpassung bezieht sich immer auf das Tagessoll. Bei −10 % und einem Tagessoll von 60 % gibt die LED 54 %. Der Verlauf über die Phasen bleibt dadurch erhalten. Die Einstellung lässt sich auch aus Home Assistant ändern.

### Profi-Modus

Der Profi-Modus ersetzt den Standard-Ablauf durch eigene Werte je Phase: Phasentage, LED am Anfang und Ende, Abstand, Lichtdauer, Sonnenauf- und -untergang, VPD-Band mit optionaler Rampe sowie Grenzen für die Abluft. Die Phasentage bleiben lückenlos. Verschiebt man das Ende einer Phase, rückt die nächste mit.

### Blüte über die Pflanzenhöhe

Im Standard-Ablauf kann die Blüte früher beginnen, sobald die Pflanze hoch genug ist: Indica ab 13 cm, Sativa ab 10 cm. Die Höhe muss dafür einige Minuten stabil gemessen werden. Umgestellt wird um Mitternacht, der Ablauf springt dann auf den ersten Blütetag.

Die LED springt dabei nicht auf den Startwert der Blüte. Sie behält die Leistung, die sie gerade hat, und steigt von dort bis zum Ende der Blüte auf 92 %.

### Legal-Mode

Der Legal-Mode begrenzt die LED ab dem 16. Blütetag auf 70 %. Damit soll die Ernte unter 50 g bleiben.

## Klima und Abluft

### Blatt-VPD statt Luft-VPD

Der VPD (Dampfdruckdefizit) sagt, wie stark die Luft der Pflanze Wasser entzieht. Er hängt von der Temperatur am Blatt ab, nicht von der Lufttemperatur am Sensor. Die Box schätzt die Blatttemperatur deshalb:

```
T_Blatt = T_Luft + LED-Leistung × 1,8 − Verdunstungskühlung + Höhenunterschied × 0,03 × LED-Leistung
```

Die LED wärmt das Blatt, die Umluft kühlt es über die Verdunstung. Der Höhenunterschied zwischen Sensor und Pflanzenspitze zählt nur bei eingeschalteter LED, weil die Luft sonst gleichmäßig warm ist. Geregelt wird auf diesen Blatt-VPD. Den einfachen Luft-VPD zeigt die Box zum Vergleich trotzdem an.

### Wie die Abluft regelt

Die Box hat keinen aktiven Zuluft-Lüfter. Frische Luft kommt passiv unten herein, wenn oben die Abluft läuft. Abluft macht die Luft in der Box trockener und erhöht damit den VPD. Senken kann die Box den VPD nur, indem sie die Abluft zurücknimmt und die Pflanze die Luft wieder befeuchtet.

- Ein PI-Regler hält den Blatt-VPD im Zielband. Der I-Anteil wird nur einmal pro Minute nachgeführt, weil die kleine Box träge reagiert.
- Abluft aus ist ein normaler Zustand. Schon eine kleine Dauerabluft kann die Box übertrocknen.
- Die beiden Abluftlüfter teilen sich die Last, das ist leiser als ein Lüfter mit hoher Drehzahl. Der zweite schaltet ohne Luftsprung zu. Welcher Lüfter führt, wechselt jeden Tag.
- Ist die Luft draußen feuchter als drinnen, bringt Abluft nichts. Die Box hält die Lüfter dann zurück.

### Feuchte und Schimmelschutz

Zusätzlich zum VPD achtet die Box auf die Luftfeuchte:

| Phase | Feuchte-Grenze | Mindestabstand zum Taupunkt |
|---|---|---|
| Keimling | 80 % | 2 °C |
| Wachstum | 65 % | 5 °C |
| Blüte | 62 % | 7 °C |

Steigt die Feuchte über die Grenze oder kommt die Temperatur dem Taupunkt zu nahe, läuft die Abluft stärker, auch wenn der VPD noch passt. Ab 82 % Feuchte läuft sie in jeder Phase deutlich hoch.

Wird es zu warm, nimmt die Box ab 30 °C die LED um 5 % zurück und gibt ab 31 °C mehr Abluft.

### Umluft

Der Lüfter an der LED bewegt die Luft an den Blättern. Er läuft in allen Phasen mit derselben Leistung, Standard ist 50 %. Regelbar ist er nur mit dem LC-Filter-Addon: Nach 2 Sekunden Anlauf mit 50 % werden 1–100 % auf 20–100 % PWM umgesetzt. Ohne Addon kennt er nur an und aus.

### Vernebler und Luftpumpe

Der Vernebler ist optional und gehört nicht zur Grundregelung. Liegt der VPD eine einstellbare Zeit lang über dem Ziel, schaltet er ein. Er läuft mindestens eine Mindestzeit, bis der VPD wieder im Zielband liegt, und macht danach eine Pause. Bei hoher Feuchte bleibt er aus. Die Luftpumpe für das Wasser im Topf lässt sich je Phase ein- und ausschalten.

## LED-Abstand und Pflanzenhöhe

Ein Schrittmotor fährt die LED an einer Spindel auf und ab. Ein Abstandssensor (VL53L0X) unter der LED misst, wie weit die Pflanzenspitze entfernt ist. Die Box hält so den Abstand aus dem Ablauf ein, auch während die Pflanze wächst.

- **Mindestabstand:** Näher als 50 mm kommt die LED der Pflanze nie.
- **Wann nachgefahren wird:** um 0, 4, 8, 12, 16 und 20 Uhr, beim Einschalten des Lichts, beim Start eines Grows, nach einer Korrektur des Grow-Tages, beim Wechsel des Profi-Modus und wenn die Tür geschlossen wird.
- **Messbereich:** Der Sensor misst verlässlich zwischen 50 und 250 mm ab der LED-Fläche. Weiter weg erfasst sein Messkegel Erde und Topfrand statt der Spitze.
- **Messfahrt:** Unter *Einstellungen › Hardware* gibt man die echte Pflanzenhöhe ein, und die LED fährt von 250 bis 60 mm über der Pflanze ab. Die Box vergleicht dabei den gemessenen Abstand mit der Motorposition und berechnet daraus zwei Korrekturwerte, je einen für nahe und für weite Abstände. Alle Messfahrten landen in einem eigenen Log, damit sich über viele Grows feste Korrekturen ableiten lassen.
- **LED-Position je Box:** Toleranzen beim Zusammenbau gleicht ein Wert von ±30 mm aus. Man misst dafür einmal den Abstand von der LED-Fläche bis zum Topfrand.

### Pflanzenhöhe und Wuchshöhe

Aus Motorposition, Abstand, Gehäusehöhe und Topf rechnet die Box die Pflanzenhöhe aus. Die gemessene Höhe schwankt über den Tag um 10 bis 15 mm. Nach Licht aus hängen die Spitzen etwas, nachts streckt sich die Pflanze wieder.

Für Home Assistant gibt es deshalb zusätzlich die **Wuchshöhe**:

- Sie folgt der Höhe nur in der Lichtphase und frühestens eine Stunde nach Licht an.
- Nachts und bei offener Tür hält sie ihren Wert.
- Ist die Pflanze nach dem Schließen der Tür deutlich niedriger, etwa nach dem Toppen, übernimmt sie sofort die neue Höhe und steigt von dort weiter. Deutlich heißt mindestens 20 mm, nachts 30 mm.
- Liegt die Höhe in der Lichtphase zwei Stunden lang 15 mm oder mehr darunter, übernimmt die Wuchshöhe den neuen Wert ebenfalls.

Aus der Höhe entsteht außerdem ein Tagesverlauf über bis zu 90 Tage.

## Tür, Silent-Modus und Wasser

Ein Schalter erkennt, ob die Tür offen ist. Was dann passiert, legt man unter *Grow › Tür-Aktionen* fest:

- Regelung pausieren
- Arbeitslicht mit 10 % einschalten
- Luftpumpe ausschalten
- LED hochfahren, damit man an die Pflanze kommt
- Abstand nach dem Schließen neu anfahren

Der **Silent-Modus** begrenzt in einem einstellbaren Zeitfenster Abluft und Umluft, zum Beispiel nachts im Schlafzimmer. Wird es zu feucht, darf die Box trotzdem lauter werden.

Ein **Schwimmerschalter** meldet, wenn der Wasserstand im Tank zu niedrig ist. Gewarnt wird erst, wenn der Schalter einmal „OK“ gemeldet hat. So gibt es bei Boxen ohne Schalter keine falschen Warnungen.

## Trocknung

Nach der Ernte hängt man die Pflanze in die Box und startet die Trocknung. Die Box trocknet langsam und im Dunkeln nach der 60/60-Regel:

- Die Zielfeuchte sinkt in 10 Tagen von 60 % auf 56 %.
- Es läuft meist nur ein Abluftlüfter, mit höchstens 30 %.
- Ist es zu trocken, bleiben die Lüfter aus. Nach 60 Minuten Stillstand gibt es einen kurzen Frischluftstoß von 3 Minuten.
- Ab 68 % Feuchte greift der Schimmelschutz mit bis zu 60 % Abluft.
- Unter 15 °C und über 24 °C warnt die Box.

Jede Nacht um 3 Uhr schließt die Box für 45 Minuten die Abluft und misst, welche Feuchte sich einstellt. Diese Gleichgewichtsfeuchte (ERH) entspricht dem Wert, den ein Hygrometer später im Glas zeigt. Bei 62 % oder weniger sind die Blüten bereit für das Glas. Unter 55 % sind sie übertrocknet.

Die Trocknung stoppt nicht von selbst. Die Box hält die Bedingungen und meldet sich, wenn die Blüten fertig sind. Mit eingerichteter Benachrichtigung kommt dazu eine WhatsApp-Nachricht.

## Wenn etwas ausfällt

- **Klimasensoren:** Aussetzer bis 30 Sekunden überbrückt die Box. Fehlt danach nur der Innensensor, läuft die Abluft voll und der Vernebler bleibt aus. Licht, Tür und Abstand arbeiten weiter. Fehlen beide Sensoren, gehen LED und Lüfter aus.
- **LED von Hand fahren:** Die Dauerfahrt nach unten funktioniert nur, solange man die Taste hält. Kommt 500 ms lang keine neue Abstandsmessung, stoppt der Motor von selbst. Das gilt auch, wenn das Programm hängt. Während eines Grows ist die Fahrt von Hand gesperrt.
- **Netzwerk:** MQTT, Update-Suche, Benachrichtigungen und Statistik laufen im Hintergrund. Hängt das WLAN, regelt die Box trotzdem weiter.
- **Uhrzeit:** Eine Echtzeituhr mit Batterie hält die Zeit auch ohne Strom und ohne Internet.

## Logs

| Log | Inhalt |
|---|---|
| Grow-Log | Alle 10 Minuten eine Zeile mit Klima, VPD, Lüftern, LED, Abstand und Höhe, dazu Ereignisse wie Tür auf/zu oder Rückschnitt. Wird bei Bedarf rotiert. Daraus entsteht auch der Klimaverlauf in der Übersicht. |
| Diagnose-Log | Neustarts, Sensorfehler und andere technische Ereignisse |
| Kalibrier-Log | Alle Messfahrten, wird nie automatisch gelöscht |
| Höhenverlauf | Tagesmittel der Pflanzenhöhe |

Herunterladen und löschen lassen sich alle Logs unter *Einstellungen › Logs*. Die CSV-Dateien nutzen Semikolon und Dezimalkomma und lassen sich direkt in Excel öffnen.

## Datenschutz

Die Box braucht kein Konto und keine Cloud. Ins Internet geht sie nur für die Uhrzeit (NTP), für die Update-Suche bei GitHub, für WhatsApp-Nachrichten, falls eingerichtet, und für eine anonyme Nutzungsstatistik.

Die Statistik enthält eine zufällige Geräte-ID, die Firmware-Version, die Laufzeit, die WLAN-Signalstärke, die Chiptemperatur, den freien Speicher und die Gehäusegröße. Messwerte, Namen oder Netzwerkdaten sind nicht dabei. Abschalten lässt sie sich unter *Einstellungen › Wartung*.
