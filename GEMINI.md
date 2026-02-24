# LuminaGrowX Project Context for Gemini

## 1. Project Overview
**Project Name:** LuminaGrowX_TMC_Lib
**Target Hardware:** ESP32-S3 (esp32-s3-devkitc-1-n16r8v)
**Framework:** PlatformIO / Arduino
**Goal:** Automated Growbox Controller ensuring optimal environmental conditions (VPD, Light, Airflow) for plant growth stages.

## 2. Dynamic Grow Process (Neu)
Das System nutzt eine JSON-gesteuerte Automatisierung für den gesamten Lebenszyklus der Pflanze.
- **Source of Truth:** `/littlefs/grow_ablauf.json` (im Code als `/grow_ablauf.json` angesprochen).
- **Interpolation:** Werte für LED-Intensität, VPD-Bereich und LED-Abstand werden zwischen `dayStart` und `dayEnd` linear interpoliert (Rampen-Funktion).
- **Auto-Annäherung:** Bei jedem Start des Grows oder bei einer manuellen Alterskorrektur (UI) wird sofort eine neue LED-Abstandsregelung (Annäherung) getriggert.
- **Phasen:** "Seedling", "Vegetative", "Flowering".
- **Messages:** Das UI zeigt tägliche Nachrichten an (`startMessage` am ersten Tag, `endMessage` am letzten Tag, sonst `message`).
- **Abluft/Umluft:** Dynamische Limits für Abluft (`fanExhaustMin/Max`) und fester Wert für Umluft (`fanCirc`) pro Phase.
- **Photoperiode:** `lightHours` definiert die Dauer; die "Licht AUS"-Zeit wird basierend auf der vom User eingestellten "Licht AN"-Zeit automatisch berechnet.

## 3. Architecture & Code Structure
- **`lib/grow_process`:** Parser und Interpolations-Logik für die JSON-Ablaufsteuerung.
- **`lib/plant_ctrl`:** Kern-Regelung. Priorisiert `dynamic*`-Variablen (aus JSON), falls diese nicht `NAN` sind.
- **`lib/web_ctrl`:** Synchronisiert den Controller alle 60s mit den berechneten Werten des aktuellen Grow-Tages. Prüft vor ToF-Abfragen, ob dieser aktiv ist (`isOk`), um I2C-Bus-Hänger zu vermeiden.
- **`data/index.html`:** Enthält eine `#growMsgBox` zur Anzeige der prozesstypischen Hinweise.

## 4. Hardware Specifics & Known Issues (Memories)
### TMC2209 Stepper Driver
- **UART Communication:** Pins TX=17, RX=18. Erfordert 1kΩ Resistor Y-Kabel.
- **Library:** `TMCTiny` mit bitweiser CRC-Fix.
- **Motor Direction:** `AXIS_UP_DIR_ = -1` (Workaround für Hardware-Verkabelung).

### I2C / Pin Conflicts
- **I2C2 Conflict:** Pin 20 (Vorsicht bei ESP32-S3 USB D+).
- **ToF & RTC Conflict:** Der VL53L0X (ToF) teilt sich `Wire1` mit der RTC. Zur Vermeidung von Bus-Hängern wird der ToF via **XSHUT (Pin 14)** nur bei Bedarf (Justierung oder 60s-Intervall-Messung) eingeschaltet und danach sofort deaktiviert.

### Sensors & Actuators
- **SHT41:** Klima-Sensoren (Innen/Außen).
- **GP8211 (DAC):** LED-Dimmung 0-10V.
- **ToF (VL53L0X):** Distanzmessung zum Blätterdach. Nutzt aktives Power-Management via XSHUT.

## 5. Interaction Guidelines
- **Sprache:** Code-Kommentare immer auf Deutsch verfassen.
- **Workflow:** Bei Änderungen an JSON oder HTML/CSS muss `uploadfs` ausgeführt werden.
