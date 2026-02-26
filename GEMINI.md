# LuminaGrowX Project Context for Gemini

## 1. Project Overview
**Project Name:** LuminaGrowX_TMC_Lib
**Target Hardware:** ESP32-S3 (esp32-s3-devkitc-1-n16r8v)
**Framework:** PlatformIO / Arduino
**Goal:** Automated Growbox Controller ensuring optimal environmental conditions (VPD, Light, Airflow) for plant growth stages.

## 2. Dynamic Grow Process
Das System nutzt eine JSON-gesteuerte Automatisierung für den gesamten Lebenszyklus der Pflanze.
- **Source of Truth:** `/littlefs/grow_ablauf.json`.
- **Interpolation:** Werte für LED-Intensität, VPD-Bereich und LED-Abstand werden zwischen `dayStart` und `dayEnd` linear interpoliert.
- **Auto-Annäherung:** Bei jedem Start des Grows, bei manueller Alterskorrektur oder nach dem Schließen der Tür wird eine neue LED-Abstandsregelung getriggert.
- **Tür-Maßnahmen:** Konfigurierbare Aktionen bei offener Tür: Regelung pausieren (Lüfter aus, LED auf Arbeitslicht 10%), Pumpe aus, LED-Panel 10cm anheben.

## 3. Architecture & Code Structure
- **`lib/plant_ctrl`:** Kern-Regelung. Behandelt VPD-Steuerung und ToF-basierte Abstandsregelung.
- **`lib/web_ctrl` / `data/index.html`:** UI-Synchronisierung. Zeigt "Regelung pausiert" in Orange auf dem START/STOP-Button an, wenn die Regelung aufgrund der Tür oder Fehlern aussetzt.
- **`main.cpp`:** Zentraler Loop. Die Regelung läuft mit ~10Hz. `health::state().control_paused` wird nur innerhalb des Controller-Updates zurückgesetzt, um UI-Flackern zu vermeiden.
- **Thread-Safety:** Annäherungs-Trigger (`triggerApproach()`) setzen nur ein Flag (`pendingApproach_`), das sicher im Haupt-Loop verarbeitet wird. Dies verhindert I2C-Kollisionen zwischen dem Webserver-Task und der Sensor-Abfrage.

## 4. Hardware Specifics & Known Issues (Fixed)
### TMC2209 Stepper Driver
- **UART Communication:** Pins TX=17, RX=18 (1kΩ Y-Kabel).
- **Library:** `TMCTiny` mit bitweiser CRC-Fix.
- **Motor Direction:** `AXIS_UP_DIR_ = -1`.

### I2C / ToF (VL53L0X)
- **XSHUT Management:** ToF wird via Pin 14 nur bei Bedarf aktiviert.
- **Stabilisierung:** Nach `tof->enable()` (XSHUT HIGH) ist eine Pause von 50ms nötig, bevor der I2C-Bus stabil ist.
- **Timeout:** Das ToF-Fehler-Timeout in der Regelung wurde auf **1000ms** erhöht, um Boot-Zeit + 200ms Messbudget (High Accuracy) sicher abzudecken.
- **Stale Data Fix:** `ToFCtrl::readRawMm()` wurde korrigiert, um nach einem Reset (`reinit`) keine alten Messwerte von vor dem Ausschalten zurückzugeben.

### Sensoren & Aktoren
- **SHT41:** Klima-Sensoren (Innen/Außen).
- **GP8211 (DAC):** LED-Dimmung 0-10V.

## 5. Interaction Guidelines
- **Sprache:** Code-Kommentare immer auf Deutsch verfassen.
- **Workflow:** Bei Änderungen an JSON oder HTML/CSS muss `uploadfs` ausgeführt werden.
- **UI-Anpassungen:** CSS-Klasse `.warn-button` nutzen für Status-Warnungen (umgeht `!important` von PicoCSS).
