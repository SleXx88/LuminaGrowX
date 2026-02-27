# LuminaGrowX Project Context for Gemini

## 1. Project Overview
**Project Name:** LuminaGrowX_TMC_Lib
**Target Hardware:** ESP32-S3 (esp32-s3-devkitc-1-n16r8v)
**Framework:** PlatformIO / Arduino
**Goal:** Automated Growbox Controller ensuring optimal environmental conditions (VPD, Light, Airflow) for plant growth stages.

## 2. Grow Process & Profi-Modus
Das System unterstützt zwei Arten der Prozesssteuerung:
- **JSON-Ablauf:** Automatisierung via `/littlefs/grow_ablauf.json`. Werte für LED, VPD und Abstand werden linear zwischen Phasen-Tagen interpoliert.
- **Profi-Modus (NEU):** Vollständige manuelle Übersteuerung der JSON-Logik. Erlaubt die Konfiguration von 13 Rampen-Parametern (z.B. `ledStart/End`, `distStart/End`, `dayStart/End`) pro Phase direkt im UI.
- **Kaskadierung:** Das UI verknüpft Phasen-Tage lückenlos. Änderungen an `dayEnd` verschieben nachfolgende Phasen; `dayStart` korrigiert vorherige Phasen.
- **Auto-Annäherung:** Jede Änderung (Grow-Start, Alterskorrektur, Profi-Modus Toggle, Tür zu) triggert eine sofortige LED-Abstandsregelung.

## 3. Architecture & Centralized Control
- **`lib/plant_ctrl`:** Kern-Regelung. Berechnet interpolierte Sollwerte basierend auf dem Pflanzenalter (`currentGrowDay_`).
- **Globale Umluft:** Der LED-Lüfter (`fan3`) wird nun global gesteuert (Default 50%).
- **Kickstart & Scaling:** `fan3` startet bei Aktivierung für 2s mit 50% PWM (Starthilfe). Der User-Bereich 1-100% wird intern auf 20-100% PWM skaliert, um ein Stehenbleiben des Motors zu verhindern.
- **Thread-Safety:** Annäherungs-Trigger setzen das `pendingApproach_`-Flag, um I2C-Kollisionen zwischen Web-Server und Haupt-Loop zu vermeiden.

## 4. Hardware Specifics & Safety
### I2C / ToF (VL53L0X)
- **Power Management:** Aktivierung via XSHUT (Pin 14) nur bei Bedarf. 50ms Stabilisierungszeit nach Power-Up.
- **Reporting:** `lastTofMm()` Getter erlaubt das Auslesen des letzten Werts (MQTT/Info-Page) ohne Bus-Aktivität, auch wenn der Sensor schläft.
- **Safety:** Mindestabstand der LED zur Pflanze ist hardwarenah auf **50mm** begrenzt.

### Sensoren & Aktoren
- **Taupunkt:** Berechnung via Magnus-Formel im Backend; Anzeige im Live-Status und auf der Info-Seite.
- **Tür-Maßnahmen:** Konfigurierbare Aktionen (Pause, Arbeitslicht, Pumpe AUS, Panel Lift).

## 5. Interaction & UI Guidelines
- **Sprache:** Code-Kommentare immer auf Deutsch.
- **UI-Stabilität:** `profiUserChange` und `growDayUserChange` Flags verhindern das Überschreiten lokaler Eingaben durch Hintergrund-Updates.
- **Licht-Zeitplan:** Nur Startzeit (`Licht AN`) wird gewählt; Endzeit wird basierend auf `lightHours` automatisch berechnet und dezent angezeigt.
- **Icons:** Blaues Glühbirnen-Symbol (`msg`) für informative Grow-Nachrichten statt rotem Warn-Icon.
- **CSS:** `.warn-button` Klasse für orangefarbene Status-Buttons (Regelung pausiert).

## 6. Update & Connectivity
- **Internet-Probe:** Die Internetverbindung wird via Google-204 geprüft. Ein Statuswechsel zu "Offline" erfolgt erst nach 3 aufeinanderfolgenden Fehlversuchen (Timeout 3s), um WLAN-Jitter zu filtern.
- **Update-Synchronisierung:** Manuelle Update-Checks via API/Web-UI aktualisieren sofort die globalen Status-Flags (`latestKnownHasUpdate_`), damit das UI-Badge und die MQTT-Entitäten ohne Verzögerung reagieren.
