# LuminaGrowX Project Context for Gemini

## 1. Project Overview
**Project Name:** LuminaGrowX_TMC_Lib
**Target Hardware:** ESP32-S3 (esp32-s3-devkitc-1-n16r8v)
**Framework:** PlatformIO / Arduino
**Goal:** Automated Growbox Controller ensuring optimal environmental conditions (VPD, Light, Airflow) for plant growth stages.

## 2. Grow Process & Profi-Modus
Das System unterstützt zwei Arten der Prozesssteuerung:
- **JSON-Ablauf:** Automatisierung via `/littlefs/grow_ablauf.json`. Werte für LED und Abstand werden linear zwischen Phasen-Tagen interpoliert.
- **Profi-Modus (NEU):** Vollständige manuelle Übersteuerung der JSON-Logik. Erlaubt die Konfiguration von 16 Parametern (z.B. `ledStart/End`, `distStart/End`, `dayStart/End`) pro Phase direkt im UI.
- **VPD-Rampe (optional, beide Modi):** `vpdMinStart/vpdMaxStart` → `vpdMin/vpdMax` über `vpdRampDays` ab Phasenbeginn (`vpd_calc::rampVpdBand`), 0 Tage = aus. Im Profi-Modus endet sie spätestens mit der Phase (UI und API begrenzen). `PhaseModeSettings` nur am Ende erweitern, da der NVS-Blob über das Präfix migriert wird.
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
- **Sprache:** Code-Kommentare und UI-Texte immer auf Deutsch.
- **Seiten:** `/` Übersicht (Live + Start/Stopp Grow/Trocknung), `/grow` (Pflanze & Topf, Licht & Phasen/Profi, Tür-Aktionen, Silent, Trocknungs-Parameter), `/settings` (WLAN, MQTT, Benachrichtigung, Uhrzeit, Hardware inkl. LC-Filter/Gehäuse/ToF/Vernebler, Logs, Wartung), `/info` (System/Diagnose), `/update`, `/setup` (Assistent).
- **Gemeinsame Basis:** `data/app.css` (Design-System, Dark/Light) und `data/app.js` (`window.LGX`: Kopf/Navigation, Live-Status per WebSocket mit Polling-Rückfall, `api/post/run`, `toast`, `modal/confirm`, `validate`, `track`, `chart`). Jede Seite definiert nur `window.pageInit`. Keine externen Abhängigkeiten (muss im AP-Modus offline laufen).
- **Eingaben:** Grenzen stehen als `min/max/step` im HTML (±-Tasten über `data-step`), Querprüfungen über `el._check`. `LGX.track(card, saveBtn)` aktiviert Speichern nur bei Änderungen, warnt beim Verlassen und verhindert, dass Live-Updates Eingaben überschreiben (ersetzt die früheren `*UserChange`-Flags). Destruktive Aktionen immer über `LGX.confirm`.
- **Licht-Zeitplan:** Nur Startzeit (`Licht AN`) wird gewählt; Endzeit = Start + `lightHours` (Profi) bzw. Lichtdauer aus `/grow_ablauf.json` (Standard-Ablauf).
- **Icons:** Glühbirnen-Symbol (`msg`) in Info-Farbe für Grow-Nachrichten statt Warn-Icon.

### Auslieferung (ESP32-ressourcenschonend)
- Web-Assets werden beim Bauen gzip-komprimiert: `tools/pio_web_gzip.py` (buildfs/uploadfs) und `tools/make_tar.ps1` (OTA-Paket). Quellen bleiben unkomprimiert in `data/`.
- Der Server liefert `<datei>.gz` mit ETag aus (304 bei unverändertem Inhalt). Liegen `x` und `x.gz` nebeneinander, entfernt die Firmware beim Start bzw. beim OTA-Entpacken die veraltete Variante.
- Neue Seiten/Assets brauchen eine explizite Route in `WebCtrl::setupRoutes_()` (kein `serveStatic`, damit Logs/Konfig nicht öffentlich sind).

## 6. Update & Connectivity
- **Internet-Probe:** Die Internetverbindung wird via Google-204 geprüft. Ein Statuswechsel zu "Offline" erfolgt erst nach 3 aufeinanderfolgenden Fehlversuchen (Timeout 3s), um WLAN-Jitter zu filtern.
- **Update-Synchronisierung:** Manuelle Update-Checks via API/Web-UI aktualisieren sofort die globalen Status-Flags (`latestKnownHasUpdate_`), damit das UI-Badge und die MQTT-Entitäten ohne Verzögerung reagieren.
