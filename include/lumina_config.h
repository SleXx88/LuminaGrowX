// ==============================
// File: include/lumina_config.h
// ==============================
// LuminaGrowX - Zentrale Projektkonfiguration
// Pins, Phasen/Modi-Defaults, Licht-Zeitpläne, Regelparameter

#pragma once

#include <Arduino.h>
#include "vpd_calc.h"
#include "plant_ctrl.h"
#include "calib_config.h"
#include "debug_config.h"
// #include "env_ctrl.h" // war: nur für DayMode/PhaseModeSettings; ersetzt durch plant_ctrl

namespace lumina
{

  // --- Hardware-Pins ---
  namespace pins
  {
    // I2C-Bus 1
    constexpr int I2C1_SDA = 8;
    constexpr int I2C1_SCL = 9;

    // I2C-Bus 2
    constexpr int I2C2_SDA = 21;
    constexpr int I2C2_SCL = 47;
    constexpr uint32_t I2C2_FREQ = 100000; // 100 kHz

    // 4-Pin-Lüfter (PWM)
    constexpr uint8_t FAN_PWM_LED = 1;
    constexpr uint8_t FAN_PWM = 2;
    constexpr uint8_t FAN2_PWM = 7;
    
    // Tacho-Pins (optional)
    constexpr int8_t FAN_TACHO = 15;
    constexpr int8_t FAN2_TACHO = 16;

    // Weitere Hardware
    constexpr int CO2_MQ_VAL   = 4;      // Analog Input (ursprünglich, jetzt frei)
    constexpr int NEBULIZER_EN = 4;      // Digital Output: Vernebler MOSFET, HIGH=AN
    constexpr int TOF_XSHUT = 14;         // Output (Reset Pin für VL53L0X)
    constexpr int WATER_LEVEL_STATE = 40; // Digital Input
    constexpr int PUMP_EN = 41;           // Digital Output
    constexpr int LED_RGB = 48;           // Output

    // Stepper / TMC2209
    struct Stepper
    {
      static constexpr int STEP = 12;
      static constexpr int DIR = 11;
      static constexpr int EN = 10;
      static constexpr int DIAG = 13;
      static constexpr int UART_TX = 17; // MCU TX -> TMC PDN (RX)
      static constexpr int UART_RX = 18; // MCU RX <- TMC PDN (TX)
      static constexpr uint32_t UART_BAUD = 115200;
    };
  }

  // --- Netzwerk-/Boot-Konfiguration ---
  namespace netcfg
  {
    // AP-Mode-Reset-Pin: Beim Booten für AP-Mode gedrückt halten.
    // - Setze auf -1, um die Funktion zu deaktivieren.
    // - "AP_RESET_ACTIVE_HIGH": true, wenn der Pin aktiv HIGH ist; false für aktiv LOW (mit Pullup).
    // - "AP_RESET_HOLD_MS": Haltezeit in Millisekunden, damit der AP-Reset auslöst.
    constexpr int      AP_RESET_PIN          = 6;       // z.B. GPIO6
    constexpr bool     AP_RESET_ACTIVE_HIGH  = false;   // aktiv LOW (empfohlen mit Pullup)
    constexpr uint32_t AP_RESET_HOLD_MS      = 5000;    // 5 Sekunden
    constexpr uint32_t FACTORY_RESET_HOLD_MS = 10000;   // 10 Sekunden
  }

  // --- Startup-Optionen ---
  namespace startup
  {
    // Standardmäßig aus; zum Aktivieren in true ändern
    constexpr bool DO_STEPPER_HOME_ON_BOOT       = true; // Homing beim Booten durchführen
    constexpr bool DO_TOF_CALIBRATE_ON_BOOT      = false; // ToF-Offset laden/kalibrieren
    constexpr bool DO_APPROACH_MIN_DISTANCE_BOOT = true; // Nach Homing: blockierende Annäherung
  }

  // --- Phasen & Modi ---
  using PlantPhase = vpd_calc::GrowthStage; // Seedling, Vegetative, Flowering
  using DayMode = plant_ctrl::DayMode;      // Day, Night, NightSilent

  // --- LED/DAC-Konfiguration ---
  namespace ledcfg
  {
    // Spannung (Volt), die bei 1% LED ausgegeben wird.
    // 1.0f = Standard (1% -> 1V); kann z.B. auf 0.6f gestellt werden (1% -> 0.6V)
    constexpr float MIN_V_AT_1PCT = 1.0f;
  }

  // --- Licht-Zeitpläne (optional) ---
  using LightSchedule = plant_ctrl::LightSchedule;

  namespace schedule
  {
    // Hinweis: Beispiel – identisch für alle Phasen
    // { {onH, onM}, {offH, offM}, sunrise, sunset, useNightSilent, pumpEnabled }
    constexpr LightSchedule SEEDLING{{6, 0}, {0, 0}, 20, 20, false, false};
    constexpr LightSchedule VEGETATIVE{{6, 0}, {22, 0}, 20, 20, false, false};
    constexpr LightSchedule FLOWERING{{6, 0}, {18, 0}, 20, 20, false, false};
  }

  // --- Default-Parameter je Phase & Modus ---
  namespace defaults
  {
    // { DayStart, DayEnd, LEDStart, LEDEnd, DistStart, DistEnd, LightH, Rise, Set, VPDmin, VPDmax, FanExhMin, FanExhMax }
    constexpr plant_ctrl::PhaseModeSettings PHASE_MODE[3][3] = {
        // SEEDLING (Nur der erste Index [0][0] wird im Profi-Modus als Basis genutzt)
        {
            {1, 14, 20.0f, 40.0f, 100.0f, 100.0f, 18, 20, 20, 0.40f, 0.80f, 20.0f, 60.0f},
            {1, 14, 20.0f, 40.0f, 100.0f, 100.0f, 18, 20, 20, 0.40f, 0.80f, 20.0f, 60.0f},
            {1, 14, 20.0f, 40.0f, 100.0f, 100.0f, 18, 20, 20, 0.40f, 0.80f, 20.0f, 60.0f}
        },
        // VEGETATIVE
        {
            {15, 35, 40.0f, 70.0f, 100.0f, 100.0f, 18, 20, 20, 0.80f, 1.10f, 20.0f, 80.0f},
            {15, 35, 40.0f, 70.0f, 100.0f, 100.0f, 18, 20, 20, 0.80f, 1.10f, 20.0f, 80.0f},
            {15, 35, 40.0f, 70.0f, 100.0f, 100.0f, 18, 20, 20, 0.80f, 1.10f, 20.0f, 80.0f}
        },
        // FLOWERING
        {
            {36, 90, 70.0f, 100.0f, 140.0f, 140.0f, 12, 20, 20, 1.15f, 1.45f, 20.0f, 90.0f},
            {36, 90, 70.0f, 100.0f, 140.0f, 140.0f, 12, 20, 20, 1.15f, 1.45f, 20.0f, 90.0f},
            {36, 90, 70.0f, 100.0f, 140.0f, 140.0f, 12, 20, 20, 1.15f, 1.45f, 20.0f, 90.0f}
        }};
  }

  // --- Trocknungsmodus (Defaults, per UI änderbar -> NVS "drying") ---
  // Langsame, schonende Trocknung nach der "60/60"-Praxisregel: ca. 60 % RH, 15-21 °C,
  // dunkel, sanfte Luftbewegung. Die Abluft läuft so wenig wie möglich und meist nur
  // mit dem (täglich wechselnden) Lead-Lüfter. Zu trocken -> Lüfter aus, nur kurze
  // Frischluft-Pulse. Ein täglicher Feuchte-Check (Abluft zu) misst die Gleichgewichts-
  // feuchte (ERH) der Blüten: <= 62 % entspricht dem Hygrometer-Wert im Curing-Glas.
  namespace drying
  {
    constexpr float    LED_PERCENT        = 0.0f;   // Trocknung im Dunkeln

    constexpr uint16_t TARGET_DAYS        = 10;     // Zieldauer [Tage] (danach: Halten)
    constexpr float    RH_START           = 60.0f;  // Zielfeuchte Tag 1 [%]
    constexpr float    RH_END             = 56.0f;  // Zielfeuchte am Ende der Zieldauer [%]
    constexpr float    RH_BAND            = 3.0f;   // Toleranz unter dem Ziel [%], darunter "zu trocken"
    constexpr float    FAN_MAX            = 30.0f;  // max. Abluft (Lead-Lüfter) im Normalbetrieb [%]
    constexpr float    KP                 = 3.0f;   // Abluft-%-Punkte je %RH über Ziel

    constexpr float    MOLD_RH            = 68.0f;  // Schimmelschutz ab dieser RH [%]
    constexpr float    MOLD_FAN_MAX       = 60.0f;  // max. Abluft im Schimmelschutz [%]
    constexpr float    DP_GAP_MIN         = 2.0f;   // Mindestabstand Temp - Taupunkt [°C]

    constexpr uint16_t FRESH_INTERVAL_MIN = 60;     // Frischluft-Puls nach x min Lüfter-Stillstand
    constexpr uint16_t FRESH_DURATION_MIN = 3;      // Dauer des Frischluft-Pulses [min]

    constexpr bool     CHECK_ENABLED      = true;   // täglicher Feuchte-Check (ERH)
    constexpr uint8_t  CHECK_HOUR         = 3;      // Startstunde (Lokalzeit)
    constexpr uint16_t CHECK_DURATION_MIN = 45;     // Dauer (Abluft zu) [min]
    constexpr uint16_t CHECK_AVG_MIN      = 5;      // Mittelungsfenster am Ende [min]
    constexpr float    CHECK_ABORT_RH     = 80.0f;  // Abbruch bei dieser RH [%] (ERH >= Wert)
    constexpr float    READY_ERH          = 62.0f;  // bereit zum Fermentieren ab ERH <= [%]
    constexpr float    OVERDRY_ERH        = 55.0f;  // übertrocknet unter ERH [%]

    constexpr float    TEMP_WARN_LOW      = 15.0f;  // Warnung unter [°C]
    constexpr float    TEMP_WARN_HIGH     = 24.0f;  // Warnung über [°C]

    // Umluftlüfter (LED): 0=Aus, 1=Dauer, 2=Intervall, 3=Automatik
    constexpr uint8_t  CIRC_MODE          = 3;
    constexpr float    CIRC_PCT           = 20.0f;  // Leistung (nur mit LC-Filter wirksam)
    constexpr uint16_t CIRC_ON_MIN        = 5;      // Intervall: an [min]
    constexpr uint16_t CIRC_PERIOD_MIN    = 30;     // Intervall: alle [min]
    // Ohne LC-Filter läuft der Umluftlüfter nur mit 100 % -> kürzere Intervall-Einschaltdauer
    constexpr uint16_t CIRC_ON_MIN_NO_LC  = 2;

    inline plant_ctrl::DryingConfig defaultConfig(bool lcFilter)
    {
      plant_ctrl::DryingConfig c;
      c.targetDays       = TARGET_DAYS;
      c.rhStart          = RH_START;
      c.rhEnd            = RH_END;
      c.rhBand           = RH_BAND;
      c.fanMax           = FAN_MAX;
      c.freshIntervalMin = FRESH_INTERVAL_MIN;
      c.freshDurationMin = FRESH_DURATION_MIN;
      c.checkEnabled     = CHECK_ENABLED;
      c.checkHour        = CHECK_HOUR;
      c.checkDurationMin = CHECK_DURATION_MIN;
      c.circMode         = CIRC_MODE;
      c.circPct          = CIRC_PCT;
      c.circOnMin        = lcFilter ? CIRC_ON_MIN : CIRC_ON_MIN_NO_LC;
      c.circPeriodMin    = CIRC_PERIOD_MIN;
      return c;
    }
  }

  // --- Cannabis: Höhenbasierte Blüteauslösung & Legal-Mode ---
  namespace cannabis
  {
    constexpr int HEIGHT_INDICA_MM      = 130;   // 13 cm – Blüte-Trigger für Indica
    constexpr int HEIGHT_SATIVA_MM      = 100;   // 10 cm – Blüte-Trigger für Sativa
    constexpr int HEIGHT_DEBOUNCE_COUNT = 3;     // 3× syncControllerStage_ (~3 min)
    constexpr int LEGAL_LED_CAP_DAY     = 16;    // Tage nach Blütestart
    constexpr float LEGAL_LED_MAX_PCT   = 70.0f; // Max LED % im Legal-Mode
  }

  // --- LED-Anpassung: Anteil vom Tagessoll des Standard-Ablaufs ---
  namespace led
  {
    constexpr int TRIM_MIN_PCT = -30;  // höchstens 30 % weniger als das Tagessoll
    constexpr int TRIM_MAX_PCT = 10;   // höchstens 10 % mehr
  }

  // --- Plant distance / door / ToF parameters ---
  namespace plant
  {
    // Türschalter-Pin (LOW = Tür zu, gegen GND). -1 deaktiviert und nimmt "immer zu" an.
    // Erklärung Türerkennung:
    // - door_dRh: Anteilige Veränderung der relativen Luftfeuchte [%] zwischen zwei Messungen,
    //   die als Hinweis auf ein Türereignis gewertet wird (z. B. plötzlicher Feuchtigkeitsanstieg).
    // - door_dT: Temperaturänderung [°C] zwischen zwei Messungen, die ein Türereignis bestätigt.
    // - door_hold_ms: Zeitdauer [ms], für die das System nach Erkennung eines Türereignisses in
    //   einem besonderen Haltezustand verbleibt (z. B. keine Moduswechsel, geänderte Reglereinstellungen).
    constexpr int DOOR_SWITCH_PIN = 5;

    // Minimale LED-zu-Pflanze Abstände pro Phase (mm)
    // Keimling=50mm, Vegetativ=80mm, Blüte=120mm
    constexpr float MIN_DIST_MM[3] = {100.0f, 100.0f, 140.0f};

    // Absolute Untergrenze LED-zu-Pflanze (mm): näher fährt die LED nie, egal welches Ziel gilt
    constexpr float SAFE_DIST_MM = 50.0f;

    // ToF-Sensor sitzt 10 mm unter der LED -> diesen Offset zur ToF-Messung hinzurechnen um den Abstand zwischen LED und Pflanze zu erhalten
    constexpr int TOF_LED_OFFSET_MM = 10;

    // Geometrie der Box: LED-Unterkante in Referenzposition unter der Decke, lichte Innenhöhe
    constexpr int LED_TOP_GAP_MM = 35;
    constexpr int cabinetInnerMm(int cabinetCm) { return cabinetCm == 80 ? 760 : (cabinetCm == 100 ? 960 : 0); }

    // Wuchshöhe (Home Assistant): Nach Licht aus hängen die Spitzen 10–15 mm, nachts streckt sich
    // die Pflanze wieder. Die Wuchshöhe folgt daher nur in der Lichtphase der geglätteten Höhe,
    // steigt dort mit und hält nachts. Sie sinkt nur bei einem Rückschnitt (Log 08.–11.12.2026).
    constexpr uint32_t GROWTH_SETTLE_MS    = 60UL * 60UL * 1000UL;      // erst 1 h nach Licht an nachführen
    constexpr int      GROWTH_CUT_DAY_MM   = 20;  // Rückschnitt: erste Messung nach Tür zu so viel niedriger (Licht an)
    constexpr int      GROWTH_CUT_NIGHT_MM = 30;  // nachts mehr Reserve wegen hängender Spitzen
    constexpr int      GROWTH_DROP_MM      = 15;  // Absicherung: in der Lichtphase dauerhaft so viel niedriger …
    constexpr uint32_t GROWTH_DROP_MS      = 2UL * 60UL * 60UL * 1000UL; // … für diese Zeit

    // ToF-Leseintervall und Mittelung
    constexpr uint32_t TOF_READ_INTERVAL_MS = 50;   // Sicherheitsabstand für Sensor-Timing
    constexpr uint8_t  TOF_AVG_SAMPLES      = 1;    // High Accuracy Mode integriert intern (200ms), keine SW-Mittelung nötig

    constexpr uint32_t TOF_STALE_MS         = 300;  // Ohne frischen Messwert hält die LED nach dieser Zeit an

    // Verhalten der Distanzanpassung
    constexpr float    ADJUST_HYST_MM = 3.0f;       // Totband um Ziel (leicht erhöht gegen ToF-Rauschen)
    constexpr float    ADJUST_STEP_MM = 1.0f;       // pro Anpassungsschritt
    constexpr uint8_t  SPEED_LEVEL    = 5;          // Index in der Steppertabelle
    constexpr float    APPROACH_MIN_HZ = 800.0f;    // Mindestgeschwindigkeit bei Annaeherung (war 500)
    constexpr float    APPROACH_MAX_HZ = 3000.0f;   // Maximalgeschwindigkeit bei Annaeherung
    constexpr float    APPROACH_P_FACTOR = 150.0f;  // P-Faktor für Geschwindigkeitsreduzierung (Hz pro mm) (war 100)
    // Zeitfenster für Nachregelung nach Events (ms)
    constexpr float    STARTUP_STEP_MM = 5.0f;      // größere Schritte beim ersten Heranfahren

    // Zeitplan für automatische Annäherung (Stunden 0-23)
    constexpr int      APPROACH_HOURS[] = {0, 4, 8, 12, 16, 20};
    constexpr int      APPROACH_HOURS_COUNT = sizeof(APPROACH_HOURS) / sizeof(APPROACH_HOURS[0]);

    // Automatisches Nachfahren (Sanfte Annäherung)
    constexpr bool     AUTO_APPROACH_SUNRISE  = true; // Bei Licht-An
    constexpr bool     AUTO_APPROACH_SUNSET   = true; // Bei Licht-Aus
    constexpr bool     AUTO_APPROACH_PERIODIC = true; // Im Stunden-Rhythmus (siehe oben)
    constexpr bool     AUTO_APPROACH_DOOR     = true; // Nach Schließen der Tür
    constexpr uint32_t AUTO_APPROACH_TIMEOUT_MS = 45000; // Max. Zeitfenster für eine Korrekturfahrt
  }

  // --- Abluftlüfter: Stellglied-Mischung (Split + sanftes Aus/Ein) ---
  // Wandelt den einzelnen PI-Stellwunsch (0..100 %) in zwei Lüfter-Befehle um.
  // Ziel: leiser (beide Lüfter teilen sich die Last), kein Luftsprung beim Zuschalten
  // des zweiten Lüfters, gleichmäßige Laufzeit, und seltenes statt zyklisches Takten.
  namespace fanmix
  {
    // Physischer Boden des Lüfters in % PWM (fan1/fan2 nutzen 1:1-Abbildung Befehl%=PWM%).
    // Arctic P12 PRO: 0 rpm unter 5 % PWM, Minimum ~600 rpm bei 5 % PWM -> tiefer geht der
    // Lüfter nicht (Physik). Bestimmt den kleinsten Luftstrom und damit die Trimm-Feinheit.
    // Bei Anlaufproblemen am Rand ggf. auf 6 anheben.
    constexpr float MIN_RUN_PCT = 5.0f;

    // Gesamt-Luftmenge (Summe beider Lüfter in Einzel-%-Einheiten, 0..200), ab der von
    // Einzel- auf Doppelbetrieb umgeschaltet wird. Beispiel 30 => 1 Lüfter @30 % wird zu
    // 2 Lüfter @15 % (gleicher Lufthub, leiser). TODO bench: Lautstärke/Lufthub prüfen.
    constexpr float SPLIT_TOTAL = 30.0f;

    // Rückschalt-Schwelle (Luftmengen-Einheiten): Vom Doppel- zurück in den Einzelbetrieb
    // erst, wenn total UNTER diesen Wert fällt. Der Abstand zu SPLIT_TOTAL ist die
    // Hysterese (hier 30 rauf / 24 runter = je Lüfter 15 % / 12 %) und verhindert das
    // Flattern 1x30 % <-> 2x15 % am Umschaltpunkt.
    constexpr float MERGE_TOTAL = 24.0f;

    // Mindest-Verweilzeit im Doppelbetrieb, bevor wieder zusammengelegt werden darf [ms].
    // Verhindert ein schnelles Split->Merge-Zurückspringen direkt nach dem Aufsplitten.
    constexpr uint32_t SPLIT_DWELL_MS = 30000;

    // Hysterese für die Aus-Entscheidung am unteren Rand (Luftmengen-Einheiten).
    constexpr float ON_HYST_PCT = 2.0f;

    // Mindestverweilzeiten gegen schnelles Takten [ms]. Werden bei Sicherheits-/Feuchte-/
    // Temperatur-Override umgangen (force=true), damit der Schutz sofort greift.
    constexpr uint32_t MIN_ON_MS  = 60000; // min. Einschaltdauer
    constexpr uint32_t MIN_OFF_MS = 60000; // min. Ausschaltdauer

    // Blanking: nach jedem Lüfterstart den PI kurz einfrieren, damit der Kickstart-
    // Luftpuls (und sein VPD-Spike) nicht in den I-Term integriert wird [ms].
    constexpr uint32_t BLANK_MS = 6000;
  }

  // --- Zentrale Regelparameter (hier veränderst du ALLES) ---
  namespace ctrl
  {
    struct Params
    {
      // Regelung (VPD -> Fan)
      float Kp;               // [%/kPa] Proportional
      float Ki;               // [(%/s)/kPa] Integrator
      uint32_t i_update_period_ms; // [ms] Totzeit-getaktete I-Term-Aktualisierung (siehe PARAMS-Kommentar)
      float deadband_kPa;     // Totband um Soll-VPD
      float rate_limit_pct_s; // max. % pro Sekunde (sanft)
      float ema_alpha;        // 0..1 (0 = sehr träge, 1 = ungefiltert)

      // Außen feuchter -> Lüfter blockieren
      bool outside_humid_block; // true: blocken wenn dp_out > dp_in + Hyst
      float dp_hysteresis_C;    // °C

      // Overrides
      float rh_high_thr;          // %RH, ab der Feuchte-Override greift
      float dew_gap_min_C;        // °C, Mindestabstand Temp – Taupunkt innen (Kondensation)
      bool allow_silent_override; // NightSilent darf bei Notlage lauter werden
      float humid_boost_pct;      // %-Punkte über fanMin bei Feuchte-Override

      // Temperatur-Schutz
      float max_temp_C;          // LED-Reduktion ab
      float led_reduce_pct;      // %-Punkte LED runter
      float temp_high_fan_C;     // ab hier Fan-Boost
      float temp_high_fan_boost; // %-Punkte über fanMin

      // Tür / Transienten / Holds
      float door_dRh; // %RH Sprung, der als Türereignis interpretiert werden kann
      float door_dT;  // °C  Sprung, der Türereignis unterstützt
      uint32_t door_hold_ms; // Haltezeit nach Türöffnung [ms]
      uint32_t mode_hold_ms; // Haltezeit nach Moduswechsel [ms]

      // Schimmelprävention – RH-Caps je Phase (+ Hysterese) und Taupunktabstände
      float seedling_rh_cap;        // %RH
      float vegetative_rh_cap;      // %RH
      float flowering_rh_cap;       // %RH (späte Blüte optional 45)
      float rh_cap_hyst;            // %RH Hysterese (allgemein)
      float flowering_rh_cap_hyst;  // %RH Hysterese für Flowering (empf. 2)

      float seedling_dp_gap_min_C;  // °C Mindestabstand Temp – Taupunkt
      float vegetative_dp_gap_min_C;// °C
      float flowering_dp_gap_min_C; // °C

      // Mindesttemperaturen je Phase (Nacht-Floor) und FanMax-Deckel bei Untertemp
      float seedling_min_tempC;     // °C
      float vegetative_min_tempC;   // °C
      float flowering_min_tempC;    // °C
      float minTemp_fanMax_scale;   // 0..1, Deckel-Faktor auf FanMax bei Untertemp

      // Strikte Priorität: RH/Taupunkt überstimmt VPD
      bool humidity_priority_strict;

      // Optional: späte Blüte engerer RH-Cap
      bool  use_flowering_late_cap; // wenn true, setze flowering_rh_cap auf flowering_late_rh_cap
      float flowering_late_rh_cap;  // 45 % empfohlen

      // HP-Exit Cooldown
      uint32_t hp_cooldown_ms;     // Mindestverweilzeit nach HP-Exit

      // Untere Hysterese für HP-Mode-Ausschaltung je Phase (Aus-Schwelle = rh_cap - rh_cap_hyst_low)
      // Seedling/Vegetative: 3.0%, Flowering: 2.0% empfohlen (größer = weniger Oszillation)
      float seedling_rh_cap_hyst_low;
      float vegetative_rh_cap_hyst_low;
      float flowering_rh_cap_hyst_low;

      // Nacht-Absenkung des VPD-Zielkorridors je Phase (kPa). Ohne LED sinkt der Leaf-VPD
      // strukturell (weniger Blatterwärmung) und die Pflanze transpiriert kaum noch - ein
      // Tagesziel ist nachts oft nicht erreichbar, der Lüfter würde sich sonst unbegrenzt
      // hochregeln. Blüte bewusst klein halten (Schimmelrisiko bei dichten Blüten).
      float seedling_night_vpd_delta;
      float vegetative_night_vpd_delta;
      float flowering_night_vpd_delta;
    };

    // Parameter für träge Systeme (kleine Box ~160L, passiver Einlass, hohe Totzeit)
    // PI-Regelung: Lüfter mehr -> VPD steigt (Innenluft wird trockener).
    // Kp [%/kPa]: P-Anteil pro kPa Fehler. Ki [(%/s)/kPa]: I-Anteil pro kPa*s.
    // deadband: Totzone um VPD-Sollwert (+/- kPa). ema_alpha: VPD-Glättung (0=träge, 1=ungefiltert).
    constexpr Params PARAMS{
        // --- Totzeit-getaktete I-Regelung (Aug 2026) ---
        // Vorheriger Stand (Totband 0.01 kPa + I-Zerfall Richtung 0 im Totband, jeden Zyklus
        // ~2s neu bewertet) erzeugte einen Sägezahn im Lüftersignal, obwohl VPD/RH nahezu
        // konstant blieben -> reiner Regelkreis-Grenzzyklus, keine reale Störung. Ursache: die
        // Box hat hohe Totzeit, der I-Term hat aber jeden Zyklus auf dieselbe, noch gar nicht
        // sichtbare Störung nachgelegt und sich aufgeschaukelt. Fix: I-Term wird nur noch alle
        // i_update_period_ms neu bewertet (Totzeit-Takt) und hält im Totband seinen Wert exakt
        // (kein Zerfall Richtung 0 mehr) -> siehe plant_ctrl.cpp update().
        /*Kp*/ 18.0f,                 // 18%/kPa: sanfter P-Anteil, reagiert weiter jeden Zyklus
        /*Ki*/ 0.40f,                 // 0.4(%/s)/kPa: reicht jetzt aus, um einer langsamen
                                       // Temperatur-Rampe über Stunden zu folgen (Aug 2026,
                                       // 60s-Takt bleibt unverändert der Schwingungs-Schutz)
        /*i_update_period_ms*/ 60000, // I-Term nur alle 60s neu bewerten (Totzeit der Box)
        /*deadband_kPa*/ 0.02f,       // Ruhezone [target; target+0.02]: 2x Sensorauflösung als
                                       // Rauschpuffer, aber schmal genug um reale Drift früh zu
                                       // erfassen (war 0.05, siehe project-vpd-sawtooth-fix)
        /*rate_limit_pct_s*/ 2.5f,    // max. 2.5% Lüfteränderung pro Sekunde (sanfter)
        /*ema_alpha*/ 0.10f,          // stärkere VPD-Glättung gegen Kickstart-Spikes

        /*outside_block*/ true,         // Lüfter blockieren wenn außen feuchter
        /*dp_hyst_C*/ 0.5f,             // Hysterese für Taupunktvergleich

        /*rh_high_thr*/ 82.0f,          // Früherer Notfall-Boost bei hoher Feuchtigkeit (war 85.0)
        /*dew_gap_min_C*/ 1.5f,         // Mindestabstand Temp-Taupunkt innen
        /*allow_silent_ov*/ true,       // NightSilent darf lauter werden
        /*humid_boost_pct*/ 30.0f,      // Zusatz-Lüfterleistung bei Override (war 20.0)

        /*max_temp_C*/ 30.0f,           // LED-Reduktion ab dieser Temp
        /*led_reduce_pct*/ 5.0f,        // LED-Reduktion in %
        /*temp_high_fan_C*/ 31.0f,      // Fan-Boost ab dieser Temp
        /*temp_high_boost*/ 15.0f,      // Fan-Boost in %

        /*door_dRh*/ 8.0f,              // RH-Sprung für Türerkennung
        /*door_dT*/ 2.0f,               // T-Sprung für Türerkennung
        /*door_hold_ms*/ 15000,         // Haltezeit nach Türöffnung [ms]
        /*mode_hold_ms*/ 8000,          // Haltezeit nach Moduswechsel [ms]

        /*seedling_rh_cap*/       80.0f,
        /*vegetative_rh_cap*/     65.0f,
        /*flowering_rh_cap*/      62.0f,  // an 63 %, aus 60 %. 55 % lag unter dem VPD-Zielband der
                                          // Blüte (bei 25 °C ~1,37 kPa) und hielt die Abluft dauerhaft
                                          // an -> Box zu trocken (Log 08.–11.12.2026). Schimmelschutz
                                          // übernimmt der Taupunktabstand von 7 °C (~64 % bei 25 °C).
        /*rh_cap_hyst*/            3.0f,
        /*flowering_rh_cap_hyst*/  2.0f,

        /*seedling_dp_gap_min_C*/  2.0f,
        /*vegetative_dp_gap_min_C*/5.0f,
        /*flowering_dp_gap_min_C*/ 7.0f,

        /*seedling_min_tempC*/    20.0f,
        /*vegetative_min_tempC*/  20.5f,
        /*flowering_min_tempC*/   20.0f,
        /*minTemp_fanMax_scale*/   0.6f,

        /*humidity_priority_strict*/ true,

        /*use_flowering_late_cap*/   false,
        /*flowering_late_rh_cap*/    45.0f,
        /*hp_cooldown_ms*/           30000,

        /*seedling_rh_cap_hyst_low*/   3.0f,
        /*vegetative_rh_cap_hyst_low*/ 3.0f,
        /*flowering_rh_cap_hyst_low*/  2.0f,

        /*seedling_night_vpd_delta*/   0.10f,
        /*vegetative_night_vpd_delta*/ 0.22f,
        /*flowering_night_vpd_delta*/  0.08f
    };
  }

  // Dokumentierte Klimaziele je Phase (nicht direkt in Regelung genutzt)
  namespace climate
  {
    struct TempRange { float minC; float maxC; };
    struct PhaseClimateTargets {
      TempRange day;
      TempRange night;
      float     minTempC;
      float     rh_target_min;
      float     rh_target_max;
      float     rh_cap;
      float     rh_hyst;
      float     vpd_min;
      float     vpd_max;
      float     dp_gap_min_C;
    };

    constexpr PhaseClimateTargets SEEDLING{
      /*day*/   {24.0f, 26.0f},
      /*night*/ {21.0f, 22.0f},
      /*minTempC*/ 20.0f,
      /*RH target*/ 70.0f, 80.0f,
      /*RH cap + hyst*/ 80.0f, 3.0f,
      /*VPD*/ 0.40f, 0.80f,
      /*DP gap*/ 2.0f
    };

    constexpr PhaseClimateTargets VEGETATIVE{
      {25.0f, 27.0f},
      {21.0f, 23.0f},
      20.5f,
      55.0f, 65.0f,
      65.0f, 3.0f,
      0.80f, 1.10f,
      5.0f
    };

    constexpr PhaseClimateTargets FLOWERING{
      {24.0f, 26.0f},
      {20.0f, 22.0f},
      20.0f,
      40.0f, 55.0f,
      55.0f, 2.0f,
      1.10f, 1.40f,
      7.0f
    };
  }

} // namespace lumina
