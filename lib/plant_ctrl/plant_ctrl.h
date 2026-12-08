// ==============================
// File: lib/plant_ctrl/plant_ctrl.h
// ==============================
/*
 * plant_ctrl.h | Pflanzensteuerung (Umgebung + Abstand)
 *
 * Ziele
 * - Beibehalten der bisherigen VPD-Steuerung (LED/Lüfter) aus env_ctrl
 * - Hinzufügen der LED-zu-Pflanze-Abstandsregelung mit ToF + Steppermotor
 * - Tür-/Zeitplan-Logik für sichere Absenkungen
 */

#pragma once

#include <Arduino.h>
#include <time.h>
#include "sht41_ctrl.h"
#include "gp8211_ctrl.h"
#include "fan_ctrl.h"
#include "vpd_calc.h"
#include "stepper_ctrl.h"
#include "tof_ctrl.h"
#include "rtc_ctrl.h"
#include "../../include/calib_config.h"

namespace plant_ctrl {

// Tagesmodi
enum class DayMode : uint8_t { Day=0, Night=1, NightSilent=2 };

// Läuft die Frist "until" noch? Übersteht den Überlauf von millis() nach 49,7 Tagen, denn ein
// Grow dauert länger. Alle Fristen sind kürzer als 1 h, ein größerer Abstand heißt abgelaufen.
inline bool msPending(uint32_t until, uint32_t now) {
  return until != 0 && until != now && (uint32_t)(until - now) <= 3600000UL;
}

struct TimeHM {
  uint8_t hour;
  uint8_t minute;
};

struct LightSchedule {
  TimeHM on;                // Start (Licht an)
  TimeHM off;               // Ende  (Licht aus)
  uint16_t sunrise_minutes; // Ramp-up Dauer
  uint16_t sunset_minutes;  // Ramp-down Dauer
  bool use_night_silent;    // Nutze NightSilent-Modus statt Night
  bool pumpEnabled;         // Pumpe an/aus in dieser Phase
};

// Konfiguration pro Phase (Profi-Modus / NVS-basiert)
struct PhaseModeSettings {
  uint16_t dayStart;
  uint16_t dayEnd;
  float    ledStart;
  float    ledEnd;
  float    distStart;
  float    distEnd;
  uint8_t  lightHours;
  uint16_t sunriseMin;
  uint16_t sunsetMin;
  float    vpdMin;
  float    vpdMax;
  float    fanExhaustMin;
  float    fanExhaustMax;
  // Optionale VPD-Rampe ab Phasenbeginn: Start-Band -> vpdMin/vpdMax über vpdRampDays Tage.
  // vpdRampDays = 0 -> keine Rampe (vpdMin/vpdMax gilt ab dem ersten Tag).
  // Neue Felder nur ANHÄNGEN: Der NVS-Blob (web_ctrl PhaseBlob) liest ältere, kürzere
  // Stände über das unveränderte Präfix ein.
  float    vpdMinStart;
  float    vpdMaxStart;
  uint16_t vpdRampDays;
};

// Globaler Silent-Modus (Nachts leiser)
struct GlobalSilentSettings {
  bool    enabled;
  TimeHM  start;
  TimeHM  end;
  float   fanExhaustMin;
  float   fanExhaustMax;
  float   fanCirc; // Fester Wert für Umluft im Silent-Modus
  bool    pumpEnabled;
};

// Maßnahmen bei geöffneter Tür
struct DoorActionSettings {
  bool pauseControl   = false; // Regelung pausieren (Lüfter/LED aus)
  bool lightOn        = false; // Arbeitslicht (10%) an
  bool pumpOff        = false; // Pumpe aus
  bool liftPanel      = false; // LED-Panel anheben
  bool approachOnClose = false; // Abstand zur Pflanze bei Türschließen korrigieren
};

// Vernebler-Konfiguration
struct NebulizerConfig {
  bool     enabled    = false;
  uint16_t delayMin   = 5;    // Wartezeit vor Aktivierung [min]
  uint16_t minOnS     = 30;   // Mindest-Einschaltdauer [s]
  uint16_t cooldownS  = 120;  // Abkühlzeit nach Abschalten [s]
};

// Vernebler-Statusdaten (für UI/MQTT)
struct NebulizerStatus {
  uint8_t  state       = 0;   // 0=IDLE, 1=WAITING, 2=ACTIVE, 3=COOLDOWN
  bool     on          = false;
  int32_t  waitRemainS = 0;
  int32_t  coolRemainS = 0;
  uint32_t lastOnEpoch = 0;
};

// Trocknungsmodus: Regelzustand (für UI/MQTT)
enum class DryState : uint8_t {
  Off = 0,     // Trocknung nicht aktiv
  TooHumid,    // RH über Ziel -> Lead-Lüfter regelt sanft
  InRange,     // RH im Zielband -> Hysterese (Mindestdrehzahl halten oder aus bleiben)
  TooDry,      // RH unter Band -> Abluft aus, nur Frischluft-Pulse
  FreshAir,    // Frischluft-Puls läuft
  MoldGuard,   // Schimmelschutz (RH/Taupunkt) -> kräftiger, Silent wird ignoriert
  Check,       // täglicher Feuchte-Check (Abluft zu, ERH-Messung)
  Door,        // Tür offen + Regelung pausiert
  SensorFail   // Innensensor ausgefallen -> nur Frischluft-Pulse
};

// Einstellbare Trocknungs-Parameter (Defaults: lumina::drying, NVS über WebCtrl)
struct DryingConfig {
  uint16_t targetDays       = 10;
  float    rhStart          = 60.0f;
  float    rhEnd            = 56.0f;
  float    rhBand           = 3.0f;
  float    fanMax           = 30.0f;
  uint16_t freshIntervalMin = 60;
  uint16_t freshDurationMin = 3;
  bool     checkEnabled     = true;
  uint8_t  checkHour        = 3;
  uint16_t checkDurationMin = 45;
  uint8_t  circMode         = 3;      // 0=Aus, 1=Dauer, 2=Intervall, 3=Automatik
  float    circPct          = 20.0f;  // nur mit LC-Filter wirksam, sonst 100 % An/Aus
  uint16_t circOnMin        = 5;
  uint16_t circPeriodMin    = 30;
};

// Trocknungs-Statusdaten (für UI/MQTT)
struct DryingStatus {
  DryState state          = DryState::Off;
  float    rhTarget       = NAN;
  float    leadPct        = 0.0f;   // Stellwert Lead-Lüfter [%]
  float    circRaw        = 0.0f;   // Umluft-Stellwunsch [%]
  uint8_t  leadFan        = 1;      // 1 oder 2
  int32_t  freshRemainS   = -1;     // Sekunden bis zum nächsten Frischluft-Puls (-1 = Abluft läuft)
  bool     checkActive    = false;
  int32_t  checkRemainS   = 0;
  float    lastErh        = NAN;    // letzte gemessene Gleichgewichtsfeuchte [%]
  uint32_t lastErhEpoch   = 0;
  bool     lastErhAborted = false;  // Check wegen hoher RH abgebrochen (ERH >= Wert)
  uint32_t erhSeq         = 0;      // zählt jede neue ERH-Messung (Änderungserkennung)
  bool     warnOutsideHumid = false;
  bool     warnTempLow    = false;
  bool     warnTempHigh   = false;
};

// Messfahrt zur Kalibrierung des Abstandssensors: Die LED fährt den Messbereich über der Pflanze
// ab. Der echte Abstand ergibt sich aus Motorposition und eingegebener Pflanzenhöhe.
enum class ScanState : uint8_t { Idle, Moving, Measuring, Done, Failed };
enum class ScanError : uint8_t {
  None, Busy, Door, Drying, Motor, NoTof, Cabinet, TooTall, TooSmall, Mismatch, Timeout, Stopped, Interrupted
};
struct ScanPoint {
  float   posMm;      // Motorposition
  float   trueMm;     // echter Abstand Sensor -> Pflanzenspitze
  float   measMm;     // Median der Messungen (mit Werkzeug-Offset, ohne Korrektur)
  float   spreadMm;   // Streuung der Messungen (Standardabweichung)
  float   signal;     // Signalstärke [MCPS]
  uint8_t status;     // Messstatus des Sensors, 11 = gültig
  uint8_t samples;
};

class PlantCtrl {
public:
  PlantCtrl();

  // Hardware binden (Objekte müssen extern initialisiert werden)
  void begin(SHT41Ctrl& sensorIndoor,
             SHT41Ctrl& sensorOutdoor,
             GP8211Ctrl& led,
             FanCtrl& fan,
             FanCtrl* fan2,
             FanCtrl* fan3,
             StepperCtrl& stepper,
             ToFCtrl& tof,
             RTC_Ctrl* rtc = nullptr,
             int doorPin = -1);

  // Phase/Modus
  void setStage(vpd_calc::GrowthStage stage);
  vpd_calc::GrowthStage getStage() const { return stage_; }

  // Profi-Modus Einstellungen (NVS)
  void setPhaseSettings(vpd_calc::GrowthStage st, const PhaseModeSettings& s);
  PhaseModeSettings getPhaseSettings(vpd_calc::GrowthStage st) const;

  // Zeitpläne (werden im Profi-Modus teilweise durch lightHours ersetzt)
  void setSchedule(vpd_calc::GrowthStage st, const LightSchedule& sch);
  LightSchedule getSchedule(vpd_calc::GrowthStage st) const;

  // Globaler Silent-Modus
  void setGlobalSilent(const GlobalSilentSettings& s);
  GlobalSilentSettings getGlobalSilent() const { return silent_; }
  bool isGlobalSilentActive() const { return silentActive_; }

  // Regelungsparameter
  void setKpFan(float kp);
  void setKiFan(float ki) { kiFan_ = fabsf(ki); } // (%/s)/kPa
  void setIUpdatePeriodMs(uint32_t ms) { iUpdatePeriodMs_ = (ms > 0) ? ms : 1000; }
  void setDeadband(float vpd_kPa);
  void setRateLimit(float pct_per_s);
  void setSmoothingAlpha(float alpha);

  // Globale Umluft (LED-Lüfter)
  void  setGlobalFanCirc(float pct) { globalFanCirc_ = clamp01(pct); }
  float getGlobalFanCirc() const { return globalFanCirc_; }

  // LC-Filter-Addon: true = PWM-Regelung, false = nur An/Aus
  void setFan3LcFilter(bool hasFilter) { fan3LcFilter_ = hasFilter; }

  // Korpus-Höhe für Leaf-VPD-Berechnung (80 oder 100 cm)
  void     setCabinetHeight(uint16_t cm) { cabinetHeight_ = cm; }
  uint16_t getCabinetHeight() const      { return cabinetHeight_; }

  // Temperaturschutz
  void setMaxTemperature(float tempC);
  void setOverTempReduction(float pct_points);
  void setTempHighFanBoost(float tempC, float boostPercent);

  // Feuchte/Taupunkt-Überschreibung
  void setHumidityOverride(float rh_high_percent, float dewpoint_gap_minC,
                           bool allow_silent_override, float extraBoostPercent);

  // Tür-/Transientenerkennung
  void setDoorDetection(float deltaRh_percent, float deltaT_C, uint32_t hold_ms);

  // Haltezeit nach Moduswechsel
  void setModeChangeHold(uint32_t hold_ms);

  // Außen feuchter -> Lüfter sperren
  void setOutsideHumidBlock(bool enable, float hysteresisC = 0.5f) {
    blockOutsideHumid_ = enable; dpHumidHyst_ = hysteresisC;
  }

  // Zentrale Konfiguration anwenden
  void applyLuminaConfig();

  // Trocknungsmodus aktivieren/deaktivieren
  void setDryingMode(bool active);
  bool isDryingMode() const { return dryingMode_; }
  void setDryingConfig(const DryingConfig& c) { dryCfg_ = c; }
  DryingConfig getDryingConfig() const { return dryCfg_; }
  void setDryingDay(uint16_t day) { dryDay_ = day; }
  DryingStatus getDryingStatus() const { return dryStatus_; }
  bool isDoorOpen() const { return !lastDoorClosed_; }
  uint32_t lastTofVersion() const { return tofMeasVersion_; }

  // Grow-Modus aktivieren/deaktivieren
  void setGrowActive(bool active);
  bool isGrowActive() const { return growActive_; }

  // Profi-Modus (überschreibt JSON)
  void setProfiMode(bool active);
  bool isProfiMode() const { return profiMode_; }
  void setCurrentGrowDay(uint16_t day) { currentGrowDay_ = day; }

  // Grow-Maßnahmen Konfiguration
  void setDoorActions(const DoorActionSettings& s) { doorActions_ = s; }
  DoorActionSettings getDoorActions() const { return doorActions_; }

  // Vernebler
  void            setNebulizerConfig(const NebulizerConfig& cfg);
  NebulizerConfig getNebulizerConfig() const { return nebCfg_; }
  bool            isNebulizerOn()      const { return nebStatus_.on; }
  NebulizerStatus getNebulizerStatus() const { return nebStatus_; }

  // Temperatur-Leitplanke (Lüfter-Deckelung bei Untertemperatur)
  void setTempRailing(bool enable) { enableTempRailing_ = enable; }
  bool isTempRailingEnabled() const { return enableTempRailing_; }

  // Dynamische Grow-Einstellungen (aus grow_ablauf.json)
  void setDynamicGrowSettings(float ledPercent, float vpdMin, float vpdMax, float distanceMm, uint8_t lightHours,
                              float fExhMin, float fExhMax, float fCirc,
                              uint16_t riseMin, uint16_t setMin);
  void setGrowMessages(const String& msg);
  String getGrowMessage() const { return growMsg_; }

  // Periodisches Update; gibt false zurück, wenn Sensorabfrage fehlgeschlagen
  void tickSetup();
  bool update();

  void setSetupMode(bool active);
  bool getSetupMode() const { return setupMode_; }

  // Start: blockierendes Heranfahren auf Mindestabstand (nach Homing)
  void runStartupApproachBlocking();

  // Manuelle/Event-gesteuerte Annäherung triggern
  void triggerApproach();

  // Messfahrt. plantTopMm = Höhe der Pflanzenspitze über dem Boxboden. Start und Abbruch werden
  // nur vorgemerkt und in der Hauptschleife ausgeführt, damit sich der I2C-Bus nicht überschneidet.
  ScanError startScan(float plantTopMm);
  void      stopScan() { scanStopReq_ = true; }
  bool      isScanning() const { return scanStartReq_ || scanState_ == ScanState::Moving || scanState_ == ScanState::Measuring; }
  ScanState scanState() const { return scanState_; }
  ScanError scanError() const { return scanError_; }
  uint32_t  scanRun()   const { return scanRun_; }      // zählt jede beendete Fahrt
  int       scanCount() const { return scanCount_; }    // Punkte werden nur angehängt: 0..scanCount()-1 sind lesbar
  int       scanTotal() const { return scanTotal_; }
  ScanPoint scanPoint(int i) const { return scanPts_[i]; }

  // Zustand
  double currentVpd()           const { return vpdIn_; }
  double currentVpdAir()         const { return vpd_calc::computeVpd(tIn_, rhIn_); }
  float  currentLeafTempOffset() const { return tLeafOffset_; }
  float  currentCanopyCm()       const { return hCanopyCm_; }
  double currentTemp() const { return tIn_; }
  double currentRh()   const { return rhIn_; }
  double currentVpdFiltered() const { return vpdFilt_; }
  // Aktives VPD-Zielband der Regelung (JSON-Ablauf bzw. Profi-Modus, inkl. Nacht-Absenkung).
  // NAN, solange nicht nach VPD geregelt wird (kein Grow / Trocknung).
  float  currentVpdTargetMin()   const { return vpdTargetMin_; }
  float  currentVpdTargetMax()   const { return vpdTargetMax_; }
  bool   vpdTargetNightShifted() const { return vpdTargetNight_; }

  float  currentLedPercent() const { return ledOut_; }
  // Effektive Anzeige (auf Basis des zuletzt angewendeten LED-Werts)
  float  currentLedPercentEffective() const {
    float p = !isnan(ledApplied_) ? ledApplied_ : ledOut_;
    if (!led_) return (p <= 0.0f ? 0.0f : (p < 1.0f ? 1.0f : (p > 100.0f ? 100.0f : p)));
    return led_->effectivePercent(p);
  }
  float  currentFanPercent() const { return fanOut_; }

  double currentTempOut() const { return tOut_; }
  double currentRhOut()   const { return rhOut_; }

    double dewPointIn()  const { return dpIn_; }
    double dewPointOut() const { return dpOut_; }
  
    void setInitialTofMm(int mm) { lastTofMm_ = mm; lastValidTofMs_ = millis(); }
    int lastTofMm() const { return lastTofMm_; }
  
    int8_t fanVpdSign()  const { return fanSign_; }

  bool   isHoldActive() const { return msPending(holdUntilMs_, millis()); }

private:
  static int idxStage(vpd_calc::GrowthStage s) {
    switch (s) {
      case vpd_calc::GrowthStage::Seedling:   return 0;
      case vpd_calc::GrowthStage::Vegetative: return 1;
      case vpd_calc::GrowthStage::Flowering:  return 2;
      default: return 0;
    }
  }

  static float clamp01(float p) { if (p<0) return 0; if (p>100) return 100; return p; }
  static float clamp(float x, float a, float b) { return x<a? a : (x>b? b : x); }
  static float lerp(float v1, float v2, float t) { return v1 + t * (v2 - v1); }

  float limitRate(float tgt, float last, float dt_s) const;
  // Verteilt den Abluft-Stellwunsch (0..100 %) auf FAN1/FAN2: Einzelbetrieb am unteren
  // Rand, geteilter Doppelbetrieb darüber (leiser, luftstrom-stetig), sanftes Aus/Ein
  // mit Verweilzeit und Lead/Lag-Rotation für gleichmäßige Laufzeit.
  void applyExhaust_(float demandPct, bool force, uint32_t now, float dt_s);
  // Lead-Lüfter einmal pro Kalendertag wechseln (gleichmäßige Laufzeit), Auswahl in NVS
  // gespeichert, damit ein Neustart denselben Lead für den laufenden Tag beibehält.
  void updateFanLeadDaily_();
  void loadFanLead_();
  void saveFanLead_();
  // Umluftlüfter (LED) setzen: mit LC-Filter Kickstart + PWM-Mapping, ohne nur 100 % An/Aus
  void applyCircFan_(float rawPct, uint32_t now);
  // Trocknungsregelung (ersetzt die VPD-Regelung solange dryingMode_ aktiv ist)
  void updateDrying_(uint32_t now, float dt_s, bool sensorOk);
  float dryingCircDemand_(DryState s, uint32_t now) const;
  // Lokalzeit (NTP bevorzugt, sonst RTC)
  bool localTime_(struct tm& out) const;
  void detectDoorOrTransient(float t_now, float rh_now, uint32_t now_ms);
  void updateFanSignFromDewpoints();
  void updateDoorState_(uint32_t now);
  // Klimasensor lesen; kurze Aussetzer mit dem letzten Wert überbrücken
  struct SensorTrack { uint32_t lastTryMs = 0; uint32_t lastOkMs = 0; bool everOk = false; bool failed = false; };
  bool readClimate_(SHT41Ctrl* s, SensorTrack& tr, double& t, double& rh, uint32_t now, bool inside);
  // VPD-PI-Regelung inkl. Feuchte-/Temperaturschutz -> Abluft
  void regulateExhaust_(uint32_t now, float dt_s, float baseFan, float fanMaxEff,
                        float curVpdMin, float vpdTarget, int si);
  void nebulizerOff_(uint32_t now);
  void setMode(DayMode mode);

  // Abstand/ToF/Stepper
  void distanceTick_(uint32_t now);
  bool readTofForApproach_(uint32_t now); // true = frischer, verwertbarer Messwert in lastTofMm_

  // Messfahrt
  bool  scanTick_(uint32_t now);           // true = Messfahrt läuft, Abstandsregelung ruht
  void  scanBegin_(uint32_t now);
  void  scanGoTo_(float posMm, uint32_t now);
  void  scanStorePoint_(float posMm);
  void  scanFinish_(ScanState st, ScanError err);
  float scanTrueMm_(float posMm) const { return scanZeroMm_ - posMm; }
  volatile ScanState scanState_ = ScanState::Idle;
  volatile ScanError scanError_ = ScanError::None;
  volatile bool      scanStartReq_ = false;
  volatile bool      scanStopReq_  = false;
  volatile int       scanCount_ = 0;
  volatile int       scanTotal_ = 0;
  volatile uint32_t  scanRun_   = 0;
  float     scanReqZeroMm_ = 0.0f;
  float     scanZeroMm_    = 0.0f;         // echter Sensorabstand bei Motorposition 0
  float     scanFromMm_    = 0.0f;         // Motorposition des ersten Messpunkts
  float     scanStepMm_    = 0.0f;
  float     scanTargetMm_  = 0.0f;
  float     scanHomeMm_    = 0.0f;         // Position vor der Messfahrt
  bool      scanGrow_      = false;
  bool      scanLast_      = false;        // Pflanze ist so nah, dass dies der letzte Punkt ist
  uint8_t   scanMismatch_  = 0;            // Messungen in Folge, bei denen die Pflanze zu nah ist
  uint32_t  scanStartMs_   = 0;
  uint32_t  scanPhaseMs_   = 0;
  uint32_t  scanSample_    = 0;
  int       scanN_         = 0;
  float     scanVals_[lumina::calib::SCAN_SAMPLES];
  float     scanSignalSum_ = 0.0f;
  uint8_t   scanStatus_    = 0;
  ScanPoint scanPts_[lumina::calib::SCAN_MAX_POINTS];
  bool isDoorClosed_();
  bool allowDownAdjustNow_(uint32_t now);
  float targetDistanceMm_() const;

private:
  // Phase/Modus
  vpd_calc::GrowthStage stage_ = vpd_calc::GrowthStage::Seedling;
  DayMode mode_ = DayMode::Day;

  // Profi-Phaseneinstellungen [3] (Keimling, Veggie, Blüte)
  PhaseModeSettings profiPhases_[3];
  
  // Zeitpläne je Phase [3]
  LightSchedule schedules_[3];

  // Regelungsparameter
  float kpFan_              = 18.0f;
  float kiFan_              = 0.015f;   // (%/s)/kPa
  uint32_t iUpdatePeriodMs_ = 60000;    // ms: Intervall für Totzeit-getaktete I-Term-Aktualisierung
  float deadband_           = 0.06f;    // kPa
  float rateLimitPctPerS_   = 6.0f;     // % per second
  float emaAlpha_           = 0.25f;    // VPD Glättung

  // Temperaturgrenzen / LED-Schutz / Lüfter-Boost
  float maxTemp_            = 30.0f;
  float ledReducePct_       = 5.0f;
  float tempHighFanC_       = 31.0f;
  float tempHighFanBoost_   = 15.0f;

  // Feuchte/Taupunkt-Überschreibung
  float rhHighThr_          = 85.0f;
  float dewGapMinC_         = 1.5f;
  bool  allowSilentOv_      = true;
  float humidBoost_         = 20.0f;

  // Sperren wenn außen feuchter
  bool  blockOutsideHumid_  = true;
  float dpHumidHyst_        = 0.5f;

  // Trocknungsmodus
  bool  dryingMode_         = false;
  bool  growActive_         = false;
  DryingConfig dryCfg_;
  DryingStatus dryStatus_;
  uint16_t dryDay_             = 0;
  bool     dryFanRunning_      = false; // Hysterese im Zielband: Abluft lief zuletzt
  bool     freshPulseActive_   = false;
  uint32_t freshPulseStartMs_  = 0;
  uint32_t freshOffSinceMs_    = 0;     // seit wann die Abluft (Regelwunsch) aus ist
  uint32_t circBaseMs_         = 0;     // Bezugszeit für das Umluft-Intervall
  bool     checkActive_        = false;
  uint32_t checkStartMs_       = 0;
  uint32_t lastCheckYmd_       = 0;     // Tag (yyyymmdd) des letzten Feuchte-Checks
  float    checkRhSum_         = 0.0f;
  uint32_t checkRhCnt_         = 0;
  uint32_t lastDryDebugMs_     = 0;

  // Tür/Transiente
  float doorDeltaRh_        = 8.0f;
  float doorDeltaT_         = 2.0f;
  uint32_t doorHoldMs_      = 15000;
  uint32_t modeHoldMs_      = 8000;

  // IO / Zustand
  SHT41Ctrl*  sensorIn_  = nullptr;
  SHT41Ctrl*  sensorOut_ = nullptr;
  GP8211Ctrl* led_       = nullptr;
  FanCtrl*    fan_       = nullptr;
  FanCtrl*    fan2_      = nullptr;
  FanCtrl*    fan3_      = nullptr;
  StepperCtrl* step_     = nullptr;
  ToFCtrl*     tof_      = nullptr;
  RTC_Ctrl*    rtc_      = nullptr;
  int          doorPin_  = -1; // LOW = Tür zu (gegen GND)

  double tIn_ = NAN, rhIn_ = NAN, vpdIn_ = NAN, dpIn_ = NAN;
  double tOut_ = NAN, rhOut_ = NAN, dpOut_ = NAN;
  SensorTrack trackIn_, trackOut_;
  double vpdFilt_ = NAN, prevTIn_ = NAN, prevRhIn_ = NAN;

  // --- Leaf-VPD ---
  uint16_t cabinetHeight_ = 80;   // Korpus-Höhe in cm (80 oder 100), via setCabinetHeight()
  float    tLeafOffset_   = 0.0f; // Letzter berechneter Blatttemperatur-Offset in °C (für Debug)
  float    hCanopyCm_     = -1.0f; // Geschätzte Canopy-Höhe vom Boden in cm (-1 = unbekannt)

  // Zuletzt in update() verwendetes VPD-Zielband (für Status/UI, damit die Anzeige exakt
  // dem Regler folgt statt den Profi-Phaseneinstellungen)
  float    vpdTargetMin_   = NAN;
  float    vpdTargetMax_   = NAN;
  bool     vpdTargetNight_ = false; // true = Band nachts um nightVpdDelta_ abgesenkt

  float  ledOut_ = 0.0f, fanOut_ = 0.0f, lastFanOut_ = 0.0f;
  float  ledApplied_ = NAN; // zuletzt an den DAC geschrieben
  int8_t fanSign_ = +1; // +1: Lüfter senkt VPD (Außenluft feuchter); -1: Lüfter erhöht VPD (Außenluft trockener)

  // PI Zustand & Zeit
  float    iTermFan_  = 0.0f;
  uint32_t lastMs_    = 0;
  uint32_t holdUntilMs_ = 0;
  uint32_t lastIUpdateMs_ = 0; // Zeitstempel der letzten I-Term-Aktualisierung (Totzeit-Takt)

  // Abluft-Stellglied (Split + sanftes Aus/Ein + tägliche Lead-Rotation)
  uint8_t  exhaustLead_     = 0;        // 0 = FAN1 ist Lead, 1 = FAN2 ist Lead
  bool     exhaustOn_       = false;    // läuft mindestens ein Abluftlüfter?
  uint32_t exhaustStateMs_  = 0;        // Zeitstempel des letzten Aus/Ein-Wechsels
  uint32_t blankUntilMs_    = 0;        // PI-Blanking nach Lüfterstart (Kickstart-Spike)
  uint32_t leadDayToken_    = 0;        // Tageskennung (yyyymmdd) des aktuellen Lead-Lüfters
  float    fanApplied_[2]   = {0.0f, 0.0f}; // zuletzt gesetzte %-Werte je Lüfter
  bool     splitActive_     = false;    // false = Einzelbetrieb (nur Lead), true = beide teilen sich die Last
  uint32_t splitStateMs_    = 0;        // Zeitstempel des letzten Einzel<->Doppel-Wechsels

  // Abstand / ToF / Stepper Laufzeit
  uint32_t lastTofReadMs_ = 0;
  uint32_t lastValidTofMs_ = 0; // Zeitstempel der letzten gültigen Messung (>= 0)
  uint32_t lastBackgroundTofMs_ = 0; // Zeitstempel der letzten periodischen Hintergrundmessung
  int      lastTofMm_ = -1; // -1 ungültig / außerhalb Messbereich, -2 zu nah
  bool     lastDoorClosed_ = true;
  bool     doorTriggeredApproach_ = false;
  uint32_t tofMeasVersion_ = 0;
  uint32_t doorLastChangeMs_ = 0;

  // Zeitplan-Auslöser (einmal pro Ereignis/Tag) – 64-bit, um Überläufe zu vermeiden
  unsigned long long lastSunriseToken_ = 0ULL; // yyyymmddHHMM
  unsigned long long lastSunsetToken_  = 0ULL;
  int                lastApproachHour_ = -1;

  // Nachregel-Fenster nach Events (Tür zu / Sunrise / Sunset)
  bool     adjustActive_  = false;
  uint32_t adjustUntilMs_ = 0;
  bool     adjustWaitForStop_ = false; // Warten bis Motor nach initialem stop() steht
  bool     adjustFirstMeasure_ = true;  // EMA-Filter beim nächsten Messwert neu initialisieren
  float    adjustSmoothedErr_ = 0.0f;   // Geglätteter Fehler (EMA)
  bool     adjustHasSample_ = false;    // seit Beginn der Anpassung frisch gemessen?
  uint32_t lastTofSample_ = 0;          // zuletzt ausgewertete Messung (ToFCtrl::sampleCount)
  uint8_t  tofTooNearCount_ = 0;        // "zu nah"-Messungen in Folge
  uint32_t lastAdjustReinitMs_ = 0;

  // Schimmelprävention / Per-Phase-Grenzen
  float rhCap_[3]         = {80.0f, 65.0f, 50.0f};
  float rhCapHyst_[3]     = {3.0f,  3.0f,  2.0f};
  float rhCapHystLow_[3]  = {1.5f,  1.5f,  1.0f}; // Untere Hysterese
  float dpGapMin_[3]      = {2.0f,  5.0f,  7.0f};
  float nightVpdDelta_[3] = {0.10f, 0.22f, 0.08f}; // Nacht-Absenkung des VPD-Ziels je Phase (kPa)
  float minTempPhase_[3]  = {20.0f, 20.5f, 20.0f};
  float minTempFanMaxScale_ = 0.6f;  // Deckel-Faktor für FanMax bei Untertemperatur
  bool  humidityPriorityStrict_ = true;
  bool  humidityPriorityActive_ = false;
  // Humidity-Priority Cooldown
  uint32_t hpCooldownMs_ = 30000;
  uint32_t hpCooldownUntilMs_ = 0;

  // Globaler Silent-Modus
  GlobalSilentSettings silent_ = {false, {22,0}, {6,0}, 20.0f, 40.0f, 30.0f, false};
  bool silentActive_ = false;

  bool enableTempRailing_ = false; // Flag für Temperatur-Leitplanke

  // Globale Umluft
  float    globalFanCirc_ = 50.0f;
  bool     fan3LcFilter_  = false;  // true = LC-Filter-Addon vorhanden → PWM; false = nur An/Aus
  uint32_t fan3KickUntilMs_ = 0;
  bool     fan3WasOff_ = true;

  // Tür-Maßnahmen
  DoorActionSettings doorActions_;

  // Vernebler
  NebulizerConfig  nebCfg_;
  NebulizerStatus  nebStatus_;
  uint32_t         nebVpdAboveMs_    = 0;
  uint32_t         nebActiveMs_      = 0;
  uint32_t         nebCooldownUntil_ = 0;
  void             updateNebulizer_(uint32_t now, float vpdFilt, float vpdMax, float vpdMin, int si);

  // Dynamische Grow-Einstellungen (aus grow_ablauf.json)
  float dynamicLed_ = NAN;
  float dynamicVpdMin_ = NAN;
  float dynamicVpdMax_ = NAN;
  float dynamicDistMm_ = NAN;
  uint8_t dynamicLightHours_ = 0;
  
  float dynamicFanExhMin_ = NAN;
  float dynamicFanExhMax_ = NAN;
  float dynamicFanCirc_ = NAN; // Einzelner Wert für Umluft
  
  uint16_t dynamicSunriseMin_ = 0;
  uint16_t dynamicSunsetMin_ = 0;

  bool pendingApproach_ = false; // Flag für asynchrone Trigger (Thread-Safe)
  bool profiMode_ = false;       // Flag für Profi-Modus (JSON-Override)
  uint16_t currentGrowDay_ = 0;

  String growMsg_;
  bool   setupMode_ = false; // Boostet ToF-Messung für Inbetriebnahme
  uint32_t setupModeTimeoutMs_ = 0;
};

} // namespace plant_ctrl
