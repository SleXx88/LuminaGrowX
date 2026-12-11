#pragma once

#include <Arduino.h>
#include <LittleFS.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <vector>
#include <HTTPClient.h>
#include <Update.h>
#include "../mqtt_ctrl/mqtt_ctrl.h"
#include "../grow_process/grow_process.h"
#include "../plant_ctrl/plant_ctrl.h"

class RTC_Ctrl;
class SHT41Ctrl;
class GP8211Ctrl;
class FanCtrl;
class StepperCtrl;
class ToFCtrl;
namespace plant_ctrl { class PlantCtrl; }
namespace net_ctrl { class NetCtrl; }

namespace web_ctrl {

struct AppCfg {
  String seed = "Northern Lights";
  String name = "LisaPro";
  float fanCirc = 30.0f;      // Globale Umluft (LED-Lüfter)
  bool  lcFilterAddon = false; // true = LC-Filter-Addon vorhanden → PWM-Regelung aktiv
  uint16_t cabinetHeight = 0; // Korpus-Höhe (80 oder 100, 0 = nicht gesetzt)
  uint16_t potHeight_mm = 230;      // Topfhöhe in mm
  int16_t  substrateOffset_mm = 15; // Substrat unter Topfrand in mm
  bool     potCustom = false;       // true = "Benutzerdefiniert" gewählt
  uint8_t  plantType = 0;           // 0=Benutzerdefiniert, 1=Cannabis
  uint8_t  cannabisType = 0;        // 0=Indica, 1=Sativa
  bool     legalMode = true;        // Legal-Mode (50g) default AN
  bool     waterMonitor = true;     // Wasserstand überwachen
  bool     waterSeen = false;       // Schwimmerschalter hat schon einmal "OK" gemeldet -> ist angeschlossen
  int8_t   ledTrimPct = 0;          // LED-Anpassung in % vom Tagessoll (Standard-Ablauf), -30..+10
};
struct GrowState { bool started=false; uint32_t start_epoch=0; uint16_t total_days=90; bool profi_mode=false;
  uint32_t flower_epoch=0; uint8_t flower_trigger=0; // 0=tagebasiert, 1=höhebasiert
  uint32_t flower_pending_epoch=0; // 0=kein ausstehender Wechsel, sonst UTC-Timestamp Mitternacht
  float flower_led_pct=-1.0f; // LED-Tagessoll beim höhengesteuerten Blütestart, < 0 = nicht gesetzt
};
struct DryingState {
  bool active=false; uint32_t start_epoch=0;
  float    last_erh = NAN;          // letzte Gleichgewichtsfeuchte aus dem Feuchte-Check [%]
  uint32_t last_erh_epoch = 0;
  bool     last_erh_aborted = false;
  uint32_t ready_epoch = 0;         // erstmals "bereit zum Fermentieren" erkannt
  bool     ready_notified = false;
  bool     hold_notified = false;   // Hinweis "Zieldauer erreicht" verschickt
};
struct NotifyCfg { bool enabled=false; String phone; String apikey; };
struct StepperCfg { float max_travel_mm = 440.0f; };
struct ToFCfg { int16_t offset_mm = 0; int16_t corr_near_mm = 0; int16_t corr_far_mm = 0; int16_t led_adj_mm = 0; }; // Korrektur bei 50 / 250 mm, siehe tof_fit.h
struct GlobalSilentCfg {
  bool enabled = false;
  uint8_t startH = 22, startM = 0;
  uint8_t endH = 6, endM = 0;
  float fanExhaustMin = 20, fanExhaustMax = 40;
  float fanCirc = 30;
  bool pumpEnabled = false;
};
struct DoorActionCfg {
  bool pauseControl    = false;
  bool lightOn         = false;
  bool pumpOff         = false;
  bool liftPanel       = false;
  bool approachOnClose = false;
};
struct NebulizerCfg {
  bool     enabled    = false;
  uint16_t delayMin   = 5;
  uint16_t minOnS     = 30;
  uint16_t cooldownS  = 120;
};

// Kurzer Statustext, den der Update-Task schreibt und der Webserver-Task liest
class SharedText {
public:
  SharedText(const char* s = "") { set_(s); }
  SharedText& operator=(const char* s)   { set_(s); return *this; }
  SharedText& operator=(const String& s) { set_(s.c_str()); return *this; }
  String str() const {
    char tmp[sizeof(buf_)];
    portENTER_CRITICAL(&mux_); memcpy(tmp, buf_, sizeof(tmp)); portEXIT_CRITICAL(&mux_);
    return String(tmp);
  }
private:
  void set_(const char* s) {
    char tmp[sizeof(buf_)] = {0};
    strlcpy(tmp, s ? s : "", sizeof(tmp));
    portENTER_CRITICAL(&mux_); memcpy(buf_, tmp, sizeof(tmp)); portEXIT_CRITICAL(&mux_);
  }
  char buf_[128];
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

class WebCtrl {
public:
  WebCtrl();

  void begin(plant_ctrl::PlantCtrl* ctrl,
             RTC_Ctrl* rtc,
             net_ctrl::NetCtrl* net);

  // Optionale Hardware-Referenzen für Setup/Tests (LED-DAC, Lüfter, Stepper, ToF)
  void setHardware(GP8211Ctrl* dac, FanCtrl* fan, FanCtrl* fan2, FanCtrl* fan3, StepperCtrl* stepper, ToFCtrl* tof, SHT41Ctrl* shtIn = nullptr, SHT41Ctrl* shtOut = nullptr);
  void setMqtt(MqttCtrl* mqtt);

  void loop(); // broadcast status, reboot scheduling, probes

  // Config IO
  bool loadAppCfg(AppCfg& out);
  bool saveAppCfg(const AppCfg& c);
  bool loadGrow(GrowState& out);
  bool saveGrow(const GrowState& g);
  bool loadDrying(DryingState& out);
  bool saveDrying(const DryingState& d);
  bool loadDryingCfg(plant_ctrl::DryingConfig& out);
  bool saveDryingCfg(const plant_ctrl::DryingConfig& c);
  bool loadNotify(NotifyCfg& out);
  bool saveNotify(const NotifyCfg& n);
  bool loadStepperCfg(StepperCfg& out);
  bool saveStepperCfg(const StepperCfg& c);
  bool loadTofCfg(ToFCfg& out);
  bool saveTofCfg(const ToFCfg& c);
  bool loadPhases(plant_ctrl::PlantCtrl* ctrl);
  bool savePhases(plant_ctrl::PlantCtrl* ctrl);
  bool loadMqttCfg(MqttConfig& out);
  bool saveMqttCfg(const MqttConfig& c);
  bool loadGlobalSilent(GlobalSilentCfg& out);
  bool saveGlobalSilent(const GlobalSilentCfg& c);
  bool loadDoorActions(DoorActionCfg& out);
  bool saveDoorActions(const DoorActionCfg& c);
  bool loadNebulizerCfg(NebulizerCfg& out);
  bool saveNebulizerCfg(const NebulizerCfg& c);

private:
  // HTTP handlers
  void setupRoutes_();
  void registerUpdateRoutes_();
  void sendFile_(AsyncWebServerRequest* req, const char* path, const char* mime);
  String makeStatusJson_();
  String makeInfoJson_();
  static String urlEncode_(const String& s);
  String makeSetupStatusJson_();

  void addModulesStatusToJson_(JsonVariant doc);
  void addTofDataToJson_(JsonVariant doc);
  void addStepperStatusToJson_(JsonVariant doc);
  
  // Update helpers (TAR-based package with optional firmware.bin and www/* assets)
  bool handlePackageUploadBegin_();
  bool handlePackageUploadWrite_(const uint8_t* data, size_t len);
  bool handlePackageUploadEnd_(bool& fwUpdated, int& filesUpdated, String& err);
  bool applyPackageFromFile_(const char* tarPath, bool& fwUpdated, int& filesUpdated, String& err);
  bool downloadToFile_(const String& url, const char* path);
  bool parseOctal_(const char* str, size_t n, uint32_t& out);
  bool ensureDir_(const String& path);
  bool isSafeAssetPath_(const String& name);
  // Update config (manifest URL)
  bool loadUpdateCfg_(String& manifestUrl, String& ghOwner, String& ghRepo, String& ghAsset);
  bool saveUpdateCfg_(const String& manifestUrl, const String& ghOwner, const String& ghRepo, const String& ghAsset);
  String manifestUrl_();
  bool ghLatestTarUrl_(String& outUrl, String& outLatestTag, String& outChangelog);

  // FS diagnostics
  String fsInfoJson_();
  String fsListJson_(const char* path);
  bool fileExists_(const char* path);

public: // Triggerable via MQTT
  // Async update job
  void startRemoteUpdateJob_();

private:
  void startApplyUploadedJob_();
  static void updateTaskTrampoline_(void* arg);
  void updateTaskRun_(bool remote, const String& localTarPath);
  String updateProgressJson_();

  // WhatsApp
  // Blockiert (HTTPS) -> nur aus notifyTask_. startNotifyJob_() kehrt sofort zurück.
  bool whatsappSend_(const String& phone, const String& apikey, const String& message);
  struct NotifyJob { WebCtrl* self; String phone; String apikey; String msg; bool isTest; };
  enum class NotifyTest : uint8_t { idle, running, ok, failed };
  volatile NotifyTest notifyTest_ = NotifyTest::idle;
  bool startNotifyJob_(const String& phone, const String& apikey, const String& msg, bool isTest);
  static void notifyTask_(void* arg);
  String notifyStatusText_();

  void checkStepperCalibration_();

private:
  plant_ctrl::PlantCtrl* ctrl_ = nullptr;
  RTC_Ctrl* rtc_ = nullptr;
  net_ctrl::NetCtrl* net_ = nullptr;
  GP8211Ctrl* dac_ = nullptr;
  FanCtrl* fan_ = nullptr;
  FanCtrl* fan2_ = nullptr;
  FanCtrl* fan3_ = nullptr;
  StepperCtrl* step_ = nullptr;
  ToFCtrl* tof_ = nullptr;
  SHT41Ctrl* shtIn_ = nullptr;
  SHT41Ctrl* shtOut_ = nullptr;
  MqttCtrl* mqtt_ = nullptr;

  AsyncWebServer http_{80};
  AsyncWebSocket ws_{"/ws"};

  AppCfg app_;
  GrowState grow_;
  DryingState drying_;
  plant_ctrl::DryingConfig drying_cfg_;
  NotifyCfg notify_;
  StepperCfg stepper_cfg_;
  ToFCfg tof_cfg_;
  MqttConfig mqtt_cfg_;
  GlobalSilentCfg silent_;
  DoorActionCfg door_actions_;
  NebulizerCfg nebulizer_cfg_;
  grow_process::GrowProcess grow_proc_;

  uint32_t nextPushAt_ = 0;
  uint32_t nextProbeAt_ = 0;
  uint32_t rebootAt_ = 0;
  // RTC sync
  uint32_t lastRtcSyncYMD_ = 0; // YYYYMMDD of last RTC sync
  bool rtcSyncedOnce_ = false;
  bool rtcPresent_ = false; // Neu: Status merken
  bool syncRTCFromSystem_();
  bool syncSystemFromRTC_();
  void syncControllerStage_();
  uint16_t effectiveGrowTotalDays_() const;
  float ledPlanPct_ = NAN;   // LED-Tagessoll laut Ablauf (vor Anpassung und Legal-Grenze)
  float ledTargetPct_ = NAN; // LED-Soll nach Anpassung und Legal-Grenze
  bool setLedTrim_(int pct); // speichert die LED-Anpassung und wendet sie sofort an
  uint8_t heightTriggerCount_ = 0;           // Debounce für höhenbasierte Blüteauslösung
  bool initialApproachCheckPending_ = false; // true = nach Grow-START oder Tür-zu warten bis Anfahrt fertig
  bool lastDoorWasOpen_ = false;             // Tür-Flanken-Erkennung für approachOnClose

  // Plant height EMA smoothing
  float    plantEma_          = -1.0f;
  uint32_t plantEmaVersion_   = 0;
  bool     plantDoorWasOpen_  = false;
  // Daily trend accumulation
  int      plantTrendAccum_   = 0;
  int      plantTrendCount_   = 0;
  uint16_t plantTrendLastDay_ = 0;

  // Wuchshöhe: nur in der Lichtphase nachgeführt, sinkt nur bei Rückschnitt (siehe lumina::plant::GROWTH_*)
  float    growthMm_          = -1.0f;  // < 0 = noch kein Wert
  int      growthSavedMm_     = -1;     // zuletzt in NVS gespeichert
  bool     growthLight_       = false;  // Licht laut Zeitplan an (bei geschlossener Tür bewertet)
  uint32_t growthLightSince_  = 0;      // millis() seit Licht an
  bool     growthBelow_       = false;  // geglättete Höhe liegt deutlich unter der Wuchshöhe …
  uint32_t growthBelowSince_  = 0;      // … seit diesem Zeitpunkt
  bool     growthCutCheck_    = false;  // Tür wurde geschlossen: nächste Messung auf Rückschnitt prüfen
  void updateGrowth_(int rawPh, bool fresh, bool doorOpen);
  void setGrowth_(float mm, const char* why);
  void saveGrowth_();
  void loadGrowth_();

  void savePlantTrendDay_(uint16_t day, int avgMm);
  // Messungen des laufenden Tages überstehen so einen Neustart (NVS)
  void savePlantTrendToday_();
  void loadPlantTrendToday_();
  void resetPlantTrend_();

  // Wasserstand (Schwimmerschalter, LOW = OK, HIGH = zu niedrig)
  void     waterTick_(uint32_t now);
  bool     waterKnown_     = false;  // entprellter Zustand liegt vor
  bool     waterLow_       = false;
  bool     waterRaw_       = false;
  uint32_t waterRawSince_  = 0;
  bool     waterRawInit_   = false;

  // Telemetrie (anonymer Ping in main.cpp), abschaltbar
  bool telemetryOn_ = true;
  void saveTelemetry_(bool on);

  // Trocknung: Tageszähler, Verlauf (NDJSON) und Hinweise
  uint16_t dryingDay_() const;
  void     dryingTick_(uint32_t now);
  void     appendDryingLog_(const String& line);
  void     notifyUser_(const String& msg);
  uint32_t lastDryLogMs_  = 0;
  bool     dryLogPending_ = true;   // erster Messpunkt direkt nach Start/Boot
  uint32_t lastErhSeq_    = 0;

  // CSV Grow-Daten-Log
  uint32_t         lastLogMs_    = 0;
  volatile int     logLineCount_ = 0;  // Async-Task sicher (HTTP-Handler liest, Loop schreibt)
  void     initGrowLog_();
  void     logGrowData_();
  void     logEvent_(const char* event);
  void     writeLogLine_(const char* event);
  void     rotateGrowLog_();
  bool     ensureGrowLogSpace_();

  // Diagnose-Log (/diag_log.csv + MQTT)
  void     flushDiagLog_();
  std::vector<String> diagMqttQueue_;
  uint32_t diagLogDropped_ = 0;

  // Temporary file for package upload/download
  String pkgTempPath_ = "/.update_pkg.tar";
  File uploadFile_; // kept open across chunks during manual upload
  AsyncWebServerRequest* uploadReq_ = nullptr; // Anfrage, der der laufende Upload gehört
  String uploadErr_;                           // erster Fehler beim Schreiben des Pakets
  void abortUpload_(const String& err);

  // Update job state
  bool updateJobRunning_ = false;
  SharedText updatePhase_{"idle"}; // idle|checking|downloading|applying|done|error
  SharedText updateMsg_;
  bool updateOk_ = false;
  bool updateFwUpdated_ = false;
  int updateFilesUpdated_ = 0;
  SharedText updateErr_;
  // Progress counters
  int32_t updateDLTotal_ = -1;
  int32_t updateDLSoFar_ = 0;
  int32_t updateApplyTotal_ = -1;
  int32_t updateApplySoFar_ = 0;

  // ToF calibration background task
  enum class TofCalibState { idle, running, done, error };
  volatile TofCalibState tofCalibState_ = TofCalibState::idle;
  int tofCalibMeasured_ = -1;
  int tofCalibOffset_ = 0;
  static void tofCalibTaskTrampoline_(void* arg);
  void tofCalibTaskRun_();

  // Messfahrt des Abstandssensors: Auswertung und Langzeit-Log (/tof_calib.csv)
  int      scanHeightMm_  = 0;        // eingegebene Pflanzenhöhe
  uint32_t scanSeenRun_   = 0;        // zuletzt ausgewertete Fahrt
  uint32_t scanLogNo_     = 0;        // fortlaufende Nummer im Log (NVS)
  bool     scanLogFailed_ = false;    // Log voll oder nicht beschreibbar
  void     scanTickWeb_();
  bool     writeScanLog_();
  String   makeScanJson_();

  // Pflanzenhöhe aus Motorposition und Sensor, -1 = nicht bestimmbar.
  // reliableOnly: nur Messungen im Messbereich (LED-Abstand bis 250 mm) zulassen.
  int      measuredPlantHeight_(bool reliableOnly) const;
  bool     plantHeightOk_ = false;    // aktuelle Messung liegt im Messbereich
  String   phaseText_(uint16_t growDay);

  // Background: daily auto-check for updates (03:00)
  volatile bool updateCheckJobRunning_ = false;
  bool latestKnownHasUpdate_ = false;
  String latestKnownTag_;
  uint32_t lastUpdateCheckMs_ = 0;  // Millis of last check
    bool firstUpdateCheckDone_ = false;
  static void updateCheckTaskTrampoline_(void* arg);
  void updateCheckTaskRun_();
  bool startUpdateCheck_();
  // Ergebnis der letzten Suche; nur lesen, wenn updateCheckJobRunning_ false ist
  bool   checkOk_ = false;
  String checkLatest_;
  String checkChangelog_;

  // Background WiFi connect (avoids blocking AsyncTCP task → WDT)
  struct WifiConnectArgs { net_ctrl::NetCtrl* net; WebCtrl* self; };
  static void wifiConnectTask_(void* arg);
  volatile bool wifiConnectRunning_ = false;

  // Manual LED Fading (for Setup/Manual tests)
  float targetDacPct_ = 0.0f;
  float currentDacPct_ = 0.0f;
  uint32_t lastDacFadeMs_ = 0;
  bool setupLedAutoOn_ = false;
};

} // namespace web_ctrl
