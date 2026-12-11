#include "web_ctrl.h"
#include <climits>
#include "rtc_ctrl.h"
#include "plant_ctrl.h"
#include "net_ctrl.h"
#include "../../include/health.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Update.h>
#include <Preferences.h>
#include "../../include/version.h"
#include "../../include/lumina_config.h"
#include "../../include/setup_flag.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "gp8211_ctrl.h"
#include "fan_ctrl.h"
#include "stepper_ctrl.h"
#include "tof_ctrl.h"
#include "sht41_ctrl.h"
#include <LittleFS.h>
#include <atomic>
#include <memory>
#include <diag_log.h>

using namespace web_ctrl;
using net_ctrl::NetCtrl;

// ── Grow-Daten CSV-Log Konstanten ───────────────────────────────────────────
// Das Log besteht aus zwei Segmenten (aktuell + vorheriges). Ist das aktuelle
// voll, wird es per Rename zum vorherigen – keine Kopie, kein doppelter
// Speicherbedarf. Der Download liefert beide Segmente als eine CSV aus.
static const char*   GROW_LOG_PATH     = "/grow_data.csv";      // aktuelles Segment
static const char*   GROW_LOG_OLD_PATH = "/grow_data_old.csv";  // vorheriges Segment
static const char*   GROW_LOG_TMP      = "/grow_data.tmp";      // Rest des früheren Kopier-Trims
static const char*   GROW_LOG_HEADER =
  "Datum;Zeit;Grow_Tag;Phase;Sorte;Temp_In_C;RH_In_Proz;VPD_Leaf_kPa;VPD_Air_kPa;VPD_Leaf_Offset_C;Taupunkt_C;"
  "Temp_Aus_C;RH_Aus_Proz;LED_Proz;Abluft1_Proz;Abluft2_Proz;Umluft_Proz;"
  "Hoehe_mm;Hoehe_roh_mm;Canopy_cm;LED_Abst_mm;Stepper_mm;Topf_mm;Substrat_mm;Tuer_offen;Event";
static const size_t  GROW_LOG_MIN_FREE = 128UL * 1024UL; // Reserve für Konfig-/Trend-Dateien im LittleFS

// Segmentgröße nach Partitionsgröße: Geräte mit alter 3-MB-Partition (nur per OTA
// aktualisiert) brauchen Platz für Web-UI + OTA-Paket (~2,2 MB).
static size_t growLogSegMax_() {
  static size_t seg = 0;
  if (seg) return seg;
  const size_t total = LittleFS.totalBytes();  // 0 = (noch) nicht gemountet → nicht cachen
  const size_t s = (total >= 8UL * 1024UL * 1024UL)
                   ? 2UL * 1024UL * 1024UL   // ~100 Tage je Segment, gesamt ≤ 4 MB
                   : 512UL * 1024UL;         // ~25 Tage je Segment, gesamt ≤ 1 MB
  if (total) seg = s;
  return s;
}

// Laufende CSV-Downloads (async_tcp-Task); solange > 0 wird nicht rotiert/gelöscht
static std::atomic<int> s_growLogReaders{0};

static size_t growLogFileSize_(const char* path) {
  if (!LittleFS.exists(path)) return 0;
  File f = LittleFS.open(path, "r");
  const size_t sz = f ? f.size() : 0;
  if (f) f.close();
  return sz;
}

static size_t growLogFsFree_() {
  const size_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  return (total > used) ? (total - used) : 0;
}

// Datenzeilen (ohne Kopfzeile) blockweise zählen
static int growLogCountLines_(const char* path) {
  if (!LittleFS.exists(path)) return 0;
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  uint8_t buf[512];
  int lines = 0;
  size_t n;
  while ((n = f.read(buf, sizeof(buf))) > 0)
    for (size_t i = 0; i < n; i++) if (buf[i] == '\n') lines++;
  f.close();
  return (lines > 1) ? (lines - 1) : 0;
}
// ────────────────────────────────────────────────────────────────────────────

// ── Diagnose-Log (Motor/Lüfter/LED/Tür/Neustart) ────────────────────────────
// Zwei Segmente wie beim Grow-Log (Rotation per Rename). Dateien ohne Kopfzeile;
// BOM + Kopfzeile setzt erst der Download davor.
static const char*  DIAG_LOG_PATH     = "/diag_log.csv";
static const char*  DIAG_LOG_OLD_PATH = "/diag_log_old.csv";
static const char*  DIAG_LOG_HEADER   = "Datum;Zeit;Uptime_s;Task;Kategorie;Ereignis";
static const size_t DIAG_LOG_MIN_FREE = 96UL * 1024UL;
static size_t diagLogSegMax_() {
  return (LittleFS.totalBytes() >= 8UL * 1024UL * 1024UL) ? 128UL * 1024UL : 48UL * 1024UL;
}
static std::atomic<int> s_diagLogReaders{0};
// ────────────────────────────────────────────────────────────────────────────

// ── Kalibrier-Log der Messfahrten (eine Zeile je Messpunkt) ─────────────────
// Wird nie rotiert: Es soll über viele Grows wachsen, um daraus feste Korrekturwerte abzuleiten.
static const char*  SCAN_LOG_PATH   = "/led_calib.csv";
static const char*  SCAN_LOG_HEADER =
  "Datum;Zeit;Fahrt;Ergebnis;Grow_Tag;Phase;Sorte;Pflanze_mm;Topf_mm;Substrat_mm;Box_cm;LED_Proz;"
  "Stepper_mm;LED_Echt_mm;LED_Gemessen_mm;Abweichung_mm;Streuung_mm;Signal_MCPS;Status;Messungen;"
  "Vorschlag_50_mm;Vorschlag_250_mm;Restfehler_mm;Aktiv_50_mm;Aktiv_250_mm;Offset_mm";
static size_t scanLogMax_() {
  return (LittleFS.totalBytes() >= 8UL * 1024UL * 1024UL) ? 1024UL * 1024UL : 128UL * 1024UL;
}
static const char* scanErrorKey_(plant_ctrl::ScanError e) {
  using plant_ctrl::ScanError;
  switch (e) {
    case ScanError::Busy:        return "scan busy";
    case ScanError::Door:        return "door open";
    case ScanError::Drying:      return "Drying mode active";
    case ScanError::Motor:       return "motor error";
    case ScanError::NoTof:       return "no tof";
    case ScanError::Cabinet:     return "cabinet must be 80 or 100";
    case ScanError::TooTall:     return "plant too tall";
    case ScanError::TooSmall:    return "plant too small";
    case ScanError::Mismatch:    return "height mismatch";
    case ScanError::Timeout:     return "scan timeout";
    case ScanError::Stopped:     return "scan stopped";
    case ScanError::Interrupted: return "scan interrupted";
    default:                     return "";
  }
}
// ────────────────────────────────────────────────────────────────────────────

// ── Trocknung: Zustands-/Reife-Texte ────────────────────────────────────────
static const char* dryStateKey_(plant_ctrl::DryState s) {
  using plant_ctrl::DryState;
  switch (s) {
    case DryState::TooHumid:   return "too_humid";
    case DryState::InRange:    return "in_range";
    case DryState::TooDry:     return "too_dry";
    case DryState::FreshAir:   return "fresh_air";
    case DryState::MoldGuard:  return "mold_guard";
    case DryState::Check:      return "check";
    case DryState::Door:       return "door";
    case DryState::SensorFail: return "sensor_fail";
    default:                   return "off";
  }
}
static const char* dryStateText_(plant_ctrl::DryState s) {
  using plant_ctrl::DryState;
  switch (s) {
    case DryState::TooHumid:   return "Zu feucht – Abluft läuft";
    case DryState::InRange:    return "Im Zielbereich";
    case DryState::TooDry:     return "Zu trocken – Abluft aus";
    case DryState::FreshAir:   return "Frischluft-Puls";
    case DryState::MoldGuard:  return "Schimmelschutz aktiv";
    case DryState::Check:      return "Feuchte-Check läuft";
    case DryState::Door:       return "Tür offen – pausiert";
    case DryState::SensorFail: return "Sensorfehler – nur Frischluft";
    default:                   return "Aus";
  }
}
static bool dryErhReady_(float erh, bool aborted) {
  return !isnan(erh) && !aborted && erh <= lumina::drying::READY_ERH;
}
// Trocknungsstand aus der letzten Gleichgewichtsfeuchte (ERH); ohne Messung grob
// aus dem Trocknungstag geschätzt.
static const char* dryStageKey_(float erh, bool aborted, uint16_t day, uint16_t targetDays, bool& estimated) {
  estimated = false;
  if (!isnan(erh)) {
    if (aborted || erh >= 75.0f)                 return "fresh";
    if (erh >= 68.0f)                            return "drying";
    if (erh > lumina::drying::READY_ERH)         return "main";
    if (erh >= lumina::drying::OVERDRY_ERH)      return "ready";
    return "overdry";
  }
  if (day == 0) return "unknown";
  estimated = true;
  if (day <= 2) return "fresh";
  return ((float)day / (float)(targetDays ? targetDays : 1) < 0.5f) ? "drying" : "main";
}
static const char* dryStageText_(const char* key) {
  if (!strcmp(key, "fresh"))   return "Frisch";
  if (!strcmp(key, "drying"))  return "Antrocknen";
  if (!strcmp(key, "main"))    return "Hauptphase";
  if (!strcmp(key, "ready"))   return "Bereit zum Fermentieren";
  if (!strcmp(key, "overdry")) return "Übertrocknet";
  return "-";
}

// ── Trocknungsverlauf (NDJSON) ──────────────────────────────────────────────
static const char*    DRY_LOG_PATH     = "/drying_log.ndjson";
static const char*    DRY_LOG_TMP      = "/drying_log.tmp";
static const uint32_t DRY_LOG_EVERY_MS = 15UL * 60UL * 1000UL; // Messpunkt alle 15 min
static const size_t   DRY_LOG_TRIM_AT  = 200000UL;             // ~30 Tage @ 15 min
// ────────────────────────────────────────────────────────────────────────────

static void removeStalePlainAssets_(); // Definition bei sendFile_

// NVS Namespaces
static const char* NVS_APP = "app";
static const char* NVS_GROW = "grow";
static const char* NVS_DRY = "drying";
static const char* NVS_NOTIFY = "notify";
static const char* NVS_STEPPER = "stepper";
static const char* NVS_TOF = "tof";
static const char* NVS_UPDATE = "update_cfg";
static const char* NVS_PHASES = "cfg_phases";
static const char* NVS_MQTT = "mqtt";
static const char* NVS_SILENT = "cfg_silent";
static const char* NVS_DOOR_ACT = "cfg_door_act";
static const char* NVS_NEB      = "cfg_neb";
static const char* NVS_TELEMETRY = "telemetry"; // auch in main.cpp benutzt
static const char* NVS_TREND    = "trend";

// GitHub Releases (latest) defaults – fest im Code hinterlegt.
// Das Repo ist öffentlich: Abfrage und Download laufen ohne Zugangsschlüssel. Niemals einen
// Schlüssel einkompilieren – er wäre aus den veröffentlichten Firmware-Dateien auslesbar.
static const char* GH_OWNER = "SleXx88";
static const char* GH_REPO  = "LuminaGrowX";
static const char* GH_ASSET = "LuminaGrowX_Update.tar";
static const char* UPDATE_MANIFEST_URL = ""; // leer -> aus NVS lesen

// true, wenn "latest" (z.B. "V1.3.5") neuer als die laufende Firmware ist. Ein älteres
// Release (Testgerät mit noch unveröffentlichter Version) zählt nicht als Update.
static bool isNewerThanFw_(const String& latest) {
  int l[3] = {0, 0, 0}, c[3] = {0, 0, 0};
  const bool okL = sscanf(latest.c_str(), "%*[vV]%d.%d.%d", &l[0], &l[1], &l[2]) >= 2;
  const bool okC = sscanf(FW_VERSION, "%*[vV]%d.%d.%d", &c[0], &c[1], &c[2]) >= 2;
  if (!okL || !okC) return latest.length() && !latest.equalsIgnoreCase(FW_VERSION); // unbekanntes Format
  for (int i = 0; i < 3; ++i) if (l[i] != c[i]) return l[i] > c[i];
  return false;
}

WebCtrl::WebCtrl() : targetDacPct_(0.0f), currentDacPct_(0.0f), lastDacFadeMs_(0), latestKnownTag_(FW_VERSION), setupLedAutoOn_(false) {}

bool WebCtrl::loadAppCfg(AppCfg& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_APP, true)) return false;
  if (prefs.isKey("seed")) out.seed = prefs.getString("seed");
  else out.seed = "";
  if (prefs.isKey("name")) out.name = prefs.getString("name");
  else out.name = "LisaPro";
  out.fanCirc = prefs.getFloat("fanCirc", 50.0f);
  out.lcFilterAddon = prefs.getBool("lcFilter", false);
  out.cabinetHeight = (uint16_t)prefs.getUInt("cabinet", 80);
  out.potHeight_mm       = (uint16_t)prefs.getUInt("potHeight", 230);
  out.substrateOffset_mm = (int16_t)prefs.getInt("substrOff", 15);
  out.potCustom          = prefs.getBool("potCustom", false);
  out.plantType          = prefs.getUChar("plantType", 0);
  out.cannabisType       = prefs.getUChar("cannabisTyp", 0);
  out.legalMode          = prefs.getBool("legalMode", true);
  out.waterMonitor       = prefs.getBool("waterMon", true);
  out.waterSeen          = prefs.getBool("waterSeen", false);
  out.ledTrimPct         = (int8_t)constrain((int)prefs.getChar("ledTrim", 0), lumina::led::TRIM_MIN_PCT, lumina::led::TRIM_MAX_PCT);
  prefs.end();
  app_ = out;
  if (ctrl_) { ctrl_->setGlobalFanCirc(out.fanCirc); ctrl_->setCabinetHeight(out.cabinetHeight); ctrl_->setFan3LcFilter(out.lcFilterAddon); }
  return true;
}
bool WebCtrl::saveAppCfg(const AppCfg& c) {
  Preferences prefs;
  if (!prefs.begin(NVS_APP, false)) return false;
  prefs.putString("seed", c.seed);
  prefs.putString("name", c.name);
  prefs.putFloat("fanCirc", c.fanCirc);
  prefs.putBool("lcFilter", c.lcFilterAddon);
  prefs.putUInt("cabinet", (uint32_t)c.cabinetHeight);
  prefs.putUInt("potHeight", (uint32_t)c.potHeight_mm);
  prefs.putInt("substrOff",  (int32_t)c.substrateOffset_mm);
  prefs.putBool("potCustom", c.potCustom);
  prefs.putUChar("plantType", c.plantType);
  prefs.putUChar("cannabisTyp", c.cannabisType);
  prefs.putBool("legalMode", c.legalMode);
  prefs.putBool("waterMon", c.waterMonitor);
  prefs.putChar("ledTrim", c.ledTrimPct);
  prefs.putBool("waterSeen", c.waterSeen);
  prefs.end();
  app_ = c;
  if (ctrl_) { ctrl_->setGlobalFanCirc(c.fanCirc); ctrl_->setCabinetHeight(c.cabinetHeight); ctrl_->setFan3LcFilter(c.lcFilterAddon); }
  Serial.printf("[WEB] App config saved (Name: %s, FanCirc: %.1f%%, Cabinet: %dcm, LCFilter: %d)\n", c.name.c_str(), c.fanCirc, c.cabinetHeight, c.lcFilterAddon);
  return true;
}
bool WebCtrl::setLedTrim_(int pct) {
  if (pct < lumina::led::TRIM_MIN_PCT || pct > lumina::led::TRIM_MAX_PCT) return false;
  if (app_.ledTrimPct != pct) {
    AppCfg c = app_;
    c.ledTrimPct = (int8_t)pct;
    saveAppCfg(c);
    Serial.printf("[WEB] LED-Anpassung: %+d %% vom Tagessoll\n", pct);
  }
  if (grow_.started) syncControllerStage_(); // sofort wirksam, nicht erst beim nächsten Minutentakt
  return true;
}
bool WebCtrl::loadGrow(GrowState& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_GROW, true)) return false;
  out.started = prefs.getBool("started", false);
  out.start_epoch = prefs.getUInt("start_epoch", 0);
  out.total_days = (uint16_t)prefs.getUInt("total_days", 90);
  out.profi_mode = prefs.getBool("profi_mode", false);
  out.flower_epoch = prefs.getUInt("flower_ep", 0);
  out.flower_trigger = prefs.getUChar("flower_tr", 0);
  out.flower_pending_epoch = prefs.getUInt("flower_pe", 0);
  out.flower_led_pct = prefs.getFloat("flower_led", -1.0f);
  prefs.end();
  grow_ = out; return true;
}
bool WebCtrl::saveGrow(const GrowState& g) {
  Preferences prefs;
  if (!prefs.begin(NVS_GROW, false)) return false;
  prefs.putBool("started", g.started);
  prefs.putUInt("start_epoch", g.start_epoch);
  prefs.putUInt("total_days", (uint32_t)g.total_days);
  prefs.putBool("profi_mode", g.profi_mode);
  prefs.putUInt("flower_ep", g.flower_epoch);
  prefs.putUChar("flower_tr", g.flower_trigger);
  prefs.putUInt("flower_pe", g.flower_pending_epoch);
  prefs.putFloat("flower_led", g.flower_led_pct);
  prefs.end();
  grow_ = g; return true;
}
bool WebCtrl::loadDrying(DryingState& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_DRY, true)) return false;
  out.active = prefs.getBool("active", false);
  out.start_epoch = prefs.getUInt("start_epoch", 0);
  out.last_erh = prefs.getFloat("erh", NAN);
  out.last_erh_epoch = prefs.getUInt("erh_ep", 0);
  out.last_erh_aborted = prefs.getBool("erh_ab", false);
  out.ready_epoch = prefs.getUInt("ready_ep", 0);
  out.ready_notified = prefs.getBool("ready_nt", false);
  out.hold_notified = prefs.getBool("hold_nt", false);
  prefs.end();
  drying_ = out; return true;
}
bool WebCtrl::saveDrying(const DryingState& d) {
  Preferences prefs;
  if (!prefs.begin(NVS_DRY, false)) return false;
  prefs.putBool("active", d.active);
  prefs.putUInt("start_epoch", d.start_epoch);
  prefs.putFloat("erh", d.last_erh);
  prefs.putUInt("erh_ep", d.last_erh_epoch);
  prefs.putBool("erh_ab", d.last_erh_aborted);
  prefs.putUInt("ready_ep", d.ready_epoch);
  prefs.putBool("ready_nt", d.ready_notified);
  prefs.putBool("hold_nt", d.hold_notified);
  prefs.end();
  drying_ = d; return true;
}
bool WebCtrl::loadDryingCfg(plant_ctrl::DryingConfig& out) {
  out = lumina::drying::defaultConfig(app_.lcFilterAddon);
  Preferences prefs;
  if (!prefs.begin(NVS_DRY, true)) { drying_cfg_ = out; return false; }
  out.targetDays       = (uint16_t)prefs.getUShort("c_days",   out.targetDays);
  out.rhStart          = prefs.getFloat("c_rh_s",              out.rhStart);
  out.rhEnd            = prefs.getFloat("c_rh_e",              out.rhEnd);
  out.rhBand           = prefs.getFloat("c_band",              out.rhBand);
  out.fanMax           = prefs.getFloat("c_fanmax",            out.fanMax);
  out.freshIntervalMin = prefs.getUShort("c_fr_int",           out.freshIntervalMin);
  out.freshDurationMin = prefs.getUShort("c_fr_dur",           out.freshDurationMin);
  out.checkEnabled     = prefs.getBool("c_chk_en",             out.checkEnabled);
  out.checkHour        = prefs.getUChar("c_chk_h",             out.checkHour);
  out.checkDurationMin = prefs.getUShort("c_chk_dur",          out.checkDurationMin);
  out.circMode         = prefs.getUChar("c_circ_m",            out.circMode);
  out.circPct          = prefs.getFloat("c_circ_p",            out.circPct);
  out.circOnMin        = prefs.getUShort("c_circ_on",          out.circOnMin);
  out.circPeriodMin    = prefs.getUShort("c_circ_per",         out.circPeriodMin);
  prefs.end();
  drying_cfg_ = out;
  if (ctrl_) ctrl_->setDryingConfig(out);
  return true;
}
bool WebCtrl::saveDryingCfg(const plant_ctrl::DryingConfig& c) {
  Preferences prefs;
  if (!prefs.begin(NVS_DRY, false)) return false;
  prefs.putUShort("c_days",    c.targetDays);
  prefs.putFloat("c_rh_s",     c.rhStart);
  prefs.putFloat("c_rh_e",     c.rhEnd);
  prefs.putFloat("c_band",     c.rhBand);
  prefs.putFloat("c_fanmax",   c.fanMax);
  prefs.putUShort("c_fr_int",  c.freshIntervalMin);
  prefs.putUShort("c_fr_dur",  c.freshDurationMin);
  prefs.putBool("c_chk_en",    c.checkEnabled);
  prefs.putUChar("c_chk_h",    c.checkHour);
  prefs.putUShort("c_chk_dur", c.checkDurationMin);
  prefs.putUChar("c_circ_m",   c.circMode);
  prefs.putFloat("c_circ_p",   c.circPct);
  prefs.putUShort("c_circ_on", c.circOnMin);
  prefs.putUShort("c_circ_per",c.circPeriodMin);
  prefs.end();
  drying_cfg_ = c;
  if (ctrl_) ctrl_->setDryingConfig(c);
  return true;
}
bool WebCtrl::loadNotify(NotifyCfg& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_NOTIFY, true)) return false;
  out.enabled = prefs.getBool("enabled", false);
  if (prefs.isKey("phone")) out.phone = prefs.getString("phone");
  else out.phone = "";
  if (prefs.isKey("apikey")) out.apikey = prefs.getString("apikey");
  else out.apikey = "";
  prefs.end();
  notify_ = out; return true;
}
bool WebCtrl::saveNotify(const NotifyCfg& n) {
  Preferences prefs;
  if (!prefs.begin(NVS_NOTIFY, false)) return false;
  prefs.putBool("enabled", n.enabled);
  prefs.putString("phone", n.phone);
  prefs.putString("apikey", n.apikey);
  prefs.end();
  notify_ = n; return true;
}

void WebCtrl::syncControllerStage_() {
  if (!ctrl_ || !grow_.started || !grow_.start_epoch) return;
  time_t now = time(nullptr);
  if (now < 1700000000) return; // Time not synced yet
  
  // Tag 0-basiert berechnen (Tag 1 = Index 0)
  uint32_t day = 0;
  if (now >= grow_.start_epoch) {
    day = (uint32_t)((now - grow_.start_epoch)/86400UL);
  }
  uint16_t currentDay = (uint16_t)day + 1;

  vpd_calc::GrowthStage stage = vpd_calc::GrowthStage::Seedling;
  bool stageFound = false;

  // Modus synchronisieren
  ctrl_->setProfiMode(grow_.profi_mode);

  // 1. Logik-Wahl: Profi-Modus oder JSON
  if (grow_.profi_mode) {
    // Im Profi-Modus bestimmen die NVS-Phaseneinstellungen den Zeitraum
    for (int i = 0; i < 3; i++) {
      auto st = (vpd_calc::GrowthStage)(i + 1);
      auto ps = ctrl_->getPhaseSettings(st);
      if (currentDay >= ps.dayStart && currentDay <= ps.dayEnd) {
        stage = st;
        stageFound = true;
        break;
      }
    }
    // Falls keine Phase passt, nehmen wir die letzte als Fallback
    if (!stageFound) stage = vpd_calc::GrowthStage::Flowering;
    
    initialApproachCheckPending_ = false; // Kein Höhen-Check im Profi-Modus
    ledPlanPct_ = NAN; ledTargetPct_ = NAN; // LED kommt aus den Profi-Phasen, ohne Anpassung
    ctrl_->setStage(stage);
    ctrl_->setCurrentGrowDay((uint16_t)day);
    ctrl_->setGrowMessages("Profi-Modus aktiv - Manuelle Regelung");
    return;
  } 
  
  if (grow_proc_.isLoaded()) {
    // --- Ausstehende Blüte-Umschaltung: Mitternacht erreicht? ---
    if (grow_.flower_pending_epoch > 0 && (uint32_t)now >= grow_.flower_pending_epoch) {
      const grow_process::GrowStep* flowerStep = grow_proc_.getStepByPhase("Flowering");
      if (flowerStep) {
        // start_epoch so setzen, dass currentDay = flowerStep->dayStart (1-basiert)
        grow_.start_epoch = (uint32_t)now - ((uint32_t)flowerStep->dayStart - 1UL) * 86400UL;
      }
      grow_.flower_epoch = (uint32_t)now;
      grow_.flower_pending_epoch = 0;
      saveGrow(grow_);
      // day und currentDay für diesen Zyklus neu berechnen
      if (now >= grow_.start_epoch) day = (uint32_t)((now - grow_.start_epoch) / 86400UL);
      currentDay = (uint16_t)day + 1;
      Serial.printf("[WEB] Flowering phase activated at midnight, currentDay=%u\n", currentDay);
    }

    const grow_process::GrowStep* step = grow_proc_.getStepForDay((int)currentDay);
    if (step) {
      if (step->phase == "Vegetative") stage = vpd_calc::GrowthStage::Vegetative;
      else if (step->phase == "Flowering") stage = vpd_calc::GrowthStage::Flowering;

      // --- Einmalige Höhenmessung nach Grow-START / Tür-zu (kein Debounce) ---
      if (initialApproachCheckPending_ && app_.plantType == 1
          && grow_.flower_epoch == 0 && grow_.flower_pending_epoch == 0) {
        bool stepperIdle = (step_ == nullptr) || (!step_->status().isMoving && !step_->status().isHoming);
        if (ctrl_ && ctrl_->isScanning()) stepperIdle = false; // Messfahrt abwarten
        if (stepperIdle) {
          initialApproachCheckPending_ = false; // nur einmal versuchen
          if (step_ != nullptr && ctrl_ != nullptr && !health::state().control_paused) {
            int ph = measuredPlantHeight_(true);
            int threshold = (app_.cannabisType == 1)
              ? lumina::cannabis::HEIGHT_SATIVA_MM
              : lumina::cannabis::HEIGHT_INDICA_MM;
            if (ph > 0 && ph >= threshold) {
              grow_.flower_epoch  = (uint32_t)now;
              grow_.flower_trigger = 1;
              grow_.flower_pending_epoch = 0;
              grow_.flower_led_pct = grow_proc_.getLedPercent((int)currentDay); // LED-Soll vor dem Wechsel halten
              // start_epoch sofort anpassen: currentDay springt direkt auf Flowering-dayStart
              const grow_process::GrowStep* flowerStep = grow_proc_.getStepByPhase("Flowering");
              if (flowerStep) {
                grow_.start_epoch = (uint32_t)now - ((uint32_t)flowerStep->dayStart - 1UL) * 86400UL;
                day = (uint32_t)((now - grow_.start_epoch) / 86400UL);
                currentDay = (uint16_t)day + 1;
                step = grow_proc_.getStepForDay((int)currentDay);
                stage = vpd_calc::GrowthStage::Flowering;
              }
              saveGrow(grow_);
              Serial.printf("[WEB] Initial-Anfahrt: Höhe %dmm >= %dmm, Blüte sofort aktiv (Tag %u)\n", ph, threshold, currentDay);
            } else {
              Serial.printf("[WEB] Initial-Anfahrt: Höhe %dmm < %dmm, kein Trigger\n", ph, threshold);
            }
          }
        }
      }

      // --- Höhenbasierte Blüteauslösung (Cannabis, Normal-Modus) ---
      // Nur auslösen wenn noch kein Flower-Epoch und kein ausstehender Wechsel
      if (app_.plantType == 1 && stage != vpd_calc::GrowthStage::Flowering
          && grow_.flower_epoch == 0 && grow_.flower_pending_epoch == 0) {
        bool canCalc = step_ != nullptr && ctrl_ != nullptr && !health::state().control_paused;
        if (canCalc) { auto st = step_->status(); canCalc = !st.isMoving && !st.isHoming; }
        if (canCalc) {
          int ph = measuredPlantHeight_(true);
          int threshold = (app_.cannabisType == 1)
            ? lumina::cannabis::HEIGHT_SATIVA_MM
            : lumina::cannabis::HEIGHT_INDICA_MM;
          if (ph > 0 && ph >= threshold) {
            heightTriggerCount_++;
            if (heightTriggerCount_ >= lumina::cannabis::HEIGHT_DEBOUNCE_COUNT) {
              // Auslöse-Timestamp speichern; start_epoch wird ERST bei Mitternacht angepasst
              grow_.flower_epoch  = (uint32_t)now; // Auslöse-Zeitpunkt für Anzeige
              grow_.flower_trigger = 1;
              grow_.flower_led_pct = grow_proc_.getLedPercent((int)currentDay); // LED-Soll vor dem Wechsel halten
              // Nächste lokale Mitternacht (berücksichtigt Zeitzone/Sommer-/Winterzeit)
              struct tm tmMidnight;
              localtime_r(&now, &tmMidnight);
              tmMidnight.tm_hour = 0; tmMidnight.tm_min = 0; tmMidnight.tm_sec = 0;
              tmMidnight.tm_mday += 1;
              grow_.flower_pending_epoch = (uint32_t)mktime(&tmMidnight);
              saveGrow(grow_);
              heightTriggerCount_ = 0;
              Serial.printf("[WEB] Height-triggered flowering at %dmm (threshold %dmm), switching at midnight %u\n",
                            ph, threshold, grow_.flower_pending_epoch);
              // Stage bleibt unverändert — Wechsel erst um Mitternacht
            }
          } else {
            heightTriggerCount_ = 0;
          }
        }
      }

      // --- Tagebasiertes Blüte-Epoch Tracking ---
      if (stage == vpd_calc::GrowthStage::Flowering && grow_.flower_epoch == 0) {
        grow_.flower_epoch = (uint32_t)now;
        grow_.flower_trigger = 0;
        saveGrow(grow_);
      }

      if (ctrl_->getStage() != stage) {
        ctrl_->setStage(stage);
      }
      ctrl_->setCurrentGrowDay((uint16_t)day);

      // Interpolierte Werte berechnen (start_epoch wurde bei Höhen-Trigger bereits angepasst,
      // daher liefert getStepForDay(day) immer den korrekten Step)
      float led, distMm, fExhMin, fExhMax, fCirc;
      const grow_process::GrowStep* activeStep = step;
      led     = grow_proc_.getLedPercent((int)currentDay);
      distMm  = grow_proc_.getTargetDistanceMm((int)currentDay);
      fExhMin = grow_proc_.getFanExhaustMin((int)currentDay);
      fExhMax = grow_proc_.getFanExhaustMax((int)currentDay);
      fCirc   = grow_proc_.getFanCirc((int)currentDay);

      // --- Höhengesteuerte Blüte: kein Sprung auf ledStart ---
      // Die LED startet mit dem Tagessoll vom Auslösetag und steigt bis zum Phasenende auf ledEnd.
      // Lag das Soll schon über ledStart, gilt der normale Verlauf (nie mehr Licht als geplant).
      if (stage == vpd_calc::GrowthStage::Flowering && grow_.flower_trigger == 1
          && grow_.flower_led_pct >= 0.0f && activeStep->phase == "Flowering"
          && grow_.flower_led_pct < activeStep->ledStart) {
        led = grow_proc_.interpolate(grow_.flower_led_pct, activeStep->ledEnd,
                                     activeStep->dayStart, activeStep->dayEnd, (int)currentDay);
      }

      // --- LED-Anpassung: Anteil vom Tagessoll ---
      ledPlanPct_ = led;
      if (app_.ledTrimPct != 0) led = constrain(led * (1.0f + (float)app_.ledTrimPct / 100.0f), 0.0f, 100.0f);

      // --- Legal-Mode LED-Cap ---
      if (app_.legalMode && app_.plantType == 1 && grow_.flower_epoch > 0) {
        uint32_t daysSinceFlower = (uint32_t)((now - grow_.flower_epoch) / 86400UL);
        if (daysSinceFlower >= (uint32_t)lumina::cannabis::LEGAL_LED_CAP_DAY) {
          if (led > lumina::cannabis::LEGAL_LED_MAX_PCT) {
            led = lumina::cannabis::LEGAL_LED_MAX_PCT;
          }
        }
      }

      ledTargetPct_ = led;

      // VPD-Zielband inkl. optionaler Rampe ab Phasenbeginn (vpdMinStart/vpdMaxStart/vpdRampDays)
      const float vpdMin = grow_proc_.getVpdMin((int)currentDay);
      const float vpdMax = grow_proc_.getVpdMax((int)currentDay);

      ctrl_->setDynamicGrowSettings(led, vpdMin, vpdMax, distMm, activeStep->lightHours,
                                    fExhMin, fExhMax, fCirc,
                                    activeStep->sunriseMin, activeStep->sunsetMin);

      // Grow-Message
      if (grow_.flower_trigger == 1 && stage == vpd_calc::GrowthStage::Flowering) {
        ctrl_->setGrowMessages("Blütephase (ausgelöst durch Pflanzenhöhe)");
      } else {
        ctrl_->setGrowMessages(grow_proc_.getMessage((int)currentDay));
      }
      return;
    }
  }

  // Fallback: Alte Logik wenn JSON fehlt und kein Profi-Modus
  if (currentDay <= 14) stage = vpd_calc::GrowthStage::Seedling;
  else if (currentDay <= 35) stage = vpd_calc::GrowthStage::Vegetative;
  else stage = vpd_calc::GrowthStage::Flowering;
  
  if (ctrl_->getStage() != stage) {
    ctrl_->setStage(stage);
  }
}

bool WebCtrl::loadStepperCfg(StepperCfg& out) {

    Preferences prefs;
    if (!prefs.begin(NVS_STEPPER, true)) return false;
    out.max_travel_mm = prefs.getFloat("max_travel_mm", 440.0f);
    prefs.end();
    stepper_cfg_ = out; return true;
}
bool WebCtrl::saveStepperCfg(const StepperCfg& c) {
    Preferences prefs;
    if (!prefs.begin(NVS_STEPPER, false)) return false;
    prefs.putFloat("max_travel_mm", c.max_travel_mm);
    prefs.end();
    stepper_cfg_ = c; return true;
}

bool WebCtrl::loadTofCfg(ToFCfg& out) {
    Preferences prefs;
    if (!prefs.begin(NVS_TOF, true)) return false;
    out.offset_mm   = (int16_t)prefs.getShort("offset_mm", 0);
    if (prefs.isKey("corr50")) {
      out.corr_near_mm = prefs.getShort("corr50", 0);
      out.corr_far_mm  = prefs.getShort("corr250", 0);
    } else {
      // Bis V1.3.5 gab es einen Faktor (raw * K - offset). Gleichwertig übernehmen, damit sich der
      // Abstand der LED nach dem Update nicht ändert. Die nächste Messfahrt ersetzt ihn.
      const float f = prefs.getFloat("scale_f", 1.0f);
      const float k = (f > 0.1f && f <= 2.0f) ? (f - 1.0f) / f : 0.0f; // Fehler je mm echtem Abstand
      namespace cal = lumina::calib;
      out.corr_near_mm = (int16_t)lroundf(constrain((cal::RANGE_MIN_MM + out.offset_mm) * k, cal::CORR_NEAR_MIN_MM, 0.0f));
      out.corr_far_mm  = (int16_t)lroundf(constrain((cal::RANGE_MAX_MM + out.offset_mm) * k, cal::CORR_FAR_MIN_MM, cal::CORR_FAR_MAX_MM));
    }
    out.led_adj_mm = (int16_t)constrain((int)prefs.getShort("led_adj", 0), -lumina::calib::LED_ADJ_MAX_MM, lumina::calib::LED_ADJ_MAX_MM);
    scanLogNo_ = prefs.getUInt("scan_no", 0);
    prefs.end();
    tof_cfg_ = out;
    return true;
}
bool WebCtrl::saveTofCfg(const ToFCfg& c) {
    Preferences prefs;
    if (!prefs.begin(NVS_TOF, false)) return false;
    prefs.putShort("offset_mm", (int16_t)c.offset_mm);
    prefs.putShort("corr50", c.corr_near_mm);
    prefs.putShort("corr250", c.corr_far_mm);
    prefs.putShort("led_adj", c.led_adj_mm);
    prefs.end();
    return true;
}

void WebCtrl::setMqtt(MqttCtrl* mqtt) {
    mqtt_ = mqtt;
    if (mqtt_) {
        // Apply currently loaded config
        mqtt_->begin(mqtt_cfg_, app_.name);
        
        // Register callback for MQTT commands (e.g. from HA Update Entity)
        mqtt_->onCommand([this](const String& topic, const String& payload) {
            if (topic.endsWith("/update/cmd") && payload == "install") {
                Serial.println("[MQTT] Remote update requested via HA");
                this->startRemoteUpdateJob_();
            } else if (topic.endsWith("/led_trim/set")) {
                // Läuft in der Hauptschleife (MqttCtrl::loop), daher hier speichern und anwenden
                String p = payload; p.trim();
                char* end = nullptr;
                const float v = strtof(p.c_str(), &end);
                if (p.length() == 0 || end == p.c_str() || isnan(v) || !this->setLedTrim_((int)lroundf(v))) {
                    Serial.printf("[MQTT] LED-Anpassung ungültig: '%s'\n", payload.c_str());
                }
                if (mqtt_) mqtt_->publishState(makeStatusJson_()); // HA zeigt sonst bis zum nächsten Takt den alten Wert
            }
        });
    }
}

bool WebCtrl::loadMqttCfg(MqttConfig& out) {
    Preferences prefs;
    if (!prefs.begin(NVS_MQTT, true)) return false;
    out.enabled = prefs.getBool("enabled", false);
    out.server = prefs.getString("server", "");
    out.port = (uint16_t)prefs.getUInt("port", 1883);
    out.user = prefs.getString("user", "");
    out.pass = prefs.getString("pass", "");
    prefs.end();
    mqtt_cfg_ = out;
    return true;
}

bool WebCtrl::saveMqttCfg(const MqttConfig& c) {
    Preferences prefs;
    if (!prefs.begin(NVS_MQTT, false)) return false;
    prefs.putBool("enabled", c.enabled);
    prefs.putString("server", c.server);
    prefs.putUInt("port", c.port);
    prefs.putString("user", c.user);
    prefs.putString("pass", c.pass);
    prefs.end();
    mqtt_cfg_ = c;
    if (mqtt_) mqtt_->setConfig(c);
    return true;
}

bool WebCtrl::loadGlobalSilent(GlobalSilentCfg& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_SILENT, true)) return false;
  out.enabled = prefs.getBool("enabled", false);
  out.startH = (uint8_t)prefs.getUInt("startH", 22);
  out.startM = (uint8_t)prefs.getUInt("startM", 0);
  out.endH = (uint8_t)prefs.getUInt("endH", 6);
  out.endM = (uint8_t)prefs.getUInt("endM", 0);
  out.fanExhaustMin = prefs.getFloat("fanExhMin", 20.0f);
  out.fanExhaustMax = prefs.getFloat("fanExhMax", 40.0f);
  out.fanCirc = prefs.getFloat("fanCirc", 30.0f);
  out.pumpEnabled = prefs.getBool("pumpEnabled", false);
  prefs.end();
  silent_ = out;
  if (ctrl_) {
    plant_ctrl::GlobalSilentSettings s;
    s.enabled = out.enabled;
    s.start.hour = out.startH; s.start.minute = out.startM;
    s.end.hour = out.endH; s.end.minute = out.endM;
    s.fanExhaustMin = out.fanExhaustMin; s.fanExhaustMax = out.fanExhaustMax;
    s.fanCirc = out.fanCirc;
    s.pumpEnabled = out.pumpEnabled;
    ctrl_->setGlobalSilent(s);
  }
  return true;
}

bool WebCtrl::saveGlobalSilent(const GlobalSilentCfg& c) {
  Preferences prefs;
  if (!prefs.begin(NVS_SILENT, false)) return false;
  prefs.putBool("enabled", c.enabled);
  prefs.putUInt("startH", c.startH);
  prefs.putUInt("startM", c.startM);
  prefs.putUInt("endH", c.endH);
  prefs.putUInt("endM", c.endM);
  prefs.putFloat("fanExhMin", c.fanExhaustMin);
  prefs.putFloat("fanExhMax", c.fanExhaustMax);
  prefs.putFloat("fanCirc", c.fanCirc);
  prefs.putBool("pumpEnabled", c.pumpEnabled);
  prefs.end();
  silent_ = c;
  if (ctrl_) {
    plant_ctrl::GlobalSilentSettings s;
    s.enabled = c.enabled;
    s.start.hour = c.startH; s.start.minute = c.startM;
    s.end.hour = c.endH; s.end.minute = c.endM;
    s.fanExhaustMin = c.fanExhaustMin; s.fanExhaustMax = c.fanExhaustMax;
    s.fanCirc = c.fanCirc;
    s.pumpEnabled = c.pumpEnabled;
    ctrl_->setGlobalSilent(s);
  }
  return true;
}

bool WebCtrl::loadDoorActions(DoorActionCfg& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_DOOR_ACT, true)) return false;
  out.pauseControl    = prefs.getBool("pause",    false);
  out.lightOn         = prefs.getBool("light",    false);
  out.pumpOff         = prefs.getBool("pump",     false);
  out.liftPanel       = prefs.getBool("lift",     false);
  out.approachOnClose = prefs.getBool("approach", false);
  prefs.end();
  door_actions_ = out;
  if (ctrl_) {
    plant_ctrl::DoorActionSettings s;
    s.pauseControl    = out.pauseControl;
    s.lightOn         = out.lightOn;
    s.pumpOff         = out.pumpOff;
    s.liftPanel       = out.liftPanel;
    s.approachOnClose = out.approachOnClose;
    ctrl_->setDoorActions(s);
  }
  return true;
}

bool WebCtrl::saveDoorActions(const DoorActionCfg& c) {
  Preferences prefs;
  if (!prefs.begin(NVS_DOOR_ACT, false)) return false;
  prefs.putBool("pause",    c.pauseControl);
  prefs.putBool("light",    c.lightOn);
  prefs.putBool("pump",     c.pumpOff);
  prefs.putBool("lift",     c.liftPanel);
  prefs.putBool("approach", c.approachOnClose);
  prefs.end();
  door_actions_ = c;
  if (ctrl_) {
    plant_ctrl::DoorActionSettings s;
    s.pauseControl    = c.pauseControl;
    s.lightOn         = c.lightOn;
    s.pumpOff         = c.pumpOff;
    s.liftPanel       = c.liftPanel;
    s.approachOnClose = c.approachOnClose;
    ctrl_->setDoorActions(s);
  }
  return true;
}

bool WebCtrl::loadNebulizerCfg(NebulizerCfg& out) {
  Preferences prefs;
  if (!prefs.begin(NVS_NEB, true)) return false;
  out.enabled   = prefs.getBool("neb_enabled",  false);
  out.delayMin  = (uint16_t)prefs.getUInt("neb_delay_m",  5);
  out.minOnS    = (uint16_t)prefs.getUInt("neb_min_on_s", 30);
  out.cooldownS = (uint16_t)prefs.getUInt("neb_cool_s",   120);
  prefs.end();
  nebulizer_cfg_ = out;
  if (ctrl_) {
    plant_ctrl::NebulizerConfig nc;
    nc.enabled   = out.enabled;
    nc.delayMin  = out.delayMin;
    nc.minOnS    = out.minOnS;
    nc.cooldownS = out.cooldownS;
    ctrl_->setNebulizerConfig(nc);
  }
  return true;
}

bool WebCtrl::saveNebulizerCfg(const NebulizerCfg& c) {
  Preferences prefs;
  if (!prefs.begin(NVS_NEB, false)) return false;
  prefs.putBool("neb_enabled",  c.enabled);
  prefs.putUInt("neb_delay_m",  (uint32_t)c.delayMin);
  prefs.putUInt("neb_min_on_s", (uint32_t)c.minOnS);
  prefs.putUInt("neb_cool_s",   (uint32_t)c.cooldownS);
  prefs.end();
  nebulizer_cfg_ = c;
  if (ctrl_) {
    plant_ctrl::NebulizerConfig nc;
    nc.enabled   = c.enabled;
    nc.delayMin  = c.delayMin;
    nc.minOnS    = c.minOnS;
    nc.cooldownS = c.cooldownS;
    ctrl_->setNebulizerConfig(nc);
  }
  return true;
}

#pragma pack(push, 1)
struct PhaseBlob {
  plant_ctrl::LightSchedule schedule;
  plant_ctrl::PhaseModeSettings settings;
};
#pragma pack(pop)

// Layout vor Einführung der VPD-Rampe (Dez 2026). PhaseModeSettings wurde nur am Ende
// erweitert, das Präfix ist identisch -> alte Blobs werden mit Rampe = 0 übernommen,
// damit ein Firmware-Update gespeicherte Profi-Einstellungen nicht verwirft.
struct PhaseModeSettingsV1 {
  uint16_t dayStart; uint16_t dayEnd;
  float ledStart; float ledEnd; float distStart; float distEnd;
  uint8_t lightHours; uint16_t sunriseMin; uint16_t sunsetMin;
  float vpdMin; float vpdMax; float fanExhaustMin; float fanExhaustMax;
};
#pragma pack(push, 1)
struct PhaseBlobV1 {
  plant_ctrl::LightSchedule schedule;
  PhaseModeSettingsV1 settings;
};
#pragma pack(pop)

bool WebCtrl::loadPhases(plant_ctrl::PlantCtrl* ctrl) {
  if (!ctrl) return false;
  Preferences prefs;
  if (!prefs.begin(NVS_PHASES, true)) {
    Serial.println(F("[WEB] loadPhases: Preferences.begin(PHASES, true) FAILED"));
    return false;
  }
  
  bool any = false;
  for (int i=0; i<3; ++i) {
    char key[8]; snprintf(key, sizeof(key), "p%d", i);
    if (prefs.isKey(key)) {
      PhaseBlob blob{};
      const size_t len = prefs.getBytesLength(key);
      size_t read = 0;
      if (len == sizeof(PhaseBlobV1) && sizeof(PhaseBlobV1) != sizeof(PhaseBlob)) {
        PhaseBlobV1 old{};
        if (prefs.getBytes(key, &old, sizeof(old)) == sizeof(old)) {
          blob.schedule = old.schedule;
          const PhaseModeSettingsV1& o = old.settings;
          blob.settings = plant_ctrl::PhaseModeSettings{
            o.dayStart, o.dayEnd, o.ledStart, o.ledEnd, o.distStart, o.distEnd,
            o.lightHours, o.sunriseMin, o.sunsetMin, o.vpdMin, o.vpdMax,
            o.fanExhaustMin, o.fanExhaustMax, 0.0f, 0.0f, 0 };
          read = sizeof(blob);
          Serial.printf("[WEB] loadPhases: %s aus altem Format migriert (ohne VPD-Rampe)\n", key);
        }
      } else {
        read = prefs.getBytes(key, &blob, sizeof(blob));
      }
      if (read == sizeof(blob)) {
        auto stage = (vpd_calc::GrowthStage)(i + 1); 
        ctrl->setSchedule(stage, blob.schedule);
        ctrl->setPhaseSettings(stage, blob.settings);
        any = true;
        Serial.printf("[WEB] loadPhases: %s loaded. LED %.1f-%.1f%%, Dist %.1f-%.1fmm\n", 
          key, blob.settings.ledStart, blob.settings.ledEnd, blob.settings.distStart, blob.settings.distEnd);
      } else {
        Serial.printf("[WEB] loadPhases: size mismatch %s (exp %u, got %u)\n", key, (unsigned)sizeof(blob), (unsigned)len);
      }
    }
  }
  prefs.end();
  if (!any) Serial.println(F("[WEB] loadPhases: no saved settings found in NVS"));
  return any;
}

bool WebCtrl::savePhases(plant_ctrl::PlantCtrl* ctrl) {
  if (!ctrl) return false;
  Preferences prefs;
  if (!prefs.begin(NVS_PHASES, false)) {
    Serial.println(F("[WEB] savePhases: Preferences.begin(PHASES, false) FAILED"));
    return false;
  }

  for (int i=0; i<3; ++i) {
    auto stage = (vpd_calc::GrowthStage)(i + 1);
    PhaseBlob blob;
    blob.schedule = ctrl->getSchedule(stage);
    blob.settings = ctrl->getPhaseSettings(stage);
    
    char key[8]; snprintf(key, sizeof(key), "p%d", i);
    prefs.putBytes(key, &blob, sizeof(blob));
  }
  prefs.end();
  return true;
}

uint16_t WebCtrl::effectiveGrowTotalDays_() const {
  if (grow_.profi_mode && ctrl_) {
    auto ps = ctrl_->getPhaseSettings(vpd_calc::GrowthStage::Flowering);
    if (ps.dayEnd > 0) return ps.dayEnd;
  }

  if (grow_proc_.isLoaded()) {
    return grow_proc_.getTotalDays();
  }

  return grow_.total_days > 0 ? grow_.total_days : 90;
}

static uint64_t uptime_s() { return millis() / 1000ULL; }

void WebCtrl::begin(plant_ctrl::PlantCtrl* ctrl, RTC_Ctrl* rtc, NetCtrl* net) {
  ctrl_ = ctrl; rtc_ = rtc; net_ = net;

  // RTC-Check beim Start
  if (rtc_) {
    rtcPresent_ = rtc_->isConnected(); // Einmalig prüfen
    if (!rtcPresent_) {
      Serial.println(F("[WEB] RTC nicht gefunden - deaktiviere RTC-Sync"));
    }
  }

  // Ensure FS is mounted for GrowProcess
  LittleFS.begin(false, "/littlefs", 10, "littlefs");
  removeStalePlainAssets_();

  // Ensure all NVS namespaces exist by opening in RW mode once
  {
    const char* ns[] = {NVS_APP, NVS_GROW, NVS_DRY, NVS_NOTIFY, NVS_STEPPER, NVS_TOF, NVS_UPDATE, NVS_PHASES, NVS_MQTT, NVS_SILENT, NVS_DOOR_ACT, NVS_NEB, NVS_TELEMETRY, NVS_TREND};
    Preferences p; for (auto s : ns) { p.begin(s, false); p.end(); }
  }

  AppCfg tmpA; loadAppCfg(tmpA);
  // Wenn Name noch auf Default "LisaPro" steht, versuche den Hostnamen von NetCtrl zu übernehmen
  if (net_ && tmpA.name == "LisaPro") {
      tmpA.name = net_->mdnsName();
  }
  app_ = tmpA;

  GrowState tmpG; loadGrow(tmpG);
  grow_ = tmpG;
  DryingState tmpD; loadDrying(tmpD);
  drying_ = tmpD;
  plant_ctrl::DryingConfig tmpDC; loadDryingCfg(tmpDC); // nach AppCfg (LC-Filter-abhängige Defaults)
  NotifyCfg tmpN; loadNotify(tmpN);
  notify_ = tmpN;
  StepperCfg tmpS; loadStepperCfg(tmpS);
  stepper_cfg_ = tmpS;
  ToFCfg tmpT; loadTofCfg(tmpT);
  tof_cfg_ = tmpT;
  MqttConfig tmpM; loadMqttCfg(tmpM);
  mqtt_cfg_ = tmpM;
  GlobalSilentCfg tmpGS; loadGlobalSilent(tmpGS);
  silent_ = tmpGS;
  DoorActionCfg tmpDA; loadDoorActions(tmpDA);
  door_actions_ = tmpDA;
  NebulizerCfg tmpNeb; loadNebulizerCfg(tmpNeb);
  nebulizer_cfg_ = tmpNeb;
  {
    Preferences p;
    if (p.begin(NVS_TELEMETRY, true)) { telemetryOn_ = p.getBool("enabled", true); p.end(); }
  }
  if (lumina::pins::WATER_LEVEL_STATE >= 0) pinMode(lumina::pins::WATER_LEVEL_STATE, INPUT); // externer Pullup

  if (ctrl_) {
    loadPhases(ctrl_);
    grow_proc_.loadFromFile();
    uint16_t totalDays = effectiveGrowTotalDays_();
    if (grow_.total_days != totalDays) {
      grow_.total_days = totalDays;
      saveGrow(grow_);
    }
    syncControllerStage_();
  }

  if (mqtt_) {
      mqtt_->begin(mqtt_cfg_, app_.name);
  }

  if (ctrl_) {
    ctrl_->setGrowActive(grow_.started);
    ctrl_->setDryingConfig(drying_cfg_);
    ctrl_->setDryingDay(dryingDay_());
    ctrl_->setDryingMode(drying_.active);
    ctrl_->setProfiMode(grow_.profi_mode);
  }

  ws_.onEvent([this](AsyncWebSocket* wss, AsyncWebSocketClient* c, AwsEventType t, void* arg, uint8_t* data, size_t len) {
    if (t == WS_EVT_CONNECT) { c->text(makeStatusJson_()); }
  });
  http_.addHandler(&ws_);

  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Headers", "Content-Type");
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");

  // Grow-Log initialisieren (Eintragsanzahl aus Datei lesen)
  initGrowLog_();

  // EMA-Warm-Start: letzten gespeicherten Höhenwert als Startwert laden
  {
    File f = LittleFS.open("/plant_trend.json", "r");
    if (f) {
      JsonDocument trendDoc;
      if (deserializeJson(trendDoc, f) == DeserializationError::Ok) {
        JsonArray arr = trendDoc["days"].as<JsonArray>();
        if (arr.size() > 0) {
          int lastH = arr[arr.size() - 1]["height_mm"] | -1;
          if (lastH > 0) { plantEma_ = (float)lastH; Serial.printf("[HEIGHT] EMA Warm-Start: %d mm\n", lastH); }
        }
      }
      f.close();
    }
  }

  if (grow_.started) { loadPlantTrendToday_(); loadGrowth_(); }

  setupRoutes_();
  http_.begin();
}

void WebCtrl::setHardware(GP8211Ctrl* dac, FanCtrl* fan, FanCtrl* fan2, FanCtrl* fan3, StepperCtrl* stepper, ToFCtrl* tof, SHT41Ctrl* shtIn, SHT41Ctrl* shtOut) {
  dac_ = dac; fan_ = fan; fan2_ = fan2; fan3_ = fan3; step_ = stepper; tof_ = tof; shtIn_ = shtIn; shtOut_ = shtOut;
  
  if (dac_) {
    currentDacPct_ = targetDacPct_ = dac_->getPercent();
  }

  if (step_) {
      // Apply loaded config
      step_->setMaxTravelMm(stepper_cfg_.max_travel_mm);
  }

  if (tof_) {
      // Apply loaded config (NVS)
      tof_->setOffsetMm(tof_cfg_.offset_mm);
      tof_->setCorrection(tof_cfg_.corr_near_mm, tof_cfg_.corr_far_mm);
  }
}

void WebCtrl::loop() {
  uint32_t now = millis();

  checkStepperCalibration_();
  scanTickWeb_();

  // Tür-Flanke: Tür wurde gerade geschlossen + approachOnClose aktiv?
  if (ctrl_ && grow_.started && app_.plantType == 1 && !grow_.profi_mode
      && grow_.flower_epoch == 0 && grow_.flower_pending_epoch == 0) {
    bool doorOpen = ctrl_->isDoorOpen();
    if (lastDoorWasOpen_ && !doorOpen && door_actions_.approachOnClose) {
      // Flanke: offen → zu mit approachOnClose → nach Anfahrt Höhe prüfen
      initialApproachCheckPending_ = true;
    }
    lastDoorWasOpen_ = doorOpen;
  }

  // Manual LED Fading logic (only if grow not started)
  if (dac_ && !grow_.started) {
    if (now - lastDacFadeMs_ >= 25) { // 40 Hz update
      float diff = targetDacPct_ - currentDacPct_;
      if (fabsf(diff) > 0.1f) {
        float step = 2.5f; // 2.5% per 25ms = 100% per 1.0s
        if (diff > 0) currentDacPct_ += fminf(diff, step);
        else currentDacPct_ -= fminf(-diff, step);
        dac_->setPercent(currentDacPct_);
      } else if (currentDacPct_ != targetDacPct_) {
        currentDacPct_ = targetDacPct_;
        dac_->setPercent(currentDacPct_);
      }
      lastDacFadeMs_ = now;
    }
  }

  if (mqtt_) {
      mqtt_->loop();
  }

  flushDiagLog_();
  waterTick_(now);

  {
    static uint32_t lastHeapLog = 0;
    if (now - lastHeapLog >= 30000) {
      lastHeapLog = now;
      uint32_t freeHeap = ESP.getFreeHeap();
      uint32_t minFreeHeap = ESP.getMinFreeHeap();
      Serial.printf("[MEM] Heap frei: %u B, Min: %u B\n", freeHeap, minFreeHeap);
      if (freeHeap < 20000) {
        Serial.println(F("[MEM] WARNUNG: Heap kritisch niedrig (<20KB)!"));
      }
    }
  }

  if (now - nextProbeAt_ >= 60000) {
    nextProbeAt_ = now;
    if (net_) net_->probeInternet();
  }

  // System-Zeit aus RTC setzen wenn NTP nicht verfÃ¼gbar
  static bool systemTimeSetFromRTC = false;
  if (!systemTimeSetFromRTC && rtc_ && rtcPresent_) { // Check rtcPresent_
    time_t tnow = time(nullptr);
    // Wenn Systemzeit noch nicht gesetzt (vor 2023), aus RTC initialisieren
    if (tnow < 1700000000) {
      if (syncSystemFromRTC_()) {
        systemTimeSetFromRTC = true;
        Serial.println(F("[WEB] Systemzeit aus RTC initialisiert"));
        syncControllerStage_();
      }
    }
  }

  // Periodische RTC-Synchronisierung: einmal nach erstem Internet (SNTP) und danach tÃ¤glich gegen 03:05 Lokalzeit
  if (net_ && net_->internetOK() && rtc_ && rtcPresent_) { // Check rtcPresent_
    time_t tnow = time(nullptr);
    // Nur synchronisieren, wenn Systemzeit valide (SNTP) ist
    if (tnow >= 1700000000) {
      struct tm tmL; localtime_r(&tnow, &tmL);
      uint32_t ymd = (uint32_t)((tmL.tm_year+1900)*10000 + (tmL.tm_mon+1)*100 + tmL.tm_mday);
      // Erste Synchronisierung nach Boot sobald Internetzeit vorhanden
      if (!rtcSyncedOnce_) {
        if (syncRTCFromSystem_()) { rtcSyncedOnce_ = true; lastRtcSyncYMD_ = ymd; }
      } else {
        // TÃ¤gliche Synchronisierung: zwischen 03:05:00 und 03:10:59, maximal einmal pro Tag
        if (ymd != lastRtcSyncYMD_ && tmL.tm_hour == 3 && tmL.tm_min >= 5 && tmL.tm_min <= 10) {
          if (syncRTCFromSystem_()) { lastRtcSyncYMD_ = ymd; }
        }
      }
    }
  }
  if (now - nextPushAt_ >= 2000) {
    nextPushAt_ = now;
    String statusJson = makeStatusJson_();
    if (mqtt_ && mqtt_->isConnected()) mqtt_->publishState(statusJson);
    if (ws_.count() > 0) ws_.textAll(statusJson);
    // Getrennte/überzählige WS-Clients freigeben (z.B. Handy im Standby ohne
    // sauberes Close) – sonst belegen sie dauerhaft Heap und Sende-Queues.
    ws_.cleanupClients();
  }

  // Sync stage from epoch periodically
  static uint32_t lastStageSync = 0;
  if (now - lastStageSync >= 60000) {
    lastStageSync = now;
    syncControllerStage_();
  }

  if (drying_.active) dryingTick_(now);

  // Grow-Daten alle 10 Minuten loggen (nur wenn Grow aktiv und Zeit gesetzt)
  if (grow_.started && now - lastLogMs_ >= 10UL * 60UL * 1000UL) {
    lastLogMs_ = now;
    logGrowData_();
    savePlantTrendToday_();
    saveGrowth_();
  }

  if (rebootAt_ && (int32_t)(now - rebootAt_) >= 0) {
    if (grow_.started) { savePlantTrendToday_(); saveGrowth_(); }
    delay(100);
    ESP.restart();
  }

  // Hintergrund-Update-Check: 
  // 1) Einmalig beim Start (sobald Internet da ist)
  // 2) Danach alle 6 Stunden
  if (!updateCheckJobRunning_ && net_ && net_->internetOK()) {
    const uint32_t SIX_HOURS_MS = 6 * 3600 * 1000;
    bool shouldCheck = false;
    
    if (!firstUpdateCheckDone_) {
      shouldCheck = true;
    } else if (now - lastUpdateCheckMs_ >= SIX_HOURS_MS) {
      shouldCheck = true;
    }

    if (shouldCheck) startUpdateCheck_();
  }
}

bool WebCtrl::startUpdateCheck_() {
  if (updateCheckJobRunning_) return true;
  updateCheckJobRunning_ = true;
  firstUpdateCheckDone_ = true;
  lastUpdateCheckMs_ = millis();
  Serial.println(F("[WEB] Starte Hintergrund-Update-Check..."));
  if (xTaskCreatePinnedToCore(&WebCtrl::updateCheckTaskTrampoline_, "upd_check", 8192, this, 1, nullptr, 0) != pdPASS) {
    checkOk_ = false;
    updateCheckJobRunning_ = false;
    return false;
  }
  return true;
}

void WebCtrl::setupRoutes_() {
  http_.on("/", HTTP_GET, [this](AsyncWebServerRequest* req){
    if (!setup_flag::is_done()) { req->redirect("/setup"); return; }
    sendFile_(req, "/index.html", "text/html; charset=utf-8");
  });
  http_.on("/index.html", HTTP_GET, [this](AsyncWebServerRequest* req){
    if (!setup_flag::is_done()) { req->redirect("/setup"); return; }
    sendFile_(req, "/index.html", "text/html; charset=utf-8");
  });
  // Gemeinsame UI-Assets (alle Seiten): Design-System + Hilfsfunktionen
  http_.on("/app.css", HTTP_GET, [this](AsyncWebServerRequest* req){ sendFile_(req, "/app.css", "text/css; charset=utf-8"); });
  http_.on("/app.js",  HTTP_GET, [this](AsyncWebServerRequest* req){ sendFile_(req, "/app.js", "application/javascript; charset=utf-8"); });
  http_.on("/CHANGELOG.md", HTTP_GET, [this](AsyncWebServerRequest* req){ sendFile_(req, "/CHANGELOG.md", "text/plain; charset=utf-8"); });
  http_.on("/pots.json", HTTP_GET, [this](AsyncWebServerRequest* req){ sendFile_(req, "/pots.json", "application/json"); });
  // Standard-Ablauf (nur lesen) – die UI zeigt damit Lichtdauer & Rampen außerhalb des Profi-Modus
  http_.on("/grow_ablauf.json", HTTP_GET, [this](AsyncWebServerRequest* req){ sendFile_(req, "/grow_ablauf.json", "application/json"); });

  // Setup-Seite und APIs
  http_.on("/setup", HTTP_GET, [this](AsyncWebServerRequest* req){
    if (setup_flag::is_done()) { req->redirect("/"); return; }
    sendFile_(req, "/setup.html", "text/html; charset=utf-8");
  });
  http_.on("/api/setup/status", HTTP_GET, [this](AsyncWebServerRequest* req){
    if (ctrl_) ctrl_->setSetupMode(true);
    // LED automatisch auf 10% beim ersten Aufruf der Setup-Daten
    if (!setupLedAutoOn_) {
      if (dac_) dac_->setPercent(10.0f);
      setupLedAutoOn_ = true;
    }
    req->send(200, "application/json", makeSetupStatusJson_());
  });  http_.on("/api/rtc/set", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=false; if (rtc_ && !doc["time"].isNull()) ok = rtc_->writeTimeFromString(String((const char*)doc["time"]));
             // Manuell gesetzte Zeit sofort auch als Systemzeit übernehmen – sonst
             // liefe die Regelung bis zum nächsten Neustart mit der alten Zeit weiter.
             // Mit Internet korrigiert SNTP die Systemzeit ohnehin wieder.
             if (ok && !(net_ && net_->internetOK())) { syncSystemFromRTC_(); syncControllerStage_(); }
             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
           });
  // RTC: aktuelle Zeit lesen
  http_.on("/api/rtc/get", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument resp;
    resp["ok"] = rtc_ && rtcPresent_;
    resp["time"] = (rtc_ && rtcPresent_) ? rtc_->readTimeString() : String("");
    String out; serializeJson(resp, out); req->send(200, "application/json", out);
  });
  // RTC: Synchronisierung aus NTP (Systemzeit muss valide sein)
  http_.on("/api/rtc/sync", HTTP_POST, [this](AsyncWebServerRequest* req){
    bool ok = false;
    if (rtc_ && rtcPresent_) {
      time_t now = time(nullptr);
      if (now > 1700000000UL) { // Systemzeit muss valide (nach 2023) sein
        ok = syncRTCFromSystem_();
      }
    }
    JsonDocument resp; resp["ok"] = ok;
    String out; serializeJson(resp, out); req->send(ok ? 200 : 503, "application/json", out);
  });
  // ToF calibration: starts background task, returns immediately (non-blocking)
  http_.on("/api/tof/calibrate", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t*, size_t, size_t, size_t){
             if (!tof_) { req->send(503, "application/json", "{\"error\":\"no tof\"}"); return; }
             if (tofCalibState_ == TofCalibState::running || (ctrl_ && ctrl_->isScanning())) {
               req->send(409, "application/json", "{\"error\":\"calibration running\"}"); return;
             }
             tofCalibState_ = TofCalibState::running;
             tofCalibMeasured_ = -1; tofCalibOffset_ = 0;
             xTaskCreatePinnedToCore(&WebCtrl::tofCalibTaskTrampoline_, "tof_calib", 4096, this, 1, nullptr, 0);
             req->send(202, "application/json", "{\"status\":\"started\"}");
           });
  // Poll calibration result
  http_.on("/api/tof/calibrate", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument resp;
    if (tofCalibState_ == TofCalibState::running) {
      resp["status"] = "running";
    } else if (tofCalibState_ == TofCalibState::done) {
      resp["status"] = "done"; resp["ok"] = true;
      resp["measured"] = tofCalibMeasured_; resp["offset"] = tofCalibOffset_;
      resp["target"] = lumina::calib::TOF_CAL_TARGET_MM;
    } else if (tofCalibState_ == TofCalibState::error) {
      resp["status"] = "error"; resp["ok"] = false;
      resp["measured"] = tofCalibMeasured_; resp["target"] = lumina::calib::TOF_CAL_TARGET_MM;
    } else {
      resp["status"] = "idle";
    }
    String out; serializeJson(resp, out);
    req->send(200, "application/json", out);
  });
  // Messfahrt: LED fährt den Messbereich ab. Eingabe ist die echte Pflanzenhöhe ab Erde.
  http_.on("/api/tof/scan", HTTP_GET, [this](AsyncWebServerRequest* req) {
    if (!ctrl_) { req->send(503, "application/json", "{\"error\":\"no ctrl\"}"); return; }
    req->send(200, "application/json", makeScanJson_());
  });
  http_.on("/api/tof/scan", HTTP_DELETE, [this](AsyncWebServerRequest* req) {
    if (ctrl_) ctrl_->stopScan();
    req->send(200, "application/json", "{\"ok\":true}");
  });
  http_.on("/api/tof/scan", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
    [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t) {
      if (!ctrl_) { req->send(503, "application/json", "{\"error\":\"no ctrl\"}"); return; }
      JsonDocument doc;
      if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
      const int h = doc["height_mm"] | 0;
      if (h < 10 || h > 800) { req->send(400, "application/json", "{\"error\":\"height out of range\"}"); return; }
      if (updateJobRunning_) { req->send(409, "application/json", "{\"error\":\"update running\"}"); return; }
      // Vorige Fahrt muss ausgewertet sein, ihre Punkte werden gleich überschrieben
      if (tofCalibState_ == TofCalibState::running || ctrl_->scanRun() != scanSeenRun_) {
        req->send(409, "application/json", "{\"error\":\"calibration running\"}"); return;
      }
      const int soil = std::max(0, (int)app_.potHeight_mm - (int)app_.substrateOffset_mm);
      const plant_ctrl::ScanError e = ctrl_->startScan((float)(soil + h - tof_cfg_.led_adj_mm)); // sitzt die LED höher, liegt die Spitze relativ tiefer
      if (e != plant_ctrl::ScanError::None) {
        req->send(409, "application/json", String("{\"error\":\"") + scanErrorKey_(e) + "\"}"); return;
      }
      scanHeightMm_ = h;
      req->send(202, "application/json", "{\"ok\":true}");
    });
  // LED-Position abgleichen: rim_mm = mit dem Zollstock gemessen von der LED-Fläche bis zum Topfrand,
  // reset = Abgleich löschen. Gleicht Toleranzen beim Zusammenbau aus.
  http_.on("/api/tof/ledpos", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
    [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t) {
      if (!ctrl_ || !step_) { req->send(503, "application/json", "{\"error\":\"no ctrl\"}"); return; }
      JsonDocument doc;
      if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
      int adj = 0;
      if (!(doc["reset"] | false)) {
        const StepperStatus st = step_->status();
        if (st.isMoving || st.isHoming || ctrl_->isScanning()) { req->send(409, "application/json", "{\"error\":\"scan busy\"}"); return; }
        const int inner = lumina::plant::cabinetInnerMm(app_.cabinetHeight);
        if (inner == 0) { req->send(409, "application/json", "{\"error\":\"cabinet must be 80 or 100\"}"); return; }
        const float expected = (float)(inner - lumina::plant::LED_TOP_GAP_MM - (int)app_.potHeight_mm) - st.position_mm;
        adj = (int)lroundf((doc["rim_mm"] | 0.0f) - expected);
        if (abs(adj) > lumina::calib::LED_ADJ_MAX_MM) { req->send(400, "application/json", "{\"error\":\"led adjust out of range\"}"); return; }
      } else if (ctrl_->isScanning()) { req->send(409, "application/json", "{\"error\":\"scan busy\"}"); return; }
      ToFCfg c = tof_cfg_;
      c.led_adj_mm = (int16_t)adj;
      const bool ok = saveTofCfg(c);
      if (ok) {
        tof_cfg_ = c;
        diag::event("KALIB", "LED-Position abgeglichen: %+d mm", adj);
      }
      req->send(ok ? 200 : 500, "application/json", ok ? String("{\"ok\":true,\"adj\":") + adj + "}" : String("{\"ok\":false}"));
    });
  // Abstandskorrektur setzen (Ergebnis der Messfahrt oder von Hand)
  http_.on("/api/tof/corr", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
    [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t) {
      if (!tof_) { req->send(503, "application/json", "{\"error\":\"no tof\"}"); return; }
      JsonDocument doc;
      if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
      if (!doc["near"].is<int>() || !doc["far"].is<int>() ||
          !tof_fit::valid((float)doc["near"].as<int>(), (float)doc["far"].as<int>())) {
        req->send(400, "application/json", "{\"error\":\"correction out of range\"}"); return;
      }
      ToFCfg c = tof_cfg_;
      c.corr_near_mm = (int16_t)doc["near"].as<int>();
      c.corr_far_mm  = (int16_t)doc["far"].as<int>();
      const bool ok = saveTofCfg(c);
      if (ok) {
        tof_cfg_ = c;
        tof_->setCorrection(c.corr_near_mm, c.corr_far_mm);
        diag::event("KALIB", "Abstandskorrektur %d / %d mm (bei 50 / 250 mm)", c.corr_near_mm, c.corr_far_mm);
        if (ctrl_ && !ctrl_->isScanning()) ctrl_->triggerApproach(); // Sollabstand mit neuer Korrektur anfahren
      }
      req->send(ok ? 200 : 500, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
    });
  http_.on("/api/dac", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=false; bool on = doc["on"].as<bool>();
             if (dac_) {
               float onVal = 100.0f;
               // Im Setup-Modus auf 10% begrenzen
               if (!setup_flag::is_done()) onVal = 10.0f;

               if (grow_.started) {
                 dac_->setPercent(on ? onVal : 0.0f);
               } else {
                 targetDacPct_ = on ? onVal : 0.0f;
                 // Initialize current if it's the first time
                 if (lastDacFadeMs_ == 0) currentDacPct_ = dac_->getPercent();
               }
               ok = true;
             }             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
           });
  http_.on("/api/fan", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=false; bool on = doc["on"].as<bool>(); if (fan_) { fan_->setPercent(on?100.0f:0.0f); ok=true; }
             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
           });
  http_.on("/api/fan2", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=false; bool on = doc["on"].as<bool>(); if (fan2_) { fan2_->setPercent(on?100.0f:0.0f); ok=true; }
             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
           });
  http_.on("/api/fan3", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=false; bool on = doc["on"].as<bool>(); if (fan3_) { fan3_->setPercent(on?100.0f:0.0f); ok=true; }
             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
           });
  http_.on("/api/pump", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=true; bool on = doc["on"].as<bool>();
             int p = lumina::pins::PUMP_EN;
             if (p >= 0) { digitalWrite(p, on ? HIGH : LOW); }
             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(200, "application/json", out);
           });
  // Vernebler Test (Setup / Manuell)
  http_.on("/api/nebulizer", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool on = doc["on"].as<bool>();
             int pin = lumina::pins::NEBULIZER_EN;
             if (pin >= 0) digitalWrite(pin, on ? HIGH : LOW);
             JsonDocument resp; resp["ok"] = true; String out; serializeJson(resp, out);
             req->send(200, "application/json", out);
           });
  // Vernebler Einstellungen GET
  http_.on("/api/settings/nebulizer", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument doc;
    doc["enabled"]    = nebulizer_cfg_.enabled;
    doc["delay_min"]  = nebulizer_cfg_.delayMin;
    doc["min_on_s"]   = nebulizer_cfg_.minOnS;
    doc["cooldown_s"] = nebulizer_cfg_.cooldownS;
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });
  // Vernebler Einstellungen POST
  http_.on("/api/settings/nebulizer", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             NebulizerCfg c = nebulizer_cfg_;
             if (!doc["enabled"].isNull())    c.enabled   = doc["enabled"].as<bool>();
             if (!doc["delay_min"].isNull())  c.delayMin  = (uint16_t)constrain(doc["delay_min"].as<int>(), 1, 60);
             if (!doc["min_on_s"].isNull())   c.minOnS    = (uint16_t)constrain(doc["min_on_s"].as<int>(), 5, 300);
             if (!doc["cooldown_s"].isNull()) c.cooldownS = (uint16_t)constrain(doc["cooldown_s"].as<int>(), 10, 600);
             bool ok = saveNebulizerCfg(c);
             JsonDocument resp; resp["ok"] = ok; String out; serializeJson(resp, out);
             req->send(ok ? 200 : 500, "application/json", out);
           });
  http_.on("/api/stepper/jog", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             bool ok=false; String dir = String((const char*)doc["dir"]); float mm = doc["mm"].isNull()?10.0f:doc["mm"].as<float>();
             // Handfahrt nur im Assistenten bzw. ohne laufenden Grow: Sie misst den Abstand zur Pflanze nicht
             if (grow_.started && setup_flag::is_done()) { req->send(409, "application/json", "{\"error\":\"Grow mode active\"}"); return; }
             if (!(mm > 0.0f && mm <= 100.0f)) { req->send(400, "application/json", "{\"error\":\"mm out of range\"}"); return; }
             if (ctrl_ && ctrl_->isScanning()) { req->send(409, "application/json", "{\"error\":\"calibration running\"}"); return; }
             if (step_) { if (dir=="up") { step_->moveUp(mm, lumina::plant::SPEED_LEVEL); ok=true; } else if (dir=="down") { step_->moveDown(mm, lumina::plant::SPEED_LEVEL); ok=true; } }
             JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
           });
  http_.on("/api/stepper/home", HTTP_POST, [this](AsyncWebServerRequest* req){
    if (ctrl_ && ctrl_->isScanning()) { req->send(409, "application/json", "{\"error\":\"calibration running\"}"); return; }
    bool ok=false; if (step_) { step_->resetHoming(); ok = step_->startHoming(); }
    JsonDocument resp; resp["ok"]=ok; String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
  });
  http_.on("/api/stepper/status", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument resp; bool ok=false; if (step_) { auto st=step_->status(); ok=true; resp["ok"]=true; resp["pos_mm"]=st.position_mm; resp["moving"]=st.isMoving; resp["homing"]=st.isHoming; resp["lastDone"]=st.lastOpDone; resp["uart_ok"]=st.uart_ok; resp["max_travel_mm"] = stepper_cfg_.max_travel_mm; }
    String out; serializeJson(resp, out); req->send(ok?200:500, "application/json", out);
  });

  // Phases API
  http_.on("/api/settings/phases", HTTP_GET, [this](AsyncWebServerRequest* req){
    if (!ctrl_) { req->send(500, "application/json", "{\"error\":\"no ctrl\"}"); return; }
    JsonDocument doc;
    JsonArray arr = doc["phases"].to<JsonArray>();
    const char* names[] = {"Seedling", "Vegetative", "Flowering"};
    for (int i=0; i<3; ++i) {
      auto stage = (vpd_calc::GrowthStage)(i + 1);
      auto sch = ctrl_->getSchedule(stage);
      auto ps  = ctrl_->getPhaseSettings(stage);
      
      JsonObject p = arr.add<JsonObject>();
      p["id"] = i;
      p["name"] = names[i];
      JsonObject s = p["schedule"].to<JsonObject>();
      char buf[8];
      snprintf(buf, sizeof(buf), "%02d:%02d", sch.on.hour, sch.on.minute); s["on"] = String(buf);
      snprintf(buf, sizeof(buf), "%02d:%02d", sch.off.hour, sch.off.minute); s["off"] = String(buf);
      s["pump"] = sch.pumpEnabled;
      
      JsonObject st = p["settings"].to<JsonObject>();
      st["dayStart"] = ps.dayStart;
      st["dayEnd"]   = ps.dayEnd;
      st["ledStart"] = ps.ledStart;
      st["ledEnd"]   = ps.ledEnd;
      st["distStart"] = ps.distStart;
      st["distEnd"]   = ps.distEnd;
      st["lightHours"] = ps.lightHours;
      st["sunriseMin"] = ps.sunriseMin;
      st["sunsetMin"]  = ps.sunsetMin;
      st["vpdMin"]     = ps.vpdMin;
      st["vpdMax"]     = ps.vpdMax;
      st["vpdMinStart"] = ps.vpdMinStart;
      st["vpdMaxStart"] = ps.vpdMaxStart;
      st["vpdRampDays"] = ps.vpdRampDays;
      st["fanExhaustMin"] = ps.fanExhaustMin;
      st["fanExhaustMax"] = ps.fanExhaustMax;
    }
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });
  
  http_.on("/api/settings/phases/reset", HTTP_POST, [this](AsyncWebServerRequest* req){
    if (!ctrl_) { req->send(500, "application/json", "{\"error\":\"no ctrl\"}"); return; }
    Serial.println(F("[WEB] POST /api/settings/phases/reset: restoring factory defaults..."));
    
    // Reset Schedules
    ctrl_->setSchedule(vpd_calc::GrowthStage::Seedling, lumina::schedule::SEEDLING);
    ctrl_->setSchedule(vpd_calc::GrowthStage::Vegetative, lumina::schedule::VEGETATIVE);
    ctrl_->setSchedule(vpd_calc::GrowthStage::Flowering, lumina::schedule::FLOWERING);
    
    // Reset Phase Settings (Profi-Modus)
    const vpd_calc::GrowthStage stages[] = {
      vpd_calc::GrowthStage::Seedling, 
      vpd_calc::GrowthStage::Vegetative, 
      vpd_calc::GrowthStage::Flowering
    };
    for (int i=0; i<3; ++i) {
      // Wir nehmen den ersten Index [0] der Defaults für die Phase
      ctrl_->setPhaseSettings(stages[i], lumina::defaults::PHASE_MODE[i][0]);
    }
    savePhases(ctrl_);
    grow_.total_days = effectiveGrowTotalDays_();
    saveGrow(grow_);
    req->send(200, "application/json", "{\"ok\":true}");
  });
  
  http_.on("/api/settings/phases", HTTP_POST, [](AsyncWebServerRequest* req){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total){
             if (!ctrl_) { req->send(500, "application/json", "{\"error\":\"no ctrl\"}"); return; }
             
             if (index == 0) {
               req->_tempObject = new String("");
             }
             String* body = (String*)req->_tempObject;
             if (body) {
               body->concat((const char*)data, len);
             }

             if (index + len < total) return; // Wait for more data

             JsonDocument doc; DeserializationError err = deserializeJson(doc, *body);
             if (body) { delete body; req->_tempObject = nullptr; }

             if (err) { 
               Serial.printf("[WEB] JSON Error: %s\n", err.c_str());
               req->send(400, "application/json", "{\"error\":\"bad json\"}"); 
               return; 
             }

             // Profi-Modus global setzen
             if (!doc["profi_mode"].isNull()) {
               grow_.profi_mode = doc["profi_mode"].as<bool>();
               if (ctrl_) ctrl_->setProfiMode(grow_.profi_mode);
               Serial.printf("[WEB] Profi-Modus via Phases-Save: %s\n", grow_.profi_mode ? "AN" : "AUS");
             }

             // Globale Umluft + LC-Filter-Addon setzen
             if (!doc["fan_circ"].isNull()) {
               app_.fanCirc = constrain(doc["fan_circ"].as<float>(), 0.0f, 100.0f);
               if (!doc["lc_filter"].isNull()) app_.lcFilterAddon = doc["lc_filter"].as<bool>();
               saveAppCfg(app_);
               Serial.printf("[WEB] Globale Umluft via Phases-Save: %.1f%%, LCFilter: %d\n", app_.fanCirc, app_.lcFilterAddon);
             } else if (!doc["lc_filter"].isNull()) {
               app_.lcFilterAddon = doc["lc_filter"].as<bool>();
               saveAppCfg(app_);
             }
             
             JsonArray phases = doc["phases"];
             if (phases.isNull()) { req->send(400, "application/json", "{\"error\":\"missing phases array\"}"); return; }
             
             Serial.println(F("[WEB] POST /api/settings/phases: processing Profi-Modus parameters..."));
             for (JsonObject p : phases) {
               int id = p["id"] | -1;
               if (id < 0 || id > 2) continue;
               auto stage = (vpd_calc::GrowthStage)(id + 1);
               
               // Schedule
               if (!p["schedule"].isNull()) {
                 JsonObject s = p["schedule"];
                 auto sch = ctrl_->getSchedule(stage);
                 if (s["on"].is<const char*>()) { 
                   int h, m; if (sscanf(s["on"].as<const char*>(), "%d:%d", &h, &m)==2) { sch.on.hour=h; sch.on.minute=m; }
                 }
                 if (s["off"].is<const char*>()) {
                   int h, m; if (sscanf(s["off"].as<const char*>(), "%d:%d", &h, &m)==2) { sch.off.hour=h; sch.off.minute=m; }
                 }
                 if (!s["pump"].isNull()) sch.pumpEnabled = s["pump"];
                 ctrl_->setSchedule(stage, sch);
               }
               
               // Profi Settings (Ramps)
               if (!p["settings"].isNull()) {
                 JsonObject s = p["settings"];
                 auto ps = ctrl_->getPhaseSettings(stage);
                 if (!s["dayStart"].isNull()) ps.dayStart = s["dayStart"];
                 if (!s["dayEnd"].isNull()) ps.dayEnd = s["dayEnd"];
                 if (!s["ledStart"].isNull()) ps.ledStart = s["ledStart"];
                 if (!s["ledEnd"].isNull()) ps.ledEnd = s["ledEnd"];
                 if (!s["distStart"].isNull()) ps.distStart = s["distStart"];
                 if (!s["distEnd"].isNull()) ps.distEnd = s["distEnd"];
                 if (!s["lightHours"].isNull()) ps.lightHours = s["lightHours"];
                 if (!s["sunriseMin"].isNull()) ps.sunriseMin = s["sunriseMin"];
                 if (!s["sunsetMin"].isNull()) ps.sunsetMin = s["sunsetMin"];
                 if (!s["vpdMin"].isNull()) ps.vpdMin = s["vpdMin"];
                 if (!s["vpdMax"].isNull()) ps.vpdMax = s["vpdMax"];
                 if (!s["vpdMinStart"].isNull()) ps.vpdMinStart = s["vpdMinStart"];
                 if (!s["vpdMaxStart"].isNull()) ps.vpdMaxStart = s["vpdMaxStart"];
                 if (!s["vpdRampDays"].isNull()) {
                   int rd = s["vpdRampDays"] | 0;
                   ps.vpdRampDays = (uint16_t)(rd < 0 ? 0 : (rd > 365 ? 365 : rd));
                 }
                 if (!s["fanExhaustMin"].isNull()) ps.fanExhaustMin = s["fanExhaustMin"];
                 if (!s["fanExhaustMax"].isNull()) ps.fanExhaustMax = s["fanExhaustMax"];
                 // Plausibilitätsgrenzen (Schutz vor Fehleingaben/fremden Clients)
                 ps.dayStart   = constrain(ps.dayStart, (uint16_t)1, (uint16_t)500);
                 ps.dayEnd     = constrain(ps.dayEnd, (uint16_t)(ps.dayStart + 1), (uint16_t)501);
                 ps.ledStart   = constrain(ps.ledStart, 0.0f, 100.0f);
                 ps.ledEnd     = constrain(ps.ledEnd, 0.0f, 100.0f);
                 ps.distStart  = constrain(ps.distStart, 50.0f, 600.0f);
                 ps.distEnd    = constrain(ps.distEnd, 50.0f, 600.0f);
                 ps.lightHours = constrain(ps.lightHours, (uint8_t)1, (uint8_t)24);
                 ps.sunriseMin = constrain(ps.sunriseMin, (uint16_t)0, (uint16_t)240);
                 ps.sunsetMin  = constrain(ps.sunsetMin, (uint16_t)0, (uint16_t)240);
                 ps.vpdMin     = constrain(ps.vpdMin, 0.1f, 3.0f);
                 ps.vpdMax     = constrain(ps.vpdMax, ps.vpdMin + 0.05f, 3.5f);
                 // VPD-Rampe: muss innerhalb der Phase enden; ohne Start-Band keine Rampe
                 ps.vpdRampDays = constrain(ps.vpdRampDays, (uint16_t)0, (uint16_t)(ps.dayEnd - ps.dayStart));
                 if (ps.vpdMinStart > 0.0f && ps.vpdMaxStart > 0.0f) {
                   ps.vpdMinStart = constrain(ps.vpdMinStart, 0.1f, 3.0f);
                   ps.vpdMaxStart = constrain(ps.vpdMaxStart, ps.vpdMinStart + 0.05f, 3.5f);
                 } else {
                   ps.vpdMinStart = 0.0f; ps.vpdMaxStart = 0.0f; ps.vpdRampDays = 0;
                 }
                 ps.fanExhaustMin = constrain(ps.fanExhaustMin, 0.0f, 100.0f);
                 ps.fanExhaustMax = constrain(ps.fanExhaustMax, ps.fanExhaustMin, 100.0f);
                 
                 ctrl_->setPhaseSettings(stage, ps);
               }
             }
             savePhases(ctrl_);
             grow_.total_days = effectiveGrowTotalDays_();
             saveGrow(grow_);
             req->send(200, "application/json", "{\"ok\":true}");
           });

  // WLAN Scan (asynchron gegen Watchdog-Crash)
  http_.on("/api/wifi/scan", HTTP_GET, [this](AsyncWebServerRequest* req){
    // Scan während laufendem Verbindungsaufbau sperren – WiFi.scanNetworks()
    // kollidiert mit WiFi.begin() und liefert nur -2 zurück → endloser Poll
    if (wifiConnectRunning_) {
      req->send(503, "application/json", "{\"status\":\"busy\",\"reason\":\"connecting\"}");
      return;
    }
    int n = WiFi.scanComplete();
    if (n == -2) {
      // Scan nicht gestartet oder fehlgeschlagen -> neu anstoßen
      if (net_) net_->prepareScan();
      WiFi.scanNetworks(true);
      req->send(202, "application/json", "{\"status\":\"started\"}");
    } else if (n == -1) {
      // Scan läuft noch
      req->send(202, "application/json", "{\"status\":\"running\"}");
    } else {
      // Ergebnis liegt vor
      JsonDocument doc;
      JsonArray arr = doc.to<JsonArray>();
      for (int i = 0; i < n; ++i) {
        JsonObject o = arr.add<JsonObject>();
        o["ssid"] = WiFi.SSID(i);
        o["rssi"] = WiFi.RSSI(i);
        o["secure"] = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
      }
      WiFi.scanDelete();
      String out; serializeJson(doc, out);
      req->send(200, "application/json", out);
    }
  });

  http_.on("/api/setup/done", HTTP_POST, [this](AsyncWebServerRequest* req){
    bool ok=setup_flag::set_done(true);
    bool doReboot = true;
    if (req->hasParam("reboot")) {
      String rb = req->getParam("reboot")->value();
      if (rb == "false" || rb == "0") doReboot = false;
    }
    if (ok && doReboot) rebootAt_ = millis()+800;
    req->send(ok?202:500, "application/json", ok?"{\"ok\":true}":"{\"ok\":false}");
  });
  http_.on("/api/setup/reset", HTTP_POST, [this](AsyncWebServerRequest* req){
    // Setup-Flag zurÃ¼cksetzen und Neustart auslÃ¶sen
    bool ok = setup_flag::set_done(false);
    if (ok) {
      rebootAt_ = millis() + 800;
      req->send(202, "application/json", "{\"ok\":true}");
    } else {
      req->send(500, "application/json", "{\"ok\":false}");
    }
  });
  http_.on("/api/setup/abort", HTTP_POST, [this](AsyncWebServerRequest* req){ req->send(200, "application/json", "{\"ok\":true}"); });
  // Status der digitalen EingÃ¤nge (TÃ¼r & Wasser)
  http_.on("/api/door/status", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument resp;
    
    // TÃ¼r (CON2)
    int dPin = lumina::plant::DOOR_SWITCH_PIN;
    bool dClosed = false;
    if (dPin >= 0) {
      pinMode(dPin, INPUT); // Externer Pullup
      dClosed = (digitalRead(dPin) == LOW);
    }
    resp["door_closed"] = dClosed;
    resp["door_present"] = (dPin >= 0);

    // Wasser (CON1)
    int wPin = lumina::pins::WATER_LEVEL_STATE;
    bool wLow = false; // "Geschlossen" bedeutet Pegel OK oder AusgelÃ¶st? User sagt "wenn geschlossen auf false/0".
    // Laut docs/GPIO_Belegung.md: "TRUE wenn Wasserstand zu niedrig" (Schwimmer oben/unten?)
    // Wir geben einfach den Zustand "Geschlossen/Offen" weiter.
    if (wPin >= 0) {
      pinMode(wPin, INPUT); // Externer Pullup
      wLow = (digitalRead(wPin) == LOW);
    }
    resp["water_closed"] = wLow;
    resp["water_present"] = (wPin >= 0);

    String out; serializeJson(resp, out);
    req->send(200, "application/json", out);
  });

  // FS diagnostics
  http_.on("/api/fs/info", HTTP_GET, [this](AsyncWebServerRequest* req){ req->send(200, "application/json", fsInfoJson_()); });
  http_.on("/api/fs/list", HTTP_GET, [this](AsyncWebServerRequest* req){
    String path = "/";
    if (req->hasParam("p")) path = req->getParam("p")->value();
    if (!path.length()) path = "/";
    req->send(200, "application/json", fsListJson_(path.c_str()));
  });

  http_.on("/api/info", HTTP_GET, [this](AsyncWebServerRequest* req){ req->send(200, "application/json", makeInfoJson_()); });
  http_.on("/api/status", HTTP_GET, [this](AsyncWebServerRequest* req){ req->send(200, "application/json", makeStatusJson_()); });
  
  http_.on("/api/mqtt", HTTP_GET, [this](AsyncWebServerRequest* req){
      JsonDocument doc;
      doc["enabled"] = mqtt_cfg_.enabled;
      doc["server"] = mqtt_cfg_.server;
      doc["port"] = mqtt_cfg_.port;
      doc["user"] = mqtt_cfg_.user;
      doc["pass"] = mqtt_cfg_.pass;
      String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });
  http_.on("/api/mqtt", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
      [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
          JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
          MqttConfig c = mqtt_cfg_;
          if (!doc["enabled"].isNull()) c.enabled = doc["enabled"].as<bool>();
          if (!doc["server"].isNull()) c.server = String((const char*)doc["server"]);
          if (!doc["port"].isNull()) { const long pt = doc["port"].as<long>(); c.port = (pt >= 1 && pt <= 65535) ? (uint16_t)pt : 1883; }
          if (!doc["user"].isNull()) c.user = String((const char*)doc["user"]);
          if (!doc["pass"].isNull()) c.pass = String((const char*)doc["pass"]);
          
          saveMqttCfg(c);
          req->send(200, "application/json", "{\"ok\":true}");
  });

  http_.on("/api/settings/silent", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument doc;
    doc["enabled"] = silent_.enabled;
    doc["startH"] = silent_.startH;
    doc["startM"] = silent_.startM;
    doc["endH"] = silent_.endH;
    doc["endM"] = silent_.endM;
    doc["fanExhaustMin"] = silent_.fanExhaustMin;
    doc["fanExhaustMax"] = silent_.fanExhaustMax;
    doc["fanCirc"] = silent_.fanCirc;
    doc["pumpEnabled"] = silent_.pumpEnabled;
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  http_.on("/api/settings/silent", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
    [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
      JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
      GlobalSilentCfg c = silent_;
      if (!doc["enabled"].isNull()) c.enabled = doc["enabled"].as<bool>();
      if (!doc["startH"].isNull()) c.startH = (uint8_t)constrain(doc["startH"].as<int>(), 0, 23);
      if (!doc["startM"].isNull()) c.startM = (uint8_t)constrain(doc["startM"].as<int>(), 0, 59);
      if (!doc["endH"].isNull()) c.endH = (uint8_t)constrain(doc["endH"].as<int>(), 0, 23);
      if (!doc["endM"].isNull()) c.endM = (uint8_t)constrain(doc["endM"].as<int>(), 0, 59);
      if (!doc["fanExhaustMin"].isNull()) c.fanExhaustMin = constrain(doc["fanExhaustMin"].as<float>(), 0.0f, 100.0f);
      if (!doc["fanExhaustMax"].isNull()) c.fanExhaustMax = constrain(doc["fanExhaustMax"].as<float>(), 0.0f, 100.0f);
      if (c.fanExhaustMin > c.fanExhaustMax) c.fanExhaustMin = c.fanExhaustMax;
      if (!doc["fanCirc"].isNull())    c.fanCirc = constrain(doc["fanCirc"].as<float>(), 0.0f, 100.0f);
      if (!doc["pumpEnabled"].isNull()) c.pumpEnabled = doc["pumpEnabled"].as<bool>();
      if (!doc["lc_filter"].isNull()) { app_.lcFilterAddon = doc["lc_filter"].as<bool>(); saveAppCfg(app_); }

      saveGlobalSilent(c);
      req->send(200, "application/json", "{\"ok\":true}");
  });

  http_.on("/api/settings/door_actions", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument doc;
    doc["pauseControl"]    = door_actions_.pauseControl;
    doc["lightOn"]         = door_actions_.lightOn;
    doc["pumpOff"]         = door_actions_.pumpOff;
    doc["liftPanel"]       = door_actions_.liftPanel;
    doc["approachOnClose"] = door_actions_.approachOnClose;
    String out; serializeJson(doc, out); req->send(200, "application/json", out);
  });

  http_.on("/api/settings/door_actions", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
    [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
      JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
      DoorActionCfg c = door_actions_;
      if (!doc["pauseControl"].isNull())    c.pauseControl    = doc["pauseControl"].as<bool>();
      if (!doc["lightOn"].isNull())         c.lightOn         = doc["lightOn"].as<bool>();
      if (!doc["pumpOff"].isNull())         c.pumpOff         = doc["pumpOff"].as<bool>();
      if (!doc["liftPanel"].isNull())       c.liftPanel       = doc["liftPanel"].as<bool>();
      if (!doc["approachOnClose"].isNull()) c.approachOnClose = doc["approachOnClose"].as<bool>();
      
      saveDoorActions(c);
      req->send(200, "application/json", "{\"ok\":true}");
  });

  // Register updater routes
  registerUpdateRoutes_();

  http_.on("/api/app", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             AppCfg c = app_;
             bool changed = false;
             if (!doc["seed"].isNull()) { c.seed = String((const char*)doc["seed"]); changed = true; }
             if (!doc["fanCirc"].isNull()) { c.fanCirc = constrain(doc["fanCirc"].as<float>(), 0.0f, 100.0f); changed = true; }
             if (!doc["cabinet"].isNull()) {
               const uint16_t cab = doc["cabinet"].as<uint16_t>();
               if (cab != 80 && cab != 100) { req->send(400, "application/json", "{\"error\":\"cabinet must be 80 or 100\"}"); return; }
               c.cabinetHeight = cab; changed = true;
             }
             if (!doc["lc_filter"].isNull()) { c.lcFilterAddon = doc["lc_filter"].as<bool>(); changed = true; }
             if (!doc["potHeight_mm"].isNull()) { c.potHeight_mm = (uint16_t)constrain(doc["potHeight_mm"].as<int>(), 50, 600); changed = true; }
             if (!doc["substrateOffset_mm"].isNull()) { c.substrateOffset_mm = (int16_t)constrain(doc["substrateOffset_mm"].as<int>(), -50, 100); changed = true; }
             if (!doc["potCustom"].isNull()) { c.potCustom = doc["potCustom"].as<bool>(); changed = true; }
             if (!doc["plantType"].isNull()) { c.plantType = doc["plantType"].as<uint8_t>(); changed = true; }
             if (!doc["cannabisType"].isNull()) { c.cannabisType = doc["cannabisType"].as<uint8_t>(); changed = true; }
             if (!doc["water_monitor"].isNull()) { c.waterMonitor = doc["water_monitor"].as<bool>(); changed = true; }
             if (!doc["telemetry"].isNull()) saveTelemetry_(doc["telemetry"].as<bool>());
             if (!doc["legalMode"].isNull()) { c.legalMode = doc["legalMode"].as<bool>(); changed = true; }
             int ledTrim = INT_MIN;
             if (!doc["led_trim_pct"].isNull()) {
               ledTrim = doc["led_trim_pct"].as<int>();
               if (ledTrim < lumina::led::TRIM_MIN_PCT || ledTrim > lumina::led::TRIM_MAX_PCT) { req->send(400, "application/json", "{\"error\":\"led trim out of range\"}"); return; }
             }
             if (!doc["name"].isNull()) { 
                 // Name dient als mDNS-Hostname: nur a-z, 0-9 und '-' (max. 15, nicht am Rand)
                 String nm = String((const char*)doc["name"]); nm.trim();
                 bool valid = nm.length() >= 1 && nm.length() <= 15 && nm[0] != '-' && nm[nm.length()-1] != '-';
                 for (size_t i = 0; valid && i < nm.length(); i++) { char ch = nm[i]; valid = isalnum((unsigned char)ch) || ch == '-'; }
                 if (!valid) { req->send(400, "application/json", "{\"error\":\"invalid name\"}"); return; }
                 c.name = nm; 
                 changed = true;
                 if (mqtt_) mqtt_->setDeviceName(c.name);
                 // Synchronisiere Hostnamen für mDNS/Router
                 if (net_) {
                    net_ctrl::NetworkConfig nc = net_->cfg();
                    nc.hostname = c.name;
                    net_->saveConfig(nc);
                 }
             }
             if (changed) {
               app_ = c;
               saveAppCfg(app_);
             }
             if (ledTrim != INT_MIN) setLedTrim_(ledTrim);
             bool requestedReboot = doc["reboot"] | false;
             req->send(200, "application/json", "{\"ok\":true}");
             if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
             if (requestedReboot) rebootAt_ = millis() + 800;
           });

  // /api/network: accepts { ssid?, pass?, use_static?, static:{ip,mask,gw,dns}? , notify?{}, reboot? }
  http_.on("/api/network", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             // network
             net_ctrl::NetworkConfig nc = net_ ? net_->cfg() : net_ctrl::NetworkConfig{};
             bool anyNetFieldTouched = false;
             if (!doc["ssid"].isNull()) { nc.ssid = String((const char*)doc["ssid"]); anyNetFieldTouched = true; }
             if (!doc["pass"].isNull()) { nc.pass = String((const char*)doc["pass"]); anyNetFieldTouched = true; }
             if (!doc["hostname"].isNull()) { nc.hostname = String((const char*)doc["hostname"]); anyNetFieldTouched = true; }
             if (!doc["use_static"].isNull()) { nc.useStatic = doc["use_static"].as<bool>(); anyNetFieldTouched = true; }
             if (!doc["static"].isNull()) {
               JsonObject st = doc["static"].as<JsonObject>();
               if (!st["ip"].isNull())   nc.ip   = String((const char*)st["ip"]);
               if (!st["mask"].isNull()) nc.mask = String((const char*)st["mask"]);
               if (!st["gw"].isNull())   nc.gw   = String((const char*)st["gw"]);
               if (!st["dns"].isNull())  nc.dns  = String((const char*)st["dns"]);
               anyNetFieldTouched = true;
             }
             // notify (optional pass-through)
             if (!doc["notify"].isNull()) {
               JsonObject ntf = doc["notify"].as<JsonObject>();
               NotifyCfg n = notify_;
             if (!ntf["enabled"].isNull()) n.enabled = ntf["enabled"].as<bool>();
             if (!ntf["phone"].isNull())   n.phone   = String((const char*)ntf["phone"]);
             if (!ntf["apikey"].isNull())  { String k = String((const char*)ntf["apikey"]); if (k.length() && k != "***") n.apikey = k; }
               saveNotify(n);
             }
             bool requestedReboot = doc["reboot"] | false;
             bool connectNow = doc["connect_now"] | true;

             if (net_) net_->saveConfig(nc);
             if (anyNetFieldTouched && net_ && connectNow && !wifiConnectRunning_) {
               // Verbindungsversuch in separatem Task – verhindert WDT-Reset durch
               // blockierendes delay() im AsyncTCP-Callback-Kontext
               wifiConnectRunning_ = true;
               auto* args = new WifiConnectArgs{ net_, this };
               xTaskCreatePinnedToCore(wifiConnectTask_, "wifi_conn", 4096, args, 1, nullptr, 0);
             }
             req->send(200, "application/json", "{\"ok\":true}");
           });

  http_.on("/api/settings/profi", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             if (!doc["enabled"].isNull()) {
               grow_.profi_mode = doc["enabled"].as<bool>();
               saveGrow(grow_);
               if (ctrl_) ctrl_->setProfiMode(grow_.profi_mode);
               Serial.printf("[WEB] Profi-Modus: %s\n", grow_.profi_mode ? "AN" : "AUS");
             }
             req->send(200, "application/json", "{\"ok\":true}");
           });

  // Testnachricht. Vor "/api/notify" registrieren: der Handler matcht sonst auch
  // "/api/notify/test" als Präfix. Gesendet wird im Hintergrund, GET liefert das Ergebnis.
  http_.on("/api/notify/test", HTTP_GET, [this](AsyncWebServerRequest* req){
    const NotifyTest t = notifyTest_;
    req->send(200, "application/json",
              t == NotifyTest::running ? "{\"state\":\"running\"}" :
              t == NotifyTest::ok      ? "{\"state\":\"ok\"}" :
              t == NotifyTest::failed  ? "{\"state\":\"failed\"}" : "{\"state\":\"idle\"}");
  });
  http_.on("/api/notify/test", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             // Angaben aus dem Formular haben Vorrang, damit vor dem Speichern getestet werden kann
             String phone = String((const char*)(doc["phone"] | ""));
             String key   = String((const char*)(doc["apikey"] | ""));
             if (!phone.length()) phone = notify_.phone;
             if (!key.length() || key == "***") key = notify_.apikey;
             if (!phone.length() || !key.length()) { req->send(400, "application/json", "{\"error\":\"phone or key missing\"}"); return; }
             if (!net_ || !net_->isConnected()) { req->send(400, "application/json", "{\"error\":\"wifi not connected\"}"); return; }
             if (notifyTest_ == NotifyTest::running) { req->send(409, "application/json", "{\"error\":\"busy\"}"); return; }
             if (!startNotifyJob_(phone, key, app_.name + " Test " + notifyStatusText_(), true)) { req->send(500, "application/json", "{\"error\":\"no memory\"}"); return; }
             req->send(202, "application/json", "{\"started\":true}");
           });
  http_.on("/api/notify/test", HTTP_OPTIONS, [](AsyncWebServerRequest* req){ req->send(200); });

  http_.on("/api/notify", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             NotifyCfg n = notify_;
             const bool wasEnabled = n.enabled;
             if (!doc["enabled"].isNull()) n.enabled = doc["enabled"].as<bool>();
             if (!doc["phone"].isNull())   n.phone   = String((const char*)doc["phone"]);
             if (!doc["apikey"].isNull())  { String k = String((const char*)doc["apikey"]); if (k.length() && k != "***") n.apikey = k; }
             saveNotify(n);
             if (n.enabled && !wasEnabled) notifyUser_("Benachrichtigung aktiviert " + notifyStatusText_());
             req->send(200, "application/json", "{\"ok\":true}");
           });
  http_.on("/api/notify", HTTP_OPTIONS, [](AsyncWebServerRequest* req){ req->send(200); });

  // Simple debug touch endpoint to verify frontend click reaches backend
  http_.on("/api/debug/touch", HTTP_GET, [this](AsyncWebServerRequest* req){
    String stage = req->hasParam("stage") ? req->getParam("stage")->value() : String("");
    String en = req->hasParam("en") ? req->getParam("en")->value() : String("");
    String phoneLen = req->hasParam("phoneLen") ? req->getParam("phoneLen")->value() : String("");
    String hasKey = req->hasParam("key") ? req->getParam("key")->value() : String("");
    if (stage.length()) {
      Serial.printf("[DEBUG] /api/debug/touch stage=%s en=%s phoneLen=%s key=%s\n",
                    stage.c_str(), en.c_str(), phoneLen.c_str(), hasKey.c_str());
    } else {
      Serial.println("[DEBUG] /api/debug/touch hit");
    }
    req->send(200, "text/plain", "ok");
  });

  http_.on("/api/grow", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             String action = String((const char*)doc["action"]);
             time_t now = time(nullptr);
             if (action == "start") {
               // PrÃ¼fen ob Trocknung aktiv ist
               if (drying_.active) {
                 req->send(400, "application/json", "{\"error\":\"Drying mode active\"}");
                 return;
               }
               
               // Seed-Name speichern, falls vorhanden
               if (!doc["seed"].isNull()) {
                 app_.seed = String((const char*)doc["seed"]);
                 saveAppCfg(app_);
                 if (mqtt_) mqtt_->publishState(makeStatusJson_());
               }

               // Neuer Grow: Höhenverlauf des vorigen verwerfen, sonst mischen sich beide Pflanzen
               if (!grow_.started) { resetPlantTrend_(); grow_.flower_led_pct = -1.0f; }

               grow_.started = true; 
               if (!doc["start_epoch"].isNull()) grow_.start_epoch = doc["start_epoch"].as<uint32_t>();
               else grow_.start_epoch = (uint32_t)now;
               
               grow_.total_days = effectiveGrowTotalDays_();
               saveGrow(grow_);
               if (ctrl_) {
                 ctrl_->setGrowActive(true);
                 syncControllerStage_();
                 // Flag NACH syncControllerStage_() setzen, damit der direkte Aufruf
                 // den noch stillen Stepper nicht als "fertig" wertet und das Flag löscht
                 if (app_.plantType == 1 && !grow_.profi_mode && grow_.flower_epoch == 0 && grow_.flower_pending_epoch == 0)
                   initialApproachCheckPending_ = true;
               }
               logEvent_("Grow_Start");
               req->send(200, "application/json", "{\"ok\":true}");
               if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
             } else if (action == "stop") {
               logEvent_("Grow_Stop");
               grow_.started = false; grow_.start_epoch = 0;
               grow_.flower_epoch = 0; grow_.flower_trigger = 0;
               grow_.flower_pending_epoch = 0;
               grow_.flower_led_pct = -1.0f;
               ledPlanPct_ = NAN; ledTargetPct_ = NAN;
               heightTriggerCount_ = 0;
               initialApproachCheckPending_ = false;
               saveGrow(grow_);
               if (ctrl_) ctrl_->setGrowActive(false);
               req->send(200, "application/json", "{\"ok\":true}");
               if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
             } else if (action == "adjust_day") {
               // Nur start_epoch anpassen – kein Grow-Start, kein Grow-Stop
               if (!grow_.started) { req->send(400, "application/json", "{\"error\":\"grow not started\"}"); return; }
               if (!doc["start_epoch"].isNull()) {
                 grow_.start_epoch = doc["start_epoch"].as<uint32_t>();
                 // Blüte-Status an den neuen Tag anpassen: vor der Blüte gilt ein früherer Wechsel
                 // nicht mehr, in der Blüte zählen ihre Tage (z. B. für die LED-Grenze) ab dem
                 // Blütebeginn des Ablaufs.
                 if (!grow_.profi_mode && grow_proc_.isLoaded() && now >= 1700000000) {
                   const uint32_t d = (uint32_t)now >= grow_.start_epoch ? ((uint32_t)now - grow_.start_epoch) / 86400UL + 1 : 1;
                   const grow_process::GrowStep* cur = grow_proc_.getStepForDay((int)d);
                   const grow_process::GrowStep* fl  = grow_proc_.getStepByPhase("Flowering");
                   grow_.flower_pending_epoch = 0;
                   heightTriggerCount_ = 0;
                   if (cur && fl && cur->phase == "Flowering") {
                     grow_.flower_epoch = grow_.start_epoch + (uint32_t)(fl->dayStart - 1) * 86400UL;
                   } else {
                     grow_.flower_epoch = 0;
                     grow_.flower_trigger = 0;
                     grow_.flower_led_pct = -1.0f;
                   }
                 }
                 saveGrow(grow_);
                 syncControllerStage_();
               }
               req->send(200, "application/json", "{\"ok\":true}");
               if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
             } else {
               req->send(400, "application/json", "{\"error\":\"unknown action\"}");
             }
           });

  // Trocknungs-Einstellungen (vor "/api/drying" registrieren: der Handler matcht sonst
  // auch "/api/drying/..." als Präfix). Änderungen wirken sofort, auch bei laufender Trocknung.
  http_.on("/api/drying/settings", HTTP_GET, [this](AsyncWebServerRequest* req) {
    const plant_ctrl::DryingConfig& c = drying_cfg_;
    JsonDocument doc;
    doc["targetDays"]       = c.targetDays;
    doc["rhStart"]          = c.rhStart;
    doc["rhEnd"]            = c.rhEnd;
    doc["rhBand"]           = c.rhBand;
    doc["fanMax"]           = c.fanMax;
    doc["freshIntervalMin"] = c.freshIntervalMin;
    doc["freshDurationMin"] = c.freshDurationMin;
    doc["checkEnabled"]     = c.checkEnabled;
    doc["checkHour"]        = c.checkHour;
    doc["checkDurationMin"] = c.checkDurationMin;
    doc["circMode"]         = c.circMode;
    doc["circPct"]          = c.circPct;
    doc["circOnMin"]        = c.circOnMin;
    doc["circPeriodMin"]    = c.circPeriodMin;
    doc["lcFilter"]         = app_.lcFilterAddon;
    String out; serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  http_.on("/api/drying/settings", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             plant_ctrl::DryingConfig c = drying_cfg_;
             if (doc["reset"] | false) {
               c = lumina::drying::defaultConfig(app_.lcFilterAddon);
             } else {
               auto fClamp = [](float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); };
               auto iClamp = [](long v, long lo, long hi) { return v < lo ? lo : (v > hi ? hi : v); };
               if (!doc["targetDays"].isNull())       c.targetDays       = (uint16_t)iClamp(doc["targetDays"].as<long>(), 3, 30);
               if (!doc["rhStart"].isNull())          c.rhStart          = fClamp(doc["rhStart"].as<float>(), 45.0f, 70.0f);
               if (!doc["rhEnd"].isNull())            c.rhEnd            = fClamp(doc["rhEnd"].as<float>(), 45.0f, 70.0f);
               if (!doc["rhBand"].isNull())           c.rhBand           = fClamp(doc["rhBand"].as<float>(), 1.0f, 10.0f);
               if (!doc["fanMax"].isNull())           c.fanMax           = fClamp(doc["fanMax"].as<float>(), lumina::fanmix::MIN_RUN_PCT, 100.0f);
               if (!doc["freshIntervalMin"].isNull()) c.freshIntervalMin = (uint16_t)iClamp(doc["freshIntervalMin"].as<long>(), 10, 480);
               if (!doc["freshDurationMin"].isNull()) c.freshDurationMin = (uint16_t)iClamp(doc["freshDurationMin"].as<long>(), 1, 30);
               if (!doc["checkEnabled"].isNull())     c.checkEnabled     = doc["checkEnabled"].as<bool>();
               if (!doc["checkHour"].isNull())        c.checkHour        = (uint8_t)iClamp(doc["checkHour"].as<long>(), 0, 23);
               if (!doc["checkDurationMin"].isNull()) c.checkDurationMin = (uint16_t)iClamp(doc["checkDurationMin"].as<long>(), 15, 120);
               if (!doc["circMode"].isNull())         c.circMode         = (uint8_t)iClamp(doc["circMode"].as<long>(), 0, 3);
               if (!doc["circPct"].isNull())          c.circPct          = fClamp(doc["circPct"].as<float>(), 0.0f, 100.0f);
               if (!doc["circOnMin"].isNull())        c.circOnMin        = (uint16_t)iClamp(doc["circOnMin"].as<long>(), 1, 60);
               if (!doc["circPeriodMin"].isNull())    c.circPeriodMin    = (uint16_t)iClamp(doc["circPeriodMin"].as<long>(), 5, 240);
               if (c.circOnMin > c.circPeriodMin) c.circOnMin = c.circPeriodMin;
             }
             saveDryingCfg(c);
             req->send(200, "application/json", "{\"ok\":true}");
             if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
           });

  // Trocknungsverlauf (NDJSON, eine Zeile je Messpunkt bzw. Feuchte-Check)
  http_.on("/api/drying/log", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!LittleFS.exists(DRY_LOG_PATH)) { req->send(200, "text/plain", ""); return; }
    req->send(LittleFS, DRY_LOG_PATH, "text/plain");
  });

  http_.on("/api/drying", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             String action = String((const char*)doc["action"]);
             time_t now = time(nullptr);
             if (action == "start") {
               // PrÃ¼fen ob Grow aktiv ist
               if (grow_.started) {
                 req->send(400, "application/json", "{\"error\":\"Grow mode active\"}");
                 return;
               }
               // Neue Trocknung: Verlauf, Reife- und Hinweis-Status zurücksetzen
               drying_ = DryingState{};
               drying_.active = true; drying_.start_epoch = (uint32_t)now;
               saveDrying(drying_);
               if (LittleFS.exists(DRY_LOG_PATH)) LittleFS.remove(DRY_LOG_PATH);
               dryLogPending_ = true;
               logEvent_("Trocknung_Start");
               // PlantCtrl über Trocknungsmodus informieren
               if (ctrl_) {
                 ctrl_->setDryingDay(dryingDay_());
                 ctrl_->setDryingMode(true);
                 lastErhSeq_ = ctrl_->getDryingStatus().erhSeq;
               }
               req->send(200, "application/json", "{\"ok\":true}");
               if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
             } else if (action == "stop") {
               drying_.active = false; drying_.start_epoch = 0; saveDrying(drying_);
               logEvent_("Trocknung_Stop");
               // PlantCtrl Trocknungsmodus beenden
               if (ctrl_) ctrl_->setDryingMode(false);
               req->send(200, "application/json", "{\"ok\":true}");
               if (ws_.count() > 0) ws_.textAll(makeStatusJson_());
             } else {
               req->send(400, "application/json", "{\"error\":\"unknown action\"}");
             }
           });

  // ── LOG API ──────────────────────────────────────────────────────────────

  // GET /api/logs/plant_trend – liefert plant_trend.json
  http_.on("/api/logs/plant_trend", HTTP_GET, [this](AsyncWebServerRequest* req) {
    if (!LittleFS.exists("/plant_trend.json")) {
      req->send(200, "application/json", "{\"days\":[]}");
      return;
    }
    req->send(LittleFS, "/plant_trend.json", "application/json");
  });

  // DELETE /api/logs/plant_trend – löscht Datei und setzt EMA-State zurück
  http_.on("/api/logs/plant_trend", HTTP_DELETE, [this](AsyncWebServerRequest* req) {
    resetPlantTrend_();
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // OPTIONS für CORS
  http_.on("/api/logs/plant_trend", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });

  // GET /api/logs/grow_data – CSV-Datei herunterladen
  http_.on("/api/logs/grow_data", HTTP_GET, [this](AsyncWebServerRequest* req) {
    if (!LittleFS.exists(GROW_LOG_PATH) && !LittleFS.exists(GROW_LOG_OLD_PATH)) {
      // Leere CSV mit Header zurückgeben
      String empty = String("\xEF\xBB\xBF") + GROW_LOG_HEADER + "\n";
      req->send(200, "text/csv; charset=utf-8", empty);
      return;
    }
    // Altes Segment komplett, danach aktuelles Segment ohne BOM/Kopfzeile.
    // Längen werden jetzt fixiert, parallel angehängte Zeilen bleiben außen vor.
    struct GrowLogStream {
      File   seg[2];
      size_t left[2] = {0, 0};
      GrowLogStream()  { s_growLogReaders++; }
      ~GrowLogStream() { for (auto& f : seg) if (f) f.close(); s_growLogReaders--; }
    };
    auto st = std::make_shared<GrowLogStream>();
    if (LittleFS.exists(GROW_LOG_OLD_PATH)) {
      st->seg[0] = LittleFS.open(GROW_LOG_OLD_PATH, "r");
      if (st->seg[0]) st->left[0] = st->seg[0].size();
    }
    if (LittleFS.exists(GROW_LOG_PATH)) st->seg[1] = LittleFS.open(GROW_LOG_PATH, "r");
    if (st->seg[1]) {
      st->left[1] = st->seg[1].size();
      if (st->left[0] > 0) {
        st->seg[1].readStringUntil('\n');
        const size_t skip = st->seg[1].position();
        st->left[1] = (st->left[1] > skip) ? (st->left[1] - skip) : 0;
      }
    }
    size_t total = st->left[0] + st->left[1];
    // ?tail=<Bytes>: nur das Ende des Logs (Klimaverlauf der Übersicht). Die erste Zeile ist
    // dann meist angeschnitten, der Browser verwirft sie.
    const bool tailOnly = req->hasParam("tail");
    if (tailOnly) {
      const size_t want = (size_t)std::max(1024L, req->getParam("tail")->value().toInt());
      size_t drop = total > want ? total - want : 0;
      for (int i = 0; i < 2 && drop; i++) {
        const size_t d = std::min(drop, st->left[i]);
        if (d) st->seg[i].seek(st->seg[i].position() + d);
        st->left[i] -= d; drop -= d;
      }
      total = st->left[0] + st->left[1];
    }
    AsyncWebServerResponse* resp = req->beginResponse("text/csv; charset=utf-8", total,
      [st](uint8_t* buf, size_t maxLen, size_t) -> size_t {
        for (int i = 0; i < 2; i++) {
          if (!st->left[i]) continue;
          const size_t n = st->seg[i].read(buf, std::min(maxLen, st->left[i]));
          if (!n) { st->left[i] = 0; continue; }
          st->left[i] -= n;
          return n;
        }
        return 0;
      });
    if (!tailOnly) resp->addHeader("Content-Disposition", "attachment; filename=\"grow_data.csv\"");
    req->send(resp);
  });

  // GET /api/logs/grow_data_info – Metadaten (Anzahl + Größe)
  http_.on("/api/logs/grow_data_info", HTTP_GET, [this](AsyncWebServerRequest* req) {
    LittleFS.begin(false, "/littlefs", 10, "littlefs");
    const size_t sz = growLogFileSize_(GROW_LOG_OLD_PATH) + growLogFileSize_(GROW_LOG_PATH);
    int entries = (int)logLineCount_;
    int sizeKb  = (int)((sz + 512) / 1024);
    String out = "{\"entries\":";
    out += entries;
    out += ",\"size_kb\":";
    out += sizeKb;
    out += ",\"size_max_kb\":";
    out += (int)(2 * growLogSegMax_() / 1024);
    out += "}";
    Serial.printf("[LOG] /info: entries=%d sz=%u kb=%d resp=%s\n", entries, (unsigned)sz, sizeKb, out.c_str());
    req->send(200, "application/json", out);
  });

  // DELETE /api/logs/grow_data – Datei löschen und Zähler zurücksetzen
  http_.on("/api/logs/grow_data", HTTP_DELETE, [this](AsyncWebServerRequest* req) {
    if (LittleFS.exists(GROW_LOG_OLD_PATH)) LittleFS.remove(GROW_LOG_OLD_PATH);
    if (LittleFS.exists(GROW_LOG_PATH))     LittleFS.remove(GROW_LOG_PATH);
    logLineCount_ = 0;
    Serial.println(F("[LOG] Grow-Log gelöscht"));
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // OPTIONS
  http_.on("/api/logs/grow_data", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });

  // Kalibrier-Log der Messfahrten
  http_.on("/api/logs/tof", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!LittleFS.exists(SCAN_LOG_PATH)) {
      req->send(200, "text/csv; charset=utf-8", String("\xEF\xBB\xBF") + SCAN_LOG_HEADER + "\r\n");
      return;
    }
    req->send(LittleFS, SCAN_LOG_PATH, "text/csv; charset=utf-8", true);
  });
  http_.on("/api/logs/tof_info", HTTP_GET, [this](AsyncWebServerRequest* req) {
    JsonDocument doc;
    doc["runs"]        = scanLogNo_;
    doc["entries"]     = growLogCountLines_(SCAN_LOG_PATH);
    doc["size_kb"]     = (uint32_t)((growLogFileSize_(SCAN_LOG_PATH) + 1023) / 1024);
    doc["size_max_kb"] = (uint32_t)(scanLogMax_() / 1024);
    String out; serializeJson(doc, out);
    req->send(200, "application/json", out);
  });
  http_.on("/api/logs/tof", HTTP_DELETE, [](AsyncWebServerRequest* req) {
    if (LittleFS.exists(SCAN_LOG_PATH)) LittleFS.remove(SCAN_LOG_PATH);
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // GET /api/logs/diag – Diagnose-Log (beide Segmente, max. ~256 KB) als CSV
  http_.on("/api/logs/diag", HTTP_GET, [this](AsyncWebServerRequest* req) {
    s_diagLogReaders++;
    String out;
    out.reserve(growLogFileSize_(DIAG_LOG_OLD_PATH) + growLogFileSize_(DIAG_LOG_PATH) + 96);
    out += "\xEF\xBB\xBF";
    out += DIAG_LOG_HEADER;
    out += "\r\n";
    for (const char* path : { DIAG_LOG_OLD_PATH, DIAG_LOG_PATH }) {
      if (!LittleFS.exists(path)) continue;
      File f = LittleFS.open(path, "r");
      if (!f) continue;
      char buf[512];
      size_t n;
      while ((n = f.read((uint8_t*)buf, sizeof(buf))) > 0) out.concat(buf, n);
      f.close();
    }
    s_diagLogReaders--;
    AsyncWebServerResponse* r = req->beginResponse(200, "text/csv; charset=utf-8", out);
    r->addHeader("Content-Disposition", "attachment; filename=\"diag_log.csv\"");
    req->send(r);
  });

  // GET /api/logs/diag_info – Einträge, Größe, Neustart-Grund
  http_.on("/api/logs/diag_info", HTTP_GET, [this](AsyncWebServerRequest* req) {
    JsonDocument doc;
    const size_t sz = growLogFileSize_(DIAG_LOG_OLD_PATH) + growLogFileSize_(DIAG_LOG_PATH);
    // Dateien haben keine Kopfzeile -> growLogCountLines_ zieht je Datei eine Zeile ab
    int lines = 0;
    for (const char* path : { DIAG_LOG_OLD_PATH, DIAG_LOG_PATH })
      if (LittleFS.exists(path)) lines += growLogCountLines_(path) + 1;
    doc["entries"]      = lines;
    doc["size_kb"]      = (uint32_t)((sz + 1023) / 1024);
    doc["size_max_kb"]  = (uint32_t)(2 * diagLogSegMax_() / 1024);
    doc["reset_reason"] = diag::resetReasonText();
    doc["boot_events"]  = diag::eventCount();
    doc["motor_on"]     = step_ ? step_->driverEnableCount() : 0;
    String out; serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  // DELETE /api/logs/diag
  http_.on("/api/logs/diag", HTTP_DELETE, [](AsyncWebServerRequest* req) {
    if (LittleFS.exists(DIAG_LOG_OLD_PATH)) LittleFS.remove(DIAG_LOG_OLD_PATH);
    if (LittleFS.exists(DIAG_LOG_PATH))     LittleFS.remove(DIAG_LOG_PATH);
    diag::event("LOG", "Diagnose-Log geloescht");
    req->send(200, "application/json", "{\"ok\":true}");
  });
  http_.on("/api/logs/diag", HTTP_OPTIONS, [](AsyncWebServerRequest* req) { req->send(200); });
}

// Diagnose-Ereignisse aus dem RAM-Puffer holen: in /diag_log.csv schreiben und
// per MQTT melden. Läuft im Loop-Task (dort lebt auch der MQTT-Client).
void WebCtrl::flushDiagLog_() {
  diag::Entry e;
  File f;
  bool fsOk = true;
  for (int n = 0; n < 16 && diag::pop(e); n++) {
    // Ereignisse vor dem Stellen der Uhr (Boot) nachträglich datieren
    uint32_t ep = e.epoch;
    const time_t tnow = time(nullptr);
    if (!ep && tnow >= 1700000000) ep = (uint32_t)tnow - (millis() - e.ms) / 1000UL;
    char dt[24] = "--.--.----;--:--:--";
    char hms[12] = "--:--:--";
    if (ep) {
      const time_t t = (time_t)ep;
      struct tm tmL; localtime_r(&t, &tmL);
      snprintf(dt, sizeof(dt), "%02d.%02d.%04d;%02d:%02d:%02d", tmL.tm_mday, tmL.tm_mon + 1,
               tmL.tm_year + 1900, tmL.tm_hour, tmL.tm_min, tmL.tm_sec);
      snprintf(hms, sizeof(hms), "%02d:%02d:%02d", tmL.tm_hour, tmL.tm_min, tmL.tm_sec);
    }

    // Home Assistant: jedes Ereignis einzeln (vor dem MQTT-Connect gepuffert)
    char ha[200];
    snprintf(ha, sizeof(ha), "%s %s: %s", hms, e.cat, e.msg);
    if (diagMqttQueue_.size() >= 24) diagMqttQueue_.erase(diagMqttQueue_.begin());
    diagMqttQueue_.push_back(String(ha));

    if (!fsOk) { diagLogDropped_++; continue; }
    if (!f) {
      if (s_diagLogReaders == 0 && growLogFileSize_(DIAG_LOG_PATH) >= diagLogSegMax_()) {
        if (LittleFS.exists(DIAG_LOG_OLD_PATH)) LittleFS.remove(DIAG_LOG_OLD_PATH);
        if (!LittleFS.rename(DIAG_LOG_PATH, DIAG_LOG_OLD_PATH)) LittleFS.remove(DIAG_LOG_PATH);
      }
      if (growLogFsFree_() < DIAG_LOG_MIN_FREE) {
        fsOk = false;
        if (diagLogDropped_++ == 0) Serial.println(F("[DIAG] LittleFS fast voll - Diagnose-Log pausiert"));
        continue;
      }
      f = LittleFS.open(DIAG_LOG_PATH, LittleFS.exists(DIAG_LOG_PATH) ? "a" : "w");
      if (!f) { fsOk = false; diagLogDropped_++; continue; }
    }
    char line[220];
    snprintf(line, sizeof(line), "%s;%lu;%s;%s;%s", dt, (unsigned long)(e.ms / 1000UL), e.task, e.cat, e.msg);
    f.println(line);
  }
  if (f) f.close();

  if (mqtt_ && mqtt_->isConnected()) {
    while (!diagMqttQueue_.empty()) {
      if (!mqtt_->publishDiag(diagMqttQueue_.front().c_str())) break;
      diagMqttQueue_.erase(diagMqttQueue_.begin());
    }
  }
}

void WebCtrl::sendFile_(AsyncWebServerRequest* req, const char* path, const char* mime) {
  // Ensure FS is mounted and report useful diagnostics
  if (!LittleFS.begin(false, "/littlefs", 10, "littlefs")) {
    Serial.println(F("[FS] not mounted when serving file"));
    req->send(500, "text/plain", "FS not mounted");
    return;
  }
  // Web-Assets liegen bevorzugt gzip-komprimiert vor (<datei>.gz, erzeugt beim
  // Bauen von FS-Image/OTA-Paket). Die Bibliothek liefert sie dann automatisch
  // mit Content-Encoding: gzip + ETag aus und beantwortet If-None-Match mit 304,
  // d.h. der Browser lädt unveränderte Dateien nicht erneut.
  const bool plainExists = LittleFS.exists(path);
  if (!plainExists && !LittleFS.exists(String(path) + ".gz")) {
    Serial.printf("[FS] 404 missing: %s\n", path);
    Serial.printf("[FS] total=%u used=%u free=%u\n",
                  (unsigned)LittleFS.totalBytes(), (unsigned)LittleFS.usedBytes(),
                  (unsigned)((LittleFS.totalBytes()>LittleFS.usedBytes())?(LittleFS.totalBytes()-LittleFS.usedBytes()):0));
    // Optionally list root to aid debugging
    File dir = LittleFS.open("/");
    if (dir && dir.isDirectory()) {
      Serial.println(F("[FS] root entries:"));
      File f; int cnt=0;
      while ((f = dir.openNextFile())) { Serial.printf(" - %s (%u)\n", f.name(), (unsigned)f.size()); f.close(); if (++cnt>20) break; }
    }
    req->send(404, "text/plain", "Not found");
    return;
  }
  if (plainExists) {
    // Unkomprimiert (z.B. Entwickler-Upload): immer revalidieren, nie veraltet anzeigen
    AsyncWebServerResponse* r = req->beginResponse(LittleFS, path, mime);
    r->addHeader("Cache-Control", "no-cache");
    req->send(r);
    return;
  }
  req->send(LittleFS, path, mime);
}

// Entfernt unkomprimierte Web-Dateien, zu denen eine .gz-Variante existiert.
// Hintergrund: Ein OTA-Paket, das noch von einer älteren Firmware entpackt wurde,
// legt <datei>.gz neben die alte <datei> – die Bibliothek würde sonst weiter die
// veraltete unkomprimierte Datei ausliefern.
static void removeStalePlainAssets_() {
  File dir = LittleFS.open("/");
  if (!dir || !dir.isDirectory()) return;
  std::vector<String> stale;
  File f;
  while ((f = dir.openNextFile())) {
    String n = f.name();
    const bool isDir = f.isDirectory();
    f.close();
    if (isDir || !n.endsWith(".gz")) continue;
    if (!n.startsWith("/")) n = "/" + n;
    String plain = n.substring(0, n.length() - 3);
    if (LittleFS.exists(plain)) stale.push_back(plain);
  }
  dir.close();
  // Assets der alten UI (Pico-CSS), die seit dem UI-Redesign nicht mehr genutzt
  // werden – nur löschen, wenn die neue UI vorhanden ist.
  if (LittleFS.exists("/app.css") || LittleFS.exists("/app.css.gz")) {
    for (const char* old : { "/pico.min.css", "/pico.min.css.gz", "/custom.css", "/custom.css.gz" })
      if (LittleFS.exists(old)) stale.push_back(old);
  }
  for (const String& p : stale) {
    LittleFS.remove(p);
    Serial.printf("[FS] Veraltete Datei entfernt: %s\n", p.c_str());
  }
}

void WebCtrl::addModulesStatusToJson_(JsonVariant doc) {
  const auto& hs = health::state();
  JsonObject mods = doc["modules"].to<JsonObject>();
  mods["i2c0"] = hs.mod.i2c0_ok;
  mods["i2c1"] = hs.mod.i2c1_ok;
  mods["sht_in"] = hs.mod.sht_in_ok;
  mods["sht_out"] = hs.mod.sht_out_ok;
  mods["dac"] = hs.mod.dac_ok;
  mods["fan"] = hs.mod.fan_ok;
  mods["rtc"] = hs.mod.rtc_ok;
  mods["tof"] = hs.mod.tof_ok;
  mods["fs"] = hs.mod.fs_ok;
}

void WebCtrl::addTofDataToJson_(JsonVariant doc) {
  doc["tof_offset"] = tof_cfg_.offset_mm;
  doc["tof_corr_near"] = tof_cfg_.corr_near_mm;
  doc["tof_corr_far"]  = tof_cfg_.corr_far_mm;
  doc["led_adj_mm"]    = tof_cfg_.led_adj_mm;
  doc["tof_scan"]      = ctrl_ && ctrl_->isScanning();
  doc["tof_led_offset"] = lumina::plant::TOF_LED_OFFSET_MM;
  if (ctrl_) {
    int raw = ctrl_->lastTofMm();
    if (raw >= 0) {
      doc["tof_mm"] = raw;
      doc["led_dist_mm"] = raw + lumina::plant::TOF_LED_OFFSET_MM;
    } else {
      doc["tof_mm"] = nullptr;
      doc["led_dist_mm"] = nullptr;
    }
  }
}

// Berechnet Pflanzenhöhe in mm; gibt -1 zurück wenn Bedingungen nicht erfüllt.
// ledDistMm = tofRaw + TOF_LED_OFFSET_MM (Abstand vom LED-Panel zur Pflanze)
// stepperPosMm = 0 → LED ist 35mm unter Decke
static int calcPlantHeight_(uint16_t cabinetCm, float stepperPosMm, int ledDistMm,
                             uint16_t potHeightMm, int16_t substrateOffsetMm) {
  int cabinetInnerMm = lumina::plant::cabinetInnerMm(cabinetCm);
  if (cabinetInnerMm == 0 || ledDistMm <= 0) return -1;
  int plantTop = cabinetInnerMm - (int)lroundf(stepperPosMm) - lumina::plant::LED_TOP_GAP_MM - ledDistMm;
  if (plantTop <= 0) return -1;
  int soilSurface = (int)potHeightMm - (int)substrateOffsetMm;
  if (soilSurface < 0) soilSurface = 0;
  int ph = plantTop - soilSurface;
  return (ph > 0) ? ph : -1;
}

int WebCtrl::measuredPlantHeight_(bool reliableOnly) const {
  if (!ctrl_ || !step_) return -1;
  const int tof = ctrl_->lastTofMm();
  if (tof <= 0) return -1;
  // Weiter weg trifft der Messkegel Erde und Topf statt der Pflanzenspitze
  if (reliableOnly && (tof > (int)lumina::calib::RANGE_MAX_MM || ctrl_->isScanning())) return -1;
  return calcPlantHeight_(app_.cabinetHeight, step_->status().position_mm - (float)tof_cfg_.led_adj_mm, tof + lumina::plant::TOF_LED_OFFSET_MM,
                          app_.potHeight_mm, app_.substrateOffset_mm);
}

void WebCtrl::addStepperStatusToJson_(JsonVariant doc) {
  if (step_) {
    auto st = step_->status();
    JsonObject s = doc["stepper"].to<JsonObject>();
    s["pos_mm"] = st.position_mm;
    s["moving"] = st.isMoving;
    s["homing"] = st.isHoming;
    s["lastDone"] = st.lastOpDone;
    s["uart_ok"] = st.uart_ok;
    s["enabled"] = step_->isDriverEnabled();
    s["max_travel_mm"] = stepper_cfg_.max_travel_mm;
  }
}

String WebCtrl::makeSetupStatusJson_() {
  JsonDocument doc;
  doc["setup_done"] = setup_flag::is_done();
  doc["rtc_ok"] = rtc_ ? rtc_->isConnected() : false;
  
  // DAC Verbindung im Setup-Modus dynamisch prüfen
  if (dac_) {
    bool dacOk = dac_->ping();
    health::set_dac(dacOk);
  }
  addModulesStatusToJson_(doc);
  addTofDataToJson_(doc);

  if (fan_)  doc["fan_rpm"] = fan_->getRPM();
  if (fan2_) doc["fan2_rpm"] = fan2_->getRPM();
  if (fan3_) doc["fan3_rpm"] = fan3_->getRPM();
  
  addStepperStatusToJson_(doc);

  if (net_) {
    doc["wifi_ssid"] = net_->cfg().ssid;
  }
  doc["cabinet_height"] = app_.cabinetHeight;
  doc["initial_setup_done"] = setup_flag::is_done();
  // Silent block
  JsonObject sil = doc["silent"].to<JsonObject>();
  sil["enabled"] = silent_.enabled;
  sil["active"]  = ctrl_ ? ctrl_->isGlobalSilentActive() : false;

  String out; serializeJson(doc, out); return out;
}

bool WebCtrl::syncRTCFromSystem_() {
  if (!rtc_) return false;
  time_t now = time(nullptr);
  if (now <= 0) return false;
  struct tm tmL; localtime_r(&now, &tmL);
  char buf[24];
  snprintf(buf, sizeof(buf), "%02d-%02d-%04d %02d-%02d-%02d",
           tmL.tm_mday, tmL.tm_mon + 1, tmL.tm_year + 1900,
           tmL.tm_hour, tmL.tm_min, tmL.tm_sec);
  return rtc_->writeTimeFromString(String(buf));
}

bool WebCtrl::syncSystemFromRTC_() {
  if (!rtc_) return false;
  uint16_t y; uint8_t mo, d, hh, mi, ss;
  if (!rtc_->readComponents(y, mo, d, hh, mi, ss)) return false;

  // Konvertiere RTC-Zeit zu Unix-Timestamp
  struct tm tmRTC = {0};
  tmRTC.tm_year = y - 1900;
  tmRTC.tm_mon = mo - 1;
  tmRTC.tm_mday = d;
  tmRTC.tm_hour = hh;
  tmRTC.tm_min = mi;
  tmRTC.tm_sec = ss;
  tmRTC.tm_isdst = -1; // Auto-DST

  time_t rtcTime = mktime(&tmRTC);
  if (rtcTime == -1) return false;

  // Setze Systemzeit
  struct timeval tv = { .tv_sec = rtcTime, .tv_usec = 0 };
  settimeofday(&tv, nullptr);
  return true;
}

static String fmtDateTime_local(time_t t) {
  if (t == 0) return String("");
  struct tm tmL; localtime_r(&t, &tmL);
  char buf[32]; strftime(buf, sizeof(buf), "%d.%m.%Y %H:%M:%S", &tmL);
  return String(buf);
}

String WebCtrl::makeStatusJson_() {
  JsonDocument doc;
  doc["ip"] = net_ && net_->isConnected() ? net_->staIP().toString() : String("0.0.0.0");
  doc["ssid"] = net_ ? net_->cfg().ssid : String("");
  doc["use_static"] = net_ ? net_->cfg().useStatic : false;
  doc["wifi_connected"] = net_ ? net_->isConnected() : false;
  doc["internet_ok"] = net_ ? net_->internetOK() : false;
  doc["rssi"] = net_ ? net_->rssi() : -127;
  doc["uptime_s"] = (uint64_t)uptime_s();
  {
    JsonObject d = doc["diag"].to<JsonObject>();
    d["reset_reason"] = diag::resetReasonText();
    d["motor_on"]     = step_ ? step_->driverEnableCount() : 0;
    d["events"]       = diag::eventCount();
  }
  // Lokale Zeit bevorzugt aus System (TZ via NetCtrl::tzInit). Fallback: RTC.
  {
    String tstr;
    time_t now = time(nullptr);
    // Nutze Systemzeit nur, wenn SNTP gesetzt ist (nach 2023-11-14 ca.).
    if (now >= 1700000000) {
      struct tm tmL;
      localtime_r(&now, &tmL);
      char buf[24];
      snprintf(buf, sizeof(buf), "%02d.%02d.%02d %02d:%02d:%02d",
               tmL.tm_mday, tmL.tm_mon + 1, (tmL.tm_year + 1900) % 100,
               tmL.tm_hour, tmL.tm_min, tmL.tm_sec);
      tstr = String(buf);
    } else {
      tstr = rtc_ ? rtc_->readTimeString() : String("");
    }
    doc["ntp_time"] = tstr;
  }
  // Env
  float tIn = NAN, rhIn = NAN; double vpd = NAN; float tOut = NAN; float rhOut = NAN;
  if (ctrl_) {
    tIn = (float)ctrl_->currentTemp();
    rhIn = (float)ctrl_->currentRh();
    vpd = ctrl_->currentVpd();
    tOut = (float)ctrl_->currentTempOut();
    rhOut = (float)ctrl_->currentRhOut();
  }
  // Fallback im Setup-Modus: direkt aus SHT41 lesen, wenn Werte fehlen
  if ((isnan(tIn) || isnan(rhIn)) && shtIn_) {
    float ti=NAN, rhi=NAN;
    bool ok = shtIn_->read(ti, rhi);
    if (!ctrl_) health::set_sht_in(ok); // Health-Flag im Setup-Modus dynamisch aktualisieren
    if (ok) { tIn=ti; rhIn=rhi; }
  }
  if ((isnan(tOut) || isnan(rhOut)) && shtOut_) {
    float to=NAN, rho=NAN;
    bool ok = shtOut_->read(to, rho);
    if (!ctrl_) health::set_sht_out(ok); // Health-Flag im Setup-Modus dynamisch aktualisieren
    if (ok) { if (isnan(tOut)) tOut=to; if (isnan(rhOut)) rhOut=rho; }
  }
  auto round1 = [](float x){ return isnan(x)? NAN : (float)roundf(x*10.f)/10.f; };
  auto round2 = [](float x){ return isnan(x)? NAN : (float)roundf(x*100.f)/100.f; };
  doc["temp_c"] = round1(tIn);
  doc["humi_rh"] = round1(rhIn);
  doc["vpd_kpa"] = round2((float)vpd);
  doc["vpd_air_kpa"] = round2(ctrl_ ? (float)ctrl_->currentVpdAir() : NAN);
  doc["vpd_leaf_offset_c"] = round2(ctrl_ ? ctrl_->currentLeafTempOffset() : NAN);
  // Aktives VPD-Zielband des Reglers (JSON-Ablauf bzw. Profi-Modus, inkl. Nacht-Absenkung)
  doc["vpd_target_min"]   = round2(ctrl_ ? ctrl_->currentVpdTargetMin() : NAN);
  doc["vpd_target_max"]   = round2(ctrl_ ? ctrl_->currentVpdTargetMax() : NAN);
  doc["vpd_target_night"] = ctrl_ ? ctrl_->vpdTargetNightShifted() : false;
  {
    float leafOffset = ctrl_ ? ctrl_->currentLeafTempOffset() : NAN;
    doc["leaf_temp_c"] = (!isnan(tIn) && !isnan(leafOffset)) ? round1(tIn + leafOffset) : NAN;
  }
  doc["temp_out_c"] = round1(tOut);
  doc["humi_out_rh"] = round1(rhOut);

  // Taupunkt berechnen (Magnus-Formel)
  float dewC = NAN;
  if (!isnan(tIn) && !isnan(rhIn) && rhIn > 0.0f) {
    const float a = 17.27f, b = 237.7f;
    float gamma = (a * tIn) / (b + tIn) + logf(rhIn / 100.0f);
    dewC = (b * gamma) / (a - gamma);
  }
  doc["dew_c"] = round1(dewC);

  // Actuators
  float ledPct = 0.0f;
  if (grow_.started && ctrl_) {
    ledPct = ctrl_->currentLedPercentEffective();
  } else if (dac_) {
    ledPct = dac_->getPercent();
  }
  
        float fanPct = fan_ ? fan_->getPercent() : 0.0f;
  
        int fanRpm = fan_ ? fan_->getRPM() : 0;
  
        int fan2Rpm = fan2_ ? fan2_->getRPM() : 0;
  
        float fan2Pct = fan2_ ? fan2_->getPercent() : 0.0f;
  
        float fan3Pct = fan3_ ? fan3_->getPercent() : 0.0f;
  
        
  
        doc["light_on"] = health::state().mod.dac_ok && (ledPct > 0.5f);
  
        doc["light_pct"] = round1(ledPct);
  
        doc["fan_on"]   = (fanPct > 0.5f) || (fan2Pct > 0.5f); // Abluft = beide Lüfter (Splitbetrieb)
  
        doc["fan_pct"]  = round1(fanPct);
  
        doc["fan_rpm"]  = fanRpm;
  
        doc["fan2_on"]  = fan2Pct > 0.5f;
  
        doc["fan2_pct"] = round1(fan2Pct);
  
        doc["fan2_rpm"] = fan2Rpm;
  
        doc["fan3_on"]  = fan3Pct > 0.5f;
  
        doc["fan3_pct"] = round1(fan3Pct);
  
        
  
        int pPin = lumina::pins::PUMP_EN;  doc["pump_on"]  = (pPin >= 0) && (digitalRead(pPin) == HIGH);

  // Vernebler-Status
  if (ctrl_) {
    auto ns = ctrl_->getNebulizerStatus();
    doc["nebulizer_on"]            = ns.on;
    doc["nebulizer_state"]         = ns.state;
    doc["nebulizer_wait_remain_s"] = ns.waitRemainS;
    doc["nebulizer_cool_remain_s"] = ns.coolRemainS;
    doc["nebulizer_last_on_epoch"] = ns.lastOnEpoch;
  } else {
    doc["nebulizer_on"]    = false;
    doc["nebulizer_state"] = 0;
  }

  // TÃ¼r-Status
  bool doorOpen = ctrl_ ? ctrl_->isDoorOpen() : false;
  doc["door_open"] = doorOpen;

  addStepperStatusToJson_(doc);

  JsonObject healthObj = doc["health"].to<JsonObject>();
  const auto& hs = health::state();
  bool anyErr = health::any_error();
  healthObj["state"] = anyErr ? "error" : "ok";
  healthObj["message"] = hs.message;
  healthObj["control_paused"] = hs.control_paused;
  addModulesStatusToJson_(healthObj);

  addTofDataToJson_(doc);

  // Pflanzenhöhe berechnen (gefiltert + Roh)
  {
    bool canCalc = grow_.started && !health::state().control_paused
                && step_ != nullptr && ctrl_ != nullptr;
    if (canCalc) { auto st = step_->status(); canCalc = !st.isMoving && !st.isHoming; }

    // rawPh: nur Messungen im verlässlichen Bereich, sie bestimmen Höhe, Verlauf und Beschnitt
    const int anyPh = canCalc ? measuredPlantHeight_(false) : -1;
    const int rawPh = canCalc ? measuredPlantHeight_(true)  : -1;
    if (!grow_.started) plantHeightOk_ = false;
    else if (canCalc && ctrl_->lastTofMm() > 0 && !ctrl_->isScanning()) plantHeightOk_ = rawPh > 0;

    // Aktuellen Grow-Tag berechnen (für Tages-Trend)
    uint16_t curDay = 0;
    if (grow_.started && grow_.start_epoch) {
      time_t nowT = time(nullptr);
      if (nowT >= (time_t)grow_.start_epoch) {
        uint32_t d = (uint32_t)((nowT - grow_.start_epoch) / 86400UL) + 1;
        curDay = (uint16_t)d; // auch über die geplante Dauer hinaus weiterzählen
      }
    }

    // Tür-Event: Zustandswechsel erkennen und loggen
    bool doorNowOpen = ctrl_ ? ctrl_->isDoorOpen() : false;
    if (grow_.started && plantDoorWasOpen_ != doorNowOpen) {
      if (doorNowOpen) {
        logEvent_("Tuer_geoeffnet");
      } else {
        // Tür geschlossen: Beschnitt-Check
        if (rawPh > 0 && plantEma_ > 0 && abs(rawPh - (int)roundf(plantEma_)) > 15) {
          Serial.printf("[HEIGHT] Tuer-Reset: alt=%.0f neu=%d delta=%d mm\n",
                        plantEma_, rawPh, rawPh - (int)roundf(plantEma_));
          plantEma_ = (float)rawPh;
          plantEmaVersion_ = ctrl_ ? ctrl_->lastTofVersion() : 0;
          logEvent_("Beschnitt_erkannt");
        } else {
          logEvent_("Tuer_zu");
        }
        growthCutCheck_ = true; // die erste frische Messung entscheidet über einen Rückschnitt
      }
    }
    plantDoorWasOpen_ = doorNowOpen;

    // EMA nur bei neuer ToF-Hintergrundmessung aktualisieren (nicht jede 100ms JSON-Abfrage)
    uint32_t curVer = ctrl_ ? ctrl_->lastTofVersion() : 0;
    const bool freshPh = rawPh > 0 && curVer != plantEmaVersion_;
    if (freshPh) {
      plantEmaVersion_ = curVer;
      if (plantEma_ < 0.0f) {
        plantEma_ = (float)rawPh;                            // Erstinitialisierung
        if (grow_.started) logEvent_("Erste_Messung");
      } else {
        plantEma_ = 0.1f * (float)rawPh + 0.9f * plantEma_; // α=0.1
      }
      // Tages-Akkumulation
      if (curDay > 0) {
        if (plantTrendLastDay_ == 0) plantTrendLastDay_ = curDay;
        if (curDay == plantTrendLastDay_) {
          plantTrendAccum_ += (int)roundf(plantEma_);
          plantTrendCount_++;
        }
      }
    }

    // Tages-Wechsel: Tagesdurchschnitt speichern
    if (curDay > 0 && plantTrendLastDay_ > 0 && curDay != plantTrendLastDay_) {
      if (plantTrendCount_ > 0) {
        savePlantTrendDay_(plantTrendLastDay_, plantTrendAccum_ / plantTrendCount_);
      }
      plantTrendAccum_ = 0;
      plantTrendCount_ = 0;
      plantTrendLastDay_ = curDay;
    }

    if (grow_.started) updateGrowth_(rawPh, freshPh, doorNowOpen);

    // JSON publishen
    int smoothed = (plantEma_ > 0) ? (int)roundf(plantEma_) : -1;
    if (smoothed > 0) doc["plant_height_mm"]     = smoothed;
    else              doc["plant_height_mm"]     = nullptr;
    doc["plant_height_ok"] = plantHeightOk_; // false = plant_height_mm ist der letzte verlässliche Wert
    if (anyPh > 0)    doc["plant_height_raw_mm"] = anyPh;
    else              doc["plant_height_raw_mm"] = nullptr;
    if (grow_.started && growthMm_ > 0) doc["plant_growth_mm"] = (int)lroundf(growthMm_);
    else                                doc["plant_growth_mm"] = nullptr;
  }

  // Grow block
  JsonObject g = doc["grow"].to<JsonObject>();
  g["started"] = grow_.started;
  g["initial_approach_pending"] = initialApproachCheckPending_;
  g["profi_mode"] = grow_.profi_mode;
  g["start_epoch"] = grow_.start_epoch;
  const uint16_t totalDays = effectiveGrowTotalDays_();
  g["total_days"] = totalDays;
  uint16_t day = 0;
  uint32_t overdueDays = 0; // Tage über die geplante Dauer hinaus
  if (grow_.started && grow_.start_epoch) {
    time_t now = time(nullptr);
    if (now >= grow_.start_epoch) {
      uint32_t days = (uint32_t)((now - grow_.start_epoch)/86400UL) + 1;
      if (days > totalDays) { overdueDays = days - totalDays; days = totalDays; }
      day = (uint16_t)days;
    }
  }
  g["day"] = day;
  g["overdue_days"] = overdueDays;
  String phase = "";
  if (day > 0) {
    if (grow_.profi_mode && ctrl_) {
      auto st = ctrl_->getStage();
      if      (st == vpd_calc::GrowthStage::Seedling)   phase = "Keimling (Profi)";
      else if (st == vpd_calc::GrowthStage::Vegetative) phase = "Wachstum (Profi)";
      else if (st == vpd_calc::GrowthStage::Flowering)  phase = "Blüte (Profi)";
    } else if (grow_proc_.isLoaded()) {
      const grow_process::GrowStep* step = grow_proc_.getStepForDay((int)day);
      if (step) phase = step->phase;
    }
    
    // Fallback if phase still empty
    if (phase.length() == 0 && ctrl_) {
      auto st = ctrl_->getStage();
      if      (st == vpd_calc::GrowthStage::Seedling)   phase = "Keimung/Seedling";
      else if (st == vpd_calc::GrowthStage::Vegetative) phase = "Vegetationsphase";
      else if (st == vpd_calc::GrowthStage::Flowering)  phase = "Blütephase";
    }
  }
  g["phase"] = phase;
  
  if (ctrl_) {
    g["msg"] = ctrl_->getGrowMessage();
  }
  g["flower_epoch"] = grow_.flower_epoch;
  g["flower_trigger"] = grow_.flower_trigger;
  g["flower_pending_epoch"] = grow_.flower_pending_epoch;
  // LED-Tagessoll laut Ablauf und nach Anpassung/Legal-Grenze (nur Standard-Ablauf im laufenden Grow)
  if (grow_.started && !grow_.profi_mode && !isnan(ledPlanPct_)) {
    g["led_plan_pct"]   = roundf(ledPlanPct_ * 10.0f) / 10.0f;
    g["led_target_pct"] = roundf(ledTargetPct_ * 10.0f) / 10.0f;
  } else {
    g["led_plan_pct"] = nullptr; g["led_target_pct"] = nullptr;
  }
  if (grow_.flower_epoch > 0) {
    time_t nowFl = time(nullptr);
    uint32_t daysSinceFlower = (nowFl >= (time_t)grow_.flower_epoch) ? (uint32_t)((nowFl - grow_.flower_epoch) / 86400UL) : 0;
    g["legal_led_cap_active"] = (app_.legalMode && app_.plantType == 1
                                 && daysSinceFlower >= (uint32_t)lumina::cannabis::LEGAL_LED_CAP_DAY);
  } else {
    g["legal_led_cap_active"] = false;
  }

  // Plant config
  doc["plant_type"] = app_.plantType;
  doc["cannabis_type"] = app_.cannabisType;
  doc["legal_mode"] = app_.legalMode;
  doc["led_trim_pct"] = app_.ledTrimPct;

  // Drying block
  {
    JsonObject dry = doc["drying"].to<JsonObject>();
    const plant_ctrl::DryingConfig& dc = drying_cfg_;
    const uint16_t dryDay = dryingDay_();
    dry["active"] = drying_.active;
    dry["start_epoch"] = drying_.active ? drying_.start_epoch : 0;
    dry["day"] = dryDay;
    dry["target_days"] = dc.targetDays;
    dry["holding"] = drying_.active && dryDay > dc.targetDays;
    dry["rh_band"] = dc.rhBand;
    dry["rh_start"] = dc.rhStart;
    dry["rh_end"] = dc.rhEnd;
    dry["ready_erh"] = lumina::drying::READY_ERH;
    dry["overdry_erh"] = lumina::drying::OVERDRY_ERH;

    plant_ctrl::DryingStatus ds;
    if (ctrl_ && drying_.active) ds = ctrl_->getDryingStatus();
    dry["state"] = dryStateKey_(ds.state);
    dry["state_text"] = dryStateText_(ds.state);
    dry["rh_target"] = isnan(ds.rhTarget) ? NAN : (float)roundf(ds.rhTarget * 10.0f) / 10.0f;
    dry["lead_fan"] = ds.leadFan;
    dry["lead_pct"] = (float)roundf(ds.leadPct * 10.0f) / 10.0f;
    dry["circ_raw"] = (float)roundf(ds.circRaw);
    dry["fresh_remain_s"] = ds.freshRemainS;
    dry["check_active"] = ds.checkActive;
    dry["check_remain_s"] = ds.checkRemainS;
    dry["check_enabled"] = dc.checkEnabled;
    dry["check_hour"] = dc.checkHour;
    dry["warn_outside_humid"] = ds.warnOutsideHumid;
    dry["warn_temp_low"] = ds.warnTempLow;
    dry["warn_temp_high"] = ds.warnTempHigh;

    const float erh = drying_.last_erh;
    dry["erh"] = isnan(erh) ? NAN : (float)roundf(erh * 10.0f) / 10.0f;
    dry["erh_epoch"] = drying_.last_erh_epoch;
    dry["erh_aborted"] = drying_.last_erh_aborted;
    bool estimated = false;
    const char* stage = dryStageKey_(erh, drying_.last_erh_aborted, dryDay, dc.targetDays, estimated);
    dry["stage"] = stage;
    dry["stage_text"] = drying_.active ? dryStageText_(stage) : "-";
    dry["stage_estimated"] = estimated;
    dry["ready"] = drying_.active && dryErhReady_(erh, drying_.last_erh_aborted);
    dry["ready_epoch"] = drying_.ready_epoch;
  }

  // Notify (mask apikey)
  JsonObject ntf = doc["notify"].to<JsonObject>();
  ntf["enabled"] = notify_.enabled;
  ntf["phone"] = notify_.phone;
  ntf["apikey"] = notify_.apikey.length() ? "***" : "";

  // AP info (nur wenn AP aktiv)
  JsonObject ap = doc["ap"].to<JsonObject>();
  if (net_ && net_->apActive()) {
    ap["ssid"] = net_->apSSID();
    ap["ip"] = net_->apIP().toString();
  } else {
    ap["ssid"] = "";
    ap["ip"] = "";
  }

  doc["seed"] = app_.seed;
  doc["device_name"] = app_.name;
  doc["cabinet_height"] = app_.cabinetHeight;
  doc["pot_height_mm"] = app_.potHeight_mm;
  doc["substrate_offset_mm"] = app_.substrateOffset_mm;
  doc["pot_custom"] = app_.potCustom;
  doc["fw"] = FW_VERSION;
  doc["build"] = String(__DATE__) + String(" ") + String(__TIME__);
  doc["ts"] = (uint64_t)millis();

  // Interne Chip-Temperatur
  float chipTemp = temperatureRead();
  doc["esp_temp"] = isnan(chipTemp) ? 0.0f : (float)roundf(chipTemp * 10.0f) / 10.0f;

  // Update info for UI and HA
  JsonObject upd = doc["update"].to<JsonObject>();
  upd["has_update"] = latestKnownHasUpdate_;
  upd["latest"]     = latestKnownTag_;
  doc["upd_latest"]   = latestKnownTag_;
  doc["update_available"] = latestKnownHasUpdate_;

  // MQTT status
  JsonObject mqttObj = doc["mqtt"].to<JsonObject>();
  mqttObj["enabled"] = mqtt_cfg_.enabled;
  mqttObj["connected"] = mqtt_ ? mqtt_->isConnected() : false;

  // Silent block
  JsonObject sil = doc["silent"].to<JsonObject>();
  sil["enabled"] = silent_.enabled;
  sil["active"]  = ctrl_ ? ctrl_->isGlobalSilentActive() : false;
  sil["fanCirc"] = silent_.fanCirc;

  doc["global_fan_circ"] = app_.fanCirc;
  doc["fan3_lc_filter"]  = app_.lcFilterAddon;

  // Wasserstand: "present" erst, wenn der Schalter schon einmal OK gemeldet hat. Ohne
  // angeschlossenen Schalter zieht der Pullup den Eingang dauerhaft auf "zu niedrig".
  JsonObject wat = doc["water"].to<JsonObject>();
  const bool waterActive = app_.waterMonitor && app_.waterSeen && waterKnown_;
  wat["monitor"] = app_.waterMonitor;
  wat["present"] = app_.waterSeen;
  wat["low"]     = waterActive && waterLow_;
  doc["water_low"] = waterActive && waterLow_; // flach für Home Assistant
  doc["telemetry"] = telemetryOn_;

  String out; serializeJson(doc, out); return out;
}

String WebCtrl::makeInfoJson_() {
  JsonDocument doc;
  doc["seed"] = app_.seed;
  doc["device_name"] = app_.name;
  doc["cabinet_height"] = app_.cabinetHeight;
  JsonObject netw = doc["network"].to<JsonObject>();
  if (net_) {
    netw["ssid"] = net_->cfg().ssid;
    netw["pass"] = net_->cfg().pass.length() > 0 ? "********" : "";
    netw["hostname"] = net_->mdnsName();
    netw["use_static"] = net_->cfg().useStatic;
    JsonObject st = netw["static"].to<JsonObject>();
    st["ip"]   = net_->cfg().ip;
    st["mask"] = net_->cfg().mask;
    st["gw"]   = net_->cfg().gw;
    st["dns"]  = net_->cfg().dns;
  }
  JsonObject ntf = doc["notify"].to<JsonObject>();
  ntf["enabled"] = notify_.enabled;
  ntf["phone"] = notify_.phone;
  ntf["apikey"] = notify_.apikey; // Klartext, nur bei /api/info
  
  float chipTemp = temperatureRead();
  doc["esp_temp"] = isnan(chipTemp) ? 0.0f : (float)roundf(chipTemp * 10.0f) / 10.0f;

  addTofDataToJson_(doc);
  
  String out; serializeJson(doc, out); return out;
}

String WebCtrl::urlEncode_(const String& s) {
  String out; char hex[4];
  for (size_t i=0;i<s.length();++i){ char c=s[i];
    if ((c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='-'||c=='_'||c=='.'||c=='~') out+=c; else { snprintf(hex,sizeof(hex),"%%%02X",(unsigned char)c); out+=hex; }
  } return out;
}

bool WebCtrl::whatsappSend_(const String& phone, const String& apikey, const String& message) {
  if (!net_ || !net_->isConnected()) { Serial.println("[WA] not connected to WiFi"); return false; }
  String qs = String("phone=") + urlEncode_(phone) + "&text=" + urlEncode_(message) + "&apikey=" + urlEncode_(apikey);

  // Try HTTPS with insecure client (no CA)
  {
    WiFiClientSecure client; client.setInsecure();
    HTTPClient http;
    String url = String("https://api.callmebot.com/whatsapp.php?") + qs;
    if (http.begin(client, url)) {
      int code = http.GET();
      String body = http.getString();
      Serial.printf("[WA] HTTPS code=%d\n", code);
      if (body.length()) { Serial.print("[WA] HTTPS body: "); Serial.println(body); }
      http.end();
      if (code == 200) return true;
    } else {
      Serial.println("[WA] HTTPS begin() failed");
    }
  }

  // Fallback to HTTP (not secure)
  {
    WiFiClient client;
    HTTPClient http;
    String url = String("http://api.callmebot.com/whatsapp.php?") + qs;
    if (http.begin(client, url)) {
      int code = http.GET();
      String body = http.getString();
      Serial.printf("[WA] HTTP code=%d\n", code);
      if (body.length()) { Serial.print("[WA] HTTP body: "); Serial.println(body); }
      http.end();
      if (code == 200) return true;
    } else {
      Serial.println("[WA] HTTP begin() failed");
    }
  }
  return false;
}

// ========== Updater routes and helpers ==========

void WebCtrl::registerUpdateRoutes_() {
  // Minimal Update UI (dynamic)
  http_.on("/update", HTTP_GET, [this](AsyncWebServerRequest* req){
    sendFile_(req, "/update.html", "text/html; charset=utf-8");
  });
  // Settings page
  http_.on("/settings", HTTP_GET, [this](AsyncWebServerRequest* req){
    sendFile_(req, "/settings.html", "text/html; charset=utf-8");
  });
  http_.on("/info", HTTP_GET, [this](AsyncWebServerRequest* req){
    sendFile_(req, "/info.html", "text/html; charset=utf-8");
  });
  // Grow-Konfiguration (Pflanze, Topf, Licht & Phasen, Tür, Silent, Trocknung)
  http_.on("/grow", HTTP_GET, [this](AsyncWebServerRequest* req){
    if (!setup_flag::is_done()) { req->redirect("/setup"); return; }
    sendFile_(req, "/grow.html", "text/html; charset=utf-8");
  });

  // Update-Suche: POST startet sie im Hintergrund, GET liefert das letzte Ergebnis.
  // Die HTTPS-Abfrage darf nicht im Webserver-Task laufen (Watchdog).
  http_.on("/api/update/check", HTTP_POST, [this](AsyncWebServerRequest* req){
    if (!net_ || !net_->isConnected()) { req->send(400, "application/json", "{\"error\":\"wifi not connected\"}"); return; }
    if (updateJobRunning_) { req->send(409, "application/json", "{\"error\":\"update running\"}"); return; }
    if (!startUpdateCheck_()) { req->send(500, "application/json", "{\"error\":\"no memory\"}"); return; }
    req->send(202, "application/json", "{\"started\":true}");
  });
  http_.on("/api/update/check", HTTP_GET, [this](AsyncWebServerRequest* req){
    JsonDocument resp;
    resp["current"] = FW_VERSION;
    const bool running = updateCheckJobRunning_;
    resp["running"] = running;
    if (!running && checkOk_) {
      resp["latest"] = checkLatest_;
      resp["hasUpdate"] = isNewerThanFw_(checkLatest_);
      resp["changelog"] = checkChangelog_;
    } else {
      resp["latest"] = "";
      resp["hasUpdate"] = false;
    }
    String out; serializeJson(resp, out); req->send(200, "application/json", out);
  });

  // Remote run (GitHub latest preferred, manifest fallback)
  http_.on("/api/update/remote", HTTP_POST, [this](AsyncWebServerRequest* req){
    if (updateJobRunning_) { req->send(409, "application/json", "{\"error\":\"update running\"}"); return; }
    if (!net_ || !net_->isConnected()) { req->send(400, "application/json", "{\"error\":\"wifi not connected\"}"); return; }
    startRemoteUpdateJob_();
    req->send(202, "application/json", "{\"started\":true}");
  });

  // Manual upload (.tar). uploadReq_ merkt sich, welcher Anfrage der laufende Upload gehört:
  // ein zweiter Upload wird abgewiesen, ein abgebrochener gibt den Update-Status wieder frei.
  http_.on("/api/update/upload", HTTP_POST,
    [this](AsyncWebServerRequest* req){
      if (uploadReq_ != req) {
        // Fremder Job läuft oder Anfrage ohne Datei
        if (updateJobRunning_) req->send(409, "application/json", "{\"error\":\"update running\"}");
        else                   req->send(400, "application/json", "{\"error\":\"no file\"}");
        return;
      }
      bool fwUpd=false; int filesUpd=0; String err = uploadErr_;
      if (!err.length()) handlePackageUploadEnd_(fwUpd, filesUpd, err);
      if (err.length()) {
        abortUpload_(err);
        JsonDocument resp; resp["ok"]=false; resp["error"]=err; String out; serializeJson(resp,out); req->send(500,"application/json",out); return;
      }
      uploadReq_ = nullptr;
      // Upload-Phase beenden und Apply-Job atomar starten (kein Fenster mit running=false)
      startApplyUploadedJob_();
      req->send(202, "application/json", "{\"started\":true}");
    },
    [this](AsyncWebServerRequest* req, String filename, size_t index, uint8_t* data, size_t len, bool final){
      if (index == 0 && uploadReq_ == nullptr && !updateJobRunning_) {
        uploadReq_ = req;
        uploadErr_ = "";
        updateJobRunning_ = true;
        updateOk_ = false; updateFwUpdated_ = false; updateFilesUpdated_ = 0; updateErr_ = "";
        updatePhase_ = "uploading";
        updateMsg_ = "upload tar";
        // Try to get total content length (may be -1)
        int32_t cl = (int32_t)req->contentLength();
        updateDLTotal_ = cl > 0 ? cl : -1;
        updateDLSoFar_ = 0;
        req->onDisconnect([this, req]() {
          if (uploadReq_ == req) abortUpload_("upload aborted");
        });
        if (!handlePackageUploadBegin_()) uploadErr_ = "open failed";
      }
      if (uploadReq_ != req) return; // abgewiesener Upload: Daten verwerfen
      if (len && !uploadErr_.length()) {
        if (!handlePackageUploadWrite_(data, len)) uploadErr_ = "insufficient FS space for TAR";
        updateDLSoFar_ += (int32_t)len;
        updateMsg_ = String("upload ") + String(updateDLSoFar_) +
                     (updateDLTotal_ > 0 ? String("/") + String(updateDLTotal_) : String(" bytes"));
      }
    }
  );

  // Progress polling
  http_.on("/api/update/progress", HTTP_GET, [this](AsyncWebServerRequest* req){
    String out = updateProgressJson_(); req->send(200, "application/json", out);
  });

  // Update config endpoints (manifest and/or GitHub latest)
  http_.on("/api/update/config", HTTP_GET, [this](AsyncWebServerRequest* req){
    String man, owner, repo, asset; loadUpdateCfg_(man, owner, repo, asset);
    JsonDocument resp; resp["manifest_url"] = man; resp["gh_owner"] = owner; resp["gh_repo"] = repo; resp["gh_asset"] = asset; String out; serializeJson(resp, out); req->send(200, "application/json", out);
  });
  http_.on("/api/update/config", HTTP_POST, [](AsyncWebServerRequest*){}, NULL,
           [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t, size_t){
             JsonDocument doc; if (deserializeJson(doc, data, len)) { req->send(400, "application/json", "{\"error\":\"bad json\"}"); return; }
             String man = doc["manifest_url"].isNull()? String("") : String((const char*)doc["manifest_url"]);
             String owner = doc["gh_owner"].isNull()? String("") : String((const char*)doc["gh_owner"]);
             String repo  = doc["gh_repo"].isNull()?  String("") : String((const char*)doc["gh_repo"]);
             String asset = doc["gh_asset"].isNull()? String("") : String((const char*)doc["gh_asset"]);
             bool ok = saveUpdateCfg_(man, owner, repo, asset);
             req->send(ok?200:500, "application/json", ok?"{\"ok\":true}":"{\"ok\":false}");
           });
}

void WebCtrl::startRemoteUpdateJob_() {
  if (updateJobRunning_) return;
  updateJobRunning_ = true; updatePhase_ = "checking"; updateMsg_ = "GitHub latest"; updateOk_ = false; updateFwUpdated_ = false; updateFilesUpdated_ = 0; updateErr_ = "";
  updateDLTotal_ = -1; updateDLSoFar_ = 0; updateApplyTotal_ = -1; updateApplySoFar_ = 0;
  // Spawn on Core 0 with moderate stack
  xTaskCreatePinnedToCore(&WebCtrl::updateTaskTrampoline_, "upd_remote", 12288, this, 1, nullptr, 0);
}

void WebCtrl::startApplyUploadedJob_() {
  // Erlaubt Übergang aus "uploading"-Phase heraus; andere laufende Jobs wurden vorher abgelehnt
  updateJobRunning_ = true; updatePhase_ = "applying"; updateMsg_ = "apply uploaded"; updateOk_ = false; updateFwUpdated_ = false; updateFilesUpdated_ = 0; updateErr_ = "";
  updateDLTotal_ = -1; updateDLSoFar_ = 0; updateApplyTotal_ = -1; updateApplySoFar_ = 0;
  xTaskCreatePinnedToCore(&WebCtrl::updateTaskTrampoline_, "upd_apply", 12288, this, 1, nullptr, 0);
}

void WebCtrl::tofCalibTaskTrampoline_(void* arg) {
  static_cast<WebCtrl*>(arg)->tofCalibTaskRun_();
  vTaskDelete(nullptr);
}

void WebCtrl::wifiConnectTask_(void* arg) {
  auto* a = static_cast<WifiConnectArgs*>(arg);
  vTaskDelay(pdMS_TO_TICKS(500)); // Antwort an den Browser noch über die alte Verbindung senden
  a->net->reconnectSTA();
  a->self->wifiConnectRunning_ = false;
  delete a;
  vTaskDelete(nullptr);
}

// ── Messfahrt: Auswertung und Langzeit-Log ──────────────────────────────────

static tof_fit::Fit scanFit_(const plant_ctrl::PlantCtrl& c) {
  float meas[lumina::calib::SCAN_MAX_POINTS], real[lumina::calib::SCAN_MAX_POINTS];
  const int n = c.scanCount();
  for (int i = 0; i < n; i++) { const auto p = c.scanPoint(i); meas[i] = p.measMm; real[i] = p.trueMm; }
  return tof_fit::compute(meas, real, n);
}

// Hauptschleife: jede beendete Messfahrt einmal ins Log schreiben
void WebCtrl::scanTickWeb_() {
  if (!ctrl_ || ctrl_->scanRun() == scanSeenRun_) return;
  scanLogFailed_ = ctrl_->scanCount() > 0 && !writeScanLog_();
  scanSeenRun_ = ctrl_->scanRun(); // gibt das Ergebnis für den Webserver frei
}

bool WebCtrl::writeScanLog_() {
  if (growLogFileSize_(SCAN_LOG_PATH) >= scanLogMax_() || growLogFsFree_() < GROW_LOG_MIN_FREE) {
    Serial.println(F("[KALIB] Log voll oder Speicher knapp - Messfahrt nicht gespeichert"));
    return false;
  }
  char dt[24] = "--.--.----;--:--";
  uint16_t growDay = 0;
  const time_t nowT = time(nullptr);
  if (nowT >= 1700000000) {
    struct tm tmL; localtime_r(&nowT, &tmL);
    strftime(dt, sizeof(dt), "%d.%m.%Y;%H:%M", &tmL);
    if (grow_.started && grow_.start_epoch && nowT >= (time_t)grow_.start_epoch)
      growDay = (uint16_t)((nowT - grow_.start_epoch) / 86400UL + 1);
  }
  scanLogNo_++;
  Preferences prefs;
  if (prefs.begin(NVS_TOF, false)) { prefs.putUInt("scan_no", scanLogNo_); prefs.end(); }

  const tof_fit::Fit fit = scanFit_(*ctrl_);
  const bool hasFit = fit.state == tof_fit::FIT_OK;
  const char* res = ctrl_->scanState() != plant_ctrl::ScanState::Done ? "abgebrochen"
                  : hasFit ? "ok" : (fit.state == tof_fit::FIT_TOO_FEW ? "zu_wenig_punkte" : "unplausibel");
  String seed = app_.seed;
  seed.replace(";", ","); seed.replace("\n", " "); seed.replace("\r", " ");
  auto num = [](float v, int dec) { String s(v, (unsigned)dec); s.replace('.', ','); return s; };

  const String head = String(dt) + ";" + String(scanLogNo_) + ";" + res + ";" + String(growDay) + ";" + phaseText_(growDay) + ";" +
                      seed + ";" + String(scanHeightMm_) + ";" + String(app_.potHeight_mm) + ";" + String(app_.substrateOffset_mm) + ";" +
                      String(app_.cabinetHeight) + ";" + num(ctrl_->currentLedPercentEffective(), 0) + ";";
  const String tail = ";" + (hasFit ? num(fit.nearMm, 0) : String("")) + ";" + (hasFit ? num(fit.farMm, 0) : String("")) + ";" +
                      (hasFit ? num(fit.rmsMm, 1) : String("")) + ";" + String(tof_cfg_.corr_near_mm) + ";" +
                      String(tof_cfg_.corr_far_mm) + ";" + String(tof_cfg_.offset_mm);

  const bool exists = LittleFS.exists(SCAN_LOG_PATH);
  File f = LittleFS.open(SCAN_LOG_PATH, exists ? "a" : "w");
  if (!f) return false;
  if (!exists) { f.print("\xEF\xBB\xBF"); f.println(SCAN_LOG_HEADER); } // BOM für Excel
  bool ok = true;
  const float led = (float)lumina::plant::TOF_LED_OFFSET_MM; // Abstände ab LED-Fläche
  for (int i = 0; i < ctrl_->scanCount(); i++) {
    const auto p = ctrl_->scanPoint(i);
    const String line = head + num(p.posMm, 1) + ";" + num(p.trueMm + led, 1) + ";" + num(p.measMm + led, 1) + ";" + num(p.trueMm - p.measMm, 1) + ";" +
                        num(p.spreadMm, 1) + ";" + num(p.signal, 2) + ";" + String(p.status) + ";" + String(p.samples) + tail;
    ok = f.println(line) >= line.length() && ok;
  }
  f.close();
  return ok;
}

String WebCtrl::makeScanJson_() {
  using plant_ctrl::ScanState;
  JsonDocument doc;
  const ScanState st = ctrl_->scanState();
  const bool finished = (st == ScanState::Done || st == ScanState::Failed) && !ctrl_->isScanning();
  doc["state"] = ctrl_->isScanning() || (finished && ctrl_->scanRun() != scanSeenRun_) ? "running"
               : st == ScanState::Done ? "done" : st == ScanState::Failed ? "failed" : "idle";
  if (st == ScanState::Failed) doc["reason"] = scanErrorKey_(ctrl_->scanError());
  doc["height_mm"] = scanHeightMm_;
  doc["total"]     = ctrl_->scanTotal();
  const int n = ctrl_->scanCount();
  JsonArray pts = doc["points"].to<JsonArray>();
  for (int i = 0; i < n; i++) {
    const auto p = ctrl_->scanPoint(i);
    JsonArray a = pts.add<JsonArray>(); // [echt, gemessen, Streuung], Abstände ab LED-Fläche
    a.add(roundf(p.trueMm * 10.0f) / 10.0f + lumina::plant::TOF_LED_OFFSET_MM); a.add(p.measMm + lumina::plant::TOF_LED_OFFSET_MM); a.add(roundf(p.spreadMm * 10.0f) / 10.0f);
  }
  if (finished && st == ScanState::Done) {
    const tof_fit::Fit fit = scanFit_(*ctrl_);
    doc["fit"]    = fit.state == tof_fit::FIT_OK ? "ok" : fit.state == tof_fit::FIT_TOO_FEW ? "few" : "implausible";
    doc["near"]   = (int)fit.nearMm;
    doc["far"]    = (int)fit.farMm;
    doc["rms"]    = roundf(fit.rmsMm * 10.0f) / 10.0f;
  }
  doc["log_failed"] = scanLogFailed_;
  String out; serializeJson(doc, out);
  return out;
}

void WebCtrl::tofCalibTaskRun_() {
  int measured = -1;
  int16_t prevOff   = tof_->getOffsetMm();
  tof_->setOffsetMm(0);
  tof_->setCorrection(0.0f, 0.0f); // das Werkzeug ist ein ebenes Ziel ohne Blattwerk-Fehler
  tof_->reinit();
  vTaskDelay(pdMS_TO_TICKS(150));
  for (int attempt = 0; attempt < 5 && measured < 0; ++attempt) {
    measured = tof_->readAvgMm(lumina::calib::TOF_CAL_SAMPLES);
    if (measured < 0) {
      vTaskDelay(pdMS_TO_TICKS(200));
      tof_->reinit();
      vTaskDelay(pdMS_TO_TICKS(200));
    }
  }
  if (measured >= 0) {
    int off = measured - lumina::calib::TOF_CAL_TARGET_MM;
    tof_->setOffsetMm((int16_t)off);
    tof_->setCorrection(tof_cfg_.corr_near_mm, tof_cfg_.corr_far_mm);
    tof_cfg_.offset_mm = (int16_t)off;
    bool saved = saveTofCfg(tof_cfg_);
    if (saved) Serial.printf("[WEB] ToF Offset kalibriert und in NVS gespeichert: %d mm\n", off);
    tofCalibMeasured_ = measured;
    tofCalibOffset_ = off;
    tofCalibState_ = saved ? TofCalibState::done : TofCalibState::error;
  } else {
    tof_->setOffsetMm(prevOff);
    tof_->setCorrection(tof_cfg_.corr_near_mm, tof_cfg_.corr_far_mm);
    tofCalibMeasured_ = -1;
    tofCalibState_ = TofCalibState::error;
  }
}

void WebCtrl::updateTaskTrampoline_(void* arg) {
  WebCtrl* self = static_cast<WebCtrl*>(arg);
  // Determine mode from phase
  String local = self->pkgTempPath_;
  bool remote = (self->updatePhase_.str() == "checking");
  self->updateTaskRun_(remote, local);
  vTaskDelete(nullptr);
}

void WebCtrl::updateTaskRun_(bool useRemote, const String& localTarPath) {
  // Die Regelung läuft während des Updates weiter; erst der Neustart unterbricht sie kurz.
  auto failJob = [this](const String& e) {
    updatePhase_ = "error"; updateErr_ = e; updateMsg_ = e; updateOk_ = false;
    updateJobRunning_ = false;
  };
  // Resolve TAR URL if remote
  if (useRemote) {
    updatePhase_ = "checking"; updateMsg_ = "resolve latest";
    String tarUrl, latestTag, changelog;
    if (!ghLatestTarUrl_(tarUrl, latestTag, changelog)) {
      // Fallback to manifest
      String manUrl = manifestUrl_();
      if (!manUrl.length()) { failJob("manifest url not set"); return; }
      WiFiClientSecure client; client.setInsecure(); HTTPClient http;
      if (!http.begin(client, manUrl)) { failJob("manifest begin failed"); return; }
      int code = http.GET();
      if (code == 200) {
        JsonDocument man; if (!deserializeJson(man, http.getStream())) { tarUrl = String((const char*)man["tar_url"]); }
      }
      http.end();
      if (!tarUrl.length()) { failJob("no tar_url"); return; }
    }
    updatePhase_ = "downloading"; updateMsg_ = "download tar";
    if (!downloadToFile_(tarUrl, pkgTempPath_.c_str())) { const String e = updateErr_.str(); failJob(e.length() ? e : String("download failed")); return; }
  }
  // Apply local tar
  updatePhase_ = "applying"; updateMsg_ = "apply tar";
  bool fwUpd=false; int filesUpd=0; String err;
  bool ok = applyPackageFromFile_(pkgTempPath_.c_str(), fwUpd, filesUpd, err);
  if (ok) { LittleFS.remove(pkgTempPath_.c_str()); }
  updateOk_ = ok; updateFwUpdated_ = fwUpd; updateFilesUpdated_ = filesUpd; updateErr_ = ok? String("") : err;
  updatePhase_ = ok ? "done" : "error";
  updateJobRunning_ = false;
  if (ok && fwUpd) { rebootAt_ = millis() + 1000; }
}

void WebCtrl::updateCheckTaskTrampoline_(void* arg) {
  WebCtrl* self = static_cast<WebCtrl*>(arg);
  self->updateCheckTaskRun_();
  vTaskDelete(nullptr);
}

void WebCtrl::updateCheckTaskRun_() {
  // Perform a lightweight "latest" check (GitHub preferred, manifest fallback), update cached fields
  String latestTag, url, changelog;
  bool ok = ghLatestTarUrl_(url, latestTag, changelog);
  if (!ok) {
    // Fallback: manifest
    String manUrl = manifestUrl_();
    if (manUrl.length()) {
      WiFiClientSecure client; client.setInsecure();
      HTTPClient http; if (http.begin(client, manUrl)) { int code = http.GET(); if (code==200) {
            JsonDocument man; if (!deserializeJson(man, http.getStream())) { latestTag = String((const char*)man["version"]); ok = latestTag.length()>0; }
          } http.end(); }
    }
  }
  checkOk_ = ok;
  if (ok) {
    checkLatest_ = latestTag;
    checkChangelog_ = changelog;
    latestKnownHasUpdate_ = isNewerThanFw_(latestTag);
    latestKnownTag_ = latestKnownHasUpdate_ ? latestTag : String(FW_VERSION);
    Serial.printf("[WEB] Update check: Latest=%s, HasUpdate=%s\n", latestTag.c_str(), latestKnownHasUpdate_?"YES":"NO");
  } else {
    Serial.println("[WEB] Update check FAILED (Network or GitHub API issue)");
  }
  updateCheckJobRunning_ = false;
}

String WebCtrl::updateProgressJson_() {
  JsonDocument doc;
  doc["running"] = updateJobRunning_;
  doc["phase"] = updatePhase_.str();
  doc["msg"] = updateMsg_.str();
  doc["ok"] = updateOk_;
  doc["fwUpdated"] = updateFwUpdated_;
  doc["filesUpdated"] = updateFilesUpdated_;
  doc["error"] = updateErr_.str();
  JsonObject dl = doc["download"].to<JsonObject>();
  dl["total"] = updateDLTotal_;
  dl["sofar"] = updateDLSoFar_;
  dl["pct"] = (updateDLTotal_>0 && updateDLSoFar_>=0) ? (int)((100LL*updateDLSoFar_)/updateDLTotal_) : -1;
  JsonObject ap = doc["apply"].to<JsonObject>();
  ap["total"] = updateApplyTotal_;
  ap["sofar"] = updateApplySoFar_;
  ap["pct"] = (updateApplyTotal_>0 && updateApplySoFar_>=0) ? (int)((100LL*updateApplySoFar_)/updateApplyTotal_) : -1;
  String out; serializeJson(doc, out); return out;
}

bool WebCtrl::handlePackageUploadBegin_() {
  if (uploadFile_) uploadFile_.close();
  LittleFS.remove(pkgTempPath_.c_str());
  uploadFile_ = LittleFS.open(pkgTempPath_.c_str(), FILE_WRITE);
  return (bool)uploadFile_;
}

// Upload verwerfen und den Update-Status freigeben, sonst blockiert er alle weiteren Updates (409)
void WebCtrl::abortUpload_(const String& err) {
  uploadReq_ = nullptr;
  if (uploadFile_) uploadFile_.close();
  LittleFS.remove(pkgTempPath_.c_str());
  updatePhase_ = "error"; updateErr_ = err; updateMsg_ = err; updateOk_ = false;
  updateJobRunning_ = false;
  Serial.printf("[UPDATE] Upload verworfen: %s\n", err.c_str());
}

bool WebCtrl::handlePackageUploadWrite_(const uint8_t* data, size_t len) {
  if (!uploadFile_) return false;
  return uploadFile_.write(data, len) == len;
}

bool WebCtrl::downloadToFile_(const String& url, const char* path) {
  WiFiClientSecure client; client.setInsecure();
  HTTPClient http;
  String current = url;
  // Verfolge bis zu 5 Redirect-Hops (GitHub nutzt meist 2)
  for (int hop = 0; hop < 5; ++hop) {
    if (!http.begin(client, current)) { updateErr_ = "http begin failed"; return false; }
    
    // API-Asset-URLs (z.B. aus einem Manifest) liefern nur mit diesem Header die Datei statt JSON
    if (current.indexOf("api.github.com") >= 0) http.addHeader("Accept", "application/octet-stream");
    http.setUserAgent("LuminaGrowX");
    int code = http.GET();
    // Redirects (301/302/303/307/308)
    if ((code >= 300 && code < 400)) {
      String loc = http.getLocation();
      http.end();
      if (!loc.length()) { updateErr_ = "redirect without location"; return false; }
      current = loc;
      continue; // nächsten Hop versuchen
    }
    if (code != 200) { updateErr_ = String("http code ")+String(code); http.end(); return false; }

    // Stream in Datei schreiben
    File f = LittleFS.open(path, FILE_WRITE);
    if (!f) { updateErr_ = "open temp failed"; http.end(); return false; }
    WiFiClient* stream = http.getStreamPtr();
    uint8_t buf[2048];
    int total = 0;
    int32_t remaining = http.getSize(); // -1 wenn unbekannt
    if (remaining > 0) {
      size_t total = LittleFS.totalBytes();
      size_t used = LittleFS.usedBytes();
      size_t freeB = (total > used) ? (total - used) : 0;
      // etwas Reserve (64KB) einplanen
      if ((size_t)remaining + 65536UL > freeB) {
        http.end();
        updatePhase_ = "error";
        updateErr_ = "insufficient FS space for TAR";
        return false;
      }
    }
    updateDLTotal_ = remaining;
    updateDLSoFar_ = 0;
    unsigned long lastRead = millis();
    for (;;) {
      size_t avail = stream->available();
      if (avail == 0) {
        if (!http.connected()) break;
        if (remaining == 0) break;
        if (millis() - lastRead > 15000) break; // Timeout 15s ohne Daten
        vTaskDelay(1);
        continue;
      }
      size_t nToRead = avail > sizeof(buf) ? sizeof(buf) : avail;
      int n = stream->readBytes((char*)buf, nToRead);
      if (n <= 0) break;
      lastRead = millis();
      if (f.write(buf, n) != (size_t)n) { updateErr_ = "fs write failed"; f.close(); http.end(); return false; }
      total += n;
      updateDLSoFar_ += n;
      if (updateDLTotal_ > 0) {
        int pct = (int)((100LL * updateDLSoFar_) / updateDLTotal_);
        updateMsg_ = String("download ") + String(updateDLSoFar_) + "/" + String(updateDLTotal_) + String(" (") + String(pct) + String("%)");
      } else {
        updateMsg_ = String("download ") + String(updateDLSoFar_) + String(" bytes");
      }
      if (remaining > 0) { remaining -= n; if (remaining <= 0) break; }
    }
    f.close();
    http.end();
    if (total > 0) { updateMsg_ = String("download complete ") + String(total) + String(" bytes"); }
    return total > 0;
  }
  return false;
}

bool WebCtrl::parseOctal_(const char* str, size_t n, uint32_t& out) {
  uint32_t v = 0; bool any=false; for (size_t i=0;i<n;i++){ char c=str[i]; if (c=='\0'||c==' ') break; if (c<'0'||c>'7') continue; any=true; v=(v<<3)+(uint32_t)(c-'0'); }
  out=v; return any;
}

bool WebCtrl::ensureDir_(const String& path) {
  int slash = 1; while (true) { slash = path.indexOf('/', slash); if (slash < 0) break; String dir = path.substring(0, slash); if (dir.length() > 0) LittleFS.mkdir(dir); slash++; }
  return true;
}

bool WebCtrl::isSafeAssetPath_(const String& name) {
  if (!name.length()) return false; if (name[0]=='/') return false; if (name.indexOf("..")>=0) return false; if (name.startsWith("cfg/")) return false; return true;
}

bool WebCtrl::handlePackageUploadEnd_(bool& fwUpdated, int& filesUpdated, String& err) {
  // Datei schließen bevor der Apply-Job sie öffnet
  if (uploadFile_) uploadFile_.close();
  fwUpdated=false; filesUpdated=0; err="";
  if (!LittleFS.exists(pkgTempPath_.c_str())) { err="temp not found"; return false; }
  return true;
}

bool WebCtrl::applyPackageFromFile_(const char* tarPath, bool& fwUpdated, int& filesUpdated, String& err) {
  fwUpdated=false; filesUpdated=0; err="";
  File f = LittleFS.open(tarPath, FILE_READ); if (!f) { err="open failed"; return false; }
  const size_t BLK=512; uint8_t hdr[BLK];
  
  // Reset Apply-Progress to file size for smooth bar
  updateApplyTotal_ = (int32_t)f.size();
  updateApplySoFar_ = 0;
  
  updateMsg_ = "apply tar";
  while (true) {
    size_t r = f.read(hdr, BLK); if (r == 0) break; if (r != BLK) { err="bad tar header"; f.close(); return false; }
    updateApplySoFar_ += (int32_t)r;
    
    bool allZero=true; for (size_t i=0;i<BLK;i++){ if (hdr[i]!=0){ allZero=false; break; } } if (allZero) break;
    char nameC[101]; memcpy(nameC, hdr+0, 100); nameC[100]='\0'; String name=String(nameC);
    uint32_t size=0; if (!parseOctal_((const char*)(hdr+124), 12, size)) size=0; char typeflag=(char)hdr[156]; if (typeflag=='\0') typeflag='0';
    uint32_t toRead=size; uint32_t pad=(BLK-(size%BLK))%BLK;
    
    if (typeflag=='0') {
      if (name=="firmware.bin") {
        if (size==0) { err="empty firmware"; f.close(); return false; }
        updateMsg_ = "apply firmware";
        Serial.printf("[UPDATE] Applying firmware (%u bytes)...\n", (unsigned)size);
        if (!Update.begin((size_t)size, U_FLASH)) { err=String("Update.begin ")+Update.errorString(); f.close(); return false; }
        const size_t CH=2048; uint8_t buf[CH]; uint32_t left=toRead;
        while (left>0) { 
          size_t n = left>CH?CH:left; 
          int nr=f.read(buf,n); 
          if (nr<=0){ Update.abort(); err="firmware read"; f.close(); return false; } 
          size_t nw=Update.write(buf,nr); 
          if (nw!=(size_t)nr){ Update.abort(); err=String("Update.write ")+Update.errorString(); f.close(); return false; } 
          left-=nr; 
          updateApplySoFar_ += nr; 
          if (left % 32768 == 0) yield(); 
        }
        if (!Update.end()) {
          err=String("Update.end ")+Update.errorString(); 
          Serial.printf("[UPDATE] Firmware error: %s\n", err.c_str());
          f.close(); return false; 
        }
        Serial.println(F("[UPDATE] Firmware update SUCCESS"));
        fwUpdated=true; 
        if (pad) { f.seek(pad, SeekCur); updateApplySoFar_ += pad; }
      } else if (name.startsWith("www/") && isSafeAssetPath_(name.substring(4))) {
        String rel=name.substring(4); String dest=String("/")+rel; String tmp=String("/.u_tmp_")+rel; ensureDir_(dest); int lastSlash=tmp.lastIndexOf('/'); if (lastSlash>0) { LittleFS.mkdir(tmp.substring(0,lastSlash)); }
        File wf=LittleFS.open(tmp, FILE_WRITE); if (!wf) { err=String("open fail ")+tmp; f.close(); return false; }
        const size_t CH=2048; uint8_t buf[CH]; uint32_t left=toRead;
        updateMsg_ = String("apply ")+rel;
        while (left>0) { 
            size_t n=left>CH?CH:left; 
            int nr=f.read(buf,n); 
            if (nr<=0){ wf.close(); LittleFS.remove(tmp); err="asset read"; f.close(); return false; } 
            if (wf.write(buf,nr)!=(size_t)nr){ wf.close(); LittleFS.remove(tmp); err="asset write"; f.close(); return false; } 
            left-=nr; 
            updateApplySoFar_ += nr; 
            yield(); 
        }
        wf.close(); LittleFS.remove(dest); ensureDir_(dest); if (!LittleFS.rename(tmp, dest)) { File rf=LittleFS.open(tmp, FILE_READ); File df=LittleFS.open(dest, FILE_WRITE); if (rf && df){ uint8_t b[1024]; int n; while ((n=rf.read(b,sizeof(b)))>0){ if (df.write(b,n)!=(size_t)n){ break; } } } if (rf) rf.close(); if (df) df.close(); LittleFS.remove(tmp); }
        // Gegenstück entfernen: neben "x.gz" darf kein veraltetes "x" liegen (würde
        // bevorzugt ausgeliefert) und neben neuem "x" kein veraltetes "x.gz".
        {
          String twin = dest.endsWith(".gz") ? dest.substring(0, dest.length() - 3) : dest + ".gz";
          if (LittleFS.exists(twin)) LittleFS.remove(twin);
        }
        filesUpdated++; if (pad) { f.seek(pad, SeekCur); updateApplySoFar_ += pad; }
      } else {
        if (toRead) { f.seek(toRead, SeekCur); updateApplySoFar_ += toRead; }
        if (pad) { f.seek(pad, SeekCur); updateApplySoFar_ += pad; }
      }
    } else {
      if (toRead) { f.seek(toRead, SeekCur); updateApplySoFar_ += toRead; }
      if (pad) { f.seek(pad, SeekCur); updateApplySoFar_ += pad; }
    }
  }
  f.close(); return true;
}

bool WebCtrl::loadUpdateCfg_(String& manifestUrl, String& ghOwner, String& ghRepo, String& ghAsset) {
  Preferences prefs;
  if (!prefs.begin(NVS_UPDATE, true)) return false;
  manifestUrl = prefs.isKey("man_url") ? prefs.getString("man_url") : "";
  ghOwner = prefs.isKey("gh_owner") ? prefs.getString("gh_owner") : "";
  ghRepo = prefs.isKey("gh_repo") ? prefs.getString("gh_repo") : "";
  ghAsset = prefs.isKey("gh_asset") ? prefs.getString("gh_asset") : "";
  prefs.end();
  return (manifestUrl.length() + ghOwner.length() + ghRepo.length() + ghAsset.length()) > 0;
}

bool WebCtrl::saveUpdateCfg_(const String& manifestUrl, const String& ghOwner, const String& ghRepo, const String& ghAsset) {
  Preferences prefs;
  if (!prefs.begin(NVS_UPDATE, false)) return false;
  prefs.putString("man_url", manifestUrl);
  prefs.putString("gh_owner", ghOwner);
  prefs.putString("gh_repo", ghRepo);
  prefs.putString("gh_asset", ghAsset);
  prefs.end();
  return true;
}

String WebCtrl::manifestUrl_() {
  String u, o, r, a;
  if (strlen(UPDATE_MANIFEST_URL) > 0) return String(UPDATE_MANIFEST_URL);
  if (loadUpdateCfg_(u, o, r, a)) return u; return String("");
}

bool WebCtrl::ghLatestTarUrl_(String& outUrl, String& outLatestTag, String& outChangelog) {
  outUrl = ""; outLatestTag = ""; outChangelog = "";
  // Wenn eine Manifest-URL fest definiert ist, bevorzugen wir diese nicht; GH hat Vorrang, falls Owner/Repo/Asset vorhanden.
  String man, owner, repo, asset;
  loadUpdateCfg_(man, owner, repo, asset);
  if (!owner.length() && strlen(GH_OWNER) > 0) owner = GH_OWNER;
  if (!repo.length()  && strlen(GH_REPO)  > 0) repo  = GH_REPO;
  if (!asset.length() && strlen(GH_ASSET) > 0) asset = GH_ASSET;
  if (!(owner.length() && repo.length() && asset.length())) return false;
  WiFiClientSecure client; client.setInsecure();
  HTTPClient http;
  String api = String("https://api.github.com/repos/") + owner + "/" + repo + "/releases/latest";
  if (!http.begin(client, api)) return false;
  // Ohne Anmeldung erlaubt GitHub 60 API-Abfragen pro Stunde und IP (Prüfung läuft alle 6 h)
  http.setUserAgent("LuminaGrowX");
  int code = http.GET();
  if (code == 200) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, http.getStream());
    if (!err) {
      outLatestTag = String((const char*)doc["tag_name"]);
      outChangelog = String((const char*)doc["body"]);
      
      // Suche das Asset in der Liste
      JsonArray assets = doc["assets"].as<JsonArray>();
      for (JsonVariant v : assets) {
        String name = String((const char*)v["name"]);
        if (name == asset) {
          outUrl = String((const char*)v["browser_download_url"]); // direkter Download, zählt nicht zum API-Limit
          break;
        }
      }

      // Fallback auf die statische URL, falls Asset nicht gefunden wurde
      if (outUrl.length() == 0) {
        outUrl = String("https://github.com/") + owner + "/" + repo + "/releases/latest/download/" + asset;
      }
    }
  }
  http.end();
  return outUrl.length() > 0;
}




String WebCtrl::fsInfoJson_() {
  JsonDocument doc;
  bool mounted = LittleFS.begin(false, "/littlefs", 10, "littlefs"); // mount using known label
  doc["mounted"] = mounted;
  size_t total = 0, used = 0;
  if (mounted) { total = LittleFS.totalBytes(); used = LittleFS.usedBytes(); }
  doc["total"] = (uint32_t)total;
  doc["used"] = (uint32_t)used;
  doc["free"] = (uint32_t)((total>used)?(total-used):0);
  // important files
  JsonObject files = doc["files"].to<JsonObject>();
  const char* keys[] = { "/index.html", "/grow.html", "/settings.html", "/info.html", "/update.html", "/setup.html", "/app.css", "/app.js" };
  for (size_t i=0;i<sizeof(keys)/sizeof(keys[0]);++i)
    files[keys[i]] = LittleFS.exists(keys[i]) || LittleFS.exists(String(keys[i]) + ".gz");
  String out; serializeJson(doc, out); return out;
}

String WebCtrl::fsListJson_(const char* path) {
  JsonDocument doc;
  JsonArray arr = doc["entries"].to<JsonArray>();
  bool mounted = LittleFS.begin(false, "/littlefs", 10, "littlefs");
  doc["mounted"] = mounted;
  doc["path"] = path;
  if (!mounted) { String out; serializeJson(doc, out); return out; }
  File dir = LittleFS.open(path);
  if (!dir || !dir.isDirectory()) { String out; serializeJson(doc, out); return out; }
  File f;
  while ((f = dir.openNextFile())) {
    JsonObject e = arr.add<JsonObject>();
    e["name"] = f.name();
    e["size"] = (uint32_t)f.size();
    e["isdir"] = f.isDirectory();
    f.close();
  }
  String out; serializeJson(doc, out); return out;
}

bool WebCtrl::fileExists_(const char* path) {
  bool mounted = LittleFS.begin(false, "/littlefs", 10, "littlefs");
  if (!mounted) { Serial.println(F("[FS] not mounted in fileExists_")); return false; }
  return LittleFS.exists(path);
}

void WebCtrl::checkStepperCalibration_() {
    if (step_ && step_->checkNewCalibration()) {
        stepper_cfg_.max_travel_mm = step_->getMaxTravelMm();
        saveStepperCfg(stepper_cfg_);
        Serial.printf("[WEB] Saved new stepper calibration: %.2f mm\n", stepper_cfg_.max_travel_mm);
    }
}

// ── GROW-DATEN CSV-LOG ───────────────────────────────────────────────────────

void WebCtrl::initGrowLog_() {
  // Halbfertige Kopie eines abgebrochenen Trims (ältere Firmware) belegt sonst dauerhaft Platz
  if (LittleFS.exists(GROW_LOG_TMP)) {
    LittleFS.remove(GROW_LOG_TMP);
    Serial.println(F("[LOG] Verwaiste grow_data.tmp entfernt"));
  }
  // Übergroßes Log aus älterer Firmware wird zum vorherigen Segment
  if (growLogFileSize_(GROW_LOG_PATH) >= growLogSegMax_()) rotateGrowLog_();
  ensureGrowLogSpace_();
  logLineCount_ = growLogCountLines_(GROW_LOG_OLD_PATH) + growLogCountLines_(GROW_LOG_PATH);
  Serial.printf("[LOG] Grow-Log: %d Eintraege vorhanden, FS frei=%u\n",
                logLineCount_, (unsigned)growLogFsFree_());
}

void WebCtrl::rotateGrowLog_() {
  if (LittleFS.exists(GROW_LOG_OLD_PATH)) LittleFS.remove(GROW_LOG_OLD_PATH);
  if (!LittleFS.rename(GROW_LOG_PATH, GROW_LOG_OLD_PATH)) LittleFS.remove(GROW_LOG_PATH);
  logLineCount_ = growLogCountLines_(GROW_LOG_OLD_PATH);
  Serial.printf("[LOG] Segment rotiert, %d Eintraege im alten Segment\n", logLineCount_);
}

// Hält GROW_LOG_MIN_FREE im LittleFS frei; opfert dafür notfalls das alte Segment.
// false = zu wenig Platz, Zeile nicht schreiben.
bool WebCtrl::ensureGrowLogSpace_() {
  if (growLogFsFree_() >= GROW_LOG_MIN_FREE) return true;
  if (s_growLogReaders == 0 && LittleFS.exists(GROW_LOG_OLD_PATH)) {
    LittleFS.remove(GROW_LOG_OLD_PATH);
    logLineCount_ = growLogCountLines_(GROW_LOG_PATH);
    Serial.println(F("[LOG] Speicher knapp – altes Segment geloescht"));
  }
  return growLogFsFree_() >= GROW_LOG_MIN_FREE;
}

void WebCtrl::logGrowData_()  { writeLogLine_(""); }
void WebCtrl::logEvent_(const char* event) { writeLogLine_(event); }

// Phase (gleiche Logik wie makeStatusJson_), leer ohne laufenden Grow
String WebCtrl::phaseText_(uint16_t growDay) {
  String phase = "";
  if (growDay > 0) {
    if (grow_.profi_mode && ctrl_) {
      auto st = ctrl_->getStage();
      if      (st == vpd_calc::GrowthStage::Seedling)   phase = "Keimling";
      else if (st == vpd_calc::GrowthStage::Vegetative) phase = "Wachstum";
      else                                               phase = "Bluetephase";
    } else if (grow_proc_.isLoaded()) {
      const grow_process::GrowStep* step = grow_proc_.getStepForDay((int)growDay);
      if (step) phase = step->phase;
    }
    if (phase.isEmpty() && ctrl_) {
      auto st = ctrl_->getStage();
      if      (st == vpd_calc::GrowthStage::Seedling)   phase = "Keimung";
      else if (st == vpd_calc::GrowthStage::Vegetative) phase = "Wachstum";
      else                                               phase = "Bluetephase";
    }
  }
  return phase;
}

void WebCtrl::writeLogLine_(const char* event) {
  // Systemzeit muss gesetzt sein
  time_t nowT = time(nullptr);
  if (nowT < 1700000000) return;

  struct tm tmL; localtime_r(&nowT, &tmL);
  char dateBuf[11], timeBuf[6];
  strftime(dateBuf, sizeof(dateBuf), "%d.%m.%Y", &tmL);
  strftime(timeBuf, sizeof(timeBuf), "%H:%M", &tmL);

  // Grow-Tag
  uint16_t growDay = 0;
  if (grow_.started && grow_.start_epoch && nowT >= (time_t)grow_.start_epoch) {
    uint32_t d = (uint32_t)((nowT - grow_.start_epoch) / 86400UL) + 1;
    growDay = (uint16_t)d;
  }

  const String phase = phaseText_(growDay);

  // Sensoren
  float tIn = NAN, rhIn = NAN, tOut = NAN, rhOut = NAN;
  float vpdLeaf = NAN, vpdAir = NAN, leafOffset = NAN, dp = NAN;
  float canopyCm = NAN;
  if (ctrl_) {
    tIn        = (float)ctrl_->currentTemp();
    rhIn       = (float)ctrl_->currentRh();
    tOut       = (float)ctrl_->currentTempOut();
    rhOut      = (float)ctrl_->currentRhOut();
    vpdLeaf    = (float)ctrl_->currentVpd();
    vpdAir     = (float)ctrl_->currentVpdAir();
    leafOffset = ctrl_->currentLeafTempOffset();
    canopyCm   = ctrl_->currentCanopyCm();
    if (!isnan(tIn) && !isnan(rhIn) && rhIn > 0.0f) {
      const float a = 17.27f, b = 237.7f;
      float g = (a * tIn) / (b + tIn) + logf(rhIn / 100.0f);
      dp = (b * g) / (a - g);
    }
  }

  // Aktoren
  float ledPct  = ctrl_  ? ctrl_->currentLedPercentEffective() : 0.0f;
  float fanPct  = fan_   ? fan_->getPercent()  : 0.0f;
  float fan2Pct = fan2_  ? fan2_->getPercent() : 0.0f;
  float fan3Pct = fan3_  ? fan3_->getPercent() : 0.0f;

  // Pflanze / Stepper
  int tofRaw   = ctrl_ ? ctrl_->lastTofMm() : -1;
  int ledDist  = (tofRaw > 0) ? (tofRaw + lumina::plant::TOF_LED_OFFSET_MM) : -1;
  float stepMm = NAN;
  int rawPh    = -1;
  if (step_) {
    stepMm = step_->status().position_mm;
    rawPh  = measuredPlantHeight_(false);
  }
  int smoothedPh = (plantEma_ > 0) ? (int)roundf(plantEma_) : -1;
  bool doorOpen  = ctrl_ ? ctrl_->isDoorOpen() : false;

  // Hilfsfunktionen (Komma als Dezimaltrennzeichen für deutsches Excel)
  auto fF = [](float v, int dec = 1) -> String {
    if (isnan(v)) return String("");
    char buf[16];
    snprintf(buf, sizeof(buf), "%.*f", dec, v);
    // Punkt → Komma ersetzen
    for (char* p = buf; *p; p++) if (*p == '.') { *p = ','; break; }
    return String(buf);
  };
  auto fI = [](int v) -> String { return (v >= 0) ? String(v) : String(""); };

  String line =
    String(dateBuf) + ";" + timeBuf + ";" +
    String(growDay) + ";" + phase   + ";" + app_.seed + ";" +
    fF(tIn)  + ";" + fF(rhIn)  + ";" + fF(vpdLeaf, 2) + ";" + fF(vpdAir, 2) + ";" + fF(leafOffset, 2) + ";" + fF(dp) + ";" +
    fF(tOut) + ";" + fF(rhOut) + ";" +
    fF(ledPct) + ";" + fF(fanPct) + ";" + fF(fan2Pct) + ";" + fF(fan3Pct) + ";" +
    fI(smoothedPh) + ";" + fI(rawPh) + ";" + fF(canopyCm, 1) + ";" + fI(ledDist) + ";" +
    (isnan(stepMm) ? String("") : String((int)roundf(stepMm))) + ";" +
    String(app_.potHeight_mm) + ";" + String(app_.substrateOffset_mm) + ";" +
    String(doorOpen ? 1 : 0) + ";" + String(event);

  // Segment voll → rotieren (nicht während ein Download die Dateien offen hat)
  if (s_growLogReaders == 0 && growLogFileSize_(GROW_LOG_PATH) >= growLogSegMax_()) rotateGrowLog_();
  if (!ensureGrowLogSpace_()) {
    Serial.printf("[LOG] Zu wenig Speicher (frei=%u) – Zeile verworfen\n", (unsigned)growLogFsFree_());
    return;
  }

  bool fileExists = LittleFS.exists(GROW_LOG_PATH);
  File f = LittleFS.open(GROW_LOG_PATH, fileExists ? "a" : "w");
  if (!f) { Serial.println(F("[LOG] Fehler: Datei nicht beschreibbar")); return; }
  if (!fileExists) {
    f.print("\xEF\xBB\xBF");          // UTF-8 BOM für Excel
    f.println(GROW_LOG_HEADER);
  }
  const size_t written = f.println(line);
  f.close();
  if (written < line.length()) { Serial.println(F("[LOG] Fehler: Zeile unvollstaendig geschrieben")); return; }
  logLineCount_++;
  Serial.printf("[LOG] Grow-Log Zeile %d geschrieben (%s %s)\n", logLineCount_, dateBuf, timeBuf);
}

// ── END GROW-DATEN CSV-LOG ───────────────────────────────────────────────────

void WebCtrl::savePlantTrendDay_(uint16_t day, int avgMm) {
  if (day == 0 || avgMm <= 0) return;
  JsonDocument doc;
  File fr = LittleFS.open("/plant_trend.json", "r");
  if (fr) { deserializeJson(doc, fr); fr.close(); }
  JsonArray arr = doc["days"].is<JsonArray>()
                  ? doc["days"].as<JsonArray>()
                  : doc["days"].to<JsonArray>();
  bool updated = false;
  for (JsonObject e : arr) {
    if (e["day"].as<uint16_t>() == day) { e["height_mm"] = avgMm; updated = true; break; }
  }
  if (!updated) {
    if (arr.size() >= 90) arr.remove(0);
    JsonObject e = arr.add<JsonObject>();
    e["day"] = day; e["height_mm"] = avgMm;
  }
  File fw = LittleFS.open("/plant_trend.json", "w");
  if (fw) { serializeJson(doc, fw); fw.close(); }
  Serial.printf("[TREND] Tag %d gespeichert: %d mm\n", day, avgMm);
}

void WebCtrl::savePlantTrendToday_() {
  if (plantTrendLastDay_ == 0 || plantTrendCount_ == 0) return;
  const int32_t v[3] = { (int32_t)plantTrendLastDay_, (int32_t)plantTrendAccum_, (int32_t)plantTrendCount_ };
  Preferences p;
  if (!p.begin(NVS_TREND, false)) return;
  p.putBytes("today", v, sizeof(v));
  p.end();
}

void WebCtrl::loadPlantTrendToday_() {
  int32_t v[3] = {0, 0, 0};
  Preferences p;
  if (!p.begin(NVS_TREND, true)) return;
  const bool ok = p.getBytesLength("today") == sizeof(v) && p.getBytes("today", v, sizeof(v)) == sizeof(v);
  p.end();
  if (!ok || v[0] <= 0 || v[1] <= 0 || v[2] <= 0) return;
  // Ist inzwischen ein neuer Tag angebrochen, schreibt der Tageswechsel den Mittelwert weg
  plantTrendLastDay_ = (uint16_t)v[0];
  plantTrendAccum_   = v[1];
  plantTrendCount_   = v[2];
  Serial.printf("[TREND] Tag %d fortgesetzt (%d Messungen)\n", (int)v[0], (int)v[2]);
}

void WebCtrl::resetPlantTrend_() {
  if (LittleFS.exists("/plant_trend.json")) LittleFS.remove("/plant_trend.json");
  Preferences p;
  if (p.begin(NVS_TREND, false)) { p.remove("today"); p.remove("growth"); p.end(); }
  plantEma_          = -1.0f;
  plantEmaVersion_   = 0;
  growthMm_          = -1.0f;
  growthSavedMm_     = -1;
  growthBelow_       = false;
  growthCutCheck_    = false;
  plantTrendAccum_   = 0;
  plantTrendCount_   = 0;
  plantTrendLastDay_ = 0;
  Serial.println(F("[TREND] Höhenverlauf gelöscht und EMA zurückgesetzt"));
}

// Wuchshöhe: folgt der geglätteten Höhe nur in der Lichtphase und hält nachts. Sie sinkt nur, wenn
// die erste Messung nach dem Schließen der Tür deutlich niedriger ist (Rückschnitt, Topping) oder
// die Höhe in der Lichtphase 2 h lang deutlich darunter liegt (z. B. heruntergebunden).
void WebCtrl::updateGrowth_(int rawPh, bool fresh, bool doorOpen) {
  namespace P = lumina::plant;
  const uint32_t now = millis();
  // Bei offener Tür brennt das Arbeitslicht, Licht an/aus daher nur bei geschlossener Tür bewerten
  if (!doorOpen && ctrl_) {
    const bool lit = ctrl_->currentLedPercentEffective() > 1.0f;
    if (lit != growthLight_) { growthLight_ = lit; growthLightSince_ = now; growthBelow_ = false; }
  }
  if (!fresh || rawPh <= 0 || doorOpen) return;

  if (growthMm_ <= 0.0f) { setGrowth_((float)rawPh, "Startwert"); return; }

  if (growthCutCheck_) {
    growthCutCheck_ = false;
    const int cut = growthLight_ ? P::GROWTH_CUT_DAY_MM : P::GROWTH_CUT_NIGHT_MM;
    if (rawPh <= (int)lroundf(growthMm_) - cut) {
      setGrowth_((float)rawPh, "Rueckschnitt");
      logEvent_("Wuchshoehe_Rueckschnitt");
      return;
    }
  }

  if (!growthLight_ || now - growthLightSince_ < P::GROWTH_SETTLE_MS) return;
  const float h = plantEma_;
  if (h <= 0.0f) return;
  if (h > growthMm_) { growthMm_ = h; growthBelow_ = false; return; }
  if (h <= growthMm_ - (float)P::GROWTH_DROP_MM) {
    if (!growthBelow_) { growthBelow_ = true; growthBelowSince_ = now; }
    else if (now - growthBelowSince_ >= P::GROWTH_DROP_MS) {
      setGrowth_(h, "dauerhaft niedriger");
      logEvent_("Wuchshoehe_gesenkt");
    }
  } else {
    growthBelow_ = false;
  }
}

void WebCtrl::setGrowth_(float mm, const char* why) {
  Serial.printf("[HEIGHT] Wuchshoehe %s: %.0f -> %.0f mm\n", why, growthMm_, mm);
  growthMm_    = mm;
  growthBelow_ = false;
}

// Nur aus der Hauptschleife aufrufen (NVS); schreibt nur, wenn sich der Wert um 1 mm geändert hat
void WebCtrl::saveGrowth_() {
  if (growthMm_ <= 0.0f) return;
  const int mm = (int)lroundf(growthMm_);
  if (mm == growthSavedMm_) return;
  Preferences p;
  if (!p.begin(NVS_TREND, false)) return;
  p.putFloat("growth", growthMm_);
  p.end();
  growthSavedMm_ = mm;
}

void WebCtrl::loadGrowth_() {
  Preferences p;
  if (!p.begin(NVS_TREND, true)) return;
  const float v = p.getFloat("growth", -1.0f);
  p.end();
  if (v <= 0.0f) return;
  growthMm_      = v;
  growthSavedMm_ = (int)lroundf(v);
  // Näher am aktuellen Stand als der Tagesmittelwert von gestern: kein Sprung nach einem Neustart
  plantEma_ = v;
  Serial.printf("[HEIGHT] Wuchshoehe geladen: %.0f mm\n", v);
}

// ── WASSERSTAND / TELEMETRIE ─────────────────────────────────────────────────

void WebCtrl::waterTick_(uint32_t now) {
  const int pin = lumina::pins::WATER_LEVEL_STATE;
  if (pin < 0) return;
  const bool low = (digitalRead(pin) == HIGH);
  if (!waterRawInit_ || low != waterRaw_) { waterRawInit_ = true; waterRaw_ = low; waterRawSince_ = now; return; }
  if (now - waterRawSince_ < 5000) return; // Schwappen ausblenden
  if (waterKnown_ && waterLow_ == low) return;
  const bool first = !waterKnown_;
  waterKnown_ = true;
  waterLow_ = low;
  if (!low && !app_.waterSeen) {
    app_.waterSeen = true;
    Preferences p;
    if (p.begin(NVS_APP, false)) { p.putBool("waterSeen", true); p.end(); }
  }
  if (app_.waterSeen && (!first || low)) diag::event("WASSER", "Wasserstand %s", low ? "zu niedrig" : "ok");
}

void WebCtrl::saveTelemetry_(bool on) {
  Preferences p;
  if (!p.begin(NVS_TELEMETRY, false)) return;
  p.putBool("enabled", on);
  p.end();
  telemetryOn_ = on;
}

// ── TROCKNUNG ────────────────────────────────────────────────────────────────

uint16_t WebCtrl::dryingDay_() const {
  if (!drying_.active || !drying_.start_epoch) return 0;
  const time_t now = time(nullptr);
  if (now < (time_t)drying_.start_epoch) return 0; // Zeit noch nicht gesetzt
  return (uint16_t)((uint32_t)(now - drying_.start_epoch) / 86400UL + 1);
}

void WebCtrl::notifyUser_(const String& msg) {
  if (!notify_.enabled || notify_.phone.isEmpty() || notify_.apikey.isEmpty()) return;
  startNotifyJob_(notify_.phone, notify_.apikey, app_.name + ": " + msg, false);
}

bool WebCtrl::startNotifyJob_(const String& phone, const String& apikey, const String& msg, bool isTest) {
  auto* job = new NotifyJob{ this, phone, apikey, msg, isTest };
  if (isTest) notifyTest_ = NotifyTest::running;
  if (xTaskCreatePinnedToCore(&WebCtrl::notifyTask_, "notify", 8192, job, 1, nullptr, 0) != pdPASS) {
    if (isTest) notifyTest_ = NotifyTest::failed;
    delete job;
    return false;
  }
  return true;
}

void WebCtrl::notifyTask_(void* arg) {
  auto* job = static_cast<NotifyJob*>(arg);
  // Hinweise bei kurzzeitig fehlendem Internet noch zweimal versuchen, Tests nur einmal
  const int tries = job->isTest ? 1 : 3;
  bool ok = false;
  for (int i = 0; i < tries && !ok; i++) {
    if (i) vTaskDelay(pdMS_TO_TICKS(60000));
    ok = job->self->whatsappSend_(job->phone, job->apikey, job->msg);
  }
  Serial.printf("[WA] Nachricht %s\n", ok ? "gesendet" : "FEHLGESCHLAGEN");
  if (job->isTest) job->self->notifyTest_ = ok ? NotifyTest::ok : NotifyTest::failed;
  delete job;
  vTaskDelete(nullptr);
}

// Kurzer Gerätestatus für Test- und Aktivierungsnachricht
String WebCtrl::notifyStatusText_() {
  String s = rtc_ ? rtc_->readTimeString() : String("?");
  s += " | IP " + ((net_ && net_->isConnected()) ? net_->staIP().toString() : String("-"));
  s += " | RSSI " + String(net_ ? net_->rssi() : -127) + " dBm";
  if (ctrl_) {
    auto num = [](double v, int dec) { return isnan(v) ? String("-") : String(v, dec); };
    s += " | T " + num(ctrl_->currentTemp(), 1) + " C, RH " + num(ctrl_->currentRh(), 1) + "%, VPD " + num(ctrl_->currentVpd(), 2) + " kPa";
    s += " | LED " + String(ctrl_->currentLedPercentEffective(), 0) + "%, Fan " + String(ctrl_->currentFanPercent(), 0) + "%";
  }
  return s;
}

void WebCtrl::appendDryingLog_(const String& line) {
  if (LittleFS.exists(DRY_LOG_PATH)) {
    File chk = LittleFS.open(DRY_LOG_PATH, "r");
    const size_t sz = chk ? chk.size() : 0;
    if (chk && sz >= DRY_LOG_TRIM_AT) {
      // Älteste Hälfte verwerfen (ab der nächsten vollständigen Zeile weiterkopieren)
      chk.seek(sz / 2);
      chk.readStringUntil('\n');
      File tmp = LittleFS.open(DRY_LOG_TMP, "w");
      if (tmp) {
        uint8_t buf[256];
        while (chk.available()) { size_t n = chk.read(buf, sizeof(buf)); if (!n) break; tmp.write(buf, n); }
        tmp.close();
      }
      chk.close();
      LittleFS.remove(DRY_LOG_PATH);
      LittleFS.rename(DRY_LOG_TMP, DRY_LOG_PATH);
    } else if (chk) {
      chk.close();
    }
  }
  File f = LittleFS.open(DRY_LOG_PATH, "a");
  if (!f) { Serial.println(F("[DRY] Log nicht beschreibbar")); return; }
  f.println(line);
  f.close();
}

void WebCtrl::dryingTick_(uint32_t now) {
  if (!ctrl_) return;
  const time_t ts = time(nullptr);
  const bool timeOk = ts >= 1700000000;
  const uint16_t day = dryingDay_();

  // Trocknungstag einmal pro Minute an die Regelung geben (Zielfeuchte-Rampe, Check ab Tag 2)
  static uint32_t lastDaySync = 0;
  if (lastDaySync == 0 || now - lastDaySync >= 60000) { lastDaySync = now; ctrl_->setDryingDay(day); }

  const plant_ctrl::DryingStatus ds = ctrl_->getDryingStatus();

  // Neue Gleichgewichtsfeuchte aus dem Feuchte-Check übernehmen
  if (ds.erhSeq != lastErhSeq_) {
    lastErhSeq_ = ds.erhSeq;
    drying_.last_erh         = ds.lastErh;
    drying_.last_erh_epoch   = ds.lastErhEpoch;
    drying_.last_erh_aborted = ds.lastErhAborted;
    char buf[80];
    snprintf(buf, sizeof(buf), "{\"t\":%lu,\"erh\":%.1f,\"ab\":%d}",
             (unsigned long)ds.lastErhEpoch, ds.lastErh, ds.lastErhAborted ? 1 : 0);
    appendDryingLog_(buf);
    logEvent_("Trocknung_Feuchte_Check");

    if (dryErhReady_(ds.lastErh, ds.lastErhAborted)) {
      if (!drying_.ready_epoch) { drying_.ready_epoch = timeOk ? (uint32_t)ts : 1; logEvent_("Trocknung_bereit"); }
      if (!drying_.ready_notified) {
        drying_.ready_notified = true;
        String msg = String("Trocknung Tag ") + day + ": Gleichgewichtsfeuchte " + String(ds.lastErh, 1) + " %. ";
        if (ds.lastErh < lumina::drying::OVERDRY_ERH) msg += "Achtung: Blüten sind übertrocknet – bitte zeitnah ins Glas.";
        else msg += "Blüten sind bereit zum Fermentieren (Stängel-Test machen). Die Box hält die Bedingungen weiter.";
        notifyUser_(msg);
      }
    }
    saveDrying(drying_);
  }

  // Zieldauer erreicht: weiter halten, einmaliger Hinweis
  if (day > drying_cfg_.targetDays && !drying_.hold_notified) {
    drying_.hold_notified = true;
    saveDrying(drying_);
    logEvent_("Trocknung_Zieldauer");
    notifyUser_(String("Trocknung: Zieldauer von ") + drying_cfg_.targetDays +
                " Tagen erreicht. Die Box hält die Bedingungen weiter – Stängel-Test machen und Trocknung beenden.");
  }

  // Verlauf für die Trocknungsgrafik
  if (timeOk && (dryLogPending_ || now - lastDryLogMs_ >= DRY_LOG_EVERY_MS)) {
    const float rh = (float)ctrl_->currentRh();
    const float tC = (float)ctrl_->currentTemp();
    if (!isnan(rh) && !isnan(tC) && !isnan(ds.rhTarget)) {
      dryLogPending_ = false;
      lastDryLogMs_ = now;
      char buf[128];
      snprintf(buf, sizeof(buf), "{\"t\":%lu,\"rh\":%.1f,\"T\":%.1f,\"tgt\":%.1f,\"fan\":%.1f,\"circ\":%.0f,\"s\":\"%s\"}",
               (unsigned long)ts, rh, tC, ds.rhTarget, ds.leadPct, ds.circRaw, dryStateKey_(ds.state));
      appendDryingLog_(buf);
    }
  }
}
