// ==============================
// Datei: lib/plant_ctrl/plant_ctrl.cpp
// ==============================

#include "plant_ctrl.h"
#include "../../include/lumina_config.h" // zentrale Defaults/Parameter
#include "../../include/health.h"
#include "../../include/setup_flag.h"
#include <diag_log.h>
#include <math.h>
#include <time.h>
#include <Preferences.h>

using namespace plant_ctrl;
using vpd_calc::computeVpd;
using vpd_calc::computeDewPoint;
using vpd_calc::computeLeafTempOffset;
using vpd_calc::computeLeafVpd;

static inline float midpoint(float a, float b) { return (a + b) * 0.5f; }

PlantCtrl::PlantCtrl() {
  // Standardwerte aus zentraler Konfiguration (Phasen) übernehmen
  for (int si = 0; si < 3; ++si) {
    profiPhases_[si] = lumina::defaults::PHASE_MODE[si][0];
  }
  // Zeitpläne aus defaults kopieren
  schedules_[0] = lumina::schedule::SEEDLING;
  schedules_[1] = lumina::schedule::VEGETATIVE;
  schedules_[2] = lumina::schedule::FLOWERING;
  dryCfg_ = lumina::drying::defaultConfig(false);
}

void PlantCtrl::begin(SHT41Ctrl& sensorIndoor,
                      SHT41Ctrl& sensorOutdoor,
                      GP8211Ctrl& led,
                      FanCtrl& fan,
                      FanCtrl* fan2,
                      FanCtrl* fan3,
                      StepperCtrl& stepper,
                      ToFCtrl& tof,
                      RTC_Ctrl* rtc,
                      int doorPin) {
  sensorIn_  = &sensorIndoor;
  sensorOut_ = &sensorOutdoor;
  led_       = &led;
  fan_       = &fan;
  fan2_      = fan2;
  fan3_      = fan3;
  step_      = &stepper;
  tof_       = &tof;
  rtc_       = rtc;
  doorPin_   = doorPin;
  if (doorPin_ >= 0) {
    pinMode(doorPin_, INPUT); // LOW = Tür zu (gegen GND)
    lastDoorClosed_ = (digitalRead(doorPin_) == LOW);
  } else {
    lastDoorClosed_ = true; // ohne Sensor: als geschlossen behandeln
  }

  lastMs_    = millis();
  lastBackgroundTofMs_ = lastMs_;
  lastIUpdateMs_ = lastMs_;
  loadFanLead_(); // gespeicherten Lead-Lüfter + Tageskennung wiederherstellen
  lastFanOut_ = fanOut_ = profiPhases_[idxStage(stage_)].fanExhaustMin;
  // LED auf Basiswert setzen
  ledOut_ = profiPhases_[idxStage(stage_)].ledStart;
  if (led_) { led_->setPercent(ledOut_); ledApplied_ = ledOut_; }
  doorTriggeredApproach_ = false;
}

void PlantCtrl::setStage(vpd_calc::GrowthStage s) {
  if (stage_ == s) return; 
  stage_ = s;
  holdUntilMs_ = millis() + modeHoldMs_;
}

void PlantCtrl::setMode(DayMode m) {
  if (mode_ == m) return; 
  mode_ = m;
  holdUntilMs_ = millis() + modeHoldMs_;
}

void PlantCtrl::setPhaseSettings(vpd_calc::GrowthStage st, const PhaseModeSettings& s) {
  int si = idxStage(st);
  if (si < 0 || si > 2) return;
  profiPhases_[si] = s;
  
  // Sicherheits-Checks: Abstand nie unter 50mm
  if (profiPhases_[si].distStart < 50.0f) profiPhases_[si].distStart = 50.0f;
  if (profiPhases_[si].distEnd   < 50.0f) profiPhases_[si].distEnd   = 50.0f;
}

PhaseModeSettings PlantCtrl::getPhaseSettings(vpd_calc::GrowthStage st) const {
  int si = idxStage(st);
  if (si < 0 || si > 2) return {};
  return profiPhases_[si];
}

void PlantCtrl::setSchedule(vpd_calc::GrowthStage st, const LightSchedule& sch) {
  int idx = idxStage(st);
  schedules_[idx] = sch;
  Serial.printf("[CTRL] setSchedule[%d]: On=%02d:%02d Off=%02d:%02d\n", idx, sch.on.hour, sch.on.minute, sch.off.hour, sch.off.minute);
}

LightSchedule PlantCtrl::getSchedule(vpd_calc::GrowthStage st) const {
  return schedules_[idxStage(st)];
}

void PlantCtrl::setGlobalSilent(const GlobalSilentSettings& s) {
  silent_ = s;
  Serial.printf("[CTRL] setGlobalSilent: %s, %02d:%02d - %02d:%02d\n", 
    s.enabled ? "ON" : "OFF", s.start.hour, s.start.minute, s.end.hour, s.end.minute);
}

void PlantCtrl::setKpFan(float kp)                 { kpFan_ = kp; }
void PlantCtrl::setDeadband(float vpd_kPa)         { deadband_ = fabsf(vpd_kPa); }
void PlantCtrl::setRateLimit(float pct_per_s)      { rateLimitPctPerS_ = fabsf(pct_per_s); }
void PlantCtrl::setSmoothingAlpha(float alpha)     { emaAlpha_ = clamp(alpha, 0.0f, 1.0f); }

void PlantCtrl::setMaxTemperature(float tC)        { maxTemp_ = tC; }
void PlantCtrl::setOverTempReduction(float pct)    { ledReducePct_ = fabsf(pct); }
void PlantCtrl::setTempHighFanBoost(float tC, float boost) { tempHighFanC_ = tC; tempHighFanBoost_ = fabsf(boost); }

void PlantCtrl::setHumidityOverride(float rh_high, float dew_gap_minC,
                                    bool allow_silent_override, float extraBoost) {
  rhHighThr_     = clamp(rh_high, 0.0f, 100.0f);
  dewGapMinC_    = dew_gap_minC;
  allowSilentOv_ = allow_silent_override;
  humidBoost_    = fabsf(extraBoost);
}

void PlantCtrl::setDoorDetection(float dRh, float dT, uint32_t hold_ms) {
  doorDeltaRh_ = fabsf(dRh);
  doorDeltaT_  = fabsf(dT);
  doorHoldMs_  = hold_ms;
}

void PlantCtrl::setModeChangeHold(uint32_t hold_ms) { modeHoldMs_ = hold_ms; }

void PlantCtrl::applyLuminaConfig() {
  const auto& p = lumina::ctrl::PARAMS;
  setKpFan(p.Kp);
  setKiFan(p.Ki);
  setIUpdatePeriodMs(p.i_update_period_ms);
  setDeadband(p.deadband_kPa);
  setRateLimit(p.rate_limit_pct_s);
  setSmoothingAlpha(p.ema_alpha);

  setOutsideHumidBlock(p.outside_humid_block, p.dp_hysteresis_C);

  setHumidityOverride(p.rh_high_thr, p.dew_gap_min_C, p.allow_silent_override, p.humid_boost_pct);
  setMaxTemperature(p.max_temp_C);
  setOverTempReduction(p.led_reduce_pct);
  setTempHighFanBoost(p.temp_high_fan_C, p.temp_high_fan_boost);
  
  // FIX: Transienten-Erkennung lockern.
  setDoorDetection(3.0f, 0.5f, p.door_hold_ms);
  setModeChangeHold(p.mode_hold_ms);

  // Schimmelprävention / Per-Phase-Parameter übernehmen
  rhCap_[0] = p.seedling_rh_cap;
  rhCap_[1] = p.vegetative_rh_cap;
  rhCap_[2] = p.flowering_rh_cap;
  if (p.use_flowering_late_cap) {
    rhCap_[2] = p.flowering_late_rh_cap;
  }
  rhCapHyst_[0] = p.rh_cap_hyst; // Seedling
  rhCapHyst_[1] = p.rh_cap_hyst; // Vegetative
  rhCapHyst_[2] = p.flowering_rh_cap_hyst; // Flowering hat eigene Hysterese

  // Taupunkt-Mindestabstände
  dpGapMin_[0] = p.seedling_dp_gap_min_C;
  dpGapMin_[1] = p.vegetative_dp_gap_min_C;
  dpGapMin_[2] = p.flowering_dp_gap_min_C;

  nightVpdDelta_[0] = p.seedling_night_vpd_delta;
  nightVpdDelta_[1] = p.vegetative_night_vpd_delta;
  nightVpdDelta_[2] = p.flowering_night_vpd_delta;

  minTempPhase_[0] = p.seedling_min_tempC;
  minTempPhase_[1] = p.vegetative_min_tempC;
  minTempPhase_[2] = p.flowering_min_tempC;
  minTempFanMaxScale_ = p.minTemp_fanMax_scale;
  humidityPriorityStrict_ = p.humidity_priority_strict;
  hpCooldownMs_ = p.hp_cooldown_ms;

  // Untere Hysterese für HP-Mode-Ausschaltung (Aus-Schwelle = rh_cap - rhCapHystLow_)
  rhCapHystLow_[0] = p.seedling_rh_cap_hyst_low;
  rhCapHystLow_[1] = p.vegetative_rh_cap_hyst_low;
  rhCapHystLow_[2] = p.flowering_rh_cap_hyst_low;
}

float PlantCtrl::limitRate(float tgt, float last, float dt_s) const {
  const float maxDelta = rateLimitPctPerS_ * (dt_s > 0 ? dt_s : 0.0f);
  const float lo = last - maxDelta;
  const float hi = last + maxDelta;
  return clamp(tgt, lo, hi);
}

void PlantCtrl::applyExhaust_(float demandPct, bool force, uint32_t now, float dt_s) {
  using namespace lumina::fanmix;
  (void)dt_s;
  demandPct = clamp(demandPct, 0.0f, 100.0f);
  // Tür offen mit "Regelung pausieren": Abluft bleibt aus. Sonst würden Regler (force) und
  // Tür-Aktion die Lüfter in jedem Durchlauf abwechselnd ein- und ausschalten.
  if (growActive_ && !dryingMode_ && !lastDoorClosed_ && doorActions_.pauseControl) demandPct = 0.0f;

  // Gesamt-Luftmenge in Einzel-%-Einheiten (0..200): historisch liefen beide Lüfter auf
  // demandPct, also Summe = 2 x demandPct. Daraus folgt der Stellbereich und der
  // luftstrom-stetige Split-Punkt.
  const float totalTarget = 2.0f * demandPct;

  // --- Aus/Ein-Entscheidung mit Hysterese + Mindestverweilzeit (in Luftmengen-Einheiten) ---
  // Einschalten, sobald mindestens ein Lüfter bei Mindestdrehzahl laufen soll (MIN_RUN_PCT).
  // Verweilzeiten verhindern schnelles Takten; bei Override (force) werden sie umgangen.
  const float onThr  = MIN_RUN_PCT;
  const float offThr = fmaxf(0.0f, MIN_RUN_PCT - ON_HYST_PCT);
  bool wantOn = exhaustOn_;
  if (!exhaustOn_) {
    if (totalTarget >= onThr && (force || (now - exhaustStateMs_) >= MIN_OFF_MS)) wantOn = true;
  } else {
    if (totalTarget < offThr && (force || (now - exhaustStateMs_) >= MIN_ON_MS)) wantOn = false;
  }

  if (wantOn != exhaustOn_) {
    if (wantOn) blankUntilMs_ = now + BLANK_MS; // Kickstart-Spike nicht in den PI integrieren
    else { splitActive_ = false; splitStateMs_ = now; } // Neustart beginnt im Einzelbetrieb
    exhaustOn_      = wantOn;
    exhaustStateMs_ = now;
  }

  // --- Stellwerte auf beide Lüfter aufteilen ---
  // Unter SPLIT_TOTAL trägt nur der Lead-Lüfter (stufenlos MIN_RUN_PCT..SPLIT_TOTAL),
  // darüber teilen sich beide die Last (leiser, am Umschaltpunkt luftstrom-stetig:
  // 1x30 % -> 2x15 %). Der Lead-Lüfter wechselt täglich (updateFanLeadDaily_).
  float f1 = 0.0f, f2 = 0.0f;
  if (exhaustOn_) {
    const float total = fmaxf(totalTarget, MIN_RUN_PCT); // beim Laufen nicht unter Mindestdrehzahl

    // --- Einzel<->Doppel-Entscheidung mit Hysterese + Verweilzeit ---
    // Hochsplitten sofort, sobald die Last zwei Lüfter braucht (leiser; ein Einzellüfter
    // liefe sonst laut hoch und stößt bei total>100 an seine Grenze). Zurück auf Einzel-
    // betrieb erst, wenn total DEUTLICH (< MERGE_TOTAL) und LANGE GENUG (SPLIT_DWELL_MS)
    // darunter liegt -> kein Flattern 1x30 % <-> 2x15 % am Umschaltpunkt.
    bool wantSplit = splitActive_;
    if (!splitActive_) {
      if (total > SPLIT_TOTAL) wantSplit = true;
    } else {
      if (total < MERGE_TOTAL && (force || (now - splitStateMs_) >= SPLIT_DWELL_MS)) wantSplit = false;
    }
    if (wantSplit != splitActive_) {
      splitActive_  = wantSplit;
      splitStateMs_ = now;
    }

    float lead, lag;
    if (!splitActive_) { lead = total;        lag = 0.0f; }
    else               { lead = total * 0.5f; lag = total * 0.5f; }
    lead = clamp(lead, 0.0f, 100.0f);
    lag  = clamp(lag,  0.0f, 100.0f);
    if (exhaustLead_ == 0) { f1 = lead; f2 = lag; }
    else                   { f1 = lag;  f2 = lead; }
  }

  fanApplied_[0] = f1; fanApplied_[1] = f2;
  if (fan_)  fan_->setPercent(f1);
  if (fan2_) fan2_->setPercent(f2);
}

void PlantCtrl::loadFanLead_() {
  Preferences p;
  if (p.begin("fanlead", true)) {
    exhaustLead_  = p.getUChar("lead", 0) ? 1 : 0;
    leadDayToken_ = p.getUInt("day", 0);
    p.end();
  }
}

void PlantCtrl::saveFanLead_() {
  Preferences p;
  if (p.begin("fanlead", false)) {
    p.putUChar("lead", exhaustLead_);
    p.putUInt("day", leadDayToken_);
    p.end();
  }
}

void PlantCtrl::updateFanLeadDaily_() {
  // Heutigen Kalendertag bestimmen (NTP bevorzugt, sonst RTC)
  uint16_t y; uint8_t mo, d, hh, mi, ss; bool ok = false;
  time_t ts = time(nullptr); struct tm tmL; localtime_r(&ts, &tmL);
  if (tmL.tm_year >= 120) { y = tmL.tm_year + 1900; mo = tmL.tm_mon + 1; d = tmL.tm_mday; ok = true; }
  else if (rtc_ && rtc_->readComponents(y, mo, d, hh, mi, ss)) ok = true;
  if (!ok) return; // keine gültige Zeit -> Lead unverändert lassen

  const uint32_t token = (uint32_t)y * 10000UL + (uint32_t)mo * 100UL + (uint32_t)d;
  if (leadDayToken_ == 0) {            // Erststart: aktuellen Tag merken, Lead beibehalten
    leadDayToken_ = token;
    saveFanLead_();
    return;
  }
  if (token != leadDayToken_) {        // Neuer Tag: Lead wechseln + persistieren
    exhaustLead_  = 1 - exhaustLead_;
    leadDayToken_ = token;
    blankUntilMs_ = millis() + lumina::fanmix::BLANK_MS; // Umschalt-Kickstart nicht integrieren
    saveFanLead_();
  }
}

void PlantCtrl::detectDoorOrTransient(float t_now, float rh_now, uint32_t now_ms) {
  if (!isnan(prevTIn_) && !isnan(prevRhIn_)) {
    const float dT  = fabsf(t_now - prevTIn_);
    const float dRh = fabsf(rh_now - prevRhIn_);
    if (dT >= doorDeltaT_ || dRh >= doorDeltaRh_) {
      if (!msPending(holdUntilMs_, now_ms) || holdUntilMs_ - now_ms < doorHoldMs_) holdUntilMs_ = now_ms + doorHoldMs_;
    }
  }
  prevTIn_ = t_now;
  prevRhIn_ = rh_now;
}

void PlantCtrl::updateFanSignFromDewpoints() {
  float gap = (float)(dpOut_ - dpIn_);
  if (gap > dpHumidHyst_)       fanSign_ = +1; 
  else if (gap < -dpHumidHyst_) fanSign_ = -1; 
}

void PlantCtrl::setDryingMode(bool active) {
  if (dryingMode_ == active) return;
  dryingMode_ = active;
  const uint32_t now = millis();
  // Regelzustände zurücksetzen: Start beginnt "aus" mit vollem Frischluft-Intervall
  dryStatus_         = DryingStatus{};
  dryFanRunning_     = false;
  freshPulseActive_  = false;
  freshOffSinceMs_   = now;
  circBaseMs_        = now;
  checkActive_       = false;
  checkRhSum_        = 0.0f;
  checkRhCnt_        = 0;
  if (!active) {
    fanOut_ = 0.0f; lastFanOut_ = 0.0f;
    applyExhaust_(0.0f, true, now, 0.0f);
    applyCircFan_(0.0f, now);
  }
  Serial.printf("[DRY] Trocknungsmodus %s\n", active ? "AN" : "AUS");
  diag::event("DRY", "Trocknungsmodus %s", active ? "AN" : "AUS");
}

bool PlantCtrl::localTime_(struct tm& out) const {
  time_t ts = time(nullptr);
  localtime_r(&ts, &out);
  if (out.tm_year >= 120) return true;
  uint16_t y; uint8_t mo, d, hh, mi, ss;
  if (rtc_ && rtc_->readComponents(y, mo, d, hh, mi, ss)) {
    out = tm{};
    out.tm_year = y - 1900; out.tm_mon = mo - 1; out.tm_mday = d;
    out.tm_hour = hh; out.tm_min = mi; out.tm_sec = ss;
    return true;
  }
  return false;
}

void PlantCtrl::applyCircFan_(float f3Raw, uint32_t now) {
  if (!fan3_) return;
  float f3Eff = 0.0f;
  if (f3Raw > 0.5f) {
    if (fan3LcFilter_) {
      // PWM-Regelung: Kick-Start + lineares Mapping
      if (fan3WasOff_) { fan3KickUntilMs_ = now + 2000; fan3WasOff_ = false; }
      f3Eff = msPending(fan3KickUntilMs_, now) ? 50.0f : (20.0f + (f3Raw * 0.8f));
    } else {
      // Kein LC-Filter: MOSFET nur An/Aus (100% duty = volle Versorgungsspannung)
      fan3WasOff_ = false;
      f3Eff = 100.0f;
    }
  } else {
    fan3WasOff_ = true;
    f3Eff = 0.0f;
  }
  fan3_->setPercent(f3Eff);
}

float PlantCtrl::dryingCircDemand_(DryState s, uint32_t now) const {
  const DryingConfig& c = dryCfg_;
  const float pct = c.circPct;
  auto interval = [&]() -> float {
    const uint32_t periodMs = (uint32_t)(c.circPeriodMin > 0 ? c.circPeriodMin : 1) * 60000UL;
    const uint32_t onMs     = (uint32_t)c.circOnMin * 60000UL;
    return ((now - circBaseMs_) % periodMs) < onMs ? pct : 0.0f;
  };
  switch (c.circMode) {
    case 1:  return pct;          // Dauer
    case 2:  return interval();   // Intervall
    case 3:                       // Automatik: bei Feuchte/Check durchwälzen, sonst Intervall
      if (s == DryState::TooHumid || s == DryState::MoldGuard || s == DryState::Check) return pct;
      return interval();
    default: return 0.0f;         // Aus
  }
}

// Trocknungsregelung: so wenig Abluft wie möglich, meist nur der Lead-Lüfter (täglicher
// Wechsel über updateFanLeadDaily_). Zu trocken -> Abluft aus, nur Frischluft-Pulse.
// Einmal täglich bleibt die Abluft für den Feuchte-Check zu: Die RH, auf die sich die
// geschlossene Box einpendelt, ist die Gleichgewichtsfeuchte (ERH) der Blüten.
void PlantCtrl::updateDrying_(uint32_t now, float dt_s, bool sensorOk) {
  using namespace lumina::drying;
  const float minRun = lumina::fanmix::MIN_RUN_PCT;
  const DryingConfig& c = dryCfg_;
  DryingStatus& st = dryStatus_;

  // Zielfeuchte linear vom Start- zum Endwert über die Zieldauer, danach konstant (Halten)
  const uint16_t days = c.targetDays >= 2 ? c.targetDays : 2;
  const float tDay = clamp(((float)(dryDay_ > 0 ? dryDay_ : 1) - 1.0f) / (float)(days - 1), 0.0f, 1.0f);
  st.rhTarget = lerp(c.rhStart, c.rhEnd, tDay);
  const float rhLow = st.rhTarget - c.rhBand;

  const bool doorOpen = !lastDoorClosed_;
  const float ledTarget = (doorOpen && doorActions_.lightOn) ? 10.0f : LED_PERCENT;
  if (led_ && (isnan(ledApplied_) || fabsf(ledApplied_ - ledTarget) > 0.1f)) {
    ledOut_ = ledTarget; ledApplied_ = ledTarget; led_->setPercent(ledTarget);
  }
  if (lumina::pins::PUMP_EN >= 0) digitalWrite(lumina::pins::PUMP_EN, LOW);

  // Tür offen + Regelpause: alles aus (wie im Grow)
  if (doorOpen && doorActions_.pauseControl) {
    health::state().control_paused = true;
    st.state = DryState::Door;
    st.leadPct = 0.0f; st.circRaw = 0.0f;
    fanOut_ = 0.0f; lastFanOut_ = 0.0f;
    applyExhaust_(0.0f, true, now, 0.0f);
    applyCircFan_(0.0f, now);
    return;
  }

  const uint32_t freshIntMs = (uint32_t)(c.freshIntervalMin > 0 ? c.freshIntervalMin : 1) * 60000UL;
  const uint32_t freshDurMs = (uint32_t)(c.freshDurationMin > 0 ? c.freshDurationMin : 1) * 60000UL;

  DryState s = DryState::TooDry;
  float lead = 0.0f;
  bool force = false;

  const float rh = (float)rhIn_;
  const float tC = (float)tIn_;
  const bool moldGuard = sensorOk && (rh >= MOLD_RH || (tC - (float)dpIn_) < DP_GAP_MIN);
  const bool outsideHumid = sensorOk && !isnan(dpIn_) && !isnan(dpOut_) && ((float)dpOut_ >= (float)dpIn_ + dpHumidHyst_);
  st.warnOutsideHumid = outsideHumid;
  st.warnTempLow  = sensorOk && tC < TEMP_WARN_LOW;
  st.warnTempHigh = sensorOk && tC > TEMP_WARN_HIGH;

  // --- Täglicher Feuchte-Check (ERH) ---
  if (sensorOk && !checkActive_ && c.checkEnabled && dryDay_ >= 2 && !moldGuard) {
    struct tm lt;
    if (localTime_(lt) && lt.tm_hour == c.checkHour) {
      const uint32_t ymd = (uint32_t)(lt.tm_year + 1900) * 10000UL + (uint32_t)(lt.tm_mon + 1) * 100UL + (uint32_t)lt.tm_mday;
      if (ymd != lastCheckYmd_) {
        lastCheckYmd_ = ymd;
        checkActive_ = true; checkStartMs_ = now;
        checkRhSum_ = 0.0f; checkRhCnt_ = 0;
        Serial.printf("[DRY] Feuchte-Check gestartet (%u min)\n", c.checkDurationMin);
      }
    }
  }
  if (checkActive_) {
    const uint32_t durMs = (uint32_t)(c.checkDurationMin > CHECK_AVG_MIN ? c.checkDurationMin : CHECK_AVG_MIN + 1) * 60000UL;
    const uint32_t avgStartMs = durMs - (uint32_t)CHECK_AVG_MIN * 60000UL;
    const uint32_t elapsed = now - checkStartMs_;
    // Abbruch: Sensor weg, RH sehr hoch (die Blüten sind noch nass) oder Kondensationsgefahr
    const bool abort = !sensorOk || rh >= CHECK_ABORT_RH || (tC - (float)dpIn_) < DP_GAP_MIN;
    if (sensorOk && elapsed >= avgStartMs) { checkRhSum_ += rh; checkRhCnt_++; }
    if (abort || elapsed >= durMs) {
      checkActive_ = false;
      if (sensorOk) {
        st.lastErh        = (!abort && checkRhCnt_ > 0) ? (checkRhSum_ / (float)checkRhCnt_) : rh;
        st.lastErhAborted = abort;
        st.lastErhEpoch   = (uint32_t)time(nullptr);
        st.erhSeq++;
        Serial.printf("[DRY] Feuchte-Check %s: ERH %.1f %%\n", abort ? "abgebrochen" : "fertig", st.lastErh);
      }
      freshOffSinceMs_ = now; freshPulseActive_ = false;
    } else {
      s = DryState::Check;
      st.checkRemainS = (int32_t)((durMs - elapsed) / 1000UL);
    }
  }
  st.checkActive = checkActive_;
  if (!checkActive_) st.checkRemainS = 0;

  if (s != DryState::Check) {
    if (!sensorOk) {
      s = DryState::SensorFail;                 // Blindflug: nur Frischluft-Pulse
      dryFanRunning_ = false;
    } else if (moldGuard) {
      s = DryState::MoldGuard;
      lead = clamp(minRun + KP * (rh - st.rhTarget), fmaxf(c.fanMax, minRun), MOLD_FAN_MAX);
      force = true;
      dryFanRunning_ = true;
    } else if (rh > st.rhTarget) {
      s = DryState::TooHumid;
      float cap = fmaxf(c.fanMax, minRun);
      if (silentActive_) cap = fminf(cap, fmaxf(silent_.fanExhaustMax, minRun));
      if (outsideHumid) cap = minRun;           // feuchtere Außenluft: nur Mindestluftwechsel
      lead = clamp(minRun + KP * (rh - st.rhTarget), minRun, cap);
      dryFanRunning_ = true;
    } else if (rh >= rhLow) {
      s = DryState::InRange;                    // Hysterese: bis zur Unterkante weiter sanft lüften
      lead = dryFanRunning_ ? minRun : 0.0f;
    } else {
      s = DryState::TooDry;
      dryFanRunning_ = false;
    }

    // Frischluft-Pulse, solange die Regelung die Abluft aus hält
    if (lead <= 0.0f) {
      if (freshPulseActive_) {
        if (now - freshPulseStartMs_ < freshDurMs) { lead = minRun; s = DryState::FreshAir; }
        else { freshPulseActive_ = false; freshOffSinceMs_ = now; }
      } else if (now - freshOffSinceMs_ >= freshIntMs) {
        freshPulseActive_ = true; freshPulseStartMs_ = now;
        lead = minRun; s = DryState::FreshAir;
      }
      st.freshRemainS = freshPulseActive_ ? 0 : (int32_t)((freshIntMs - (now - freshOffSinceMs_)) / 1000UL);
    } else {
      freshPulseActive_ = false;
      freshOffSinceMs_ = now;
      st.freshRemainS = -1;
    }

    // Hitze: milder Boost, wenn die Außenluft kühler ist (Box kann nicht aktiv kühlen)
    if (sensorOk && tC >= tempHighFanC_ && !isnan(tOut_) && tOut_ < tIn_) {
      lead = fmaxf(lead, fminf(fmaxf(c.fanMax, minRun), minRun + tempHighFanBoost_));
    }
  } else {
    st.freshRemainS = 0;
  }

  // Abschalten sofort, Hochfahren sanft
  if (lead > 0.0f) lead = limitRate(lead, lastFanOut_, dt_s);
  lastFanOut_ = fanOut_ = lead;
  // applyExhaust_ rechnet in Gesamt-Luftmenge (2 x demand): demand = lead/2 ergibt
  // unterhalb SPLIT_TOTAL Einzelbetrieb mit genau "lead" % auf dem Lead-Lüfter.
  applyExhaust_(lead * 0.5f, force, now, dt_s);

  const float circ = dryingCircDemand_(s, now);
  applyCircFan_(circ, now);

  // Diagnose: Zustandswechsel erst melden, wenn der neue Zustand 10 s stabil ist
  // (RH-Rauschen um den Zielwert würde sonst im 100-ms-Takt pendeln)
  {
    static DryState logged = DryState::Off, pending = DryState::Off;
    static uint32_t pendingSinceMs = 0, flips = 0;
    if (s != pending) { pending = s; pendingSinceMs = now; flips++; }
    if (pending != logged && now - pendingSinceMs >= 10000) {
      static const char* const kDryNames[] = { "aus", "zu feucht", "im Ziel", "zu trocken", "Frischluft",
                                               "Schimmelschutz", "Feuchte-Check", "Tuer", "Sensorfehler" };
      const unsigned a = (unsigned)logged, b = (unsigned)pending;
      diag::event("DRY", "Zustand %s -> %s (RH %.1f%%, Ziel %.1f%%, Abluft %.0f%%, Umluft %.0f%%, %lu Wechsel)",
                  a < 9 ? kDryNames[a] : "?", b < 9 ? kDryNames[b] : "?", rh, st.rhTarget, lead, circ,
                  (unsigned long)flips);
      logged = pending;
      flips = 0;
    }
  }
  st.state   = s;
  st.leadPct = lead;
  st.circRaw = circ;
  st.leadFan = exhaustLead_ + 1;

  if (lumina::debug::ENABLE_VPD_DEBUG && now - lastDryDebugMs_ >= 10000) {
    lastDryDebugMs_ = now;
    Serial.printf("[DRY] Tag:%u State:%u RH:%.1f%% Ziel:%.1f%% (Band -%.1f) T:%.1fC | Lead:F%u %.1f%% Umluft:%.0f%% | Puls in:%lds Check:%d(%lds) ERH:%.1f\n",
                  dryDay_, (unsigned)s, rh, st.rhTarget, c.rhBand, tC, st.leadFan, lead, circ,
                  (long)st.freshRemainS, st.checkActive, (long)st.checkRemainS, st.lastErh);
  }
}

void PlantCtrl::setProfiMode(bool active) {
  if (profiMode_ != active) {
    profiMode_ = active;
    Serial.printf("[CTRL] Profi-Modus gewechselt auf: %s -> Annäherung getriggert\n", active ? "AN" : "AUS");
    triggerApproach();
  }
}

void PlantCtrl::triggerApproach() {
  if (!growActive_)    { Serial.println(F("[CTRL] triggerApproach: ignoriert (grow inaktiv)")); return; }
  if (!lastDoorClosed_){ Serial.println(F("[CTRL] triggerApproach: ignoriert (Tür offen)")); return; }
  pendingApproach_ = true;
  Serial.println(F("[CTRL] triggerApproach: pendingApproach gesetzt"));
}

void PlantCtrl::setGrowActive(bool active) {
  if (active) {
    if (!growActive_) {
      Serial.println(F("[CTRL] Grow gestartet -> Initial-Annäherung"));
      growActive_ = true; 
      triggerApproach();
    } else {
      growActive_ = true;
    }
  } else if (!active && growActive_) {
    adjustActive_ = false;
    dynamicLed_ = NAN;
    dynamicVpdMin_ = NAN;
    dynamicVpdMax_ = NAN;
    dynamicDistMm_ = NAN;
    dynamicLightHours_ = 0;
    dynamicFanExhMin_ = NAN;
    dynamicFanExhMax_ = NAN;
    dynamicFanCirc_ = NAN;
    dynamicSunriseMin_ = 0;
    dynamicSunsetMin_ = 0;
    growMsg_ = "";
    if (step_ && lastDoorClosed_) {
      Serial.println(F("[CTRL] Grow beendet -> Fahre LED in Referenzposition (oben)"));
      diag::event("GROW", "Grow beendet -> LED nach oben");
      step_->goTop(lumina::plant::SPEED_LEVEL);
    }
    lastTofMm_ = -1; // Messwert ungültig: nach erneutem Start muss frisch gemessen werden
    growActive_ = false;
    // Vernebler sicherstellen AUS
    { int nPin = lumina::pins::NEBULIZER_EN; if (nPin >= 0) digitalWrite(nPin, LOW); }
    nebStatus_ = NebulizerStatus{};
    nebVpdAboveMs_ = 0; nebActiveMs_ = 0; nebCooldownUntil_ = 0;
  }
}

void PlantCtrl::setDynamicGrowSettings(float ledPercent, float vpdMin, float vpdMax, float distanceMm, uint8_t lightHours,
                                      float fExhMin, float fExhMax, float fCirc,
                                      uint16_t riseMin, uint16_t setMin) {
  bool distChanged = (distanceMm != dynamicDistMm_ && !isnan(distanceMm));
  dynamicLed_ = ledPercent;
  dynamicVpdMin_ = vpdMin;
  dynamicVpdMax_ = vpdMax;
  dynamicDistMm_ = distanceMm;
  dynamicLightHours_ = lightHours;
  dynamicFanExhMin_ = fExhMin;
  dynamicFanExhMax_ = fExhMax;
  dynamicFanCirc_ = fCirc;
  dynamicSunriseMin_ = riseMin;
  dynamicSunsetMin_ = setMin;
  if (distChanged && growActive_) {
    Serial.println(F("[CTRL] Dynamische Distanz geändert -> Annäherung"));
    triggerApproach();
  }
}

void PlantCtrl::setGrowMessages(const String& msg) {
  growMsg_ = msg;
}

void PlantCtrl::setNebulizerConfig(const NebulizerConfig& cfg) {
  nebCfg_ = cfg;
  if (!cfg.enabled) {
    int pin = lumina::pins::NEBULIZER_EN;
    if (pin >= 0) digitalWrite(pin, LOW);
    nebStatus_ = NebulizerStatus{};
    nebVpdAboveMs_ = 0;
    nebActiveMs_ = 0;
    nebCooldownUntil_ = 0;
  }
}

void PlantCtrl::updateNebulizer_(uint32_t now, float vpdFilt, float vpdMax, float vpdMin, int si) {
  const int pin = lumina::pins::NEBULIZER_EN;
  if (!nebCfg_.enabled || pin < 0 || !growActive_) {
    if (nebStatus_.on) { digitalWrite(pin, LOW); nebStatus_.on = false; }
    nebStatus_.state = 0;
    nebStatus_.waitRemainS = 0;
    nebStatus_.coolRemainS = 0;
    return;
  }

  const float rhCap = rhCap_[si];
  const bool rhInterlock = (!isnan(rhIn_) && (float)rhIn_ >= rhCap);
  const bool vpdAbove    = (!isnan(vpdFilt) && vpdFilt > vpdMax);
  const bool vpdInRange  = (!isnan(vpdFilt) && vpdFilt <= vpdMax);
  const uint32_t delayMs = (uint32_t)nebCfg_.delayMin * 60000UL;
  const uint32_t minOnMs = (uint32_t)nebCfg_.minOnS   * 1000UL;

  switch (nebStatus_.state) {
    case 0: // IDLE
      if (vpdAbove && !rhInterlock && !msPending(nebCooldownUntil_, now)) {
        nebVpdAboveMs_ = now;
        nebStatus_.state = 1;
      }
      break;

    case 1: // WAITING
      if (!vpdAbove || rhInterlock) {
        nebStatus_.state = 0; nebVpdAboveMs_ = 0; nebStatus_.waitRemainS = 0; break;
      }
      nebStatus_.waitRemainS = (int32_t)((delayMs - (now - nebVpdAboveMs_)) / 1000);
      if (now - nebVpdAboveMs_ >= delayMs) {
        digitalWrite(pin, HIGH);
        nebStatus_.on = true;
        nebStatus_.state = 2;
        nebActiveMs_ = now;
        nebStatus_.lastOnEpoch = (uint32_t)time(nullptr);
        nebStatus_.waitRemainS = 0;
        Serial.println(F("[NEB] Vernebler AN"));
      }
      break;

    case 2: // ACTIVE
      if (rhInterlock || (vpdInRange && (now - nebActiveMs_ >= minOnMs))) {
        digitalWrite(pin, LOW);
        nebStatus_.on = false;
        nebStatus_.state = 3;
        nebCooldownUntil_ = now + (uint32_t)nebCfg_.cooldownS * 1000UL;
        Serial.println(F("[NEB] Vernebler AUS -> Abkühlung"));
      }
      break;

    case 3: // COOLDOWN
      nebStatus_.coolRemainS = msPending(nebCooldownUntil_, now)
        ? (int32_t)((nebCooldownUntil_ - now) / 1000) : 0;
      if (!msPending(nebCooldownUntil_, now)) {
        nebStatus_.state = 0;
        nebStatus_.coolRemainS = 0;
      }
      break;
  }
}

void PlantCtrl::tickSetup() {
  const uint32_t now = millis();

  // Setup-Modus Boost bei Inaktivität beenden (auch hier, falls update() pausiert)
  if (setupMode_) {
    if (now > setupModeTimeoutMs_) {
      setupMode_ = false;
      if (tof_) {
        tof_->disable();
      }
    }
  }

  updateDoorState_(now);
  distanceTick_(now);
}

bool PlantCtrl::readClimate_(SHT41Ctrl* s, SensorTrack& tr, double& t, double& rh, uint32_t now, bool inside) {
  constexpr uint32_t HOLD_MS       = 30000; // so lange gilt der letzte Wert weiter
  constexpr uint32_t RETRY_FAST_MS = 1000;  // Leseversuche während der Überbrückung
  constexpr uint32_t RETRY_SLOW_MS = 10000; // ... und bei erkanntem Ausfall
  if (!s) { t = NAN; rh = NAN; return false; }

  const uint32_t retryMs = tr.failed ? RETRY_SLOW_MS : RETRY_FAST_MS;
  if (!s->hasError() || tr.lastTryMs == 0 || now - tr.lastTryMs >= retryMs) {
    tr.lastTryMs = now;
    float tC = NAN, h = NAN;
    if (s->read(tC, h)) {
      t = tC; rh = h;
      tr.lastOkMs = now;
      if (tr.failed || !tr.everOk) {
        if (inside) health::set_sht_in(true); else health::set_sht_out(true);
        if (!health::any_error()) health::state().message = "";
        if (tr.failed) diag::event("SENSOR", "%s liefert wieder Werte", inside ? "Innensensor" : "Aussensensor");
      }
      tr.everOk = true; tr.failed = false;
      return true;
    }
  }

  // Kein neuer Wert: kurze Aussetzer mit dem letzten Wert überbrücken, damit ein einzelner
  // Lesefehler nicht die Abluft auf 100 % reißt.
  if (tr.everOk && !tr.failed && now - tr.lastOkMs < HOLD_MS) return true;

  if (!tr.failed) {
    tr.failed = true;
    if (inside) health::set_sht_in(false, F("Klimasensor innen ausgefallen"));
    else        health::set_sht_out(false, F("Klimasensor außen ausgefallen"));
    diag::event("SENSOR", "%s ausgefallen", inside ? "Innensensor" : "Aussensensor");
  }
  t = NAN; rh = NAN;
  return false;
}

void PlantCtrl::nebulizerOff_(uint32_t now) {
  if (nebStatus_.on) {
    const int pin = lumina::pins::NEBULIZER_EN;
    if (pin >= 0) digitalWrite(pin, LOW);
    nebCooldownUntil_ = now + (uint32_t)nebCfg_.cooldownS * 1000UL;
    Serial.println(F("[NEB] Vernebler AUS (kein Klimawert)"));
  }
  nebStatus_.on = false;
  nebStatus_.state = 0;
  nebStatus_.waitRemainS = 0;
  nebStatus_.coolRemainS = 0;
  nebVpdAboveMs_ = 0;
}

void PlantCtrl::regulateExhaust_(uint32_t now, float dt_s, float baseFan, float fanMaxEff,
                                 float curVpdMin, float vpdTarget, int si) {
  const float cap = rhCap_[si]; const float hyst = rhCapHyst_[si]; const float dpGapReq = dpGapMin_[si];
  const bool dpTooNear = ((float)(tIn_ - dpIn_) < dpGapReq);
  if (humidityPriorityStrict_) {
    if (!humidityPriorityActive_) { if (dpTooNear || ((float)rhIn_ >= (cap + hyst*0.5f) && !msPending(hpCooldownUntilMs_, now))) humidityPriorityActive_ = true; }
    else if (((float)rhIn_ <= (cap - rhCapHystLow_[si])) && !dpTooNear) { humidityPriorityActive_ = false; hpCooldownUntilMs_ = now + hpCooldownMs_; }
  } else humidityPriorityActive_ = false;

  const bool moisturePanic = (rhIn_ >= rhHighThr_);
  // Lüfter blockieren wenn Außenluft feuchter (dpOut > dpIn), außer bei aktivem Feuchte-Schutz
  bool blockActive = (!moisturePanic && !humidityPriorityActive_ && blockOutsideHumid_ && (!isnan(dpIn_) && !isnan(dpOut_)) && ((float)dpOut_ >= (float)dpIn_ + dpHumidHyst_));

  // --- VPD PI-Regelung ---
  // Der Lüfter (Abluft nach außen) erhöht immer den VPD (trocknet Innenluft).
  // Regelvorzeichen: VPD zu niedrig (error < 0) -> mehr Lüfter; VPD zu hoch (error > 0) -> weniger Lüfter.
  // iTermFan_ ist der absolute Stellwunsch-Integrator (Bereich 0 .. fanMaxEff). Der Boden
  // ist 0 (Aus ist ein gültiger Regelzustand, um den VPD zu senken); die Mindestdrehzahl
  // beim Laufen setzt erst die Stellglied-Schicht applyExhaust_().
  float fanCmd = 0.0f;
  float pTerm = 0.0f;

  // Blanking nach Lüfterstart: PI einfrieren, damit der Kickstart-Luftpuls nicht in den
  // I-Term integriert wird (zusätzlich zum normalen Hold nach Tür/Moduswechsel).
  const bool piFrozen = msPending(holdUntilMs_, now) || msPending(blankUntilMs_, now);

  if (piFrozen) {
    // Während Hold/Blanking: I-Term einfrieren, Fan auf iTermFan_ (sanfter Übergang).
    // lastIUpdateMs_ wird mitgeschoben, damit das nächste I-Update nach dem Freeze nicht
    // rückwirkend die aufgestaute Frier-Zeit als dt verrechnet.
    lastIUpdateMs_ = now;
    fanCmd = clamp(iTermFan_, 0.0f, fanMaxEff);
  } else {
    const float error = (float)vpdFilt_ - vpdTarget; // positiv = VPD zu hoch
    float e = 0.0f;
    // Totband nur oberhalb des Solls: Der Lüfter kann VPD nur erhöhen, nie aktiv senken
    // (Einweg-Stellglied). Ein symmetrisches Totband lässt den Regler daher an der
    // UNTEREN Kante (target-deadband) einfrieren statt am Sollwert, weil "mehr Fan" nur
    // bis dorthin nötig ist und von dort nie überschossen wird. Verschiebt man die
    // Ruhezone auf [target .. target+deadband], liegt ihre untere Kante genau auf dem
    // Sollwert -> kein struktureller Offset mehr. Unterhalb des Solls bleibt jede
    // Abweichung unkritisch sofort korrigiert (monoton, kein Oszillationsrisiko).
    if      (error < 0.0f)       e = error;
    else if (error >  deadband_) e = error - deadband_;
    // e == 0 im (verschobenen) Totband: kein P-Eingriff

    // P-Term: reagiert jeden Zyklus proportional auf den aktuellen Fehler. Das ist
    // unkritisch (nicht-akkumulierend, kann nicht aufschaukeln).
    pTerm = -kpFan_ * e;

    // I-Term: Totzeit-getaktet statt jeden Zyklus. Die Box reagiert erst nach vielen
    // Sekunden auf eine Lüfteränderung (hohe Totzeit); ein Integrator, der jeden Zyklus
    // (~2s) nachlegt, bewertet dieselbe, noch gar nicht sichtbare Störung mehrfach nach
    // und schaukelt sich zum Sägezahn auf. Deshalb wird iTermFan_ nur alle
    // iUpdatePeriodMs_ neu bewertet; im Totband bleibt er dabei exakt erhalten (echtes
    // Halten des Arbeitspunkts statt Zerfall Richtung 0).
    if (now - lastIUpdateMs_ >= iUpdatePeriodMs_) {
      const float dtIntegral_s = (float)(now - lastIUpdateMs_) / 1000.0f;
      lastIUpdateMs_ = now;
      if (fabsf(e) >= 1e-6f) {
        const float iDelta = -kiFan_ * e * dtIntegral_s;
        const float fanRaw = iTermFan_ + pTerm + iDelta;
        const float fanClamped = clamp(fanRaw, 0.0f, fanMaxEff);
        // Anti-Windup: nur bei aktivem Integrieren (nicht im Totband)
        const bool atMax = (fanClamped >= fanMaxEff - 0.1f) && (iDelta > 0);
        const bool atMin = (fanClamped <= 0.1f)            && (iDelta < 0);
        if (!atMax && !atMin) iTermFan_ += iDelta;
        iTermFan_ = clamp(iTermFan_, 0.0f, fanMaxEff);
      }
      // e == 0 (im Totband): iTermFan_ bleibt unverändert -> Hold statt Decay.
    }

    fanCmd = clamp(iTermFan_ + pTerm, 0.0f, fanMaxEff);
  }

  // --- Feuchte-Schutz (überstimmt VPD-Regelung nach oben) ---
  if (humidityPriorityActive_ || moisturePanic || dpTooNear) {
    float ovLimit = fanMaxEff;
    if (mode_ == DayMode::NightSilent && allowSilentOv_) ovLimit = fminf(100.0f, ovLimit + 20.0f);

    float rhError = (float)rhIn_ - cap;
    float humidP  = (rhError > 0.0f) ? (rhError * 10.0f) : 0.0f;
    float dpError = dpGapReq - (float)(tIn_ - dpIn_);
    float dpP     = (dpError > 0.0f) ? (dpError * 15.0f) : 0.0f;
    float boost   = fmaxf(humidP, dpP);
    if (moisturePanic) boost = fmaxf(boost, 40.0f); // RH >= rhHighThr_: Notfall-Mindestboost

    fanCmd = fmaxf(fanCmd, clamp(baseFan + boost, baseFan, ovLimit));
  }

  // --- Temperatur-Schutz (überstimmt VPD-Regelung nach oben) ---
  if (tIn_ >= tempHighFanC_) {
    float tempBoost = tempHighFanBoost_ + (tIn_ - tempHighFanC_) * 5.0f;
    fanCmd = fmaxf(fanCmd, clamp(baseFan + tempBoost, baseFan, fanMaxEff));
  }

  // Außenluft blockiert: kein Übersteuern über baseFan
  if (blockActive) fanCmd = baseFan;

  fanCmd = clamp(fanCmd, 0.0f, fanMaxEff);

  // --- VPD-Untergrenzenschutz (überstimmt PI nach oben, analog zum Taupunktschutz) ---
  // Greift wenn VPD trotz PI-Regelung unter vpdMin fällt; blockActive verhindert
  // Eingriff wenn Außenluft feuchter ist als Innenluft.
  if (!blockActive && vpdFilt_ < curVpdMin) {
    float vpdLowErr   = curVpdMin - vpdFilt_;   // positiv wenn zu tief
    float vpdLowBoost = vpdLowErr * 80.0f;      // 80%/kPa = 8% pro 0,1 kPa unter Min
    fanCmd = fmaxf(fanCmd, clamp(baseFan + vpdLowBoost, baseFan, fanMaxEff));
  }

  fanCmd = limitRate(fanCmd, lastFanOut_, dt_s);

  if (lumina::debug::ENABLE_VPD_DEBUG && (now % 2000 < 50)) {
    Serial.printf("[VPD] Air:%.2f Leaf:%.2f(Ofs:%.2f Can:%.1fcm) Filt:%.2f Tgt:%.2f | Fan:%.1f%% (P:%.1f I:%.1f) | RH:%.1f%% T:%.1fC | HP:%d Panic:%d Block:%d\n",
                  computeVpd(tIn_, rhIn_), vpdIn_, tLeafOffset_, hCanopyCm_,
                  vpdFilt_, vpdTarget, fanCmd, pTerm, iTermFan_, rhIn_, tIn_,
                  humidityPriorityActive_, moisturePanic, blockActive);
  }

  lastFanOut_ = fanOut_ = fanCmd;
  // Sicherheits-/Feuchte-/Temperatur-Override darf die Verweilzeiten der Stellglied-
  // Schicht umgehen (force), damit der Schutz sofort greift.
  const bool exhaustForce = humidityPriorityActive_ || moisturePanic || dpTooNear || (tIn_ >= tempHighFanC_);
  applyExhaust_(fanCmd, exhaustForce, now, dt_s);
}

bool PlantCtrl::update() {
  if (!sensorIn_ || !sensorOut_ || !fan_ || !led_) return false;
  const uint32_t now = millis();
  
  // Im Setup-Modus übernimmt tickSetup() die Überwachung und das Polling
  if (!setupMode_) {
    updateDoorState_(now);
  }

  const float dt_s = (lastMs_ == 0) ? 0.0f : (float)(now - lastMs_) / 1000.0f;
  lastMs_ = now;

  updateFanLeadDaily_(); // Lead-Lüfter einmal pro Kalendertag wechseln

  {
    silentActive_ = false;
    if (silent_.enabled) {
      uint16_t y; uint8_t mo, d, hh, mi, ss;
      bool timeOk = false;
      time_t now_ts = time(nullptr);
      struct tm tmL; localtime_r(&now_ts, &tmL);
      if (tmL.tm_year >= 120) {
        hh = tmL.tm_hour; mi = tmL.tm_min; timeOk = true;
      } else if (rtc_ && rtc_->readComponents(y, mo, d, hh, mi, ss)) {
        timeOk = true;
      }
      if (timeOk) {
        auto toMin = [](uint8_t H, uint8_t M) -> int { return (int)H * 60 + (int)M; };
        const int nowMin = toMin(hh, mi);
        const int startMin = toMin(silent_.start.hour, silent_.start.minute);
        const int endMin = toMin(silent_.end.hour, silent_.end.minute);
        if (startMin <= endMin) silentActive_ = (nowMin >= startMin) && (nowMin < endMin);
        else                    silentActive_ = (nowMin >= startMin) || (nowMin < endMin);
      }
    }
  }

  const bool okIn  = readClimate_(sensorIn_,  trackIn_,  tIn_,  rhIn_,  now, true);
  const bool okOut = readClimate_(sensorOut_, trackOut_, tOut_, rhOut_, now, false);

  // Ohne laufenden Grow (oder während der Trocknung) gibt es kein VPD-Ziel -> Anzeige leeren
  if (!growActive_ || dryingMode_) { vpdTargetMin_ = NAN; vpdTargetMax_ = NAN; vpdTargetNight_ = false; }

  // Trocknung ohne Innensensor: kein 100 %-Fallback (würde die Blüten übertrocknen),
  // sondern nur regelmäßige Frischluft-Pulse auf Mindestdrehzahl.
  if (dryingMode_ && !growActive_ && !okIn) {
    vpdIn_ = NAN;
    updateDrying_(now, dt_s, false);
    distanceTick_(now);
    return true;
  }

  // Kein Innenwert: Filter zurücksetzen, damit die Regelung nach der Rückkehr des
  // Sensors mit dem echten Messwert statt mit dem alten Mittelwert beginnt.
  if (!okIn) { vpdIn_ = NAN; vpdFilt_ = NAN; dpIn_ = NAN; tLeafOffset_ = 0.0f; hCanopyCm_ = -1.0f; }

  // --- Leaf-VPD: geschätzte Blatttemperatur anhand LED-Intensität, Canopy-Position und Sensor-Höhe ---
  if (okIn) {
    bool leafVpdValid = false;
    if (lastTofMm_ > 0 && step_ != nullptr && (cabinetHeight_ == 80 || cabinetHeight_ == 100)) {
      const int cabinetInnerMm = (cabinetHeight_ == 80) ? 760 : 960;
      const float stepperMm  = step_->status().position_mm;
      const float canopyMm   = (float)cabinetInnerMm - stepperMm - 35.0f - (float)lastTofMm_;
      const float hCanopyCm  = canopyMm / 10.0f;
      const float hSensCm    = (float)(cabinetInnerMm - 330) / 10.0f; // Sensor 33cm von Decke
      const float pLed01     = currentLedPercentEffective() / 100.0f;
      const float f3Pct      = fan3_ ? fan3_->getPercent() : 0.0f;
      hCanopyCm_   = hCanopyCm;
      tLeafOffset_ = computeLeafTempOffset(pLed01, hCanopyCm - hSensCm, f3Pct, (float)rhIn_);
      vpdIn_       = computeLeafVpd(tIn_, rhIn_, tLeafOffset_);
      leafVpdValid = true;
    }
    if (!leafVpdValid) {
      // Fallback: klassischer Air-VPD (kein ToF-Signal oder Boxhöhe nicht konfiguriert)
      tLeafOffset_ = 0.0f;
      hCanopyCm_   = -1.0f;
      vpdIn_       = computeVpd(tIn_, rhIn_);
    }
  }
  if (okIn) dpIn_ = computeDewPoint(tIn_, rhIn_);
  dpOut_ = okOut ? computeDewPoint(tOut_, rhOut_) : NAN;
  if (isnan(vpdFilt_)) vpdFilt_ = vpdIn_;
  else if (emaAlpha_ <= 0.0f || emaAlpha_ >= 1.0f) vpdFilt_ = vpdIn_;
  else vpdFilt_ = emaAlpha_ * vpdIn_ + (1.0f - emaAlpha_) * vpdFilt_;

  if (!growActive_ && !dryingMode_) {
    float targetLed = 0.0f;
    if (!lastDoorClosed_ && doorActions_.lightOn) targetLed = 10.0f;
    if (led_ && (isnan(ledApplied_) || fabsf(ledOut_ - targetLed) > 0.1f)) { ledOut_ = targetLed; ledApplied_ = targetLed; led_->setPercent(targetLed); }
    if (fanOut_ != 0.0f || exhaustOn_) {
      fanOut_ = 0.0f; lastFanOut_ = 0.0f;
      applyExhaust_(0.0f, true, now, 0.0f);
    }
    if (fan3_) fan3_->setPercent(0.0f);
    if (lumina::pins::PUMP_EN >= 0) digitalWrite(lumina::pins::PUMP_EN, LOW);
    distanceTick_(now); return true;
  }

  if (dryingMode_) {
    updateDrying_(now, dt_s, true);
    distanceTick_(now); return true;
  }

  // Beide Sensoren ausgefallen: Licht und Lüfter aus, bis wieder Werte kommen.
  // Tür und Abstandsregelung laufen weiter, damit eine LED-Fahrt sauber zu Ende geht.
  if (!okIn && !okOut) {
    health::state().control_paused = true;
    fanOut_ = 0.0f; lastFanOut_ = 0.0f;
    lastIUpdateMs_ = now;
    applyExhaust_(0.0f, true, now, dt_s);
    applyCircFan_(0.0f, now);
    if (led_ && (isnan(ledApplied_) || ledApplied_ != 0.0f)) led_->setPercent(0.0f);
    ledOut_ = 0.0f; ledApplied_ = 0.0f;
    nebulizerOff_(now);
    if (!setupMode_) distanceTick_(now);
    return true;
  }

  if (okIn) detectDoorOrTransient(tIn_, rhIn_, now);

  float curLedBase = 0.0f; float curVpdMin = 0.5f, curVpdMax = 1.0f; float curFanExhMin = 20.0f, curFanExhMax = 100.0f;
  uint8_t curLightHours = 0; uint16_t curSunriseMin = 0, curSunsetMin = 0;

  if (profiMode_ && growActive_) {
    const PhaseModeSettings& p = profiPhases_[idxStage(stage_)];
    float t = (p.dayEnd > p.dayStart) ? clamp((float)((int)currentGrowDay_ + 1 - (int)p.dayStart) / (float)((int)p.dayEnd - (int)p.dayStart), 0.0f, 1.0f) : 0.0f;
    curLedBase = lerp(p.ledStart, p.ledEnd, t);
    // VPD-Rampe ab Phasenbeginn. currentGrowDay_ ist 0-basiert, dayStart 1-basiert
    // (Phasenwahl in web_ctrl nutzt day+1) -> erster Phasentag = Rampentag 0.
    const vpd_calc::VpdBand vb = vpd_calc::rampVpdBand(p.vpdMinStart, p.vpdMaxStart, p.vpdMin, p.vpdMax,
                                                        (int)currentGrowDay_ + 1 - (int)p.dayStart,
                                                        (int)p.vpdRampDays);
    curVpdMin = vb.min; curVpdMax = vb.max;
    curFanExhMin = p.fanExhaustMin; curFanExhMax = p.fanExhaustMax;
    curLightHours = p.lightHours; curSunriseMin = p.sunriseMin; curSunsetMin = p.sunsetMin;
  } else {
    curLedBase = isnan(dynamicLed_) ? 0.0f : dynamicLed_; curVpdMin = isnan(dynamicVpdMin_) ? 0.5f : dynamicVpdMin_;
    curVpdMax = isnan(dynamicVpdMax_) ? 1.0f : dynamicVpdMax_; curFanExhMin = isnan(dynamicFanExhMin_) ? 20.0f : dynamicFanExhMin_;
    curFanExhMax = isnan(dynamicFanExhMax_) ? 100.0f : dynamicFanExhMax_;
    curLightHours = dynamicLightHours_; curSunriseMin = dynamicSunriseMin_; curSunsetMin = dynamicSunsetMin_;
  }

  float ledTarget = ledOut_;
  {
    const LightSchedule* sch = &schedules_[idxStage(stage_)];
    if (sch) {
      uint16_t y; uint8_t mo, d, hh, mi, ss; bool timeOk = false;
      time_t now_ts = time(nullptr); struct tm tmL; localtime_r(&now_ts, &tmL);
      if (tmL.tm_year >= 120) { y = tmL.tm_year + 1900; mo = tmL.tm_mon + 1; d = tmL.tm_mday; hh = tmL.tm_hour; mi = tmL.tm_min; ss = tmL.tm_sec; timeOk = true; }
      else if (rtc_ && rtc_->readComponents(y, mo, d, hh, mi, ss)) timeOk = true;
      if (timeOk) {
        auto toSec = [](uint8_t H, uint8_t M, uint8_t S) -> int { return ((int)H * 60 + (int)M) * 60 + (int)S; };
        const int nowSec = toSec(hh, mi, ss); const int onSec = toSec(sch->on.hour, sch->on.minute, 0);
        const int lightHours = curLightHours ? curLightHours : 18;
        const bool alwaysOn = lightHours >= 24; // Dauerlicht: kein Aus-Zeitpunkt, kein Auf-/Untergang
        int offSec = (onSec + lightHours * 3600) % (24 * 3600);
        bool dayActive = alwaysOn ? true : (onSec <= offSec) ? (nowSec >= onSec && nowSec < offSec) : (nowSec >= onSec || nowSec < offSec);
        DayMode desired = dayActive ? DayMode::Day : (sch->use_night_silent ? DayMode::NightSilent : DayMode::Night);
        if (desired != mode_) setMode(desired);
        if (!dayActive) ledTarget = 0.0f;
        else if (alwaysOn) ledTarget = curLedBase;
        else {
          uint16_t riseMin = curSunriseMin > 0 ? curSunriseMin : sch->sunrise_minutes; uint16_t setMin = curSunsetMin > 0 ? curSunsetMin : sch->sunset_minutes;
          const int riseSec = (int)riseMin * 60; const int setSec = (int)setMin * 60;
          int sinceOn = (nowSec - onSec); if (sinceOn < 0) sinceOn += 24*3600;
          int toOff = (offSec - nowSec); if (toOff < 0) toOff += 24*3600;
          if (riseSec > 0 && sinceOn < riseSec) ledTarget = curLedBase * ((float)sinceOn / riseSec);
          else if (setSec > 0 && toOff < setSec) ledTarget = curLedBase * ((float)toOff / setSec);
          else ledTarget = curLedBase;
        }
      }
    } else ledTarget = curLedBase;
  }

  // Nacht-Absenkung: Ohne LED sinkt der Leaf-VPD strukturell (weniger Blatterwärmung, siehe
  // computeLeafTempOffset), die Pflanze transpiriert nachts kaum noch -> das Tagesziel ist
  // nachts oft gar nicht erreichbar und der Lüfter würde sich sonst unbegrenzt hochregeln.
  // Ganzes Band verschieben (nicht nur die Mitte), damit der VPD-Untergrenzenschutz
  // (curVpdMin) konsistent zur abgesenkten Zone bleibt.
  if (mode_ != DayMode::Day) {
    const float delta = nightVpdDelta_[idxStage(stage_)];
    curVpdMin = fmaxf(0.30f, curVpdMin - delta);
    curVpdMax = fmaxf(curVpdMin + 0.05f, curVpdMax - delta);
  }

  const float vpdTarget = midpoint(curVpdMin, curVpdMax);
  // Für Status/UI merken: genau das Band, nach dem jetzt geregelt wird
  vpdTargetMin_   = curVpdMin;
  vpdTargetMax_   = curVpdMax;
  vpdTargetNight_ = (mode_ != DayMode::Day) && (nightVpdDelta_[idxStage(stage_)] > 0.0f);
  float baseFan = curFanExhMin; float fanMaxEff = curFanExhMax;

  if (tIn_ > maxTemp_) ledTarget = clamp01(ledTarget - ledReducePct_);

  // Tür-Pause und Tür-Licht-Override zuerst ermitteln, damit LED und Fan3 weiter unten
  // nicht erst auf den Regelwert gesetzt werden und dann sofort wieder überschrieben werden
  // (das würde jede update()-Iteration ein kurzes Aufflackern der LED und ein Klicken des
  // Umluftlüfters verursachen).
  const bool doorPauseActive   = !lastDoorClosed_ && doorActions_.pauseControl;
  const bool doorLightOverride = !lastDoorClosed_ && doorActions_.lightOn;

  if (led_ && !doorPauseActive && !doorLightOverride) {
    ledOut_ = ledTarget;
    if (isnan(ledApplied_) || (ledTarget <= 0.0f && ledApplied_ > 0.0f) || fabsf(ledTarget - ledApplied_) >= 0.25f) { ledApplied_ = ledTarget; led_->setPercent(ledApplied_); }
  }

  const int si = idxStage(stage_);
  const float minTempPhase = minTempPhase_[si];
  if (enableTempRailing_ && tIn_ < minTempPhase) fanMaxEff = fmaxf(baseFan, fanMaxEff * minTempFanMaxScale_);

  if (silentActive_) {
    baseFan = silent_.fanExhaustMin; fanMaxEff = silent_.fanExhaustMax;
    if (lumina::pins::PUMP_EN >= 0) digitalWrite(lumina::pins::PUMP_EN, silent_.pumpEnabled ? HIGH : LOW);
  } else {
    const LightSchedule& sch = schedules_[idxStage(stage_)];
    if (lumina::pins::PUMP_EN >= 0) digitalWrite(lumina::pins::PUMP_EN, sch.pumpEnabled ? HIGH : LOW);
  }

  if (fan3_ && !doorPauseActive) {
    float f3Raw = silentActive_ ? silent_.fanCirc : ((!isnan(dynamicFanCirc_) && !profiMode_) ? dynamicFanCirc_ : globalFanCirc_);
    applyCircFan_(f3Raw, now);
  }

  if (fanMaxEff < baseFan) fanMaxEff = baseFan; if (fanMaxEff > 100.0f) fanMaxEff = 100.0f;

  if (okIn) {
    regulateExhaust_(now, dt_s, baseFan, fanMaxEff, curVpdMin, vpdTarget, si);
  } else {
    // Innensensor ausgefallen: RH/VPD unbekannt -> Abluft auf Maximum als Sicherheits-
    // Fallback. Licht, Umluft, Tür und Abstand laufen normal weiter. Der I-Anteil bleibt
    // stehen und wird nach der Rückkehr des Sensors nicht für die Ausfallzeit nachgezogen.
    fanOut_ = 100.0f; lastFanOut_ = 100.0f;
    lastIUpdateMs_ = now;
    applyExhaust_(100.0f, true, now, dt_s);
  }

  if (!lastDoorClosed_) {
    if (doorActions_.pauseControl) {
      health::state().control_paused = true;
      fanOut_ = 0.0f; lastFanOut_ = 0.0f;
      applyExhaust_(0.0f, true, now, 0.0f);
      if (fan3_) { fan3_->setPercent(0.0f); fan3WasOff_ = true; } // fan3WasOff_ sicherstellen damit Kick-Start nach Tür schließen korrekt neu startet
      ledOut_ = doorActions_.lightOn ? 10.0f : 0.0f;
      if (led_) led_->setPercent(ledOut_); ledApplied_ = ledOut_;
    } else if (doorActions_.lightOn) {
      ledOut_ = 10.0f; if (led_) led_->setPercent(10.0f); ledApplied_ = 10.0f;
    }
    if (doorActions_.pumpOff) { int pPin = lumina::pins::PUMP_EN; if (pPin >= 0) digitalWrite(pPin, LOW); }
  }
  
  // Vernebler-Steuerung
  if (okIn) updateNebulizer_(now, (float)vpdFilt_, curVpdMax, curVpdMin, si);
  else      nebulizerOff_(now); // ohne Feuchtewert nie vernebeln

  // Im Setup-Modus übernimmt tickSetup() das distanceTick_
  if (!setupMode_) {
    distanceTick_(now);
  }
  return true;
}

bool PlantCtrl::isDoorClosed_() {
  if (doorPin_ < 0) return true;
  return digitalRead(doorPin_) == LOW;
}

void PlantCtrl::updateDoorState_(uint32_t now) {
  bool closed = isDoorClosed_();
  if (closed != lastDoorClosed_) {
    if (now - doorLastChangeMs_ > 200) {
      lastDoorClosed_ = closed; doorLastChangeMs_ = now;
      diag::event("TUER", "Tuer %s", closed ? "geschlossen" : "geoeffnet");
      if (closed) {
        if (step_) step_->stop();
        if (doorActions_.approachOnClose) {
          doorTriggeredApproach_ = true;
          lastTofMm_ = -1; // Alten Messwert verwerfen: Panel stand evtl. woanders (liftPanel)
          Serial.println(F("[DOOR] Tür geschlossen -> Annäherung getriggert"));
        }
      } else {
        adjustActive_ = false; if (step_) { step_->stop(); if (doorActions_.liftPanel && growActive_) step_->moveUp(100.0f, lumina::plant::SPEED_LEVEL); }
      }
    }
  }
}

bool PlantCtrl::allowDownAdjustNow_(uint32_t now) {
  if (doorTriggeredApproach_) { doorTriggeredApproach_ = false; Serial.println(F("[CTRL] Trigger: Tür geschlossen")); return true; }
  if (pendingApproach_) { pendingApproach_ = false; Serial.println(F("[CTRL] Trigger: pendingApproach")); return true; }
  if (rtc_) {
    uint16_t y; uint8_t mo, d, hh, mi, ss;
    if (rtc_->readComponents(y, mo, d, hh, mi, ss)) {
      const LightSchedule* sch = &schedules_[idxStage(stage_)];
      if (sch && hh == sch->on.hour && mi == sch->on.minute) {
        // Nur einmal pro Sonnenaufgang auslösen: Ohne Sperre war die Bedingung die ganze
        // Minute lang wahr und hat die Annäherung bei jedem distanceTick_ neu gestartet
        // (~120x pro Morgen, jeweils inkl. step_->stop() und DIST-Logeintrag).
        const unsigned long long token = (unsigned long long)y * 100000000ULL + (unsigned long long)mo * 1000000ULL +
                                         (unsigned long long)d * 10000ULL + (unsigned long long)hh * 100ULL + mi;
        if (token != lastSunriseToken_) {
          lastSunriseToken_ = token;
          lastApproachHour_ = hh; // fällt Sunrise auf eine Zeitplan-Stunde: nicht direkt doppelt starten
          Serial.println(F("[CTRL] Trigger: Sunrise"));
          return true;
        }
      }
      for (int i = 0; i < lumina::plant::APPROACH_HOURS_COUNT; i++) {
        if (hh == lumina::plant::APPROACH_HOURS[i] && hh != lastApproachHour_) {
          lastApproachHour_ = hh;
          Serial.printf("[CTRL] Trigger: Zeitplan Stunde %d\n", hh);
          return true;
        }
      }
    }
  }
  return false;
}

float PlantCtrl::targetDistanceMm_() const {
  if (profiMode_ && growActive_) {
    const PhaseModeSettings& p = profiPhases_[idxStage(stage_)];
    float t = (p.dayEnd > p.dayStart) ? clamp((float)((int)currentGrowDay_ + 1 - (int)p.dayStart) / (float)((int)p.dayEnd - (int)p.dayStart), 0.0f, 1.0f) : 0.0f;
    return fmaxf(lumina::plant::SAFE_DIST_MM, lerp(p.distStart, p.distEnd, t));
  }
  return fmaxf(lumina::plant::SAFE_DIST_MM,
               isnan(dynamicDistMm_) ? lumina::plant::MIN_DIST_MM[idxStage(stage_)] : dynamicDistMm_);
}

void PlantCtrl::setSetupMode(bool active) {
  if (active) {
    setupModeTimeoutMs_ = millis() + 5000; // 5s Boost
    if (!setupMode_) {
      if (tof_) {
        tof_->enable(); // Einmalig aktivieren (inkl. reinit)
      }
    }
  }
  setupMode_ = active;
}

// Misst während einer LED-Fahrt. Nur ein wirklich neuer Messwert hält die Dauerfahrt am
// Leben; der zwischengespeicherte letzte Wert des Sensors zählt nicht.
bool PlantCtrl::readTofForApproach_(uint32_t now) {
  lastTofReadMs_ = now;
  int v = tof_->readRawMm();
  const uint32_t sample = tof_->sampleCount();
  const bool fresh = (sample != lastTofSample_);
  lastTofSample_ = sample;
  if (!fresh) return false;

  if (v == -2) {
    // Näher als der Messbereich: Abwärtsfahrt sofort stoppen. Erst mehrere Messungen in
    // Folge gelten als echt (Ausreißer), dann mit der unteren Messgrenze weiterrechnen,
    // damit die LED nach oben ausweicht.
    const StepperStatus st = step_->status();
    if (st.isMoving && !st.isMovingUp) step_->stop();
    if (tofTooNearCount_ < 3) tofTooNearCount_++;
    if (tofTooNearCount_ < 3) return false;
    v = TOF_MIN_CM * 10;
  } else if (v < 0) {
    return false;
  } else {
    tofTooNearCount_ = 0;
  }
  lastTofMm_ = v;
  lastValidTofMs_ = now;
  step_->jogKeepAlive();
  return true;
}

// ── Messfahrt (Kalibrierung des Abstandssensors) ─────────────────────────────

ScanError PlantCtrl::startScan(float plantTopMm) {
  namespace cal = lumina::calib;
  if (isScanning() || setupMode_) return ScanError::Busy;
  if (!tof_) return ScanError::NoTof;
  if (!step_ || !step_->status().uart_ok) return ScanError::Motor;
  if (step_->status().isHoming) return ScanError::Busy;
  if (dryingMode_) return ScanError::Drying;
  if (!lastDoorClosed_) return ScanError::Door;
  const int innerMm = lumina::plant::cabinetInnerMm(cabinetHeight_);
  if (innerMm == 0) return ScanError::Cabinet;

  const float zero = (float)(innerMm - lumina::plant::LED_TOP_GAP_MM - lumina::plant::TOF_LED_OFFSET_MM) - plantTopMm;
  if (zero - cal::SCAN_NEAR_MM < cal::SCAN_STEP_MM) return ScanError::TooTall;
  if (zero - step_->getMaxTravelMm() > cal::RANGE_MAX_MM) return ScanError::TooSmall;
  scanReqZeroMm_ = zero;
  scanStopReq_   = false;
  scanCount_     = 0;    // Punkte der vorigen Fahrt nicht mehr anzeigen
  scanTotal_     = 0;
  scanStartReq_  = true;
  return ScanError::None;
}

void PlantCtrl::scanBegin_(uint32_t now) {
  namespace cal = lumina::calib;
  scanCount_  = 0;
  scanError_  = ScanError::None;
  scanZeroMm_ = scanReqZeroMm_;
  scanGrow_   = growActive_;
  scanHomeMm_ = step_->status().position_mm;

  // Von 250 mm LED-Abstand schrittweise bis 60 mm, soweit der Fahrweg reicht
  const float maxPos = step_->getMaxTravelMm();
  const float from   = clamp(scanZeroMm_ - cal::RANGE_MAX_MM, 0.0f, maxPos);
  const float to     = clamp(scanZeroMm_ - cal::SCAN_NEAR_MM, from, maxPos);
  int steps = (int)ceilf((to - from) / cal::SCAN_STEP_MM);
  if (steps > cal::SCAN_MAX_POINTS - 1) steps = cal::SCAN_MAX_POINTS - 1;
  scanFromMm_ = from;
  scanStepMm_ = (steps > 0) ? (to - from) / (float)steps : 0.0f;
  scanTotal_  = steps + 1;
  scanLast_   = false;
  scanMismatch_ = 0;

  adjustActive_ = false;
  adjustFirstMeasure_ = true;
  adjustWaitForStop_  = false;
  step_->stop();
  tof_->enable();
  tofTooNearCount_ = 0;
  scanStartMs_    = now;
  diag::event("KALIB", "Messfahrt gestartet (%d Punkte)", scanTotal_);
  scanState_ = ScanState::Moving;
  scanStartReq_ = false;
  scanGoTo_(scanFromMm_, now);
}

void PlantCtrl::scanGoTo_(float posMm, uint32_t now) {
  scanTargetMm_   = posMm;
  scanPhaseMs_    = now;
  lastValidTofMs_ = now;
  scanState_      = ScanState::Moving;
}

void PlantCtrl::scanFinish_(ScanState st, ScanError err) {
  const float pos = step_->status().position_mm;
  if (step_->status().isMoving && lastDoorClosed_ && err != ScanError::Interrupted) step_->stop();
  tof_->disable();
  if (growActive_) {
    pendingApproach_ = true; // zurück auf den Sollabstand, bei offener Tür nach dem Schließen
  } else if (lastDoorClosed_ && err != ScanError::Interrupted && scanHomeMm_ < pos) {
    step_->moveTo(scanHomeMm_, lumina::plant::SPEED_LEVEL); // nur nach oben, also ohne Messung sicher
  }
  scanError_ = err;
  scanState_ = st;
  scanRun_   = scanRun_ + 1;
  if (st == ScanState::Done) diag::event("KALIB", "Messfahrt fertig (%d Punkte)", scanCount_);
  else                       diag::event("KALIB", "Messfahrt abgebrochen (Grund %d, %d Punkte)", (int)err, scanCount_);
}

void PlantCtrl::scanStorePoint_(float posMm) {
  // Median (sortiert einfügen) und Streuung
  float sum = 0.0f;
  for (int i = 0; i < scanN_; i++) {
    const float v = scanVals_[i];
    sum += v;
    int j = i - 1;
    while (j >= 0 && scanVals_[j] > v) { scanVals_[j + 1] = scanVals_[j]; j--; }
    scanVals_[j + 1] = v;
  }
  const float mean = sum / (float)scanN_;
  float sq = 0.0f;
  for (int i = 0; i < scanN_; i++) { const float d = scanVals_[i] - mean; sq += d * d; }

  const int m = scanN_ / 2;
  ScanPoint& p = scanPts_[scanCount_];
  p.posMm    = posMm;
  p.trueMm   = scanTrueMm_(posMm);
  p.measMm   = (scanN_ % 2) ? scanVals_[m] : 0.5f * (scanVals_[m - 1] + scanVals_[m]);
  p.spreadMm = sqrtf(sq / (float)scanN_);
  p.signal   = scanSignalSum_ / (float)scanN_;
  p.status   = scanStatus_;
  p.samples  = (uint8_t)scanN_;
  scanCount_ = scanCount_ + 1; // erst jetzt für den Webserver sichtbar
}

bool PlantCtrl::scanTick_(uint32_t now) {
  namespace cal = lumina::calib;
  if (scanStartReq_) {
    // Seit der Anfrage kann sich etwas geändert haben
    if (!lastDoorClosed_ || dryingMode_ || setupMode_) {
      scanStartReq_ = false;
      scanCount_ = 0;
      scanError_ = lastDoorClosed_ ? ScanError::Interrupted : ScanError::Door;
      scanState_ = ScanState::Failed;
      return false;
    }
    scanBegin_(now);
    return true;
  }
  if (scanState_ != ScanState::Moving && scanState_ != ScanState::Measuring) return false;

  if (!lastDoorClosed_)                          { scanFinish_(ScanState::Failed, ScanError::Door); return false; }
  if (growActive_ != scanGrow_ || dryingMode_ || setupMode_) { scanFinish_(ScanState::Failed, ScanError::Interrupted); return false; }
  if (scanStopReq_)                              { scanFinish_(ScanState::Failed, ScanError::Stopped); return false; }
  if (now - scanStartMs_ > cal::SCAN_TIMEOUT_MS) { scanFinish_(ScanState::Failed, ScanError::Timeout); return false; }

  const StepperStatus st = step_->status();

  if (scanState_ == ScanState::Moving) {
    // Jede Fahrt wird vom Sensor überwacht; nur eine frische Messung hält die Fahrt nach unten am Leben
    if (readTofForApproach_(now)) {
      const float ledMm = (float)(tof_->lastBaseMm() + lumina::plant::TOF_LED_OFFSET_MM);
      const bool  near  = tofTooNearCount_ > 0 || ledMm <= cal::SCAN_STOP_LED_MM;
      // Pflanze deutlich näher als eingegeben? Einzelne Ausreißer zählen nicht.
      const bool mismatch = scanTrueMm_(st.position_mm) - (float)tof_->lastBaseMm() > cal::SCAN_MISMATCH_MM &&
                            (float)tof_->lastBaseMm() < cal::RANGE_MAX_MM;
      scanMismatch_ = mismatch ? scanMismatch_ + 1 : 0;
      if (scanMismatch_ >= 3) { scanFinish_(ScanState::Failed, ScanError::Mismatch); return false; }
      if (near && scanTargetMm_ > st.position_mm) {
        scanLast_     = true;
        scanTargetMm_ = st.position_mm;
      }
    } else if (now - lastValidTofMs_ > 3000) {
      scanFinish_(ScanState::Failed, ScanError::NoTof);
      return false;
    }

    const float rest = scanTargetMm_ - st.position_mm;
    if (rest > 1.0f && tofTooNearCount_ == 0 && now - lastValidTofMs_ <= lumina::plant::TOF_STALE_MS) {
      if (st.isMoving && st.isMovingUp) { step_->stop(); return true; }
      if (!st.isMoving) {
        if (now == lastValidTofMs_) step_->jogDown(lumina::plant::SPEED_LEVEL); // nur direkt nach einer Messung anfahren
        else return true;
      }
      step_->setTargetSpeedHz(rest > 8.0f ? cal::SCAN_FAST_HZ : cal::SCAN_SLOW_HZ);
    } else if (rest < -1.0f) {
      if (!st.isMoving) step_->moveTo(scanTargetMm_, lumina::plant::SPEED_LEVEL);
    } else if (st.isMoving) {
      step_->stop();
    } else if (rest <= 1.0f) {
      scanState_     = ScanState::Measuring;
      scanPhaseMs_   = now;
      scanN_         = 0;
      scanSignalSum_ = 0.0f;
      scanStatus_    = 0;
      scanSample_    = tof_->sampleCount();
    }
    return true;
  }

  // Messen: LED steht
  const int v = tof_->readRawMm();
  const uint32_t sample = tof_->sampleCount();
  if (sample != scanSample_) {
    scanSample_ = sample;
    if (v >= 0) { lastTofMm_ = v; lastValidTofMs_ = now; }
    if (now - scanPhaseMs_ >= cal::SCAN_SETTLE_MS) {
      scanVals_[scanN_] = (float)tof_->lastBaseMm();
      scanN_ = scanN_ + 1;
      scanSignalSum_ += tof_->lastSignalMcps();
      scanStatus_ = tof_->lastRangeStatus();
    }
  }
  if (scanN_ < cal::SCAN_SAMPLES) {
    if (now - scanPhaseMs_ > 6000) scanFinish_(ScanState::Failed, ScanError::NoTof);
    return true;
  }
  scanStorePoint_(st.position_mm);

  if (scanLast_ || scanCount_ >= scanTotal_) scanFinish_(ScanState::Done, ScanError::None);
  else scanGoTo_(scanFromMm_ + scanStepMm_ * (float)scanCount_, now);
  return true;
}

void PlantCtrl::distanceTick_(uint32_t now) {
  if (!step_ || !tof_) return;
  if (scanTick_(now)) return;

  // Im Setup-Modus ToF auch bei offener Tür aktiv lassen für Live-Werte
  if (!isDoorClosed_() && !setupMode_) return;

  // Im Setup-Modus: Schnelles Polling ohne ständiges reinit()
  if (setupMode_) {
    static uint32_t lastFastRead = 0;
    if (now - lastFastRead >= 200) {
      lastFastRead = now;
      int v = tof_->readRawMm();
      
      // IMMER den Wert aktualisieren, auch Fehler (-1), damit die UI nicht "einfriert"
      lastTofMm_ = v; 
      
      if (v >= 0 || v == -2) { 
        lastValidTofMs_ = now; 
        if (v >= 0) setupModeTimeoutMs_ = now + 5000; 
      } else {
        // Bei Fehlern (v == -1) ggf. reinit versuchen, aber nicht zu oft
        static uint32_t lastErrorReinit = 0;
        if (now - lastErrorReinit > 2000) {
          lastErrorReinit = now;
          tof_->reinit();
        }
      }
    }
    return; // Den normalen State-Machine-Flow überspringen
  }

  uint32_t bgInterval = 30000;
  static uint8_t bgState = 0; static uint32_t bgTimer = 0;

  // Trigger verarbeiten: Falls eine Annäherung angefordert wurde, Hintergrund-Messung sofort erzwingen
  if (allowDownAdjustNow_(now)) {
    if (growActive_) {
      bool wasMoving = step_->status().isMoving;
      if (wasMoving) step_->stop(); // Aktuelle Fahrt (z.B. Hochfahren durch Tür) abbrechen
      adjustActive_        = true;
      adjustUntilMs_       = now + 60000;
      lastTofReadMs_       = 0;   // Sofortiges Lesen erzwingen
      // Wenn Motor lief oder Messwert ungültig: erst Stillstand abwarten
      adjustWaitForStop_   = (wasMoving || lastTofMm_ < 0);
      // Timeout-Fenster erst öffnen wenn Motor steht (nicht während Wartezeit)
      if (!adjustWaitForStop_) lastValidTofMs_ = now;
      adjustFirstMeasure_  = true; // EMA-Filter für neuen Zyklus zurücksetzen
      adjustHasSample_     = false; // erst nach einer frischen Messung fahren
      tofTooNearCount_     = 0;
      tof_->enable();
      // Hintergrund-Timer zurücksetzen, damit nach adjustActive wieder normal gemessen wird
      bgState = 0; lastBackgroundTofMs_ = now;
      Serial.printf("[DIST] Annäherung gestartet: Ziel=%.0fmm, growActive=%d\n", targetDistanceMm_(), growActive_);
      diag::event("DIST", "Hoehenanpassung gestartet (Ziel %.0fmm)", targetDistanceMm_());
    } else {
      Serial.println(F("[DIST] Annäherung getriggert, aber growActive=false -> ignoriert"));
    }
  }

  if (!adjustActive_ && !step_->status().isMoving) {
    if (bgState == 0) {
      if (now - lastBackgroundTofMs_ >= bgInterval) { lastBackgroundTofMs_ = now; tof_->reinit(); bgState = 1; bgTimer = now; }
    } else if (bgState == 1) {
      if (now - bgTimer >= 500) bgState = 2;
    } else if (bgState == 2) {
      int v = tof_->readRawMm(); if (v >= 0) { lastTofMm_ = v; lastValidTofMs_ = now; tofMeasVersion_++; }
      tof_->disable(); bgState = 0;
    }
  } else if (adjustActive_) {
    bgState = 0;
  }

  if (adjustActive_) {
    // Phase 1: Warten bis der Motor nach dem initialen stop() steht, dann frischen Read erzwingen
    // (Safety-Checks erst danach – Timeout-Fenster öffnet sich erst beim Motorstillstand)
    if (adjustWaitForStop_) {
      if (step_->status().isMoving) return; // noch nicht fertig abgebremst
      // Motor steht: Timeout-Fenster jetzt öffnen, Messung ungültig machen für frischen Read
      lastValidTofMs_    = now;
      lastTofMm_         = -1;
      lastTofReadMs_     = 0;
      adjustHasSample_   = false;
      adjustWaitForStop_ = false;
    }

    // Safety-Checks: Timeout oder kein gültiger Sensorwert (erst nach Motorstillstand aktiv)
    if (now - lastValidTofMs_ > 2000) { step_->stop(); adjustActive_ = false; adjustFirstMeasure_ = true; adjustWaitForStop_ = false; tof_->disable(); diag::event("DIST", "Hoehenanpassung abgebrochen (kein ToF-Wert)"); return; }
    if ((int32_t)(now - adjustUntilMs_) > 0)         { step_->stop(); adjustActive_ = false; adjustFirstMeasure_ = true; adjustWaitForStop_ = false; tof_->disable(); diag::event("DIST", "Hoehenanpassung abgebrochen (Zeitlimit)"); return; }

    // Sensor pollen
    if (now - lastTofReadMs_ >= lumina::plant::TOF_READ_INTERVAL_MS) {
      if (readTofForApproach_(now)) {
        adjustHasSample_ = true;
      } else if (now - lastValidTofMs_ > 1000 && now - lastAdjustReinitMs_ > 500) {
        lastAdjustReinitMs_ = now; // dem Sensor nach dem Neustart Zeit für eine Messung lassen
        tof_->reinit();
      }
    }

    // Noch kein gültiger Messwert -> warten (Sensor braucht nach reinit kurz)
    if (!adjustHasSample_ || lastTofMm_ < 0) return;
    // "Zu nah" gemeldet, aber noch nicht bestätigt: stehen bleiben statt mit dem alten Wert weiterzufahren
    if (tofTooNearCount_ > 0 && tofTooNearCount_ < 3) return;

    // Messwert veraltet: nicht blind weiterfahren, sondern anhalten und auf den nächsten warten
    if (now - lastValidTofMs_ > lumina::plant::TOF_STALE_MS) {
      if (step_->status().isMoving) step_->stop();
      return;
    }

    const float ledPlantMm = (float)lastTofMm_ + lumina::plant::TOF_LED_OFFSET_MM;
    const float rawErr = ledPlantMm - targetDistanceMm_();

    if (adjustFirstMeasure_) { adjustSmoothedErr_ = rawErr; adjustFirstMeasure_ = false; }
    else { adjustSmoothedErr_ = 0.4f * rawErr + 0.6f * adjustSmoothedErr_; }
    // Sicherheitsabstand erreicht: Glättung überspringen, damit die LED sofort umkehrt
    if (ledPlantMm <= lumina::plant::SAFE_DIST_MM) adjustSmoothedErr_ = rawErr;

    // Totband erreicht? -> Stopp (Verwendung des geglätteten Werts)
    // Unter dem Sicherheitsabstand gilt das Totband nicht: dort immer nach oben ausweichen
    if (ledPlantMm >= lumina::plant::SAFE_DIST_MM && fabsf(adjustSmoothedErr_) <= lumina::plant::ADJUST_HYST_MM) {
      step_->stop();
      adjustActive_       = false;
      adjustFirstMeasure_ = true; // Reset für nächstes Mal
      tof_->disable();
      Serial.printf("[DIST] Ziel erreicht (err=%.1fmm <= %.1fmm Hyst)\n", adjustSmoothedErr_, lumina::plant::ADJUST_HYST_MM);
      diag::event("DIST", "Hoehenanpassung fertig (Abweichung %.1fmm)", adjustSmoothedErr_);
      return;
    }

    // Geschwindigkeit berechnen (P-Regler auf geglättetem Fehler)
    float targetHz = clamp(fabsf(adjustSmoothedErr_) * lumina::plant::APPROACH_P_FACTOR,
                           lumina::plant::APPROACH_MIN_HZ,
                           lumina::plant::APPROACH_MAX_HZ);

    // Richtung festlegen und Fahrt starten/aktualisieren
    static float lastTargetHz = 0;
    bool speedChanged = fabsf(targetHz - lastTargetHz) > 50.0f;

    if (adjustSmoothedErr_ > 0) {
      // Zu weit weg -> runterfahren, aber nur wenn physisches Maximum noch nicht erreicht
      const float positionMm   = step_->status().position_mm;
      const float maxTravelMm  = step_->getMaxTravelMm();
      if (positionMm >= maxTravelMm - lumina::plant::ADJUST_HYST_MM) {
        // Physisches Ende erreicht, Pflanze ist zu klein -> Annäherung abbrechen
        step_->stop();
        adjustActive_       = false;
        adjustFirstMeasure_ = true;
        tof_->disable();
        Serial.printf("[DIST] Physisches Maximum erreicht (pos=%.1fmm, max=%.1fmm) -> Annäherung abgebrochen\n",
                      positionMm, maxTravelMm);
        return;
      }
      if (!step_->status().isMoving || step_->status().isMovingUp) {
        Serial.printf("[DIST] jogDown: err=%.1fmm tof=%dmm ziel=%.0fmm hz=%.0f\n",
                      adjustSmoothedErr_, lastTofMm_, targetDistanceMm_(), targetHz);
        step_->jogDown(lumina::plant::SPEED_LEVEL);
        step_->setTargetSpeedHz(targetHz);
        lastTargetHz = targetHz;
      } else if (speedChanged) {
        step_->setTargetSpeedHz(targetHz);
        lastTargetHz = targetHz;
      }
    } else {
      // Zu nah -> hochfahren
      // Am oberen Anschlag kann die LED nicht weiter nach oben fahren. Ohne diese
      // Prüfung setzt der Softlimit-Stop den Stepper auf IDLE und der nächste
      // ToF-Messwert startet denselben Jog erneut (besonders problematisch, wenn
      // der Motor nicht angeschlossen ist).
      if (step_->status().position_mm <= 0.1f) {
        step_->stop();
        adjustActive_       = false;
        adjustFirstMeasure_ = true;
        tof_->disable();
        diag::event("DIST", "Hoehenanpassung abgebrochen (oberer Anschlag, LED kann nicht weiter hochfahren)");
        return;
      }
      if (!step_->status().isMoving || !step_->status().isMovingUp) {
        Serial.printf("[DIST] jogUp: err=%.1fmm tof=%dmm ziel=%.0fmm hz=%.0f\n",
                      adjustSmoothedErr_, lastTofMm_, targetDistanceMm_(), targetHz);
        step_->jogUp(lumina::plant::SPEED_LEVEL);
        step_->setTargetSpeedHz(targetHz);
        lastTargetHz = targetHz;
      } else if (speedChanged) {
        step_->setTargetSpeedHz(targetHz);
        lastTargetHz = targetHz;
      }
    }
  }
}

void PlantCtrl::runStartupApproachBlocking() {
  if (!step_ || !tof_ || !growActive_ || !step_->status().uart_ok) return;
  tof_->enable(); delay(50);

  // Ersten gültigen Messwert abwarten
  uint32_t start = millis(); int v = -1;
  while (v < 0 && millis() - start < 5000) { v = tof_->readRawMm(); delay(100); }
  if (v < 0) { tof_->disable(); return; }
  lastTofMm_ = v; lastValidTofMs_ = millis();

  float smoothedErr = (float)lastTofMm_ + lumina::plant::TOF_LED_OFFSET_MM - targetDistanceMm_();
  bool firstRead = true;
  tofTooNearCount_ = 0;

  uint32_t loopStart = millis();
  uint32_t lastMoveMs = loopStart;
  while (millis() - loopStart < 60000) {
    step_->tick();
    if (millis() - lastTofReadMs_ >= lumina::plant::TOF_READ_INTERVAL_MS) {
      if (readTofForApproach_(millis())) {
        float rawErr = (float)lastTofMm_ + lumina::plant::TOF_LED_OFFSET_MM - targetDistanceMm_();
        if (firstRead) { smoothedErr = rawErr; firstRead = false; }
        else           { smoothedErr = 0.4f * rawErr + 0.6f * smoothedErr; }
        const float ledPlantMm = (float)lastTofMm_ + lumina::plant::TOF_LED_OFFSET_MM;
        if (ledPlantMm <= lumina::plant::SAFE_DIST_MM) smoothedErr = rawErr;

        if (ledPlantMm >= lumina::plant::SAFE_DIST_MM && fabsf(smoothedErr) <= lumina::plant::ADJUST_HYST_MM) { step_->stop(); break; }

        float hz = clamp(fabsf(smoothedErr) * lumina::plant::APPROACH_P_FACTOR,
                         lumina::plant::APPROACH_MIN_HZ, lumina::plant::APPROACH_MAX_HZ);
        if (smoothedErr > 0) {
          if (!step_->status().isMoving || step_->status().isMovingUp) step_->jogDown(lumina::plant::SPEED_LEVEL);
          step_->setTargetSpeedHz(hz);
        } else {
          // Wie in der laufenden Regelung: am oberen Anschlag nicht fortlaufend
          // denselben Jog neu starten, wenn der Antrieb nicht fahren kann.
          if (step_->status().position_mm <= 0.1f) { step_->stop(); break; }
          if (!step_->status().isMoving || !step_->status().isMovingUp) step_->jogUp(lumina::plant::SPEED_LEVEL);
          step_->setTargetSpeedHz(hz);
        }
      }
    }
    if (step_->status().isMoving) lastMoveMs = millis();
    else if (!firstRead) {
      // Nach einem Stopp wegen "zu nah" noch bis zu 1 s auf die Bestätigung warten
      const bool nearPending = tofTooNearCount_ > 0 && tofTooNearCount_ < 3;
      if (!nearPending || millis() - lastMoveMs > 1000) break;
    }
    delay(5);
  }
  tof_->disable();
}
