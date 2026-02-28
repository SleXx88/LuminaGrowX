// ==============================
// Datei: lib/plant_ctrl/plant_ctrl.cpp
// ==============================

#include "plant_ctrl.h"
#include "../../include/lumina_config.h" // zentrale Defaults/Parameter
#include "../../include/health.h"
#include <math.h>
#include <time.h>

using namespace plant_ctrl;
using vpd_calc::computeVpd;
using vpd_calc::computeDewPoint;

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
  lastFanOut_ = fanOut_ = profiPhases_[idxStage(stage_)].fanExhaustMin;
  // LED auf Basiswert setzen
  ledOut_ = profiPhases_[idxStage(stage_)].ledStart;
  if (led_) { led_->setPercent(ledOut_); ledApplied_ = ledOut_; }
  initialApproachDone_ = false;
  doorTriggeredApproach_ = false;
}

void PlantCtrl::setStage(vpd_calc::GrowthStage s) {
  stage_ = s;
  holdUntilMs_ = millis() + modeHoldMs_;
}

void PlantCtrl::setMode(DayMode m) {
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
  setDeadband(p.deadband_kPa);
  setRateLimit(p.rate_limit_pct_s);
  setSmoothingAlpha(p.ema_alpha);

  setOutsideHumidBlock(p.outside_humid_block, p.dp_hysteresis_C);

  setHumidityOverride(p.rh_high_thr, p.dew_gap_min_C, p.allow_silent_override, p.humid_boost_pct);
  setMaxTemperature(p.max_temp_C);
  setOverTempReduction(p.led_reduce_pct);
  setTempHighFanBoost(p.temp_high_fan_C, p.temp_high_fan_boost);
  setDoorDetection(p.door_dRh, p.door_dT, p.door_hold_ms);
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

  minTempPhase_[0] = p.seedling_min_tempC;
  minTempPhase_[1] = p.vegetative_min_tempC;
  minTempPhase_[2] = p.flowering_min_tempC;
  minTempFanMaxScale_ = p.minTemp_fanMax_scale;
  humidityPriorityStrict_ = p.humidity_priority_strict;
  hpCooldownMs_ = p.hp_cooldown_ms;
}

float PlantCtrl::limitRate(float tgt, float last, float dt_s) const {
  const float maxDelta = rateLimitPctPerS_ * (dt_s > 0 ? dt_s : 0.0f);
  const float lo = last - maxDelta;
  const float hi = last + maxDelta;
  return clamp(tgt, lo, hi);
}

void PlantCtrl::detectDoorOrTransient(float t_now, float rh_now, uint32_t now_ms) {
  if (!isnan(prevTIn_) && !isnan(prevRhIn_)) {
    const float dT  = fabsf(t_now - prevTIn_);
    const float dRh = fabsf(rh_now - prevRhIn_);
    if (dT >= doorDeltaT_ || dRh >= doorDeltaRh_) {
      if (now_ms + doorHoldMs_ > holdUntilMs_) holdUntilMs_ = now_ms + doorHoldMs_;
    }
  }
  prevTIn_ = t_now;
  prevRhIn_ = rh_now;
}

void PlantCtrl::updateFanSignFromDewpoints() {
  // Passive Zuluft unten, Abluft oben: Mehr Lüfter -> Innenklima nähert sich Außenklima
  // Außen feuchter (dpOut > dpIn): Mehr Lüfter -> RH steigt -> VPD sinkt -> fanSign +1
  // Außen trockener (dpOut < dpIn): Mehr Lüfter -> RH sinkt -> VPD steigt -> fanSign -1
  float gap = (float)(dpOut_ - dpIn_);
  if (gap > dpHumidHyst_)       fanSign_ = +1; // außen feuchter: Lüfter senkt VPD
  else if (gap < -dpHumidHyst_) fanSign_ = -1; // außen trockener: Lüfter erhöht VPD
  // In der Hysterese-Zone: Vorzeichen beibehalten, um Schwingungen zu vermeiden
}

void PlantCtrl::setDryingMode(bool active) {
  dryingMode_ = active;
}

void PlantCtrl::setProfiMode(bool active) {
  if (profiMode_ != active) {
    profiMode_ = active;
    Serial.printf("[CTRL] Profi-Modus gewechselt auf: %s -> Annäherung getriggert\n", active ? "AN" : "AUS");
    triggerApproach();
  }
}

void PlantCtrl::triggerApproach() {
  if (!growActive_ || !lastDoorClosed_) return;
  pendingApproach_ = true;
}

void PlantCtrl::setGrowActive(bool active) {
  if (active) {
    if (!growActive_) {
      Serial.println(F("[CTRL] Grow gestartet -> Initial-Annäherung"));
      growActive_ = true; // Zuerst auf true setzen, damit triggerApproach() greift
      triggerApproach();
    } else {
      growActive_ = true;
    }
  } else if (!active && growActive_) {
    // Wenn Grow beendet wird: LED nach oben fahren
    adjustActive_ = false;
    // Dynamische Einstellungen zurücksetzen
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
      step_->goTop(lumina::plant::SPEED_LEVEL);
    }
    growActive_ = false;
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

bool PlantCtrl::update() {
  if (!sensorIn_ || !sensorOut_ || !fan_ || !led_) return false;

  const uint32_t now = millis();
  
  // Tür-Status IMMER aktualisieren (für UI und Sicherheit)
  updateDoorState_(now);

  const float dt_s = (lastMs_ == 0) ? 0.0f : (float)(now - lastMs_) / 1000.0f;
  lastMs_ = now;

  // 0) Globaler Silent-Modus Status aktualisieren
  {
    silentActive_ = false;
    if (silent_.enabled) {
      uint16_t y; uint8_t mo, d, hh, mi, ss;
      bool timeOk = false;
      time_t now_ts = time(nullptr);
      struct tm tmL;
      localtime_r(&now_ts, &tmL);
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

  // 1) Sensoren lesen mit Backoff bei Fehlern
  // Retry-Intervalle für defekte Sensoren
  static uint32_t lastRetryIn = 0;
  static uint32_t lastRetryOut = 0;
  const uint32_t RETRY_MS = 10000; // alle 10s versuchen, falls Sensor weg

  float tC_in = NAN, rh_in = NAN;
  float tC_out = NAN, rh_out = NAN;
  bool okIn = false, okOut = false;

  // Sensor Innen
  if (sensorIn_) {
    if (!sensorIn_->hasError() || (now - lastRetryIn > RETRY_MS)) {
      if (sensorIn_->read(tC_in, rh_in)) {
        tIn_ = tC_in; rhIn_ = rh_in;
        okIn = true;
        lastRetryIn = now;
      } else {
        lastRetryIn = now;
      }
    } else {
      tIn_ = NAN; rhIn_ = NAN;
    }
  }

  // Sensor Außen
  if (sensorOut_) {
    if (!sensorOut_->hasError() || (now - lastRetryOut > RETRY_MS)) {
      if (sensorOut_->read(tC_out, rh_out)) {
        tOut_ = tC_out; rhOut_ = rh_out;
        okOut = true;
        lastRetryOut = now;
      } else {
        lastRetryOut = now;
      }
    } else {
      tOut_ = NAN; rhOut_ = NAN;
    }
  }

  if (!okIn && !okOut) {
    if (fan_) fan_->setPercent(0.0f);
    if (fan2_) fan2_->setPercent(0.0f);
    if (fan3_) fan3_->setPercent(0.0f);
    if (led_) led_->setPercent(0.0f);
    vpdIn_ = NAN; 
    return true; 
  }

  // Wenn weder Grow noch Trocknung aktiv: Alle Hardware deaktivieren (außer Tür-Overrides)
  if (!growActive_ && !dryingMode_) {
    vpdIn_ = computeVpd(tIn_, rhIn_);
    dpIn_  = computeDewPoint(tIn_, rhIn_);
    dpOut_ = computeDewPoint(tOut_, rhOut_);
    if (isnan(vpdFilt_)) vpdFilt_ = vpdIn_;
    else if (emaAlpha_ > 0.0f && emaAlpha_ < 1.0f) vpdFilt_ = emaAlpha_ * vpdIn_ + (1.0f - emaAlpha_) * vpdFilt_;
    else vpdFilt_ = vpdIn_;

    // Zielwerte im Standby
    float targetLed = 0.0f;
    if (!lastDoorClosed_ && doorActions_.lightOn) {
      targetLed = 10.0f; // Arbeitslicht
    }

    // LED anpassen falls nötig
    if (led_ && (isnan(ledApplied_) || fabsf(ledOut_ - targetLed) > 0.1f)) {
      ledOut_ = targetLed;
      ledApplied_ = targetLed;
      led_->setPercent(targetLed);
      if (targetLed > 0) Serial.println(F("[CTRL] Standby: Arbeitslicht EIN (10%)"));
      else Serial.println(F("[CTRL] Standby: Hardware deaktiviert"));
    }

    // Lüfter im Standby immer AUS
    if (fanOut_ != 0.0f) {
      fanOut_ = 0.0f;
      if (fan_) fan_->setPercent(0.0f);
      if (fan2_) fan2_->setPercent(0.0f);
      if (fan3_) fan3_->setPercent(0.0f);
      lastFanOut_ = 0.0f;
    }

    // Pumpe ggf. AUS override
    if (!lastDoorClosed_ && doorActions_.pumpOff) {
      int pPin = lumina::pins::PUMP_EN;
      if (pPin >= 0) digitalWrite(pPin, LOW);
    }

    distanceTick_(now);
    return true;
  }

  // Trocknungsmodus: Einfache Regelung für 45-55% RH, LED 0%, min. 20% Lüfter
  if (dryingMode_) {
    vpdIn_ = computeVpd(tIn_, rhIn_);
    dpIn_  = computeDewPoint(tIn_, rhIn_);
    dpOut_ = computeDewPoint(tOut_, rhOut_);
    if (isnan(vpdFilt_)) vpdFilt_ = vpdIn_;
    else if (emaAlpha_ > 0.0f && emaAlpha_ < 1.0f) vpdFilt_ = emaAlpha_ * vpdIn_ + (1.0f - emaAlpha_) * vpdFilt_;
    else vpdFilt_ = vpdIn_;

    ledOut_ = lumina::drying::LED_PERCENT;
    led_->setPercent(ledOut_);
    ledApplied_ = ledOut_;

    const float targetRhMin = lumina::drying::TARGET_RH_MIN;
    const float targetRhMax = lumina::drying::TARGET_RH_MAX;
    const float fanMin = lumina::drying::FAN_MIN_PERCENT;
    const float fanMax = lumina::drying::FAN_MAX_PERCENT;

    float fanCmd = fanMin;
    if (rhIn_ < targetRhMin) {
      fanCmd = fanMin;
    } else if (rhIn_ > targetRhMax) {
      fanCmd = fanMax;
    } else {
      float ratio = (rhIn_ - targetRhMin) / (targetRhMax - targetRhMin);
      fanCmd = fanMin + ratio * (fanMax - fanMin);
    }

    fanCmd = limitRate(fanCmd, lastFanOut_, dt_s);
    lastFanOut_ = fanOut_ = fanCmd;
    fan_->setPercent(fanOut_);
    if (fan2_) fan2_->setPercent(fanOut_);
    if (fan3_) fan3_->setPercent(0.0f); // LED Lüfter aus bei Trocknung
    
    distanceTick_(now);
    return true;
  }

  // 2) VPD (innen) & Taupunkte
  vpdIn_ = computeVpd(tIn_, rhIn_);
  dpIn_  = computeDewPoint(tIn_, rhIn_);
  dpOut_ = computeDewPoint(tOut_, rhOut_);
  if (isnan(vpdFilt_)) {
    vpdFilt_ = vpdIn_;
  } else if (emaAlpha_ <= 0.0f || emaAlpha_ >= 1.0f) {
    vpdFilt_ = vpdIn_;
  } else {
    vpdFilt_ = emaAlpha_ * vpdIn_ + (1.0f - emaAlpha_) * vpdFilt_;
  }

  // 3) Tür-/Transienten-Erkennung
  detectDoorOrTransient(tIn_, rhIn_, now);

  // 4) Parameter-Berechnung (Profi-Modus oder Dynamisch)
  float curLedBase = 0.0f;
  float curVpdMin = 0.0f, curVpdMax = 0.0f;
  float curFanExhMin = 0.0f, curFanExhMax = 0.0f;
  uint8_t curLightHours = 0;
  uint16_t curSunriseMin = 0, curSunsetMin = 0;

  if (profiMode_ && growActive_) {
    // Profi-Modus: Interpolation basierend auf NVS-Werten
    const PhaseModeSettings& p = profiPhases_[idxStage(stage_)];
    float t = 0.0f;
    if (p.dayEnd > p.dayStart) {
      t = (float)(currentGrowDay_ - p.dayStart) / (float)(p.dayEnd - p.dayStart);
      if (t < 0) t = 0; if (t > 1) t = 1;
    }
    curLedBase    = lerp(p.ledStart, p.ledEnd, t);
    curVpdMin     = p.vpdMin; // VPD ist oft fest pro Phase, aber wir könnten es auch lerpen
    curVpdMax     = p.vpdMax;
    curFanExhMin  = p.fanExhaustMin;
    curFanExhMax  = p.fanExhaustMax;
    curLightHours = p.lightHours;
    curSunriseMin = p.sunriseMin;
    curSunsetMin  = p.sunsetMin;
  } else {
    // Dynamischer Modus (JSON)
    curLedBase    = isnan(dynamicLed_) ? 0.0f : dynamicLed_;
    curVpdMin     = isnan(dynamicVpdMin_) ? 0.5f : dynamicVpdMin_;
    curVpdMax     = isnan(dynamicVpdMax_) ? 1.0f : dynamicVpdMax_;
    curFanExhMin  = isnan(dynamicFanExhMin_) ? 20.0f : dynamicFanExhMin_;
    curFanExhMax  = isnan(dynamicFanExhMax_) ? 100.0f : dynamicFanExhMax_;
    curLightHours = dynamicLightHours_;
    curSunriseMin = dynamicSunriseMin_;
    curSunsetMin  = dynamicSunsetMin_;
  }

  float ledTarget = ledOut_;
  {
    const LightSchedule* sch = &schedules_[idxStage(stage_)];
    if (sch) {
      uint16_t y; uint8_t mo, d, hh, mi, ss;
      bool timeOk = false;
      time_t now_ts = time(nullptr);
      struct tm tmL;
      localtime_r(&now_ts, &tmL);
      if (tmL.tm_year >= 120) {
        y = tmL.tm_year + 1900; mo = tmL.tm_mon + 1; d = tmL.tm_mday; hh = tmL.tm_hour; mi = tmL.tm_min; ss = tmL.tm_sec;
        timeOk = true;
      } 
      else if (rtc_ && rtc_->readComponents(y, mo, d, hh, mi, ss)) {
        timeOk = true;
      }

      if (timeOk) {
        auto toSec = [](uint8_t H, uint8_t M, uint8_t S) -> int { return ((int)H * 60 + (int)M) * 60 + (int)S; };
        const int nowSec = toSec(hh, mi, ss);
        const int onSec  = toSec(sch->on.hour, sch->on.minute, 0);
        int offSec = toSec(sch->off.hour, sch->off.minute, 0);
        
        if (curLightHours > 0) {
          offSec = (onSec + (int)curLightHours * 3600) % (24 * 3600);
        }

        bool dayActive;
        if (onSec <= offSec) dayActive = (nowSec >= onSec) && (nowSec < offSec);
        else                 dayActive = (nowSec >= onSec) || (nowSec < offSec);

        DayMode desired = dayActive ? DayMode::Day : (sch->use_night_silent ? DayMode::NightSilent : DayMode::Night);
        if (desired != mode_) {
          setMode(desired);
        }

        if (!dayActive) {
          ledTarget = 0.0f;
        } else {
          uint16_t riseMin = curSunriseMin > 0 ? curSunriseMin : sch->sunrise_minutes;
          uint16_t setMin  = curSunsetMin > 0 ? curSunsetMin : sch->sunset_minutes;

          const int riseSecTotal = (int)riseMin * 60;
          const int setSecTotal  = (int)setMin  * 60;
          int sinceOnSec = (nowSec - onSec); if (sinceOnSec < 0) sinceOnSec += 24*3600;
          int toOffSec   = (offSec - nowSec); if (toOffSec   < 0) toOffSec   += 24*3600;
          bool inRise = (riseSecTotal > 0) && (sinceOnSec >= 0) && (sinceOnSec <  riseSecTotal);
          bool inSet  = (setSecTotal  > 0) && (toOffSec   > 0) && (toOffSec   <= setSecTotal);
          if (inRise) {
            float f = (float)sinceOnSec / (float)riseSecTotal; if (f < 0) f = 0; if (f > 1) f = 1;
            ledTarget = curLedBase * f;
          } else if (inSet) {
            float f = (float)toOffSec / (float)setSecTotal; if (f < 0) f = 0; if (f > 1) f = 1;
            ledTarget = curLedBase * f;
          } else {
            ledTarget = curLedBase;
          }
        }
      }
    } else {
      ledTarget = curLedBase;
    }
  }

  // 4b) Basiswerte für Regelung laden
  const float vpdTarget = midpoint(curVpdMin, curVpdMax);
  float baseFan   = curFanExhMin;
  float fanMaxEff = curFanExhMax;

  // 5) LED-Reduktion bei Übertemperatur
  if (tIn_ > maxTemp_) {
    ledTarget = clamp01(ledTarget - ledReducePct_);
  }
  if (led_) {
    ledOut_ = ledTarget;
    const bool forceOff = (!isnan(ledApplied_) && ledTarget <= 0.0f && ledApplied_ > 0.0f);
    if (isnan(ledApplied_) || forceOff || fabsf(ledTarget - ledApplied_) >= 0.25f) {
      ledApplied_ = ledTarget;
      led_->setPercent(ledApplied_);
    }
  }

  // Temperatur-Leitplanken
  const int si = idxStage(stage_);
  const float minTempPhase = minTempPhase_[si];
  if (tIn_ < minTempPhase) {
    fanMaxEff = fmaxf(baseFan, fanMaxEff * minTempFanMaxScale_);
  } else if (tIn_ >= (minTempPhase + 0.5f)) {
    // Falls wir ein dynamisches Max haben, bleibt das erhalten, sonst Default
    if (isnan(dynamicFanExhMax_) && !profiMode_) {
       // Fallback auf globale Defaults
       fanMaxEff = lumina::defaults::PHASE_MODE[si][0].fanExhaustMax;
    }
  }

  // --- GLOBALER SILENT MODUS OVERRIDE ---
  if (silentActive_) {
    baseFan = silent_.fanExhaustMin;
    fanMaxEff = silent_.fanExhaustMax;
    if (lumina::pins::PUMP_EN >= 0) {
      digitalWrite(lumina::pins::PUMP_EN, silent_.pumpEnabled ? HIGH : LOW);
    }
  } else {
    // Normal logic
    const LightSchedule& sch = schedules_[idxStage(stage_)];
    if (lumina::pins::PUMP_EN >= 0) {
      digitalWrite(lumina::pins::PUMP_EN, sch.pumpEnabled ? HIGH : LOW);
    }
    // baseFan und fanMaxEff wurden bereits oben initialisiert
  }

  // Gemeinsame Umluft-Logik (Kickstart & Skalierung)
  if (fan3_) {
    float f3Raw = silentActive_ ? silent_.fanCirc : 
                  ((!isnan(dynamicFanCirc_) && !profiMode_) ? dynamicFanCirc_ : globalFanCirc_);
    
    float f3Effective = 0.0f;
    if (f3Raw > 0.5f) {
      if (fan3WasOff_) {
        fan3KickUntilMs_ = now + 2000;
        fan3WasOff_ = false;
        Serial.println(F("[FAN3] Kickstart (50%) gestartet"));
      }
      if (now < fan3KickUntilMs_) {
        f3Effective = 50.0f;
      } else {
        // Skalierung: 1% UI -> 20.8% PWM, 100% UI -> 100% PWM
        f3Effective = 20.0f + (f3Raw * 0.8f);
      }
    } else {
      fan3WasOff_ = true;
      fan3KickUntilMs_ = 0;
      f3Effective = 0.0f;
    }
    fan3_->setPercent(f3Effective);
  }

  if (fanMaxEff < baseFan) fanMaxEff = baseFan;
  if (fanMaxEff > 100.0f)  fanMaxEff = 100.0f;

  // Priorität 1: Schimmelprävention (Humidity-Priority)
  const float cap   = rhCap_[si];
  const float hyst  = rhCapHyst_[si];
  const float band  = fmaxf(0.0f, hyst * 0.5f);
  const float dpGapReq = dpGapMin_[si];
  const bool dpTooNear = ((float)(tIn_ - dpIn_) < dpGapReq);

  if (humidityPriorityStrict_) {
    if (!humidityPriorityActive_) {
      if (dpTooNear) {
        humidityPriorityActive_ = true;
      } else {
        if ((float)rhIn_ >= (cap + band) && millis() >= hpCooldownUntilMs_) {
          humidityPriorityActive_ = true;
        }
      }
    }
    if (humidityPriorityActive_) {
      if (((float)rhIn_ <= (cap - band)) && !dpTooNear) {
        humidityPriorityActive_ = false;
        hpCooldownUntilMs_ = millis() + hpCooldownMs_;
      }
    }
  } else {
    humidityPriorityActive_ = false;
  }

  // 6) Außen feuchter -> Lüfter blockieren (Sicherheitsfeature)
  const bool heatEmergency = (tIn_ > (maxTemp_ + 0.5f));
  const bool moisturePanic = (rhIn_ >= rhHighThr_);
  const double dewGapIn    = tIn_ - dpIn_;
  bool blockActive = false;
  
  if (!heatEmergency && !moisturePanic && blockOutsideHumid_ && (!isnan(dpIn_) && !isnan(dpOut_)) && ((float)dpOut_ >= (float)dpIn_ + dpHumidHyst_)) {
    blockActive = true;
  }

  // 7) Regelung & Overrides
  updateFanSignFromDewpoints(); // Immer aktuell halten
  
  float fanCmd = baseFan + iTermFan_;
  bool overrideActive = false;

  // 9) PI-Regelung (Normalbetrieb)
  if (now >= holdUntilMs_) {
    const float vpdRange = fmaxf(0.0f, curVpdMax - curVpdMin);
    const float localDeadband = fminf(deadband_, 0.5f * vpdRange);
    const float error = (float)vpdFilt_ - vpdTarget;
    float e = 0.0f;
    if      (error >  localDeadband) e = error - localDeadband;
    else if (error < -localDeadband) e = error + localDeadband;
    else e = 0.0f;

    // PI-Berechnung
    float pTerm = (float)fanSign_ * kpFan_ * e;
    const float iDelta = ((float)fanSign_) * kiFan_ * e * dt_s;
    
    float preClamp = baseFan + iTermFan_ + pTerm + iDelta;
    float clamped  = clamp(preClamp, baseFan, fanMaxEff);
    
    if (fabsf(preClamp - clamped) < 1e-3f) {
      iTermFan_ += iDelta; 
      if (iTermFan_ >  20.0f) iTermFan_ =  20.0f;
      if (iTermFan_ < -20.0f) iTermFan_ = -20.0f;
    } else {
      iTermFan_ *= 0.98f; 
    }
    fanCmd = clamped;
  } else {
    iTermFan_ *= 0.995f;
  }

  // Override 1: Schimmelprävention (Humidity-Priority)
  if (humidityPriorityActive_) {
    float overshootRH = (float)rhIn_ - cap; if (overshootRH < 0.0f) overshootRH = 0.0f;
    float overshootDP = dpGapReq - (float)(tIn_ - dpIn_); if (overshootDP < 0.0f) overshootDP = 0.0f;
    const float wRH = 1.2f;
    const float wDP = 2.0f;
    float targetFan = baseFan + (wRH * overshootRH) + (wDP * overshootDP);

    float maxLimit = fanMaxEff;
    if (mode_ == DayMode::NightSilent && allowSilentOv_) {
      maxLimit = fminf(100.0f, maxLimit + 20.0f);
    }
    if (silentActive_ && maxLimit > silent_.fanExhaustMax) maxLimit = silent_.fanExhaustMax;

    if (maxLimit < baseFan) maxLimit = baseFan;
    fanCmd = fmaxf(fanCmd, clamp(targetFan, baseFan, maxLimit));
    overrideActive = true;
  }

  // Override 2: Feuchte-Notfall (Moisture Panic)
  if (moisturePanic || dewGapIn <= dewGapMinC_) {
    float maxLimit = fanMaxEff;
    if (mode_ == DayMode::NightSilent && allowSilentOv_) {
      maxLimit = fminf(100.0f, maxLimit + 20.0f);
    }
    if (silentActive_ && maxLimit > silent_.fanExhaustMax) maxLimit = silent_.fanExhaustMax;
    fanCmd = fmaxf(fanCmd, clamp(baseFan + humidBoost_, baseFan, maxLimit));
    overrideActive = true;
  }

  // Override 3: Temperatur-Notfall
  if (tIn_ >= tempHighFanC_ || heatEmergency) {
    fanCmd = fmaxf(fanCmd, clamp(baseFan + tempHighFanBoost_, baseFan, fanMaxEff));
    overrideActive = true;
  }

  // Anwendung der Außenfeuchte-Sperre (nur wenn kein Notfall)
  if (blockActive) {
    fanCmd = clamp(15.0f, baseFan, fanMaxEff);
  }

  // Finale Begrenzung & Rampe
  fanCmd = clamp(fanCmd, baseFan, fanMaxEff);
  fanCmd = limitRate(fanCmd, lastFanOut_, dt_s); 

  lastFanOut_ = fanOut_ = fanCmd;
  fan_->setPercent(fanOut_);
  if (fan2_) fan2_->setPercent(fanOut_);

  // --- 10) Finale Tür-Maßnahmen (überschreibt alle vorherigen Berechnungen) ---
  if (!lastDoorClosed_) {
    if (doorActions_.pauseControl) {
      health::state().control_paused = true;
      
      // Lüfter aus
      fanOut_ = 0.0f;
      if (fan_) fan_->setPercent(0.0f);
      if (fan2_) fan2_->setPercent(0.0f);
      if (fan3_) fan3_->setPercent(0.0f);
      lastFanOut_ = 0.0f;

      // LED: Arbeitslicht 10% oder AUS
      if (doorActions_.lightOn) {
        ledOut_ = 10.0f;
        if (led_) led_->setPercent(10.0f);
        ledApplied_ = 10.0f;
      } else {
        ledOut_ = 0.0f;
        if (led_) led_->setPercent(0.0f);
        ledApplied_ = 0.0f;
      }
    } else {
      // Nicht pausiert, aber ggf. Arbeitslicht an
      if (doorActions_.lightOn) {
        ledOut_ = 10.0f;
        if (led_) led_->setPercent(10.0f);
        ledApplied_ = 10.0f;
      }
    }
    
    // Pumpe AUS override
    if (doorActions_.pumpOff) {
      int pPin = lumina::pins::PUMP_EN;
      if (pPin >= 0) digitalWrite(pPin, LOW);
    }
  }

  {
    static uint32_t dbgLastMs = 0;
    if (now - dbgLastMs >= 3000) {
      dbgLastMs = now;
      if (lumina::debug::ENABLE_CTRL_DEBUG) {
        Serial.printf("[CTRL] Silent:%d Fan:%.1f Max:%.1f Pump:%d DoorPaused:%d\n",
          (int)silentActive_, fanOut_, fanMaxEff, (int)(digitalRead(lumina::pins::PUMP_EN)==HIGH),
          (int)(!lastDoorClosed_ && doorActions_.pauseControl));
      }
    }
  }
  distanceTick_(now);
  return true;
}

bool PlantCtrl::isDoorClosed_() {
  if (doorPin_ < 0) return true;
  return digitalRead(doorPin_) == LOW;
}

static inline unsigned long long makeTokenYMDHM(int y, int m, int d, int hh, int mm) {
  unsigned long long Y = (unsigned long long)y;
  unsigned long long M = (unsigned long long)m;
  unsigned long long D = (unsigned long long)d;
  unsigned long long H = (unsigned long long)hh;
  unsigned long long Min = (unsigned long long)mm;
  return (((Y*100ULL + M)*100ULL + D)*100ULL + H)*100ULL + Min;
}

void PlantCtrl::updateDoorState_(uint32_t now) {
  bool closed = isDoorClosed_();
  if (closed != lastDoorClosed_) {
    if (now - doorLastChangeMs_ > 200) {
      lastDoorClosed_ = closed;
      doorLastChangeMs_ = now;
      if (closed) {
        Serial.println(F("[DOOR] geschlossen (stabil)"));
        if (step_) step_->stop(); // Eventuelles Hochfahren stoppen
        if (lumina::plant::AUTO_APPROACH_DOOR) {
          doorTriggeredApproach_ = true;
        }
      } else {
        Serial.println(F("[DOOR] offen"));
        adjustActive_ = false;
        if (step_) {
          step_->stop();
          // Wenn konfiguriert: LED-Panel 10cm anheben (nur wenn Grow gestartet)
          if (doorActions_.liftPanel && growActive_) {
            Serial.println(F("[CTRL] Tür offen -> LED-Panel 10cm anheben"));
            step_->moveUp(100.0f, lumina::plant::SPEED_LEVEL);
          }
        }
      }
    }
  }
}

bool PlantCtrl::allowDownAdjustNow_(uint32_t now) {
  if (doorTriggeredApproach_) {
    doorTriggeredApproach_ = false;
    Serial.println(F("[CTRL] Annäherung durch Tür-Schließen getriggert"));
    return true;
  }
  
  if (pendingApproach_) {
    pendingApproach_ = false;
    Serial.println(F("[CTRL] Annäherung durch System-Event (Start/Update) getriggert"));
    return true;
  }

  if (rtc_) {
    uint16_t y; uint8_t mo, d, hh, mi, ss;
    if (rtc_->readComponents(y, mo, d, hh, mi, ss)) {
      const LightSchedule* sch = &schedules_[idxStage(stage_)];
      if (sch) {
        unsigned long long token = makeTokenYMDHM(y, mo, d, hh, mi);
        if (hh == sch->on.hour  && mi == sch->on.minute  && token != lastSunriseToken_) { 
          lastSunriseToken_ = token; 
          if (lumina::plant::AUTO_APPROACH_SUNRISE) return true; 
        }
        if (hh == sch->off.hour && mi == sch->off.minute && token != lastSunsetToken_)  { 
          lastSunsetToken_  = token; 
          if (lumina::plant::AUTO_APPROACH_SUNSET) return true; 
        }
      }
      if (hh != lastApproachHour_) {
        bool isTargetHour = false;
        for (int i = 0; i < lumina::plant::APPROACH_HOURS_COUNT; i++) {
          if (hh == lumina::plant::APPROACH_HOURS[i]) { isTargetHour = true; break; }
        }
        lastApproachHour_ = hh;
        if (isTargetHour && lumina::plant::AUTO_APPROACH_PERIODIC) return true;
      }
    }
  }
  return false;
}

float PlantCtrl::targetDistanceMm_() const {
  if (profiMode_ && growActive_) {
    const PhaseModeSettings& p = profiPhases_[idxStage(stage_)];
    float t = 0.0f;
    if (p.dayEnd > p.dayStart) {
      t = (float)(currentGrowDay_ - p.dayStart) / (float)(p.dayEnd - p.dayStart);
      if (t < 0) t = 0; if (t > 1) t = 1;
    }
    return lerp(p.distStart, p.distEnd, t);
  }

  // Dynamische Distanz nur wenn nicht im Profi-Modus
  if (!isnan(dynamicDistMm_) && !profiMode_) return dynamicDistMm_;
  
  // Fallback auf globale Defaults
  const float* arr = lumina::plant::MIN_DIST_MM;
  int idx = idxStage(stage_);
  return arr ? arr[idx] : 100.0f;
}

void PlantCtrl::distanceTick_(uint32_t now) {
  if (!step_ || !tof_ || !step_->status().uart_ok) return;

  bool canAdjust = allowDownAdjustNow_(now);
  if (!isDoorClosed_()) { 
    if (adjustActive_) { 
      step_->stop(); 
      adjustActive_ = false; 
      tof_->disable(); // Sensor aus bei offener Tür
    }
    return; 
  }

  // --- TRIGGER: Start der Justierung ---
  if (canAdjust && growActive_) { 
    adjustActive_ = true; 
    adjustUntilMs_ = now + lumina::plant::AUTO_APPROACH_TIMEOUT_MS; 
    lastTofReadMs_ = 0; 
    lastTofMm_ = -1; 
    lastValidTofMs_ = now; // <--- Wichtig: Zeitstempel zurücksetzen für Grace-Period
    
    // ToF aufwecken und initialisieren
    Serial.println(F("[CTRL] Justierung startet. ToF wird aktiviert..."));
    tof_->enable();
    delay(50); // Etwas länger warten für I2C-Stabilität nach XSHUT
  }

  // --- PERIODISCHE HINTERGRUND-MESSUNG (für UI) ---
  if (!adjustActive_ && !step_->status().isMoving) {
    // Wenn Tür zu: alle 30s messen für UI. Wenn Tür offen: alle 60s (Sicherheit).
    uint32_t bgInterval = lastDoorClosed_ ? 30000 : 60000;
    if (now - lastBackgroundTofMs_ >= bgInterval) { 
      lastBackgroundTofMs_ = now;
      // Wichtig: Da der Sensor im Standby aus war, müssen wir reinit() rufen,
      // damit die Konfiguration (Long Range etc.) wieder geladen wird.
      tof_->reinit(); 
      delay(500); // Sensor Zeit zum Booten geben (500ms wie im Setup)
      int v = tof_->readRawMm();
      if (v >= 0) {
        lastTofMm_ = v;
        lastValidTofMs_ = now;
        Serial.printf("[CTRL] Standby-ToF Messung: %d mm\n", v);
      } else {
        Serial.println(F("[CTRL] Standby-ToF Messung fehlgeschlagen"));
      }
      tof_->disable();
    }
    return;
  }

  // Intervall: Während Justierung häufig lesen
  uint32_t interval = lumina::plant::TOF_READ_INTERVAL_MS;
  
  if (lastTofReadMs_ == 0 || (now - lastTofReadMs_ >= interval)) {
    lastTofReadMs_ = now;
    int v = tof_->readRawMm();
    
    if (v >= 0) {
      lastTofMm_ = v;
      lastValidTofMs_ = now;
    } else {
      // Reinit falls Fehler während der Fahrt
      static uint32_t lastReinitTry = 0;
      // Timeout auf 1000ms erhöht, da Boot + Messung (200ms) Zeit brauchen
      if (now - lastValidTofMs_ > 1000 && now - lastReinitTry > 2000) {
        lastReinitTry = now;
        Serial.println(F("[CTRL] ToF Timeout/Fehler -> Reinit"));
        tof_->reinit();
      }
    }
  }

  // --- SICHERHEITS-CHECK: Grace Period ---
  uint32_t timeSinceLastValid = now - lastValidTofMs_;
  if (timeSinceLastValid > 500 && lastValidTofMs_ > 0) {
    if (step_->status().isMoving) {
      step_->stop();
      Serial.printf("[SAFETY] ToF-Timeout (%u ms)! Stepper gestoppt.\n", timeSinceLastValid);
    }
    adjustActive_ = false;
    tof_->disable();
    return;
  }

  if (lastTofMm_ < 0) return;

  const float offset = (float)lumina::plant::TOF_LED_OFFSET_MM;
  const float ledPlantMm = (float)lastTofMm_ + offset;
  const float target = targetDistanceMm_();
  const float hyst = lumina::plant::ADJUST_HYST_MM;
  const float err = ledPlantMm - target;

  // Timeout-Check
  if (now > adjustUntilMs_) { 
    step_->stop(); 
    adjustActive_ = false; 
    tof_->disable();
    Serial.println(F("[CTRL] Annäherung abgebrochen (Timeout)"));
    return; 
  }

  // Endlagen-Check
  float curPos = step_->getPositionMm();
  if (!step_->status().isMoving && fabsf(err) > hyst) {
    bool wantUp = (err < 0); bool wantDown = (err > 0);
    if ((wantUp && curPos <= 0.5f) || (wantDown && curPos >= (step_->getMaxTravelMm() - 0.5f))) {
      adjustActive_ = false; 
      tof_->disable();
      return;
    }
  }

  // Ziel erreicht
  if (fabsf(err) <= hyst) { 
    step_->stop(); 
    adjustActive_ = false; 
    tof_->disable(); // Sensor sofort wieder schlafen legen
    Serial.printf("[CTRL] Ziel erreicht: %.1f mm (Err: %.1f). ToF deaktiviert.\n", ledPlantMm, err);
    return; 
  }

  // P-Regler für die Geschwindigkeit
  float targetHz = fabsf(err) * lumina::plant::APPROACH_P_FACTOR;
  targetHz = clamp(targetHz, lumina::plant::APPROACH_MIN_HZ, lumina::plant::APPROACH_MAX_HZ);
  
  if (err > 0) {
    if (step_->status().isMoving) step_->setTargetSpeedHz(targetHz);
    else { step_->jogDown(lumina::plant::SPEED_LEVEL); step_->setTargetSpeedHz(targetHz); }
  } else {
    if (step_->status().isMoving) step_->setTargetSpeedHz(targetHz);
    else { step_->jogUp(lumina::plant::SPEED_LEVEL); step_->setTargetSpeedHz(targetHz); }
  }
}

void PlantCtrl::runStartupApproachBlocking() {
  if (!step_ || !tof_ || !growActive_ || !step_->status().uart_ok) { 
    initialApproachDone_ = true; 
    return; 
  }

  Serial.println(F("[CTRL] Starte Startup-Annäherung... ToF EIN."));
  tof_->enable();
  delay(50);
  
  uint32_t startWait = millis();
  int v = -1;
  while (v < 0) {
    v = tof_->readRawMm();
    if (millis() - startWait > 5000) {
      Serial.println(F("[ERROR] Startup-Annäherung abgebrochen: Kein ToF-Fix (5s)"));
      initialApproachDone_ = true;
      tof_->disable();
      return;
    }
    delay(100);
  }

  lastTofMm_ = v;
  lastValidTofMs_ = millis();

  const float target = targetDistanceMm_();
  const float offset = (float)lumina::plant::TOF_LED_OFFSET_MM;
  const float hyst   = lumina::plant::ADJUST_HYST_MM;

  step_->jogDown(lumina::plant::SPEED_LEVEL);
  
  uint32_t lastRead = 0; 
  bool reached = false;
  uint32_t loopStart = millis();

  for (;;) {
    uint32_t now = millis(); 
    step_->tick();

    if (now - lastRead >= lumina::plant::TOF_READ_INTERVAL_MS) {
      lastRead = now;
      int vRead = tof_->readRawMm();
      
      if (vRead >= 0) {
        lastTofMm_ = vRead;
        lastValidTofMs_ = now;
        float ledPlantMm = (float)lastTofMm_ + offset;
        float err = ledPlantMm - target;
        
        if (err <= hyst) { 
          step_->stop(); 
          reached = true; 
        } else {
          float targetHz = err * lumina::plant::APPROACH_P_FACTOR;
          targetHz = clamp(targetHz, lumina::plant::APPROACH_MIN_HZ, lumina::plant::APPROACH_MAX_HZ);
          step_->setTargetSpeedHz(targetHz);
        }
      } else if (now - lastValidTofMs_ > 500) {
        step_->stop();
        Serial.println(F("[ERROR] ToF-Verlust während Startup-Fahrt!"));
        break;
      }
    }

    if (reached && !step_->status().isMoving) break; 
    if (now - loopStart > 60000) { step_->stop(); break; }
    delay(5);
  }

  initialApproachDone_ = true;
  tof_->disable();
  Serial.println(F("[CTRL] Startup-Annäherung beendet. ToF AUS."));
  
  uint32_t wait = millis();
  while (millis() - wait < 600) { step_->tick(); delay(5); }
}
