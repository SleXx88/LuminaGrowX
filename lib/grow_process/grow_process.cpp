// ==============================
// Datei: lib/grow_process/grow_process.cpp
// ==============================
#include "grow_process.h"
#include <LittleFS.h>
#include <ArduinoJson.h>
#include "vpd_calc.h"

namespace grow_process {

GrowProcess::GrowProcess() {}

bool GrowProcess::loadFromFile(const char* path) {
    if (!LittleFS.exists(path)) {
        Serial.printf("[GROW] Datei %s nicht gefunden.\n", path);
        return false;
    }

    File file = LittleFS.open(path, "r");
    if (!file) {
        Serial.println(F("[GROW] Konnte Datei nicht öffnen."));
        return false;
    }

    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, file);
    file.close();

    if (error) {
        Serial.printf("[GROW] JSON Fehler: %s.\n", error.c_str());
        return false;
    }

    steps_.clear();
    JsonArray arr = doc.as<JsonArray>();
    for (JsonObject obj : arr) {
        GrowStep step;
        step.phase = obj["phase"].as<String>();
        step.dayStart = obj["dayStart"];
        step.dayEnd = obj["dayEnd"];
        
        step.startMessage = obj["startMessage"].as<String>();
        step.endMessage = obj["endMessage"].as<String>();
        step.message = obj["message"].as<String>();
        
        step.ledStart = obj["ledStart"];
        step.ledEnd = obj["ledEnd"];
        step.distStart = obj["distStart"];
        step.distEnd = obj["distEnd"];
        
        step.lightHours = obj["lightHours"];
        step.sunriseMin = obj["sunriseMin"];
        step.sunsetMin = obj["sunsetMin"];
        
        step.vpdMin = obj["vpdMin"];
        step.vpdMax = obj["vpdMax"];
        step.vpdMinStart = obj["vpdMinStart"].isNull() ? NAN : obj["vpdMinStart"].as<float>();
        step.vpdMaxStart = obj["vpdMaxStart"].isNull() ? NAN : obj["vpdMaxStart"].as<float>();
        step.vpdRampDays = obj["vpdRampDays"] | 0;
        
        step.fanExhaustMin = obj["fanExhaustMin"];
        step.fanExhaustMax = obj["fanExhaustMax"];
        if (!obj["fanCirc"].isNull()) {
            step.fanCirc = obj["fanCirc"];
        } else {
            step.fanCirc = NAN;
        }

        steps_.push_back(step);
    }

    loaded_ = true;
    Serial.printf("[GROW] %u Phasen aus %s geladen.\n", (unsigned)steps_.size(), path);
    return true;
}

const GrowStep* GrowProcess::getStepByPhase(const char* phase) const {
    for (const auto& step : steps_) {
        if (step.phase == phase) return &step;
    }
    return nullptr;
}

const GrowStep* GrowProcess::getStepForDay(int day) const {
    for (const auto& step : steps_) {
        if (day >= step.dayStart && day <= step.dayEnd) {
            return &step;
        }
    }
    if (!steps_.empty() && day > steps_.back().dayEnd) return &steps_.back();
    return nullptr;
}

uint16_t GrowProcess::getTotalDays() const {
    int total = 0;
    for (const auto& step : steps_) {
        if (step.dayEnd > total) total = step.dayEnd;
    }
    if (total < 1) total = 90;
    if (total > 65535) total = 65535;
    return (uint16_t)total;
}

float GrowProcess::interpolate(float startVal, float endVal, int startDay, int endDay, int currentDay) const {
    if (currentDay <= startDay) return startVal;
    if (currentDay >= endDay) return endVal;
    if (startDay == endDay) return startVal;
    
    float progress = (float)(currentDay - startDay) / (float)(endDay - startDay);
    return startVal + progress * (endVal - startVal);
}

float GrowProcess::getLedPercent(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? interpolate(s->ledStart, s->ledEnd, s->dayStart, s->dayEnd, day) : 0.0f;
}

float GrowProcess::getTargetDistanceMm(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? interpolate(s->distStart, s->distEnd, s->dayStart, s->dayEnd, day) : 100.0f;
}

float GrowProcess::getFanExhaustMin(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? interpolate(s->fanExhaustMin, s->fanExhaustMin, s->dayStart, s->dayEnd, day) : 20.0f;
}

float GrowProcess::getFanExhaustMax(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? interpolate(s->fanExhaustMax, s->fanExhaustMax, s->dayStart, s->dayEnd, day) : 100.0f;
}

float GrowProcess::getFanCirc(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? s->fanCirc : NAN;
}

static vpd_calc::VpdBand vpdBandForDay_(const GrowStep& s, int day) {
    return vpd_calc::rampVpdBand(s.vpdMinStart, s.vpdMaxStart, s.vpdMin, s.vpdMax,
                                 day - s.dayStart, (int)s.vpdRampDays);
}

float GrowProcess::getVpdMin(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? vpdBandForDay_(*s, day).min : NAN;
}

float GrowProcess::getVpdMax(int day) const {
    const GrowStep* s = getStepForDay(day);
    return s ? vpdBandForDay_(*s, day).max : NAN;
}

String GrowProcess::getMessage(int day) const {
    const GrowStep* s = getStepForDay(day);
    if (!s) return "";
    if (day == s->dayStart) return s->startMessage;
    if (day == s->dayEnd) return s->endMessage;
    return s->message;
}

} // namespace grow_process
