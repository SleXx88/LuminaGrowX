// ==============================
// Datei: lib/grow_process/grow_process.h
// ==============================
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <vector>

namespace grow_process {

struct GrowStep {
    String phase;
    int dayStart;
    int dayEnd;
    
    // Meldungen
    String startMessage;
    String endMessage;
    String message;
    
    // LED & Abstand (Start/End für Interpolation)
    float ledStart;
    float ledEnd;
    float distStart;
    float distEnd;
    
    // Zeitplan & Licht
    uint8_t lightHours;
    uint16_t sunriseMin;
    uint16_t sunsetMin;
    
    // VPD (Zielband; mit Rampe: Band nach Ablauf von vpdRampDays)
    float vpdMin;
    float vpdMax;
    // Optionale VPD-Rampe ab Phasenbeginn: Start-Band -> vpdMin/vpdMax über vpdRampDays Tage.
    // Fehlen die Felder in der JSON, gilt vpdMin/vpdMax ab dem ersten Tag (wie bisher).
    float vpdMinStart = NAN;
    float vpdMaxStart = NAN;
    uint16_t vpdRampDays = 0;
    
    // Lüfter Limits
    float fanExhaustMin;
    float fanExhaustMax;
    float fanCirc; // Fester Wert für die Phase
};

class GrowProcess {
public:
    GrowProcess();
    
    // Pfad auf /grow_ablauf.json korrigiert (Root der LittleFS Partition)
    bool loadFromFile(const char* path = "/grow_ablauf.json");
    const GrowStep* getStepForDay(int day) const;
    const GrowStep* getStepByPhase(const char* phase) const;
    uint16_t getTotalDays() const;
    
    // Interpolierte Werte berechnen
    float getLedPercent(int day) const;
    float getTargetDistanceMm(int day) const;
    float getFanExhaustMin(int day) const;
    float getFanExhaustMax(int day) const;
    float getFanCirc(int day) const;
    // VPD-Zielband für den Tag (inkl. optionaler Rampe ab Phasenbeginn)
    float getVpdMin(int day) const;
    float getVpdMax(int day) const;
    
    // Phasen-Meldung basierend auf dem Tag
    String getMessage(int day) const;
    
    bool isLoaded() const { return loaded_; }

    // Lineare Interpolation (public für Remapping bei höhenbasierter Blüte)
    float interpolate(float startVal, float endEnd, int startDay, int endDay, int currentDay) const;

private:
    std::vector<GrowStep> steps_;
    bool loaded_ = false;
};

} // namespace grow_process
