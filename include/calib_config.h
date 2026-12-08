// calib_config.h | Kalibrierung des Abstandssensors
// Eigene Datei ohne Abhängigkeiten, weil lumina_config.h selbst plant_ctrl.h einbindet.
#pragma once

#include <stdint.h>

namespace lumina
{
  namespace calib
  {
    constexpr int TOF_CAL_TARGET_MM = 50;
    constexpr uint8_t TOF_CAL_SAMPLES = 10;

    // Messbereich, in dem der Abstand zur Pflanze verwertbar ist. Darüber ist der Messfleck
    // (25° Öffnungswinkel, 11 cm bei 250 mm) breiter als viele Pflanzen und trifft Erde und Topf.
    // Intern Sensorabstand: 40 / 240 mm = 50 / 250 mm ab LED-Fläche (TOF_LED_OFFSET_MM = 10).
    // Anzeige, Log und API nennen immer den Abstand ab LED-Fläche.
    constexpr float RANGE_MIN_MM = 40.0f;
    constexpr float RANGE_MAX_MM = 240.0f;

    // Abgleich der LED-Position je Box: so viel darf die LED höher (+) oder tiefer (-) sitzen als
    // nach LED_TOP_GAP_MM erwartet. Mehr spricht für einen Messfehler.
    constexpr int LED_ADJ_MAX_MM = 30;

    // Messfahrt: LED fährt den Messbereich ab und vergleicht Sensor und Motorposition
    constexpr int      SCAN_MAX_POINTS   = 12;
    constexpr float    SCAN_NEAR_MM      = 50.0f;   // nächster Punkt (Sensorabstand), also 60 mm ab LED-Fläche
    constexpr float    SCAN_STEP_MM      = 20.0f;
    constexpr int      SCAN_SAMPLES      = 12;      // Messungen je Höhe (Median)
    constexpr uint32_t SCAN_SETTLE_MS    = 300;     // Pflanze und LED nach der Fahrt beruhigen lassen
    constexpr float    SCAN_STOP_LED_MM  = 55.0f;   // gemessener LED-Abstand, bei dem die Fahrt nach unten endet
    constexpr float    SCAN_MISMATCH_MM  = 40.0f;   // Pflanze so viel näher als nach der Eingabe erwartet -> Abbruch
    constexpr float    SCAN_FAST_HZ      = 3000.0f; // 15 mm/s
    constexpr float    SCAN_SLOW_HZ      = 1000.0f; // 5 mm/s auf den letzten Millimetern
    constexpr uint32_t SCAN_TIMEOUT_MS   = 240000;

    // Grenzen der Abstandskorrektur (siehe tof_fit.h)
    constexpr float CORR_NEAR_MIN_MM = -80.0f;     // eine schmale Spitze füllt den Messfleck auch von nahem nicht
    constexpr float CORR_FAR_MIN_MM  = -150.0f;
    constexpr float CORR_FAR_MAX_MM  = 50.0f;
    constexpr float FIT_MIN_SPAN_MM  = 40.0f;       // so weit müssen die Messpunkte auseinanderliegen
    constexpr float FIT_NEAR_MM      = 110.0f;      // ab hier gilt ein Punkt nicht mehr als Nahbereich
    constexpr float FIT_EXTRAP_SPAN_MM = 80.0f;     // ohne Nahpunkte erst ab dieser Spanne bis 50 mm verlängern
    constexpr float FIT_NEAR_MAX_MM  = 20.0f;       // Pflanze so viel näher als eingegeben -> Eingabe falsch
  }
} // namespace lumina
