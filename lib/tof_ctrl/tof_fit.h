// tof_fit.h
//
// Abstandskorrektur des ToF-Sensors und ihre Berechnung aus einer Messfahrt.
// Reine Rechenfunktionen ohne Hardwarezugriff.
//
// Die Korrektur besteht aus zwei Werten in mm: nearMm gilt bei 50 mm, farMm bei 250 mm echtem
// Abstand zwischen LED-Fläche und Pflanze. Dazwischen wächst der Fehler linear, außerhalb gilt
// der jeweilige Randwert. Negativ = der Sensor misst zu weit (er sieht an der Spitze vorbei).
// Gerechnet wird mit dem Sensorabstand, der überall 10 mm kleiner ist.

#pragma once

#include <math.h>
#include "../../include/calib_config.h"

namespace tof_fit {

// Gemessenen in echten Abstand umrechnen
inline float apply(float mm, float nearMm, float farMm) {
  const float t0 = lumina::calib::RANGE_MIN_MM, t1 = lumina::calib::RANGE_MAX_MM;
  const float m0 = t0 - nearMm, m1 = t1 - farMm; // Anzeige des Sensors an beiden Enden, m1 > m0
  if (mm <= m0) return mm + nearMm;
  if (mm >= m1) return mm + farMm;
  return t0 + (mm - m0) * (t1 - t0) / (m1 - m0);
}

// nearMm ist nie positiv: Eine Korrektur darf den Abstand im Nahbereich nur verkleinern,
// sonst käme die LED näher an die Pflanze als SAFE_DIST_MM.
inline bool valid(float nearMm, float farMm) {
  return nearMm >= lumina::calib::CORR_NEAR_MIN_MM && nearMm <= 0.0f &&
         farMm >= lumina::calib::CORR_FAR_MIN_MM && farMm <= lumina::calib::CORR_FAR_MAX_MM;
}

enum FitState { FIT_OK = 0, FIT_TOO_FEW = 1, FIT_IMPLAUSIBLE = 2 };

struct Fit {
  int   state;
  float nearMm;
  float farMm;
  float rmsMm;   // verbleibende Abweichung der Messpunkte nach der Korrektur
};

// Ausgleichsgerade durch die Abweichungen (echter minus gemessener Abstand).
inline Fit compute(const float* measMm, const float* trueMm, int n) {
  Fit f;
  f.state = FIT_TOO_FEW; f.nearMm = 0.0f; f.farMm = 0.0f; f.rmsMm = 0.0f;
  if (n < 3) return f;

  float su = 0.0f, se = 0.0f, suu = 0.0f, sue = 0.0f, lo = trueMm[0], hi = trueMm[0];
  for (int i = 0; i < n; i++) {
    const float u = (trueMm[i] - lumina::calib::RANGE_MIN_MM) / (lumina::calib::RANGE_MAX_MM - lumina::calib::RANGE_MIN_MM);
    const float e = trueMm[i] - measMm[i];
    su += u; se += e; suu += u * u; sue += u * e;
    if (trueMm[i] < lo) lo = trueMm[i];
    if (trueMm[i] > hi) hi = trueMm[i];
  }
  if (hi - lo < lumina::calib::FIT_MIN_SPAN_MM || suu < 0.01f) return f;

  // Wenige Punkte, alle weit weg: Der Wert bei 50 mm wäre nur geraten. Dort gilt dann die
  // Kalibrierung mit dem 50-mm-Werkzeug (Abweichung 0), ebenso bei positivem Nahwert.
  const float det = n * suu - su * su;
  bool anchored = (lo > lumina::calib::FIT_NEAR_MM && hi - lo < lumina::calib::FIT_EXTRAP_SPAN_MM) || (det < 0.001f);
  float a = 0.0f, b = 0.0f;
  if (!anchored) {
    b = (n * sue - su * se) / det;
    a = (se - b * su) / n;
    // Zu nah misst der Sensor aus der Nähe nicht: Dann ist die Pflanze höher als eingegeben.
    // Zu weit ist bis CORR_NEAR_MIN_MM möglich, wenn er an einer schmalen Spitze vorbeisieht.
    if (a > lumina::calib::FIT_NEAR_MAX_MM) f.state = FIT_IMPLAUSIBLE;
    else if (a > 0.0f) anchored = true;
  }
  if (anchored) { a = 0.0f; b = sue / suu; }

  f.nearMm = roundf(a);
  f.farMm  = roundf(a + b);
  float sq = 0.0f;
  for (int i = 0; i < n; i++) {
    const float r = trueMm[i] - apply(measMm[i], f.nearMm, f.farMm);
    sq += r * r;
  }
  f.rmsMm = sqrtf(sq / n);
  if (f.state != FIT_IMPLAUSIBLE) f.state = valid(f.nearMm, f.farMm) ? FIT_OK : FIT_IMPLAUSIBLE;
  return f;
}

} // namespace tof_fit
