/*
 * vpd_calc.cpp
 *
 * Implementierung der VPD-Berechnungsbibliothek. Eine ausführliche
 * Erklärung der hier verwendeten Formeln findet sich in vpd_research.md. Alle
 * Gleitkommaberechnungen verwenden double-Präzision; auf Mikrocontrollern mit
 * eingeschränkten Ressourcen können diese auf float umgestellt werden, was jedoch
 * auf Kosten der Genauigkeit geht.
 */

#include "vpd_calc.h"

#include <cmath>

namespace vpd_calc
{
    // --- VpdThreshold Hilfsmethoden ---

    bool VpdThreshold::isGreen(double vpd) const
    {
        return (vpd >= greenMin) && (vpd <= greenMax);
    }

    bool VpdThreshold::isYellow(double vpd) const
    {
        return (vpd >= yellowMin) && (vpd <= yellowMax);
    }

    bool VpdThreshold::isRed(double vpd) const
    {
        return !isGreen(vpd) && !isYellow(vpd);
    }

    // --- Kernberechnungen ---

    double computeSaturationVapourPressure(double tempC)
    {
        // Koeffizienten basierend auf Monteith & Unsworth (1990)
        constexpr double A = 17.2694;
        constexpr double B = 237.3;
        constexpr double SVP0 = 610.78; // Pa
        double exponent = (A * tempC) / (tempC + B);
        double svpPa = SVP0 * std::exp(exponent);
        return svpPa / 1000.0; // Umrechnung in kPa
    }

    double computeVpd(double tempC, double relHumidity)
    {
        // Relative Luftfeuchtigkeit auf [0,100] begrenzen
        if (relHumidity < 0.0) relHumidity = 0.0;
        if (relHumidity > 100.0) relHumidity = 100.0;
        double svp = computeSaturationVapourPressure(tempC);
        double vpd = svp * (1.0 - (relHumidity / 100.0));
        return vpd;
    }

    VpdThreshold getDefaultThresholds(GrowthStage stage)
    {
        switch (stage)
        {
        case GrowthStage::Seedling:
            // Keimlinge/Klone: optimal 0.4–0.8 kPa; Warnbereich ±0.1 kPa
            return VpdThreshold{0.4, 0.8, 0.3, 0.9};
        case GrowthStage::Vegetative:
            // Vegetativ: optimal 0.8-1.1 kPa; Warnbereich +-0.2 kPa
            return VpdThreshold{0.8, 1.1, 0.6, 1.3};
        case GrowthStage::Flowering:
        default:
            // Bluete: optimal 1.15-1.45 kPa; Warnbereich +-0.2 kPa
            return VpdThreshold{1.15, 1.45, 0.95, 1.65};
        }
    }

    const char* classifyVpd(double vpd, GrowthStage stage, const VpdThreshold* custom)
    {
        VpdThreshold thresholds = custom ? *custom : getDefaultThresholds(stage);
        if (thresholds.isGreen(vpd))
            return "GREEN";
        if (thresholds.isYellow(vpd))
            return "YELLOW";
        return "RED";
    }

    double computeRelativeHumidityForVpd(double tempC, double targetVpd)
    {
        double svp = computeSaturationVapourPressure(tempC);
        if (targetVpd >= svp)
        {
            // Ziel-VPD darf den Sättigungsdampfdruck nicht überschreiten
            return 0.0;
        }
        double rh = (1.0 - (targetVpd / svp)) * 100.0;
        if (rh < 0.0) rh = 0.0;
        if (rh > 100.0) rh = 100.0;
        return rh;
    }

    double computeDewPoint(double tempC, double relHumidity)
    {
        // Magnus-Tetens-Annäherungskoeffizienten
        constexpr double A = 17.27;
        constexpr double B = 237.7;
        if (relHumidity <= 0.0)
        {
            return tempC; // Taupunkt undefiniert; Umgebungstemperatur zurückgeben
        }
        double alpha = std::log(relHumidity / 100.0) + (A * tempC) / (B + tempC);
        double dew = (B * alpha) / (A - alpha);
        return dew;
    }

    // --- Leaf-VPD ---

    float computeLeafTempOffset(float pLed01, float deltaH_cm, float f3Pct)
    {
        // T_leaf = T_air + (P_led × 1.8) - transpCooling + (ΔH × 0.03)
        //
        // 1.8  : Strahlungswärme + LED-Downwash (50W, LED-eigener Lüfter immer aktiv)
        //        → unabhängig vom Umluft-Lüfter (fan3)
        //
        // transpCooling = 0.5 + (f3Pct/100) × 2.0
        //   f3 =   0% → −0.5°C  (passive Diffusion, Grenzschicht gesättigt, kaum Transpiration)
        //   f3 =  50% → −1.5°C  (teilweise Grenzschichterneuerung)
        //   f3 = 100% → −2.5°C  (maximale Grenzschichterneuerung, volle Transpiration)
        //   Funktioniert ohne Sonderfall für PWM (0–100%) und An/Aus (0 oder 100%)
        //
        // 0.03 : thermischer Gradient pro cm Höhendiff. (gering wegen aktiver Durchmischung durch Downwash)

        if (f3Pct < 0.0f)   f3Pct = 0.0f;
        if (f3Pct > 100.0f) f3Pct = 100.0f;
        const float transpCooling = 0.5f + (f3Pct / 100.0f) * 2.0f;

        float offset = (pLed01 * 1.8f) - transpCooling + (deltaH_cm * 0.03f);

        // Plausibilitätsbegrenzung zum Schutz vor ToF-Fehlmessungen
        constexpr float MIN_OFFSET = -3.0f;
        constexpr float MAX_OFFSET =  4.0f;
        if (offset < MIN_OFFSET) offset = MIN_OFFSET;
        if (offset > MAX_OFFSET) offset = MAX_OFFSET;
        return offset;
    }

    double computeLeafVpd(double tAir, double relHumidity, float tLeafOffset)
    {
        // Sättigungsdampfdruck an der Blattoberfläche (Triebkraft der Transpiration)
        double svpLeaf = computeSaturationVapourPressure(tAir + (double)tLeafOffset);
        // Aktueller Dampfdruck der Luft: SVP(T_air) × RH/100
        double svpAir  = computeSaturationVapourPressure(tAir);
        if (relHumidity < 0.0) relHumidity = 0.0;
        if (relHumidity > 100.0) relHumidity = 100.0;
        double avp = svpAir * (relHumidity / 100.0);
        double vpd = svpLeaf - avp;
        return (vpd > 0.0) ? vpd : 0.0;
    }
} // namespace vpd_calc
