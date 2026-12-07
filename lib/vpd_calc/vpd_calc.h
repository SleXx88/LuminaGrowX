/*
 * vpd_calc.h
 *
 * Deklaration einer kleinen Bibliothek zur Berechnung des Dampfdruckdefizits (VPD)
 * und verwandter Feuchtigkeitsmetriken. Siehe vpd_research.md für Hintergrund
 * und Referenzen zu den verwendeten Formeln. Die Bibliothek stellt Funktionen für
 * Sättigungsdampfdruck, VPD-Berechnung, Klassifizierung basierend auf
 * Wachstumsstadium, Feuchtigkeitsinversen und Taupunkt bereit.
 */

#pragma once

#include <cstdint>

namespace vpd_calc
{
    /**
     * Aufzählung, die die primären Wachstumsstadien einer Pflanze darstellt.
     * Diese Werte werden verwendet, um Standard-VPD-Bereiche auszuwählen.
     * Stadien entsprechen Keimung/frühem vegetativem Wachstum, vegetativem Wachstum und Blüte.
     */
    enum class GrowthStage : std::uint8_t
    {
        Seedling = 1,
        Vegetative = 2,
        Flowering = 3
    };

    /**
     * Struktur, die Schwellenwerte für die VPD-Klassifizierung enthält.
     * Jeder Schwellenwert definiert einen grünen (optimalen) Bereich und einen gelben (Warn-)Bereich.
     * Werte außerhalb beider Bereiche werden als rot betrachtet.
     */
    struct VpdThreshold
    {
        double greenMin;
        double greenMax;
        double yellowMin;
        double yellowMax;
        // Hilfsmethoden sind in der Implementierungsdatei definiert.
        bool isGreen(double vpd) const;
        bool isYellow(double vpd) const;
        bool isRed(double vpd) const;
    };

    // --- VPD- und Feuchtigkeitsberechnungen ---

    /**
     * Berechnet den Sättigungsdampfdruck (SVP) in Kilopascal (kPa) für eine
     * gegebene Lufttemperatur in Grad Celsius. Die Implementierung verwendet eine
     * empirische Formel, die für Temperaturen über dem Gefrierpunkt gültig ist.
     */
    double computeSaturationVapourPressure(double tempC);

    /**
     * Berechnet das Dampfdruckdefizit (VPD) in kPa aus Lufttemperatur
     * und relativer Luftfeuchtigkeit (%). Werte für die relative Luftfeuchtigkeit außerhalb von 0–100 werden
     * begrenzt. Siehe vpd_research.md für die Herleitung.
     */
    double computeVpd(double tempC, double relHumidity);

    /**
     * Gibt die Standard-VPD-Schwellenwerte für ein bestimmtes Wachstumsstadium zurück.
     * Diese Schwellenwerte definieren grüne und gelbe Bereiche und können beim
     * Klassifizieren eines VPD-Werts überschrieben werden.
     */
    VpdThreshold getDefaultThresholds(GrowthStage stage);

    /**
     * Klassifiziert einen VPD-Wert als "GREEN", "YELLOW" oder "RED" entsprechend
     * den Schwellenwerten für das angegebene Wachstumsstadium. Ein Zeiger auf
     * benutzerdefinierte Schwellenwerte kann übergeben werden, um die Standardwerte zu überschreiben.
     * Gibt einen String-Literal zurück.
     */
    const char* classifyVpd(double vpd, GrowthStage stage, const VpdThreshold* custom = nullptr);

    /**
     * Berechnet die relative Luftfeuchtigkeit (%), die erforderlich ist, um einen Ziel-VPD bei einer
     * gegebenen Temperatur zu erreichen. Gibt einen Wert zwischen 0 und 100 zurück.
     */
    double computeRelativeHumidityForVpd(double tempC, double targetVpd);

    /**
     * Berechnet den Taupunkt in Grad Celsius aus Lufttemperatur und
     * relativer Luftfeuchtigkeit. Verwendet eine Magnus-Approximation (siehe Forschungsdatei).
     */
    double computeDewPoint(double tempC, double relHumidity);

    // --- Leaf-VPD ---

    /**
     * Schätzt den Temperatur-Offset der Blattoberfläche gegenüber der Lufttemperatur.
     * Berücksichtigt LED-Strahlungswärme/-Downwash, Transpirationskühlung (lüfterabhängig)
     * und den thermischen Gradienten zwischen Sensor und Pflanzenspitze.
     *
     * @param pLed01       LED-Dimmfaktor (0.0 = aus, 1.0 = Vollleistung)
     * @param deltaH_cm    Höhendifferenz Canopy minus Sensor in cm (positiv = Canopy höher als Sensor).
     *                     Der Höhen-Gradient wird mit pLed01 skaliert (LED aus -> kein Gradient).
     * @param f3Pct        Umluft-Lüfter-Leistung in % (0–100). Bestimmt die Transpirationskühlung:
     *                     0% → minimale Kühlung, 100% → maximale Kühlung.
     * @param relHumidity  Relative Luftfeuchtigkeit in % (0–100). Reduziert die Transpirationskühlung
     *                     bei hoher rF (>60%): bei 100% rF nur noch 10% der Kühlung wirksam.
     * @return             Temperatur-Offset in °C, begrenzt auf [-3.0, +4.0] als Plausibilitätsschutz
     */
    float computeLeafTempOffset(float pLed01, float deltaH_cm, float f3Pct, float relHumidity);

    /**
     * Berechnet den Leaf-VPD in kPa basierend auf der geschätzten Blatttemperatur.
     * Physikalisch korrekte Formel: VPD_leaf = SVP(T_leaf) - AVP
     * wobei AVP = SVP(T_air) × RH/100 der aktuelle Dampfdruck der Luft ist.
     *
     * @param tAir         Lufttemperatur in °C (vom Sensor)
     * @param relHumidity  Relative Luftfeuchtigkeit in % (0–100)
     * @param tLeafOffset  Blatttemperatur-Offset in °C (Ergebnis von computeLeafTempOffset)
     * @return             Leaf-VPD in kPa (>= 0)
     */
    double computeLeafVpd(double tAir, double relHumidity, float tLeafOffset);

    // --- VPD-Rampe innerhalb einer Phase ---

    /** VPD-Zielband (kPa). */
    struct VpdBand
    {
        float min;
        float max;
    };

    /**
     * Liefert das VPD-Zielband für einen Tag innerhalb einer Phase, wenn das Ziel
     * vom Phasenbeginn an über rampDays Tage vom Start- zum Zielband angehoben wird
     * (analog zur LED-Rampe). Danach gilt das Zielband bis zum Phasenende.
     *
     * Ohne gültige Rampe (rampDays <= 0, Startwerte <= 0 oder NaN) wird unverändert
     * das Zielband zurückgegeben -> abwärtskompatibel zu Phasen ohne Rampe.
     *
     * @param startMin/startMax  Band am ersten Tag der Phase
     * @param endMin/endMax      Band nach Ablauf der Rampe (bisheriges vpdMin/vpdMax)
     * @param daysIntoPhase      Tage seit Phasenbeginn (0 = erster Tag)
     * @param rampDays           Dauer der Rampe in Tagen (0 = keine Rampe)
     */
    VpdBand rampVpdBand(float startMin, float startMax, float endMin, float endMax,
                        int daysIntoPhase, int rampDays);
} // namespace vpd_calc

