package org.firstinspires.ftc.teamcode.sim;

/**
 * Battery {@code V = V_oc - I R}: {@code V_oc} falls 0.7 V over a match from 13.0 V (12.6 to 13.3 V with spread); R
 * 0.045 ohm [est].
 */
final class BatteryPlant {
    static final double R_OHM = 0.045;
    static final double MATCH_S = 158.0;
    static final double DROP_V = 0.7;

    final double startVoc;
    double vocV;
    double currentA;
    double volts;

    /** {@code voc}: the start voltage, or NaN for the draw (still drawn, so later draws stay put). */
    BatteryPlant(SimNoise noise, boolean spread, double voc) {
        double drawn = spread ? noise.uniform(12.6, 13.3) : 13.0;
        startVoc = Double.isNaN(voc) ? drawn : voc;
        vocV = startVoc;
        volts = startVoc;
    }

    void step(double tS, double currentA) {
        this.currentA = currentA;
        vocV = startVoc - DROP_V * Math.min(1.0, Math.max(0.0, tS) / MATCH_S);
        volts = vocV - currentA * R_OHM;
    }
}
