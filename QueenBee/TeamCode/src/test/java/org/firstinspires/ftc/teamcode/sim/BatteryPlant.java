package org.firstinspires.ftc.teamcode.sim;

/**
 * The battery (TEST-PLAN.md 6.3, G21): {@code V = V_oc - I R}, with {@code V_oc} falling from its start value by
 * 0.7 V over a match and R 0.045 ohm [est]. The start {@code V_oc} is 13.0 V, or uniform 12.6 to 13.3 V with spread.
 * {@code PowerModel} (with its RC pair and brownout) replaces this in M5.
 */
final class BatteryPlant {
    static final double R_OHM = 0.045;
    static final double MATCH_S = 158.0;
    static final double DROP_V = 0.7;

    final double startVoc;
    double vocV;
    double currentA;
    double volts;

    BatteryPlant(SimNoise noise, boolean spread) {
        startVoc = spread ? noise.uniform(12.6, 13.3) : 13.0;
        vocV = startVoc;
        volts = startVoc;
    }

    void step(double tS, double currentA) {
        this.currentA = currentA;
        vocV = startVoc - DROP_V * Math.min(1.0, Math.max(0.0, tS) / MATCH_S);
        volts = vocV - currentA * R_OHM;
    }
}
