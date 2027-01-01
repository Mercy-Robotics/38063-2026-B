package org.firstinspires.ftc.teamcode.sim;

import java.util.EnumSet;

/**
 * Battery {@code V = V_oc - I R}: {@code V_oc} falls 0.7 V over a match from 13.0 V (12.6 to 13.3 V with spread). R is
 * drawn per seed (nominal 0.045 ohm). The hub browns out under {@link #BROWNOUT_V}, and the 20 A main fuse blows on a
 * long overload.
 */
final class BatteryPlant {
    static final double R_OHM = 0.045;
    // Pack, fuse, switch, and leads: GUESS. No maker publishes it; goBILDA sells an analyzer to measure it.
    static final double R_LOW_OHM = 0.045;
    static final double R_HIGH_OHM = 0.16;
    static final double MATCH_S = 158.0;
    static final double DROP_V = 0.7;
    /** REV's "battery voltage low" level (hub LED codes), DATASHEET; that the outputs stop there is a GUESS. */
    static final double BROWNOUT_V = 7.0;
    static final double BROWNOUT_HOLD_S = 0.2;             // GUESS, 0.05 to 2 (a hub reset takes longer)
    /** The legal main fuse (FTC docs), DATASHEET. */
    static final double FUSE_A = 20.0;
    // Littelfuse MINI blade fuse opening time by share of rating, DATASHEET (catalog table): min and max seconds.
    private static final double[] FUSE_SHARE = {1.35, 2.0, 3.5, 6.0};
    private static final double[] FUSE_MIN_S = {0.75, 0.15, 0.08, 0.03};
    private static final double[] FUSE_MAX_S = {600.0, 5.0, 0.25, 0.1};
    static final double FUSE_COOL_S = 10.0;                // GUESS, 5 to 30
    /**
     * The voltage settles onto its load over this long (GUESS, 0.005 to 0.02 s). Jumping there from last step's
     * current overshoots on a high R and browns out a robot that only started to drive.
     */
    static final double SETTLE_S = 0.01;

    final double startVoc;
    final double rOhm;
    private final boolean protect;
    private final boolean settles;
    /** Where this seed's fuse sits between the table's fastest (0) and slowest (1). */
    private final double fuseSlow;
    double vocV;
    double currentA;
    double volts;
    private double brownoutLeftS;
    private double fuseHeat;
    boolean fuseBlown;

    BatteryPlant(SimNoise noise, boolean spread, EnumSet<SimDraw> draws) {
        startVoc = spread ? noise.uniform(12.6, 13.3) : 13.0;
        double r = noise.uniform(R_LOW_OHM, R_HIGH_OHM);
        double slow = noise.uniform();
        rOhm = draws.contains(SimDraw.BATTERY_R) ? r : R_OHM;
        protect = draws.contains(SimDraw.BROWNOUT);
        settles = protect || draws.contains(SimDraw.BATTERY_R);
        fuseSlow = slow;
        vocV = startVoc;
        volts = startVoc;
    }

    /** True while the outputs are off: a brownout, or a blown fuse. */
    boolean dead() {
        return fuseBlown || brownoutLeftS > 0.0;
    }

    void step(double tS, double currentA, double h) {
        this.currentA = currentA;
        vocV = startVoc - DROP_V * Math.min(1.0, Math.max(0.0, tS) / MATCH_S);
        double loaded = vocV - currentA * rOhm;
        volts = fuseBlown ? 0.0 : settles ? volts + (loaded - volts) * h / (SETTLE_S + h) : loaded;
        if (!protect || fuseBlown) {
            return;
        }
        brownoutLeftS = volts < BROWNOUT_V ? BROWNOUT_HOLD_S : brownoutLeftS - h;
        double open = openS(currentA / FUSE_A);
        fuseHeat = open > 0.0 ? fuseHeat + h / open : fuseHeat * (1.0 - h / FUSE_COOL_S);
        if (fuseHeat >= 1.0) {
            fuseBlown = true;
            volts = 0.0;
        }
    }

    /** Opening time at {@code share} of the rating, log-log between the table's points; 0 = it holds. */
    private double openS(double share) {
        if (share < FUSE_SHARE[0]) {
            return 0.0;
        }
        int i = 0;
        while (i < FUSE_SHARE.length - 2 && share > FUSE_SHARE[i + 1]) {
            i++;
        }
        double u = Math.min(1.0, StrictMath.log(share / FUSE_SHARE[i]) / StrictMath.log(FUSE_SHARE[i + 1] / FUSE_SHARE[i]));
        double a = StrictMath.log(FUSE_MIN_S[i]) + fuseSlow * StrictMath.log(FUSE_MAX_S[i] / FUSE_MIN_S[i]);
        double b = StrictMath.log(FUSE_MIN_S[i + 1]) + fuseSlow * StrictMath.log(FUSE_MAX_S[i + 1] / FUSE_MIN_S[i + 1]);
        return StrictMath.exp(a + u * (b - a));
    }
}
