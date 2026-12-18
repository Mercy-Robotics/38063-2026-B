package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * Mean times of the planner's actions (AUTO-PLANNER.md 8.6): the leg times come from a {@link LegTimes} (lane C's
 * {@code LegGraph} once it lands, {@link DetourLegTimes} over {@link LegTimes#STRAIGHT} until then); the mechanism times
 * from {@link PlannerConfig} (measured values once {@code data/measured.json} feeds them). The p90 of a time is the mean
 * times {@code PlannerConfig.timeP90Factor}. Pure, allocation-free.
 */
public final class TimingModel {

    private final LegTimes legs;

    public TimingModel(LegTimes legs) {
        this.legs = legs;
    }

    public LegTimes legs() {
        return legs;
    }

    /** Mean drive time between two poses (s). */
    public double leg(double fx, double fy, double fh, double tx, double ty, double th) {
        return legs.legTimeS(fx, fy, fh, tx, ty, th, false);
    }

    /**
     * A volley's time from arrival at the spot to the last release (s): settle (not on the move), spin-up unless spun,
     * then one cadence per ball after the first.
     */
    public static double volleyS(PlannerConfig c, int pollen, int nectar, boolean onTheMove, boolean spun) {
        int n = pollen + nectar;
        if (n <= 0) {
            return 0.0;
        }
        double t = (onTheMove ? 0.0 : c.settleS) + (spun ? 0.0 : c.spinupS);
        double cad = 0.0;
        for (int i = 1; i < n; i++) {
            cad += i < pollen ? c.cadencePollenS : c.cadenceNectarS;
        }
        return t + cad;
    }

    /** Release time offset of ball {@code i} (0-based) within a volley (s). */
    public static double releaseOffsetS(PlannerConfig c, int i, int pollen, boolean onTheMove, boolean spun) {
        double t = (onTheMove ? 0.0 : c.settleS) + (spun ? 0.0 : c.spinupS);
        for (int k = 1; k <= i; k++) {
            t += k < pollen ? c.cadencePollenS : c.cadenceNectarS;
        }
        return t;
    }

    /** The FLOWER pull from the pre-dock, back at the pre-dock with the balls aboard (s). */
    public static double pullS(PlannerConfig c) {
        return c.flowerPullS;
    }

    /** A lane sweep of {@code lengthM} at the sweep speed (s). */
    public static double sweepS(PlannerConfig c, double lengthM) {
        return Math.max(0.0, lengthM) / c.laneSweepMps;
    }

    public static double p90(PlannerConfig c, double meanS) {
        return meanS * c.timeP90Factor;
    }
}
