package org.firstinspires.ftc.teamcode.auto.plan;

/** Mean times of the planner's actions. Pure, allocation-free. */
public final class TimingModel {
    private final LegTimes legs;

    public TimingModel(LegTimes legs) {
        this.legs = legs;
    }

    /** Mean drive time between two poses, lift down (s). */
    public double leg(double fx, double fy, double fh, double tx, double ty, double th) {
        return legs.legTimeS(fx, fy, fh, tx, ty, th, false);
    }

    /**
     * Release time of ball {@code i} (0-based) after arrival at the spot (s): settle, spin-up, and one cadence per
     * ball.
     */
    public static double releaseOffsetS(PlannerConfig c, int i, int pollen, boolean onTheMove, boolean spun) {
        double t = (onTheMove ? 0.0 : c.settleS) + (spun ? 0.0 : c.spinupS);
        for (int k = 1; k <= i; k++) {
            t += k < pollen ? c.cadencePollenS : c.cadenceNectarS;
        }
        return t;
    }

    /** A lane sweep of {@code lengthM} (s). */
    public static double sweepS(PlannerConfig c, double lengthM) {
        return Math.max(0.0, lengthM) / c.laneSweepMps;
    }
}
