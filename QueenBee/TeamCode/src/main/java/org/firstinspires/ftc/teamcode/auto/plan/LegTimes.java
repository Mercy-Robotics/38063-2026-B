package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * Drive time between two poses (AUTO-PLANNER.md 8.6; AUTONOMY.md 6.5). Lane C implements it from the leg library and
 * the live paths ({@code nav/LegGraph}); {@link #STRAIGHT} is the stand-in until then. Pure, allocation-free. Contract
 * file: only the integrator changes it.
 */
public interface LegTimes {
    /** Mean drive time (s) from pose (fx, fy, fh) to (tx, ty, th), with the lift up or down (the acceleration cap). */
    double legTimeS(double fromXM, double fromYM, double fromHeadingRad, double toXM, double toYM, double toHeadingRad,
                    boolean liftUp);

    /**
     * Straight-line trapezoid: cruise 1.4 m/s, acceleration 0.328 g lift down or 0.284 g lift up (decision U-6), turn at
     * 180 deg/s in parallel; ignores keep-outs (AUTO-PLANNER.md 8.6 starting values [est]).
     */
    LegTimes STRAIGHT = new LegTimes() {
        private static final double CRUISE_MPS = 1.4;
        private static final double G = 9.80665;
        private static final double TURN_RAD_PER_S = StrictMath.PI;

        @Override
        public double legTimeS(double fromXM, double fromYM, double fromHeadingRad, double toXM, double toYM,
                               double toHeadingRad, boolean liftUp) {
            double a = (liftUp ? 0.284 : 0.328) * G;
            double d = StrictMath.hypot(toXM - fromXM, toYM - fromYM);
            double dRamp = CRUISE_MPS * CRUISE_MPS / a;
            double tDrive = d < dRamp ? 2.0 * StrictMath.sqrt(d / a) : d / CRUISE_MPS + CRUISE_MPS / a;
            double dh = StrictMath.abs(StrictMath.IEEEremainder(toHeadingRad - fromHeadingRad, 2.0 * StrictMath.PI));
            return StrictMath.max(tDrive, dh / TURN_RAD_PER_S);
        }
    };
}
