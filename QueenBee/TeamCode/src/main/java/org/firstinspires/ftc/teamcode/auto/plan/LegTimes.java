package org.firstinspires.ftc.teamcode.auto.plan;

/** Drive time between two poses. Pure, allocation-free. */
public interface LegTimes {
    /** Mean drive time (s), with the lift up or down (the acceleration cap). */
    double legTimeS(double fromXM, double fromYM, double fromHeadingRad, double toXM, double toYM, double toHeadingRad,
                    boolean liftUp);

    /** A straight-line trapezoid with the turn in parallel; ignores keep-outs [est]. */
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
