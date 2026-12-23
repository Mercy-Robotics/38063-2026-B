package org.firstinspires.ftc.teamcode.core;

/** The escapement's software limits: a tuned angle can never drive the pads into a stop. */
@PortedFrom("skeleton:logic/control/SoftLimits.java")
public final class SoftLimits {
    /** Pad angles at the open and clamped hard stops, and the gap kept from each (deg). */
    public static final double ESCAPEMENT_OPEN_STOP_DEG = 0.0;
    public static final double ESCAPEMENT_CLAMPED_STOP_DEG = 12.81;
    public static final double ESCAPEMENT_STOP_MARGIN_DEG = 0.5;

    private SoftLimits() {
    }

    /** A pad angle (deg from the open stop) kept inside both stops; NaN becomes open (the rest). */
    public static double escapementDeg(double deg) {
        double lo = ESCAPEMENT_OPEN_STOP_DEG + ESCAPEMENT_STOP_MARGIN_DEG;
        double hi = ESCAPEMENT_CLAMPED_STOP_DEG - ESCAPEMENT_STOP_MARGIN_DEG;
        double x = Double.isNaN(deg) ? lo : deg;
        return Math.max(lo, Math.min(hi, x));
    }

    /** {@link #escapementDeg} in radians. */
    public static double escapementRad(double rad) {
        return Math.toRadians(escapementDeg(Math.toDegrees(rad)));
    }
}
