package org.firstinspires.ftc.fieldlab;

import java.util.Locale;

/**
 * Pinpoint against hub IMU: a change differing by more than {@link #LIMIT_DEG} [est] trips on one loop and stays
 * tripped. While moving, a lost heading also trips (fail toward a stop). Radians.
 */
public final class HeadingCheck {
    /** The disagreement that stops the card [est]. */
    public static final double LIMIT_DEG = 10.0;

    private final double limitRad;
    private boolean referenced;
    private double pinpoint0;
    private double imu0;
    private double disagreementRad;
    private double worstRad;
    private boolean tripped;
    private long checks;
    private String unreadable;

    public HeadingCheck() {
        this(LIMIT_DEG);
    }

    public HeadingCheck(double limitDeg) {
        this.limitRad = Math.toRadians(limitDeg);
    }

    /** Takes both headings as the common zero (call when still, before the moving part). Ignored once tripped. */
    public void reference(double pinpointRad, double imuRad) {
        if (tripped || !finite(pinpointRad) || !finite(imuRad)) {
            return;
        }
        pinpoint0 = pinpointRad;
        imu0 = imuRad;
        referenced = true;
        disagreementRad = 0.0;
    }

    /** Returns true when tripped. Nothing is compared before a reference or with a non-finite heading. */
    public boolean update(double pinpointRad, double imuRad) {
        if (tripped) {
            return true;
        }
        if (!referenced || !finite(pinpointRad) || !finite(imuRad)) {
            return false;
        }
        checks++;
        disagreementRad = wrap((pinpointRad - pinpoint0) - (imuRad - imu0));
        double a = Math.abs(disagreementRad);
        if (a > worstRad) {
            worstRad = a;
        }
        if (a > limitRad) {
            tripped = true;
        }
        return tripped;
    }

    /** As {@link #update}, but a non-finite heading after the reference trips the check. */
    public boolean updateWhileMoving(double pinpointRad, double imuRad) {
        if (tripped) {
            return true;
        }
        if (referenced && (!finite(pinpointRad) || !finite(imuRad))) {
            unreadable = !finite(imuRad) ? "hub IMU" : "Pinpoint";
            tripped = true;
            return true;
        }
        return update(pinpointRad, imuRad);
    }

    public boolean tripped() {
        return tripped;
    }

    public boolean referenced() {
        return referenced;
    }

    public double disagreementDeg() {
        return Math.toDegrees(disagreementRad);
    }

    public double worstDeg() {
        return Math.toDegrees(worstRad);
    }

    public long checks() {
        return checks;
    }

    /** Clears the trip and the reference (a new run). */
    public void reset() {
        tripped = false;
        referenced = false;
        disagreementRad = 0.0;
        worstRad = 0.0;
        unreadable = null;
    }

    /** The stop reason for the guard. */
    public String reason() {
        if (unreadable != null) {
            return unreadable + " heading unreadable while moving (the Pinpoint vs hub IMU check cannot run)";
        }
        return String.format(Locale.US, "heading disagreement %.1f deg (Pinpoint vs hub IMU, limit %.0f deg)",
                disagreementDeg(), Math.toDegrees(limitRad));
    }

    /** The screen line. */
    public String statusLine() {
        if (tripped) {
            return "Heading check: TRIPPED, " + reason();
        }
        if (!referenced) {
            return "Heading check: waiting for a still reference";
        }
        return String.format(Locale.US, "Heading check: ok (%.1f deg apart, worst %.1f)", disagreementDeg(), worstDeg());
    }

    /** An angle wrapped to [-pi, pi). */
    static double wrap(double a) {
        double r = (a + Math.PI) % (2.0 * Math.PI);
        if (r < 0.0) {
            r += 2.0 * Math.PI;
        }
        return r - Math.PI;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
