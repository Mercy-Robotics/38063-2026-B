package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Axon servo feedback (the hood and the FLOWER shovel): the analog wire's volts as an angle, and the
 * two-point calibration map. The IOs log raw volts ({@code hoodFeedbackV}, {@code feedbackV});
 * logic converts with these. The write side of the skeleton's {@code AxonServo} is {@link CachedServo} now.
 */
@PortedFrom("skeleton:hardware/AxonServo.java")
public final class AxonFeedback {
    /** Axon feedback voltage at 360 deg. */
    private static final double AXON_VOLTS_FULL = 3.3; // VERIFY

    private AxonFeedback() {
    }

    /** Feedback volts to degrees (0 to 360 over {@link #AXON_VOLTS_FULL}); NaN stays NaN. */
    public static double degrees(double volts) {
        return volts / AXON_VOLTS_FULL * 360.0;
    }

    /** Linear map of {@code value} through the points (v0, p0) and (v1, p1); p0 when the points share v. */
    public static double map(double value, double v0, double p0, double v1, double p1) {
        if (v1 == v0) {
            return p0;
        }
        return p0 + (value - v0) * (p1 - p0) / (v1 - v0);
    }
}
