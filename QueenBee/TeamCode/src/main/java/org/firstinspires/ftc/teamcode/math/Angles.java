package org.firstinspires.ftc.teamcode.math;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Angle helpers. The logic packages use RADIANS, counter-clockwise positive, range (-PI, PI]; hardware adapters convert once.
 * Pedro gives 0 to 2*PI and the Limelight degrees. Never subtract headings directly: use {@link #error}. Pure Java (no FTC SDK).
 */
@PortedFrom("skeleton:logic/geometry/Angles.java")
public final class Angles {
    /** A full turn, in radians (360 degrees). */
    public static final double TWO_PI = 2.0 * Math.PI;

    private Angles() {
    }

    /** Wraps an angle into (-PI, PI]. */
    public static double normalize(double radians) {
        // Java's % keeps the input's sign, so the result is in (-2*PI, 2*PI); the checks fold it into (-PI, PI].
        double a = radians % TWO_PI;
        if (a <= -Math.PI) {
            a += TWO_PI;
        } else if (a > Math.PI) {
            a -= TWO_PI;
        }
        return a;
    }

    /** Shortest signed turn from {@code from} to {@code to}, in radians (-PI, PI]; positive = counter-clockwise. */
    public static double error(double from, double to) {
        return normalize(to - from);
    }

    /** Absolute value of {@link #error}: the angle between two headings, 0 to PI radians. */
    public static double distance(double a, double b) {
        return Math.abs(error(a, b));
    }

    /** Rotates a heading by half a turn (rear-facing shooter, red/blue flip). */
    public static double opposite(double radians) {
        return normalize(radians + Math.PI);
    }
}
