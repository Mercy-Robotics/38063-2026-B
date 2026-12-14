package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Mecanum wheel powers and field-centric conversion. Forward and left are robot-frame (+x forward, +y left), turn is
 * counter-clockwise positive. Returns {fl, bl, fr, br} scaled so none exceeds 1. Pure Java.
 */
@PortedFrom("skeleton:logic/drive/MecanumMath.java")
public final class MecanumMath {
    private MecanumMath() {
    }

    public static double[] wheels(double forward, double left, double turnCcw) {
        return wheels(forward, left, turnCcw, new double[4]);
    }

    /** The same mix written into {@code out} ({fl, bl, fr, br}, length 4 or more); returns {@code out}. No allocation. */
    public static double[] wheels(double forward, double left, double turnCcw, double[] out) {
        double fl = forward - left - turnCcw;
        double bl = forward + left - turnCcw;
        double fr = forward + left + turnCcw;
        double br = forward - left + turnCcw;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        out[0] = fl / max;
        out[1] = bl / max;
        out[2] = fr / max;
        out[3] = br / max;
        return out;
    }

    /**
     * Field-centric: a stick push in field directions to robot (forward, left). {@code fieldX} away from the driver,
     * {@code fieldY} to the driver's left; heading in radians from the driver's forward.
     */
    public static double[] fieldToRobot(double fieldX, double fieldY, double headingRad) {
        double c = StrictMath.cos(-headingRad);
        double s = StrictMath.sin(-headingRad);
        return new double[]{fieldX * c - fieldY * s, fieldX * s + fieldY * c};
    }
}
