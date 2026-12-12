package org.firstinspires.ftc.teamcode.queenbee.logic.drive;

/**
 * Mecanum wheel powers and field-centric conversion. Forward and left are robot-frame (+x forward, +y left), turn is
 * counter-clockwise positive. Returns {fl, bl, fr, br} scaled so none exceeds 1. Pure Java.
 */
public final class MecanumMath {
    private MecanumMath() {
    }

    public static double[] wheels(double forward, double left, double turnCcw) {
        double fl = forward - left - turnCcw;
        double bl = forward + left - turnCcw;
        double fr = forward + left + turnCcw;
        double br = forward - left + turnCcw;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));
        return new double[]{fl / max, bl / max, fr / max, br / max};
    }

    /**
     * Field-centric: a stick push in field directions to robot (forward, left). {@code fieldX} away from the driver,
     * {@code fieldY} to the driver's left; heading in radians from the driver's forward.
     */
    public static double[] fieldToRobot(double fieldX, double fieldY, double headingRad) {
        double c = Math.cos(-headingRad);
        double s = Math.sin(-headingRad);
        return new double[]{fieldX * c - fieldY * s, fieldX * s + fieldY * c};
    }
}
