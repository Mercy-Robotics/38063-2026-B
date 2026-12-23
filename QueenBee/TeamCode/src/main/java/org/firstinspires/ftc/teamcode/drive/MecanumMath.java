package org.firstinspires.ftc.teamcode.drive;

/** Forward and left are robot-frame, turn is counter-clockwise positive. */
public final class MecanumMath {
    private MecanumMath() {
    }

    /** Writes {fl, bl, fr, br} into {@code out}, scaled so none exceeds 1, and returns it. */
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
}
