package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * Placeholder point-to-pose controller for the AUTO skeleton (P on position and heading, power capped). Replace with Pedro
 * Pathing once the drive is tuned (the Pedro libraries are already in build.dependencies.gradle). Pure Java.
 * Returns robot-frame {forward, left, turnCcw} powers.
 */
@PortedFrom("skeleton:logic/drive/GoToPose.java")
public final class GoToPose {
    /** Go-to-pose position gain. */
    private static final double GOTO_KP_PER_IN = 0.06;
    /** Go-to-pose heading gain. */
    private static final double GOTO_KP_PER_RAD = 1.2;
    /** Largest drive power go-to-pose may use. */
    private static final double GOTO_MAX_POWER = 0.6;
    /** Go-to-pose arrives within this distance. */
    private static final double GOTO_TOLERANCE_IN = 1.0;
    /** Go-to-pose arrives within this heading error. */
    private static final double GOTO_TOLERANCE_DEG = 3.0;

    private GoToPose() {
    }

    public static double[] command(Pose2 now, Pose2 target, double maxPower) {
        double dx = target.x - now.x;
        double dy = target.y - now.y;
        double c = StrictMath.cos(now.heading);
        double s = StrictMath.sin(now.heading);
        double fwd = dx * c + dy * s;
        double left = -dx * s + dy * c;
        double cap = Math.min(maxPower, GOTO_MAX_POWER);
        double f = clamp(fwd * GOTO_KP_PER_IN, cap);
        double l = clamp(left * GOTO_KP_PER_IN, cap);
        double t = clamp(Angles.error(now.heading, target.heading) * GOTO_KP_PER_RAD, cap);
        return new double[]{f, l, t};
    }

    public static boolean arrived(Pose2 now, Pose2 target) {
        return now.distanceTo(target) <= GOTO_TOLERANCE_IN
                && Math.toDegrees(Angles.distance(now.heading, target.heading)) <= GOTO_TOLERANCE_DEG;
    }

    private static double clamp(double v, double cap) {
        return Math.max(-cap, Math.min(cap, v));
    }
}
