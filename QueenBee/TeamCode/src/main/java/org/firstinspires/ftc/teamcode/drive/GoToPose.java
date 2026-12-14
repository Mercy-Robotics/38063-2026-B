package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.QbTuning.Drive;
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
    private GoToPose() {
    }

    public static double[] command(Pose2 now, Pose2 target, double maxPower) {
        double dx = target.x - now.x;
        double dy = target.y - now.y;
        double c = StrictMath.cos(now.heading);
        double s = StrictMath.sin(now.heading);
        double fwd = dx * c + dy * s;
        double left = -dx * s + dy * c;
        double cap = Math.min(maxPower, Drive.GOTO_MAX_POWER);
        double f = clamp(fwd * Drive.GOTO_KP_PER_IN, cap);
        double l = clamp(left * Drive.GOTO_KP_PER_IN, cap);
        double t = clamp(Angles.error(now.heading, target.heading) * Drive.GOTO_KP_PER_RAD, cap);
        return new double[]{f, l, t};
    }

    public static boolean arrived(Pose2 now, Pose2 target) {
        return now.distanceTo(target) <= Drive.GOTO_TOLERANCE_IN
                && Math.toDegrees(Angles.distance(now.heading, target.heading)) <= Drive.GOTO_TOLERANCE_DEG;
    }

    private static double clamp(double v, double cap) {
        return Math.max(-cap, Math.min(cap, v));
    }
}
