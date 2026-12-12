package org.firstinspires.ftc.teamcode.queenbee.logic.shooter;

import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.queenbee.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.queenbee.logic.turret.TurretWrap;

/**
 * Range and turret angle to a field aim point from the robot pose. The turret axis is at robot (-100 mm, 0)
 * (concept-H.md 2.5). The Limelight rides the turret (option B); its aim trim ({@code logic.vision.LimelightTracker#aimTrimDeg},
 * the measured minus predicted tag bearing at capture time) is added to the robot-frame bearing by the caller, which then
 * converts with {@link #turretForBearing}. Pure Java.
 */
public final class AimSolver {
    /** Turret axis, robot frame (in). */
    public static final double TURRET_X_IN = -100.0 / 25.4;
    public static final double TURRET_Y_IN = 0.0;

    /** Range (in, floor distance from the turret axis) and the turret angle (deg) that points the shot at it. */
    public static final class Aim {
        public final double rangeIn;
        public final double turretDeg;
        public final double bearingDeg;

        Aim(double rangeIn, double turretDeg, double bearingDeg) {
            this.rangeIn = rangeIn;
            this.turretDeg = turretDeg;
            this.bearingDeg = bearingDeg;
        }
    }

    private AimSolver() {
    }

    public static Aim solve(Pose2 robot, Point2 target) {
        double tx = robot.fieldX(TURRET_X_IN, TURRET_Y_IN);
        double ty = robot.fieldY(TURRET_X_IN, TURRET_Y_IN);
        double dx = target.x - tx;
        double dy = target.y - ty;
        double range = Math.hypot(dx, dy);
        double fieldBearing = Math.atan2(dy, dx);
        double bearingDeg = TurretWrap.wrap180(Math.toDegrees(fieldBearing - robot.heading));
        return new Aim(range, TurretWrap.turretForBearing(bearingDeg), bearingDeg);
    }

    /** The turret angle for a robot-frame bearing (deg). */
    public static double turretForBearing(double bearingDeg) {
        return TurretWrap.turretForBearing(bearingDeg);
    }
}
