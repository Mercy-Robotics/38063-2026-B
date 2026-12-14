package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Point2;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.firstinspires.ftc.teamcode.subsystems.TurretWrap;

/**
 * Range and turret angle to a field aim point from the robot pose. The turret axis is at robot (-100 mm, 0)
 * (concept-H.md 2.5). The Limelight rides the turret (option B); its aim trim ({@code localization.LimelightTracker#aimTrimDeg},
 * the measured minus predicted tag bearing at capture time) is added to the robot-frame bearing by the caller, which then
 * converts with {@link #turretForBearing}. Pure Java.
 */
@PortedFrom(value = "skeleton:logic/shooter/AimSolver.java", retireIn = "M4")
public final class AimSolver {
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
        double tx = robot.fieldX(Turret.AXIS_X_IN, Turret.AXIS_Y_IN);
        double ty = robot.fieldY(Turret.AXIS_X_IN, Turret.AXIS_Y_IN);
        double dx = target.x - tx;
        double dy = target.y - ty;
        double range = StrictMath.hypot(dx, dy);
        double fieldBearing = StrictMath.atan2(dy, dx);
        double bearingDeg = TurretWrap.wrap180(Math.toDegrees(fieldBearing - robot.heading));
        return new Aim(range, TurretWrap.turretForBearing(bearingDeg), bearingDeg);
    }

    /** The turret angle for a robot-frame bearing (deg). */
    public static double turretForBearing(double bearingDeg) {
        return TurretWrap.turretForBearing(bearingDeg);
    }
}
