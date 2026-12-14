package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.firstinspires.ftc.teamcode.config.QbTuning.Vision;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * Limelight math for the option B mount (decision 12: on the turret). Pure Java.
 * <ul>
 *   <li>Camera pose: the lens is fixed to the turret, so its robot-frame position is the turret axis plus the lens offset at
 *       turret 0 turned by the turret angle; its yaw is {@link Vision#CAMERA_YAW_AT_TURRET0_DEG} plus the turret angle; its
 *       height is {@link Vision#CAMERA_Z_LOWERED_MM} plus the lift height.</li>
 *   <li>Pitch-corrected bearing (decision 15): the camera is pitched up by p, so tx is not the horizontal bearing. With the ray
 *       (1, tan tx, tan ty) in the camera frame, the level-frame bearing to the right is atan2(tan tx, cos p - tan ty sin p) and
 *       the elevation is atan2(sin p + tan ty cos p, hypot(cos p - tan ty sin p, tan tx)).</li>
 *   <li>Portrait: {@link Vision#RAW_TXTY_ROLL_DEG} turns the reported (tx, ty) back upright when the Limelight OS does not.</li>
 * </ul>
 * Angles: bearings are counter-clockwise positive (robot and field convention); tx is right-positive ({@link Vision#TX_SIGN}).
 */
@PortedFrom("skeleton:logic/vision/LimelightGeometry.java")
public final class LimelightGeometry {
    private LimelightGeometry() {
    }

    /** A camera pose: field position (in), yaw (rad, ccw from +x), height (in). */
    public static final class CameraPose {
        public final double x;
        public final double y;
        public final double yaw;
        public final double z;

        public CameraPose(double x, double y, double yaw, double z) {
            this.x = x;
            this.y = y;
            this.yaw = yaw;
            this.z = z;
        }
    }

    /** Lens position in the robot frame (mm) at a turret angle: {forward, left}. */
    public static double[] lensInRobotMm(double turretDeg) {
        double t = Math.toRadians(turretDeg);
        double cx = Vision.CAMERA_AT_TURRET0_X_MM;
        double cy = Vision.CAMERA_AT_TURRET0_Y_MM;
        double axisX = Turret.AXIS_X_IN * 25.4;
        double axisY = Turret.AXIS_Y_IN * 25.4;
        return new double[]{axisX + cx * StrictMath.cos(t) - cy * StrictMath.sin(t), axisY + cx * StrictMath.sin(t) + cy * StrictMath.cos(t)};
    }

    /** Camera yaw in the robot frame (deg) at a turret angle. */
    public static double yawInRobotDeg(double turretDeg) {
        return Vision.CAMERA_YAW_AT_TURRET0_DEG + turretDeg;
    }

    /** The camera's field pose for a robot pose, turret angle (deg), and lift height (mm). */
    public static CameraPose cameraPose(Pose2 robot, double turretDeg, double liftMm) {
        double[] lens = lensInRobotMm(turretDeg);
        double fx = robot.fieldX(lens[0] / 25.4, lens[1] / 25.4);
        double fy = robot.fieldY(lens[0] / 25.4, lens[1] / 25.4);
        double yaw = robot.heading + Math.toRadians(yawInRobotDeg(turretDeg));
        double lift = Double.isNaN(liftMm) ? 0.0 : liftMm;
        return new CameraPose(fx, fy, yaw, (Vision.CAMERA_Z_LOWERED_MM + lift) / 25.4);
    }

    /** The reported (tx, ty) turned upright by {@link Vision#RAW_TXTY_ROLL_DEG} (portrait mount): {tx, ty} in deg. */
    public static double[] upright(double txDeg, double tyDeg) {
        double roll = Math.toRadians(Vision.RAW_TXTY_ROLL_DEG);
        if (roll == 0.0) {
            return new double[]{txDeg, tyDeg};
        }
        double r = StrictMath.tan(Math.toRadians(txDeg));
        double u = StrictMath.tan(Math.toRadians(tyDeg));
        double r2 = r * StrictMath.cos(roll) - u * StrictMath.sin(roll);
        double u2 = r * StrictMath.sin(roll) + u * StrictMath.cos(roll);
        return new double[]{Math.toDegrees(StrictMath.atan(r2)), Math.toDegrees(StrictMath.atan(u2))};
    }

    /** Pitch-corrected horizontal bearing (deg, counter-clockwise positive) of an upright (tx, ty) at a camera pitch. */
    public static double bearingDeg(double txDeg, double tyDeg, double pitchDeg) {
        double r = StrictMath.tan(Math.toRadians(Vision.TX_SIGN * txDeg));
        double u = StrictMath.tan(Math.toRadians(tyDeg));
        double p = Math.toRadians(pitchDeg);
        return -Math.toDegrees(StrictMath.atan2(r, StrictMath.cos(p) - u * StrictMath.sin(p)));
    }

    /** Elevation above horizontal (deg) of an upright (tx, ty) at a camera pitch. */
    public static double elevationDeg(double txDeg, double tyDeg, double pitchDeg) {
        double r = StrictMath.tan(Math.toRadians(Vision.TX_SIGN * txDeg));
        double u = StrictMath.tan(Math.toRadians(tyDeg));
        double p = Math.toRadians(pitchDeg);
        double f = StrictMath.cos(p) - u * StrictMath.sin(p);
        return Math.toDegrees(StrictMath.atan2(StrictMath.sin(p) + u * StrictMath.cos(p), StrictMath.hypot(f, r)));
    }

    /** The (tx, ty) (deg) an upright camera reports for a level-frame bearing (ccw) and elevation: the inverse of the two above. */
    public static double[] txTyFor(double bearingDeg, double elevationDeg, double pitchDeg) {
        double b = Math.toRadians(bearingDeg);
        double e = Math.toRadians(elevationDeg);
        double p = Math.toRadians(pitchDeg);
        // Level-frame ray (forward, right, up), then into the camera frame (pitched up by p).
        double fl = StrictMath.cos(e) * StrictMath.cos(b);
        double rl = -StrictMath.cos(e) * StrictMath.sin(b);
        double ul = StrictMath.sin(e);
        double fc = fl * StrictMath.cos(p) + ul * StrictMath.sin(p);
        double uc = -fl * StrictMath.sin(p) + ul * StrictMath.cos(p);
        double tx = Math.toDegrees(StrictMath.atan2(rl, fc)) / Vision.TX_SIGN;
        double ty = Math.toDegrees(StrictMath.atan2(uc, fc));
        return new double[]{tx, ty};
    }

    /** Predicted level-frame bearing (deg, ccw) from a camera pose to a field point. */
    public static double predictedBearingDeg(CameraPose cam, double px, double py) {
        double a = StrictMath.atan2(py - cam.y, px - cam.x) - cam.yaw;
        return Math.toDegrees(StrictMath.atan2(StrictMath.sin(a), StrictMath.cos(a)));
    }

    /** Predicted elevation (deg) from a camera pose to a field point at height pz (in). */
    public static double predictedElevationDeg(CameraPose cam, double px, double py, double pz) {
        return Math.toDegrees(StrictMath.atan2(pz - cam.z, StrictMath.hypot(px - cam.x, py - cam.y)));
    }
}
