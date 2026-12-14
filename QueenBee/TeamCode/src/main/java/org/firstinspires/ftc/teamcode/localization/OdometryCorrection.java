package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * The field-from-odometry correction (decisions 14 and 15). The Pinpoint keeps integrating in its own frame and is never written
 * while the robot moves: a correction from the wall sensors, the Limelight tags, or a contact re-anchor only changes this rigid
 * transform (a rotation {@code dh} and a shift), so no motion the Pinpoint integrates between its read and a write can be lost,
 * and its heading is never touched unless a heading correction is actually applied.
 * <p>
 * field pose = rotate(odometry position, dh) + (tx, ty); field heading = odometry heading + dh. A correction (dx, dy, dHeading)
 * of the current field pose turns the transform about the robot's current position, so later motion follows the corrected
 * heading. {@link #anchor} (a start pose, robot at rest) resets it so the current odometry reads as the given field pose. Inches
 * and radians. Pure Java.
 */
@PortedFrom("skeleton:logic/drive/OdometryCorrection.java")
public final class OdometryCorrection {
    private double dh;
    private double tx;
    private double ty;

    /** The field pose for a raw odometry pose. */
    public Pose2 toField(Pose2 odo) {
        double c = StrictMath.cos(dh);
        double s = StrictMath.sin(dh);
        return new Pose2(odo.x * c - odo.y * s + tx, odo.x * s + odo.y * c + ty, odo.heading + dh);
    }

    /** A raw odometry velocity (vx, vy, in the odometry frame) turned into the field frame. */
    public double[] velocityToField(double vx, double vy) {
        double c = StrictMath.cos(dh);
        double s = StrictMath.sin(dh);
        return new double[]{vx * c - vy * s, vx * s + vy * c};
    }

    /**
     * Moves the field pose of the current odometry reading {@code odo} by (dx, dy, dHeading) (in, rad). The raw odometry is not
     * changed. A heading correction turns the frame about the current robot position.
     */
    public void correct(Pose2 odo, double dx, double dy, double dHeading) {
        Pose2 f = toField(odo);
        double targetX = f.x + dx;
        double targetY = f.y + dy;
        dh += dHeading;
        double c = StrictMath.cos(dh);
        double s = StrictMath.sin(dh);
        tx = targetX - (odo.x * c - odo.y * s);
        ty = targetY - (odo.x * s + odo.y * c);
    }

    /** Makes the raw odometry reading {@code odo} read as {@code field} (a start pose, robot at rest). */
    public void anchor(Pose2 odo, Pose2 field) {
        dh = field.heading - odo.heading;
        double c = StrictMath.cos(dh);
        double s = StrictMath.sin(dh);
        tx = field.x - (odo.x * c - odo.y * s);
        ty = field.y - (odo.x * s + odo.y * c);
    }

    /** No correction (field = odometry). */
    public void clear() {
        dh = 0.0;
        tx = 0.0;
        ty = 0.0;
    }

    /** The heading part of the correction (rad). */
    public double headingRad() {
        return dh;
    }
}
