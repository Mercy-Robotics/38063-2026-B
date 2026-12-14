package org.firstinspires.ftc.teamcode.math;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Immutable field pose: x, y in inches, heading in radians (0 = +x, counter-clockwise positive). +x toward blue, +y away from the audience.
 * Robot frame (forward, left): +forward = intake end, +left = 90 deg counter-clockwise; origin = rotation center.
 */
@PortedFrom("skeleton:logic/geometry/Pose2.java")
public final class Pose2 {
    /** Field x in inches (0 at the red wall, grows toward blue). */
    public final double x;
    /** Field y in inches (0 at the audience wall, grows away from it). */
    public final double y;
    /** Heading in radians, counter-clockwise positive, 0 = facing +x, wrapped into (-PI, PI]. */
    public final double heading;

    public Pose2(double x, double y, double headingRadians) {
        this.x = x;
        this.y = y;
        this.heading = Angles.normalize(headingRadians);
    }

    /** Pose from a heading in degrees. */
    public static Pose2 ofDegrees(double x, double y, double headingDegrees) {
        return new Pose2(x, y, Math.toRadians(headingDegrees));
    }

    /** The heading in degrees, in (-180, 180]. */
    public double headingDegrees() {
        return Math.toDegrees(heading);
    }

    /** Same position, new heading (radians). */
    public Pose2 withHeading(double headingRadians) {
        return new Pose2(x, y, headingRadians);
    }

    /** Straight-line distance in inches (headings ignored). */
    public double distanceTo(Pose2 other) {
        return StrictMath.hypot(other.x - x, other.y - y);
    }

    /** Straight-line distance in inches to the field point (px, py). */
    public double distanceTo(double px, double py) {
        return StrictMath.hypot(px - x, py - y);
    }

    /** Field x (in) of a point given in this pose's robot frame ({@code forward}, {@code left} in inches). */
    public double fieldX(double forward, double left) {
        return x + forward * StrictMath.cos(heading) - left * StrictMath.sin(heading);
    }

    /** Field y (in) of a point given in this pose's robot frame. */
    public double fieldY(double forward, double left) {
        return y + forward * StrictMath.sin(heading) + left * StrictMath.cos(heading);
    }

    /** Forward component (in) of a field point in this pose's robot frame. */
    public double forwardOf(double fieldX, double fieldY) {
        return (fieldX - x) * StrictMath.cos(heading) + (fieldY - y) * StrictMath.sin(heading);
    }

    /** Left component (in) of a field point in this pose's robot frame. */
    public double leftOf(double fieldX, double fieldY) {
        return -(fieldX - x) * StrictMath.sin(heading) + (fieldY - y) * StrictMath.cos(heading);
    }

    @Override
    public String toString() {
        return String.format("(%.2f, %.2f, %.1f deg)", x, y, headingDegrees());
    }
}
