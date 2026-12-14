package org.firstinspires.ftc.teamcode.math;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.Locale;
import java.util.Objects;

/** An immutable field point in inches (Pedro frame, see {@code Pose2}). Used for via points, targets and aim points. */
@PortedFrom("skeleton:logic/geometry/Point2.java")
public final class Point2 {
    public final double x;
    public final double y;

    public Point2(double x, double y) {
        this.x = x;
        this.y = y;
    }

    /** Straight-line distance in inches. */
    public double distanceTo(Point2 other) {
        return StrictMath.hypot(other.x - x, other.y - y);
    }

    /** This RED-frame point in the given alliance's frame (a half turn for BLUE). */
    public Point2 fromRed(Alliance alliance, double fieldSize) {
        return new Point2(alliance.fromRedX(x, fieldSize), alliance.fromRedY(y, fieldSize));
    }

    @Override
    public boolean equals(Object o) {
        if (!(o instanceof Point2)) {
            return false;
        }
        Point2 p = (Point2) o;
        return Double.compare(x, p.x) == 0 && Double.compare(y, p.y) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(x, y);
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "(%.1f, %.1f)", x, y);
    }
}
