package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The G409 spill keep-out: while a CELL tips, its balls fall and roll out from under it, and a robot may not catch or
 * deflect them. A circle about the floor point under the tipping CELL's aim point, from the tip start for {@link
 * #FALL_S}. RED frame, meters. Pure and allocation-free.
 */
public final class SpillFallZone {
    /** How far the balls reach from under the CELL (40 in) [VERIFY: film a first tip]. */
    public static final double REACH_M = 40.0 * PlanField.M_PER_IN;
    /** Margin on the reach (6 in) [VERIFY]. */
    public static final double MARGIN_M = 6.0 * PlanField.M_PER_IN;
    public static final double RADIUS_M = REACH_M + MARGIN_M;
    /** The fall window from the tip start (s) [VERIFY: film a first tip]. */
    public static final double FALL_S = 1.0;
    /** The footprint's half extents (m): front and side. */
    public static final double HALF_X_M = QbConfig.Size.EXTENT_FRONT_M;
    public static final double HALF_Y_M = QbConfig.Size.EXTENT_LEFT_M;
    /** Path sampling step (m). */
    public static final double SAMPLE_M = 0.02;

    private SpillFallZone() {
    }

    public static double centerX() {
        return PlanField.AIM_X_M;
    }

    public static double centerY(boolean audienceCell) {
        return audienceCell ? PlanField.AIM_AUD_Y_M : PlanField.AIM_REAR_Y_M;
    }

    /** Distance (m) from a point to the robot's footprint at pose (x, y, h); 0 under it. */
    public static double footprintDistance(double px, double py, double x, double y, double h) {
        double c = StrictMath.cos(h);
        double s = StrictMath.sin(h);
        double dx = px - x;
        double dy = py - y;
        // the point in the robot frame
        double u = c * dx + s * dy;
        double v = -s * dx + c * dy;
        double ou = Math.max(0.0, Math.abs(u) - HALF_X_M);
        double ov = Math.max(0.0, Math.abs(v) - HALF_Y_M);
        return StrictMath.sqrt(ou * ou + ov * ov);
    }

    /** True when the footprint at (x, y, h) overlaps the keep-out of the tipping CELL. */
    public static boolean footprintInside(boolean audienceCell, double x, double y, double h) {
        return footprintDistance(centerX(), centerY(audienceCell), x, y, h) < RADIUS_M;
    }

    /**
     * Whether a straight move at heading h puts any part of the footprint inside the keep-out. Both end points count,
     * so a robot already inside that drives out is caught too; a move under 1 mm is no move.
     */
    public static boolean pathEnters(boolean audienceCell, double ax, double ay, double bx, double by, double h) {
        double dx = bx - ax;
        double dy = by - ay;
        double len = StrictMath.sqrt(dx * dx + dy * dy);
        if (len < 0.001) {
            return false;
        }
        int n = Math.max(1, (int) StrictMath.ceil(len / SAMPLE_M));
        double cx = centerX();
        double cy = centerY(audienceCell);
        for (int i = 0; i <= n; i++) {
            double u = i / (double) n;
            if (footprintDistance(cx, cy, ax + u * dx, ay + u * dy, h) < RADIUS_M) {
                return true;
            }
        }
        return false;
    }
}
