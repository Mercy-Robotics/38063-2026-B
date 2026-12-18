package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The planner's G409 spill fall keep-out (AUTO-PLANNER.md 5.2): while a CELL tips, its balls fall and roll out from
 * under it, and G409 bans catching or deflecting them. The keep-out is a circle of {@link #REACH_M} plus
 * {@link #MARGIN_M} about the floor point under the tipping CELL's aim point, from the tip start (the tipping ball
 * lands) for {@link #FALL_S}. A drive leg must not move the robot's footprint inside it during that window; a robot
 * that is standing where it just shot may stay (AUTO-ROUTES.md 3). RED frame, meters. Pure and allocation-free.
 */
public final class SpillFallZone {
    /** How far the falling balls reach from under the CELL (40 in, StarterBot value) [VERIFY: film a first tip]. */
    public static final double REACH_M = 40.0 * PlanField.M_PER_IN;
    /** Margin on the reach (6 in) [VERIFY]. */
    public static final double MARGIN_M = 6.0 * PlanField.M_PER_IN;
    /** The keep-out radius (m). */
    public static final double RADIUS_M = REACH_M + MARGIN_M;
    /** The fall window from the tip start (s) [VERIFY: film a first tip]. */
    public static final double FALL_S = 1.0;
    /** The robot footprint's half extents (m): front and side. */
    public static final double HALF_X_M = QbConfig.Size.EXTENT_FRONT_M;
    public static final double HALF_Y_M = QbConfig.Size.EXTENT_LEFT_M;
    /** Path sampling step for {@link #pathEnters} (m). */
    public static final double SAMPLE_M = 0.02;

    private SpillFallZone() {
    }

    /** The keep-out center's x (m): under the red aim column. */
    public static double centerX() {
        return PlanField.AIM_X_M;
    }

    /** The keep-out center's y (m) for the tipping CELL (audience below the pivot plane, rear above). */
    public static double centerY(boolean audienceCell) {
        return audienceCell ? PlanField.AIM_AUD_Y_M : PlanField.AIM_REAR_Y_M;
    }

    /**
     * Distance (m) from a point to the robot's footprint at pose (x, y, h): 0 when the point is under the footprint.
     */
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
     * True when a straight move from (ax, ay) to (bx, by) at heading h puts any part of the footprint inside the
     * keep-out of the tipping CELL. Both end points count, so a robot already inside that drives out is caught too (it
     * moves inside the circle). A move shorter than 1 mm is no move (false).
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
