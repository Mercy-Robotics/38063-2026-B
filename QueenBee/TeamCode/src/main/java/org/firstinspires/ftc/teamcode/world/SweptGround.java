package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * When our own robot last covered each bit of the floor: proof without a camera that no ball lies there. A ball is taken in
 * or pushed away by the robot's body, and can only roll back in later, so the proof is short-lived.
 */
public final class SweptGround {
    static final double CELL_M = 0.04;
    private static final int N = (int) Math.ceil(FieldFrames.SIZE_M / CELL_M);
    /** The proof lasts this long (s) [est]: the back-up to the standoff and the swing. */
    public static final double FRESH_S = 3.0;
    /** The sides may be this much narrower (m): a ball there would still stick out past the robot's side. */
    private static final double SIDE_SPARE_M = 0.03;

    private final double[] coveredS = new double[N * N];
    private double nowS;

    SweptGround() {
        clear();
    }

    void clear() {
        Arrays.fill(coveredS, Double.NEGATIVE_INFINITY);
    }

    /** The robot stands here now. */
    void cover(double xM, double yM, double headingRad, double tS) {
        nowS = tS;
        visit(xM, yM, headingRad, -QbConfig.Size.EXTENT_REAR_M, QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_LEFT_M, true);
    }

    /** The robot covered all the floor ahead of its front, out to {@code reachM} from its center, a moment ago. */
    public boolean proves(double xM, double yM, double headingRad, double reachM) {
        return visit(xM, yM, headingRad, QbConfig.Size.EXTENT_FRONT_M, reachM, QbConfig.Size.EXTENT_LEFT_M - SIDE_SPARE_M, false);
    }

    /** Every cell centered in the robot-frame box: marks it, or checks that it is fresh. Off the field nothing can lie. */
    private boolean visit(double xM, double yM, double headingRad, double from, double to, double half, boolean mark) {
        double c = StrictMath.cos(headingRad);
        double s = StrictMath.sin(headingRad);
        double mid = 0.5 * (from + to);
        double cx = xM + c * mid;
        double cy = yM + s * mid;
        double r = StrictMath.hypot(0.5 * (to - from), half);
        int x1 = Math.min(N - 1, (int) ((cx + r) / CELL_M));
        int y1 = Math.min(N - 1, (int) ((cy + r) / CELL_M));
        for (int iy = Math.max(0, (int) ((cy - r) / CELL_M)); iy <= y1; iy++) {
            for (int ix = Math.max(0, (int) ((cx - r) / CELL_M)); ix <= x1; ix++) {
                double dx = (ix + 0.5) * CELL_M - xM;
                double dy = (iy + 0.5) * CELL_M - yM;
                double along = c * dx + s * dy;
                if (along < from || along > to || Math.abs(c * dy - s * dx) > half) {
                    continue;
                }
                if (mark) {
                    coveredS[iy * N + ix] = nowS;
                } else if (!(nowS - coveredS[iy * N + ix] <= FRESH_S)) {
                    return false;
                }
            }
        }
        return true;
    }
}
