package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * Leg times that respect the HIVE keep-out (G417): a straight leg that would cross it goes around the two red-side
 * corners instead, timed as one straight leg of the same length plus a small cost per corner. The executor drives the
 * same corners ({@link #route}). Pure, allocation-free.
 */
public final class DetourLegTimes implements LegTimes {
    /** The slow-down at a bend (s) [est]. */
    public static final double CORNER_S = 0.12;
    /** Corner clearance beyond the keep-out (m): outside the avoider's margin too, or it stops the robot at the corner. */
    public static final double CORNER_GAP_M = StaticKeepOuts.HIVE_MARGIN_M + 0.03;
    /** The two red-side corners (audience side, rear side). */
    public static final double C_X = PlanField.HIVE_X_MIN - CORNER_GAP_M;
    public static final double C_AUD_Y = PlanField.HIVE_Y_MIN - CORNER_GAP_M;
    public static final double C_REAR_Y = PlanField.HIVE_Y_MAX + CORNER_GAP_M;
    public static final int MAX_CORNERS = 2;

    private final LegTimes base;

    public DetourLegTimes(LegTimes base) {
        this.base = base;
    }

    @Override
    public double legTimeS(double fx, double fy, double fh, double tx, double ty, double th, boolean liftUp) {
        if (!PlanField.segmentHitsKeepOut(fx, fy, tx, ty)) {
            return base.legTimeS(fx, fy, fh, tx, ty, th, liftUp);
        }
        int corners = choose(fx, fy, tx, ty);
        double len = length(fx, fy, tx, ty, corners);
        return base.legTimeS(0.0, 0.0, fh, len, 0.0, th, liftUp) + CORNER_S * count(corners);
    }

    /**
     * Writes the corners from (fx, fy) to (tx, ty) as x0, y0, x1, y1 into {@code out} and returns how many; zero for a
     * clear straight leg.
     */
    public static int route(double fx, double fy, double tx, double ty, double[] out) {
        if (!PlanField.segmentHitsKeepOut(fx, fy, tx, ty)) {
            return 0;
        }
int c = choose(fx, fy, tx, ty);
out[0] = C_X;
out[1] = FIRST_Y[c];
if (count(c) == 2) {
    out[2] = C_X;
    out[3] = LAST_Y[c];
}
return count(c);
    }

/** The y of the first and last corner by sequence code: audience, rear, audience then rear, rear then audience. */
private static final double[] FIRST_Y = {C_AUD_Y, C_REAR_Y, C_AUD_Y, C_REAR_Y};
private static final double[] LAST_Y = {C_AUD_Y, C_REAR_Y, C_REAR_Y, C_AUD_Y};
private static final int AUD_REAR = 2;

    private static int count(int c) {
        return c < AUD_REAR ? 1 : 2;
    }

    /** The shortest clear corner sequence; ties go to the lower code. */
    private static int choose(double fx, double fy, double tx, double ty) {
        int best = AUD_REAR;
        double bestLen = Double.MAX_VALUE;
        for (int c = 0; c < FIRST_Y.length; c++) {
            if (!clear(fx, fy, tx, ty, c)) {
                continue;
            }
            double l = length(fx, fy, tx, ty, c);
            if (l < bestLen) {
                bestLen = l;
                best = c;
            }
        }
        return best;
    }

    private static boolean clear(double fx, double fy, double tx, double ty, int c) {
return !PlanField.segmentHitsKeepOut(fx, fy, C_X, FIRST_Y[c])
        && !PlanField.segmentHitsKeepOut(C_X, LAST_Y[c], tx, ty);
    }

    private static double length(double fx, double fy, double tx, double ty, int c) {
double between = count(c) == 2 ? C_REAR_Y - C_AUD_Y : 0.0;
return dist(fx, fy, C_X, FIRST_Y[c]) + between + dist(C_X, LAST_Y[c], tx, ty);
    }

    private static double dist(double ax, double ay, double bx, double by) {
        double dx = bx - ax;
        double dy = by - ay;
        return StrictMath.sqrt(dx * dx + dy * dy);
    }
}
