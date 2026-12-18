package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * Leg times that respect the HIVE keep-out (G417) on our half until lane C's {@code nav/LegGraph} lands: a straight leg
 * that would cross the grown HIVE frame goes around its two red-side corners instead, and the time is one trapezoid
 * profile over the whole polyline (the base {@link LegTimes} on an equivalent straight leg) plus a small cost per
 * corner. The executor drives the same corners ({@link #route}). Pure, allocation-free.
 */
public final class DetourLegTimes implements LegTimes {
    /** Time added per corner (s): the slow-down at the bend [est]. */
    public static final double CORNER_S = 0.12;
    /** Corner clearance beyond the keep-out (m) [TUNE]. */
    public static final double CORNER_GAP_M = 0.02;
    /** The two red-side corners of the keep-out (audience side, rear side). */
    public static final double C_X = PlanField.HIVE_X_MIN - CORNER_GAP_M;
    public static final double C_AUD_Y = PlanField.HIVE_Y_MIN - CORNER_GAP_M;
    public static final double C_REAR_Y = PlanField.HIVE_Y_MAX + CORNER_GAP_M;
    /** Most corners a route takes. */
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
     * The corners of the route from (fx, fy) to (tx, ty): writes up to {@link #MAX_CORNERS} points as x0, y0, x1, y1
     * into {@code out} and returns how many. Zero for a clear straight leg.
     */
    public static int route(double fx, double fy, double tx, double ty, double[] out) {
        if (!PlanField.segmentHitsKeepOut(fx, fy, tx, ty)) {
            return 0;
        }
        int c = choose(fx, fy, tx, ty);
        int k = 0;
        if (c == AUD || c == AUD_REAR) {
            out[2 * k] = C_X;
            out[2 * k + 1] = C_AUD_Y;
            k++;
        }
        if (c == REAR || c == AUD_REAR || c == REAR_AUD) {
            out[2 * k] = C_X;
            out[2 * k + 1] = C_REAR_Y;
            k++;
        }
        if (c == REAR_AUD) {
            out[2 * k] = C_X;
            out[2 * k + 1] = C_AUD_Y;
            k++;
        }
        return k;
    }

    private static final int AUD = 1;
    private static final int REAR = 2;
    private static final int AUD_REAR = 3;
    private static final int REAR_AUD = 4;

    private static int count(int c) {
        return c == AUD || c == REAR ? 1 : 2;
    }

    /** The shortest clear corner sequence (ties: the audience corner first). */
    private static int choose(double fx, double fy, double tx, double ty) {
        int best = AUD_REAR;
        double bestLen = Double.MAX_VALUE;
        for (int c = AUD; c <= REAR_AUD; c++) {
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
        switch (c) {
            case AUD:
                return !PlanField.segmentHitsKeepOut(fx, fy, C_X, C_AUD_Y) && !PlanField.segmentHitsKeepOut(C_X, C_AUD_Y, tx, ty);
            case REAR:
                return !PlanField.segmentHitsKeepOut(fx, fy, C_X, C_REAR_Y)
                        && !PlanField.segmentHitsKeepOut(C_X, C_REAR_Y, tx, ty);
            case AUD_REAR:
                return !PlanField.segmentHitsKeepOut(fx, fy, C_X, C_AUD_Y)
                        && !PlanField.segmentHitsKeepOut(C_X, C_REAR_Y, tx, ty);
            default:
                return !PlanField.segmentHitsKeepOut(fx, fy, C_X, C_REAR_Y)
                        && !PlanField.segmentHitsKeepOut(C_X, C_AUD_Y, tx, ty);
        }
    }

    private static double length(double fx, double fy, double tx, double ty, int c) {
        switch (c) {
            case AUD:
                return dist(fx, fy, C_X, C_AUD_Y) + dist(C_X, C_AUD_Y, tx, ty);
            case REAR:
                return dist(fx, fy, C_X, C_REAR_Y) + dist(C_X, C_REAR_Y, tx, ty);
            case AUD_REAR:
                return dist(fx, fy, C_X, C_AUD_Y) + (C_REAR_Y - C_AUD_Y) + dist(C_X, C_REAR_Y, tx, ty);
            default:
                return dist(fx, fy, C_X, C_REAR_Y) + (C_REAR_Y - C_AUD_Y) + dist(C_X, C_AUD_Y, tx, ty);
        }
    }

    private static double dist(double ax, double ay, double bx, double by) {
        double dx = bx - ax;
        double dy = by - ay;
        return StrictMath.sqrt(dx * dx + dy * dy);
    }
}
