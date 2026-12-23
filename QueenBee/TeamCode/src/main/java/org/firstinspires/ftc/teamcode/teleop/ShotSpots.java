package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The TeleOp score spots: {@link #COUNT} spots around our up CELL's aim point, facing away from it so the turret (0 deg
 * = out the back) needs the least travel. Bearing 0 points straight out of the CELL; a positive one turns toward our
 * alliance wall. Written for RED and flipped for BLUE. Field frame F, SI.
 */
public final class ShotSpots {
    /** Distance of the spots from the aim point. */
    double rangeM = 0.99;
    /** Bearing of the middle spot. */
    private static final double SCORE_SPOT_BEARING_RAD = 0.0;
    private static final double SCORE_SPOT_SPREAD_RAD = 0.5;

    public static final int COUNT = 3;
    /** Off the HIVE frame, on top of the half diagonal. */
    public static final double HIVE_MARGIN_M = 0.0381;
    /** Off walls and FLOWERs. */
    public static final double WALL_MARGIN_M = 0.00635;
    /** MEASURE on a real FLOWER. */
    public static final double FLOWER_KEEP_OUT_M = FieldConfig.FLOWER_BRACKET_ALONG_WALL_M / 2.0;
    /** The swept radius of the footprint. */
    public static final double HALF_DIAGONAL_M = StrictMath.hypot(
            Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
            Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));

    private boolean audienceUp = true;
    private final double[] x = new double[COUNT];
    private final double[] y = new double[COUNT];
    private final double[] h = new double[COUNT];
    private final boolean[] ok = new boolean[COUNT];
    private final double[] tmp = new double[3];
    private double aimX;
    private double aimY;

    public void setAudienceUp(boolean up) {
        audienceUp = up;
    }

    /** Rebuilds the list. */

    public void update(Alliance alliance) {
        double out = FieldConfig.HIVE_AIM_OUT_M;
        double rx = FieldConfig.HIVE_RED_CENTER_X_M;
        double ry = audienceUp ? FieldFrames.HALF_M - out : FieldFrames.HALF_M + out;
        // straight out of the CELL: -y for the audience-side CELL, +y for the rear-side one
        double outAngle = audienceUp ? -0.5 * Math.PI : 0.5 * Math.PI;
        double towardWall = audienceUp ? -1.0 : 1.0;
        for (int i = 0; i < COUNT; i++) {
            double b = SCORE_SPOT_BEARING_RAD + (i - 1) * SCORE_SPOT_SPREAD_RAD;
            double ang = outAngle + towardWall * b;
            double sx = rx + rangeM * StrictMath.cos(ang);
            double sy = ry + rangeM * StrictMath.sin(ang);
            if (alliance == Alliance.BLUE) {
                FieldFrames.flip(sx, sy, ang, tmp);
                x[i] = tmp[0];
                y[i] = tmp[1];
                h[i] = FieldFrames.wrapRad(tmp[2]);
            } else {
                x[i] = sx;
                y[i] = sy;
                h[i] = FieldFrames.wrapRad(ang);
            }
            ok[i] = isClear(x[i], y[i]);
        }
        if (alliance == Alliance.BLUE) {
            aimX = FieldFrames.SIZE_M - rx;
            aimY = FieldFrames.SIZE_M - ry;
        } else {
            aimX = rx;
            aimY = ry;
        }
    }

    public static boolean isClear(double cx, double cy) {
        double r = HALF_DIAGONAL_M + WALL_MARGIN_M;
        double s = FieldFrames.SIZE_M - FieldConfig.FIELD_RAIL_INSET_M;
        double lo = FieldConfig.FIELD_RAIL_INSET_M;
        if (cx - r < lo || cx + r > s || cy - r < lo || cy + r > s) {
            return false;
        }
        if (insideHive(cx, cy, HALF_DIAGONAL_M + HIVE_MARGIN_M)) {
            return false;
        }
        double fr = HALF_DIAGONAL_M + FLOWER_KEEP_OUT_M + WALL_MARGIN_M;
        return !near(cx, cy, FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, fr)
                && !near(cx, cy, FieldConfig.FLOWER_REAR_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_Y_M, fr)
                && !near(cx, cy, FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, fr)
                && !near(cx, cy, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M, fr);
    }

    /** Inside the HIVE frame grown by {@code grow}. */
    public static boolean insideHive(double cx, double cy, double grow) {
        double hx = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M + grow;
        double hy = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M + grow;
        return Math.abs(cx - FieldFrames.HALF_M) < hx && Math.abs(cy - FieldFrames.HALF_M) < hy;
    }

    private static boolean near(double ax, double ay, double bx, double by, double r) {
        double dx = ax - bx;
        double dy = ay - by;
        return dx * dx + dy * dy < r * r;
    }

    public double x(int i) {
        return x[i];
    }

    public double y(int i) {
        return y[i];
    }

    public double heading(int i) {
        return h[i];
    }

    /** The whole swept footprint is in the field and off the HIVE and every FLOWER. */
    public boolean usable(int i) {
        return ok[i];
    }

    /** The aim point the list was built around. */
    public double aimX() {
        return aimX;
    }

    public double aimY() {
        return aimY;
    }

    /** The nearest usable spot, or -1. */
    public int nearest(double px, double py) {
        int best = -1;
        double bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i < COUNT; i++) {
            if (!ok[i]) {
                continue;
            }
            double d = StrictMath.hypot(x[i] - px, y[i] - py);
            if (d < bestD) {
                bestD = d;
                best = i;
            }
        }
        return best;
    }
}
