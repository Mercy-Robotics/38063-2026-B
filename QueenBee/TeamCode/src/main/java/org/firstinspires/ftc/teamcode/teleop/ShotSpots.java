package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The TeleOp score spots (M5-PLAN.md G14; PORT-MAP.md 8.5 until the M7 {@code ShotSpotPlanner}): a short list of
 * {@link #COUNT} spots at {@code Assist.SCORE_SPOT_RANGE_M} from our up CELL's aim point, at the middle bearing
 * {@code Assist.SCORE_SPOT_BEARING_RAD} and that bearing plus and minus {@code Assist.SCORE_SPOT_SPREAD_RAD} [TUNE].
 * Bearing 0 points straight out of the CELL (along the field y axis, away from the HIVE); a positive bearing turns
 * toward our alliance wall. Each spot faces away from the aim point, so the turret (0 deg = out the back) needs the
 * least travel. A spot is usable only with the whole footprint (its half diagonal) inside the field, off the HIVE frame
 * keep-out, and off every FLOWER keep-out ({@link #isClear}).
 * <p>
 * The aim point comes from the {@code FieldConfig} HIVE keys (Competition Manual TU13 9.6; [MEASURE] items in
 * docs/FIELD-MEASURE.md): our HIVE's center x, and the field center y plus or minus {@code hive.aimOut} for the CELL
 * that is up ({@link #setAudienceUp}; which one is up comes from the HIVE tracker, CORE phase B). Written for RED and
 * turned half a turn for BLUE. Field frame F, meters, radians. Pure, allocation-free after construction.
 */
public final class ShotSpots {
    /** Spots in the list. */
    public static final int COUNT = 3;
    /** Default range (m) when the view lacks the tunable: the StarterBot's 39 in anchor (PORT-MAP.md 8.5 R_pref). */
    public static final double DEFAULT_RANGE_M = 0.99;
    /** Default spread (rad). */
    public static final double DEFAULT_SPREAD_RAD = 0.5;
    /** Keep-out margin added to the half diagonal off the HIVE frame (1.5 in, PORT-MAP.md 8.5). */
    public static final double HIVE_MARGIN_M = 0.0381;
    /** Keep-out margin off walls and FLOWERs (0.25 in, PORT-MAP.md 8.5). */
    public static final double WALL_MARGIN_M = 0.00635;
    /**
     * The FLOWER keep-out radius about each axis: half the {@code flower.bracketAlongWall} default (AUTO-PLANNER.md 5.2,
     * [MEASURE] on a real FLOWER).
     */
    public static final double FLOWER_KEEP_OUT_M = FieldConfig.FLOWER_BRACKET_ALONG_WALL_M / 2.0;
    /** The robot's half diagonal (m): the swept radius of the footprint. */
    public static final double HALF_DIAGONAL_M = StrictMath.hypot(
            Math.max(QbConfig.Size.EXTENT_FRONT_M, QbConfig.Size.EXTENT_REAR_M),
            Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M));

    private final TuningView view;
    private final int slotRange;
    private final int slotBearing;
    private final int slotSpread;
    private boolean audienceUp = true;
    private final double[] x = new double[COUNT];
    private final double[] y = new double[COUNT];
    private final double[] h = new double[COUNT];
    private final boolean[] ok = new boolean[COUNT];
    private final double[] tmp = new double[3];
    private double aimX;
    private double aimY;

    public ShotSpots(TuningView view) {
        this.view = view;
        slotRange = slot(view, "Assist.SCORE_SPOT_RANGE_M");
        slotBearing = slot(view, "Assist.SCORE_SPOT_BEARING_RAD");
        slotSpread = slot(view, "Assist.SCORE_SPOT_SPREAD_RAD");
    }

    private static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** Which CELL of our HIVE is up (the audience-side one, or the rear-side one). */
    public void setAudienceUp(boolean up) {
        audienceUp = up;
    }

    public boolean audienceUp() {
        return audienceUp;
    }

    /** Rebuilds the list for an alliance (cheap: three points; call when the tunables or the up CELL change). */
    public void update(Alliance alliance) {
        update(alliance, tuned(slotRange, DEFAULT_RANGE_M), tuned(slotBearing, 0.0), tuned(slotSpread, DEFAULT_SPREAD_RAD));
    }

    /** Rebuilds the list from explicit values (range m, middle bearing rad, spread rad). */
    public void update(Alliance alliance, double range, double mid, double spread) {
        double out = FieldConfig.HIVE_AIM_OUT_M;
        double rx = FieldConfig.HIVE_RED_CENTER_X_M;
        double ry = audienceUp ? FieldFrames.HALF_M - out : FieldFrames.HALF_M + out;
        // straight out of the CELL: -y for the audience-side CELL, +y for the rear-side one; our wall is -x for RED
        double outAngle = audienceUp ? -0.5 * Math.PI : 0.5 * Math.PI;
        double towardWall = audienceUp ? -1.0 : 1.0; // a positive bearing turns the out direction toward -x
        for (int i = 0; i < COUNT; i++) {
            double b = mid + (i - 1) * spread;
            double ang = outAngle + towardWall * b;
            double sx = rx + range * StrictMath.cos(ang);
            double sy = ry + range * StrictMath.sin(ang);
            double heading = ang;
            if (alliance == Alliance.BLUE) {
                FieldFrames.flip(sx, sy, heading, tmp);
                x[i] = tmp[0];
                y[i] = tmp[1];
                h[i] = FieldFrames.wrapRad(tmp[2]);
            } else {
                x[i] = sx;
                y[i] = sy;
                h[i] = FieldFrames.wrapRad(heading);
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

    /** True when a robot center at (x, y) keeps its whole swept footprint in the field and off the keep-outs. */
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

    /** True inside the HIVE frame (centered on the field, Competition Manual TU13 9.6) grown by {@code grow}. */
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

    /** The spot is inside the field and off the keep-outs. */
    public boolean usable(int i) {
        return ok[i];
    }

    /** The aim point the list was built around (F). */
    public double aimX() {
        return aimX;
    }

    public double aimY() {
        return aimY;
    }

    /** The nearest usable spot to (px, py), or -1 when none is usable. */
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
