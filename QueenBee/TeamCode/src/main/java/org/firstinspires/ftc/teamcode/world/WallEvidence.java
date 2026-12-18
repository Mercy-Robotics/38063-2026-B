package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.perception.FreeSpace;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * The four wall-distance sensors as short-range robot evidence (AUTONOMY-BENCHMARK.md 2, item 5): the front REV 2m and
 * the left, right, and rear lasers see what is beside and behind us, where the 25 deg webcam does not look. Each loop,
 * for each face with a fresh sample:
 * <ol>
 *   <li>the raw reading becomes meters with localization's own calibration ({@code Loc.WALL_GAIN},
 *   {@code Loc.WALL_OFFSET_MM}; volts for the lasers, mm for the REV 2m);</li>
 *   <li>the <b>expected range</b> is ray-cast from the lens at this loop's pose across the sensor's cone ({@link #RAYS}
 *   rays) against the static field: the wall faces, the HIVE's four legs and its two foot bars, and the four FLOWER bases
 *   and pipes, each grown by {@link #BOX_PAD_M} so a return between two rays is covered. The legs, the foot bars, and
 *   the FLOWERs therefore never look like robots;</li>
 *   <li>a reading at most {@code World.WALL_ROBOT_RANGE_M} that is shorter than the expected range by more than
 *   {@code World.WALL_ROBOT_MARGIN_M}, on two fresh samples in a row of that face, is a robot: its center is placed
 *   {@link FreeSpace#ROBOT_HALF_DEPTH_M} behind the face the beam met, on the cone's axis, with a sigma that grows with
 *   the cone's width at that range ({@link RobotTracks#observeBeam}: a short-lived UNKNOWN track unless the camera
 *   already tracks that robot).</li>
 * </ol>
 * <b>Off by default</b> ({@code World.WALL_ROBOT_RANGE_M} = 0) until the wall sensors' calibration is measured (FL-LOC-6
 * gain and offset, FL-08 laser scale): with a wrong gain every beam reads short and every loop would add a robot. When
 * it is on, each face must first pass a <b>static-wall check</b>: {@link #CONFIRM} fresh samples in a row whose
 * expected range lies between {@link #VERIFY_MIN_M} and {@link #VERIFY_MAX_M} and whose reading agrees with it within
 * {@code World.WALL_ROBOT_MARGIN_M}. A face that never agrees with the static field (a wrong gain reads a wall at a
 * fraction of its range) never gives evidence. The check restarts at each new match ({@link #clear}).
 * <p>In AUTO the caller passes the half prior: a beam robot on our half is the partner and one on theirs an opponent
 * (G402), as the webcam's observations are; otherwise beam-only tracks are UNKNOWN.
 * <p>No evidence while the pose is not valid or trust is LOST (the expected range needs the pose), none from a face
 * whose reading is out of its range (the REV 2m reports far past 2 m), and a reading of zero is a dropout (the analog
 * lasers read 0 V on one): it neither counts nor breaks a face's run of qualifying samples. Only the logged inputs and this loop's pose are
 * read, so replay recomputes it bit for bit. A ball in a cone's lower edge can read short too [VERIFY on the robot: the
 * range cap keeps the front and side lenses above a ball's top in the sim's cone model; the rear lens sits lower].
 * Field values from {@code FieldConfig} (game-manual values), sensor geometry from {@code QbConfig.WallSensors}.
 * Pure, allocation-free after construction.
 */
public final class WallEvidence {
    private static final int FACES = WallSensorInputs.FACES;
    /** Rays across the cone for the expected range. */
    public static final int RAYS = 9;
    /** The static boxes are grown by this for the ray cast (m): the cone is continuous, the rays are not. */
    public static final double BOX_PAD_M = 0.03;
    /** Fresh qualifying samples in a row before a face's reading counts as a robot. */
    public static final int CONFIRM = 2;
    /** The static-wall check uses expected ranges from this (m): a gain error shows in meters only at some range. */
    public static final double VERIFY_MIN_M = 0.5;
    /** ... up to this (m): inside every face's range at the default calibration (the lasers' 0 to 1 m). */
    public static final double VERIFY_MAX_M = 0.9;
    /** Defaults when the view lacks a tunable (the {@code QbTuning} defaults: off). */
    static final double D_RANGE = 0.0;
    static final double D_MARGIN = 0.10;
    /** The calibration gain when the view lacks {@code Loc.WALL_GAIN} (QbLocalizer's default: front mm/mm, lasers mm/V). */
    static double defaultGain(int face) {
        return face == WallSensorInputs.FRONT ? 1.0 : 1000.0 / 3.3;
    }

    private static final double[] LENS_X = {QbConfig.WallSensors.FRONT_LENS_X_M, QbConfig.WallSensors.LEFT_LENS_X_M,
            QbConfig.WallSensors.RIGHT_LENS_X_M, QbConfig.WallSensors.REAR_LENS_X_M};
    private static final double[] LENS_Y = {QbConfig.WallSensors.FRONT_LENS_Y_M, QbConfig.WallSensors.LEFT_LENS_Y_M,
            QbConfig.WallSensors.RIGHT_LENS_Y_M, QbConfig.WallSensors.REAR_LENS_Y_M};
    private static final double[] DIR_RAD = {
            StrictMath.atan2(QbConfig.WallSensors.FRONT_DIR_Y, QbConfig.WallSensors.FRONT_DIR_X),
            StrictMath.atan2(QbConfig.WallSensors.LEFT_DIR_Y, QbConfig.WallSensors.LEFT_DIR_X),
            StrictMath.atan2(QbConfig.WallSensors.RIGHT_DIR_Y, QbConfig.WallSensors.RIGHT_DIR_X),
            StrictMath.atan2(QbConfig.WallSensors.REAR_DIR_Y, QbConfig.WallSensors.REAR_DIR_X)};
    private static final double HALF_CONE = QbConfig.WallSensors.CONE_FULL_RAD / 2.0;
    private static final double TAN_HALF_CONE = StrictMath.tan(HALF_CONE);

    /** The static boxes (center x, y, half x, half y): 4 HIVE legs, 2 foot bars, 4 FLOWERs. */
    static final int BOXES = 10;
    private static final double[] BOX = new double[BOXES * 4];

    static {
        double mid = StaticMap.MID_M;
        double leg = FieldConfig.HIVE_LEG_SIZE_M;
        double lx = StaticMap.HIVE_HALF_X_M - leg / 2.0;
        double ly = StaticMap.HIVE_HALF_Y_M - leg / 2.0;
        int k = 0;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                k = box(k, mid + sx * lx, mid + sy * ly, leg / 2.0, leg / 2.0);
            }
        }
        // the foot bars along the frame depth between the audience and the rear leg, each side (the leg's width)
        for (int sx = -1; sx <= 1; sx += 2) {
            k = box(k, mid + sx * lx, mid, leg / 2.0, StaticMap.HIVE_HALF_Y_M);
        }
        double along = FieldConfig.FLOWER_BRACKET_ALONG_WALL_M / 2.0;
        double out = FieldConfig.FLOWER_AXIS_FROM_WALL_M;
        double pipe = FieldConfig.FLOWER_TOP_OPENING_M / 2.0;
        for (int f = 0; f < StaticMap.FLOWER_COUNT; f++) {
            boolean side = StaticMap.flowerOnSideWall(f);
            double hx = side ? Math.max(out, pipe) : Math.max(along, pipe);
            double hy = side ? Math.max(along, pipe) : Math.max(out, pipe);
            k = box(k, StaticMap.flowerX(f), StaticMap.flowerY(f), hx, hy);
        }
    }

    private static int box(int k, double cx, double cy, double hx, double hy) {
        BOX[k * 4] = cx;
        BOX[k * 4 + 1] = cy;
        BOX[k * 4 + 2] = hx + BOX_PAD_M;
        BOX[k * 4 + 3] = hy + BOX_PAD_M;
        return k + 1;
    }

    private final int sRange;
    private final int sMargin;
    private final int sGain;
    private final int sOffset;
    private final int[] confirmed = new int[FACES];
    private final double[] lastRangeM = new double[FACES];
    private final double[] lastExpectedM = new double[FACES];
    private final boolean[] lastRobot = new boolean[FACES];
    private final boolean[] verified = new boolean[FACES];
    private final int[] agree = new int[FACES];
    private long observations;

    /** Slots on {@code view} (setup only). */
    public WallEvidence(TuningView view) {
        sRange = view == null ? -1 : view.slotOf("World.WALL_ROBOT_RANGE_M", 0);
        sMargin = view == null ? -1 : view.slotOf("World.WALL_ROBOT_MARGIN_M", 0);
        sGain = view == null ? -1 : view.slotOf("Loc.WALL_GAIN", 0);
        sOffset = view == null ? -1 : view.slotOf("Loc.WALL_OFFSET_MM", 0);
        clear();
    }

    /** A new match: no face confirmed. */
    public void clear() {
        for (int f = 0; f < FACES; f++) {
            confirmed[f] = 0;
            lastRangeM[f] = Double.NaN;
            lastExpectedM[f] = Double.NaN;
            lastRobot[f] = false;
            verified[f] = false;
            agree[f] = 0;
        }
    }

    /**
     * One loop: every fresh face sample checked against the static field from {@code s}'s pose; robot evidence goes to
     * {@code robots}. {@code v}: this loop's tuning view (the one the slots were resolved on, or a copy of it).
     */
    public void update(WallSensorInputs in, RobotState s, TuningView v, RobotTracks robots, double nowS) {
        update(in, s, v, robots, false, true, nowS);
    }

    /**
     * As {@link #update(WallSensorInputs, RobotState, TuningView, RobotTracks, double)}; with {@code autoHalfPrior} (AUTO
     * after the start) each robot observation carries the half prior for alliance {@code red} (G402).
     */
    public void update(WallSensorInputs in, RobotState s, TuningView v, RobotTracks robots, boolean autoHalfPrior,
                       boolean red, double nowS) {
        if (in == null) {
            return;
        }
        double cap = v != null && sRange >= 0 ? v.getDouble(sRange) : D_RANGE;
        double margin = v != null && sMargin >= 0 ? v.getDouble(sMargin) : D_MARGIN;
        boolean poseOk = s.poseValid && s.loc.trust != Trust.LOST && finite(s.xM) && finite(s.yM)
                && finite(s.headingRad);
        double c = StrictMath.cos(s.headingRad);
        double sn = StrictMath.sin(s.headingRad);
        for (int f = 0; f < FACES; f++) {
            if (!in.connected[f] || !in.fresh[f]) {
                continue;
            }
            lastRobot[f] = false;
            double raw = in.raw[f];
            if (finite(raw) && raw <= 0.0) {
                continue;                                  // a dropout: no sample
            }
            if (!poseOk || !(cap > 0.0) || !finite(raw) || f == WallSensorInputs.FRONT && in.timedOut[f]) {
                confirmed[f] = 0;
                continue;
            }
            double gain = v != null && sGain >= 0 ? v.getDouble(sGain + f) : defaultGain(f);
            double offMm = v != null && sOffset >= 0 ? v.getDouble(sOffset + f) : 0.0;
            double r = (gain * raw + offMm) * 0.001;
            lastRangeM[f] = r;
            double lx = s.xM + c * LENS_X[f] - sn * LENS_Y[f];
            double ly = s.yM + sn * LENS_X[f] + c * LENS_Y[f];
            double axis = s.headingRad + DIR_RAD[f];
            double expected = expectedRangeM(lx, ly, axis);
            lastExpectedM[f] = expected;
            if (!verified[f]) {
                // the static-wall check: the face must read a wall where the static field puts it first
                if (expected >= VERIFY_MIN_M && expected <= VERIFY_MAX_M && Math.abs(r - expected) <= margin) {
                    verified[f] = ++agree[f] >= CONFIRM;
                } else {
                    agree[f] = 0;
                }
                confirmed[f] = 0;
                continue;
            }
            if (!(r >= 0.0) || r > cap || !(r < expected - margin)) {
                confirmed[f] = 0;
                continue;
            }
            if (++confirmed[f] < CONFIRM) {
                continue;
            }
            confirmed[f] = CONFIRM;
            double ux = StrictMath.cos(axis);
            double uy = StrictMath.sin(axis);
            double d = r + FreeSpace.ROBOT_HALF_DEPTH_M;
            double sigma = 0.05 + r * TAN_HALF_CONE;
            double ox = lx + ux * d;
            double prior = 0.0;
            if (autoHalfPrior) {
                boolean ourHalf = red ? ox < StaticMap.MID_M : ox > StaticMap.MID_M;
                prior = ourHalf ? 0.5 : -0.5;
            }
            robots.observeBeam(ox, ly + uy * d, sigma, prior, nowS);
            lastRobot[f] = true;
            observations++;
        }
    }

    /**
     * The range the static field gives a beam from the lens at (x, y) along {@code axisRad}: the nearest return of
     * {@link #RAYS} rays across the cone against the wall faces, the HIVE legs and foot bars, and the FLOWERs (m).
     */
    public static double expectedRangeM(double x, double y, double axisRad) {
        double best = Double.POSITIVE_INFINITY;
        for (int k = 0; k < RAYS; k++) {
            double a = axisRad - HALF_CONE + 2.0 * HALF_CONE * k / (RAYS - 1);
            double dx = StrictMath.cos(a);
            double dy = StrictMath.sin(a);
            double t = wall(x, y, dx, dy);
            for (int b = 0; b < BOXES; b++) {
                t = Math.min(t, slab(x, y, dx, dy, BOX[b * 4], BOX[b * 4 + 1], BOX[b * 4 + 2], BOX[b * 4 + 3]));
            }
            best = Math.min(best, t);
        }
        return best;
    }

    /** Distance along (dx, dy) from (x, y) to the wall faces (inset by the rail), 0 outside them. */
    static double wall(double x, double y, double dx, double dy) {
        double lo = FieldConfig.FIELD_RAIL_INSET_M;
        double hi = FieldConfig.FIELD_SIZE_M - lo;
        double t = Double.POSITIVE_INFINITY;
        if (dx > 1e-12) {
            t = Math.min(t, (hi - x) / dx);
        } else if (dx < -1e-12) {
            t = Math.min(t, (lo - x) / dx);
        }
        if (dy > 1e-12) {
            t = Math.min(t, (hi - y) / dy);
        } else if (dy < -1e-12) {
            t = Math.min(t, (lo - y) / dy);
        }
        return Math.max(0.0, t);
    }

    /** Entry distance along (dx, dy) from (x, y) into the box (center, half sizes); 0 inside; +inf on a miss. */
    static double slab(double x, double y, double dx, double dy, double cx, double cy, double hx, double hy) {
        double t0 = Double.NEGATIVE_INFINITY;
        double t1 = Double.POSITIVE_INFINITY;
        double lo = cx - hx - x;
        double hi = cx + hx - x;
        if (Math.abs(dx) < 1e-12) {
            if (lo > 0.0 || hi < 0.0) {
                return Double.POSITIVE_INFINITY;
            }
        } else {
            double a = lo / dx;
            double b = hi / dx;
            t0 = Math.max(t0, Math.min(a, b));
            t1 = Math.min(t1, Math.max(a, b));
        }
        lo = cy - hy - y;
        hi = cy + hy - y;
        if (Math.abs(dy) < 1e-12) {
            if (lo > 0.0 || hi < 0.0) {
                return Double.POSITIVE_INFINITY;
            }
        } else {
            double a = lo / dy;
            double b = hi / dy;
            t0 = Math.max(t0, Math.min(a, b));
            t1 = Math.min(t1, Math.max(a, b));
        }
        if (t1 < 0.0 || t0 > t1) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.max(0.0, t0);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** The newest range of a face (m; NaN before its first fresh sample). */
    public double rangeM(int face) {
        return lastRangeM[face];
    }

    /** The newest expected static range of a face (m). */
    public double expectedM(int face) {
        return lastExpectedM[face];
    }

    /** The face passed the static-wall check this match (its readings may count as robot evidence). */
    public boolean verified(int face) {
        return verified[face];
    }

    /** The face's newest fresh sample was robot evidence. */
    public boolean robot(int face) {
        return lastRobot[face];
    }

    /** Robot observations sent since construction (logs, tests). */
    public long observations() {
        return observations;
    }
}
