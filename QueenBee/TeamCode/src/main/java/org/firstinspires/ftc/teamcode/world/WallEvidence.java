package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.perception.FreeSpace;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * The four wall-distance sensors as robot evidence beside and behind us, where the webcam does not look. A reading shorter
 * than the static field explains, on {@link #CONFIRM} fresh samples in a row, is a robot {@link RobotTracks#observeBeam}.
 * <p>
 * Off while {@code World.WALL_ROBOT_RANGE_M} is 0 (the default) until the sensors' calibration is measured: with a wrong
 * gain every loop would add a robot. So each face must also first agree with a static wall ({@link #verified}) in this
 * match. A ball low in a cone can read short too. VERIFY on the robot.
 */
public final class WallEvidence {
    private static final int FACES = WallSensorInputs.FACES;
    /** Rays across the cone for the expected range. */
    private static final int RAYS = 9;
    /** The static boxes are grown by this for the ray cast (m): the cone is continuous, the rays are not. */
    private static final double BOX_PAD_M = 0.03;
    /** Fresh samples in a row before a face's reading counts as a robot. */
    private static final int CONFIRM = 2;
    /** The static-wall check uses expected ranges in this band: far enough to show a gain error, near enough to read. */
    private static final double VERIFY_MIN_M = 0.5;
    private static final double VERIFY_MAX_M = 0.9;
    /** A reading must be this much shorter than expected. */
    static final double WALL_ROBOT_MARGIN_M = 0.10;

    /** The gain when the view lacks {@code Loc.WALL_GAIN}: the front sensor in mm per mm, the lasers in mm per volt. */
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
    private static final int BOXES = 10;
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
        // the foot bars along the frame depth
        for (int sx = -1; sx <= 1; sx += 2) {
            k = box(k, mid + sx * lx, mid, leg / 2.0, StaticMap.HIVE_HALF_Y_M);
        }
        for (int f = 0; f < StaticMap.FLOWER_COUNT; f++) {
            k = box(k, StaticMap.flowerX(f), StaticMap.flowerY(f), StaticMap.flowerHalfX(f), StaticMap.flowerHalfY(f));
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
    private final int sGain;
    private final int[] confirmed = new int[FACES];
    private final double[] lastExpectedM = new double[FACES];
    private final boolean[] lastRobot = new boolean[FACES];
    private final boolean[] verified = new boolean[FACES];
    private final int[] agree = new int[FACES];
    private double frontS = Double.NEGATIVE_INFINITY; // the front sensor's last reading
    private long observations;

    public WallEvidence(TuningView view) {
        sRange = view == null ? -1 : view.slotOf("World.WALL_ROBOT_RANGE_M", 0);
        sGain = view == null ? -1 : view.slotOf("Loc.WALL_GAIN", 0);
        clear();
    }

    /** A new match: no face confirmed or verified. */
    public void clear() {
        Arrays.fill(confirmed, 0);
        Arrays.fill(lastExpectedM, Double.NaN);
        Arrays.fill(lastRobot, false);
        Arrays.fill(verified, false);
        Arrays.fill(agree, 0);
        frontS = Double.NEGATIVE_INFINITY;
    }

    /**
     * One loop, on the view the slots were resolved on (or a copy). With {@code autoHalfPrior} a robot on the half of
     * alliance {@code red} is taken for the partner and one on the other half for an opponent (G402).
     */
    public void update(WallSensorInputs in, RobotState s, TuningView v, RobotTracks robots, boolean autoHalfPrior,
                       boolean red, double nowS) {
        if (in == null) {
            return;
        }
        double cap = v != null && sRange >= 0 ? v.getDouble(sRange) : 0.0;
        boolean poseOk = s.poseValid && s.loc.trust != Trust.LOST && finite(s.xM) && finite(s.yM)
                && finite(s.headingRad);
        double c = StrictMath.cos(s.headingRad);
        double sn = StrictMath.sin(s.headingRad);
        for (int f = 0; f < FACES; f++) {
            if (!in.connected[f] || !in.fresh[f]) {
                if (f == WallSensorInputs.FRONT && nowS - frontS > WallSensorInputs.FRONT_MAX_AGE_S) {
                    lastRobot[f] = false; // the distance is unknown: a run of readings starts over
                    confirmed[f] = 0;
                    agree[f] = 0;
                }
                continue;
            }
            if (f == WallSensorInputs.FRONT) {
                frontS = nowS;
            }
            lastRobot[f] = false;
            double raw = in.raw[f];
            if (finite(raw) && raw <= 0.0) {
                continue; // a dropout: it neither counts nor breaks a run
            }
            if (!poseOk || !(cap > 0.0) || !finite(raw) || f == WallSensorInputs.FRONT && in.timedOut[f]) {
                confirmed[f] = 0;
                continue;
            }
            double gain = v != null && sGain >= 0 ? v.getDouble(sGain + f) : defaultGain(f);
            double r = (gain * raw + QbLocalizer.wallOffsetMm(f)) * 0.001;
            double lx = s.xM + c * LENS_X[f] - sn * LENS_Y[f];
            double ly = s.yM + sn * LENS_X[f] + c * LENS_Y[f];
            double axis = s.headingRad + DIR_RAD[f];
            double expected = expectedRangeM(lx, ly, axis);
            lastExpectedM[f] = expected;
            if (!verified[f]) {
                if (expected >= VERIFY_MIN_M && expected <= VERIFY_MAX_M
                        && Math.abs(r - expected) <= WALL_ROBOT_MARGIN_M) {
                    verified[f] = ++agree[f] >= CONFIRM;
                } else {
                    agree[f] = 0;
                }
                confirmed[f] = 0;
                continue;
            }
            if (!(r >= 0.0) || r > cap || !(r < expected - WALL_ROBOT_MARGIN_M)) {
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
            double prior = autoHalfPrior ? WorldModel.halfPrior(red, ox) : 0.0;
            robots.observeBeam(ox, ly + uy * d, sigma, prior, nowS);
            lastRobot[f] = true;
            observations++;
        }
    }

    /** The nearest return the static field gives a sensor at (x, y) looking along {@code axisRad}, over its cone (m). */
    private static double expectedRangeM(double x, double y, double axisRad) {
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
    private static double wall(double x, double y, double dx, double dy) {
        double lo = FieldFrames.WALL_LOW_M;
        double hi = FieldFrames.WALL_HIGH_M;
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
    private static double slab(double x, double y, double dx, double dy, double cx, double cy, double hx, double hy) {
        double t0 = Double.NEGATIVE_INFINITY;
        double t1 = Double.POSITIVE_INFINITY;
        for (int axis = 0; axis < 2; axis++) {
            double d = axis == 0 ? dx : dy;
            double lo = axis == 0 ? cx - hx - x : cy - hy - y;
            double hi = axis == 0 ? cx + hx - x : cy + hy - y;
            if (Math.abs(d) < 1e-12) {
                if (lo > 0.0 || hi < 0.0) {
                    return Double.POSITIVE_INFINITY;
                }
            } else {
                double a = lo / d;
                double b = hi / d;
                t0 = Math.max(t0, Math.min(a, b));
                t1 = Math.min(t1, Math.max(a, b));
            }
        }
        if (t1 < 0.0 || t0 > t1) {
            return Double.POSITIVE_INFINITY;
        }
        return Math.max(0.0, t0);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** The newest expected static range of a face (m). */
    public double expectedM(int face) {
        return lastExpectedM[face];
    }

    /** The face passed the static-wall check this match. */
    public boolean verified(int face) {
        return verified[face];
    }

    /** The face's newest fresh sample was robot evidence. */
    public boolean robot(int face) {
        return lastRobot[face];
    }

    /** Robot observations sent since construction. */
    public long observations() {
        return observations;
    }
}
