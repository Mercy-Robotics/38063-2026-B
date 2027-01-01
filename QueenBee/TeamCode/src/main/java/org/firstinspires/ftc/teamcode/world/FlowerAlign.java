package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * How far each FLOWER stands from its drawn place along its wall, by the webcam: the middle between the outer edges of its
 * pipes, green or yellow. POLLEN between them changes nothing. Edges that are not a FLOWER's width apart (one pipe hidden,
 * or something green beside it) are not used. It is measured in the robot's own pose, so a pose error and a misplaced
 * FLOWER come out together, which is what the dock needs.
 */
final class FlowerAlign {
    /** From the lens (m). Beyond it {@link FlowerCheck} has the box. */
    private static final double MIN_M = 0.20;
    static final double MAX_M = 0.65;
    private static final double MAX_TURN_RAD_S = 0.35;
    /** The heights used (m): from where the pipes start, up to what the lens sees. */
    private static final double LOW_Z_M = 0.115;
    private static final double HIGH_Z_M = 0.29;
    private static final double MIN_TALL_M = 0.06;
    private static final double HALF_M = FieldConfig.FLOWER_TOP_OPENING_M / 2.0;
    /** The largest offset believed (m); the box is wide enough for it. */
    static final double LIMIT_M = 0.08;
    private static final double PAD_M = 0.01;
    /** The pipe pixels needed, as a share of the top opening's width over the box's height: the pipes fill about half. */
    private static final double MIN_SHARE = 0.25; // MEASURE
    /** The pipes' outer edges, 5% in, are 0.109 m apart. */
    private static final double MIN_WIDE_M = 0.095;
    private static final double MAX_WIDE_M = 0.130;
    static final int MIN_FRAMES = 3;
    private static final double MIN_GAIN = 0.2;

    private final CameraModel camera;
    /** The offset along the wall (m, + toward higher x or y) and its frames, in {@link StaticMap} order. */
    private final double[] shift = new double[StaticMap.FLOWER_COUNT];
    private final int[] frames = new int[StaticMap.FLOWER_COUNT];
    private final double[] uv = new double[2];
    private final double[] lens = new double[2];
    /** Left, top, right, bottom (px). */
    private final double[] box = new double[4];
    /** The highest point of the FLOWER in view (m). */
    private double topZ;

    FlowerAlign(CameraModel camera) {
        this.camera = camera;
    }

    void clear() {
        Arrays.fill(shift, 0.0);
        Arrays.fill(frames, 0);
    }

    /** Uses a frame's pipe column; false when the FLOWER was past this range, so the box was {@link FlowerCheck}'s. */
    boolean read(WebcamInputs w, double rx, double ry, double cosH, double sinH, double omegaRadPerS) {
        int key = w.flowerKey;
        if (key < 0 || key >= StaticMap.FLOWER_COUNT) {
            return false;
        }
        camera.lensCs(rx, ry, cosH, sinH, lens);
        // the robot moves between the request and the frame
        if (StrictMath.hypot(StaticMap.flowerX(key) - lens[0], StaticMap.flowerY(key) - lens[1]) > MAX_M + 0.05) {
            return false;
        }
        if (!outline(key, rx, ry, cosH, sinH) || w.flowerColumnPx <= 0 || Math.abs(omegaRadPerS) > MAX_TURN_RAD_S) {
            return true;
        }
        // column times depth is linear along the wall: solve for the offset that images at the measured column
        double z = 0.5 * (LOW_Z_M + topZ);
        double d0 = depth(key, 0.0, z, rx, ry, cosH, sinH);
        double d1 = depth(key, LIMIT_M, z, rx, ry, cosH, sinH);
        if (!pixel(key, 0.0, z, rx, ry, cosH, sinH)) {
            return true;
        }
        double p0 = uv[0] * d0;
        if (!pixel(key, LIMIT_M, z, rx, ry, cosH, sinH)) {
            return true;
        }
        double p1 = uv[0] * d1;
        double u = 0.5 * (w.flowerLeftU + w.flowerRightU);
        double slope = (p1 - p0) - u * (d1 - d0);
        double s = Math.abs(slope) < 1e-9 ? Double.NaN : LIMIT_M * (u * d0 - p0) / slope;
        double pxPerM = camera.fxPx() / d0;
        double wide = (w.flowerRightU - w.flowerLeftU) / pxPerM;
        if (!(Math.abs(s) <= LIMIT_M) || wide < MIN_WIDE_M || wide > MAX_WIDE_M
                || w.flowerColumnPx < MIN_SHARE * 2.0 * HALF_M * pxPerM * (box[3] - box[1])) {
            return true; // not both pipes, or not only them
        }
        frames[key]++;
        shift[key] += Math.max(1.0 / frames[key], MIN_GAIN) * (s - shift[key]);
        return true;
    }

    /** Asks for the FLOWER ahead in range; false (and {@code out} untouched) without one. */
    boolean request(RobotState state, WebcamOutputs out) {
        double cosH = StrictMath.cos(state.headingRad);
        double sinH = StrictMath.sin(state.headingRad);
        for (int key = 0; key < StaticMap.FLOWER_COUNT; key++) {
            if (outline(key, state.xM, state.yM, cosH, sinH)) {
                out.mode = WebcamOutputs.MODE_FLOWER_CHECK;
                out.flowerKey = key;
                out.flowerBoxX = 0.5 * (box[0] + box[2]);
                out.flowerBoxY = 0.5 * (box[1] + box[3]);
                out.flowerBoxW = box[2] - box[0];
                out.flowerBoxH = box[3] - box[1];
                return true;
            }
        }
        return false;
    }

    void publish(WorldTable out) {
        for (int key = 0; key < StaticMap.FLOWER_COUNT; key++) {
            boolean side = StaticMap.flowerOnSideWall(key);
            double s = frames[key] >= MIN_FRAMES ? shift[key] : 0.0;
            out.flowerShiftX[key] = side ? 0.0 : s;
            out.flowerShiftY[key] = side ? s : 0.0;
        }
    }

    /** Fills {@link #box} and {@link #topZ} for FLOWER {@code key}; false when it is out of range or not in view. */
    private boolean outline(int key, double rx, double ry, double cosH, double sinH) {
        camera.lensCs(rx, ry, cosH, sinH, lens);
        double ex = StaticMap.flowerX(key) - lens[0];
        double ey = StaticMap.flowerY(key) - lens[1];
        double range = Math.sqrt(ex * ex + ey * ey);
        if (range < MIN_M || range > MAX_M || !pixel(key, 0.0, LOW_Z_M, rx, ry, cosH, sinH)
                || !CameraModel.inImage(uv[0], uv[1], 1.0)) {
            return false;
        }
        double low = uv[1];
        topZ = HIGH_Z_M;
        while (!pixel(key, 0.0, topZ, rx, ry, cosH, sinH) || !CameraModel.inImage(uv[0], uv[1], 1.0)) {
            topZ -= 0.02;
            if (topZ < LOW_Z_M + MIN_TALL_M) {
                return false;
            }
        }
        double high = uv[1];
        double z = 0.5 * (LOW_Z_M + topZ);
        double side = HALF_M + LIMIT_M + PAD_M;
        if (!pixel(key, -side, z, rx, ry, cosH, sinH)) {
            return false;
        }
        double a = uv[0];
        if (!pixel(key, side, z, rx, ry, cosH, sinH)) {
            return false;
        }
        box[0] = Math.max(0.0, Math.min(a, uv[0]));
        box[1] = Math.min(low, high);
        box[2] = Math.min(CameraModel.WIDTH_PX - 1.0, Math.max(a, uv[0]));
        box[3] = Math.max(low, high);
        return true;
    }

    /** Images the axis point moved {@code along} its wall, at height {@code z}. */
    private boolean pixel(int key, double along, double z, double rx, double ry, double cosH, double sinH) {
        boolean side = StaticMap.flowerOnSideWall(key);
        return camera.floorToPixelCs(StaticMap.flowerX(key) + (side ? 0.0 : along),
                StaticMap.flowerY(key) + (side ? along : 0.0), z, rx, ry, cosH, sinH, uv);
    }

    private double depth(int key, double along, double z, double rx, double ry, double cosH, double sinH) {
        boolean side = StaticMap.flowerOnSideWall(key);
        return camera.depthCs(StaticMap.flowerX(key) + (side ? 0.0 : along),
                StaticMap.flowerY(key) + (side ? along : 0.0), z, rx, ry, cosH, sinH);
    }
}
