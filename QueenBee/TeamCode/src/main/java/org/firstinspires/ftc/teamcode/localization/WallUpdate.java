package org.firstinspires.ftc.teamcode.localization;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.firstinspires.ftc.teamcode.subsystems.WallSensors;

/**
 * Wall range updates: for each face, the wall it looks at, the gates in order (the first that fails is the reason), the
 * median innovation, and a one-row update through {@link RangeLayer}.
 *
 * <pre>
 * walls (outward normal n, plane n . q = w):  red (-1, 0) 0;  blue (1, 0) L;  audience (0, -1) 0;  rear (0, 1) L
 * predicted reading:  w - n . (p + Rz(theta) lens) - bias
 * </pre>
 *
 * A still robot facing the same spot gives at most one update per face until it moves.
 */
public final class WallUpdate {
    /** The processing order. */
    private static final int[] ORDER = {WallSensorInputs.FRONT, WallSensorInputs.LEFT, WallSensorInputs.REAR,
            WallSensorInputs.RIGHT};
    public static final int WALL_RED = 0;
    public static final int WALL_BLUE = 1;
    public static final int WALL_AUDIENCE = 2;
    public static final int WALL_REAR = 3;
    private static final int FACES = WallSensorInputs.FACES;
    private static final int RING = 8;
    /** The 1-value chi-square limit at 99.7 %. */
    public static final double CHI2_1 = 9.0;

    /** The wall limits (SI). */
    public static final class Params {
        public boolean enabled = true;
        public double biasM = 0.0011; // MEASURE
        /** The spread of the bias: the reading lands between the panel and the rail face. */
        public double biasRangeM = 0.0023;
        public final double[] rCleanM = {0.18, 0.18, 0.18, 0.28}; // VERIFY
        public final double[] minM = {0.05, 0.05, 0.05, 0.05};
        public double squareRad = StrictMath.toRadians(10.0);
        public double tiltMaxRad = StrictMath.toRadians(3.0);
        public double gateM = 0.030;
        public double blockedM = 0.060;
        public double readThroughM = 0.060;
        public int medianMin = 3;
        public int medianMax = 5;
        public double windowS = 0.150;
        public double windowFrontS = 0.250;
        public double steadyM = 0.020;
        public double maxNormalSpeedMps = 0.4;
        public double maxTurnRadPerS = StrictMath.toRadians(60.0);
        public double sigmaM = 0.006; // MEASURE
        public double stuckS = 0.5;
        public double stuckMoveM = 0.020;
        /** A sensor holds one value beyond this range: the REV 2m's limit, and the lasers' full scale. */
        public final double[] fullScaleM = {2.0, QbConfig.WallSensors.ANALOG_FULL_SCALE_M,
                QbConfig.WallSensors.ANALOG_FULL_SCALE_M, QbConfig.WallSensors.ANALOG_FULL_SCALE_M};
        /** Off: nothing passes the {@link #gateM} gate unless the escape is on. */
        public boolean escapeEnabled;
        public double stillSpeedMps = 0.02;
        public double stillTurnRadPerS = StrictMath.toRadians(2.0);
        public double stillMoveM = 0.03;
        public double stillTurnRad = StrictMath.toRadians(2.0);
        /** Half-width of the FLOWER reject zone along its wall. */
        public double flowerZoneHalfM = 0.16;
        /** The margin added to the cone's spot. */
        public double spotMarginM = 0.030;
        /** The escape: medians, span, agreement, the sigma the pose must admit, the R factor. */
        public int escapeMedians = 10;
        public double escapeSpanS = 0.5;
        public double escapeAgreeM = 0.010;
        public double escapeSigmaM = 0.020;
        public double escapeRFactor = 4.0;
    }

    /** The robot's motion this loop (field frame). */
    public static final class Motion {
        public double vxMps;
        public double vyMps;
        public double omegaRadPerS;
        public double tiltRad;
        public TiltState tilt = TiltState.LEVEL;
    }

    private final Params params;
    private final RangeLayer.Gate gate = new RangeLayer.Gate();
    private final double[] lensX = new double[FACES];
    private final double[] lensY = new double[FACES];
    private final double[] dirX = new double[FACES];
    private final double[] dirY = new double[FACES];
    private final double halfConeRad;
    private final double size;
    /** The wall faces, like the contacts and keep-outs: inset from the tile edge. */
    private final double lowFace = FieldConfig.FIELD_RAIL_INSET_M;
    private final double highFace = FieldConfig.FIELD_SIZE_M - FieldConfig.FIELD_RAIL_INSET_M;

    // per-face state
    private final int[] wallOf = {-1, -1, -1, -1};
    private final long[][] nuT = new long[FACES][RING];
    private final double[][] nu = new double[FACES][RING];
    private final double[][] nuX = new double[FACES][RING];
    private final double[][] nuY = new double[FACES][RING];
    private final int[] nuHead = {-1, -1, -1, -1};
    private final int[] nuSize = new int[FACES];
    private final double[] lastRaw = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] dAtRawChange = new double[FACES];
    private final long[] rawSinceNs = new long[FACES];
    private final boolean[] stillUsed = new boolean[FACES];
    private final double[] stillX = new double[FACES];
    private final double[] stillY = new double[FACES];
    private final double[] stillH = new double[FACES];
    private final int[] escapeCount = new int[FACES];
    private final long[] escapeFirstNs = new long[FACES];
    private final double[] escapeFirst = new double[FACES];
    private final double[] med = new double[RING];
    private final double[] pose3 = new double[3];
    private final double[] odo3 = new double[3];
    private final RejectReason[] reason = new RejectReason[FACES];
    private long escapes;

    // geometry of the current face
    private int gWall;
    private double gNx;
    private double gNy;
    private double gW;
    private double gD;
    private double gBeta;
    private double gCos;
    private double gLensWx;
    private double gLensWy;

    public WallUpdate(Params params) {
        this.params = params;
        mount(WallSensorInputs.FRONT, QbConfig.WallSensors.FRONT_LENS_X_M, QbConfig.WallSensors.FRONT_LENS_Y_M,
                QbConfig.WallSensors.FRONT_DIR_X, QbConfig.WallSensors.FRONT_DIR_Y);
        mount(WallSensorInputs.LEFT, QbConfig.WallSensors.LEFT_LENS_X_M, QbConfig.WallSensors.LEFT_LENS_Y_M,
                QbConfig.WallSensors.LEFT_DIR_X, QbConfig.WallSensors.LEFT_DIR_Y);
        mount(WallSensorInputs.RIGHT, QbConfig.WallSensors.RIGHT_LENS_X_M, QbConfig.WallSensors.RIGHT_LENS_Y_M,
                QbConfig.WallSensors.RIGHT_DIR_X, QbConfig.WallSensors.RIGHT_DIR_Y);
        mount(WallSensorInputs.REAR, QbConfig.WallSensors.REAR_LENS_X_M, QbConfig.WallSensors.REAR_LENS_Y_M,
                QbConfig.WallSensors.REAR_DIR_X, QbConfig.WallSensors.REAR_DIR_Y);
        halfConeRad = 0.5 * QbConfig.WallSensors.CONE_FULL_RAD;
        size = FieldConfig.FIELD_SIZE_M;
        Arrays.fill(reason, RejectReason.NONE);
    }

    private void mount(int face, double x, double y, double ux, double uy) {
        lensX[face] = x;
        lensY[face] = y;
        dirX[face] = ux;
        dirY[face] = uy;
    }

    /** Forgets every face's samples and marks. */
    public void clear() {
        for (int f = 0; f < FACES; f++) {
            clearFace(f);
            wallOf[f] = -1;
            lastRaw[f] = Double.NaN;
            stillUsed[f] = false;
            reason[f] = RejectReason.NONE;
        }
    }

    private void clearFace(int f) {
        nuHead[f] = -1;
        nuSize[f] = 0;
        escapeCount[f] = 0;
    }

    /** This loop's reason for a face (NONE when accepted or not tried). */
    public RejectReason reason(int face) {
        return reason[face];
    }

    /** Escapes applied. */
    public long escapes() {
        return escapes;
    }

    /** One loop, after the anchors; {@code recs} are in {@link WallSensorInputs} order. Returns the updates applied. */
    public int process(WallSensorInputs in, WallSensors sensors, boolean ehLost, long nowNs, Motion m,
                       OdomHistory oh, RangeLayer rl, PoseUncertainty u, UpdateRecord[] recs) {
        sensors.update(in);
        int applied = 0;
        for (int k = 0; k < FACES; k++) {
            int f = ORDER[k];
            UpdateRecord rec = recs[f];
            rec.clear();
            rec.source = UpdateRecord.SOURCE_WALL;
            RejectReason r = gates(f, in, sensors, ehLost, nowNs, m, oh, rl, u, rec);
            reason[f] = r;
            if (r != RejectReason.NONE) {
                rec.reject(r);
            } else if (rec.accepted) {
                applied++;
            }
        }
        return applied;
    }

    private RejectReason gates(int f, WallSensorInputs in, WallSensors sensors, boolean ehLost, long nowNs,
                               Motion m, OdomHistory oh, RangeLayer rl, PoseUncertainty u, UpdateRecord rec) {
        if (!params.enabled) {
            clearFace(f);
            return RejectReason.WALLS_DISABLED;
        }
        if (!in.connected[f] || (ehLost && (f == WallSensorInputs.RIGHT || f == WallSensorInputs.REAR))) {
            clearFace(f);
            return RejectReason.SENSOR_DISCONNECTED;
        }
        if (f == WallSensorInputs.FRONT && in.timedOut[f]) {
            return RejectReason.SENSOR_TIMEOUT;
        }
        if (!rl.seeded()) {
            return RejectReason.NOT_NEAR_WALL;
        }
        double px = rl.bestX();
        double py = rl.bestY();
        double ph = rl.bestH();
        boolean haveWall = facing(f, px, py, ph);
        // the same raw value while the predicted range changed, as far as the sensor can show it
        double raw = in.raw[f];
        if (in.fresh[f] && (raw != lastRaw[f] || Double.isNaN(lastRaw[f]))) {
            lastRaw[f] = raw;
            rawSinceNs[f] = nowNs;
            dAtRawChange[f] = haveWall ? gD : Double.NaN;
        }
        if (haveWall && !Double.isNaN(lastRaw[f]) && (nowNs - rawSinceNs[f]) * 1e-9 >= params.stuckS
                && Math.abs(Math.min(gD, params.fullScaleM[f]) - Math.min(dAtRawChange[f], params.fullScaleM[f]))
                        > params.stuckMoveM) {
            clearFace(f);
            return RejectReason.STUCK;
        }
        if (sensors.count(f) == 0 || !sensors.inBand(f)) {
            return RejectReason.OUT_OF_RANGE;
        }
        if (!haveWall || gCos < StrictMath.cos(params.squareRad) || m.tilt == TiltState.TILT_UNKNOWN
                || m.tiltRad > params.tiltMaxRad) {
            clearFace(f);
            wallOf[f] = -1;
            return RejectReason.NOT_SQUARE;
        }
        if (wallOf[f] != gWall) {
            clearFace(f);
            wallOf[f] = gWall;
        }
        if (gD < params.minM[f] + 0.010 || gD > params.rCleanM[f] - 0.010) {
            clearFace(f);
            return RejectReason.NOT_NEAR_WALL;
        }
        // the cone's spot along the wall, from the perpendicular foot
        double tx = -gNy;
        double ty = gNx;
        double foot = tx * gLensWx + ty * gLensWy;
        double a = foot + gD * StrictMath.tan(gBeta - halfConeRad) - params.spotMarginM;
        double b = foot + gD * StrictMath.tan(gBeta + halfConeRad) + params.spotMarginM;
        double lo = Math.min(a, b);
        double hi = Math.max(a, b);
        // the wall spans the coordinate t . q over its length: [min, max] of its two ends
        boolean sideWall = gWall == WALL_RED || gWall == WALL_BLUE;
        double e0 = sideWall ? tx * wallX(gWall) : ty * wallY(gWall);
        double e1 = sideWall ? tx * wallX(gWall) + ty * size : tx * size + ty * wallY(gWall);
        if (lo < Math.min(e0, e1) || hi > Math.max(e0, e1)) {
            return RejectReason.CONE_HITS_CORNER;
        }
        if (hitsElement(f, lo, hi, tx, ty)) {
            return RejectReason.CONE_HITS_FIELD_ELEMENT;
        }
        double vn = m.vxMps * gNx + m.vyMps * gNy;
        if (Math.abs(vn) > params.maxNormalSpeedMps || Math.abs(m.omegaRadPerS) > params.maxTurnRadPerS) {
            return RejectReason.WALL_MOVING_TOO_FAST;
        }
        // store this loop's fresh sample as an innovation at its own time, against its current wall (with the bias)
        if (sensors.freshThisLoop(f)) {
            long ts = sensors.timeAtNs(f, 0);
            double sx = px;
            double sy = py;
            double sh = ph;
            if (oh.sample(ts, odo3)) {
                rl.toField(odo3[0], odo3[1], odo3[2], pose3);
                sx = pose3[0];
                sy = pose3[1];
                sh = pose3[2];
            }
            double rHat = predicted(f, sx, sy, sh);
            pushNu(f, ts, sensors.rangeAtM(f, 0) - rHat, sx, sy);
        }
        double window = f == WallSensorInputs.FRONT ? params.windowFrontS : params.windowS;
        int n = 0;
        double newestX = px;
        double newestY = py;
        double mn = Double.POSITIVE_INFINITY;
        double mx = Double.NEGATIVE_INFINITY;
        for (int k = 0; k < nuSize[f] && n < params.medianMax; k++) {
            int i = (nuHead[f] - k + RING) % RING;
            if ((nowNs - nuT[f][i]) * 1e-9 > window) {
                break;
            }
            if (k == 0) {
                newestX = nuX[f][i];
                newestY = nuY[f][i];
            }
            double v = nu[f][i];
            med[n++] = v;
            mn = Math.min(mn, v);
            mx = Math.max(mx, v);
        }
        if (n < params.medianMin) {
            return RejectReason.TOO_FEW_SAMPLES;
        }
        if (mx - mn > params.steadyM) {
            return RejectReason.NOT_STEADY;
        }
        double median = WallSensors.median(med, n);
        rec.nu = median;
        if (median < -params.blockedM) {
            return RejectReason.BLOCKED;
        }
        if (median > params.readThroughM) {
            return RejectReason.READ_THROUGH;
        }
        // the row at the newest sample's time
        double h0 = -gNx;
        double h1 = -gNy;
        double c = StrictMath.cos(ph);
        double s = StrictMath.sin(ph);
        double lx = c * lensX[f] - s * lensY[f];
        double ly = s * lensX[f] + c * lensY[f];
        double h2 = -(gNx * -ly + gNy * lx);
        double dcx = px - newestX;
        double dcy = py - newestY;
        h2 += h0 * dcy - h1 * dcx;
        double slant = gD * (1.0 / gCos - 1.0);
        double r = params.sigmaM * params.sigmaM + (params.biasRangeM * params.biasRangeM) / 3.0 + slant * slant;
        boolean escape = false;
        if (Math.abs(median) > params.gateM) {
            if (!escapeCheck(f, median, nowNs, u)) {
                return RejectReason.OUTSIDE_GATE;
            }
            escape = true;
            r *= params.escapeRFactor;
        } else {
            escapeCount[f] = 0;
        }
        double sVar = Kalman3.rowVariance(u.matrix(), h0, h1, h2) + r;
        double d2 = median * median / sVar;
        rec.d2 = d2;
        if (!escape && !(d2 <= CHI2_1)) {
            return RejectReason.INCONSISTENT;
        }
        boolean still = Math.sqrt(m.vxMps * m.vxMps + m.vyMps * m.vyMps) < params.stillSpeedMps
                && Math.abs(m.omegaRadPerS) < params.stillTurnRadPerS;
        if (!still) {
            stillUsed[f] = false;
        } else if (stillUsed[f]) {
            double dx = px - stillX[f];
            double dy = py - stillY[f];
            double dh = Math.abs(Angles.normalize(ph - stillH[f]));
            if (Math.sqrt(dx * dx + dy * dy) < params.stillMoveM && dh < params.stillTurnRad) {
                return RejectReason.STILL_REPEAT;
            }
        }
        if (rl.blockedThisLoop()) {
            return RejectReason.NONE; // the loop after an APPLY fold takes no range update; not a refusal
        }
        gate.set(escape ? Double.POSITIVE_INFINITY : params.gateM, RejectReason.OUTSIDE_GATE,
                escape ? Double.POSITIVE_INFINITY : CHI2_1, RejectReason.INCONSISTENT);
        if (!rl.update1(median, 0.0, h0, h1, h2, r, gate, rec)) {
            return rec.reason;
        }
        // the stored samples describe the old pose: shift them by the applied correction
        double shift = -(h0 * rec.dxM + h1 * rec.dyM + h2 * rec.dHRad);
        for (int k = 0; k < nuSize[f]; k++) {
            nu[f][(nuHead[f] - k + RING) % RING] += shift;
        }
        if (escape) {
            escapes++;
            escapeCount[f] = 0;
        }
        if (still) {
            stillUsed[f] = true;
            stillX[f] = rl.bestX();
            stillY[f] = rl.bestY();
            stillH[f] = rl.bestH();
        }
        return RejectReason.NONE;
    }

    /** True when this median may be applied outside the gate. */
    private boolean escapeCheck(int f, double median, long nowNs, PoseUncertainty u) {
        if (!params.escapeEnabled) {
            escapeCount[f] = 0;
            return false;
        }
        if (escapeCount[f] == 0 || Math.abs(median - escapeFirst[f]) > params.escapeAgreeM) {
            escapeCount[f] = 1;
            escapeFirstNs[f] = nowNs;
            escapeFirst[f] = median;
            return false;
        }
        escapeCount[f]++;
        double sigmaAlong = Math.sqrt(u.varianceAlong(gNx, gNy));
        return escapeCount[f] >= params.escapeMedians && (nowNs - escapeFirstNs[f]) * 1e-9 >= params.escapeSpanS
                && sigmaAlong > params.escapeSigmaM;
    }

    private void pushNu(int f, long ts, double v, double x, double y) {
        if (nuSize[f] > 0 && ts <= nuT[f][nuHead[f]]) {
            return;
        }
        nuHead[f] = (nuHead[f] + 1) % RING;
        int i = nuHead[f];
        nuT[f][i] = ts;
        nu[f][i] = v;
        nuX[f][i] = x;
        nuY[f][i] = y;
        if (nuSize[f] < RING) {
            nuSize[f]++;
        }
    }

    /** The reading of face {@code f} at pose (x, y, h) against its current wall. */
    private double predicted(int f, double x, double y, double h) {
        double c = StrictMath.cos(h);
        double s = StrictMath.sin(h);
        double wx = x + c * lensX[f] - s * lensY[f];
        double wy = y + s * lensX[f] + c * lensY[f];
        return gW - (gNx * wx + gNy * wy) - params.biasM;
    }

    /** Picks the wall the face's beam points at most squarely and sets the scratch geometry; false if none is ahead. */
    private boolean facing(int f, double x, double y, double h) {
        double c = StrictMath.cos(h);
        double s = StrictMath.sin(h);
        double ux = c * dirX[f] - s * dirY[f];
        double uy = s * dirX[f] + c * dirY[f];
        gLensWx = x + c * lensX[f] - s * lensY[f];
        gLensWy = y + s * lensX[f] + c * lensY[f];
        int best = -1;
        double bestDot = 0.0;
        for (int w = 0; w < 4; w++) {
            double nx = normalX(w);
            double ny = normalY(w);
            double dot = nx * ux + ny * uy;
            if (dot > bestDot) {
                bestDot = dot;
                best = w;
            }
        }
        if (best < 0) {
            return false;
        }
        gWall = best;
        gNx = normalX(best);
        gNy = normalY(best);
        gW = best == WALL_BLUE || best == WALL_REAR ? highFace : -lowFace; // n . q on the face
        gD = gW - (gNx * gLensWx + gNy * gLensWy);
        gCos = bestDot;
        double tx = -gNy;
        double ty = gNx;
        gBeta = StrictMath.atan2(tx * ux + ty * uy, bestDot);
        return gD > 0;
    }

    /** True when the spot [lo, hi] along the current wall overlaps a FLOWER or a GARDEN. */
    private boolean hitsElement(int f, double lo, double hi, double tx, double ty) {
        double axis;
        switch (gWall) {
            case WALL_RED:
                axis = ty * FieldConfig.FLOWER_RED_WALL_AXIS_Y_M;
                break;
            case WALL_BLUE:
                axis = ty * FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M;
                break;
            case WALL_AUDIENCE:
                axis = tx * FieldConfig.FLOWER_AUDIENCE_AXIS_X_M;
                break;
            default:
                axis = tx * FieldConfig.FLOWER_REAR_AXIS_X_M;
                break;
        }
        if (overlaps(lo, hi, axis - params.flowerZoneHalfM, axis + params.flowerZoneHalfM)) {
            return true;
        }
        // the rear sensor's low cone also sees the balls in a GARDEN: red's on the audience wall, blue's on the rear wall
        if (f == WallSensorInputs.REAR) {
            if (gWall == WALL_AUDIENCE) {
                return overlapsSpan(lo, hi, tx * FieldConfig.ZONE_GARDEN_RED_X_MIN_M,
                        tx * FieldConfig.ZONE_GARDEN_RED_X_MAX_M);
            }
            if (gWall == WALL_REAR) {
                return overlapsSpan(lo, hi, tx * (size - FieldConfig.ZONE_GARDEN_RED_X_MAX_M),
                        tx * (size - FieldConfig.ZONE_GARDEN_RED_X_MIN_M));
            }
        }
        return false;
    }

    private static boolean overlapsSpan(double lo, double hi, double a, double b) {
        return overlaps(lo, hi, Math.min(a, b), Math.max(a, b));
    }

    private static boolean overlaps(double lo, double hi, double a, double b) {
        return hi >= a && lo <= b;
    }

    private double wallX(int w) {
        return w == WALL_BLUE ? highFace : lowFace;
    }

    private double wallY(int w) {
        return w == WALL_REAR ? highFace : lowFace;
    }

    public static double normalX(int w) {
        return w == WALL_RED ? -1.0 : w == WALL_BLUE ? 1.0 : 0.0;
    }

    public static double normalY(int w) {
        return w == WALL_AUDIENCE ? -1.0 : w == WALL_REAR ? 1.0 : 0.0;
    }

    /** The predicted reading of face {@code f} (m) at a pose against the wall it faces; NaN when no wall is ahead. */
    public double predictedReadingM(int f, double x, double y, double h) {
        if (!facing(f, x, y, h)) {
            return Double.NaN;
        }
        return predicted(f, x, y, h);
    }

    /** The wall {@code f} faces at pose (x, y, h), or -1. */
    public int facingWall(int f, double x, double y, double h) {
        return facing(f, x, y, h) ? gWall : -1;
    }
}
