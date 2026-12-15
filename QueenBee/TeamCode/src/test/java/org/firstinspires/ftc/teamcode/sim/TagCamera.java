package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;

/**
 * The Limelight 3A as a camera (LOCALIZATION.md 18.2 item 2; TEST-PLAN.md 6.3 Limelight row; M3-PLAN.md 6): it outputs
 * what a 3A outputs (per-tag corners, tx, ty, the no-crosshair angles, area, the capture and targeting latencies, the
 * hub stamp, and the frame key) and never solves a pose: the sim never calls {@code TagSolver} or {@code CameraChain},
 * so the solver is tested, not copied ({@code TagCameraTest} scans for it).
 *
 * <p><b>Frames.</b> A frame is captured every {@link #frameNs} at {@code t_k = k frameNs}; its result arrives after a
 * latency of N(25 ms, 5 ms) [est] (a quarter capture, three quarters targeting [est]), plus any scripted spike. A read
 * returns the newest result that has arrived. A frame's content is drawn from its own seeded stream (the run seed and
 * {@code k}), so it never depends on when the robot reads it, and it is computed once and cached.
 *
 * <p><b>Projection.</b> The camera pose at {@code t_k} comes from the world's own truth history (chassis pose, turret
 * angle, lift height), never from the robot: lens in the robot frame {@code a + Rz(psi) l0 + (0, 0, z0 + h)} with the
 * turret axis {@code a} ({@code QbConfig.Turret}), the lens offset {@code l0} (default the CAD's
 * {@code QbConfig.Limelight.LENS_CAD_*}, the robot as built, TEST-PLAN.md 6.3; the code's fixed 100 mm is decision 8b),
 * and camera axes {@code Rz(theta + yaw0 + psi) Ry(-pitch) Rx(roll)} ({@code QbConfig.Limelight}). A point's camera
 * coordinates {@code v} give the pinhole angles {@code tx = atan(-v_y / v_x)} (right positive) and
 * {@code ty = atan(v_z / v_x)} (up positive) and pixels {@code px = W/2 + f tan(tx)}, {@code py = H/2 - f tan(ty)} on a
 * 640 x 480 sensor with a 54.5 deg horizontal field of view [VERIFY from Limelight's docs].
 *
 * <p><b>What is dropped</b> [est]: a tag behind the camera or with a corner out of frame; edge-on beyond
 * {@link #edgeOnMaxDeg}; farther than {@link #maxRangeM} or under {@link #minPx} across; occluded (the line from the
 * lens to the tag center hits a {@link FieldBlockers} element); every tag when the camera turns faster than
 * {@link #maxCamRateDps}; a whole frame with probability {@link #frameDropP}. Corner noise sigma {@link #cornerSigmaPx}
 * grows with the camera's turn rate (blur). The reported tx and ty are the no-crosshair angles less the crosshair
 * offset ({@link #crosshairXDeg}, {@link #crosshairYDeg}; 0 by default), so a crosshair nudge shows up only in tx, ty.
 *
 * <p><b>Faults</b>: {@link #dropout} (no new frames), {@link #reboot} (disconnected, then frame keys start over),
 * {@link #latencySpike}. Truth for scoring (never a robot input): the capture time and the true pose of the last
 * frame served, and the ids on a moving CELL ({@link #truthMovingMask}).
 */
final class TagCamera {
    static final int W = 640;
    static final int H = 480;
    /** Tag size: 3.25 in (Competition Manual TU13 9.9). */
    static final double TAG_SIZE_M = 3.25 * 0.0254;
    static final int MAX = LimelightInputs.MAX_TAGS;
    static final int FIRST_ID = 30;
    static final int IDS = 16;

    // Settings (a scenario may change them before the run).
    long frameNs = 20_000_000L;                                  // 50 fps [est, FL-09]
    double latencyMeanMs = 25.0;                                 // [est, FL-LOC-3]
    double latencySigmaMs = 5.0;                                 // [est]
    double captureShare = 0.25;                                  // [est]
    double cornerSigmaPx = 0.5;                                  // [est]
    double blurPxPerRadPerS = 0.5;                               // [est] extra corner sigma per rad/s of camera turn
    double edgeOnMaxDeg = 65.0;                                  // [est]
    double maxRangeM = 3.5;                                      // [est]
    double minPx = 10.0;                                         // [est]
    double maxCamRateDps = 180.0;                                // [est]
    double frameDropP = 0.02;                                    // [est]
    double crosshairXDeg;
    double crosshairYDeg;
    /** Added to the reported hub stamp (a clock base error; 0 = the sim clock, which is the robot's). */
    long hubOffsetNs;
    /** The lens offset from the turret axis at turret 0, robot frame (m). */
    double lensX = QbConfig.Limelight.LENS_CAD_X_M;
    double lensY = QbConfig.Limelight.LENS_CAD_Y_M;
    double lensZ = QbConfig.Limelight.LENS_CAD_Z_M;
    /** Mount errors of the robot as built [est]: yaw trim and pitch error (rad). */
    double mountYawRad;
    double mountPitchRad;
    final double f = (W / 2.0) / StrictMath.tan(StrictMath.toRadians(54.5) / 2.0);
    /**
     * The Limelight UI turns the portrait image upright (LOCALIZATION.md 8.4: rho = 0, as {@code CameraChain.fromConfig}
     * assumes) [VERIFY in the Limelight UI]: the reported angles are those of a camera with no roll, and the image is
     * portrait ({@link #H} wide, {@link #W} tall) when the mount roll is +/-90 deg. False: the raw rolled image.
     */
    boolean uprightImage = true;

    private final SimWorld world;
    private final long seed;
    private final FrameRng rng = new FrameRng();

    // Fault windows (sim ns; -1 = none).
    private long dropFromNs = -1;
    private long dropToNs = -1;
    private long rebootFromNs = -1;
    private long rebootToNs = -1;
    private long spikeFromNs = -1;
    private long spikeToNs = -1;
    private double spikeMs;
    private long blindFromNs = -1;
    private long blindToNs = -1;
    private long keyBase;

    // The cached frame.
    private long cachedK = Long.MIN_VALUE;
    private long cachedArriveNs;
    private double cachedCl;
    private double cachedTl;
    private int count;
    private final int[] id = new int[MAX];
    private final double[] txNc = new double[MAX];
    private final double[] tyNc = new double[MAX];
    private final double[] ta = new double[MAX];
    private final double[] cornerX = new double[MAX * 4];
    private final double[] cornerY = new double[MAX * 4];

    /** Truth of the last frame served: capture time and the true robot pose then. */
    long truthCaptureNs;
    final double[] truthPose = new double[3];
    /** Truth: ids (bit {@code id - 30}) in the last frame served that sat on a moving CELL. */
    int truthMovingMask;
    /**
     * Truth: the largest distance (m) of a served tag on a moving CELL from the nearer of its two rest positions (TagMap
     * AUD UP and REAR UP); 0 when no tag is on a moving CELL.
     */
    double truthOffStateM;
    /**
     * Truth: a served tag on a moving CELL sits nearer the rest row of the state its HIVE is not settled in (past the
     * middle of a swing): a frame that, used with the settled state, is a wrong-state update.
     */
    boolean truthWrongSide;
    private final double[] restA = new double[3];
    private final double[] restB = new double[3];
    /** Truth: frames computed, and frames with at least one tag. */
    long framesMade;
    long framesWithTags;

    // Scratch.
    private final double[] hist = new double[SimWorld.HISTORY_FIELDS];
    private final double[] c3 = new double[3];
    private final double[] n3 = new double[3];
    private final double[] r = new double[9];
    private final double[] lens = new double[3];
    private final double[] v = new double[3];

    TagCamera(SimWorld world, long seed) {
        this.world = world;
        this.seed = seed;
    }

    /** No new frames captured from {@code fromS} to {@code toS} (sim s); reads keep returning the last result. */
    void dropout(double fromS, double toS) {
        dropFromNs = (long) (fromS * 1e9);
        dropToNs = (long) (toS * 1e9);
    }

    /** Disconnected from {@code fromS} to {@code toS}; then frames resume with new frame keys. */
    void reboot(double fromS, double toS) {
        rebootFromNs = (long) (fromS * 1e9);
        rebootToNs = (long) (toS * 1e9);
    }

    /** Frames captured from {@code fromS} to {@code toS} see no tags (the view blocked; frames keep coming). */
    void blind(double fromS, double toS) {
        blindFromNs = (long) (fromS * 1e9);
        blindToNs = (long) (toS * 1e9);
    }

    /** {@code extraMs} more latency for frames captured from {@code fromS} to {@code toS}. */
    void latencySpike(double fromS, double toS, double extraMs) {
        spikeFromNs = (long) (fromS * 1e9);
        spikeToNs = (long) (toS * 1e9);
        spikeMs = extraMs;
    }

    /** Fills {@code in} with the newest result that has arrived by {@code nowNs}. */
    void read(long nowNs, int pipeline, LimelightInputs in) {
        in.readNs = nowNs;
        in.pipeline = pipeline;
        if (rebootFromNs >= 0 && nowNs >= rebootFromNs && nowNs < rebootToNs) {
            in.connected = false;
            in.valid = false;
            in.tagCount = 0;
            in.botposeTagCount = 0;
            return;
        }
        in.connected = true;
        long k = newestArrived(nowNs);
        if (k < 0) {
            in.valid = false;
            in.tagCount = 0;
            in.frameKey = 0;
            in.hubStampNs = 0;
            in.stalenessMs = 0.0;
            in.captureLatencyMs = 0.0;
            in.targetingLatencyMs = 0.0;
            in.botposeTagCount = 0;
            return;
        }
        if (k != cachedK) {
            make(k);
        }
        long key = k - keyBase + 1;
        in.frameKey = key;
        in.hubStampNs = cachedArriveNs + hubOffsetNs;
        in.stalenessMs = (nowNs - cachedArriveNs) * 1e-6;
        in.captureLatencyMs = cachedCl;
        in.targetingLatencyMs = cachedTl;
        in.tagCount = count;
        in.valid = count > 0;
        in.botposeTagCount = 0;
        for (int i = 0; i < count; i++) {
            in.tagId[i] = id[i];
            in.txNcDeg[i] = txNc[i];
            in.tyNcDeg[i] = tyNc[i];
            in.txDeg[i] = txNc[i] - crosshairXDeg;
            in.tyDeg[i] = tyNc[i] - crosshairYDeg;
            in.taPct[i] = ta[i];
            for (int c = 0; c < 4; c++) {
                in.cornerX[4 * i + c] = cornerX[4 * i + c];
                in.cornerY[4 * i + c] = cornerY[4 * i + c];
            }
        }
    }

    /** The newest frame index whose result has arrived by {@code nowNs}, or -1. */
    private long newestArrived(long nowNs) {
        long k = nowNs / frameNs;
        if (rebootToNs >= 0 && nowNs >= rebootToNs) {
            keyBase = (rebootToNs + frameNs - 1) / frameNs; // the first frame captured after the reboot is key 1
        }
        for (int back = 0; back < 64 && k >= 0; back++, k--) {
            long tk = k * frameNs;
            if (rebootFromNs >= 0 && tk >= rebootFromNs && tk < rebootToNs) {
                return -1;                                   // nothing since the reboot yet
            }
            if (dropFromNs >= 0 && tk >= dropFromNs && tk < dropToNs) {
                k = (dropFromNs - 1) / frameNs + 1;          // the loop steps to the last frame before the window
                continue;
            }
            if (tk + latencyNs(k) <= nowNs) {
                return k;
            }
        }
        return -1;
    }

    /** Frame {@code k}'s total latency (ns), from its own stream. */
    private long latencyNs(long k) {
        rng.reset(seed, k);
        double ms = Math.max(5.0, latencyMeanMs + latencySigmaMs * rng.gaussian());
        long tk = k * frameNs;
        if (spikeFromNs >= 0 && tk >= spikeFromNs && tk < spikeToNs) {
            ms += spikeMs;
        }
        return (long) (ms * 1e6);
    }

    /** Computes and caches frame {@code k}. */
    private void make(long k) {
        cachedK = k;
        long tk = k * frameNs;
        long lat = latencyNs(k);                     // resets the stream and draws the latency first
        cachedArriveNs = tk + lat;
        cachedCl = lat * 1e-6 * captureShare;
        cachedTl = lat * 1e-6 - cachedCl;
        count = 0;
        framesMade++;
        world.truthAt(tk, hist);
        truthCaptureNs = tk;
        truthPose[0] = hist[0];
        truthPose[1] = hist[1];
        truthPose[2] = hist[2];
        truthMovingMask = 0;
        truthOffStateM = 0.0;
        truthWrongSide = false;
        boolean dropped = rng.uniform() < frameDropP;
        double camRate = hist[3] + hist[5];
        boolean blinded = blindFromNs >= 0 && tk >= blindFromNs && tk < blindToNs;
        if (dropped || blinded || Math.abs(camRate) > StrictMath.toRadians(maxCamRateDps)) {
            return;
        }
        cameraPose(hist[0], hist[1], hist[2], hist[4], hist[6], lens, r);
        double sigma = cornerSigmaPx + blurPxPerRadPerS * Math.abs(camRate);
        for (int t = 0; t < IDS && count < MAX; t++) {
            int tagId = FIRST_ID + t;
            if (!world.hives.tagPose(tagId, tk, c3, n3)) {
                continue;
            }
            project(tagId, sigma);
        }
        if (count > 0) {
            framesWithTags++;
        }
    }

    /** Projects one tag into the cached frame if the camera sees it. */
    private void project(int tagId, double sigma) {
        // Edge-on and range.
        double toCamX = lens[0] - c3[0];
        double toCamY = lens[1] - c3[1];
        double toCamZ = lens[2] - c3[2];
        double range = StrictMath.sqrt(toCamX * toCamX + toCamY * toCamY + toCamZ * toCamZ);
        if (range > maxRangeM) {
            return;
        }
        double cosEdge = (toCamX * n3[0] + toCamY * n3[1] + toCamZ * n3[2]) / range;
        if (cosEdge < StrictMath.cos(StrictMath.toRadians(edgeOnMaxDeg))) {
            return;
        }
        if (world.blockers != null && world.blockers.blocks(lens[0], lens[1], lens[2], c3[0], c3[1], c3[2])) {
            return;
        }
        // The tag's in-plane axes: along x (the CELL's length), and n x along.
        double ax = 1.0;
        double ay = 0.0;
        double az = 0.0;
        double bx = n3[1] * az - n3[2] * ay;
        double by = n3[2] * ax - n3[0] * az;
        double bz = n3[0] * ay - n3[1] * ax;
        double half = TAG_SIZE_M / 2.0;
        int base = count * 4;
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;
        double noiseX = 0.0;
        double noiseY = 0.0;
        for (int c = 0; c < 4; c++) {
            double sa = c == 0 || c == 3 ? -half : half;
            double sb = c < 2 ? -half : half;
            double px = c3[0] + sa * ax + sb * bx;
            double py = c3[1] + sa * ay + sb * by;
            double pz = c3[2] + sa * az + sb * bz;
            if (!toCamera(px, py, pz)) {
                return;
            }
            double nx = sigma * rng.gaussian();
            double ny = sigma * rng.gaussian();
            noiseX += nx / 4.0;
            noiseY += ny / 4.0;
            double ix = imageW() / 2.0 - f * v[1] / v[0] + nx;
            double iy = imageH() / 2.0 - f * v[2] / v[0] + ny;
            if (ix < 0.0 || ix > imageW() || iy < 0.0 || iy > imageH()) {
                return;
            }
            cornerX[base + c] = ix;
            cornerY[base + c] = iy;
            minX = Math.min(minX, ix);
            maxX = Math.max(maxX, ix);
            minY = Math.min(minY, iy);
            maxY = Math.max(maxY, iy);
        }
        if (Math.max(maxX - minX, maxY - minY) < minPx) {
            return;
        }
        if (!toCamera(c3[0], c3[1], c3[2])) {
            return;
        }
        double cxPx = imageW() / 2.0 - f * v[1] / v[0] + noiseX;
        double cyPx = imageH() / 2.0 - f * v[2] / v[0] + noiseY;
        id[count] = tagId;
        txNc[count] = StrictMath.toDegrees(StrictMath.atan((cxPx - imageW() / 2.0) / f));
        tyNc[count] = StrictMath.toDegrees(StrictMath.atan((imageH() / 2.0 - cyPx) / f));
        ta[count] = 100.0 * polygonArea(base) / (W * (double) H);
        if (world.hives.movingAt(HivePlant.hiveOf(tagId), truthCaptureNs)) {
            truthMovingMask |= 1 << (tagId - FIRST_ID);
            if (org.firstinspires.ftc.teamcode.game.TagMap.center(tagId, true, restA)
                    && org.firstinspires.ftc.teamcode.game.TagMap.center(tagId, false, restB)) {
                double dUp = dist3(c3, restA);
                double dRear = dist3(c3, restB);
                truthOffStateM = Math.max(truthOffStateM, Math.min(dUp, dRear));
                boolean settledUp = world.hives.audUpAt(HivePlant.hiveOf(tagId), truthCaptureNs);
                if (settledUp ? dRear < dUp : dUp < dRear) {
                    truthWrongSide = true;
                }
            }
        }
        count++;
    }

    private static double dist3(double[] a, double[] b) {
        double dx = a[0] - b[0];
        double dy = a[1] - b[1];
        double dz = a[2] - b[2];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    private double polygonArea(int base) {
        double a = 0.0;
        for (int c = 0; c < 4; c++) {
            int d = (c + 1) % 4;
            a += cornerX[base + c] * cornerY[base + d] - cornerX[base + d] * cornerY[base + c];
        }
        return Math.abs(a) / 2.0;
    }

    /** True when the image the robot reads is portrait (the 90 deg mount turned upright by the Limelight UI). */
    private boolean portrait() {
        return uprightImage && Math.abs(Math.abs(QbConfig.Limelight.ROLL_RAD) - StrictMath.PI / 2.0) < 1e-6;
    }

    /** The width of the image the robot reads (pixels). */
    double imageW() {
        return portrait() ? H : W;
    }

    /** The height of the image the robot reads (pixels). */
    double imageH() {
        return portrait() ? W : H;
    }

    /** Camera coordinates of a field point into {@link #v}; false when it is behind the lens. */
    private boolean toCamera(double px, double py, double pz) {
        double dx = px - lens[0];
        double dy = py - lens[1];
        double dz = pz - lens[2];
        // v = R^T d (R row-major: r[3 i + j]).
        v[0] = r[0] * dx + r[3] * dy + r[6] * dz;
        v[1] = r[1] * dx + r[4] * dy + r[7] * dz;
        v[2] = r[2] * dx + r[5] * dy + r[8] * dz;
        return v[0] > 1e-6;
    }

    /**
     * The lens position in the field and the camera axes (columns of {@code rot}: forward, left, up after the roll)
     * for robot pose (x, y, theta), turret angle {@code psi}, and lift height {@code liftM}.
     */
    void cameraPose(double x, double y, double theta, double psi, double liftM, double[] lensOut, double[] rot) {
        double cp = StrictMath.cos(psi);
        double sp = StrictMath.sin(psi);
        double lx = QbConfig.Turret.AXIS_X_M + cp * lensX - sp * lensY;
        double ly = QbConfig.Turret.AXIS_Y_M + sp * lensX + cp * lensY;
        double ct = StrictMath.cos(theta);
        double st = StrictMath.sin(theta);
        lensOut[0] = x + ct * lx - st * ly;
        lensOut[1] = y + st * lx + ct * ly;
        lensOut[2] = lensZ + liftM;
        double yaw = theta + QbConfig.Limelight.YAW_AT_TURRET0_RAD + psi + mountYawRad;
        double pitch = QbConfig.Limelight.PITCH_RAD + mountPitchRad;
        double roll = uprightImage ? 0.0 : QbConfig.Limelight.ROLL_RAD;
        // R = Rz(yaw) Ry(-pitch) Rx(roll).
        double cz = StrictMath.cos(yaw);
        double sz = StrictMath.sin(yaw);
        double cy = StrictMath.cos(-pitch);
        double sy = StrictMath.sin(-pitch);
        double cx = StrictMath.cos(roll);
        double sx = StrictMath.sin(roll);
        // Rz * Ry
        double a00 = cz * cy;
        double a01 = -sz;
        double a02 = cz * sy;
        double a10 = sz * cy;
        double a11 = cz;
        double a12 = sz * sy;
        double a20 = -sy;
        double a21 = 0.0;
        double a22 = cy;
        // (Rz Ry) * Rx
        rot[0] = a00;
        rot[1] = a01 * cx + a02 * sx;
        rot[2] = -a01 * sx + a02 * cx;
        rot[3] = a10;
        rot[4] = a11 * cx + a12 * sx;
        rot[5] = -a11 * sx + a12 * cx;
        rot[6] = a20;
        rot[7] = a21 * cx + a22 * sx;
        rot[8] = -a21 * sx + a22 * cx;
    }

    /** A per-frame stream (splitmix64): the same numbers for the same seed and frame, allocation free. */
    static final class FrameRng {
        private long state;
        private boolean haveSpare;
        private double spare;

        void reset(long seed, long k) {
            state = seed * 0x9E3779B97F4A7C15L + k * 0xBF58476D1CE4E5B9L + 0x94D049BB133111EBL;
            haveSpare = false;
        }

        long next() {
            long z = (state += 0x9E3779B97F4A7C15L);
            z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
            z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
            return z ^ (z >>> 31);
        }

        double uniform() {
            return (next() >>> 11) * 0x1.0p-53;
        }

        double gaussian() {
            if (haveSpare) {
                haveSpare = false;
                return spare;
            }
            double u1 = Math.max(uniform(), 1e-300);
            double u2 = uniform();
            double rr = StrictMath.sqrt(-2.0 * StrictMath.log(u1));
            double a = 2.0 * StrictMath.PI * u2;
            spare = rr * StrictMath.sin(a);
            haveSpare = true;
            return rr * StrictMath.cos(a);
        }
    }
}
