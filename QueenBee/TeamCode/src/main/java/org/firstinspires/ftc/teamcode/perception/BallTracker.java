package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * Webcam detections to ball tracks (AUTONOMY.md 4.1; lane B). At most {@link #MAX_TRACKS} tracks and
 * {@link #MAX_SUB} sub-detections per frame (a merged blob of n touching balls becomes n sub-detections along its long
 * axis). Pure, zero allocation after construction.
 * <ul>
 *   <li><b>Projection:</b> each detection's pixel center goes to the plane z = ball radius with the pose at the frame's
 *       capture time; a size-versus-range check (the blob must be about as wide as a ball at that depth) and the in-field
 *       check ({@link StaticMap#ballPossible}) reject tape, robot parts, and people behind the walls.</li>
 *   <li><b>Association:</b> global nearest pair first, same kind only, gate {@code World.BALL_GATE_M} plus 2 sigma.</li>
 *   <li><b>Confirmation:</b> a new track opens at 0.5 and is published only after a second frame confirms it (0.8); an
 *       unconfirmed track that misses two frames in view is deleted.</li>
 *   <li><b>Decay:</b> in view and not detected, half-life {@code BALL_IN_VIEW_HALF_LIFE_S} per frame; out of view,
 *       {@code BALL_OUT_OF_VIEW_HALF_LIFE_S} per loop in TeleOp and none in AUTO on our half (G402); sigma grows at
 *       {@code BALL_SIGMA_GROWTH_MPS} while unseen. Dropped below {@code BALL_DROP_CONF}.</li>
 *   <li><b>Priors</b> ({@link #addPrior}) are tracks with their own source; a detection that matches one refines it.</li>
 * </ul>
 */
public final class BallTracker {
    /** ln 2: half-life decays use exp(-LN2 t / T), which allocates nothing on any JVM (StrictMath.pow does). */
    private static final double LN2 = 0.6931471805599453;

    public static final int MAX_TRACKS = WorldView.MAX_BALLS;
    public static final int MAX_SUB = 24;
    /** Confidence of a new track, a confirmed one, and the cap beyond the target range (a hint to re-look). */
    public static final double CONF_NEW = 0.5;
    public static final double CONF_CONFIRMED = 0.8;
    public static final double CONF_HINT_CAP = 0.5;
    /** Image margin for "in view" (px). */
    public static final double VIEW_MARGIN_PX = 4.0;
    /** Pitch residual behind the measurement sigma (0.25 deg) [est, MEASURE FL-VIS-7], plus a floor. */
    public static final double PITCH_SIGMA_RAD = 0.25 * Math.PI / 180.0;
    public static final double MEAS_SIGMA_FLOOR_M = 0.02;
    /** A track within this of a wall is a WALL_ROW lane member. */
    public static final double WALL_ROW_BAND_M = 0.12;
    public static final double POLLEN_R_M = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
    public static final double NECTAR_R_M = FieldConfig.PIECE_NECTAR_DIAMETER_M / 2.0;
    private static final BallKind[] KINDS = {BallKind.UNKNOWN, BallKind.POLLEN, BallKind.NECTAR_RED,
            BallKind.NECTAR_BLUE};

    private final CameraModel camera;

    // ---- tracks
    private int n;
    private final double[] x = new double[MAX_TRACKS];
    private final double[] y = new double[MAX_TRACKS];
    private final BallKind[] kind = new BallKind[MAX_TRACKS];
    private final double[] conf = new double[MAX_TRACKS];
    private final double[] sigma = new double[MAX_TRACKS];
    private final int[] source = new int[MAX_TRACKS];
    private final int[] group = new int[MAX_TRACKS];
    private final int[] shape = new int[MAX_TRACKS];
    private final double[] lastSeenS = new double[MAX_TRACKS];
    private final int[] hits = new int[MAX_TRACKS];
    private final int[] misses = new int[MAX_TRACKS];
    private final boolean[] inView = new boolean[MAX_TRACKS];
    private final boolean[] matched = new boolean[MAX_TRACKS];

    // ---- one frame's sub-detections
    private int m;
    private final double[] dx = new double[MAX_SUB];
    private final double[] dy = new double[MAX_SUB];
    private final double[] dSigma = new double[MAX_SUB];
    private final double[] dRange = new double[MAX_SUB];
    private final BallKind[] dKind = new BallKind[MAX_SUB];
    private final int[] dGroup = new int[MAX_SUB];
    private final int[] dShape = new int[MAX_SUB];
    private final boolean[] dUsed = new boolean[MAX_SUB];
    private final double[] xy = new double[2];
    private final double[] uv = new double[2];
    private final double[] lens = new double[2];

    // ---- parameters (set every loop from the tuning view)
    private double gateM = 0.10;
    private double inViewHalfLifeS = 0.3;
    private double outHalfLifeS = 8.0;
    private double sigmaGrowthMps = 0.05;
    private double dropConf = 0.08;
    private double maxTargetRangeM = 2.3;
    private double sizeTol = 0.45;
    private double fieldSlackM = 0.08;

    private int nextGroup = 1000;
    private double lastFrameS = Double.NaN;
    /** Detections refused this frame by size, in-field, or range (a diagnostic). */
    private int rejected;

    public BallTracker(CameraModel camera) {
        this.camera = camera;
        for (int i = 0; i < MAX_TRACKS; i++) {
            kind[i] = BallKind.UNKNOWN;
        }
        for (int i = 0; i < MAX_SUB; i++) {
            dKind[i] = BallKind.UNKNOWN;
        }
    }

    public CameraModel camera() {
        return camera;
    }

    /** This loop's tunables. Allocation-free. */
    public void setParams(double gateM, double inViewHalfLifeS, double outHalfLifeS, double sigmaGrowthMps,
                          double dropConf, double maxTargetRangeM, double sizeTol, double fieldSlackM) {
        this.gateM = gateM;
        this.inViewHalfLifeS = Math.max(1e-3, inViewHalfLifeS);
        this.outHalfLifeS = Math.max(1e-3, outHalfLifeS);
        this.sigmaGrowthMps = sigmaGrowthMps;
        this.dropConf = dropConf;
        this.maxTargetRangeM = maxTargetRangeM;
        this.sizeTol = sizeTol;
        this.fieldSlackM = fieldSlackM;
    }

    /** No tracks (a new match). */
    public void clear() {
        n = 0;
        m = 0;
        lastFrameS = Double.NaN;
        nextGroup = 1000;
    }

    /**
     * Folds one frame into the tracks and publishes them into {@code out}'s ball arrays (the skeleton contract).
     * {@code poseAtCapture} is (x, y, heading) at the frame's capture time; {@code nowS} is match time. Returns the
     * number of sub-detections associated.
     */
    public int update(WebcamInputs frame, double[] poseAtCapture, double nowS, WorldTable out) {
        int a = ingest(frame, poseAtCapture[0], poseAtCapture[1], poseAtCapture[2], nowS, nowS, null);
        publish(out);
        return a;
    }

    /**
     * Folds one frame in: project, associate, update, open, then decay the tracks in view that were not seen.
     * {@code nowS} is the loop clock (s) for decay, {@code stampS} the match time stamped on the tracks seen.
     * {@code robots} (nullable) are the current robot tracks, which hide balls behind them. Returns the number of
     * sub-detections associated.
     */
    public int ingest(WebcamInputs frame, double rx, double ry, double rh, double nowS, double stampS,
                      WorldView robots) {
        double cosH = StrictMath.cos(rh);
        double sinH = StrictMath.sin(rh);
        project(frame, rx, ry, cosH, sinH);
        for (int i = 0; i < n; i++) {
            matched[i] = false;
        }
        int associated = associate(stampS);
        openNew(stampS);
        double dtFrame = Double.isNaN(lastFrameS) ? 0.0 : Math.min(0.25, Math.max(0.0, nowS - lastFrameS));
        lastFrameS = nowS;
        camera.lensCs(rx, ry, cosH, sinH, lens);
        double keep = StrictMath.exp(-LN2 * (dtFrame / inViewHalfLifeS));
        int i = 0;
        while (i < n) {
            inView[i] = visible(i, rx, ry, cosH, sinH, robots);
            if (!matched[i] && inView[i]) {
                misses[i]++;
                conf[i] *= keep;
                if (hits[i] < 2 && source[i] == WorldView.SOURCE_SEEN && misses[i] >= 2) {
                    remove(i);
                    continue;
                }
            }
            if (conf[i] < dropConf) {
                remove(i);
                continue;
            }
            i++;
        }
        classifyWallRows();
        return associated;
    }

    /** Out-of-view decay for one loop of {@code dtS}: TeleOp half-life, none in AUTO on our half (G402). */
    public void decay(double dtS, boolean auto, boolean ourHalfIsLowX, boolean cameraActive) {
        if (dtS <= 0.0) {
            return;
        }
        double keep = StrictMath.exp(-LN2 * (dtS / outHalfLifeS));
        int i = 0;
        while (i < n) {
            boolean viewed = cameraActive && inView[i];
            if (!viewed) {
                boolean ourHalf = ourHalfIsLowX ? x[i] < StaticMap.MID_M : x[i] > StaticMap.MID_M;
                if (!(auto && ourHalf)) {
                    conf[i] *= keep;
                }
                sigma[i] += sigmaGrowthMps * dtS;
            }
            if (conf[i] < dropConf) {
                remove(i);
                continue;
            }
            i++;
        }
    }

    // --------------------------------------------------------------------------------------------- frame steps

    private void project(WebcamInputs f, double rx, double ry, double cosH, double sinH) {
        m = 0;
        rejected = 0;
        camera.lensCs(rx, ry, cosH, sinH, lens);
        int count = Math.min(Math.max(f.count, 0), WebcamInputs.MAX_DETECTIONS);
        for (int k = 0; k < count && m < MAX_SUB; k++) {
            int cls = f.detClass[k];
            if (cls < WebcamInputs.CLASS_POLLEN || cls > WebcamInputs.CLASS_NECTAR_BLUE) {
                rejected++;
                continue;
            }
            double r = cls == WebcamInputs.CLASS_POLLEN ? POLLEN_R_M : NECTAR_R_M;
            int parts = Math.max(1, Math.min(4, f.countEst[k]));
            double w = f.detW[k];
            double hgt = f.detH[k];
            // The blob's short side is about one ball across; check it against the ball size at that depth.
            if (!camera.pixelToFloorCs(f.detX[k], f.detY[k], r, rx, ry, cosH, sinH, xy)) {
                rejected++;
                continue;
            }
            double depth = camera.depthCs(xy[0], xy[1], r, rx, ry, cosH, sinH);
            double expect = depth > 1e-6 ? camera.fxPx() * 2.0 * r / depth : 0.0;
            double shortSide = Math.min(w, hgt);
            if (expect <= 0.0 || shortSide < expect * (1.0 - sizeTol) || shortSide > expect * (1.0 + sizeTol)) {
                rejected++;
                continue;
            }
            double ex = xy[0] - lens[0];
            double ey = xy[1] - lens[1];
            double range = Math.sqrt(ex * ex + ey * ey);
            if (range > maxTargetRangeM * 1.5) {
                rejected++;
                continue;
            }
            int g = -1;
            if (parts > 1) {
                g = nextGroup++;
                if (nextGroup > 1_000_000) {
                    nextGroup = 1000;
                }
            }
            boolean alongU = w >= hgt;
            for (int p = 0; p < parts && m < MAX_SUB; p++) {
                double u = f.detX[k];
                double v = f.detY[k];
                if (parts > 1) {
                    double off = (p + 0.5) / parts - 0.5;
                    if (alongU) {
                        u += off * w;
                    } else {
                        v += off * hgt;
                    }
                    if (!camera.pixelToFloorCs(u, v, r, rx, ry, cosH, sinH, xy)) {
                        continue;
                    }
                }
                if (!StaticMap.ballPossible(xy[0], xy[1], fieldSlackM)) {
                    rejected++;
                    continue;
                }
                double h = camera.mountZM() - r;
                double perRad = (h * h + range * range) / Math.max(h, 1e-3);
                dx[m] = clampField(xy[0], r);
                dy[m] = clampField(xy[1], r);
                dSigma[m] = MEAS_SIGMA_FLOOR_M + perRad * PITCH_SIGMA_RAD;
                dRange[m] = range;
                dKind[m] = KINDS[cls];
                dGroup[m] = g;
                dShape[m] = f.groupShape[k];
                dUsed[m] = false;
                m++;
            }
        }
    }

    private static double clampField(double v, double r) {
        return Math.max(r, Math.min(StaticMap.SIZE_M - r, v));
    }

    private int associate(double nowS) {
        int associated = 0;
        for (int iter = 0; iter < m; iter++) {
            double best = Double.POSITIVE_INFINITY;
            int bd = -1;
            int bt = -1;
            for (int d = 0; d < m; d++) {
                if (dUsed[d]) {
                    continue;
                }
                for (int t = 0; t < n; t++) {
                    if (matched[t] || kind[t] != dKind[d]) {
                        continue;
                    }
                    double ex = dx[d] - x[t];
                    double ey = dy[d] - y[t];
                    double dist2 = ex * ex + ey * ey;
                    double gate = gateM + 2.0 * sigma[t];
                    if (dist2 <= gate * gate && dist2 < best) {
                        best = dist2;
                        bd = d;
                        bt = t;
                    }
                }
            }
            if (bd < 0) {
                break;
            }
            fold(bt, bd, nowS);
            dUsed[bd] = true;
            matched[bt] = true;
            associated++;
        }
        return associated;
    }

    private void fold(int t, int d, double nowS) {
        double st2 = sigma[t] * sigma[t];
        double sm2 = dSigma[d] * dSigma[d];
        double k = st2 / (st2 + sm2);
        x[t] += k * (dx[d] - x[t]);
        y[t] += k * (dy[d] - y[t]);
        sigma[t] = Math.max(MEAS_SIGMA_FLOOR_M * 0.5, Math.sqrt((1.0 - k) * st2));
        hits[t]++;
        misses[t] = 0;
        lastSeenS[t] = nowS;
        if (hits[t] >= 2) {
            conf[t] = Math.max(conf[t], CONF_CONFIRMED);
            conf[t] += 0.3 * (1.0 - conf[t]);
        } else {
            conf[t] = Math.max(conf[t], CONF_NEW);
        }
        if (dRange[d] > maxTargetRangeM) {
            conf[t] = Math.min(conf[t], CONF_HINT_CAP);
        }
        if (group[t] < 0 && dGroup[d] >= 0) {
            group[t] = dGroup[d];
            shape[t] = dShape[d];
        }
    }

    private void openNew(double nowS) {
        for (int d = 0; d < m; d++) {
            if (dUsed[d]) {
                continue;
            }
            int t = n < MAX_TRACKS ? n++ : weakest();
            if (t < 0) {
                continue; // full of trusted tracks: drop the detection
            }
            x[t] = dx[d];
            y[t] = dy[d];
            kind[t] = dKind[d];
            conf[t] = CONF_NEW;
            sigma[t] = dSigma[d];
            source[t] = WorldView.SOURCE_SEEN;
            group[t] = dGroup[d];
            shape[t] = dShape[d];
            lastSeenS[t] = nowS;
            hits[t] = 1;
            misses[t] = 0;
            inView[t] = true;
            matched[t] = true;
            dUsed[d] = true;
        }
    }

    /** The index of the weakest track under {@link #CONF_NEW} to replace, or -1. */
    private int weakest() {
        int w = -1;
        double c = CONF_NEW;
        for (int i = 0; i < n; i++) {
            if (conf[i] < c) {
                c = conf[i];
                w = i;
            }
        }
        return w;
    }

    private boolean visible(int i, double rx, double ry, double cosH, double sinH, WorldView robots) {
        double r = kind[i] == BallKind.POLLEN ? POLLEN_R_M : NECTAR_R_M;
        if (!camera.floorToPixelCs(x[i], y[i], r, rx, ry, cosH, sinH, uv)
                || !CameraModel.inImage(uv[0], uv[1], VIEW_MARGIN_PX)) {
            return false;
        }
        double ex = x[i] - lens[0];
        double ey = y[i] - lens[1];
        double range2 = ex * ex + ey * ey;
        if (range2 > maxTargetRangeM * maxTargetRangeM * 1.69) {
            return false;
        }
        return robots == null || !hiddenByRobot(x[i], y[i], robots);
    }

    /** True when a robot track stands between the lens and (bx, by). */
    private boolean hiddenByRobot(double bx, double by, WorldView robots) {
        double sx = bx - lens[0];
        double sy = by - lens[1];
        double len2 = sx * sx + sy * sy;
        if (len2 < 1e-9) {
            return false;
        }
        for (int k = 0; k < robots.robotCount(); k++) {
            double px = robots.robotXM(k) - lens[0];
            double py = robots.robotYM(k) - lens[1];
            double s = (px * sx + py * sy) / len2;
            if (s <= 0.0 || s >= 1.0) {
                continue;
            }
            double qx = px - s * sx;
            double qy = py - s * sy;
            double rr = robots.robotRadiusM(k);
            if (qx * qx + qy * qy < rr * rr) {
                return true;
            }
        }
        return false;
    }

    private void classifyWallRows() {
        for (int i = 0; i < n; i++) {
            if (source[i] != WorldView.SOURCE_SEEN || hits[i] < 2) {
                continue;
            }
            if (StaticMap.wallDistance(x[i], y[i]) <= WALL_ROW_BAND_M) {
                source[i] = WorldView.SOURCE_PRIOR_WALL_ROW;
                shape[i] = WorldView.GROUP_LANE;
                group[i] = 100 + StaticMap.nearestWall(x[i], y[i]);
            }
        }
    }

    // --------------------------------------------------------------------------------------------- priors, pickups

    /**
     * Adds a prior track (a GARDEN slot, a spill ball, a partner drop, a LOADING ZONE NECTAR) unless a track of that
     * kind already sits within {@code sigmaM}. Returns its index, or -1 (full, or already covered).
     */
    public int addPrior(double xM, double yM, BallKind k, double c, double sigmaM, int src, int grp, int shp,
                        double nowS) {
        for (int i = 0; i < n; i++) {
            double ex = x[i] - xM;
            double ey = y[i] - yM;
            if (kind[i] == k && ex * ex + ey * ey < sigmaM * sigmaM) {
                return -1;
            }
        }
        int t = n < MAX_TRACKS ? n++ : weakest();
        if (t < 0) {
            return -1;
        }
        x[t] = xM;
        y[t] = yM;
        kind[t] = k;
        conf[t] = c;
        sigma[t] = sigmaM;
        source[t] = src;
        group[t] = grp;
        shape[t] = shp;
        lastSeenS[t] = nowS;
        hits[t] = 0;
        misses[t] = 0;
        inView[t] = false;
        matched[t] = false;
        return t;
    }

    /** Removes every track of source {@code src} (a re-seeded prior). Returns how many. */
    public int removeSource(int src) {
        int removed = 0;
        int i = 0;
        while (i < n) {
            if (source[i] == src) {
                remove(i);
                removed++;
            } else {
                i++;
            }
        }
        return removed;
    }

    /**
     * A pickup counted by S2: removes the track nearest (x, y) within {@code radiusM} (the mouth). Returns its kind's
     * ordinal, or -1 when none was near.
     */
    public int removeNearest(double xM, double yM, double radiusM) {
        int best = -1;
        double b = radiusM * radiusM;
        for (int i = 0; i < n; i++) {
            double ex = x[i] - xM;
            double ey = y[i] - yM;
            double d2 = ex * ex + ey * ey;
            if (d2 <= b) {
                b = d2;
                best = i;
            }
        }
        if (best < 0) {
            return -1;
        }
        int k = kind[best].ordinal();
        remove(best);
        return k;
    }

    private void remove(int i) {
        int last = n - 1;
        if (i != last) {
            x[i] = x[last];
            y[i] = y[last];
            kind[i] = kind[last];
            conf[i] = conf[last];
            sigma[i] = sigma[last];
            source[i] = source[last];
            group[i] = group[last];
            shape[i] = shape[last];
            lastSeenS[i] = lastSeenS[last];
            hits[i] = hits[last];
            misses[i] = misses[last];
            inView[i] = inView[last];
            matched[i] = matched[last];
        }
        n = last;
    }

    // --------------------------------------------------------------------------------------------- output

    /** Copies the published tracks (confirmed, or priors) into {@code out}. */
    public void publish(WorldTable out) {
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (source[i] == WorldView.SOURCE_SEEN && hits[i] < 2) {
                continue;
            }
            out.ballX[k] = x[i];
            out.ballY[k] = y[i];
            out.ballKind[k] = kind[i];
            out.ballConf[k] = conf[i];
            out.ballSigma[k] = sigma[i];
            out.ballSource[k] = source[i];
            out.ballGroup[k] = group[i];
            out.ballGroupShape[k] = shape[i];
            out.ballLastSeenS[k] = lastSeenS[i];
            k++;
        }
        out.ballCount = k;
    }

    /** Tracks held, tentative ones included. */
    public int size() {
        return n;
    }

    /** Published tracks (confirmed or prior). */
    public int publishedCount() {
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (source[i] != WorldView.SOURCE_SEEN || hits[i] >= 2) {
                k++;
            }
        }
        return k;
    }

    public double x(int i) {
        return x[i];
    }

    public double y(int i) {
        return y[i];
    }

    public BallKind kind(int i) {
        return kind[i];
    }

    public double conf(int i) {
        return conf[i];
    }

    public int source(int i) {
        return source[i];
    }

    public boolean confirmed(int i) {
        return hits[i] >= 2 || source[i] != WorldView.SOURCE_SEEN;
    }

    public boolean inView(int i) {
        return inView[i];
    }

    /** Sub-detections refused in the last frame. */
    public int rejected() {
        return rejected;
    }

    /** Sub-detections of the last frame. */
    public int subDetections() {
        return m;
    }
}
