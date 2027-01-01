package org.firstinspires.ftc.teamcode.perception;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * Webcam detections to ball tracks. A detection's pixel center goes to the plane z = ball radius with the pose at the
 * frame's capture time, must be about ball-sized at that depth and physically possible there, and joins the nearest track
 * of its kind. A new track is published after a second frame confirms it. Unseen tracks lose confidence: fast in view,
 * slowly out of view, and not at all in AUTO on our half, where nobody else may take them (G402).
 */
public final class BallTracker {
    /** ln 2: half-life decays use exp(-LN2 t / T), which allocates nothing on any JVM (StrictMath.pow does). */
    private static final double LN2 = 0.6931471805599453;

    public static final int MAX_TRACKS = WorldView.MAX_BALLS;
    /** Sub-detections per frame: a merged blob of n balls becomes n. */
    public static final int MAX_SUB = 24;
    /** Confidence of a new track, a confirmed one, and the cap beyond the target range (a hint to re-look). */
    public static final double CONF_NEW = 0.5;
    public static final double CONF_CONFIRMED = 0.8;
    public static final double CONF_HINT_CAP = 0.5;
    /** Image margin for "in view" (px). */
    public static final double VIEW_MARGIN_PX = 4.0;
    /** The pitch residual behind the measurement sigma, plus a floor. */
    public static final double PITCH_SIGMA_RAD = 0.25 * Math.PI / 180.0; // MEASURE
    public static final double MEAS_SIGMA_FLOOR_M = 0.02;
    /** A track within this of a wall is a WALL_ROW lane member. */
    public static final double WALL_ROW_BAND_M = 0.12;
    public static final double POLLEN_R_M = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
    public static final double NECTAR_R_M = FieldConfig.PIECE_NECTAR_DIAMETER_M / 2.0;
    /** Detection-to-track gate, plus 2 sigma. */
    private static final double GATE_M = 0.10;
    private static final double IN_VIEW_HALF_LIFE_S = 0.3;
    /** A ball at rest stays where it is: only another robot or a new spill moves it [est]. */
    private static final double OUT_OF_VIEW_HALF_LIFE_S = 30.0;
    /** An unseen ball at rest is not lost further than this: a wider gate would take its neighbor for it. */
    private static final double SIGMA_MAX_M = 0.12;
    private static final double SIGMA_GROWTH_MPS = 0.05;
    private static final double DROP_CONF = 0.08;
    private static final double MAX_TARGET_RANGE_M = 2.3;
    /** Allowed size error against the expected size at that depth. */
    private static final double SIZE_TOL = 0.45;
    /** The longest row one blob is split into: two robots' pre-loads side by side. */
    private static final int MAX_ROW = 8;
    /** How far beyond a wall a detection may project and still count. */
    private static final double FIELD_SLACK_M = 0.08;
    /** By {@code WebcamInputs.CLASS_*}. */
    private static final BallKind[] KINDS = {BallKind.UNKNOWN, BallKind.POLLEN, BallKind.NECTAR_RED,
            BallKind.NECTAR_BLUE};

    /** The front webcam, and the rear one (null: none). */
    private final CameraModel[] cameras;
    private static final int FRONT = 0;
    private static final int REAR = 1;
    private static final double[] RANGE_M = {MAX_TARGET_RANGE_M, 3.0};
    /** The camera of the frame at hand. */
    private CameraModel camera;
    private int cam;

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
    /** By camera: in its last frame. */
    private final boolean[][] inView = new boolean[2][MAX_TRACKS];
    private final boolean[] matched = new boolean[MAX_TRACKS];

    // one frame's sub-detections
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

    private int nextGroup = 1000;
    private final double[] lastFrameS = {Double.NaN, Double.NaN};
    private int rejected;

    public BallTracker(CameraModel camera) {
        this(camera, null);
    }

    public BallTracker(CameraModel front, CameraModel rear) {
        cameras = new CameraModel[] {front, rear};
        camera = front;
        Arrays.fill(kind, BallKind.UNKNOWN);
        Arrays.fill(dKind, BallKind.UNKNOWN);
    }

    /** No tracks (a new match). */
    public void clear() {
        n = 0;
        m = 0;
        Arrays.fill(lastFrameS, Double.NaN);
        nextGroup = 1000;
    }

    /**
     * Folds one frame in. {@code nowS} is the loop clock, {@code stampS} the match time stamped on the tracks seen;
     * {@code robots} (nullable) hide balls behind them. Returns the number of sub-detections associated.
     */
    public int ingest(WebcamInputs frame, double rx, double ry, double rh, double nowS, double stampS,
                      WorldView robots) {
        return ingest(FRONT, frame, rx, ry, rh, nowS, stampS, robots);
    }

    /** As {@link #ingest}, for a frame of the rear webcam. */
    public int ingestRear(WebcamInputs frame, double rx, double ry, double rh, double nowS, double stampS,
                          WorldView robots) {
        return ingest(REAR, frame, rx, ry, rh, nowS, stampS, robots);
    }

    private int ingest(int from, WebcamInputs frame, double rx, double ry, double rh, double nowS, double stampS,
                       WorldView robots) {
        cam = from;
        camera = cameras[from];
        double cosH = StrictMath.cos(rh);
        double sinH = StrictMath.sin(rh);
        Arrays.fill(matched, false);
        int associated = project(frame, rx, ry, cosH, sinH, stampS);
        associated += associate(stampS);
        openNew(stampS);
        double dtFrame = Double.isNaN(lastFrameS[cam]) ? 0.0 : Math.min(0.25, Math.max(0.0, nowS - lastFrameS[cam]));
        lastFrameS[cam] = nowS;
        camera.lensCs(rx, ry, cosH, sinH, lens);
        double keep = StrictMath.exp(-LN2 * (dtFrame / IN_VIEW_HALF_LIFE_S));
        int i = 0;
        while (i < n) {
            inView[cam][i] = visible(i, rx, ry, cosH, sinH, robots);
            if (!matched[i] && inView[cam][i]) {
                misses[i]++;
                conf[i] *= keep;
                if (hits[i] < 2 && source[i] == WorldView.SOURCE_SEEN && misses[i] >= 2) {
                    remove(i);
                    continue;
                }
            }
            if (conf[i] < DROP_CONF) {
                remove(i);
                continue;
            }
            i++;
        }
        classifyWallRows();
        return associated;
    }

    /** Out-of-view decay for one loop of {@code dtS}. */
    public void decay(double dtS, boolean auto, boolean ourHalfIsLowX, boolean cameraActive) {
        decay(dtS, auto, ourHalfIsLowX, cameraActive, false);
    }

    public void decay(double dtS, boolean auto, boolean ourHalfIsLowX, boolean cameraActive, boolean rearActive) {
        if (dtS <= 0.0) {
            return;
        }
        double keep = StrictMath.exp(-LN2 * (dtS / OUT_OF_VIEW_HALF_LIFE_S));
        int i = 0;
        while (i < n) {
            if (!(cameraActive && inView[FRONT][i] || rearActive && inView[REAR][i])) {
                boolean ourHalf = ourHalfIsLowX ? x[i] < StaticMap.MID_M : x[i] > StaticMap.MID_M;
                if (!(auto && ourHalf)) {
                    conf[i] *= keep;
                }
                sigma[i] = Math.max(sigma[i], Math.min(SIGMA_MAX_M, sigma[i] + SIGMA_GROWTH_MPS * dtS));
            }
            if (conf[i] < DROP_CONF) {
                remove(i);
                continue;
            }
            i++;
        }
    }

    /** Places the frame's detections; returns how many known tracks the merged blobs confirmed. */
    private int project(WebcamInputs f, double rx, double ry, double cosH, double sinH, double stampS) {
        int confirmed = 0;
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
            int parts = Math.max(1, Math.min(MAX_ROW, f.countEst[k]));
            double w = f.detW[k];
            double hgt = f.detH[k];
            if (!camera.pixelToFloorCs(f.detX[k], f.detY[k], r, rx, ry, cosH, sinH, xy)) {
                rejected++;
                continue;
            }
            double depth = camera.depthCs(xy[0], xy[1], r, rx, ry, cosH, sinH);
            // the short side is about one ball across
            double expect = depth > 1e-6 ? camera.fxPx() * 2.0 * r / depth : 0.0;
            double shortSide = Math.min(w, hgt);
            // a clump or a diagonal row is wider than one ball both ways
            boolean wide = shortSide > expect * (1.0 + SIZE_TOL);
            if (expect <= 0.0 || shortSide < expect * (1.0 - SIZE_TOL)
                    || wide && (parts == 1 || shortSide > expect * (parts + SIZE_TOL))) {
                rejected++;
                continue;
            }
            double ex = xy[0] - lens[0];
            double ey = xy[1] - lens[1];
            double range = Math.sqrt(ex * ex + ey * ey);
            if (range > RANGE_M[cam] * 1.5) {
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
            int known = wide ? confirmInside(f, k, KINDS[cls], parts, range, rx, ry, cosH, sinH, stampS) : 0;
            confirmed += known;
            // the box does not say where a wide clump's balls are: one at its center, if none is known there yet
            int shown = !wide ? parts : known > 0 ? 0 : 1;
            for (int p = 0; p < shown && m < MAX_SUB; p++) {
                double u = f.detX[k];
                double v = f.detY[k];
                if (shown > 1) {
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
                if (!StaticMap.ballPossible(xy[0], xy[1], FIELD_SLACK_M)) {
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
        return confirmed;
    }

    /**
     * Counts up to {@code parts} tracks of the blob's color that image inside its box as seen where they are: splitting
     * the box would drag them off their places. Returns how many.
     */
    private int confirmInside(WebcamInputs f, int k, BallKind want, int parts, double range, double rx, double ry,
                              double cosH, double sinH, double stampS) {
        double halfW = f.detW[k] / 2.0 + VIEW_MARGIN_PX;
        double halfH = f.detH[k] / 2.0 + VIEW_MARGIN_PX;
        double r = want == BallKind.POLLEN ? POLLEN_R_M : NECTAR_R_M;
        int done = 0;
        while (done < parts) {
            int best = -1;
            for (int t = 0; t < n; t++) {
                if (!matched[t] && kind[t] == want && (best < 0 || conf[t] > conf[best])
                        && camera.floorToPixelCs(x[t], y[t], r, rx, ry, cosH, sinH, uv)
                        && Math.abs(uv[0] - f.detX[k]) <= halfW && Math.abs(uv[1] - f.detY[k]) <= halfH) {
                    best = t;
                }
            }
            if (best < 0) {
                break;
            }
            matched[best] = true;
            seen(best, range, stampS);
            done++;
        }
        return done;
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
                    double gate = GATE_M + 2.0 * (cam == FRONT ? sigma[t] : Math.max(sigma[t], dSigma[d]));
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
        seen(t, dRange[d], nowS);
        if (group[t] < 0 && dGroup[d] >= 0) {
            group[t] = dGroup[d];
            shape[t] = dShape[d];
        }
    }

    /** One more frame shows track {@code t}, {@code range} from the lens. */
    private void seen(int t, double range, double nowS) {
        hits[t]++;
        misses[t] = 0;
        lastSeenS[t] = nowS;
        if (hits[t] >= 2) {
            conf[t] = Math.max(conf[t], CONF_CONFIRMED);
            conf[t] += 0.3 * (1.0 - conf[t]);
        } else {
            conf[t] = Math.max(conf[t], CONF_NEW);
        }
        if (range > RANGE_M[cam]) {
            conf[t] = Math.min(conf[t], CONF_HINT_CAP);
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
            open(t, dx[d], dy[d], dKind[d], CONF_NEW, dSigma[d], WorldView.SOURCE_SEEN, dGroup[d], dShape[d], nowS);
            hits[t] = 1;
            inView[cam][t] = true;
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
                || !camera.sees(uv[0], uv[1], VIEW_MARGIN_PX)) {
            return false;
        }
        double ex = x[i] - lens[0];
        double ey = y[i] - lens[1];
        double range2 = ex * ex + ey * ey;
        if (range2 > RANGE_M[cam] * RANGE_M[cam] * 1.69) {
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

    /**
     * Adds a prior track unless a track of that kind already sits within {@code sigmaM}. Returns its index, or -1
     * (full, or already covered).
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
        open(t, xM, yM, k, c, sigmaM, src, grp, shp, nowS);
        return t;
    }

    private void open(int t, double xM, double yM, BallKind k, double c, double sigmaM, int src, int grp, int shp,
                      double nowS) {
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
        inView[FRONT][t] = false;
        inView[REAR][t] = false;
        matched[t] = false;
    }

    /** Removes every track of source {@code src}. */
    public void removeSource(int src) {
        int i = 0;
        while (i < n) {
            if (source[i] == src) {
                remove(i);
            } else {
                i++;
            }
        }
    }

    /** The published tracks, most certain first, one int each: x and y in mm (13 bits each) and the kind. */
    public int pack(int[] to) {
        int k = 0;
        for (double least = CONF_CONFIRMED; least > 0.2; least -= 0.3) {
            for (int i = 0; i < n && k < to.length; i++) {
                if (confirmed(i) && conf[i] >= least && conf[i] < (least < CONF_CONFIRMED ? least + 0.3 : 2.0)) {
                    to[k++] = (int) Math.round(x[i] * 1000.0) << 15 | (int) Math.round(y[i] * 1000.0) << 2 | kind[i].ordinal();
                }
            }
        }
        return k;
    }

    /** Starts over from {@link #pack}'s {@code count} balls. */
    public void unpack(int[] from, int count, double nowS) {
        clear();
        for (int i = 0; i < count; i++) {
            int t = n++;
            open(t, (from[i] >> 15) * 1e-3, (from[i] >> 2 & 0x1fff) * 1e-3, BallKind.of(from[i] & 3), CONF_CONFIRMED,
                    MEAS_SIGMA_FLOOR_M, WorldView.SOURCE_SEEN, -1, WorldView.GROUP_SINGLE, nowS);
            hits[t] = 2;
        }
    }

    /** Removes every track under our robot: it pushed those balls aside or took them in. */
    public void removeUnder(double rx, double ry, double rh, double halfM) {
        double c = StrictMath.cos(rh);
        double s = StrictMath.sin(rh);
        int i = 0;
        while (i < n) {
            double ex = x[i] - rx;
            double ey = y[i] - ry;
            if (Math.abs(c * ex + s * ey) < halfM && Math.abs(c * ey - s * ex) < halfM) {
                remove(i);
            } else {
                i++;
            }
        }
    }

    /** Removes the track nearest (x, y) within {@code radiusM}, if any. */
    public void removeNearest(double xM, double yM, double radiusM) {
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
        if (best >= 0) {
            remove(best);
        }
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
            inView[FRONT][i] = inView[FRONT][last];
            inView[REAR][i] = inView[REAR][last];
            matched[i] = matched[last];
        }
        n = last;
    }

    /** Copies the published tracks (confirmed, or priors) into {@code out}. */
    public void publish(WorldTable out) {
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (!confirmed(i)) {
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

    private boolean confirmed(int i) {
        return hits[i] >= 2 || source[i] != WorldView.SOURCE_SEEN;
    }

    /** Tracks held, tentative ones included. */
    public int size() {
        return n;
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

    /** Sub-detections refused in the last frame. */
    public int rejected() {
        return rejected;
    }
}
