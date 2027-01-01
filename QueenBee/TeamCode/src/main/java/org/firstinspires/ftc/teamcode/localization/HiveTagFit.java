package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * Which tilt state a HIVE's tags fit, and the guard against following a tipping CELL.
 * <p>
 * Each state is tried on its own: the lens is first placed in x and y from the tags' horizontal angles in that state, and
 * then the vertical residuals are scored. With both CELLs in view the score is the difference of their mean residuals, so a
 * common pitch or range error cancels and only the tilt remains.
 */
final class HiveTagFit {
    /** States closer than this cannot be told apart. */
    private static final double MIN_GAP_RAD = StrictMath.toRadians(1.0);

    /** Plainly in view: this far inside the image's 42 by 54.5 deg, this near, and this square to the face. */
    private static final double PLAIN_X_RAD = StrictMath.toRadians(19.0);
    private static final double PLAIN_Y_RAD = StrictMath.toRadians(24.5);
    private static final double PLAIN_M = 2.8;
    private static final double PLAIN_COS = StrictMath.cos(StrictMath.toRadians(60.0));
    /** No tag reads this far off square. */
    private static final double UNREADABLE_COS = StrictMath.cos(StrictMath.toRadians(78.0));

    private final TagUpdate.Params p;
    private final CameraChain chain;
    private final CameraChain.CamPose cam = new CameraChain.CamPose();
    private final double[] pt3 = new double[3];
    private final double[] ang2 = new double[2];

    // the frame, and its tags no longer in use
    private LimelightInputs ll;
    private int n;
    final boolean[] dropped = new boolean[LimelightInputs.MAX_TAGS];
    private double x;
    private double y;
    private double h;
    private double turretRad;
    private double liftM;
    private long captureNs;

    /** The gap (rad) between the two states' predictions, left by the last {@link #score} call. */
    private double gap;

    /**
     * The creep guard. A CELL that starts to swing moves its tags a few mm per frame; with only that CELL in view the fit is
     * made against a pose the same tags keep pulling along, so it never fails. The net correction such frames make is
     * summed per HIVE with a leak.
     */
    private final double[] creepX = new double[2];
    private double suspectM;
    private final double[] creepY = new double[2];
    private final long[] creepNs = new long[2];
    private final long[] creepTips = new long[2];
    /**
     * The swing watch: with both CELLs in view the tilt, as a share of the gap between the states, against its slow
     * mean. A full CELL starts to swing too slowly for the state fit, which allows a third of the gap.
     */
    private double tilt;
    private final double[] smoothTilt = new double[2];
    private final double[] stillTilt = {Double.NaN, Double.NaN};
    private final long[] tiltNs = new long[2];
    private final int[] tiltFrames = new int[2];
    private final long[] swingNs = {Long.MIN_VALUE, Long.MIN_VALUE};
    private final int[] tiltState = {-1, -1};

    /** The HIVE whose single CELL fed this loop's frame, or -1. */
    private final boolean[] oneCell = new boolean[2];

    HiveTagFit(TagUpdate.Params params, CameraChain chain) {
        this.p = params;
        this.chain = chain;
    }

    void clear() {
        for (int i = 0; i < 2; i++) {
            creepX[i] = 0.0;
            creepY[i] = 0.0;
            creepNs[i] = 0L;
            creepTips[i] = 0L;
            tiltState[i] = -1;
        }
        oneCell[0] = false;
        oneCell[1] = false;
    }

    /** No frame yet this loop. */
    void beginLoop() {
        oneCell[0] = false;
        oneCell[1] = false;
    }

    /** Takes the first {@code n} tags of a frame, seen from the predicted pose at capture; returns the known tags. */
    int begin(LimelightInputs ll, int n, double x, double y, double h, double turretRad, double liftM, long captureNs) {
        this.ll = ll;
        this.n = n;
        this.x = x;
        this.y = y;
        this.h = h;
        this.turretRad = turretRad;
        this.liftM = liftM;
        this.captureNs = captureNs;
        int known = 0;
        for (int i = 0; i < n; i++) {
            dropped[i] = !TagMap.valid(ll.tagId[i]);
            if (!dropped[i]) {
                known++;
            }
        }
        return known;
    }

    boolean on(int i, int hive) {
        return !dropped[i] && TagMap.hiveOf(ll.tagId[i]) == hive;
    }

    /** Drops every tag of {@code hive}; returns how many. */
    int drop(int hive) {
        int count = 0;
        for (int i = 0; i < n; i++) {
            if (on(i, hive)) {
                dropped[i] = true;
                count++;
            }
        }
        return count;
    }

    /** Which CELLs of {@code hive} are in the kept tags: bit 1 audience, bit 2 rear. */
    int cells(int hive) {
        int cells = 0;
        for (int i = 0; i < n; i++) {
            if (on(i, hive)) {
                cells |= TagMap.cellOf(ll.tagId[i]) == TagMap.CELL_AUDIENCE ? 1 : 2;
            }
        }
        return cells;
    }

    /**
     * The {@code HiveModel.FIT_*} state of one HIVE's tags, or -1 when undecided.
     *
     * @param singleCellOk one CELL in view may decide (the position is known well)
     * @param believed     the confirmed state, or -1
     */
    int fitState(int hive, boolean singleCellOk, int believed) {
        if (!singleCellOk && cells(hive) != 3) {
            return -1;
        }
        boolean place = canPlaceLens(hive);
        // a confirmed state is tried first: when it fits, the other cannot (the limit is under half the gap)
        if (believed == HiveModel.FIT_AUD_UP || believed == HiveModel.FIT_REAR_UP) {
            double sb = score(hive, place, believed == HiveModel.FIT_AUD_UP);
            if (!Double.isNaN(sb) && gap >= MIN_GAP_RAD && sb < p.hiveFitShare * gap && p.hiveFitShare < 0.5) {
                return swings(hive, believed) ? HiveModel.FIT_NEITHER : believed;
            }
        }
        double scoreUp = score(hive, place, true);
        double gapUp = gap;
        double scoreRear = score(hive, place, false);
        if (Double.isNaN(scoreUp) || Double.isNaN(scoreRear) || gapUp < MIN_GAP_RAD) {
            return -1;
        }
        boolean upFits = scoreUp < p.hiveFitShare * gapUp;
        boolean rearFits = scoreRear < p.hiveFitShare * gapUp;
        if (upFits == rearFits) {
            return upFits ? -1 : HiveModel.FIT_NEITHER;
        }
        return upFits ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
    }

    /**
     * The tilt left its slow mean, which takes a new rest place, after a bump, by itself. One CELL cannot
     * show the tilt, so a swing seen with both counts on for the time it takes.
     */
    private boolean swings(int hive, int state) {
        if (tiltState[hive] != state) {
            tiltState[hive] = state;
            stillTilt[hive] = Double.NaN;
            swingNs[hive] = Long.MIN_VALUE;
        }
        if (cells(hive) != 3) {
            return swingNs[hive] != Long.MIN_VALUE && (captureNs - swingNs[hive]) * 1e-9 < p.swingS;
        }
        double dt = (captureNs - tiltNs[hive]) * 1e-9;
        tiltNs[hive] = captureNs;
        if (Double.isNaN(stillTilt[hive]) || dt > p.swingStillS) {
            stillTilt[hive] = tilt; // first seen, or from another place after a while: its error is not the last one's
            smoothTilt[hive] = tilt;
            tiltFrames[hive] = 0;
        }
        tiltFrames[hive]++;
        double first = 1.0 / tiltFrames[hive]; // a plain mean at first
        smoothTilt[hive] += Math.max(first, p.swingSmooth) * (tilt - smoothTilt[hive]);
        stillTilt[hive] += Math.max(first, dt / p.swingStillS) * (tilt - stillTilt[hive]);
        boolean swings = Math.abs(smoothTilt[hive] - stillTilt[hive]) > p.swingShare;
        swingNs[hive] = swings ? captureNs : Long.MIN_VALUE;
        return swings;
    }

    /**
     * From the pose given: the {@code believed} state would show at least two of this HIVE's tags plainly, and the other
     * none at all.
     */
    boolean onlyShowsWhen(int hive, boolean believed, double x, double y, double h, double turretRad, double liftM) {
        chain.cameraInField(x, y, h, turretRad, liftM, 0.0, cam);
        int plain = 0;
        for (int id = TagMap.ID_MIN; id <= TagMap.ID_MAX; id++) {
            if (TagMap.hiveOf(id) == hive) {
                plain += inView(id, believed, PLAIN_COS, PLAIN_M) ? 1 : 0;
                if (inView(id, !believed, UNREADABLE_COS, 2.0 * PLAIN_M)) {
                    return false;
                }
            }
        }
        return plain >= 2;
    }

    private boolean inView(int id, boolean audUp, double minCos, double maxM) {
        predict(id, audUp);
        double dx = cam.xM - pt3[0];
        double dy = cam.yM - pt3[1];
        double dz = cam.zM - pt3[2];
        double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
        TagMap.normal(id, audUp, pt3);
        return d <= maxM && dx * pt3[0] + dy * pt3[1] + dz * pt3[2] > minCos * d
                && Math.abs(ang2[0]) < PLAIN_X_RAD && Math.abs(ang2[1]) < PLAIN_Y_RAD;
    }

    /** Placing the lens needs two tags of one CELL a sticker apart: a horizontal baseline in either state. */
    private boolean canPlaceLens(int hive) {
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                if (on(i, hive) && on(j, hive) && TagMap.cellOf(ll.tagId[i]) == TagMap.cellOf(ll.tagId[j])
                        && TagMap.indexOnSticker(ll.tagId[i]) != TagMap.indexOnSticker(ll.tagId[j])) {
                    return true;
                }
            }
        }
        return false;
    }

    /** One state's fit score (rad; NaN when no tag can be predicted); leaves the state gap in {@link #gap}. */
    private double score(int hive, boolean place, boolean audUp) {
        chain.cameraInField(x, y, h, turretRad, liftM, 0.0, cam);
        if (place) {
            placeLens(hive, audUp);
        }
        double sumAud = 0;
        double sumRear = 0;
        double gapAud = 0;
        double gapRear = 0;
        int nAud = 0;
        int nRear = 0;
        for (int i = 0; i < n; i++) {
            if (!on(i, hive)) {
                continue;
            }
            int id = ll.tagId[i];
            double tThis = predict(id, audUp)[1];
            double tOther = predict(id, !audUp)[1];
            if (Double.isNaN(tThis) || Double.isNaN(tOther)) {
                continue;
            }
            double r = Vision.tyRad(ll, i) - tThis;
            if (TagMap.cellOf(id) == TagMap.CELL_AUDIENCE) {
                sumAud += r;
                gapAud += tThis - tOther;
                nAud++;
            } else {
                sumRear += r;
                gapRear += tThis - tOther;
                nRear++;
            }
        }
        if (nAud == 0 && nRear == 0) {
            gap = 0.0;
            return Double.NaN;
        }
        if (nAud > 0 && nRear > 0) {
            gap = Math.abs(gapAud / nAud - gapRear / nRear);
            tilt = (sumAud / nAud - sumRear / nRear) / gap;
            return Math.abs(sumAud / nAud - sumRear / nRear);
        }
        int m = nAud + nRear;
        gap = Math.abs((gapAud + gapRear) / m);
        return Math.abs((sumAud + sumRear) / m);
    }

    /** The image angles of a tag in one tilt state. */
    private double[] predict(int id, boolean audUp) {
        TagMap.center(id, audUp, pt3);
        CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
        return ang2;
    }

    /**
     * Moves {@code cam} in x and y (heading held) so the tags' predicted horizontal angles match the measured ones: 2 damped
     * Gauss-Newton steps over at most 2 tags per CELL.
     */
    private void placeLens(int hive, boolean audUp) {
        final double e = 1e-3;
        for (int it = 0; it < 2; it++) {
            double a11 = 0;
            double a12 = 0;
            double a22 = 0;
            double b1 = 0;
            double b2 = 0;
            int usedAud = 0;
            int usedRear = 0;
            for (int i = 0; i < n; i++) {
                if (!on(i, hive)) {
                    continue;
                }
                boolean aud = TagMap.cellOf(ll.tagId[i]) == TagMap.CELL_AUDIENCE;
                if ((aud ? usedAud : usedRear) >= 2) {
                    continue;
                }
                double t0 = predict(ll.tagId[i], audUp)[0];
                cam.xM += e;
                CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
                double tx = ang2[0];
                cam.xM -= e;
                cam.yM += e;
                CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
                double ty = ang2[0];
                cam.yM -= e;
                if (Double.isNaN(t0) || Double.isNaN(tx) || Double.isNaN(ty)) {
                    continue;
                }
                if (aud) {
                    usedAud++;
                } else {
                    usedRear++;
                }
                double jx = (tx - t0) / e;
                double jy = (ty - t0) / e;
                double r = Vision.txRad(ll, i) - t0;
                a11 += jx * jx;
                a12 += jx * jy;
                a22 += jy * jy;
                b1 += jx * r;
                b2 += jy * r;
            }
            double damp = 1e-3 * (a11 + a22); // Levenberg damping: the row seen end-on is nearly singular
            a11 += damp;
            a22 += damp;
            double det = a11 * a22 - a12 * a12;
            if (!(det > 0)) {
                return;
            }
            double dx = (a22 * b1 - a12 * b2) / det;
            double dy = (a11 * b2 - a12 * b1) / det;
            double step = Math.sqrt(dx * dx + dy * dy);
            if (!(step <= 0.5)) {
                if (!(step < Double.POSITIVE_INFINITY)) {
                    return;
                }
                dx *= 0.5 / step;
                dy *= 0.5 / step;
            }
            cam.xM += dx;
            cam.yM += dy;
        }
    }

    /** Leaks the creep sum to this frame's time; both CELLs in view or a new tip count clear it. */
    void creepStep(int hive, long tips) {
        if (cells(hive) != 3 && tips == creepTips[hive]) {
            if (creepNs[hive] != 0L && captureNs > creepNs[hive]) {
                double k = StrictMath.exp(-(captureNs - creepNs[hive]) * 1e-9 / Math.max(p.creepTauS, 1e-3));
                creepX[hive] *= k;
                creepY[hive] *= k;
            }
        } else {
            creepX[hive] = 0.0;
            creepY[hive] = 0.0;
            creepTips[hive] = tips;
        }
        creepNs[hive] = captureNs;
    }

    /** The HIVE turned out to be moving: the recent corrections its tags made are in doubt. */
    void suspect(int hive) {
        suspectM = Math.max(suspectM, Math.sqrt(creepX[hive] * creepX[hive] + creepY[hive] * creepY[hive]));
    }

    /** How far moving tags may have dragged the pose since the last call (m). */
    double takeSuspectM() {
        double m = suspectM;
        suspectM = 0.0;
        return m;
    }

    /** Remembers each HIVE with kept tags on one CELL only. */
    void noteSingleCell() {
        oneCell[0] = false;
        oneCell[1] = false;
        for (int i = 0; i < n; i++) {
            if (!dropped[i]) {
                int h = TagMap.hiveOf(ll.tagId[i]);
                oneCell[h] = cells(h) != 3;
            }
        }
    }

    /**
     * Adds the correction an accepted frame made. Over the limit, the HIVE is reported as fitting neither state, which opens
     * its mid-tip window.
     */
    void noteCorrection(double dx, double dy, HiveModel hives) {
        for (int i = 0; i < 2; i++) {
            if (!oneCell[i]) {
                continue;
            }
            oneCell[i] = false;
            creepX[i] += dx;
            creepY[i] += dy;
            if (Math.sqrt(creepX[i] * creepX[i] + creepY[i] * creepY[i]) > p.creepLimitM) {
                suspect(i);
                creepX[i] = 0.0;
                creepY[i] = 0.0;
                hives.reportFit(i, HiveModel.FIT_NEITHER, captureNs);
            }
        }
    }
}
