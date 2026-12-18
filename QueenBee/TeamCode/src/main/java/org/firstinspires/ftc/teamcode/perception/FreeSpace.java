package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;

/**
 * The webcam's free-space scan as rays on the floor (AUTONOMY.md 4.2, 5.3 step 5): per column bin, the lowest non-floor,
 * non-ball pixel row ({@code WebcamInputs.freeRowPx}) projected to the floor with the pose at capture time. A bin is a
 * ray from the lens to its end point; the end is an obstacle ({@link #hit}) unless the static map explains it (a wall,
 * the HIVE frame, a FLOWER, tape) or it lies beyond {@link #MAX_RANGE_M}. Adjacent hit bins at about the same range form
 * a cluster; a cluster wide enough to be a robot becomes a robot observation (its center pushed back by half a robot
 * from the near face). Pure, allocation-free.
 */
public final class FreeSpace {
    public static final int BINS = WebcamInputs.FREE_BINS;
    /** Farthest end point used (m); beyond it the ray is free up to here and says nothing more. */
    public static final double MAX_RANGE_M = 2.6;
    /** Adjacent bins whose end points differ by less than this are one obstacle. */
    public static final double CLUSTER_JUMP_M = 0.30;
    /** A cluster at least this wide across the view is a robot (the manual's smallest face is still wider). */
    public static final double MIN_ROBOT_WIDTH_M = 0.12;
    /** From the near face to the robot center: between half an 18 in side (0.23) and half its diagonal (0.32) [est]. */
    public static final double ROBOT_HALF_DEPTH_M = 0.25;
    /** Static-map pad around obstacle points. */
    public static final double STATIC_PAD_M = 0.08;
    /** Robot observations per frame at most. */
    public static final int MAX_OBS = 4;

    private final CameraModel camera;
    // Per bin.
    private final boolean[] valid = new boolean[BINS];
    private final boolean[] hit = new boolean[BINS];
    private final double[] endX = new double[BINS];
    private final double[] endY = new double[BINS];
    private final double[] range = new double[BINS];
    private double lensX;
    private double lensY;
    // Robot observations.
    private int obsCount;
    private final double[] obsX = new double[MAX_OBS];
    private final double[] obsY = new double[MAX_OBS];
    private final double[] obsSigma = new double[MAX_OBS];
    private final int[] obsBinLo = new int[MAX_OBS];
    private final int[] obsBinHi = new int[MAX_OBS];
    /** {@code TrackKind} ordinal of a sign seen on the observation, or -1. */
    private final int[] obsKind = new int[MAX_OBS];
    private final double[] xy = new double[2];
    private final double[] lens = new double[2];

    public FreeSpace(CameraModel camera) {
        this.camera = camera;
    }

    /** Projects one frame's scan with the capture pose. False when the frame has no valid scan. */
    public boolean scan(WebcamInputs f, double rx, double ry, double cosH, double sinH) {
        obsCount = 0;
        camera.lensCs(rx, ry, cosH, sinH, lens);
        lensX = lens[0];
        lensY = lens[1];
        if (!f.freeValid) {
            for (int b = 0; b < BINS; b++) {
                valid[b] = false;
                hit[b] = false;
            }
            return false;
        }
        double horizon = camera.horizonRowPx();
        double topRow = Math.max(0.0, horizon + 2.0);
        for (int b = 0; b < BINS; b++) {
            double u = (b + 0.5) * CameraModel.WIDTH_PX / BINS;
            double row = f.freeRowPx[b];
            boolean obstacle = row >= 0.0;
            double v = obstacle ? row + 0.5 : topRow;
            if (v <= horizon + 1.0 || !camera.pixelToFloorCs(u, v, 0.0, rx, ry, cosH, sinH, xy)) {
                valid[b] = false;
                hit[b] = false;
                continue;
            }
            double ex = xy[0] - lensX;
            double ey = xy[1] - lensY;
            double r = Math.sqrt(ex * ex + ey * ey);
            boolean isHit = obstacle;
            if (r > MAX_RANGE_M) {
                double s = MAX_RANGE_M / r;
                xy[0] = lensX + ex * s;
                xy[1] = lensY + ey * s;
                r = MAX_RANGE_M;
                isHit = false;
            }
            if (isHit && (StaticMap.explainsObstacle(xy[0], xy[1], STATIC_PAD_M)
                    || !StaticMap.insideField(xy[0], xy[1], 0.0))) {
                isHit = false;
            }
            valid[b] = true;
            hit[b] = isHit;
            endX[b] = xy[0];
            endY[b] = xy[1];
            range[b] = r;
        }
        cluster();
        return true;
    }

    private void cluster() {
        int b = 0;
        while (b < BINS && obsCount < MAX_OBS) {
            if (!valid[b] || !hit[b]) {
                b++;
                continue;
            }
            int lo = b;
            int hi = b;
            while (hi + 1 < BINS && valid[hi + 1] && hit[hi + 1]
                    && Math.abs(range[hi + 1] - range[hi]) < CLUSTER_JUMP_M) {
                hi++;
            }
            double wx = endX[hi] - endX[lo];
            double wy = endY[hi] - endY[lo];
            double width = Math.sqrt(wx * wx + wy * wy);
            if (width >= MIN_ROBOT_WIDTH_M || hi - lo >= 2) {
                double sx = 0.0;
                double sy = 0.0;
                double sr = 0.0;
                for (int k = lo; k <= hi; k++) {
                    sx += endX[k];
                    sy += endY[k];
                    sr += range[k];
                }
                int cnt = hi - lo + 1;
                double mx = sx / cnt;
                double my = sy / cnt;
                double dx = mx - lensX;
                double dy = my - lensY;
                double d = Math.sqrt(dx * dx + dy * dy);
                if (d > 1e-6) {
                    mx += dx / d * ROBOT_HALF_DEPTH_M;
                    my += dy / d * ROBOT_HALF_DEPTH_M;
                }
                double meanRange = sr / cnt;
                obsX[obsCount] = mx;
                obsY[obsCount] = my;
                obsSigma[obsCount] = 0.08 + 0.04 * meanRange;
                obsBinLo[obsCount] = lo;
                obsBinHi[obsCount] = hi;
                obsKind[obsCount] = -1;
                obsCount++;
            }
            b = hi + 1;
        }
    }

    /**
     * Adds a robot observation from elsewhere (a ROBOT SIGN with no obstacle cluster under it). False when full.
     */
    public boolean addObservation(double xM, double yM, double sigmaM, int kindOrdinal, int bin) {
        if (obsCount >= MAX_OBS) {
            return false;
        }
        obsX[obsCount] = xM;
        obsY[obsCount] = yM;
        obsSigma[obsCount] = sigmaM;
        obsBinLo[obsCount] = bin;
        obsBinHi[obsCount] = bin;
        obsKind[obsCount] = kindOrdinal;
        obsCount++;
        return true;
    }

    /** The observation whose bins cover {@code bin}, or -1. */
    public int observationAtBin(int bin) {
        for (int i = 0; i < obsCount; i++) {
            if (bin >= obsBinLo[i] && bin <= obsBinHi[i]) {
                return i;
            }
        }
        return -1;
    }

    public void setObservationKind(int i, int kindOrdinal) {
        obsKind[i] = kindOrdinal;
    }

    public boolean valid(int b) {
        return valid[b];
    }

    public boolean hit(int b) {
        return hit[b];
    }

    public double endX(int b) {
        return endX[b];
    }

    public double endY(int b) {
        return endY[b];
    }

    public double range(int b) {
        return range[b];
    }

    public double lensX() {
        return lensX;
    }

    public double lensY() {
        return lensY;
    }

    public int observationCount() {
        return obsCount;
    }

    public double obsX(int i) {
        return obsX[i];
    }

    public double obsY(int i) {
        return obsY[i];
    }

    public double obsSigma(int i) {
        return obsSigma[i];
    }

    public int obsKind(int i) {
        return obsKind[i];
    }

    public CameraModel camera() {
        return camera;
    }
}
