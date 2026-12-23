package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.io.LimelightInputs;

/**
 * Limelight frame bookkeeping: which result is new, its capture time in both forms, its age, tag sizes, and the counts
 * for the log. It never solves a pose. It also holds the setup of {@link KineticPoseEstimator}, whose API is in inches
 * and degrees.
 */
public final class Vision {
    /** Capture time from the hub's receive stamp, or from the read time less the reported staleness. */
    public static final int TIME_HUB_STAMP = 0;
    public static final int TIME_STALENESS = 1;

    private int timeSource = TIME_HUB_STAMP;
    private long trimNs;

    private boolean haveKey;
    private long lastKey;
    private boolean duplicate;
    private boolean newFrame;
    private long captureNs;
    private long captureAltNs;
    private long frames;
    private long duplicates;
    private long missed;
    private double meanFrameNs;
    private long lastNewReadNs;
    private long lastNewCaptureNs;

    public void setTimeSource(int source, double trimMs) {
        timeSource = source == TIME_STALENESS ? TIME_STALENESS : TIME_HUB_STAMP;
        trimNs = (long) (trimMs * 1e6);
    }

    /** A new OpMode. */
    public void clear() {
        haveKey = false;
        lastKey = 0L;
        duplicate = false;
        newFrame = false;
        captureNs = 0L;
        captureAltNs = 0L;
        frames = 0L;
        duplicates = 0L;
        missed = 0L;
        meanFrameNs = 0.0;
        lastNewReadNs = 0L;
        lastNewCaptureNs = 0L;
    }

    public static long captureHubStampNs(LimelightInputs in, long trimNs) {
        return in.hubStampNs - (long) ((in.captureLatencyMs + in.targetingLatencyMs) * 1e6) + trimNs;
    }

    public static long captureStalenessNs(LimelightInputs in, long trimNs) {
        return in.readNs - (long) ((in.stalenessMs + in.captureLatencyMs + in.targetingLatencyMs) * 1e6) + trimNs;
    }

    /** Call once per loop, before any gate. */
    public void update(LimelightInputs in) {
        newFrame = false;
        duplicate = false;
        if (!in.connected) {
            return;
        }
        long a = captureHubStampNs(in, trimNs);
        long b = captureStalenessNs(in, trimNs);
        captureNs = timeSource == TIME_HUB_STAMP ? a : b;
        captureAltNs = timeSource == TIME_HUB_STAMP ? b : a;
        if (haveKey && in.frameKey == lastKey) {
            duplicate = true;
            duplicates++;
            return;
        }
        if (haveKey && lastNewCaptureNs != 0L && meanFrameNs > 0) {
            // frames the loop never saw: the capture-time gap over the frame period, less one
            double gap = (captureNs - lastNewCaptureNs) / meanFrameNs;
            if (gap > 1.5) {
                missed += (long) (gap - 0.5);
            }
        }
        if (haveKey && lastNewCaptureNs != 0L) {
            double dt = captureNs - lastNewCaptureNs;
            if (dt > 0) {
                meanFrameNs = meanFrameNs == 0.0 ? dt : Math.min(meanFrameNs, 0.9 * meanFrameNs + 0.1 * dt);
            }
        }
        haveKey = true;
        lastKey = in.frameKey;
        lastNewReadNs = in.readNs;
        lastNewCaptureNs = captureNs;
        newFrame = true;
        frames++;
    }

    public boolean newFrame() {
        return newFrame;
    }

    public boolean duplicate() {
        return duplicate;
    }

    public long captureNs() {
        return captureNs;
    }

    /** The other form, for the log. */
    public long captureAltNs() {
        return captureAltNs;
    }

    /** Negative means captured after the read: stale. */
    public long ageNs(LimelightInputs in) {
        return in.readNs - captureNs;
    }

    public long frames() {
        return frames;
    }

    public long duplicates() {
        return duplicates;
    }

    public long missed() {
        return missed;
    }

    /** Right positive. */
    public static double txRad(LimelightInputs in, int i) {
        return StrictMath.toRadians(in.txNcDeg[i]);
    }

    /** Up positive. */
    public static double tyRad(LimelightInputs in, int i) {
        return StrictMath.toRadians(in.tyNcDeg[i]);
    }

    /** The tag's size in the image (px): the mean diagonal over sqrt(2); NaN with no corners reported. */
    public static double tagSizePx(LimelightInputs in, int i) {
        int k = 4 * i;
        double x0 = in.cornerX[k];
        double y0 = in.cornerY[k];
        double x1 = in.cornerX[k + 1];
        double y1 = in.cornerY[k + 1];
        double x2 = in.cornerX[k + 2];
        double y2 = in.cornerY[k + 2];
        double x3 = in.cornerX[k + 3];
        double y3 = in.cornerY[k + 3];
        if (x0 == 0 && y0 == 0 && x1 == 0 && y1 == 0 && x2 == 0 && y2 == 0 && x3 == 0 && y3 == 0) {
            return Double.NaN;
        }
        double d1 = Math.sqrt((x2 - x0) * (x2 - x0) + (y2 - y0) * (y2 - y0));
        double d2 = Math.sqrt((x3 - x1) * (x3 - x1) + (y3 - y1) * (y3 - y1));
        return 0.5 * (d1 + d2) / Math.sqrt(2.0);
    }

    private static int[] allowedIds(int first, int count) {
        int[] ids = new int[count];
        for (int i = 0; i < count; i++) {
            ids[i] = first + i;
        }
        return ids;
    }

    /** Setup only; it allocates. {@code tunable(false)}: every gate value comes from {@link #configure}. */
    public static KineticPoseEstimator newEstimator(double halfFieldInches, int firstTagId, int tagCount) {
        return new KineticPoseEstimator("Fused").frame("ftc").visionFrame("ftc").bufferSeconds(1.5)
                .allowedTags(allowedIds(firstTagId, tagCount)).fieldBounds(halfFieldInches, halfFieldInches, 2)
                .tunable(false);
    }

    /** @param mode {@code KineticPoseEstimator.SHADOW} or {@code APPLY} */
    public static void configure(KineticPoseEstimator est, int mode, double maxAgeMs, double maxJumpInches,
                                 int recoverFrames, double maxSpinDegPerSec, double maxSpeedInchesPerSec,
                                 double maxRangeInches, double odoStdInches, double odoStdRad) {
        est.mode(mode).maxAgeMs(maxAgeMs).maxJumpIn(maxJumpInches, recoverFrames).maxSpinDegPerSec(maxSpinDegPerSec)
                .maxSpeedInPerSec(maxSpeedInchesPerSec).maxRangeIn(maxRangeInches)
                .odometryStdDevs(odoStdInches, odoStdInches, odoStdRad);
    }
}
