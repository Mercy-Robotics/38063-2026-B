package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.io.LimelightInputs;

/**
 * Limelight frame bookkeeping (LOCALIZATION.md 8.3; ARCHITECTURE.md 21): which result is new ({@code frameKey}), both
 * capture-time forms, the frame's age, per-tag image size from the corners, and the counts the log shows (new frames,
 * duplicates, frames the loop missed). It never solves a pose; {@code TagUpdate} does.
 *
 * <pre>
 * HUB_STAMP:  t_cap = hubStampNs - (captureLatencyMs + targetingLatencyMs) 1e6 + trimMs 1e6
 * STALENESS:  t_cap = readNs - (stalenessMs + captureLatencyMs + targetingLatencyMs) 1e6 + trimMs 1e6
 * </pre>
 *
 * <p>
 * It is also the seam to the pinned {@link KineticPoseEstimator}'s setup ({@link #newEstimator}, {@link #configure}):
 * the estimator's builder takes FTC-frame inches and degrees per second, so the unit names live here, outside the SI
 * packages; {@code QbLocalizer} passes converted values and never names an inch or degree setter itself.
 * <p>
 * Pure Java; no allocation after construction ({@link #newEstimator} runs once, at INIT).
 */
public final class Vision {
    /** {@link #setTimeSource} values. */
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

    /** The capture-time form used ({@link #TIME_HUB_STAMP} or {@link #TIME_STALENESS}) and the trim (ms). */
    public void setTimeSource(int source, double trimMs) {
        timeSource = source == TIME_STALENESS ? TIME_STALENESS : TIME_HUB_STAMP;
        trimNs = (long) (trimMs * 1e6);
    }

    /** Forgets the last frame and the counts (a new OpMode). */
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

    /** The HUB_STAMP capture time of a result (ns). */
    public static long captureHubStampNs(LimelightInputs in, long trimNs) {
        return in.hubStampNs - (long) ((in.captureLatencyMs + in.targetingLatencyMs) * 1e6) + trimNs;
    }

    /** The STALENESS capture time of a result (ns). */
    public static long captureStalenessNs(LimelightInputs in, long trimNs) {
        return in.readNs - (long) ((in.stalenessMs + in.captureLatencyMs + in.targetingLatencyMs) * 1e6) + trimNs;
    }

    /** One loop: classifies this loop's result. Call once per loop, before any gate. */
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
            // frames the loop never saw: the gap in capture time over the frame period, less one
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

    /** This loop's result is a new frame (not a duplicate, Limelight connected). */
    public boolean newFrame() {
        return newFrame;
    }

    /** This loop's result has the same frame key as the last processed one. */
    public boolean duplicate() {
        return duplicate;
    }

    /** The capture time in the chosen form (ns). */
    public long captureNs() {
        return captureNs;
    }

    /** The other form (logged beside it, 8.3). */
    public long captureAltNs() {
        return captureAltNs;
    }

    /** The frame's age at its read (ns): {@code readNs - t_cap}; negative means captured after read (STALE, L7). */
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

    /** Tag {@code i}'s horizontal no-crosshair angle (rad, right positive). */
    public static double txRad(LimelightInputs in, int i) {
        return StrictMath.toRadians(in.txNcDeg[i]);
    }

    /** Tag {@code i}'s vertical no-crosshair angle (rad, up positive). */
    public static double tyRad(LimelightInputs in, int i) {
        return StrictMath.toRadians(in.tyNcDeg[i]);
    }

    /**
     * Tag {@code i}'s size across in the image (px): the mean of its two diagonals over sqrt(2), from the corners; NaN
     * when the corners are all zero (not reported).
     */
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

    /** The tag IDs the estimator accepts (30 to 45, Competition Manual TU13 9.9; built once). */
    private static int[] allowedIds(int first, int count) {
        int[] ids = new int[count];
        for (int i = 0; i < count; i++) {
            ids[i] = first + i;
        }
        return ids;
    }

    /**
     * Builds the fused-pose estimator (LOCALIZATION.md 16): "Fused", frame and vision frame "ftc", a 1.5 s buffer, the
     * allowed tags, the field bounds (half the field size each way plus a 2 in margin, S from {@code FieldConfig}, never a
     * literal), and {@code tunable(false)}: every gate value comes from {@link #configure}. {@code minArea} and
     * {@code minIntervalMs} stay 0 (off). Setup only (it allocates).
     *
     * @param halfFieldInches half the field size (in), from {@code FieldConfig.FIELD_SIZE_M}
     * @param firstTagId      the first HIVE tag ID
     * @param tagCount        the number of HIVE tags
     */
    public static KineticPoseEstimator newEstimator(double halfFieldInches, int firstTagId, int tagCount) {
        return new KineticPoseEstimator("Fused").frame("ftc").visionFrame("ftc").bufferSeconds(1.5)
                .allowedTags(allowedIds(firstTagId, tagCount)).fieldBounds(halfFieldInches, halfFieldInches, 2)
                .tunable(false);
    }

    /**
     * Pushes the estimator's gate values (each change of a shadowed {@code EST_*} tunable; LOCALIZATION.md 4, 17).
     *
     * @param mode {@code KineticPoseEstimator.SHADOW} or {@code APPLY}
     */
    public static void configure(KineticPoseEstimator est, int mode, double maxAgeMs, double maxJumpInches,
                                 int recoverFrames, double maxSpinDegPerSec, double maxSpeedInchesPerSec,
                                 double maxRangeInches, double odoStdInches, double odoStdRad) {
        est.mode(mode).maxAgeMs(maxAgeMs).maxJumpIn(maxJumpInches, recoverFrames).maxSpinDegPerSec(maxSpinDegPerSec)
                .maxSpeedInPerSec(maxSpeedInchesPerSec).maxRangeIn(maxRangeInches)
                .odometryStdDevs(odoStdInches, odoStdInches, odoStdRad);
    }
}
