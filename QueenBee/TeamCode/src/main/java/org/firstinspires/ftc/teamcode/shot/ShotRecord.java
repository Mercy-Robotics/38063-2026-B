package org.firstinspires.ftc.teamcode.shot;

/** One practice shot with a known result, for {@link ShotTrim#addRecord}. */
public final class ShotRecord {
    public static final int RESULT_NONE = 0;
    public static final int RESULT_MADE = 1;
    public static final int RESULT_MISS = 2;

    public final ShotSolution solution = new ShotSolution();
    public int result;
    /** Seen offset from the predicted crossing (m): lateral, then up. NaN when not measured. */
    public double seenLatM = Double.NaN;
    public double seenVertM = Double.NaN;
}
