package org.firstinspires.ftc.teamcode.localization;

/** One update attempt: its source, whether it was accepted, and the correction it made. SI; {@link #clear} before each. */
public final class UpdateRecord {
    public static final int SOURCE_NONE = 0;
    public static final int SOURCE_TAG = 1;
    public static final int SOURCE_WALL = 2;
    public static final int SOURCE_ANCHOR = 3;
    public static final int SOURCE_IMU_HEADING = 4;
    public static final int SOURCE_FOLD = 5;
    public static final int SOURCE_RESEED = 6;
    public int source;
    public boolean accepted;
    public RejectReason reason = RejectReason.NONE;
    /** Degrees of freedom of the update (1, 2, or 3). */
    public int dof;
    /** The innovation (first axis). */
    public double nu;
    /** Squared Mahalanobis distance (NaN when not computed). */
    public double d2 = Double.NaN;
    /** The correction applied (m, m, rad). */
    public double dxM;
    public double dyM;
    public double dHRad;

    public void clear() {
        source = SOURCE_NONE;
        accepted = false;
        reason = RejectReason.NONE;
        dof = 0;
        nu = 0.0;
        d2 = Double.NaN;
        dxM = 0.0;
        dyM = 0.0;
        dHRad = 0.0;
    }

    public void reject(RejectReason r) {
        accepted = false;
        reason = r;
    }
}
