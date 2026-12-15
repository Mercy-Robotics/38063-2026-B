package org.firstinspires.ftc.teamcode.localization;

/**
 * One update attempt for the log and {@link DriftMeter} (LOCALIZATION.md 13.1): the source and face, accepted or the
 * {@link RejectReason}, the mode, {@code z}, {@code nu}, {@code d2}, the diagonal of {@code R}, the correction, and the
 * diagonal of {@code P} before and after. Tag records add the id mask, the solved pitch error, and both capture-time
 * forms. Plain fields, filled in place; {@link #clear} before each attempt. SI.
 */
public final class UpdateRecord {
    /** Sources. */
    public static final int SOURCE_NONE = 0;
    public static final int SOURCE_TAG = 1;
    public static final int SOURCE_WALL = 2;
    public static final int SOURCE_ANCHOR = 3;
    public static final int SOURCE_IMU_HEADING = 4;
    public static final int SOURCE_FOLD = 5;
    public static final int SOURCE_RESEED = 6;
    /** Tag modes. */
    public static final int MODE_NONE = 0;
    public static final int MODE_FULL = 1;
    public static final int MODE_XY = 2;

    public int source;
    /** Wall face ({@code WallSensorInputs.FRONT} ...), or the anchor station ordinal; -1 otherwise. */
    public int face = -1;
    public boolean accepted;
    public RejectReason reason = RejectReason.NONE;
    public int mode;
    /** Dof of the update (1, 2, or 3). */
    public int dof;
    /** The measurement (first axis) and its innovation. */
    public double z;
    public double nu;
    /** Second axis (two-row updates). */
    public double z2;
    public double nu2;
    /** Squared Mahalanobis distance (NaN when not computed). */
    public double d2 = Double.NaN;
    /** Diagonal of R (m^2, m^2, rad^2). */
    public double rX;
    public double rY;
    public double rH;
    /** The correction applied (m, m, rad). */
    public double dxM;
    public double dyM;
    public double dHRad;
    /** Diagonal of P before and after. */
    public double pXBefore;
    public double pYBefore;
    public double pHBefore;
    public double pXAfter;
    public double pYAfter;
    public double pHAfter;
    /** Tag records: the ids that fed the fix (bit i = id 30 + i), the solved pitch error, the tag count. */
    public int tagMask;
    public double dPitchRad;
    public int tagCount;
    /** Tag records: capture time (the chosen form) and the other form (8.3), ns. */
    public long captureNs;
    public long captureAltNs;
    /** The estimator's decision code (-1 when not asked). */
    public int estDecision = -1;
    /** The loop index the record belongs to. */
    public long loop;

    /** Back to an empty record. */
    public void clear() {
        source = SOURCE_NONE;
        face = -1;
        accepted = false;
        reason = RejectReason.NONE;
        mode = MODE_NONE;
        dof = 0;
        z = 0.0;
        nu = 0.0;
        z2 = 0.0;
        nu2 = 0.0;
        d2 = Double.NaN;
        rX = 0.0;
        rY = 0.0;
        rH = 0.0;
        dxM = 0.0;
        dyM = 0.0;
        dHRad = 0.0;
        pXBefore = 0.0;
        pYBefore = 0.0;
        pHBefore = 0.0;
        pXAfter = 0.0;
        pYAfter = 0.0;
        pHAfter = 0.0;
        tagMask = 0;
        dPitchRad = 0.0;
        tagCount = 0;
        captureNs = 0L;
        captureAltNs = 0L;
        estDecision = -1;
        loop = 0L;
    }

    /** Copies every field from {@code o}. */
    public void copyFrom(UpdateRecord o) {
        source = o.source;
        face = o.face;
        accepted = o.accepted;
        reason = o.reason;
        mode = o.mode;
        dof = o.dof;
        z = o.z;
        nu = o.nu;
        z2 = o.z2;
        nu2 = o.nu2;
        d2 = o.d2;
        rX = o.rX;
        rY = o.rY;
        rH = o.rH;
        dxM = o.dxM;
        dyM = o.dyM;
        dHRad = o.dHRad;
        pXBefore = o.pXBefore;
        pYBefore = o.pYBefore;
        pHBefore = o.pHBefore;
        pXAfter = o.pXAfter;
        pYAfter = o.pYAfter;
        pHAfter = o.pHAfter;
        tagMask = o.tagMask;
        dPitchRad = o.dPitchRad;
        tagCount = o.tagCount;
        captureNs = o.captureNs;
        captureAltNs = o.captureAltNs;
        estDecision = o.estDecision;
        loop = o.loop;
    }

    /** Sets the refusal and marks the record not accepted. */
    public void reject(RejectReason r) {
        accepted = false;
        reason = r;
    }
}
