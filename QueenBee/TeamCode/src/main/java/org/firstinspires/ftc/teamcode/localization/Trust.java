package org.firstinspires.ftc.teamcode.localization;

/**
 * How far the best pose can be trusted (LOCALIZATION.md 7.5), from the covariance at the robot's current position, the
 * age of the last tag or anchor fix, and the Pinpoint state. The thresholds are {@code QbTuning.Loc.TRUST_*} [est, TUNE];
 * {@link #classify} is the one rule, so every reader agrees.
 */
public enum Trust {
    /** Position sigma (largest axis) and heading sigma inside their limits, and a tag or anchor fix in the window. */
    LOCKED,
    /** As LOCKED, but the last tag or anchor fix is older than the window. */
    COASTING,
    /** Position sigma or heading sigma over its LOCKED limit. */
    UNCERTAIN,
    /** Position sigma over the LOST limit, the Pinpoint lost, or no seed. */
    LOST;

    /** True for LOCKED and COASTING: paths may run (LOCALIZATION.md 6.2 "paths resume only at LOCKED or COASTING"). */
    public boolean pathsAllowed() {
        return this == LOCKED || this == COASTING;
    }

    /**
     * The LOCALIZATION.md 7.5 rule.
     *
     * @param posSigmaM     position sigma along the worst axis (m), from the 2 x 2 position covariance
     * @param headSigmaRad  heading sigma (rad)
     * @param fixAgeS       seconds since the last accepted tag or anchor fix (infinite if none)
     * @param lost          the Pinpoint is lost (6.2) or there is no seed
     * @param lockedPosM    LOCKED position limit (m; 0.050 [est])
     * @param lockedHeadRad LOCKED heading limit (rad; 1.5 deg [est])
     * @param fixWindowS    LOCKED fix window (s; 5 [est])
     * @param lostPosM      LOST position limit (m; 0.300 [est])
     */
    public static Trust classify(double posSigmaM, double headSigmaRad, double fixAgeS, boolean lost,
                                 double lockedPosM, double lockedHeadRad, double fixWindowS, double lostPosM) {
        if (lost || !(posSigmaM <= lostPosM)) {
            return LOST; // a NaN sigma is LOST too
        }
        if (!(posSigmaM <= lockedPosM) || !(headSigmaRad <= lockedHeadRad)) {
            return UNCERTAIN;
        }
        return fixAgeS <= fixWindowS ? LOCKED : COASTING;
    }
}
