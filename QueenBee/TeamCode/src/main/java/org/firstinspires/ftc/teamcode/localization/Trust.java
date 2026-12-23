package org.firstinspires.ftc.teamcode.localization;

/** How far the best pose can be trusted. */
public enum Trust {
    /** Position sigma (largest axis) and heading sigma inside their limits, and a tag or anchor fix in the window. */
    LOCKED,
    /** As LOCKED, but the last tag or anchor fix is older than the window. */
    COASTING,
    /** Position sigma or heading sigma over its LOCKED limit. */
    UNCERTAIN,
    /** Position sigma over the LOST limit, the Pinpoint lost, or no seed. */
    LOST;

    /** Paths may run. */
    public boolean pathsAllowed() {
        return this == LOCKED || this == COASTING;
    }

    /**
     * The one trust rule.
     *
     * @param posSigmaM position sigma along the worst axis
     * @param fixAgeS   seconds since the last accepted tag or anchor fix (infinite if none)
     * @param lost      the Pinpoint is lost or there is no seed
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
