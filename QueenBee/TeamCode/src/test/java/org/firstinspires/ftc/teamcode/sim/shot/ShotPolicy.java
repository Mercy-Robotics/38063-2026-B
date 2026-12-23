package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.ShotInputs;

/**
 * Decides each rig loop where to aim and whether to fire. Only {@link OraclePolicy} may read the rig's truth; others
 * read {@link ShotRig.Known} and the inputs.
 */
public interface ShotPolicy {
    String name();

    /** A new ball at a new spot: drop warm starts and latches. */
    void reset(ShotRig.Known known);

    /** Filled and validated by the rig each loop, except the target. */
    ShotInputs inputs();

    /** One rig loop; {@code out} is cleared before the call. */
    void decide(ShotRig.Known known, ShotInputs in, Decision out);

    /** The truth outcome of a fired shot, for a policy that learns. */
    default void onResult(ShotRig.ShotRecord rec) {
    }

    /** Radians and rad/s. */
    final class Decision {
        public double turretRad;
        public double turretRateRadPerS;
        public double hoodRad;
        /** Main shaft. */
        public double wheelRadPerS;
        public boolean fire;
        /** NaN if the policy has none. */
        public double pMake;
        public boolean feasible;
        /** The first blocking reason when not firing (a {@code FireReason} code, or -1). */
        public int reasonCode;
        public String reasonName;
        /** The predicted crossing of the target plane; NaN if none. */
        public double predX;
        public double predY;
        public double predZ;

        public void clear() {
            fire = false;
            pMake = Double.NaN;
            feasible = false;
            reasonCode = -1;
            reasonName = "";
            predX = Double.NaN;
            predY = Double.NaN;
            predZ = Double.NaN;
        }
    }
}
