package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.ShotInputs;

/**
 * What the shot rig asks each loop (M4-PLAN.md 6, G17): given what the robot knows ({@link ShotRig.Known}) and this
 * loop's noisy {@link ShotInputs} (filled and validated by the rig; the target is the policy's to fill), decide where to
 * aim the turret, the hood and wheel targets, and whether to fire now.
 * <p>
 * Implementations: {@link OraclePolicy} (perfect knowledge, proves the rig) and, from CORE phase B, {@code SolverPolicy}
 * (the robot's {@code MovingShotSolver} and {@code FireGate}; {@code ShotSimGate.WIRED}). A policy other than the
 * oracle reads only {@link ShotRig.Known} and the inputs, never the rig's truth.
 */
public interface ShotPolicy {
    /** A short name for reports. */
    String name();

    /** Called at the start of each shot (a new ball at a new spot): drop warm starts and latches. */
    void reset(ShotRig.Known known);

    /** One rig loop: fill {@code out} (cleared by the rig before the call). */
    void decide(ShotRig.Known known, ShotInputs in, Decision out);

    /**
     * The truth outcome of a shot this policy fired (calibration shots, trims, refits; V3). A policy that learns does
     * it here; the default learns nothing.
     */
    default void onResult(ShotRig.ShotRecord rec) {
    }

    /** One loop's decision. Angles in radians, speeds in rad/s, SI throughout. */
    final class Decision {
        /** Turret target and its feedforward rate. */
        public double turretRad;
        public double turretRateRadPerS;
        public double hoodRad;
        /** Main-shaft speed target. */
        public double wheelRadPerS;
        /** True: send the gate command this loop. */
        public boolean fire;
        /** The policy's own P(make) for a shot fired now (NaN if it has none). */
        public double pMake;
        /** True if the policy has a feasible aim this loop. */
        public boolean feasible;
        /** The first blocking reason when not firing (a {@code FireReason} code, or -1), and its name. */
        public int reasonCode;
        public String reasonName;
        /** The policy's predicted crossing of the target plane for a shot fired now (NaN if none). */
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

        /** Copies the aim (not the fire flag) from another decision. */
        public void aimFrom(Decision o) {
            turretRad = o.turretRad;
            turretRateRadPerS = o.turretRateRadPerS;
            hoodRad = o.hoodRad;
            wheelRadPerS = o.wheelRadPerS;
        }
    }
}
