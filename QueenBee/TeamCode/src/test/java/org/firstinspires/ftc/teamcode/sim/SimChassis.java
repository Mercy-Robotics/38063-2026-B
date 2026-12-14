package org.firstinspires.ftc.teamcode.sim;

/**
 * The chassis truth (ARCHITECTURE.md 19: truth kept apart from the sensors). Frame F: meters, radians, the heading
 * counterclockwise from +x; velocities in the field frame. Only plants and the truth sink read it; robot code never
 * does ({@code SimTruthIsolationTest}).
 */
public final class SimChassis {
    /** True pose, frame F. */
    public double xM;
    /** See {@link #xM}. */
    public double yM;
    /** True heading, radians, not wrapped (continuous through turns). */
    public double headingRad;
    /** True field-frame velocity, m/s. */
    public double vxMps;
    /** See {@link #vxMps}. */
    public double vyMps;
    /** True turn rate, rad/s (counterclockwise positive). */
    public double omegaRadPerS;
    /** Last step's field-frame acceleration, m/s^2 (for the IMU and the known-answer tests). */
    public double axMps2;
    /** See {@link #axMps2}. */
    public double ayMps2;

    /** Places the chassis at rest. */
    public void place(double xM, double yM, double headingRad) {
        this.xM = xM;
        this.yM = yM;
        this.headingRad = headingRad;
        vxMps = 0.0;
        vyMps = 0.0;
        omegaRadPerS = 0.0;
        axMps2 = 0.0;
        ayMps2 = 0.0;
    }

    /** Robot-frame forward velocity, m/s. */
    public double vForwardMps() {
        return StrictMath.cos(headingRad) * vxMps + StrictMath.sin(headingRad) * vyMps;
    }

    /** Robot-frame leftward velocity, m/s. */
    public double vLeftMps() {
        return -StrictMath.sin(headingRad) * vxMps + StrictMath.cos(headingRad) * vyMps;
    }

    /** Kinetic energy, J, for a mass and a yaw inertia (the energy known-answer test). */
    public double kineticEnergyJ(double massKg, double yawInertiaKgM2) {
        return 0.5 * massKg * (vxMps * vxMps + vyMps * vyMps) + 0.5 * yawInertiaKgM2 * omegaRadPerS * omegaRadPerS;
    }
}
