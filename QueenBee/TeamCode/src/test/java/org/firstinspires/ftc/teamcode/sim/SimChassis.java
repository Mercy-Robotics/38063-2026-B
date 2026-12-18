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

    // AUTONOMY.md 11.1 (lane D): contact from the sim arena, applied by the drive plant on its next step so the push
    // moves the chassis through the same integration the Pinpoint and the IMU read. Zero and unflagged without an arena.
    /** True while a contact change waits for the drive plant. */
    public boolean contactPending;
    /** Pending velocity change (field frame, m/s and rad/s). */
    public double contactDvx;
    /** See {@link #contactDvx}. */
    public double contactDvy;
    /** See {@link #contactDvx}. */
    public double contactDomega;
    /** Pending position correction (field frame, m and rad): the overlap the contact solver removes. */
    public double contactDx;
    /** See {@link #contactDx}. */
    public double contactDy;
    /** See {@link #contactDx}. */
    public double contactDheading;
    /** Contact changes applied so far (a count for the tests). */
    public long contactApplied;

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

    /**
     * Adds a contact change from the arena: a velocity change and a position correction (field frame), applied by the
     * drive plant on its next step as an acceleration over that step and a displacement inside it.
     */
    public void addContact(double dvx, double dvy, double domega, double dx, double dy, double dheading) {
        contactDvx += dvx;
        contactDvy += dvy;
        contactDomega += domega;
        contactDx += dx;
        contactDy += dy;
        contactDheading += dheading;
        contactPending = true;
    }

    /** Clears a pending contact change (the drive plant calls it once it applied the change). */
    public void clearContact() {
        contactDvx = 0.0;
        contactDvy = 0.0;
        contactDomega = 0.0;
        contactDx = 0.0;
        contactDy = 0.0;
        contactDheading = 0.0;
        contactPending = false;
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
