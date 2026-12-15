package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The M1 step 5 (G14), kept in the test tree as the reference model: {@code QbLocalizerTest} checks that
 * {@code QbLocalizer} with every fusion source off equals it bit for bit (M3-PLAN.md 1.1). {@code Robot} runs
 * {@code QbLocalizer} since M3 phase B. The field pose from the Pinpoint and a seed offset. Field frame = Pedro's, in
 * meters and radians.
 * <p>
 * Auto-spin rules applied here (AUTO-SPIN.md 6.1 and 8; LOCALIZATION.md 6.1): <b>the start pose lives in the offset,
 * never in a device write</b> (nothing here or in M1 writes the Pinpoint); a seed is taken only from a READY, finite
 * reading, and the loop it lands on is marked ({@link #seededThisLoop()}) so no path starts on the loop the pose was
 * seeded; a reading that is not READY, not connected, or not finite is never used: the last pose is held, the held
 * velocity is zeroed (nothing may act on a stale speed), and {@link #usedThisLoop()} is false, so {@code Robot} marks the
 * pose not trusted and {@code PedroBridge} holds zero power. The full odometry guard, start assert, and heading gate are
 * M3.
 */
public final class OdometryOnlyPose {
    private static final double M_PER_MM = 0.001;

    private boolean seedPending;
    private double seedXM;
    private double seedYM;
    private double seedHeadingRad;
    private boolean seeded;
    private double offXM;
    private double offYM;
    private double offHeadingRad;
    private double offCos = 1.0;
    private double offSin;
    private long seededLoop = -1;
    private boolean seededThisLoop;
    private boolean usedThisLoop;

    private double xM;
    private double yM;
    private double headingRad;
    private double vxMPerS;
    private double vyMPerS;
    private double omegaRadPerS;

    /** Seeds the field pose at the next READY reading (the offset absorbs it; the device is never written). */
    public void requestSeed(double xMeters, double yMeters, double headingRadians) {
        seedPending = true;
        seedXM = xMeters;
        seedYM = yMeters;
        seedHeadingRad = headingRadians;
    }

    /** A new OpMode with no seed. */
    public void reset() {
        seedPending = false;
        seeded = false;
        offXM = 0.0;
        offYM = 0.0;
        offHeadingRad = 0.0;
        offCos = 1.0;
        offSin = 0.0;
        seededLoop = -1;
        seededThisLoop = false;
        usedThisLoop = false;
    }

    public void update(OdometryInputs odo, LoopContext ctx) {
        seededThisLoop = false;
        usedThisLoop = false;
        double ox = odo.xMm * M_PER_MM;
        double oy = odo.yMm * M_PER_MM;
        double oh = odo.headingRad;
        if (!odo.connected || odo.status != OdometryInputs.Status.READY || !finite(ox) || !finite(oy) || !finite(oh)) {
            vxMPerS = 0.0; // hold the last pose; a held speed is not a measurement
            vyMPerS = 0.0;
            omegaRadPerS = 0.0;
            return;
        }
        if (seedPending) {
            offHeadingRad = Angles.normalize(seedHeadingRad - oh);
            offCos = StrictMath.cos(offHeadingRad);
            offSin = StrictMath.sin(offHeadingRad);
            offXM = seedXM - (offCos * ox - offSin * oy);
            offYM = seedYM - (offSin * ox + offCos * oy);
            seedPending = false;
            seeded = true;
            seededLoop = ctx.loopIndex;
            seededThisLoop = true;
        }
        xM = offXM + offCos * ox - offSin * oy;
        yM = offYM + offSin * ox + offCos * oy;
        headingRad = Angles.normalize(oh + offHeadingRad);
        double vx = odo.vxMmPerS * M_PER_MM;
        double vy = odo.vyMmPerS * M_PER_MM;
        if (finite(vx) && finite(vy) && finite(odo.omegaRadPerS)) {
            vxMPerS = offCos * vx - offSin * vy;
            vyMPerS = offSin * vx + offCos * vy;
            omegaRadPerS = odo.omegaRadPerS;
        }
        usedThisLoop = true;
    }

    /** True once seeded in this OpMode (before that the pose is the raw Pinpoint frame and not valid). */
    public boolean valid() {
        return seeded;
    }

    /** True on the loop the seed landed (no path may start on it). */
    public boolean seededThisLoop() {
        return seededThisLoop;
    }

    /** Loop index of the seed, or -1. */
    public long seededLoop() {
        return seededLoop;
    }

    /** True when this loop's reading was used (READY and finite); false means the pose was held. */
    public boolean usedThisLoop() {
        return usedThisLoop;
    }

    public double xM() {
        return xM;
    }

    public double yM() {
        return yM;
    }

    public double headingRad() {
        return headingRad;
    }

    public double vxMPerS() {
        return vxMPerS;
    }

    public double vyMPerS() {
        return vyMPerS;
    }

    public double omegaRadPerS() {
        return omegaRadPerS;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
