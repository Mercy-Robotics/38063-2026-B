package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.config.QbTuning;

import java.util.SplittableRandom;

/**
 * The intake mouth (TEST-PLAN.md 6.3 intake row): a floor ball whose center enters the capture zone in front of the
 * robot, with the mouth open (the shovel at STOW: GATE closes it since the visor retired, M5-PLAN.md G3), the roller
 * pulling in, and a relative speed under 1.5 m/s, is captured with probability 0.9 [est]: one draw per contact, so a
 * missed ball is pushed aside until it leaves the zone and comes back. A captured ball enters the path at the mouth when
 * the path has room.
 *
 * <p>Zone [est, VERIFY with the CAD]: from 30 mm inside the front face to one ball radius plus 20 mm past it, across
 * the mouth's half width.
 */
public final class IntakeCapture {
    /** Capture probability per contact [est, intake bench test M9]. */
    public static final double P_CAPTURE = 0.9;
    /** Largest ball speed relative to the mouth for a capture (m/s) [est]. */
    public static final double MAX_REL_MPS = 1.5;
    /** Smallest inward roller surface speed that pulls a ball (m/s) [est]. */
    public static final double MIN_ROLLER_MPS = 0.5;
    /** Mouth half width (m) [est, VERIFY with the CAD]. */
    public static final double MOUTH_HALF_WIDTH_M = 0.17;
    /** The robot's half length (m): half the start box. */
    public static final double HALF_LENGTH_M = FieldPoints.ROBOT_LENGTH_MM / 2000.0;
    /** The mouth is open at shovel angles at or above this (deg; STOW 180, GATE 29) [VERIFY SHOVEL-v2]. */
    public static final double MOUTH_OPEN_ALPHA_DEG = 150.0;

    private final SplittableRandom rng;
    /** Captures and failed draws so far. */
    public int captured;
    public int missed;
    /** Capture probability (a fault sets 0, TEST-PLAN.md 6.7 "Missed pickup"). */
    public double pCapture = P_CAPTURE;

    public IntakeCapture(long seed) {
        rng = new SplittableRandom(seed);
    }

    /** True when the mouth is open for a shovel angle. */
    public static boolean mouthOpen(double shovelAlphaDeg) {
        return shovelAlphaDeg >= MOUTH_OPEN_ALPHA_DEG;
    }

    /**
     * True when the floor ball {@code b} is in the capture zone (robot frame), given the robot pose.
     */
    public static boolean inZone(Ball b, RobotTruth r) {
        double c = StrictMath.cos(r.headingRad());
        double s = StrictMath.sin(r.headingRad());
        double dx = b.x - r.xM();
        double dy = b.y - r.yM();
        double fx = c * dx + s * dy;
        double fy = -s * dx + c * dy;
        return fx >= HALF_LENGTH_M - 0.03 && fx <= HALF_LENGTH_M + b.radius() + 0.02
                && Math.abs(fy) <= MOUTH_HALF_WIDTH_M;
    }

    /** Ball speed relative to the robot's front point (m/s). */
    static double relSpeed(Ball b, RobotTruth r) {
        double px = b.x - r.xM();
        double py = b.y - r.yM();
        double vx = r.vxMps() - r.omegaRadPerS() * py;
        double vy = r.vyMps() + r.omegaRadPerS() * px;
        return Math.hypot(b.vx - vx, b.vy - vy);
    }

    /**
     * Tries to capture {@code b} (a floor ball in the zone); returns true when it enters the path. A failed draw marks
     * it until it leaves the zone.
     */
    boolean tryCapture(Ball b, RobotTruth r, IndexerPath path, long nowNs) {
        if (!mouthOpen(r.shovelAlphaDeg()) || r.intakeSurfaceMps() < MIN_ROLLER_MPS || b.missedCapture) {
            return false;
        }
        if (relSpeed(b, r) > MAX_REL_MPS || !path.canEnter(b.radius())) {
            return false;
        }
        if (rng.nextDouble() >= pCapture) {
            b.missedCapture = true;
            missed++;
            return false;
        }
        path.enter(b, 0.0, nowNs);
        b.captures++;
        captured++;
        return true;
    }
}
