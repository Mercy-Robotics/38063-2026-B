package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.sim.SimTruth;

import java.util.SplittableRandom;

/**
 * The mouth roller takes a floor ball it touches: between the mouth's sides, with the shovel at STOW, the roller
 * turning in, room behind it, and the ball not leaving faster than the roller's grip can turn it back.
 */
public final class IntakeCapture {
    /** The roller holds a leaving ball over this travel (m): about half its reach past the axle. GUESS, 0.01 to 0.04. */
    static final double GRIP_TRAVEL_M = 0.02;
    static final double TOUCH_M = 0.001;
    static final double ROLLER_R_M = 0.5 * QbConfig.Intake.ROLLER_DIAMETER_M;
    /** Smallest inward roller surface speed that pulls a ball (m/s) [est]. */
    public static final double MIN_ROLLER_MPS = 0.5;
    /** Mouth half width (m): the roller's. */
    public static final double MOUTH_HALF_WIDTH_M = SimTruth.ROLLER_HALF_Y_M;
    /** The robot's half length (m): half the start box. */
    public static final double HALF_LENGTH_M = FieldPoints.ROBOT_LENGTH_MM / 2000.0;
    /** The mouth is open at shovel angles at or above this (deg; STOW 180, GATE 29) [VERIFY SHOVEL-v2]. */
    public static final double MOUTH_OPEN_ALPHA_DEG = 150.0;

    private final SplittableRandom rng;
    /** Captures and failed draws so far. */
    public int captured;
    public int missed;
    /** Share of touched balls it takes: 1, and a fault sets 0 ("Missed pickup"). */
    public double pCapture = 1.0;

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
        return fx >= SimTruth.ROLLER_X_M && fx <= touchX(b.radius()) + TOUCH_M && Math.abs(fy) <= MOUTH_HALF_WIDTH_M;
    }

    /** Where the roller first touches a ball of radius {@code rb} on the tiles: its center's robot-frame x (m). */
    public static double touchX(double rb) {
        double d = ROLLER_R_M + rb;
        double up = SimTruth.ROLLER_Z_M - rb;
        return SimTruth.ROLLER_X_M + Math.sqrt(d * d - up * up);
    }

    /** Out of a side skirt for a ball at robot-frame (fx, fy), with the mouth open: the direction and the depth. */
    static boolean outOfSkirt(double fx, double fy, double r, double[] out) {
        double a = Math.abs(fy);
        double ex = Math.max(0.0, fx - SimTruth.SKIRT_X_M);
        double ey = a - Math.max(SimTruth.SKIRT_Y_M, Math.min(HALF_LENGTH_M, a));
        double e = Math.sqrt(ex * ex + ey * ey);
        if (e >= r) {
            return false;
        }
        if (e > 1e-9) {
            out[0] = ex / e;
            out[1] = Math.signum(fy) * ey / e;
            out[2] = r - e;
        } else {                                         // in the thin skirt: out at the nearer face
            boolean in = a - SimTruth.SKIRT_Y_M < HALF_LENGTH_M - a;
            out[0] = 0.0;
            out[1] = in ? -Math.signum(fy) : Math.signum(fy);
            out[2] = r + Math.min(a - SimTruth.SKIRT_Y_M, HALF_LENGTH_M - a);
        }
        return true;
    }

    /** From the roller to a ball of radius {@code rb} at robot-frame x and height z (m; negative: pressed in). */
    static double rollerGap(double x, double z, double rb) {
        return Math.hypot(x - SimTruth.ROLLER_X_M, z - SimTruth.ROLLER_Z_M) - ROLLER_R_M - rb;
    }

    /** True when {@code b} can go in at the mouth as far as the roller. */
    static boolean openTo(Ball b, RobotTruth r) {
        return mouthOpen(r.shovelAlphaDeg()) && !b.missedCapture;
    }

    /** True when {@code b} is out of the front's reach: its next touch is a new one. */
    static boolean clear(Ball b, RobotTruth r) {
        double c = StrictMath.cos(r.headingRad());
        double s = StrictMath.sin(r.headingRad());
        double dx = b.x - r.xM();
        double dy = b.y - r.yM();
        return c * dx + s * dy > HALF_LENGTH_M + b.radius() + 0.02 || Math.abs(-s * dx + c * dy) > MOUTH_HALF_WIDTH_M;
    }

    /** How fast {@code b} moves out of the mouth, ahead of the robot (m/s). */
    static double leaving(Ball b, RobotTruth r) {
        double vx = b.vx - r.vxMps() + r.omegaRadPerS() * (b.y - r.yM());
        double vy = b.vy - r.vyMps() - r.omegaRadPerS() * (b.x - r.xM());
        return StrictMath.cos(r.headingRad()) * vx + StrictMath.sin(r.headingRad()) * vy;
    }

    /** Takes {@code b} if the roller that touches it can; a fault marks it until it is clear of the front. */
    boolean tryCapture(Ball b, RobotTruth r, IndexerPath path, long nowNs) {
        if (!mouthOpen(r.shovelAlphaDeg()) || r.intakeSurfaceMps() < MIN_ROLLER_MPS || b.missedCapture) {
            return false;
        }
        double v = Math.max(0.0, leaving(b, r));
        if (0.5 * b.massKg() * v * v > SimTruth.ROLLER_PULL_N * GRIP_TRAVEL_M) {
            return false;
        }
        b.takenBy(r);
        double s = Math.max(0.0, -b.offX);               // the path starts at the robot's front
        if (!path.canEnter(b.radius(), s)) {
            return false;
        }
        b.offX += s;
        if (pCapture < 1.0 && rng.nextDouble() >= pCapture) {
            b.missedCapture = true;
            missed++;
            return false;
        }
        path.enter(b, s, nowNs);
        b.captures++;
        captured++;
        return true;
    }
}
