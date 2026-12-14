package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.QbTuning.DriveAccel;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * TeleOp acceleration and braking cap (decision 11, old-biobuzz-review M4). The commanded chassis velocity (as a fraction of
 * full power) is slew-limited IN THE FIELD FRAME: the robot-frame command is turned into the field frame with the heading,
 * the (x, y) vector may change by at most {@code cap x g x dt / FULL_POWER_SPEED_MPS} per loop in any direction, and the result
 * is turned back with the heading. Spinning while translating at a constant field velocity therefore is not limited (the
 * center of mass does not accelerate), while speeding up, braking, and reversing all stay under the cap.
 * <p>
 * The cap is interpolated linearly with the lift height: {@link DriveAccel#CAP_LIFT_DOWN_G} to {@link DriveAccel#CAP_LIFT_UP_G}
 * while speeding up, and {@link DriveAccel#BRAKE_CAP_LIFT_DOWN_G} to {@link DriveAccel#BRAKE_CAP_LIFT_UP_G} when the change opposes
 * the current velocity (braking). The turn command has its own slew ({@link DriveAccel#TURN_SLEW_PER_SEC}). Releasing the sticks
 * ramps the command to zero at the braking cap instead of stopping the wheels at once: from about 1.5 m/s at 0.328 g that takes
 * about 0.47 s and 0.35 m (14 in) [calc], against roughly 0.12 to 0.19 m with the wheels locked in BRAKE. Pure Java.
 */
@PortedFrom("skeleton:logic/drive/AccelLimiter.java")
public final class AccelLimiter {
    /** The limited command in the field frame (x, y) and the turn. */
    private double vx;
    private double vy;
    private double turn;
    private double heading;
    private double lastSec = Double.NaN;

    private static double lerp(double down, double up, double liftFraction) {
        double f = Math.max(0.0, Math.min(1.0, Double.isNaN(liftFraction) ? 1.0 : liftFraction));
        return down + (up - down) * f;
    }

    /** The acceleration cap (g) at a lift height fraction (0 = on the lower stop, 1 = fully raised; clamped; NaN = raised). */
    public static double capG(double liftFraction) {
        return lerp(DriveAccel.CAP_LIFT_DOWN_G, DriveAccel.CAP_LIFT_UP_G, liftFraction);
    }

    /** The braking cap (g) at a lift height fraction. */
    public static double brakeCapG(double liftFraction) {
        return lerp(DriveAccel.BRAKE_CAP_LIFT_DOWN_G, DriveAccel.BRAKE_CAP_LIFT_UP_G, liftFraction);
    }

    /** The largest change of the power vector allowed in {@code dtSec} at {@code capG}. */
    public static double maxStep(double capG, double dtSec) {
        return capG * DriveAccel.G_MPS2 * dtSec / DriveAccel.FULL_POWER_SPEED_MPS;
    }

    /**
     * One loop. {@code liftFraction} is the lift height over its raised height (use 1 when the lift height is unknown: the safe
     * side); {@code headingRad} is the robot's field heading. Returns the limited robot-frame {forward, left, turn}.
     */
    public double[] limit(double wantFwd, double wantLeft, double wantTurn, double liftFraction, double headingRad,
                          double nowSec) {
        double dt = Double.isNaN(lastSec) ? 0.0 : Math.max(0.0, Math.min(DriveAccel.MAX_DT_SEC, nowSec - lastSec));
        lastSec = nowSec;
        heading = headingRad;
        double c = StrictMath.cos(headingRad);
        double s = StrictMath.sin(headingRad);
        double wx = wantFwd * c - wantLeft * s;
        double wy = wantFwd * s + wantLeft * c;
        if (DriveAccel.DISABLE_ACCEL_CAP) {
            vx = wx;
            vy = wy;
            turn = wantTurn;
            return current();
        }
        double dX = wx - vx;
        double dY = wy - vy;
        double mag = StrictMath.hypot(dX, dY);
        boolean braking = dX * vx + dY * vy < 0.0;
        double step = maxStep(braking ? brakeCapG(liftFraction) : capG(liftFraction), dt);
        if (mag > step) {
            double k = mag > 0 ? step / mag : 0.0;
            dX *= k;
            dY *= k;
        }
        vx += dX;
        vy += dY;
        if (DriveAccel.TURN_SLEW_PER_SEC > 0) {
            double t = DriveAccel.TURN_SLEW_PER_SEC * dt;
            turn += Math.max(-t, Math.min(t, wantTurn - turn));
        } else {
            turn = wantTurn;
        }
        return current();
    }

    /** Starts the next loop from a robot-frame command applied some other way (an assist, a hold, or a stop). */
    public void reset(double appliedFwd, double appliedLeft, double appliedTurn, double headingRad, double nowSec) {
        double c = StrictMath.cos(headingRad);
        double s = StrictMath.sin(headingRad);
        vx = appliedFwd * c - appliedLeft * s;
        vy = appliedFwd * s + appliedLeft * c;
        turn = appliedTurn;
        heading = headingRad;
        lastSec = nowSec;
    }

    /** The last limited command, robot frame at the last heading: {forward, left, turn}. */
    public double[] current() {
        double c = StrictMath.cos(heading);
        double s = StrictMath.sin(heading);
        return new double[]{vx * c + vy * s, -vx * s + vy * c, turn};
    }
}
