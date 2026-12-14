package org.firstinspires.ftc.teamcode.io.hardware;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Collections;
import java.util.Map;

/**
 * Pedro's drivetrain, writing into Queen Bee's drive outputs instead of the motors (ARCHITECTURE.md 6.4, M1-PLAN.md
 * 5.2). Pedro's forward, strafe (left positive), and turn (counterclockwise positive) are mixed into four wheel powers
 * the way Pedro's own {@code Mecanum} does (scaled so none passes 1), and stored in {@link #power} in {@code Ports}
 * order, the order of {@code io/DriveOutputs} (FL, BL, FR, BR). {@code drive/PedroBridge} copies them into {@code DriveOutputs}, so the write cache, the
 * acceleration caps, the sim, and the transaction counter all see them; this class sends nothing.
 *
 * <p>NaN guard (AUTO-SPIN C5, LOCALIZATION.md 6.6.3): Pedro's {@code CachedMotor} keeps the last power on a NaN; here a
 * NaN or infinite input makes all four powers 0 and counts in {@link #nanCount} (the bridge latches {@code DRIVE_NAN}).
 */
public final class PedroDrivetrainShim implements Drivetrain {
    /** Front left, back left, front right, back right ({@code Ports} order, as {@code DriveOutputs}). */
    public static final int FL = 0;
    /** See {@link #FL}. */
    public static final int BL = 1;
    /** See {@link #FL}. */
    public static final int FR = 2;
    /** See {@link #FL}. */
    public static final int BR = 3;

    /** The four wheel powers Pedro asked for this loop, in {@code Ports} order (FL, BL, FR, BR), each in [-1, 1]. */
    public final double[] power = new double[4];
    /** True when Pedro asked for a brake stop (BRAKE zero-power behavior) rather than a coast. */
    public boolean brake;
    /** Calls since construction that carried a NaN or infinite value (each one wrote zeros). */
    public int nanCount;
    /** Calls to {@link #drive} or {@link #stop} since the last {@link #clearWritten}. */
    public int writes;
    /** A NaN or infinite command arrived since the last {@link #clearWritten}. */
    public boolean nanThisLoop;

    private final double[] scratch = new double[4];
    private final double[] scratchA = new double[4];
    private final double[] scratchB = new double[4];

    /** Marks this loop's powers as not yet written by Pedro (the bridge calls it before {@code follower.update}). */
    public void clearWritten() {
        writes = 0;
        nanThisLoop = false;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        writes++;
        brake = false;
        double f = powers.forward();
        double s = powers.strafe();
        double t = powers.turn();
        if (!finite(f) || !finite(s) || !finite(t)) {
            nanCount++;
            nanThisLoop = true;
            zero();
            return;
        }
        mix(f, s, t, scratch);
        double max = 1.0;
        for (int i = 0; i < 4; i++) {
            max = Math.max(max, Math.abs(scratch[i]));
        }
        for (int i = 0; i < 4; i++) {
            power[i] = scratch[i] / max;
        }
    }

    /** Pedro's mecanum mix (its {@code Mecanum.computeWheelPowersUnnormalized}) into {@code out} in Ports order. */
    static void mix(double forward, double strafe, double turn, double[] out) {
        out[FL] = forward - strafe - turn;
        out[BL] = forward + strafe - turn;
        out[FR] = forward + strafe + turn;
        out[BR] = forward - strafe + turn;
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        // Pedro's own Mecanum.maxScaling: the largest step along delta that keeps every wheel in [-1, 1].
        double[] a = scratchA;
        double[] b = scratchB;
        mix(current.forward(), current.strafe(), current.turn(), a);
        mix(delta.forward(), delta.strafe(), delta.turn(), b);
        double lambda = 1.0;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(b[i]) < 1e-9) {
                continue;
            }
            double t1 = (1.0 - a[i]) / b[i];
            double t2 = (-1.0 - a[i]) / b[i];
            if (t1 >= 0.0 && t1 < lambda) {
                lambda = t1;
            }
            if (t2 >= 0.0 && t2 < lambda) {
                lambda = t2;
            }
        }
        return Math.max(0.0, Math.min(1.0, lambda));
    }

    @Override
    public void stop() {
        stop(true);
    }

    @Override
    public void stop(boolean brake) {
        writes++;
        zero();
        this.brake = brake;
    }

    @Override
    public Map<String, Object> debug() {
        return Collections.emptyMap();
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        // Pedro's own Mecanum.interpolateVelocity (an ellipse of reachable speeds).
        return 1.0 / (Math.abs(StrictMath.cos(theta)) / xRadius + Math.abs(StrictMath.sin(theta)) / yRadius);
    }

    private void zero() {
        for (int i = 0; i < 4; i++) {
            power[i] = 0.0;
        }
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
