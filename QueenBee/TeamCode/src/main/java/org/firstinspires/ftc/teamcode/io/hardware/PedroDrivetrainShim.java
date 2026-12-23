package org.firstinspires.ftc.teamcode.io.hardware;

import java.util.Arrays;
import java.util.Collections;
import java.util.Map;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

/**
 * Pedro's drivetrain, writing into {@link #power} instead of the motors; {@code drive/PedroBridge} copies it into the drive
 * outputs, so the caps, the write cache, and the sim all see it. A NaN or infinite command makes all four powers 0
 * (Pedro's own motor class would keep the last power).
 */
public final class PedroDrivetrainShim implements Drivetrain {
    /** The {@code DriveOutputs} order. */
    public static final int FL = 0;
    public static final int BL = 1;
    public static final int FR = 2;
    public static final int BR = 3;

    /** The wheel powers Pedro asked for this loop, each in [-1, 1]. */
    public final double[] power = new double[4];
    /** True when Pedro asked for a brake stop (BRAKE zero-power behavior) rather than a coast. */
    public boolean brake;
    /** Calls since construction that carried a NaN or infinite value (each one wrote zeros). */
    public int nanCount;
    /** A NaN or infinite command arrived since the last {@link #clearWritten}. */
    public boolean nanThisLoop;

    private final double[] scratch = new double[4];
    private final double[] scratchDelta = new double[4];

    /** Marks this loop's powers as not yet written by Pedro (the bridge calls it before {@code follower.update}). */
    public void clearWritten() {
        nanThisLoop = false;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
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
        double[] a = scratch;
        double[] b = scratchDelta;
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
        Arrays.fill(power, 0.0);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
