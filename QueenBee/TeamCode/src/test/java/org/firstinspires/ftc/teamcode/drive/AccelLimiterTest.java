package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.DriveAccel;
import org.junit.Test;

/** Decision 11: TeleOp acceleration and braking cap, 0.328 g lift down to 0.284 g lift up, as a field-frame slew on the drive command. */
public class AccelLimiterTest {
    private static final double DT = 0.02;
    private static final double EPS = 1e-9;
    /** M0 INTEGRATE: was 0.45; now the user's ceiling QbConfig.Drive.ACCEL_CAP_LIFT_DOWN_G (the QbTuning default). */
    private static final double DOWN_G = 0.328;
    /** M0 INTEGRATE: was 0.36; now the user's ceiling QbConfig.Drive.ACCEL_CAP_LIFT_UP_G (the QbTuning default). */
    private static final double UP_G = 0.284;

    /** Acceleration (g) implied by a change of the command vector over one loop (same heading). */
    private static double g(double[] a, double[] b) {
        return Math.hypot(b[0] - a[0], b[1] - a[1]) * DriveAccel.FULL_POWER_SPEED_MPS / DT / DriveAccel.G_MPS2;
    }

    @Test
    public void capIsInterpolatedByLiftHeight() {
        assertEquals(DOWN_G, DriveAccel.CAP_LIFT_DOWN_G, EPS);
        assertEquals(UP_G, DriveAccel.CAP_LIFT_UP_G, EPS);
        assertEquals(DOWN_G, AccelLimiter.capG(0.0), EPS);
        assertEquals(UP_G, AccelLimiter.capG(1.0), EPS);
        assertEquals((DOWN_G + UP_G) / 2.0, AccelLimiter.capG(0.5), EPS);
        assertEquals(DOWN_G, AccelLimiter.capG(-1.0), EPS);
        assertEquals(UP_G, AccelLimiter.capG(2.0), EPS);
        assertEquals(UP_G, AccelLimiter.capG(Double.NaN), EPS);  // unknown lift height: the safe (raised) cap
        assertEquals(DOWN_G, AccelLimiter.brakeCapG(0.0), EPS);
        assertEquals(UP_G, AccelLimiter.brakeCapG(1.0), EPS);
    }

    @Test
    public void fullStickFromRestRampsAtTheCap() {
        AccelLimiter a = new AccelLimiter();
        double t = 0.0;
        double[] last = a.limit(0, 0, 0, 0.0, 0.0, t);
        int loops = 0;
        double[] c = last;
        while (c[0] < 1.0 - 1e-9 && loops < 1000) {
            t += DT;
            c = a.limit(1.0, 0, 0, 0.0, 0.0, t);
            assertTrue(g(last, c) <= DOWN_G + 1e-6);
            last = c;
            loops++;
        }
        // 0 to full power (1.6 m/s) at 0.328 g takes about 0.50 s.
        double expected = DriveAccel.FULL_POWER_SPEED_MPS / (DOWN_G * DriveAccel.G_MPS2);
        assertEquals(expected, loops * DT, DT + 1e-9);
    }

    @Test
    public void releasingTheSticksBrakesAtTheCapInsteadOfStopping() {
        AccelLimiter a = new AccelLimiter();
        a.reset(1.0, 0, 0, 0.0, 0.0);
        double[] c = a.limit(0, 0, 0, 0.0, 0.0, DT);
        assertEquals(1.0 - AccelLimiter.maxStep(DOWN_G, DT), c[0], 1e-9);
        assertTrue(c[0] > 0.9);
    }

    @Test
    public void raisedLiftBrakesMoreGently() {
        double downStep = AccelLimiter.maxStep(AccelLimiter.capG(0.0), DT);
        double upStep = AccelLimiter.maxStep(AccelLimiter.capG(1.0), DT);
        assertEquals(UP_G / DOWN_G, upStep / downStep, 1e-9);
        AccelLimiter a = new AccelLimiter();
        a.reset(1.0, 0, 0, 0.0, 0.0);
        double[] c = a.limit(-1.0, 0, 0, 1.0, 0.0, DT);
        assertEquals(1.0 - upStep, c[0], 1e-9);
    }

    @Test
    public void brakingUsesItsOwnCap() {
        double was = DriveAccel.BRAKE_CAP_LIFT_DOWN_G;
        try {
            DriveAccel.BRAKE_CAP_LIFT_DOWN_G = 0.3;
            AccelLimiter a = new AccelLimiter();
            a.reset(1.0, 0, 0, 0.0, 0.0);
            assertEquals(1.0 - AccelLimiter.maxStep(0.3, DT), a.limit(0, 0, 0, 0.0, 0.0, DT)[0], 1e-9);
            // Speeding up still uses the acceleration cap.
            AccelLimiter b = new AccelLimiter();
            b.reset(0.5, 0, 0, 0.0, 0.0);
            assertEquals(0.5 + AccelLimiter.maxStep(DOWN_G, DT), b.limit(1.0, 0, 0, 0.0, 0.0, DT)[0], 1e-9);
        } finally {
            DriveAccel.BRAKE_CAP_LIFT_DOWN_G = was;
        }
    }

    @Test
    public void theCapHoldsInEveryDirection() {
        // Forward to left: the vector change is limited, not each axis on its own.
        AccelLimiter a = new AccelLimiter();
        a.reset(1.0, 0, 0, 0.0, 0.0);
        double[] last = a.current();
        double t = 0.0;
        for (int i = 0; i < 100; i++) {
            t += DT;
            double[] c = a.limit(0, 1.0, 0, 0.0, 0.0, t);
            assertTrue(g(last, c) <= DOWN_G + 1e-6);
            last = c;
        }
        assertEquals(0.0, last[0], 1e-9);
        assertEquals(1.0, last[1], 1e-9);
    }

    @Test
    public void spinningAtAConstantFieldVelocityIsNotLimited() {
        // Field-centric: the driver holds the stick (field +x at full power) and spins. The robot-frame command turns with the
        // heading, but the field velocity is constant, so the CG does not accelerate and the cap must not cut it.
        AccelLimiter a = new AccelLimiter();
        a.reset(1.0, 0, 0, 0.0, 0.0);
        double t = 0.0;
        double h = 0.0;
        for (int i = 0; i < 50; i++) {
            t += DT;
            h += Math.toRadians(360.0) * DT;  // 360 deg/s
            double fwd = Math.cos(h);         // field (1, 0) in the robot frame
            double left = -Math.sin(h);
            double[] c = a.limit(fwd, left, 0, 0.0, h, t);
            assertEquals(fwd, c[0], 1e-9);
            assertEquals(left, c[1], 1e-9);
        }
    }

    @Test
    public void aLongLoopGapDoesNotJumpTheCommand() {
        AccelLimiter a = new AccelLimiter();
        a.reset(0, 0, 0, 0.0, 0.0);
        double[] c = a.limit(1.0, 0, 0, 0.0, 0.0, 5.0);  // a 5 s stall (OpMode paused)
        assertEquals(AccelLimiter.maxStep(DOWN_G, DriveAccel.MAX_DT_SEC), c[0], 1e-9);
    }

    @Test
    public void turnHasItsOwnSlew() {
        AccelLimiter a = new AccelLimiter();
        a.reset(0, 0, 0, 0.0, 0.0);
        double[] c = a.limit(0, 0, 1.0, 0.0, 0.0, DT);
        assertEquals(DriveAccel.TURN_SLEW_PER_SEC * DT, c[2], 1e-9);
        assertEquals(0.0, c[0], 1e-12);
    }

    @Test
    public void disabledPassesTheSticksThrough() {
        boolean was = DriveAccel.DISABLE_ACCEL_CAP;
        try {
            DriveAccel.DISABLE_ACCEL_CAP = true;
            AccelLimiter a = new AccelLimiter();
            a.reset(0, 0, 0, 0.0, 0.0);
            double[] c = a.limit(1.0, -0.5, 0.3, 0.0, 0.7, DT);
            assertEquals(1.0, c[0], EPS);
            assertEquals(-0.5, c[1], EPS);
            assertEquals(0.3, c[2], EPS);
        } finally {
            DriveAccel.DISABLE_ACCEL_CAP = was;
        }
    }
}
