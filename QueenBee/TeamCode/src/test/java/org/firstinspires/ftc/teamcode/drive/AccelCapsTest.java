package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.config.QbTuning.DriveAccel;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * PORT-MAP.md 8.1 (ported from the skeleton's AccelLimiterTest and LegLimitsTest): the robot-frame box per lift band
 * under the user's 0.328 g and 0.284 g ceilings, harmonic in the lift key, keyed to the more careful lift height, as a
 * field-frame slew that keeps the direction.
 */
public class AccelCapsTest {
    private static final double DT = 0.02;
    private static final double EPS = 1e-9;
    private static final double G = DriveAccel.G_MPS2;

    private static AccelCaps caps() {
        return new AccelCaps(new TuningShadow());
    }

    /** Robot-frame acceleration (m/s^2) of one loop's change, given the heading. */
    private static double[] robotAccel(double f0, double l0, double f1, double l1) {
        double v = DriveAccel.FULL_POWER_SPEED_MPS / DT;
        return new double[]{(f1 - f0) * v, (l1 - l0) * v};
    }

    @Test
    public void harmonicValuesForACenteredCgMatchTheUserCaps() {
        // The CAD CG tip limits are far above the user's caps, so every side equals the cap (a centered-CG answer).
        double down = 0.328 * G;
        double up = 0.284 * G;
        assertEquals(3.217, AccelCaps.harmonic(down, up, 0.0), 0.001);
        assertEquals(2.985, AccelCaps.harmonic(down, up, 0.5), 0.001);
        assertEquals(2.785, AccelCaps.harmonic(down, up, 1.0), 0.001);
        // never above the straight line
        for (double s = 0; s <= 1.0; s += 0.05) {
            assertTrue(AccelCaps.harmonic(down, up, s) <= down + (up - down) * s + 1e-12);
        }
        AccelCaps a = caps();
        double[] box = new double[4];
        a.box(0.5, false, box);
        for (double v : box) {
            assertEquals(2.985, v, 0.001);
        }
        assertEquals(AccelCaps.harmonic(down, up, 1.0), AccelCaps.harmonic(down, up, Double.NaN), EPS);
    }

    @Test
    public void leftAccelerationTipsOverTheRightWheels() {
        double cgY = QbConfig.Mass.CG_STOWED_Y_M;
        double rightY = QbConfig.Drive.WHEEL_FR_Y_M;
        double expected = Math.min(AccelCaps.TRACTION_MU * G, G * (cgY - rightY) / QbConfig.Mass.CG_STOWED_Z_M);
        assertEquals(expected, AccelCaps.tipLimit(AccelCaps.LEFT, false), 1e-9);
        // front acceleration tips over the rear contacts
        double cgX = QbConfig.Mass.CG_STOWED_X_M;
        double rearX = QbConfig.Drive.WHEEL_BL_X_M;
        double front = Math.min(AccelCaps.TRACTION_MU * G, G * (cgX - rearX) / QbConfig.Mass.CG_STOWED_Z_M);
        assertEquals(front, AccelCaps.tipLimit(AccelCaps.FRONT, false), 1e-9);
        // a CG pushed left is closer to the left wheels: the right cap (tips over the left wheels) is the smaller
        double[] shifted = AccelCaps.tipBox(0.0, 0.15, 0.25);
        assertTrue(shifted[AccelCaps.RIGHT] < shifted[AccelCaps.LEFT]);
        // the box values are never above the user's caps
        AccelCaps a = caps();
        double[] box = new double[4];
        a.box(0.0, false, box);
        for (double v : box) {
            assertTrue(v <= 0.328 * G + 1e-9);
        }
        a.box(1.0, false, box);
        for (double v : box) {
            assertTrue(v <= 0.284 * G + 1e-9);
        }
    }

    @Test
    public void theCarefulLiftHeightWins() {
        double travel = QbConfig.Lift.TRAVEL_M;
        assertEquals(1.0, AccelCaps.liftKey(false, 0.0, 0.0), EPS);           // not zeroed: lift up caps
        assertEquals(1.0, AccelCaps.liftKey(true, Double.NaN, 0.0), EPS);     // unreadable
        assertEquals(0.0, AccelCaps.liftKey(true, 0.0, 0.0), EPS);
        assertEquals(0.5, AccelCaps.liftKey(true, 0.5 * travel, 0.0), EPS);   // lowering: the measured height
        assertEquals(0.8, AccelCaps.liftKey(true, 0.1 * travel, 0.8 * travel), EPS); // raising: the target
        assertEquals(1.0, AccelCaps.liftKey(true, 2 * travel, 0.0), EPS);
        assertEquals(0.0, AccelCaps.liftKey(true, -0.01, Double.NaN), EPS);
    }

    @Test
    public void capsAreNeverExceededInTheFieldFrameOverRandomSticks() {
        Random r = new Random(38063);
        AccelCaps a = caps();
        double[] box = new double[4];
        double heading = 0.0;
        double pf = 0;
        double pl = 0;
        double pvx = 0;
        double pvy = 0;
        for (int i = 0; i < 5000; i++) {
            double s = r.nextDouble();
            double turnRate = (r.nextDouble() - 0.5) * 6.0;
            heading += turnRate * DT;
            a.limit(r.nextDouble() * 2 - 1, r.nextDouble() * 2 - 1, r.nextDouble() * 2 - 1, s, heading, DT);
            double c = Math.cos(heading);
            double sn = Math.sin(heading);
            double vx = a.forward() * c - a.left() * sn;
            double vy = a.forward() * sn + a.left() * c;
            double dX = vx - pvx;
            double dY = vy - pvy;
            boolean braking = dX * pvx + dY * pvy < 0.0;
            a.box(s, braking, box);
            double k = DriveAccel.FULL_POWER_SPEED_MPS / DT;
            double rx = (dX * c + dY * sn) * k;
            double ry = (-dX * sn + dY * c) * k;
            assertTrue("x " + rx, rx <= box[AccelCaps.FRONT] + 1e-6 && -rx <= box[AccelCaps.REAR] + 1e-6);
            assertTrue("y " + ry, ry <= box[AccelCaps.LEFT] + 1e-6 && -ry <= box[AccelCaps.RIGHT] + 1e-6);
            assertTrue(Math.hypot(rx, ry) <= a.userCap(s, braking) + 1e-6);
            pvx = vx;
            pvy = vy;
            pf = a.forward();
            pl = a.left();
        }
        assertTrue(Math.abs(pf) <= 1.5 && Math.abs(pl) <= 1.5);
    }

    @Test
    public void fullStickFromRestRampsAtTheCap() {
        AccelCaps a = caps();
        a.reset(0, 0, 0, 0.0);
        int loops = 0;
        double last = 0;
        while (a.forward() < 1.0 - 1e-9 && loops < 1000) {
            a.limit(1.0, 0, 0, 0.0, 0.0, DT);
            double acc = robotAccel(last, 0, a.forward(), 0)[0];
            assertTrue(acc <= 0.328 * G + 1e-6);
            last = a.forward();
            loops++;
        }
        double expected = DriveAccel.FULL_POWER_SPEED_MPS / (0.328 * G);
        assertEquals(expected, loops * DT, DT + 1e-9);
    }

    @Test
    public void releasingTheSticksBrakesAtTheCapInsteadOfStopping() {
        AccelCaps a = caps();
        a.reset(1.0, 0, 0, 0.0);
        a.limit(0, 0, 0, 0.0, 0.0, DT);
        assertEquals(1.0 - a.powerStep(0.328 * G, DT), a.forward(), 1e-9);
        assertTrue(a.forward() > 0.9);
        assertTrue(a.limited());
    }

    @Test
    public void raisedLiftBrakesMoreGently() {
        AccelCaps a = caps();
        a.reset(1.0, 0, 0, 0.0);
        a.limit(-1.0, 0, 0, 1.0, 0.0, DT);
        assertEquals(1.0 - a.powerStep(0.284 * G, DT), a.forward(), 1e-9);
    }

    @Test
    public void brakingUsesItsOwnCap() {
        double was = DriveAccel.BRAKE_CAP_LIFT_DOWN_G;
        try {
            DriveAccel.BRAKE_CAP_LIFT_DOWN_G = 0.3;
            AccelCaps a = caps();
            a.reset(1.0, 0, 0, 0.0);
            a.limit(0, 0, 0, 0.0, 0.0, DT);
            assertEquals(1.0 - a.powerStep(0.3 * G, DT), a.forward(), 1e-9);
            AccelCaps b = caps();
            b.reset(0.5, 0, 0, 0.0);
            b.limit(1.0, 0, 0, 0.0, 0.0, DT);
            assertEquals(0.5 + b.powerStep(0.328 * G, DT), b.forward(), 1e-9);
        } finally {
            DriveAccel.BRAKE_CAP_LIFT_DOWN_G = was;
        }
    }

    @Test
    public void theDirectionIsKept() {
        // forward to left: both robot axes change; the box scales the whole change, so it stays on the diagonal
        AccelCaps a = caps();
        a.reset(1.0, 0, 0, 0.0);
        a.limit(0, 1.0, 0, 0.0, 0.0, DT);
        double df = a.forward() - 1.0;
        double dl = a.left();
        assertEquals(-1.0, df / dl, 1e-9);
        for (int i = 0; i < 100; i++) {
            a.limit(0, 1.0, 0, 0.0, 0.0, DT);
        }
        assertEquals(0.0, a.forward(), 1e-9);
        assertEquals(1.0, a.left(), 1e-9);
    }

    @Test
    public void spinningAtAConstantFieldVelocityIsNotLimited() {
        AccelCaps a = caps();
        a.reset(1.0, 0, 0, 0.0);
        double h = 0.0;
        for (int i = 0; i < 50; i++) {
            h += Math.toRadians(360.0) * DT;
            double fwd = Math.cos(h);
            double left = -Math.sin(h);
            a.limit(fwd, left, 0, 0.0, h, DT);
            assertEquals(fwd, a.forward(), 1e-9);
            assertEquals(left, a.left(), 1e-9);
        }
    }

    @Test
    public void aLongLoopGapDoesNotJumpTheCommand() {
        AccelCaps a = caps();
        a.reset(0, 0, 0, 0.0);
        a.limit(1.0, 0, 0, 0.0, 0.0, 5.0);
        assertEquals(a.powerStep(0.328 * G, DriveAccel.MAX_DT_SEC), a.forward(), 1e-9);
        AccelCaps b = caps();
        b.limit(1.0, 0, 0, 0.0, 0.0, Double.NaN);
        assertEquals(0.0, b.forward(), 1e-12);
    }

    @Test
    public void turnHasItsOwnSlew() {
        AccelCaps a = caps();
        a.reset(0, 0, 0, 0.0);
        a.limit(0, 0, 1.0, 0.0, 0.0, DT);
        assertEquals(DriveAccel.TURN_SLEW_PER_SEC * DT, a.turn(), 1e-9);
        assertEquals(0.0, a.forward(), 1e-12);
    }

    @Test
    public void disabledPassesTheSticksThrough() {
        boolean was = DriveAccel.DISABLE_ACCEL_CAP;
        try {
            DriveAccel.DISABLE_ACCEL_CAP = true;
            AccelCaps a = caps();
            a.reset(0, 0, 0, 0.0);
            a.limit(1.0, -0.5, 0.3, 0.0, 0.7, DT);
            assertEquals(1.0, a.forward(), EPS);
            assertEquals(-0.5, a.left(), EPS);
            assertEquals(0.3, a.turn(), EPS);
            assertFalse(a.limited());
        } finally {
            DriveAccel.DISABLE_ACCEL_CAP = was;
        }
    }

    @Test
    public void alongADirectionUsesTheTighterAxis() {
        AccelCaps a = caps();
        double[] box = new double[4];
        a.box(0.0, false, box);
        assertEquals(box[AccelCaps.FRONT], a.alongRobot(0.0, 1, 0), 1e-9);
        assertEquals(box[AccelCaps.RIGHT], a.alongRobot(0.0, 0, -1), 1e-9);
        // diagonal: the box allows more, the user's cap bounds the vector
        assertEquals(a.userCap(0.0, false), a.alongRobot(0.0, 1, 1), 1e-9);
    }
}
