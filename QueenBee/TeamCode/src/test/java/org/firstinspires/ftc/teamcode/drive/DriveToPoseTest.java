package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.junit.Test;

public class DriveToPoseTest {
    /** A kinematic test plant: robot-frame powers times the full-power speed, an optional wall it cannot pass. */
    static final class Plant {
        static final double OMEGA_MAX = 4.0;
        final double vFull;
        double x;
        double y;
        double h;
        double vx;
        double vy;
        // the wall: points with n . p > limit are out of reach (NaN: none)
        double nx;
        double ny;
        double limit = Double.NaN;
        boolean touching;

        Plant(double vFull, double x, double y, double h) {
            this.vFull = vFull;
            this.x = x;
            this.y = y;
            this.h = h;
        }

        void step(double fwd, double left, double turn, double dt) {
            double c = Math.cos(h);
            double s = Math.sin(h);
            vx = (fwd * c - left * s) * vFull;
            vy = (fwd * s + left * c) * vFull;
            double nxp = x + vx * dt;
            double nyp = y + vy * dt;
            touching = false;
            if (!Double.isNaN(limit)) {
                double over = nxp * nx + nyp * ny - limit;
                if (over > 0) {
                    nxp -= over * nx;
                    nyp -= over * ny;
                    double vn = vx * nx + vy * ny;
                    if (vn > 0) {
                        vx -= vn * nx;
                        vy -= vn * ny;
                    }
                    touching = true;
                }
            }
            x = nxp;
            y = nyp;
            h = FieldFrames.wrapRad(h + Math.max(-1, Math.min(1, turn)) * OMEGA_MAX * dt);
        }
    }

    static final double DT = 0.02;
    private final TuningView view = new TuningShadow();

    private boolean drive(DriveToPose d, Plant p, double maxS) {
        for (double t = 0; t < maxS; t += DT) {
            d.step(p.x, p.y, p.h, p.vx, p.vy, 0.0, DT);
            if (d.done()) {
                return true;
            }
            p.step(d.forward(), d.left(), d.turn(), DT);
        }
        return false;
    }

    @Test
    public void reachesAndSettlesOnTheGoal() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        Plant p = new Plant(AccelCaps.FULL_POWER_SPEED_MPS, 1.0, 1.0, 0.0);
        d.setGoal(2.2, 1.6, 0.5, Double.NaN, 0.0, 0.02, Math.toRadians(3), 6.0, 0.8);
        assertTrue(drive(d, p, 6.0));
        assertEquals(2.2, p.x, 0.02);
        assertEquals(1.6, p.y, 0.02);
        assertEquals(0.5, p.h, Math.toRadians(3));
        assertFalse(d.timedOut());
    }

    @Test
    public void theStraightInApproachEndsAlongItsHeading() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        // goal at (1, 2), entering along -x (toward the wall), starting off to the side
        Plant p = new Plant(AccelCaps.FULL_POWER_SPEED_MPS, 2.0, 2.6, Math.PI);
        d.setGoal(1.0, 2.0, Math.PI, Math.PI, 0.3, 0.02, Math.toRadians(3), 8.0, 0.8);
        boolean sawStraightIn = false;
        double maxLateralInLeg = 0.0;
        for (double t = 0; t < 8.0 && !d.done(); t += DT) {
            d.step(p.x, p.y, p.h, p.vx, p.vy, 0.0, DT);
            if (d.straightIn()) {
                sawStraightIn = true;
                if (p.x - 1.0 < 0.2) {
                    maxLateralInLeg = Math.max(maxLateralInLeg, Math.abs(p.y - 2.0));
                }
            }
            p.step(d.forward(), d.left(), d.turn(), DT);
        }
        assertTrue(d.done());
        assertTrue(sawStraightIn);
        assertTrue("on the line for the last 0.2 m: " + maxLateralInLeg, maxLateralInLeg < 0.06);
    }

    @Test
    public void aFastPassAcrossTheEntryPointDoesNotSwingPastIt() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        Plant p = new Plant(AccelCaps.FULL_POWER_SPEED_MPS, 0.7, 0.6, Math.PI);
        d.setGoal(0.35, 2.4, Math.PI, Math.PI, 0.3, 0.02, Math.toRadians(3), 8.0, 0.8);
        // a chassis that lags its command, as the real one does
        double fwd = 0.0;
        double left = 0.0;
        double maxY = 0.0;
        for (double t = 0; t < 8.0 && !d.done(); t += DT) {
            d.step(p.x, p.y, p.h, p.vx, p.vy, 0.0, DT);
            fwd += (d.forward() - fwd) * DT / DriveToPose.LAG_S;
            left += (d.left() - left) * DT / DriveToPose.LAG_S;
            p.step(fwd, left, d.turn(), DT);
            maxY = Math.max(maxY, p.y);
        }
        assertTrue(d.done());
        assertTrue("overshot to y " + maxY, maxY < 2.4 + 0.10);
    }

    @Test
    public void timesOutAndCancelZeroes() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        d.setGoal(3.0, 3.0, 0.0, Double.NaN, 0.0, 0.01, 0.01, 0.1, 1.0);
        for (int i = 0; i < 10; i++) {
            d.step(0, 0, 0, 0, 0, 0, DT);
        }
        assertTrue(d.timedOut());
        assertTrue(Math.abs(d.forward()) > 0);
        d.cancel();
        assertFalse(d.active());
        d.step(0, 0, 0, 0, 0, 0, DT);
        assertEquals(0.0, d.forward(), 0);
        assertEquals(0.0, d.turn(), 0);
    }

    @Test
    public void aNonFinitePoseGivesZero() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        d.setGoal(3.0, 3.0, 0.0, Double.NaN, 0.0, 0.01, 0.01, 5, 1.0);
        d.step(Double.NaN, 0, 0, 0, 0, 0, DT);
        assertEquals(0.0, d.forward(), 0);
        assertEquals(0.0, d.left(), 0);
    }

    @Test
    public void theFrictionFloorAndThePowerCap() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        d.setGoal(1.05, 1.0, 0.0, Double.NaN, 0.0, 0.01, 0.1, 5, 0.5);
        d.step(1.0, 1.0, 0.0, 0, 0, 0, DT);
        assertTrue(d.forward() >= DriveToPose.KS_POWER - 1e-12);
        d.setGoal(3.0, 1.0, 0.0, Double.NaN, 0.0, 0.01, 0.1, 5, 0.5);
        for (int i = 0; i < 200; i++) {
            d.step(1.0, 1.0, 0.0, 0.5 * AccelCaps.FULL_POWER_SPEED_MPS, 0, 0, DT);
            assertTrue(Math.hypot(d.forward(), d.left()) <= 0.5 + 1e-9);
        }
    }

    @Test
    public void aMovingStartIsSeededFromTheMeasuredSpeed() {
        DriveToPose d = new DriveToPose(new AccelCaps(view));
        d.setGoal(3.0, 1.0, 0.0, Double.NaN, 0.0, 0.01, 0.1, 5, 1.0);
        d.step(1.0, 1.0, 0.0, 1.0, 0.0, 0.0, DT);
        assertTrue(d.forward() >= 1.0 / AccelCaps.FULL_POWER_SPEED_MPS - 1e-9);
    }
}
