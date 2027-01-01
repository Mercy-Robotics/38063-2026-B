package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

public class WallNearTest {
    private static double power(double mm, double ageS) {
        return power(mm, ageS, 0.0, 1.0, 0.0, 0.0);
    }

    /** The sticks held for 1 s with the last front reading {@code ageS} old; the wheel power reached. */
    private static double power(double mm, double ageS, double heading, double fwd, double left, double turn) {
        TeleOpRig r = new TeleOpRig();
        r.play();
        r.ctx.nowNs = 10_000_000_000L;
        r.in.walls.connected[WallSensorInputs.FRONT] = true;
        r.in.walls.raw[WallSensorInputs.FRONT] = mm;
        r.in.walls.sampleNs[WallSensorInputs.FRONT] = r.ctx.nowNs - (long) (ageS * 1e9);
        r.pose(1.8288, 1.8288, heading);
        r.s.driverHeadingRad = heading;
        r.sticks(fwd, left, turn);
        r.run(1.0);
        return r.maxPower();
    }

    @Test
    public void theLimitGoesOnceTheRobotHasTurnedAwayAndTheSensorIsNoLongerRead() {
        double free = power(2000.0, 0.0);
        double near = power(200.0, 0.1);
        assertTrue("slow at a wall: " + near + " of " + free, near < 0.6 * free);
        assertEquals("an old reading limits nothing", free, power(200.0, 1.0), 1e-9);
    }

    @Test
    public void backingOffAWallIsNotLimited() {
        assertEquals(power(2000.0, 0.0, 0.0, -1.0, 0.0, 0.0), power(200.0, 0.1, 0.0, -1.0, 0.0, 0.0), 1e-9);
    }

    @Test
    public void fieldCentricCountsTheRobotsOwnForward() {
        double h = Math.PI / 2.0 + 0.01; // facing field left, so the left stick drives the front at the wall
        double free = power(2000.0, 0.0, h, 0.0, 1.0, 0.0);
        assertTrue("limited", power(200.0, 0.1, h, 0.0, 1.0, 0.0) < 0.6 * free);
        for (double off : new double[] {-0.05, -0.01, 0.0, 0.01, 0.05}) {
            double a = Math.PI / 2.0 + off;
            assertEquals("sliding along it is not, heading off by " + off, power(2000.0, 0.0, a, 1.0, 0.0, 0.0),
                    power(200.0, 0.1, a, 1.0, 0.0, 0.0), 1e-9);
        }
    }

    @Test
    public void aSlightlyDiagonalStickStillSlidesAlongTheWall() {
        for (double fwd : new double[] {-0.05, 0.05}) {
            assertEquals("stick " + fwd, power(2000.0, 0.0, 0.0, fwd, 1.0, 0.0),
                    power(200.0, 0.1, 0.0, fwd, 1.0, 0.0), 1e-9);
        }
    }

    @Test
    public void aFastTurnAtAWallIsLimited() {
        double free = power(2000.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        double near = power(200.0, 0.1, 0.0, 0.0, 0.0, 1.0);
        assertTrue("slow at a wall: " + near + " of " + free, near < 0.65 * free);
    }
}
