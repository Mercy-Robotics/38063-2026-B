package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.junit.Test;

public class WallNearTest {
    /** Full stick for 1 s with the last front reading {@code ageS} old; the wheel power reached. */
    private static double power(double mm, double ageS) {
        TeleOpRig r = new TeleOpRig();
        r.play();
        r.ctx.nowNs = 10_000_000_000L;
        r.in.walls.connected[WallSensorInputs.FRONT] = true;
        r.in.walls.raw[WallSensorInputs.FRONT] = mm;
        r.in.walls.sampleNs[WallSensorInputs.FRONT] = r.ctx.nowNs - (long) (ageS * 1e9);
        r.sticks(1.0, 0.0, 0.0);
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
}
