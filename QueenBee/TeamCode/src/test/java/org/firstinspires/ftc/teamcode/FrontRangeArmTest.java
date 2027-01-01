package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.junit.Test;

/** The front range sensor is read only near a wall: where the field edge is ahead of the robot. */
public class FrontRangeArmTest {
    @Test
    public void theFieldEdgeAheadDecides() {
        RobotState s = new RobotState();
        s.xM = 0.4;
        s.yM = 1.2;
        s.headingRad = Math.PI;
        assertEquals(0.4, Robot.wallAheadM(s), 1e-9);
        assertTrue(Robot.wallAheadM(s) < Robot.FRONT_ARM_M);
        s.headingRad = 0.0;
        assertEquals(FieldFrames.SIZE_M - 0.4, Robot.wallAheadM(s), 1e-9);
        s.headingRad = -Math.PI / 2.0;
        assertEquals(1.2, Robot.wallAheadM(s), 1e-9);
        s.xM = Double.NaN;
        assertTrue("no pose: not read", !(Robot.wallAheadM(s) < Robot.FRONT_ARM_M));
    }
}
