package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Test;

/** The shovel waits for a late webcam frame; with a dead webcam the ball memory decides. */
public class SweepClearTest {
    @Test
    public void aLateFrameIsWaitedForAndADeadWebcamLeavesTheMemory() {
        RobotState s = new RobotState();
        WorldTable w = new WorldTable();
        assertTrue("never a frame, no ball remembered", AutonomousTeleOp.sweepClear(s, w));
        w.frameAgeS = 0.1;
        assertTrue("seen clear", AutonomousTeleOp.sweepClear(s, w));
        w.frameAgeS = 1.0;
        assertFalse("a late frame", AutonomousTeleOp.sweepClear(s, w));
        w.frameAgeS = 60.0;
        w.ballCount = 1;
        w.ballX[0] = 0.3;
        assertFalse("dead, but a ball is remembered there", AutonomousTeleOp.sweepClear(s, w));
    }
}
