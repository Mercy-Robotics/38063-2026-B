package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Test;

/** The shovel may swing only when a live camera shows no ball there. */
public class SweepClearTest {
    @Test
    public void aLostWebcamIsNotAClearSweep() {
        RobotState s = new RobotState();
        WorldTable w = new WorldTable();
        assertFalse("never a frame", AutonomousTeleOp.sweepClear(s, w, false));
        w.frameAgeS = 0.1;
        assertTrue("seen clear", AutonomousTeleOp.sweepClear(s, w, false));
        w.frameAgeS = 1.0;
        assertFalse("the camera stopped", AutonomousTeleOp.sweepClear(s, w, false));
    }
}
