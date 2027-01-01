package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.superstructure.DegradedModes;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Refusal;
import org.junit.Test;

public class FrontSensorInitTest {
    /** As on the robot, the front sensor reads disconnected until its first poll, and a disconnected one blocks FLOWER. */
    @Test
    public void flowerIsAllowedAfterInit() {
        MatchRunner r = Scenarios.initStill(new SimWorld.Options(), SimTiming.Mode.CHARGED, new SimKineticPort());
        DegradedModes m = new DegradedModes();
        r.loops(1);
        assertFalse(r.robot.inputs().walls.connected[WallSensorInputs.FRONT]);
        m.update(r.robot.inputs(), false);
        assertEquals(Refusal.DEVICE_MISSING, m.why(Goal.FLOWER));
        r.loops(20);
        m.update(r.robot.inputs(), false);
        assertTrue(r.robot.inputs().walls.connected[WallSensorInputs.FRONT]);
        assertEquals(Refusal.NONE, m.why(Goal.FLOWER));
    }
}
