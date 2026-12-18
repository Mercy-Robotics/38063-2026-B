package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Test;

/**
 * Lane A placeholder (AUTONOMY.md 17): the planner contracts compile and behave as written. Lane A replaces it with the
 * AUTO-PLANNER.md 15 tests and the record-route benchmark.
 */
public class PlanContractsTest {
    @Test
    public void straightLegTimeGrowsWithDistanceAndLiftUpIsSlower() {
        double near = LegTimes.STRAIGHT.legTimeS(0, 0, 0, 0.5, 0, 0, false);
        double far = LegTimes.STRAIGHT.legTimeS(0, 0, 0, 2.0, 0, 0, false);
        double farUp = LegTimes.STRAIGHT.legTimeS(0, 0, 0, 2.0, 0, 0, true);
        assertTrue(near > 0.0 && far > near && farUp > far);
    }

    @Test
    public void snapshotCopiesTheWorldAndTheState() {
        WorldTable w = new WorldTable();
        w.ballCount = 1;
        w.ballX[0] = 1.25;
        w.ballKind[0] = BallKind.NECTAR_RED;
        w.partnerPreset = PartnerPreset.P6_DONOR;
        RobotState s = new RobotState();
        s.xM = 0.5;
        WorldSnapshot a = new WorldSnapshot();
        a.fill(w, s, 3.0, Horizon.AUTO, 7L);
        WorldSnapshot b = new WorldSnapshot();
        b.copyFrom(a);
        assertEquals(1, b.ballCount);
        assertEquals(1.25, b.ballX[0], 0.0);
        assertEquals(BallKind.NECTAR_RED.ordinal(), b.ballKind[0]);
        assertEquals(PartnerPreset.P6_DONOR.ordinal(), b.partnerPreset);
        assertEquals(0.5, b.xM, 0.0);
        assertEquals(7L, b.seq);
        assertEquals(1.0, b.fillPmf[15], 0.0);
    }

    @Test
    public void planResultCopiesTheSequence() {
        PlanResult a = new PlanResult();
        a.valid = true;
        a.sequence(2).kind = TaskKind.PARK;
        a.sequence(1).kind = TaskKind.COLLECT_LANE;
        PlanResult b = new PlanResult();
        b.copyFrom(a);
        assertTrue(b.valid);
        assertEquals(TaskKind.COLLECT_LANE, b.sequence(1).kind);
    }
}
