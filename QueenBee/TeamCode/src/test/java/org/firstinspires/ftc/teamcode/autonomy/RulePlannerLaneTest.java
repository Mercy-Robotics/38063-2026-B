package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.junit.Before;
import org.junit.Test;

/** G407: every ball in the capture lane comes aboard, so the planner counts them all. */
public class RulePlannerLaneTest {
    private RulePlanner rules;
    private WorldSnapshot w;

    @Before
    public void setUp() {
        rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots());
        rules.context(Alliance.RED, 60.0, null);
        w = new WorldSnapshot();
        w.xM = 0.9;
        w.yM = 0.6;
        w.tS = 100.0;
        w.ourUpIsAudience = true;
    }

    private void balls(int n) {
        for (int i = 0; i < n; i++) {
            w.ballX[i] = 2.0;
            w.ballY[i] = 0.6 + 0.08 * i;
            w.ballKind[i] = BallKind.POLLEN.ordinal();
            w.ballConf[i] = 1.0;
        }
        w.ballCount = n;
    }

    private TaskKind plan() {
        PlanResult out = new PlanResult();
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        return out.first.kind;
    }

    @Test
    public void aLaneWithMoreBallsThanRoomIsLeftAlone() {
        balls(3);
        w.heldCount = 1;
        assertEquals(TaskKind.COLLECT_SEEN, plan());
        setUp();
        balls(3);
        w.heldCount = 2;
        assertEquals(TaskKind.SHOOT, plan());
    }

    @Test
    public void afterAPickupTheWholeLaneCountsAsAboard() {
        balls(3);
        assertEquals(TaskKind.COLLECT_SEEN, plan());
        w.heldCount = 1; // three touching balls counted as one
        balls(2);
        assertEquals(TaskKind.SHOOT, plan());
        assertEquals("also when a TIP interrupts the shooting", TaskKind.SHOOT, plan());
    }

    @Test
    public void oneDriveTakesTwoBallsInALine() {
        w.ballX[0] = 2.0;
        w.ballY[0] = 0.6;
        w.ballX[1] = 2.6;
        w.ballY[1] = 0.6;
        for (int i = 0; i < 2; i++) {
            w.ballKind[i] = BallKind.POLLEN.ordinal();
            w.ballConf[i] = 1.0;
        }
        w.ballCount = 2;
        PlanResult out = new PlanResult();
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        assertEquals(TaskKind.COLLECT_SEEN, out.first.kind);
        assertEquals(2, out.first.count);
        assertEquals("to the far ball", 0.6, out.first.laneM, 1e-9);
        assertEquals("the near ball first", 2.0 - RulePlanner.APPROACH_M, out.first.xM, 1e-9);
    }
}
