package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Before;
import org.junit.Test;

/** What the planner leaves alone while a spill falls (G409), and how it finishes a CELL. */
public class RulePlannerScoreTest {
    private RulePlanner rules;
    private WorldSnapshot w;

    @Before
    public void setUp() {
        rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots());
        rules.context(Alliance.RED, 100.0, null);
        w = new WorldSnapshot();
        w.xM = 0.6;
        w.yM = 2.6;
        w.tS = 100.0;
        w.ourUpIsAudience = true;
    }

    private void ball(double x, double y) {
        w.addBall(x, y, BallKind.POLLEN.ordinal(), 1.0, WorldView.SOURCE_SEEN);
    }

    private Task plan() {
        PlanResult out = new PlanResult();
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        return out.first;
    }

    @Test
    public void afterATipTheSpillIsLeftAloneUntilItIsDown() {
        plan();
        w.ourUpIsAudience = false; // the audience CELL has just tipped
        w.tS += 0.1;
        ball(FieldConfig.HIVE_RED_CENTER_X_M - 0.6, FieldFrames.HALF_M - FieldConfig.HIVE_AIM_OUT_M);
        Task t = plan();
        assertEquals(TaskKind.SCAN, t.kind);
        assertEquals("stands where it is", w.xM, t.xM, 0.0);
        assertEquals(w.yM, t.yM, 0.0);
        w.tS += 1.0;
        assertEquals(TaskKind.COLLECT_SEEN, plan().kind);
    }

    @Test
    public void lateACellThatTheLoadTipsIsShotAndOneShortFetchesOne() {
        rules.context(Alliance.RED, 30.0, null);
        ball(2.0, 1.2);
        ball(2.6, 1.2);
        w.fillPmf[15] = 1.0; // the 3 staged NECTAR: 3 POLLEN short
        w.heldCount = 3;
        assertEquals(TaskKind.SHOOT, plan().kind);
        w.heldCount = 2;
        Task t = plan();
        assertEquals(TaskKind.COLLECT_SEEN, t.kind);
        assertEquals("only the one that is missing", 1, t.count);
    }
}
