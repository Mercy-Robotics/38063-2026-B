package org.firstinspires.ftc.teamcode.auto.plan;

import static org.junit.Assert.assertEquals;

import org.junit.Before;
import org.junit.Test;

/** What a script does after a failed FLOWER pull. */
public class AutoDirectorScriptTest {
    private final WorldSnapshot snap = new WorldSnapshot();
    private final Task out = new Task();
    private AutoDirector d;

    @Before
    public void setUp() {
        start(TaskKind.FLOWER_PULL, 0, TaskKind.PARK, 0);
        next(1.0);
        assertEquals(TaskKind.FLOWER_PULL, out.kind);
        d.taskEnded(out, false);
    }

    private void start(TaskKind first, int firstTarget, TaskKind second, int secondTarget) {
        TaskPlanner silent = new TaskPlanner() {
            @Override
            public void post(WorldSnapshot snapshot, Horizon horizon) {
            }

            @Override
            public boolean poll(PlanResult r) {
                return false;
            }

            @Override
            public boolean busy() {
                return true;
            }
        };
        TaskScript script = new TaskScript() {
            @Override
            public String id() {
                return "test";
            }

            @Override
            public String title() {
                return "test";
            }

            @Override
            public int length() {
                return 2;
            }

            @Override
            public void step(int i, Task t) {
                t.clear();
                t.kind = i == 0 ? first : second;
                t.targetId = i == 0 ? firstTarget : secondTarget;
                if (t.kind == TaskKind.SHOOT) {
                    t.xM = PlanField.spotX(t.targetId);
                    t.yM = PlanField.spotY(t.targetId);
                    t.headingRad = PlanField.spotH(t.targetId);
                }
            }
        };
        d = new AutoDirector(silent, new DetourLegTimes(LegTimes.STRAIGHT), PlannerConfig.defaults());
        d.reset();
        d.select(AutoDirector.MODE_SCRIPT, script);
        snap.clearToStart();
        snap.heldCount = 0;
        snap.heldPollen = 0;
    }

    private void next(double tS) {
        snap.tS = tS;
        assertEquals(AutoDirector.START, d.update(snap, tS, false, null, Double.NaN, out));
    }

    @Test
    public void aFailedPullIsNotTriedAgain() {
        next(3.0);
        assertEquals(TaskKind.PARK, out.kind);
    }

    @Test
    public void aBallThatCameUpIsShotBeforeThePullIsTriedAgain() {
        snap.heldCount = 1;
        snap.heldPollen = 1;
        next(3.0);
        assertEquals(TaskKind.SHOOT, out.kind);
        d.taskEnded(out, true);
        snap.heldCount = 0;
        snap.heldPollen = 0;
        next(5.0);
        assertEquals(TaskKind.FLOWER_PULL, out.kind);
    }

    /** A CELL with 4 POLLEN tips with the spill's 3 NECTAR, not with 2 of them: then the robot parks in time. */
    @Test
    public void parkWaitsOnlyForAVolleyThatTipsTheCell() {
        for (int held = 2; held <= 3; held++) {
            start(TaskKind.COLLECT_LANE, Lanes.SPILL_ROW, TaskKind.SHOOT, PlanField.SPOT_A2);
            snap.horizon = Horizon.AUTO;
            snap.xM = PlanField.spotX(PlanField.SPOT_A2);
            snap.yM = PlanField.spotY(PlanField.SPOT_A2);
            snap.headingRad = PlanField.spotH(PlanField.SPOT_A2);
            java.util.Arrays.fill(snap.fillPmf, 0.0);
            snap.fillPmf[12] = 1.0;
            next(20.0);
            assertEquals(TaskKind.COLLECT_LANE, out.kind);
            d.taskEnded(out, true);
            snap.heldCount = held;
            next(21.0);
            assertEquals(TaskKind.SHOOT, out.kind);
            Task volley = new Task();
            volley.copyFrom(out);
            snap.tS = 27.5;
            snap.heldCount = held - 1; // the first is in the air
            assertEquals(held == 3 ? AutoDirector.KEEP : AutoDirector.START,
                    d.update(snap, 27.5, true, volley, 0.0, out));
        }
    }
}
