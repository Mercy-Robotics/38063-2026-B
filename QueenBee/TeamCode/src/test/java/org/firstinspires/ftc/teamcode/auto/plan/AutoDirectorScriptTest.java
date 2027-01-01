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
                t.kind = i == 0 ? TaskKind.FLOWER_PULL : TaskKind.PARK;
                t.targetId = 0;
            }
        };
        d = new AutoDirector(silent, new DetourLegTimes(LegTimes.STRAIGHT), PlannerConfig.defaults());
        d.reset();
        d.select(AutoDirector.MODE_SCRIPT, script);
        snap.clearToStart();
        snap.heldCount = 0;
        snap.heldPollen = 0;
        next(1.0);
        assertEquals(TaskKind.FLOWER_PULL, out.kind);
        d.taskEnded(out, false);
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
}
