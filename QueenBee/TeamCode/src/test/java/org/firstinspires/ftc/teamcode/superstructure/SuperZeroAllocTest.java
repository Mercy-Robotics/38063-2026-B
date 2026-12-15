package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Test;

/**
 * Steps 9 and 11 allocate nothing after construction (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 6): the whole
 * superstructure on the rig, cycling every goal, the fire ask, the FLOWER pull, S2 edges, and an EH loss and resume.
 * Measured the {@code ZeroAllocTest} way: warm up, then windows; the first window that allocates nothing counts.
 */
public class SuperZeroAllocTest {
    private static final int WARM_UP = 4_000;
    private static final int WINDOW = 2_000;
    private static final int MAX_WINDOWS = 6;
    private static final Goal[] GOALS = Goal.values();

    private final SuperRig rig = new SuperRig();
    private int k;

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            k++;
            rig.req.clear();
            Goal g = GOALS[(k / 150) % GOALS.length];
            rig.req.ask(g, Requests.Source.DRIVER);
            rig.req.fireAsked = (k / 40) % 2 == 0;
            rig.req.liftUpHold = (k / 300) % 2 == 0;
            rig.in.indexer.s2Blocked = (k % 37) < 3;
            rig.in.turret.rawCounts = 12_000 + (k % 200) * 5;
            boolean lost = (k % 1_000) >= 990;
            rig.in.hub.ehBulkOk = !lost;
            rig.loop();
        }
    }

    @Test
    public void stepsNineAndElevenAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        rig.startTeleOp();
        loops(WARM_UP);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> loops(WINDOW), MAX_WINDOWS, windows);
        System.out.println("SUPER-ZERO-ALLOC windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops");
        assertEquals("bytes per " + WINDOW + " loops", 0L, best);
    }
}
