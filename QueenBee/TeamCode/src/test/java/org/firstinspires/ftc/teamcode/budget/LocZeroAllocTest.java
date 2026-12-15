package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.localization.LocFixtures;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Test;

/**
 * LOCALIZATION.md 15 (M3-PLAN.md 1.1): after construction step 5 allocates nothing, with every source on and a frame
 * every loop (tag solve, {@code addVision}, folds, walls, IMU heading, views, drift meter). Measured the
 * {@code ZeroAllocTest} way: warm up, then windows, the first window that allocates nothing counts.
 */
public class LocZeroAllocTest {
    private static final int WARM_UP = 2_000;
    private static final int WINDOW = 2_000;
    private static final int MAX_WINDOWS = 6;

    @Test
    public void stepFiveAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        LocFixtures.Bench b = new LocFixtures.Bench();
        b.warm(WARM_UP);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> b.warm(WINDOW), MAX_WINDOWS, windows);
        System.out.println("LOC-ZERO-ALLOC windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops");
        assertEquals("bytes per " + WINDOW + " loops", 0L, best);
    }
}
