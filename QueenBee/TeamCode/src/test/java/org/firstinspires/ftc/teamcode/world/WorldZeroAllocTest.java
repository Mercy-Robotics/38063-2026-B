package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Test;

/**
 * AUTONOMY.md 3 rule 1 for the world step: after construction {@code WorldModel.update} (and the webcam request)
 * allocate nothing, on a busy tape (frames with balls, robots, signs, free space, FLOWER checks, pickups, volleys).
 * Measured the {@code ZeroAllocTest} way: warm up, then windows of 1,000 loops; the first window that allocates nothing
 * counts. The warm-up and the window count are long because, after the class-scanning arch tests in the same JVM, the
 * JIT takes a few windows to settle (seen: about 260 KB per window for 3 windows, then 0).
 */
public class WorldZeroAllocTest {
    private static final int WARM_UP = 5_000;
    private static final int WINDOW = 1_000;
    private static final int MAX_WINDOWS = 10;

    @Test
    public void theWorldStepAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        WorldTape tape = new WorldTape(1_500, 61);
        tape.play(WARM_UP);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> tape.play(WINDOW), MAX_WINDOWS, windows);
        System.out.println("WORLD-ZERO-ALLOC windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops");
        assertEquals("bytes per " + WINDOW + " loops", 0L, best);
    }
}
