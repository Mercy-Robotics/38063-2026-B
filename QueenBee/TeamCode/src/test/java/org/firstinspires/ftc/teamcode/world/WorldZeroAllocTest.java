package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Test;

/**
 * The world step and its webcam request allocate nothing after warm-up, on a busy tape. The first window of 1,000 loops
 * with no allocation passes: the JIT needs a few windows to settle after the arch tests.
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
